// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Topology.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.ShapeUpgrade;

/// <summary>
/// UnifySameDomain glues a chain of spline edges exactly where OCCT's C1 glue leaves the chain's curves on its faces out
/// of step with the glued curve (decision 96701). The shape: an elliptic tube built on a rational ellipse whose weights
/// are scaled by c^i (each quarter, a rational Bézier span, reparametrised; the curve the same whatever c, its end weights
/// 1 and c^8, G1 but not C1 in parameter at its quarters), capped, cut by a box and fused again, so the cap's loop is glued
/// from the pieces the box split. On the base, at c = 0.7 the glued loop was exact in space but its curve on the tube's
/// face was up to 0.0917 out of step with it (a SameParameter fit through 22 samples, checked at 44), and decision 2654
/// raised the edge's tolerance from 1e-7 to 0.0917 to cover it.
/// </summary>
public class UnifyExactGlueTests
{
    private const double Tol = 1e-7;
    private static readonly double H = Math.Sqrt(0.5);
    private static readonly double[] CX = [1, 1, 0, -1, -1, -1, 0, 1, 1], CY = [0, 1, 1, 1, 0, -1, -1, -1, 0], CW = [1, H, 1, H, 1, H, 1, H, 1];

    private static NCollection_Array1<T> Array<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // An elliptic tube, semi-axes r(t) and 0.7 r(t), r = 4 + 4t(1 − t), z = 10t: volume 7π ∫ r² = 2296π/15
    private static BSplineSurface Tube(double c)
    {
        double[] r = [4, 6, 4], z = [0, 5, 10];
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 3);
        var weights = new NCollection_Array2<double>(1, 9, 1, 3);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                poles[i, j] = new Point3D(r[j - 1] * CX[i - 1], 0.7 * r[j - 1] * CY[i - 1], z[j - 1]);
                weights[i, j] = CW[i - 1] * Math.Pow(c, i - 1);
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1), Array(3, 2, 2, 2, 3), Array(3, 3), 2, 2);
    }

    private static readonly double TubeVolume = 2296 * Math.PI / 15;

    private static Edge EdgeOn(BrepBuilder builder, Curve3D curve, double first, double last, Vertex start, Vertex end)
    {
        var edge = new Edge();
        builder.MakeEdge(ref edge, curve, Tol);
        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.Range(edge, first, last);
        return edge;
    }

    // The tube's face, its seam at u = 0 = 4, and two planar caps
    private static Shape CappedTube(BSplineSurface surface)
    {
        var builder = new BrepBuilder();
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        var face = new Face();
        builder.MakeFace(ref face, surface, Tol);
        Vertex At(Point3D p)
        {
            var vertex = new Vertex();
            builder.MakeVertex(ref vertex, p, Tol);
            return vertex;
        }
        Curve2D AlongV(double u) => new LineCurve2D(new Point2D(u, 0), new Direction2D(0, 1));
        Curve2D AlongU(double v) => new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0));
        var shell = new Shell();
        builder.MakeShell(ref shell);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        Vertex bottom = At(surface.Value(u0, v0)), top = At(surface.Value(u0, v1));
        Edge seam = EdgeOn(builder, surface.UIsoCurve(u0), v0, v1, bottom, top);
        builder.UpdateEdge(seam, AlongV(u1), AlongV(u0), face, Tol);
        Edge End(Vertex vertex, double v)
        {
            Edge edge = EdgeOn(builder, surface.VIsoCurve(v), u0, u1, vertex, vertex);
            builder.UpdateEdge(edge, AlongU(v), face, Tol);
            return edge;
        }
        Edge low = End(bottom, v0), high = End(top, v1);
        builder.Add(wire, low);
        builder.Add(wire, seam);
        builder.Add(wire, high.Reversed());
        builder.Add(wire, seam.Reversed());
        builder.Add(face, wire);
        builder.Add(shell, face);
        foreach (Edge end in new[] { low, high })
        {
            var capWire = new Wire();
            builder.MakeWire(ref capWire);
            builder.Add(capWire, end);
            builder.Add(shell, new MakeFace(capWire, true).InternalFace());
        }
        shell.Closed(true);
        var fixer = new ShellFixer(shell);
        fixer.Perform();
        Solid solid = new MakeSolid(fixer.Shell()).Solid();
        if (solid.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value < 0)
        {
            solid = (Solid)solid.Reversed();
        }
        return solid;
    }

    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) =>
        Solid.Box(dx, dy, dz, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static readonly BooleanOptions Apart = new() { Simplify = false };

    private static Shape CutAndFused(Shape solid, Shape box)
    {
        Shape a = BooleanOperations.Cut([solid], [box], Apart).Value.Shape;
        Shape b = BooleanOperations.Intersect([solid], [box], Apart).Value.Shape;
        Result<ShapeWithHistory<Shape>> fused = BooleanOperations.Fuse([a], [b]);
        Assert.True(fused.IsSuccess, fused.Error?.Message);
        return fused.Value.Shape;
    }

    private static List<Shape> All(Shape shape, ShapeKind kind)
    {
        var map = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(shape, kind, map);
        return Enumerable.Range(0, map.Count).Select(i => map[i]).ToList();
    }

    private static List<Face> Faces(Shape shape) => All(shape, ShapeKind.Face).Select(s => ShapeCasts.Face(s)).ToList();

    private static List<Edge> Edges(Shape shape) => All(shape, ShapeKind.Edge).Select(s => ShapeCasts.Edge(s)).ToList();

    // The breaks of a curve's parameter between first and last: its knots if a B-spline, and both ends
    private static List<double> Breaks(object curve, double first, double last)
    {
        var breaks = new List<double> { first, last };
        if (curve is BSplineCurve3D c3)
        {
            breaks.AddRange(c3.Knots.Where(k => k > first && k < last));
        }
        if (curve is BSplineCurve2D c2)
        {
            breaks.AddRange(c2.Knots.Where(k => k > first && k < last));
        }
        breaks.Sort();
        return breaks;
    }

    // The largest of a function over [first, last]: 16 points on every span between the breaks, every local peak refined
    // by golden section
    private static double Peak(Func<double, double> f, List<double> breaks)
    {
        double max = 0;
        for (int s = 0; s + 1 < breaks.Count; s++)
        {
            const int n = 16;
            var us = new double[n + 1];
            var ds = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                us[i] = breaks[s] + (breaks[s + 1] - breaks[s]) * i / n;
                ds[i] = f(us[i]);
                max = Math.Max(max, ds[i]);
            }
            for (int i = 1; i < n; i++)
            {
                if (ds[i] >= ds[i - 1] && ds[i] >= ds[i + 1])
                {
                    double lo = us[i - 1], hi = us[i + 1];
                    for (int it = 0; it < 60; it++)
                    {
                        double m1 = lo + (hi - lo) * 0.381966, m2 = lo + (hi - lo) * 0.618034;
                        if (f(m1) < f(m2))
                        {
                            lo = m1;
                        }
                        else
                        {
                            hi = m2;
                        }
                    }
                    max = Math.Max(max, f(0.5 * (lo + hi)));
                }
            }
        }
        return max;
    }

    private static double FromCurve(Point3D p, Curve3D exact)
    {
        var projection = new ProjectPointOnCurve(p, exact, exact.FirstParameter, exact.LastParameter);
        double d = projection.NbPoints() > 0 ? projection.LowerDistance() : double.MaxValue;
        return Math.Min(d, Math.Min(p.DistanceTo(exact.Value(exact.FirstParameter)), p.DistanceTo(exact.Value(exact.LastParameter))));
    }

    // c^8 = 9.7e-4, 0.058, 3.06 and 1.0e3: the cap's end weights from 1e-3 to 1e3 apart
    [Theory]
    [InlineData(0.42)]
    [InlineData(0.7)]
    [InlineData(1.15)]
    [InlineData(2.37)]
    public void A_cap_glued_from_a_reparametrised_ellipse_is_the_ellipse_and_runs_with_its_curves_on_its_faces(double c)
    {
        Shape tube = CappedTube(Tube(c));
        Assert.Equal(TubeVolume, tube.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value, 1e-9 * TubeVolume);
        BSplineSurface unscaled = Tube(1.0);
        foreach (Shape box in new[] { Box(-100, -50, -10, 100, 100, 100), Box(0, -0.5, -10, 100, 1, 100) })
        {
            Shape fused = CutAndFused(tube, box);
            Assert.True(new Analyzer(fused).IsValid());
            Assert.Equal(TubeVolume, fused.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value, 1e-9 * TubeVolume);
            List<Face> faces = Faces(fused);
            Assert.Equal(3, faces.Count);
            foreach (Face cap in faces.Where(f => Tool.Surface(f) is PlaneSurface))
            {
                // the cap's loop glued into one edge
                Edge loop = Assert.Single(Edges(cap));
                Curve3D curve = Tool.Curve(loop, out double first, out double last)!;
                double z = curve.Value(first).Z;
                Curve3D exact = unscaled.VIsoCurve(z < 5 ? 0 : 1);
                Assert.True(Tool.Tolerance(loop) <= Tol, $"c {c}: tolerance {Tool.Tolerance(loop)}");
                // its vertex as the input's, not raised by the glue tried first (decision 96705)
                foreach (Shape vertex in All(loop, ShapeKind.Vertex))
                {
                    Assert.True(Tool.Tolerance(ShapeCasts.Vertex(vertex)) <= Tol * (1 + 1e-12), $"c {c}: vertex tolerance {Tool.Tolerance(ShapeCasts.Vertex(vertex))}");
                }
                double off = Peak(t => FromCurve(curve.Value(t), exact), Breaks(curve, first, last));
                Assert.True(off < 1e-12, $"c {c}: the glued curve {off} from the ellipse");
                foreach (Face face in faces.Where(f => Edges(f).Any(e => e.IsSame(loop))))
                {
                    Curve2D onFace = Tool.CurveOnSurface(loop, face, out double pf, out double pl)!;
                    Assert.Equal(first, pf);
                    Assert.Equal(last, pl);
                    Surface surface = Tool.Surface(face)!;
                    List<double> breaks = Breaks(curve, first, last).Concat(Breaks(onFace, first, last)).Distinct().Order().ToList();
                    double step = Peak(t => surface.Value(onFace.Value(t).X, onFace.Value(t).Y).DistanceTo(curve.Value(t)), breaks);
                    Assert.True(step < 1e-12, $"c {c}: its curve on a {surface.GetType().Name} {step} from it at the same parameter");
                }
            }
        }
    }

    [Fact]
    public void A_cap_whose_curves_run_with_OCCTs_glue_keeps_it()
    {
        // c = 1: the ellipse as it is, C1 at its quarters; OCCT's glue (a quintic made C1, decision 96701's near miss)
        Shape fused = CutAndFused(CappedTube(Tube(1.0)), Box(-100, -50, -10, 100, 100, 100));
        foreach (Face cap in Faces(fused).Where(f => Tool.Surface(f) is PlaneSurface))
        {
            Edge loop = Assert.Single(Edges(cap));
            var curve = Assert.IsType<BSplineCurve3D>(Tool.Curve(loop, out _, out _));
            Assert.Equal(5, curve.Degree);
            Assert.True(Tool.Tolerance(loop) <= Tol);
        }
    }
    private static Shape? Corpus(string file)
    {
        string path = Path.Combine(typeof(UnifyExactGlueTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", file);
        return File.Exists(path) && BrepTools.Read(out Shape shape, path) ? shape : null;
    }

    // The corpus's cuts whose clean glued spline edges that decision 2654 then raised: bcut_complex/Q1 (an edge from 1.8e-4 to
    // 0.22, 1,220 times) and P9 (from 1e-7 to 7.3e-5, 732 times); the clean as the Booleans' benchmark and Kerf.Modeling's
    [Theory]
    [InlineData("buc60290b.rle", "buc60290a.rle", 1.06741e+06)]
    [InlineData("buc60092a.rle", "buc60092b.rle", 88508.3)]
    public void A_cleaned_corpus_cut_keeps_its_glued_edges_tolerances(string objectFile, string toolFile, double area)
    {
        if (Corpus(objectFile) is not { } shape || Corpus(toolFile) is not { } tool)
        {
            return;
        }
        Shape cut = BooleanOperations.Cut([shape], [tool], Apart).Value.Shape;
        double before = Edges(cut).Max(e => Tool.Tolerance(e));
        var unify = new UnifySameDomain(cut, true, true, true);
        unify.AllowInternalEdges(false);
        unify.Build();
        Shape clean = unify.Shape();
        Assert.True(new Analyzer(clean).IsValid());
        double after = Edges(clean).Max(e => Tool.Tolerance(e));
        // At most the healing's margin over a measure the cut's tolerance only just covered (decision 98103: a part in a
        // thousand, where the measure's peaks may fall a few parts in 1e5 short), never a raise like 2654's
        Assert.True(after <= 1.001 * before, $"the clean's largest edge tolerance {after}, the cut's {before}");
        double verticesBefore = All(cut, ShapeKind.Vertex).Max(v => Tool.Tolerance(ShapeCasts.Vertex(v)));
        double verticesAfter = All(clean, ShapeKind.Vertex).Max(v => Tool.Tolerance(ShapeCasts.Vertex(v)));
        Assert.True(verticesAfter <= 1.001 * verticesBefore, $"the clean's largest vertex tolerance {verticesAfter}, the cut's {verticesBefore}");
        // the clean changes no area: the cut's, unsimplified, and the clean's agree
        double Area(Shape s)
        {
            var props = new Kerf.Engine.Measurement.Properties();
            Kerf.Engine.Measurement.MassPropertiesBuilder.SurfaceProperties(s, props, 1e-9);
            return props.Mass();
        }
        Assert.True(Math.Abs(Area(clean) - Area(cut)) <= 1e-7 * area, $"area {Area(clean)} cleaned, {Area(cut)} cut; the corpus's {area}");
    }

    // A piece's curve on a face whose range is its edge's within 1e-9 but not within PConfusion of it: converted on its own
    // range, and a range outside it declined, never thrown out of the clean (decision 96705)
    [Fact]
    public void A_curve_on_a_face_is_converted_on_its_own_range_and_a_range_outside_it_declined()
    {
        double first = 10 + 5e-9, last = 12;
        var line = new BSplineCurve2D(Array(new Point2D(first, 0), new Point2D(last, 0)), Array(first, last), Array(2, 2), 1);
        BSplineCurve2D? piece = Kerf.Engine.Healing.Upgrade.UnifySameDomain.KeepingParameter(line, first, last);
        Assert.NotNull(piece);
        Assert.Equal(first, piece!.FirstParameter);
        Assert.Equal(last, piece.LastParameter);
        Assert.Null(Kerf.Engine.Healing.Upgrade.UnifySameDomain.KeepingParameter(line, 10.0, last));
    }
}
