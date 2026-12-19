// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// Faces on a closed B-spline surface that can't be made periodic (its end rows' weights in another ratio: a loft joined
/// round its loop, a circle reparametrised) are merged by UnifySameDomain into one face with its seam kept (lane USD,
/// decision 96501). Lane STX had made such a merge loud (decision 95702); the simplified fuse of a joined loft's two
/// halves is now the loft. Shapes are the THK lofts and exact tori, spheres and tubes built on rational circles whose
/// weights are scaled by c^i: a rational Bézier span reparametrised (each quarter of the circle stays the same quarter),
/// so the shape is exactly the torus, sphere or tube whatever c, and its volume has a closed form, while its end weights
/// are 1 and c^8.
/// </summary>
public class ClosedSplineUnifyTests
{
    private static Shape Fixture(string name)
    {
        using Stream stream = typeof(ClosedSplineUnifyTests).Assembly.GetManifestResourceStream($"STEPControl.Issues.{name}.brep")!;
        Result<Shape> read = Brep.Read(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        return read.Value;
    }

    private static double Volume(Shape shape, double tolerance = 1e-10) =>
        shape.AllSolids().Sum(s => s.IntegrateVolume(new MassOptions { Tolerance = tolerance }).Value);

    private static readonly BooleanOptions Apart = new() { Simplify = false };

    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) =>
        Solid.Box(dx, dy, dz, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static List<Face> Faces(Shape shape)
    {
        var map = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(shape, ShapeKind.Face, map);
        return Enumerable.Range(0, map.Count).Select(i => ShapeCasts.Face(map[i])).ToList();
    }

    private static IEnumerable<Edge> Edges(Face face)
    {
        var map = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(face, ShapeKind.Edge, map);
        return Enumerable.Range(0, map.Count).Select(i => ShapeCasts.Edge(map[i]));
    }

    private static Face SplineFace(Shape shape) => Faces(shape).Single(f => Tool.Surface(f) is BSplineSurface);

    // The halves the box cuts, fused again and simplified
    private static Shape CutAndFused(Shape solid, Shape box)
    {
        Shape a = BooleanOperations.Cut([solid], [box], Apart).Value.Shape;
        Shape b = BooleanOperations.Intersect([solid], [box], Apart).Value.Shape;
        Result<ShapeWithHistory<Shape>> fused = BooleanOperations.Fuse([a], [b]);
        Assert.True(fused.IsSuccess, fused.Error?.Message);
        Assert.True(new Analyzer(fused.Value.Shape).IsValid());
        return fused.Value.Shape;
    }

    // ---- the lofts of lane THK, joined round their loops into one closed rational face (end weights 1 and 3.06)

    public static TheoryData<string, string> LoftCuts()
    {
        var data = new TheoryData<string, string>();
        foreach (string loft in new[] { "loft-ellipse-square-ends", "loft-seven-ellipses", "loft-seven-ellipses-square" })
        {
            foreach (string cut in new[] { "x < 0", "x > 0", "slab", "wedge at the seam", "y > 0" })
            {
                data.Add(loft, cut);
            }
        }
        return data;
    }

    private static Shape LoftCut(string cut) => cut switch
    {
        // the seam is at x = 12 (y = 0): in the cut half, split there by the Boolean into two faces
        "x < 0" => Box(-100, -50, -10, 100, 100, 100),
        // the seam in the common
        "x > 0" => Box(0, -50, -10, 100, 100, 100),
        // both halves keep the seam whole in one face each
        "slab" => Box(-100, -50, 10, 200, 100, 10),
        // a wedge 1 wide about the seam: three pieces of the side face, the middle one across the seam
        "wedge at the seam" => Box(0, -0.5, -10, 100, 1, 100),
        "y > 0" => Box(-100, 0, -10, 200, 100, 100),
        _ => throw new ArgumentException(cut),
    };

    [Theory]
    [MemberData(nameof(LoftCuts))]
    public void A_joined_loft_cut_and_fused_again_is_the_loft(string name, string cut)
    {
        Shape loft = Fixture(name + "-joined");
        double volume = Volume(loft);
        BSplineSurface side = (BSplineSurface)Tool.Surface(SplineFace(loft))!;

        Shape fused = CutAndFused(loft, LoftCut(cut));
        Assert.Equal(volume, Volume(fused), 1e-9 * volume);
        // the loft's faces again: the side one face, with its seam, on the loft's surface (not periodic, its poles)
        Assert.Equal(Faces(loft).Count, Faces(fused).Count);
        Face face = SplineFace(fused);
        Assert.Contains(Edges(face), e => BrepTools.IsReallyClosed(e, face));
        var surface = (BSplineSurface)Tool.Surface(face)!;
        Assert.False(surface.IsUPeriodic);
        Assert.Equal(side.UControlPointCount, surface.UControlPointCount);
        Assert.Equal(side.VControlPointCount, surface.VControlPointCount);
    }

    [Theory]
    [InlineData("loft-ellipse-square-ends")]
    [InlineData("loft-seven-ellipses-square")]
    public void Tools_across_the_seam_simplify_to_the_shape_unsimplified(string name)
    {
        Shape loft = Fixture(name + "-joined");
        Shape hole = Solid.Cylinder(2, 100, new Frame3D(new Point3D(0, 0, 15), Direction3D.D.X)).Value.Shape;
        Shape block = Box(10, -1, 5, 10, 2, 10);
        foreach (Shape tool in new[] { hole, block })
        {
            foreach (bool cut in new[] { true, false })
            {
                Result<ShapeWithHistory<Shape>> apart = cut ? BooleanOperations.Cut([loft], [tool], Apart) : BooleanOperations.Fuse([loft], [tool], Apart);
                Result<ShapeWithHistory<Shape>> simplified = cut ? BooleanOperations.Cut([loft], [tool]) : BooleanOperations.Fuse([loft], [tool]);
                Assert.True(simplified.IsSuccess, simplified.Error?.Message);
                Assert.True(new Analyzer(simplified.Value.Shape).IsValid());
                double volume = Volume(apart.Value.Shape);
                Assert.Equal(volume, Volume(simplified.Value.Shape), 1e-9 * volume);
                Assert.True(Faces(simplified.Value.Shape).Count <= Faces(apart.Value.Shape).Count);
            }
        }
    }

    [Fact]
    public void A_joined_loft_read_from_STEP_cut_and_fused_again_is_the_loft()
    {
        Shape loft = Fixture("loft-ellipse-square-ends-joined");
        using var stream = new MemoryStream();
        Assert.True(Step.Write(loft, stream).IsSuccess);
        stream.Position = 0;
        Shape read = Step.Read(stream).Value.ToShape().Value;
        double volume = Volume(loft);
        Shape fused = CutAndFused(read, LoftCut("x < 0"));
        Assert.Equal(volume, Volume(fused), 1e-9 * volume);
        Assert.Equal(3, Faces(fused).Count);
    }

    // ---- exact tori, spheres and tubes on reparametrised rational circles

    private static readonly double H = Math.Sqrt(0.5);
    private static readonly double[] CX = [1, 1, 0, -1, -1, -1, 0, 1, 1], CY = [0, 1, 1, 1, 0, -1, -1, -1, 0], CW = [1, H, 1, H, 1, H, 1, H, 1];

    private static NCollection_Array1<T> Array<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // the unit circle's weights times c^i: each quarter (a rational Bézier span) reparametrised, the circle the same
    private static double[] Scaled(double[] w, double c) => w.Select((x, i) => x * Math.Pow(c, i)).ToArray();

    internal static BSplineSurface Torus(double cu, double cv, double major = 10, double minor = 3)
    {
        double[] a = Scaled(CW, cu), b = Scaled(CW, cv);
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 9);
        var weights = new NCollection_Array2<double>(1, 9, 1, 9);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 9; j++)
            {
                double rho = major + minor * CX[j - 1];
                poles[i, j] = new Point3D(rho * CX[i - 1], rho * CY[i - 1], minor * CY[j - 1]);
                weights[i, j] = a[i - 1] * b[j - 1];
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1, 2, 3, 4), Array(3, 2, 2, 2, 3), Array(3, 2, 2, 2, 3), 2, 2);
    }

    internal static BSplineSurface Sphere(double cu, double radius = 5)
    {
        double[] mx = [0, 1, 1, 1, 0], mz = [-1, -1, 0, 1, 1], mw = [1, H, 1, H, 1];
        double[] a = Scaled(CW, cu);
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 5);
        var weights = new NCollection_Array2<double>(1, 9, 1, 5);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 5; j++)
            {
                poles[i, j] = new Point3D(radius * mx[j - 1] * CX[i - 1], radius * mx[j - 1] * CY[i - 1], radius * mz[j - 1]);
                weights[i, j] = a[i - 1] * mw[j - 1];
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1, 2), Array(3, 2, 2, 2, 3), Array(3, 2, 3), 2, 2);
    }

    // An elliptic tube, semi-axes r(t) and 0.7 r(t), r = 4 + 4t(1 − t), z = 10t, capped: volume 7π ∫ r² = 2296π/15
    internal static BSplineSurface Tube(double cu)
    {
        double[] r = [4, 6, 4], z = [0, 5, 10];
        double[] a = Scaled(CW, cu);
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 3);
        var weights = new NCollection_Array2<double>(1, 9, 1, 3);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                poles[i, j] = new Point3D(r[j - 1] * CX[i - 1], 0.7 * r[j - 1] * CY[i - 1], z[j - 1]);
                weights[i, j] = a[i - 1];
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1), Array(3, 2, 2, 2, 3), Array(3, 3), 2, 2);
    }

    private const double Tol = 1e-7;

    private static Edge EdgeOn(BrepBuilder builder, Curve3D curve, double first, double last, Vertex start, Vertex end)
    {
        var edge = new Edge();
        builder.MakeEdge(ref edge, curve, Tol);
        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.Range(edge, first, last);
        return edge;
    }

    // One face on a surface closed in U with its seam at u0 = u1; in V "capped" (planar ends), "closed" (a second seam)
    // or "poles" (degenerate ends): a solid as a loft, torus or sphere is made, its seams edges with two curves
    internal static Shape SolidOn(BSplineSurface surface, string v)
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
        Curve2D AlongU(double vv) => new LineCurve2D(new Point2D(0, vv), new Direction2D(1, 0));
        var shell = new Shell();
        builder.MakeShell(ref shell);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        if (v == "closed")
        {
            Vertex corner = At(surface.Value(u0, v0));
            Edge seamU = EdgeOn(builder, surface.UIsoCurve(u0), v0, v1, corner, corner);
            builder.UpdateEdge(seamU, AlongV(u1), AlongV(u0), face, Tol);
            Edge seamV = EdgeOn(builder, surface.VIsoCurve(v0), u0, u1, corner, corner);
            builder.UpdateEdge(seamV, AlongU(v0), AlongU(v1), face, Tol);
            builder.Add(wire, seamV);
            builder.Add(wire, seamU);
            builder.Add(wire, seamV.Reversed());
            builder.Add(wire, seamU.Reversed());
            builder.Add(face, wire);
            builder.Add(shell, face);
        }
        else
        {
            bool capped = v == "capped";
            Vertex bottom = At(surface.Value(u0, v0)), top = At(surface.Value(u0, v1));
            Edge seam = EdgeOn(builder, surface.UIsoCurve(u0), v0, v1, bottom, top);
            builder.UpdateEdge(seam, AlongV(u1), AlongV(u0), face, Tol);
            Edge End(Vertex vertex, double vv)
            {
                if (capped)
                {
                    Edge edge = EdgeOn(builder, surface.VIsoCurve(vv), u0, u1, vertex, vertex);
                    builder.UpdateEdge(edge, AlongU(vv), face, Tol);
                    return edge;
                }
                var pole = new Edge();
                builder.MakeEdge(ref pole);
                builder.Add(pole, vertex.Oriented(Orientation.Forward));
                builder.Add(pole, vertex.Oriented(Orientation.Reversed));
                builder.UpdateEdge(pole, AlongU(vv), face, Tol);
                builder.Range(pole, u0, u1);
                builder.Degenerated(pole, true);
                return pole;
            }
            Edge low = End(bottom, v0), high = End(top, v1);
            builder.Add(wire, low);
            builder.Add(wire, seam);
            builder.Add(wire, high.Reversed());
            builder.Add(wire, seam.Reversed());
            builder.Add(face, wire);
            builder.Add(shell, face);
            if (capped)
            {
                foreach (Edge end in new[] { low, high })
                {
                    var capWire = new Wire();
                    builder.MakeWire(ref capWire);
                    builder.Add(capWire, end);
                    builder.Add(shell, new MakeFace(capWire, true).InternalFace());
                }
            }
        }
        shell.Closed(true);
        var fixer = new ShellFixer(shell);
        fixer.Perform();
        Solid solid = new MakeSolid(fixer.Shell()).Solid();
        if (solid.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value < 0)
        {
            solid = (Solid)solid.Reversed();
        }
        Assert.True(new Analyzer(solid).IsValid());
        return solid;
    }

    private static readonly double TorusVolume = 2 * Math.PI * Math.PI * 10 * 9, SphereVolume = 4.0 / 3 * Math.PI * 125, TubeVolume = 2296 * Math.PI / 15;

    // c = 1: the circles as they are (end weights equal); 1 + 1e-12: a near miss within the periodic check; 1 + 1e-6, 0.7,
    // 1.15: end weights 1 + 8e-6, 0.058, 3.06
    public static TheoryData<double> Scales => [1.0, 1 + 1e-12, 1 + 1e-6, 0.7, 1.15];

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_sphere_cut_and_fused_again_is_the_sphere(double c)
    {
        Shape sphere = SolidOn(Sphere(c), "poles");
        Assert.Equal(SphereVolume, Volume(sphere), 1e-9 * SphereVolume);
        foreach (Shape box in new[] { Box(-100, -50, -10, 100, 100, 100), Box(-100, -50, 0, 200, 100, 100), Box(0, 0, 0, 100, 100, 100) })
        {
            Shape fused = CutAndFused(sphere, box);
            Assert.Equal(SphereVolume, Volume(fused), 1e-9 * SphereVolume);
            Assert.Single(Faces(fused));
        }
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_tube_cut_and_fused_again_is_the_tube(double c)
    {
        Shape tube = SolidOn(Tube(c), "capped");
        Assert.Equal(TubeVolume, Volume(tube), 1e-9 * TubeVolume);
        foreach (Shape box in new[] { Box(-100, -50, -10, 100, 100, 100), Box(0, -0.5, -10, 100, 1, 100), Box(-100, -50, 3, 200, 100, 4) })
        {
            Shape fused = CutAndFused(tube, box);
            // to 1e-8: at c = 0.7 the cap circles glued from their halves (ConcatC1, as on the base) are curves up to
            // 0.092 off, their tolerance raised to cover (decision 2654), so the volume can't be confirmed to 1e-10
            // across them; the faces are exact and the volume is the closed form within 1.4e-9 (decision 96501)
            Assert.Equal(TubeVolume, Volume(fused, 1e-8), 1e-8 * TubeVolume);
            Assert.Equal(3, Faces(fused).Count);
        }
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_torus_cut_and_fused_again_is_the_torus(double c)
    {
        foreach (Shape torus in new[] { SolidOn(Torus(c, c), "closed"), SolidOn(Torus(c, 1), "closed") })
        {
            Assert.Equal(TorusVolume, Volume(torus), 1e-9 * TorusVolume);
            foreach (Shape box in new[] { Box(-100, -50, -10, 100, 100, 100), Box(-100, -50, 0, 200, 100, 100), Box(0, 0, 0, 100, 100, 100) })
            {
                Shape fused = CutAndFused(torus, box);
                Assert.Equal(TorusVolume, Volume(fused), 1e-9 * TorusVolume);
                Face face = Assert.Single(Faces(fused));
                // every edge went: the face made on the whole surface with its seams; its corner is as wide as they are
                foreach (Edge seam in Edges(face))
                {
                    Exploration.Vertices(seam, out Vertex first, out Vertex last);
                    Assert.True(Tool.Tolerance(first) >= Tool.Tolerance(seam) && Tool.Tolerance(last) >= Tool.Tolerance(seam));
                }
            }
        }
    }

    [Fact]
    public void Faces_on_a_surface_that_can_be_made_periodic_are_merged_on_its_periodic_form_as_before()
    {
        // end weights equal: the surface is made periodic as OCCT makes it, and the face merged across its seam
        foreach (double c in new[] { 1.0, 1.15 })
        {
            Shape sphere = SolidOn(Sphere(c), "poles");
            Shape a = BooleanOperations.Cut([sphere], [Box(-100, -50, -10, 100, 100, 100)], Apart).Value.Shape;
            Shape b = BooleanOperations.Intersect([sphere], [Box(-100, -50, -10, 100, 100, 100)], Apart).Value.Shape;
            Shape apart = BooleanOperations.Fuse([a], [b], Apart).Value.Shape;
            var unify = new UnifySameDomain(apart, true, true, true);
            unify.Build();
            Face face = SplineFace(unify.Shape());
            Assert.True(new Analyzer(unify.Shape()).IsValid());
            Assert.Equal(c == 1.0, Tool.Surface(face)!.IsUPeriodic);
            Assert.Equal(SphereVolume, Volume(unify.Shape()), 1e-9 * SphereVolume);
        }
    }

    // ---- fillets on the tube's cap edges (lane FIN, decision 97301): a corner filling OCCT made, kept with no finite bound on
    // its distance from its edges, gave the warning an infinite figure, and the fillet threw where it must return a result

    private static List<Edge> CapEdges(Shape solid, bool both) =>
        [.. solid.AllEdges().Where(e => !Tool.Degenerated(e)).Where(e =>
        {
            var curve = new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e);
            double z0 = curve.Value(curve.FirstParameter()).Z, z1 = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2).Z;
            return Math.Abs(z0 - z1) < 1e-6 && (Math.Abs(z0 - 10) < 1e-6 || (both && Math.Abs(z0) < 1e-6));
        })];

    // The fillet of the same edges at c = 1, whose shape is the same tube
    private static double FilletedVolume(Shape tube, bool both, double r) =>
        Volume(FilletOperations.Fillet(tube, CapEdges(tube, both), r).Value.Shape, 1e-8);

    [Theory]
    [InlineData(0.42, 0.5, false)]
    [InlineData(0.42, 1.5, false)]
    [InlineData(0.42, 0.5, true)]
    [InlineData(0.42, 1.5, true)]
    [InlineData(2.37, 0.5, false)]
    [InlineData(2.37, 1.5, false)]
    [InlineData(2.37, 0.5, true)]
    public void A_fillet_on_a_tube_cap_returns_a_result_and_any_shape_it_returns_is_the_tube_filleted(double c, double r, bool both)
    {
        double expected = FilletedVolume(SolidOn(Tube(1), "capped"), both, r);
        var shapes = new List<Shape> { SolidOn(Tube(c), "capped") };
        foreach (Shape box in new[] { Box(-100, -50, -10, 100, 100, 100), Box(0, -0.5, -10, 100, 1, 100), Box(-100, -50, 3, 200, 100, 4) })
        {
            // the cut and fuse isn't under test here: at these scales it may refuse (tolerance grown), which is its own matter
            Result<ShapeWithHistory<Shape>> fused = BooleanOperations.Fuse([BooleanOperations.Cut([shapes[0]], [box], Apart).Value.Shape],
                                                                         [BooleanOperations.Intersect([shapes[0]], [box], Apart).Value.Shape]);
            if (fused.IsSuccess)
                shapes.Add(fused.Value.Shape);
        }
        foreach (Shape tube in shapes)
        {
            // never a throw: a result, and a shape returned is valid and the same filleted tube as at c = 1
            Result<ShapeWithHistory<Shape>> filleted = FilletOperations.Fillet(tube, CapEdges(tube, both), r);
            if (filleted.IsSuccess)
            {
                Assert.True(new Analyzer(filleted.Value.Shape).IsValid());
                Assert.Equal(expected, Volume(filleted.Value.Shape, 1e-8), 1e-6 * expected);
            }
            else
            {
                Assert.NotNull(filleted.Error);
            }
            // a corner filling kept with no proved bound is said as unmeasured, never with a figure
            foreach (Diagnostic d in filleted.Diagnostics.Where(d => d.Code == GeometryDiagnostics.ConversionInexact))
                Assert.True(!d.TryGetValue("largest", out double largest) || double.IsFinite(largest));
        }
    }

    [Theory]
    [InlineData(0.7)]
    [InlineData(1.15)]
    public void A_fillet_on_a_tube_cap_at_moderate_end_weights_is_the_same_as_at_one(double c)
    {
        // the near misses: these succeed, valid, without a warning, and agree with c = 1 to 1e-6
        foreach (bool both in new[] { false, true })
        {
            foreach (double r in new[] { 0.5, 1.5 })
            {
                Shape tube = SolidOn(Tube(c), "capped");
                Result<ShapeWithHistory<Shape>> filleted = FilletOperations.Fillet(tube, CapEdges(tube, both), r);
                Assert.True(filleted.IsSuccess, filleted.Error?.Message);
                Assert.Empty(filleted.Diagnostics);
                double expected = FilletedVolume(SolidOn(Tube(1), "capped"), both, r);
                Assert.Equal(expected, Volume(filleted.Value.Shape, 1e-8), 1e-6 * expected);
            }
        }
    }
}
