// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// A solid on a closed B-spline surface that isn't periodic, written to STEP and read back, is the same solid (lane STP).
/// </summary>
public class ClosedSplineSolidRoundTripTests(ITestOutputHelper output)
{
    private static double Volume(Shape shape, double tolerance = 1e-10) =>
        shape.AllSolids().Sum(s => s.IntegrateVolume(new MassOptions { Tolerance = tolerance }).Value);

    private static double Area(Shape shape) => shape.IntegrateArea(new MassOptions { Tolerance = 1e-10 }).Value;

    private static List<Face> Faces(Shape shape)
    {
        var map = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(shape, ShapeKind.Face, map);
        return Enumerable.Range(0, map.Count).Select(i => ShapeCasts.Face(map[i])).ToList();
    }

    private static List<Edge> Edges(Shape shape)
    {
        var map = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(shape, ShapeKind.Edge, map);
        return Enumerable.Range(0, map.Count).Select(i => ShapeCasts.Edge(map[i])).ToList();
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

    // A sphere (an ellipsoid of revolution with height ≠ radius), its meridians' weights scaled by cv^j as well
    internal static BSplineSurface Sphere(double cu, double radius = 5, double height = 5, double cv = 1)
    {
        double[] mx = [0, 1, 1, 1, 0], mz = [-1, -1, 0, 1, 1], mw = Scaled([1, H, 1, H, 1], cv);
        double[] a = Scaled(CW, cu);
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 5);
        var weights = new NCollection_Array2<double>(1, 9, 1, 5);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 5; j++)
            {
                poles[i, j] = new Point3D(radius * mx[j - 1] * CX[i - 1], radius * mx[j - 1] * CY[i - 1], height * mz[j - 1]);
                weights[i, j] = a[i - 1] * mw[j - 1];
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1, 2), Array(3, 2, 2, 2, 3), Array(3, 2, 3), 2, 2);
    }

    // A cone, apex (0, 0, height) at v0, base radius at z = 0: volume π r² h / 3
    internal static BSplineSurface Cone(double cu, double radius = 5, double height = 10)
    {
        double[] a = Scaled(CW, cu);
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 2);
        var weights = new NCollection_Array2<double>(1, 9, 1, 2);
        for (int i = 1; i <= 9; i++)
        {
            poles[i, 1] = new Point3D(0, 0, height);
            poles[i, 2] = new Point3D(radius * CX[i - 1], radius * CY[i - 1], 0);
            weights[i, 1] = weights[i, 2] = a[i - 1];
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1), Array(3, 2, 2, 2, 3), Array(2, 2), 2, 1);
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
            // "apex": degenerate at v0 (a cone's apex), capped at v1
            bool lowCapped = v == "capped", highCapped = v is "capped" or "apex";
            Vertex bottom = At(surface.Value(u0, v0)), top = At(surface.Value(u0, v1));
            Edge seam = EdgeOn(builder, surface.UIsoCurve(u0), v0, v1, bottom, top);
            builder.UpdateEdge(seam, AlongV(u1), AlongV(u0), face, Tol);
            Edge End(Vertex vertex, double vv, bool capped)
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
            Edge low = End(bottom, v0, lowCapped), high = End(top, v1, highCapped);
            builder.Add(wire, low);
            builder.Add(wire, seam);
            builder.Add(wire, high.Reversed());
            builder.Add(wire, seam.Reversed());
            builder.Add(face, wire);
            builder.Add(shell, face);
            foreach ((Edge end, bool capped) in new[] { (low, lowCapped), (high, highCapped) })
            {
                if (capped)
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

    private static (Shape Shape, double Volume) Case(string name, double c) => name switch
    {
        "sphere" => (SolidOn(Sphere(c), "poles"), SphereVolume),
        "sphere-v" => (SolidOn(Sphere(c, cv: 1 / c), "poles"), SphereVolume),
        "ellipsoid" => (SolidOn(Sphere(c, 5, 8, c), "poles"), 4.0 / 3 * Math.PI * 25 * 8),
        "cone" => (SolidOn(Cone(c), "apex"), Math.PI * 25 * 10 / 3),
        "tube" => (SolidOn(Tube(c), "capped"), TubeVolume),
        "torus" => (SolidOn(Torus(c, c), "closed"), TorusVolume),
        "torus-uv" => (SolidOn(Torus(c, 1 / c), "closed"), TorusVolume),
        "torus-u" => (SolidOn(Torus(c, 1), "closed"), TorusVolume),
        "torus-v" => (SolidOn(Torus(1, c), "closed"), TorusVolume),
        _ => throw new ArgumentException(name),
    };

    private static readonly string[] Shapes = ["sphere", "sphere-v", "ellipsoid", "cone", "tube", "torus", "torus-uv", "torus-u", "torus-v"];

    // c = 1: the circles as they are; 1 + 1e-12: within the periodic check (made periodic); 1 + 1e-6, 0.7, 1.15: end
    // weights 1 + 8e-6, 0.058, 3.06
    private static readonly double[] Scales = [1.0, 1 + 1e-12, 1 + 1e-6, 0.7, 1.15];

    public static TheoryData<string, double> Cases()
    {
        var data = new TheoryData<string, double>();
        foreach (string name in Shapes)
        {
            foreach (double c in Scales)
            {
                data.Add(name, c);
            }
        }
        return data;
    }

    private (Result<ModelNode> Read, Shape Shape) ThroughStep(Shape shape, StepReadOptions? options = null)
    {
        using var stream = new MemoryStream();
        Result written = Step.Write(shape, stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        stream.Position = 0;
        Result<ModelNode> read = Step.Read(stream, options);
        Assert.True(read.IsSuccess, read.Error?.Message);
        output.WriteLine(string.Join(" | ", read.Diagnostics.Select(d => d.Code + ": " + d.Message)));
        return (read, read.Value.ToShape().Value);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void A_solid_on_a_closed_spline_reads_back_from_STEP_as_the_solid(string name, double c)
    {
        (Shape solid, double volume) = Case(name, c);
        double area = Area(solid);
        (Result<ModelNode> read, Shape shape) = ThroughStep(solid);
        Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
        Assert.Single(shape.AllSolids());
        Assert.True(new Analyzer(shape).IsValid());
        Assert.Equal(volume, Volume(shape), 1e-9 * volume);
        Assert.Equal(area, Area(shape), 1e-9 * area);
    }

    [Theory]
    [InlineData(0.7)]
    [InlineData(1.15)]
    [InlineData(1 + 1e-6)]
    public void A_sphere_written_as_a_vertex_loop_reads_back_with_its_seam(double c)
    {
        // The writer writes the whole of a closed surface as one vertex loop (CAX-IF TRJ4); the reader makes the face on
        // the whole surface. Its end weights 1 and c^8, the surface isn't made periodic (decision 95701) nor IsUClosed:
        // the face had two edges on the one meridian, an open shell, and the read dropped the solid
        Shape sphere = SolidOn(Sphere(c), "poles");
        (_, Shape shape) = ThroughStep(sphere);
        Face face = Assert.Single(Faces(shape));
        var surface = (BSplineSurface)Tool.Surface(face)!;
        Assert.False(surface.IsUPeriodic);
        Edge seam = Assert.Single(Edges(face), e => !Tool.Degenerated(e));
        Assert.True(BrepTools.IsReallyClosed(seam, face));
        Assert.Equal(SphereVolume, Volume(shape), 1e-9 * SphereVolume);
    }

    [Theory]
    [InlineData(3.0, 5.0, 0.0)]
    [InlineData(0.7, 1e-3, 0.0)]
    [InlineData(1.15, 1e4, 0.0)]
    [InlineData(0.7, 5.0, 1e5)]
    [InlineData(1.15, 1e-2, 1e3)]
    public void A_sphere_reads_back_as_the_solid_at_other_scales_and_far_out(double c, double radius, double offset)
    {
        // end weights up to 3^8 = 6561 apart; tiny and huge spheres; far from the origin (the bound's radius is about the
        // centre of the poles' box, so an offset costs it nothing)
        var surface = (BSplineSurface)Sphere(c, radius, radius, c).Translated(new Vector3D(offset, -offset, offset));
        Shape sphere = SolidOn(surface, "poles");
        double volume = 4.0 / 3 * Math.PI * radius * radius * radius;
        (Result<ModelNode> read, Shape shape) = ThroughStep(sphere);
        Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
        Assert.Single(shape.AllSolids());
        Assert.Equal(volume, Volume(shape), 1e-8 * volume);
    }

    // ---- the bound on how far apart a surface's end isolines lie (EndIsolinesApart)

    // The largest distance between the isolines at the two ends, sampled on every knot span (several points each, and
    // each local peak refined by golden section): an independent measure of what the bound must cover
    private static double MeasuredApart(BSplineSurface surface, bool inU)
    {
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        Curve3D a = inU ? surface.UIsoCurve(u0) : surface.VIsoCurve(v0);
        Curve3D b = inU ? surface.UIsoCurve(u1) : surface.VIsoCurve(v1);
        double[] knots = inU ? surface.VKnots.ToArray() : surface.UKnots.ToArray();
        double Gap(double t) => a.EvalD0(t).DistanceTo(b.EvalD0(t));
        double largest = 0;
        for (int k = 0; k + 1 < knots.Length; k++)
        {
            const int n = 16;
            double[] t = Enumerable.Range(0, n + 1).Select(i => knots[k] + (knots[k + 1] - knots[k]) * i / n).ToArray();
            double[] g = t.Select(Gap).ToArray();
            for (int i = 0; i <= n; i++)
            {
                largest = Math.Max(largest, g[i]);
                if (i > 0 && i < n && g[i] >= g[i - 1] && g[i] >= g[i + 1])
                {
                    double lo = t[i - 1], hi = t[i + 1];
                    for (int it = 0; it < 60; it++)
                    {
                        double m1 = hi - (hi - lo) * 0.618033988749895, m2 = lo + (hi - lo) * 0.618033988749895;
                        if (Gap(m1) < Gap(m2)) { lo = m1; } else { hi = m2; }
                    }
                    largest = Math.Max(largest, Gap((lo + hi) / 2));
                }
            }
        }
        return largest;
    }

    private static BSplineSurface Moved(BSplineSurface surface, Func<int, int, Point3D, Point3D> pole, Func<int, int, double, double> weight)
    {
        var poles = new NCollection_Array2<Point3D>(1, surface.UControlPointCount, 1, surface.VControlPointCount);
        var weights = new NCollection_Array2<double>(1, surface.UControlPointCount, 1, surface.VControlPointCount);
        for (int i = 1; i <= surface.UControlPointCount; i++)
        {
            for (int j = 1; j <= surface.VControlPointCount; j++)
            {
                poles[i, j] = pole(i, j, surface.Pole(i, j));
                weights[i, j] = weight(i, j, surface.Weight(i, j));
            }
        }
        var copy = (BSplineSurface)surface.Copy();
        for (int i = 1; i <= surface.UControlPointCount; i++)
        {
            for (int j = 1; j <= surface.VControlPointCount; j++)
            {
                copy.SetPole(i, j, poles[i, j], weights[i, j]);
            }
        }
        return copy;
    }

    [Fact]
    public void The_end_isolines_bound_covers_their_measured_distance()
    {
        var random = new Random(96801);
        foreach (double c in new[] { 0.7, 1.15, 1 + 1e-6, 1e-1, 3.0 })
        {
            BSplineSurface sphere = Sphere(c);
            // weights in one ratio: the same curve, the bound 0 but for rounding
            Assert.True(sphere.EndIsolinesApart(true) <= 1e-13, $"{c}: {sphere.EndIsolinesApart(true)}");
            Assert.True(MeasuredApart(sphere, true) <= 1e-13);
            // the poles' ends apart in V: not closed
            Assert.True(sphere.EndIsolinesApart(false) >= 10 - 1e-12);
            BSplineSurface torus = Torus(c, 1 / c);
            Assert.True(torus.EndIsolinesApart(true) <= 1e-13 && torus.EndIsolinesApart(false) <= 1e-13);
        }
        // moved last rows and weights no longer in one ratio: the bound at least the measured distance, every time
        for (int trial = 0; trial < 200; trial++)
        {
            double c = 0.5 + random.NextDouble();
            double move = Math.Pow(10, -9 + 8 * random.NextDouble());
            double skew = random.Next(3) == 0 ? 0 : Math.Pow(10, -10 + 9 * random.NextDouble());
            BSplineSurface torus = Moved(Torus(c, 1.0 / c), (i, j, p) => i == 9 ? new Point3D(p.X + move * random.NextDouble(), p.Y - move * random.NextDouble(), p.Z + move * random.NextDouble()) : p,
                                         (i, j, w) => i == 9 ? w * (1 + skew * random.NextDouble()) : w);
            double bound = torus.EndIsolinesApart(true), measured = MeasuredApart(torus, true);
            Assert.True(bound >= measured * (1 - 1e-9), $"trial {trial}: bound {bound} measured {measured}");
        }
    }

    [Fact]
    public void The_end_isolines_bound_holds_far_from_the_origin_and_with_weights_far_apart()
    {
        // Decision 99003: the bound computed upward from the end rows; 1e6 out, where a bound to nearest can lose its last
        // place, and with the end weights 6561 apart (c = 3), it still holds the dense measure, and a torus whose ends are
        // one curve still closes (under Precision::Confusion())
        var random = new Random(17);
        var shift = new Vector3D(1e6, -1e6, 1e6);
        foreach (var c in new[] { 0.7, 3.0 })
        {
            BSplineSurface far = Moved(Torus(c, 1 / c), (i, j, p) => p + shift, (i, j, w) => w);
            Assert.True(far.EndIsolinesApart(true) <= 1e-7, $"{c}: {far.EndIsolinesApart(true)}");
            // the measure evaluates the isolines 1e6 out, within a few hundred ulps there (1e-9): its own rounding
            Assert.True(far.EndIsolinesApart(true) + 1e-9 >= MeasuredApart(far, true));
        }
        for (int trial = 0; trial < 60; trial++)
        {
            double c = 0.5 + random.NextDouble();
            double move = Math.Pow(10, -9 + 8 * random.NextDouble());
            double skew = random.Next(3) == 0 ? 0 : Math.Pow(10, -10 + 9 * random.NextDouble());
            BSplineSurface torus = Moved(Torus(c, 1.0 / c), (i, j, p) => (i == 9 ? new Point3D(p.X + move * random.NextDouble(), p.Y - move * random.NextDouble(), p.Z + move * random.NextDouble()) : p) + shift,
                                         (i, j, w) => i == 9 ? w * (1 + skew * random.NextDouble()) : w);
            double bound = torus.EndIsolinesApart(true), measured = MeasuredApart(torus, true);
            Assert.True(bound + 1e-9 >= measured, $"trial {trial}: bound {bound} measured {measured}");
        }
    }

    [Theory]
    [InlineData(5e-8, true)]
    [InlineData(2e-7, false)]
    public void The_whole_face_on_a_surface_is_closed_only_where_its_ends_meet(double move, bool closed)
    {
        // the last row moved off the first: within Precision::Confusion() a seam, past it two edges (and the read says so)
        BSplineSurface sphere = Moved(Sphere(0.7), (i, j, p) => i == 9 && j == 3 ? new Point3D(p.X + move, p.Y, p.Z) : p, (i, j, w) => w);
        Shape face = global::Kerf.Engine.Construction.Library.LibraryMakeFace.WholeClosedWhereEndsMeet(sphere, 1e-7).InternalShape();
        int edges = Edges(face).Count(e => !Tool.Degenerated(e));
        Assert.Equal(closed ? 1 : 2, edges);
        // the plain whole face (OCCT's IsUClosed) is never closed with the end weights apart
        Shape plain = new MakeFace(sphere, 1e-7).InternalShape();
        Assert.Equal(2, Edges(plain).Count(e => !Tool.Degenerated(e)));
    }

    // ---- a solid that reads back open is said (decision 96802)

    private static string BoxStepWithoutAFace()
    {
        Shape box = Solid.Box(10, 20, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape;
        using var stream = new MemoryStream();
        Assert.True(Step.Write(box, stream).IsSuccess);
        string text = System.Text.Encoding.UTF8.GetString(stream.ToArray());
        // CLOSED_SHELL('',(#a,#b,...)): the first face left out of the shell
        var shell = System.Text.RegularExpressions.Regex.Match(text, @"CLOSED_SHELL\('',\((#\d+),");
        Assert.True(shell.Success);
        return text.Remove(shell.Groups[1].Index, shell.Groups[1].Length + 1);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_solid_whose_shell_reads_back_open_is_said(bool heal)
    {
        string text = BoxStepWithoutAFace();
        using var stream = new MemoryStream(System.Text.Encoding.UTF8.GetBytes(text));
        Result<ModelNode> read = Step.Read(stream, new StepReadOptions { Heal = heal });
        Assert.True(read.IsSuccess, read.Error?.Message);
        output.WriteLine(string.Join(" | ", read.Diagnostics.Select(d => d.Code + ": " + d.Message)));
        Diagnostic said = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.Contains("#", said.Message);
        Assert.True(said.TryGetValue("count", out double count));
        Assert.Equal(1, count);
    }

    [Fact]
    public void Closed_solids_read_back_without_the_warning()
    {
        foreach (Shape solid in new[]
                 {
                     Solid.Box(10, 20, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape,
                     Solid.Cylinder(2, 10, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape,
                     Solid.Sphere(3, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape,
                 })
        {
            foreach (bool heal in new[] { true, false })
            {
                (Result<ModelNode> read, Shape shape) = ThroughStep(solid, new StepReadOptions { Heal = heal });
                Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
                Assert.Single(shape.AllSolids());
            }
        }
    }

    // ---- voids (review 1): a void's shell left open is said, with the healing on and off

    private static string StepText(Shape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Step.Write(shape, stream).IsSuccess);
        return System.Text.Encoding.UTF8.GetString(stream.ToArray());
    }

    private static Result<ModelNode> ReadText(string text, bool heal)
    {
        using var stream = new MemoryStream(System.Text.Encoding.UTF8.GetBytes(text));
        Result<ModelNode> read = Step.Read(stream, new StepReadOptions { Heal = heal });
        Assert.True(read.IsSuccess, read.Error?.Message);
        return read;
    }

    private static Shape Hollow(Shape outer, Shape inner) => Kerf.Booleans.BooleanOperations.Cut([outer], [inner]).Value.Shape;

    [Fact]
    public void A_box_whose_void_shell_reads_back_open_is_said()
    {
        Shape box = Hollow(Solid.Box(20, 20, 20, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape,
                           Solid.Box(10, 10, 10, new Frame3D(new Point3D(5, 5, 5), Direction3D.D.Z)).Value.Shape);
        string text = StepText(box);
        Assert.Contains("BREP_WITH_VOIDS", text);
        foreach (bool heal in new[] { true, false })
        {
            // intact: no warning, 8000 − 1000
            Result<ModelNode> intact = ReadText(text, heal);
            Assert.DoesNotContain(intact.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
            Assert.Equal(7000, Volume(intact.Value.ToShape().Value), 1e-6);
        }
        // the void's shell (the CLOSED_SHELL an ORIENTED_CLOSED_SHELL refers to) without its first face: with the
        // healing on, the void was moved out as a loose open shell and the solid read 8000, unsaid
        var oriented = System.Text.RegularExpressions.Regex.Match(text, @"ORIENTED_CLOSED_SHELL\('',\*,(#\d+),");
        Assert.True(oriented.Success);
        var voidShell = System.Text.RegularExpressions.Regex.Match(text, oriented.Groups[1].Value + @"\s*=\s*CLOSED_SHELL\('',\((#\d+),");
        Assert.True(voidShell.Success);
        string broken = text.Remove(voidShell.Groups[1].Index, voidShell.Groups[1].Length + 1);
        foreach (bool heal in new[] { true, false })
        {
            Result<ModelNode> read = ReadText(broken, heal);
            output.WriteLine($"heal {heal}: " + string.Join(" | ", read.Diagnostics.Select(d => d.Code + ": " + d.Message)));
            Diagnostic said = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
            Assert.True(said.TryGetValue("count", out double count));
            Assert.Equal(1, count);
        }
    }

    [Fact]
    public void A_sphere_with_a_spherical_void_reads_back_without_the_warning()
    {
        Shape hollow = Hollow(Solid.Sphere(5, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape,
                              Solid.Sphere(2, new Frame3D(new Point3D(0.5, 0, 0), Direction3D.D.Z)).Value.Shape);
        string text = StepText(hollow);
        Assert.Contains("BREP_WITH_VOIDS", text);
        double volume = 4.0 / 3 * Math.PI * (125 - 8);
        foreach (bool heal in new[] { true, false })
        {
            Result<ModelNode> read = ReadText(text, heal);
            Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
            Shape shape = read.Value.ToShape().Value;
            Assert.Single(shape.AllSolids());
            Assert.Equal(volume, Volume(shape), 1e-8 * volume);
        }
    }
}
