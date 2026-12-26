// Review 2 of WFC: its repros, each right or refused for the right reason (decisions 3720, 3722)
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveReview2Tests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);
    private static Vector3D V(double x, double y, double z) => new(x, y, z);
    private static readonly Direction3D Z = new(0, 0, 1), X = new(1, 0, 0), Y = new(0, 1, 0);

    private static Face Plane(Point3D origin, Direction3D normal, Direction3D x, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(origin, normal, x)), (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static Face CylinderPart(Point3D origin, Direction3D axis, Direction3D x, double r, double a0, double a1, double v0, double v1) =>
        Face.FromSurface(new CylindricalSurface(new CoordinateSystem(origin, axis, x), r), (new Interval(a0, a1), new Interval(v0, v1))).Value;

    private static Face Sphere(Point3D center, double r) =>
        Face.FromSurface(new SphericalSurface(new CoordinateSystem(center, Z, X), r), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value;

    private static Edge Circle(Point3D center, Direction3D normal, double r) => ShapeFactory.Circle(new Circle3D(new Frame3D(center, normal), r)).Value;
    private static Edge Segment(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
    private static List<Point3D> Along(Edge edge, int n = 2000) => WireframeCurveReviewTests.Along(edge, n);

    private string Say<T>(string what, Result<T> r, long ms = -1)
    {
        string s = $"{what}: {(r.IsSuccess ? "success" : "FAILED")}{(ms >= 0 ? $" {ms} ms" : "")}; {string.Join(" | ", r.Diagnostics.Select(d => d.Code + ": " + d.Message))}";
        output.WriteLine(s);
        return s;
    }

    private static Face HoledTop(params (double X, double R)[] holes)
    {
        Part plate = new Box(100, 10, 2);
        foreach (var (x, r) in holes)
            plate -= new Cylinder(r, 10).Moved(Placement.Translation(V(x, 0, 0)));
        return plate.Faces().Where(f => Math.Abs(f.Center().Z - 1) < 1e-9).Single();
    }

    // ---- (1) F1's guarantee ----

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.0)]
    [InlineData(1.5)]
    [InlineData(2.0)]
    [InlineData(2.5)]
    [InlineData(3.0)]
    [InlineData(5.0)]
    [InlineData(20.0)]
    public void H1_holes_about_twice_the_tolerance(double times)
    {
        double tol = 1e-3, r = times * tol;
        var top = HoledTop((1.01, r));
        var w = Stopwatch.StartNew();
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1), Tolerance = tol });
        Say($"hole r = {times} tol", made, w.ElapsedMilliseconds);
        if (made.IsFailure)
            return;
        // Distance off the face over the hole: r − distance to its center, along x near it
        var (most, longest) = OffTheFace(made.Value.Edge, r, tol);
        output.WriteLine($"deviation {made.Value.Report.Deviation.Value:G3} exact {made.Value.Report.Exact}; furthest off the face {most:G3}; longest stretch more than tol off {longest:G3} ({longest / tol:G3} tol)");
        Assert.True(most <= Math.Max(made.Value.Report.Deviation.Value, tol), $"off the face by {most:G3}, more than the deviation {made.Value.Report.Deviation.Value:G3} and the tolerance");
        Assert.True(longest <= 2.5 * tol, $"off the face for {longest:G3}");
    }

    // The furthest off the face over the hole and the longest stretch more than tol off it, at 200,001 even places of the
    // curve's parameter over the stretch three radii either side of the hole's center (only its ends found by length: a
    // place by length costs a search)
    private static (double Most, double Longest) OffTheFace(Edge e, double r, double tol)
    {
        double X(double f) => e.PositionAt(Math.Clamp(f, 0, 1)).X;
        Assert.True(e.TryGetCurve(out var curve, out var range));
        double from = ParameterAt(curve, range, X((51.01 - 3 * r) / 100)), to = ParameterAt(curve, range, X((51.01 + 3 * r) / 100));
        const int n = 200000;
        double most = 0, run = 0, longest = 0, prev = double.NaN;
        for (int i = 0; i <= n; i++)
        {
            var q = curve.Evaluate(from + (to - from) * i / n);
            // The spacing is the check's reach: no wider than even places of length would give
            Assert.False(Math.Abs(q.X - prev) > 1.01 * 6 * r / n, $"a step of {Math.Abs(q.X - prev):G3}");
            double off = r - Math.Sqrt((q.X - 1.01) * (q.X - 1.01) + q.Y * q.Y);
            most = Math.Max(most, off);
            if (off > tol)
            {
                if (!double.IsNaN(prev))
                    run += Math.Abs(q.X - prev);
                longest = Math.Max(longest, run);
            }
            else
                run = 0;
            prev = q.X;
        }
        return (most, longest);
    }

    // The curve's parameter where it reaches an x (it runs along x, either way), by halving
    private static double ParameterAt(Curve3D curve, Interval range, double x)
    {
        double low = range.Minimum, high = range.Maximum;
        bool rising = curve.Evaluate(high).X > curve.Evaluate(low).X;
        for (int i = 0; i < 60; i++)
        {
            double middle = 0.5 * (low + high);
            if (curve.Evaluate(middle).X < x == rising)
                low = middle;
            else
                high = middle;
        }
        return 0.5 * (low + high);
    }

    [Fact]
    public void H1b_a_hole_of_three_times_tolerance_at_the_default_tolerance()
    {
        // The default is 1e-5 of the size now, about 1e-3 here (decision 3703): a hole of three times that
        var top = HoledTop((1.01, 3e-3));
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1) });
        Say("hole r 3e-4 at default tolerance", made);
        Assert.True(made.IsFailure);
    }

    [Theory]
    [InlineData(0.9, 50.0, 1.3, 50.0)]    // starts inside the hole: the curve starts at its rim
    [InlineData(-50.0, 1.0, -50.0, 0.7)]  // ends inside the hole
    [InlineData(1.31, 50.0, 1.31, 50.0)]  // starts just past its rim
    [InlineData(0.69, 50.0, 1.3, 50.0)]   // starts just before it, 0.01 of curve on the face first
    public void H2_holes_at_the_curves_ends(double x0, double x1, double from, double to)
    {
        var top = HoledTop((1.0, 0.3));
        var made = ProjectedCurve.Make(Segment(P(x0, 0, 5), P(x1, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1), Near = P(30, 0, 1) });
        Say($"from {x0} to {x1}", made);
        if (made.IsFailure)
            return;
        var e = made.Value.Edge;
        var r = made.Value.Report;
        output.WriteLine($"start {e.StartPoint()} end {e.EndPoint()} Start {r.Start:G6} End {r.End:G6} branches {r.Branches}");
        Assert.True(Math.Abs(e.StartPoint().X - from) < 1e-6 && Math.Abs(e.EndPoint().X - to) < 1e-6, $"{e.StartPoint()} {e.EndPoint()}");
        Assert.Equal((from - x0) / (x1 - x0), r.Start, 6);
        Assert.Equal((to - x0) / (x1 - x0), r.End, 6);
        Assert.True(Along(e, 5000).All(q => Math.Sqrt((q.X - 1) * (q.X - 1) + q.Y * q.Y) >= 0.3 - 1e-6));
    }

    [Fact]
    public void H3_many_small_holes()
    {
        var holes = Enumerable.Range(0, 20).Select(i => (-45.3 + 4.7 * i, 0.05)).ToArray();
        var top = HoledTop(holes);
        var w = Stopwatch.StartNew();
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1) });
        Say("20 holes", made, w.ElapsedMilliseconds);
        Assert.True(made.IsFailure);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, error.Code);
        // All 21 pieces, each shown as a wire that keeps off the holes
        Assert.True(error.TryGetValue("branches", out double count) && count == 21, count.ToString());
        foreach (var shape in error.Shapes.Skip(2))
            foreach (var edge in shape.SubShapes<Edge>())
                foreach (var q in Along(edge, 20))
                    Assert.True(holes.All(h => Math.Sqrt((q.X - h.Item1) * (q.X - h.Item1) + q.Y * q.Y) >= h.Item2 - 1e-6), $"a branch shown crosses a hole at {q}");
        Assert.Equal(23, error.Shapes.Length);
        w.Restart();
        var chosen = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1), Near = P(0.5, 0, 1) });
        Say("20 holes, near 0.5", chosen, w.ElapsedMilliseconds);
        Assert.True(chosen.IsSuccess);
        output.WriteLine($"{chosen.Value.Edge.StartPoint()} {chosen.Value.Edge.EndPoint()} branches {chosen.Value.Report.Branches}");
        Assert.Equal(21, chosen.Value.Report.Branches);
    }

    [Fact]
    public void H4_a_line_across_a_filleted_edge_onto_several_faces()
    {
        Part box = new Box(20, 20, 10);
        var rounded = Operations.Fillet(box, box.Edges().Where(e => e.Center().Z > 4.9 && Math.Abs(e.Center().X) > 9.9), 2);
        var faces = rounded.Value.Faces().Where(f => f.Center().Z > 4).ToList();
        var w = Stopwatch.StartNew();
        var made = ProjectedCurve.Make(Segment(P(-15, 0.3, 20), P(15, 0.3, 20)), faces, new ProjectionOptions { Direction = V(0, 0, -1) });
        Say($"across fillets ({faces.Count} faces)", made, w.ElapsedMilliseconds);
        Assert.True(made.IsSuccess);
        output.WriteLine($"{made.Value.Report}");
    }

    // ---- (2) F3: shallow crossings ----

    private static Face Saddle(double shift)
    {
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, shift * -5), P(10, y, y + shift * 5)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, shift * (x - 5)), P(x, 10, x + shift * (x - 5))));
        return Assert.Single(NetworkSurface.Make(sections, rails).Value.Faces());
    }

    [Theory]
    [InlineData(1e-5, null)]
    [InlineData(1e-6, null)]
    [InlineData(1e-5, 1e-6)]
    [InlineData(1e-6, 1e-6)]
    public void S1_saddle_and_plane_at_shallower_crossings(double k, double? tolerance)
    {
        double c = (1 - k) / 10;
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0, -c), new Direction3D(-0.1, -0.1, 1), new Direction3D(1, 0, 0.1))), (new Interval(-2, 14), new Interval(-2, 14))).Value;
        var w = Stopwatch.StartNew();
        var made = SectionCurve.Make(Saddle(0), plane, new SectionCurveOptions { Near = P(6, 6, 3), Tolerance = tolerance });
        Say($"k {k} tol {tolerance}", made, w.ElapsedMilliseconds);
        if (made.IsFailure)
            return;
        double worst = Along(made.Value.Edge, 20000).Max(q => Math.Abs((q.X - 1) * (q.Y - 1) - k) / Math.Sqrt((q.X - 1) * (q.X - 1) + (q.Y - 1) * (q.Y - 1)));
        var r = made.Value.Report;
        output.WriteLine($"deviation {r.Deviation.Value:G3} tolerance {r.AppliedTolerance.Value:G3}; plan distance to the true curve {worst:G3}");
        Assert.True(r.Deviation.Value >= 0.95 * worst, $"understated {r.Deviation.Value:G3} < {worst:G3}");
    }

    [Theory]
    [InlineData(1e-1)]
    [InlineData(1e-2)]
    [InlineData(3e-3)]
    [InlineData(1.2e-3)]
    public void S2_two_freeform_faces_crossing_shallowly(double e)
    {
        // z = x y / 10 and z = x y / 10 + e (x − 5): they meet on x = 5
        var w = Stopwatch.StartNew();
        var made = SectionCurve.Make(Saddle(0), Saddle(e));
        Say($"e {e}", made, w.ElapsedMilliseconds);
        if (made.IsFailure)
            return;
        double worst = Along(made.Value.Edge, 20000).Max(q => Math.Abs(q.X - 5));
        var r = made.Value.Report;
        output.WriteLine($"deviation {r.Deviation.Value:G3}; |x − 5| at most {worst:G3}; ends {made.Value.Edge.StartPoint()} {made.Value.Edge.EndPoint()}");
        Assert.True(r.Deviation.Value >= 0.95 * worst, $"understated {r.Deviation.Value:G3} < {worst:G3}");
    }

    [Fact]
    public void S3_saddle_and_tilted_saddle_crossing_curved()
    {
        // z = x y / 10 and z = x y / 10 + 0.002 ((x − 5)² ... ) can't be bilinear; use a sphere far away: z = xy/10 against a
        // large sphere grazing it, measured against both closed forms
        var sphere = Sphere(P(5, 5, 2.5 + 40), 40.0 + 1e-3);
        var w = Stopwatch.StartNew();
        var made = SectionCurve.Make(Saddle(0), sphere);
        Say("saddle and large sphere", made, w.ElapsedMilliseconds);
        if (made.IsFailure)
            return;
        output.WriteLine($"{made.Value.Report}");
    }

    // ---- (3) F2's rule: legitimate tangent sections ----

    [Theory]
    [InlineData(0)]   // seam at +y: away from the contact line
    [InlineData(1)]   // seam at −z: on the contact line
    public void T1_a_cylinder_lying_on_a_plane_with_its_seam_on_the_contact_line(int seamDown)
    {
        var xDir = seamDown == 1 ? new Direction3D(0, 0, -1) : Y;
        var cyl = CylinderPart(P(-3, 0, 1), X, xDir, 1, 0, 2 * Math.PI, 0, 6);
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, -5, 5), cyl);
        Say($"seam down {seamDown}", made);
        Assert.True(made.IsSuccess);
        Assert.All(Along(made.Value.Edge, 50), q => Assert.True(Math.Abs(q.Y) < 1e-9 && Math.Abs(q.Z) < 1e-9, q.ToString()));
    }

    [Fact]
    public void T2_a_cylinder_lying_along_a_planes_edge()
    {
        var cyl = CylinderPart(P(-3, 0, 1), X, Y, 1, 0, 2 * Math.PI, 0, 6);
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, 0, 5), cyl);
        Say("along the plane's edge", made);
        var near = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, 5e-5, 5), cyl);
        Say("5e-5 inside the plane's edge", near);
        var far = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, -1e-3, 5), cyl);
        Say("1e-3 past the plane's edge", far);
        Assert.True(far.IsSuccess);
        // 5e-5 inside the edge the face is trimmed, the kernel's section goes the section's way and its line is not the
        // closed form (its normals 3e-6 rad apart): refused for that, never as an overlap
        Assert.True(near.IsSuccess || !near.Diagnostics.Any(d => d.TryGetValue("overlap", out _)), "a tangent line 5e-5 inside the plane's edge is no overlap");
        Assert.False(made.Diagnostics.Any(d => d.TryGetValue("overlap", out _)), "a tangent line along the plane's edge is no overlap");
    }

    [Theory]
    [InlineData(-5.0, 5.0)]
    [InlineData(0.0, 5.0)]    // the cylinder's end circle is the tangent circle
    public void T3_a_sphere_in_a_cylinder_of_its_radius(double v0, double v1)
    {
        var made = SectionCurve.Make(Sphere(P(0, 0, 0), 1), CylinderPart(P(0, 0, 0), Z, X, 1, 0, 2 * Math.PI, v0, v1));
        Say($"sphere in cylinder {v0}..{v1}", made);
        if (made.IsSuccess)
            output.WriteLine($"{made.Value.Report}");
        Assert.False(made.Diagnostics.Any(d => d.TryGetValue("overlap", out _)), "a sphere tangent in a cylinder is no overlap");
    }

    [Fact]
    public void T4_a_cone_touching_a_plane_along_a_generator()
    {
        var cone = Face.FromSurface(new ConicalSurface(new CoordinateSystem(P(0, 0, 0), X, Y), Math.PI / 6, 1), (new Interval(0, 2 * Math.PI), new Interval(0, 4))).Value;
        // The cone's generator at angle 3π/2 (toward −z): lowest; a plane just under it
        var low = cone.AsSurface().Evaluate(1.5 * Math.PI, 2);
        output.WriteLine($"lowest generator point {low}");
        var made = SectionCurve.Make(cone, Plane(P(0, 0, low.Z), Z, X, -10, 10, -10, 10));
        Say("cone on a plane", made);
    }

    // ---- (3) overlaps still accepted? (4) wrong reason ----

    [Theory]
    [InlineData(0.5)]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    [InlineData(1e-6)]
    [InlineData(1e-8)]
    public void O1_coplanar_strips_and_corners(double width)
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        foreach (var (name, b) in new[]
                 {
                     ("strip", Plane(P(0, 0, 0), Z, X, 10 - width, 30, -10, 10)),
                     ("corner", Plane(P(0, 0, 0), Z, X, 10 - width, 30, 10 - width, 30)),
                     ("rotated", Plane(P(10 - width, 10 - width, 0), Z, new Direction3D(Math.Sqrt(0.5), Math.Sqrt(0.5), 0), 0, 20, -10, 10)),
                     ("inside", Plane(P(0, 0, 0), Z, X, 1, 1 + width, 1, 1 + width)),
                 })
        {
            var made = SectionCurve.Make(a, b);
            Say($"{name} {width}", made);
            Assert.True(made.IsFailure, $"{name} {width} accepted");
        }
    }

    [Fact]
    public void O2_coplanar_disc_overlapping_a_square()
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        var disc = ShapeFactory.FromWire(Wire.FromEdges([Circle(P(10.5, 0, 0), Z, 1)]).Value).Value;
        var made = SectionCurve.Make(a, disc);
        Say("disc lens", made);
        Assert.True(made.IsFailure);
    }

    [Fact]
    public void O3_cocylindrical_and_cospherical_bands()
    {
        foreach (double w in (double[])[0.1, 1e-3, 1e-5])
        {
            var c = SectionCurve.Make(CylinderPart(P(0, 0, 0), Z, X, 3, 0, 3, 0, 10), CylinderPart(P(0, 0, 0), Z, X, 3, 3 - w, 6, 0, 10));
            Say($"cylinder band {w}", c);
            var c2 = SectionCurve.Make(CylinderPart(P(0, 0, 0), Z, X, 3, 0, 3, 0, 10), CylinderPart(P(0, 0, 0), Z, X, 3, 0, 3, 10 - w, 20));
            Say($"cylinder axial band {w}", c2);
            var sA = Face.FromSurface(new SphericalSurface(new CoordinateSystem(P(0, 0, 0), Z, X), 2), (new Interval(0, 3), new Interval(-1, 1))).Value;
            var sB = Face.FromSurface(new SphericalSurface(new CoordinateSystem(P(0, 0, 0), Z, X), 2), (new Interval(3 - w, 6), new Interval(-1, 1))).Value;
            var s = SectionCurve.Make(sA, sB);
            Say($"sphere band {w}", s);
            Assert.True(c.IsFailure && c2.IsFailure && s.IsFailure);
        }
    }

    // ---- (5) time ----

    [TimingFact]
    [Trait("Category", "Timing")]
    public void Z_timings()
    {
        var cyl = CylinderPart(P(0, 0, -5), Z, X, 3, 0, 2 * Math.PI, 0, 10);
        var sphere = Sphere(P(0, 0, 0), 1);
        var cases = new (string, Func<bool>)[]
        {
            ("circle onto cylinder", () => ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 1), [cyl], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) }).IsSuccess),
            ("circle onto plane", () => ProjectedCurve.Make(Circle(P(1, 2, 5), Z, 2), [Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10)], new ProjectionOptions { Direction = V(0, 0, -1) }).IsSuccess),
            ("plane through sphere", () => SectionCurve.Make(Plane(P(0, 0, 0.5), Z, X, -5, 5, -5, 5), sphere).IsSuccess),
            ("two cylinders", () => SectionCurve.Make(CylinderPart(P(0, 0, -5), Z, X, 1, 0, 2 * Math.PI, 0, 10), CylinderPart(P(-5, 0, 0.3), X, Y, 2, 0, 2 * Math.PI, 0, 10), new SectionCurveOptions { Near = P(0, 1, 2) }).IsSuccess),
            ("saddle and sphere", () => SectionCurve.Make(Saddle(0), Sphere(P(5, 5, 2.5), 3)).IsSuccess),
            ("views line", () => SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Segment(P(-5, 0, -2.5), P(5, 0, 2.5)), V(0, 1, 0)).IsSuccess),
            ("views curved", () => SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Circle(P(0, 0, 0), Y, 2.5), V(0, 1, 0), new SectionCurveOptions { Near = P(0, 0, 3) }).IsSuccess),
        };
        foreach (var (name, run) in cases)
        {
            bool ok = run();
            var times = new List<double>();
            for (int i = 0; i < 7; i++)
            {
                var w = Stopwatch.StartNew();
                run();
                times.Add(w.Elapsed.TotalMilliseconds);
            }
            times.Sort();
            output.WriteLine($"{name}: ok {ok}, median {times[3]:F1} ms, min {times[0]:F1}");
        }
    }

    [Theory]
    [InlineData(1e-6)]
    [InlineData(1e-8)]
    public void O4_a_thin_coplanar_overlap_with_a_near_point(double width)
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        foreach (var (name, b, near) in new[]
                 {
                     ("strip", Plane(P(0, 0, 0), Z, X, 10 - width, 30, -10, 10), P(10, 0, 0)),
                     ("inside", Plane(P(0, 0, 0), Z, X, 1, 1 + width, 1, 1 + width), P(1, 1, 0)),
                 })
        {
            var made = SectionCurve.Make(a, b, new SectionCurveOptions { Near = near });
            Say($"{name} {width} near", made);
            if (made.IsSuccess)
                output.WriteLine($"{made.Value.Edge.StartPoint()} {made.Value.Edge.EndPoint()} {made.Value.Report}");
            Assert.True(made.IsFailure, $"{name} {width} accepted");
        }
    }
}
