// Review 1 of WFC: its repros, each now right or refused loudly (decisions 3720, 3721, 3722, 3724)
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveReviewTests(ITestOutputHelper output)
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

    // Points of the edge from its start to its end, no farther apart than n even lengths of it are: even places of its curve's
    // parameter (a place by length costs a search), those of a longer step filled in between
    internal static List<Point3D> Along(Edge edge, int n = 2000)
    {
        Assert.True(edge.TryGetCurve(out var curve, out var range));
        double step = edge.Length / n;
        var points = new List<Point3D> { curve.Evaluate(range.Minimum) };
        void To(double from, double to, Point3D end)
        {
            double middle = 0.5 * (from + to);
            if (points[^1].DistanceTo(end) > step && middle > from && middle < to)
            {
                To(from, middle, curve.Evaluate(middle));
                To(middle, to, end);
                return;
            }
            points.Add(end);
        }
        double At(int i) => i == n ? range.Maximum : range.Minimum + range.Length * i / n;
        for (int i = 0; i < n; i++)
            To(At(i), At(i + 1), curve.Evaluate(At(i + 1)));
        if (points[0].DistanceTo(edge.StartPoint()) > points[^1].DistanceTo(edge.StartPoint()))
            points.Reverse();
        return points;
    }

    private static string Codes<T>(Result<T> r) => string.Join(", ", r.Diagnostics.Select(d => d.Code.ToString()));

    private void Say<T>(string what, Result<T> r)
    {
        output.WriteLine($"{what}: success {r.IsSuccess}; {string.Join(" | ", r.Diagnostics.Select(d => d.Code + ": " + d.Message))}");
    }

    // ---- Gaps between samples ----

    // The top face of a 100 x 10 x 2 plate with a hole of radius 0.3 at x = 1 (between the start samples at 0 and 3.125)
    private static Face HoledTop()
    {
        Part plate = new Box(100, 10, 2) - new Cylinder(0.3, 10).Moved(Placement.Translation(V(1, 0, 0)));
        return plate.Faces().Where(f => Math.Abs(f.Center().Z - 1) < 1e-9).Single();
    }

    [Fact]
    public void R1_a_line_across_a_small_hole_projected_along_z_is_not_joined_across_it()
    {
        var top = HoledTop();
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1) });
        Say("hole along z", made);
        if (made.IsSuccess)
        {
            var r = made.Value.Report;
            output.WriteLine($"deviation {r.Deviation.Value:G3} exact {r.Exact} branches {r.Branches} start {r.Start} end {r.End}");
            int over = Along(made.Value.Edge, 20000).Count(q => Math.Sqrt((q.X - 1) * (q.X - 1) + q.Y * q.Y) < 0.29);
            output.WriteLine($"points of the curve made over the hole: {over}");
        }
        // The true projection is two separate pieces either side of the hole: refused without Near
        Assert.True(made.IsFailure, "joined across the hole");
        Assert.Equal(ModelingDiagnostics.IntersectionCount, made.Diagnostics.First(d => d.IsError).Code);
        // Chosen, the piece before the hole ends at its rim, x = 0.7
        var left = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top], new ProjectionOptions { Direction = V(0, 0, -1), Near = P(-20, 0, 1) });
        Assert.True(left.IsSuccess, Codes(left));
        output.WriteLine($"left piece ends at {left.Value.Edge.EndPoint()}, End {left.Value.Report.End}");
        Assert.True(Math.Abs(left.Value.Edge.EndPoint().X - 0.7) < 1e-6, left.Value.Edge.EndPoint().ToString());
        Assert.Equal(0.507, left.Value.Report.End, 6);
    }

    [Fact]
    public void R1b_a_line_across_a_small_hole_projected_square_is_not_joined_across_it()
    {
        var top = HoledTop();
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 5), P(50, 0, 5)), [top]);
        Say("hole square", made);
        if (made.IsSuccess)
            output.WriteLine($"deviation {made.Value.Report.Deviation.Value:G3} exact {made.Value.Report.Exact} branches {made.Value.Report.Branches}");
        Assert.True(made.IsFailure, "joined across the hole");
        Assert.Equal(ModelingDiagnostics.IntersectionCount, made.Diagnostics.First(d => d.IsError).Code);
    }

    [Fact]
    public void R2_a_line_across_a_small_boss_projected_along_z_climbs_it()
    {
        Part plate = new Box(100, 10, 2) + new Cylinder(0.3, 4, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(V(1, 0, 0)));
        var faces = plate.Faces().Where(f => f.Center().Z > 0.5).ToList();
        output.WriteLine($"{faces.Count} faces");
        var made = ProjectedCurve.Make(Segment(P(-50, 0, 10), P(50, 0, 10)), faces, new ProjectionOptions { Direction = V(0, 0, -1) });
        Say("boss along z", made);
        if (made.IsSuccess)
        {
            var r = made.Value.Report;
            double top = Along(made.Value.Edge, 20000).Max(q => q.Z);
            output.WriteLine($"deviation {r.Deviation.Value:G3} exact {r.Exact} branches {r.Branches} highest z {top}");
            // The boss top is at z = 4: the true projection is there over the boss
            Assert.True(top > 3.9 || r.Deviation.Value >= 2.9, $"curve stays on the plate (top {top}) with deviation {r.Deviation.Value} claimed");
        }
    }

    // ---- Overlaps smaller than the grid ----

    [Fact]
    public void R3_two_coplanar_faces_overlapping_in_a_thin_strip_are_refused_not_given_a_boundary()
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        var b = Plane(P(0, 0, 0), Z, X, 9.5, 30, -10, 10);
        var made = SectionCurve.Make(a, b);
        Say("coplanar strip", made);
        if (made.IsSuccess)
            output.WriteLine($"edge {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()} exact {made.Value.Report.Exact}");
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.IntersectionTangent, made.Diagnostics.First(d => d.IsError).Code);
    }

    [Fact]
    public void R3b_two_coplanar_faces_overlapping_in_a_small_square_are_refused()
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        var b = Plane(P(0, 0, 0), Z, X, 9.5, 30, 9.5, 30);
        var made = SectionCurve.Make(a, b);
        Say("coplanar corner", made);
        if (made.IsSuccess)
            output.WriteLine($"edge {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()} exact {made.Value.Report.Exact}");
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.IntersectionTangent, made.Diagnostics.First(d => d.IsError).Code);
    }

    [Fact]
    public void R3c_two_cocylindrical_faces_overlapping_in_a_thin_band_are_refused()
    {
        var a = CylinderPart(P(0, 0, 0), Z, X, 3, 0, 3, 0, 10);
        var b = CylinderPart(P(0, 0, 0), Z, X, 3, 2.9, 6, 0, 10);
        var made = SectionCurve.Make(a, b);
        Say("co-cylindrical band", made);
        if (made.IsSuccess)
            output.WriteLine($"edge {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()} exact {made.Value.Report.Exact}");
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.IntersectionTangent, made.Diagnostics.First(d => d.IsError).Code);
    }

    // ---- Near tangent ----

    [Theory]
    [InlineData(1e-9)]
    [InlineData(1e-7)]
    [InlineData(-1e-9)]
    [InlineData(-1e-7)]
    [InlineData(-1e-5)]
    public void R4_a_cylinder_near_tangent_to_a_plane(double gap)
    {
        // Positive gap: apart; negative: cutting it in two lines y = ±sqrt(2 |gap|)
        var cyl = CylinderPart(P(-3, 0, 1 + gap), X, Y, 1, 0, 2 * Math.PI, 0, 6);
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, -5, 5), cyl);
        Say($"gap {gap}", made);
        if (made.IsSuccess)
        {
            var r = made.Value.Report;
            var pts = Along(made.Value.Edge, 200);
            double trueY = gap < 0 ? Math.Sqrt(2 * -gap - gap * gap) : 0;
            double worst = pts.Max(q => Math.Max(Math.Abs(q.Z), Math.Abs(Math.Abs(q.Y) - trueY)));
            output.WriteLine($"deviation {r.Deviation.Value:G3} exact {r.Exact} branches {r.Branches}; y {pts[0].Y:G3}; true |y| {trueY:G3}; off the true curve {worst:G3}");
            Assert.True(r.Deviation.Value >= worst, $"understated: {r.Deviation.Value} vs {worst}");
        }
    }

    // ---- Shallow crossing: distance to the surfaces understates the distance to the true curve ----

    [Fact]
    public void R5_a_shallow_crossing_section_reports_its_distance_from_the_true_curve()
    {
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var face = Assert.Single(NetworkSurface.Make(sections, rails).Value.Faces());
        var fails = new List<double>();
        var bad = new List<string>();
        foreach (double k in (double[])[1e-2, 1e-3, 1e-4])
        {
            // The plane z = 0.1 x + 0.1 y − c meets z = x y / 10 where (x − 1)(y − 1) = k
            double c = (1 - k) / 10;
            var n = new Direction3D(-0.1, -0.1, 1);
            var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0, -c), n, new Direction3D(1, 0, 0.1))), (new Interval(-2, 14), new Interval(-2, 14))).Value;
            var made = SectionCurve.Make(face, plane, new SectionCurveOptions { Near = P(6, 6, 3) });
            Say($"k {k}", made);
            if (!made.IsSuccess)
                continue;

            var r = made.Value.Report;
            double worst = 0, onSurf = 0, onPlane = 0;
            foreach (var q in Along(made.Value.Edge, 4000))
            {
                // Plan distance to the hyperbola (x − 1)(y − 1) = k by Newton along the gradient
                double x = q.X, y = q.Y;
                for (int i = 0; i < 30; i++)
                {
                    double g = (x - 1) * (y - 1) - k, gx = y - 1, gy = x - 1, gg = gx * gx + gy * gy;
                    x -= g * gx / gg;
                    y -= g * gy / gg;
                }
                // The plan distance alone: a lower bound of the distance in space
                worst = Math.Max(worst, Math.Sqrt((q.X - x) * (q.X - x) + (q.Y - y) * (q.Y - y)));
                onSurf = Math.Max(onSurf, Math.Abs(q.Z - q.X * q.Y / 10) / Math.Sqrt(1 + (q.X * q.X + q.Y * q.Y) / 100));
                onPlane = Math.Max(onPlane, Math.Abs(q.Z - (0.1 * q.X + 0.1 * q.Y - c)) / Math.Sqrt(1.02));
            }
            output.WriteLine($"k {k}: deviation {r.Deviation.Value:G3} exact {r.Exact} branches {r.Branches}; off the surface {onSurf:G3}, the plane {onPlane:G3}; plan distance to the true curve {worst:G3}; ends {made.Value.Edge.StartPoint()} {made.Value.Edge.EndPoint()}");
            if (r.Deviation.Value < worst)
                bad.Add($"k {k}: {r.Deviation.Value:G3} reported, {worst:G3} found");
        }
        Assert.True(bad.Count == 0, string.Join("; ", bad));
    }

    // ---- Near the silhouette ----

    [Theory]
    [InlineData(3.0)]
    [InlineData(2.9999)]
    public void R6_a_line_projected_up_to_a_cylinders_silhouette_reports_its_deviation(double half)
    {
        var cyl = CylinderPart(P(0, 0, -5), Z, X, 3, 0, 2 * Math.PI, 0, 10);
        var made = ProjectedCurve.Make(Segment(P(-half, 10, 0.5), P(half, 10, 0.5)), [cyl], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) });
        Say($"half {half}", made);
        if (!made.IsSuccess)
            return;
        var r = made.Value.Report;
        // Distance to the true front arc: the point at the same x, y = sqrt(9 − x²), z = 0.5 bounds it above; the circle's
        // radius error bounds it below
        double worst = Along(made.Value.Edge, 20000).Max(q => Math.Max(Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 3), Math.Abs(q.Z - 0.5)));
        output.WriteLine($"deviation {r.Deviation.Value:G3} found {worst:G3} pieces {r.Pieces} start {r.Start} end {r.End} branches {r.Branches} ends {made.Value.Edge.StartPoint()} {made.Value.Edge.EndPoint()}");
        Assert.True(r.Deviation.Value >= worst, $"understated {r.Deviation.Value:G3} < {worst:G3}");
    }

    // ---- Time limits ----

    [Fact]
    public void R7_any_time_limit_ends_in_success_or_the_limit_reached()
    {
        // Under Cancellation.Within (decision 3694; the curves have no time option of their own, 3695): every call either
        // makes its curve or throws TimeLimitExceededException, never a refusal for the time
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var face = Assert.Single(NetworkSurface.Make(sections, rails).Value.Faces());
        var sphere = Sphere(P(5, 5, 2.5), 3);
        var cyl = CylinderPart(P(0, 0, -5), Z, X, 3, 0, 2 * Math.PI, 0, 10);
        var seen = new Dictionary<string, int>();
        for (int ms = 1; ms <= 60; ms += 1)
        {
            var t = TimeSpan.FromMilliseconds(ms) + TimeSpan.FromTicks(ms * 37 % 9000);
            static (bool Ok, string Said) Of<T>(Result<T> r) => (r.IsSuccess, string.Join("; ", r.Diagnostics));
            foreach (var (name, make) in new (string, Func<(bool Ok, string Said)>)[]
            {
                ("section", () => Of(SectionCurve.Make(face, sphere, new SectionCurveOptions()))),
                ("projection", () => Of(ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 2.9), [cyl], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) }))),
                ("views", () => Of(SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 0, 0), Y), 2.5)).Value, V(0, 1, 0),
                                                          new SectionCurveOptions { Near = P(0, 0, 3) }))),
            })
            {
                string key;
                using (Kerf.Cancellation.Within(t))
                {
                    try
                    {
                        var made = make();
                        Assert.True(made.Ok, made.Said);
                        key = $"{name}: ok";
                    }
                    catch (TimeLimitExceededException stopped)
                    {
                        Assert.Equal(t, stopped.Limit);
                        key = $"{name}: limit reached";
                    }
                }
                seen[key] = seen.GetValueOrDefault(key) + 1;
            }
        }
        foreach (var (k, n) in seen)
            output.WriteLine($"{k}: {n}");
    }

    // ---- Two views ----

    [Fact]
    public void R8_a_second_view_line_along_its_own_direction_is_an_argument_error_or_a_loud_failure()
    {
        // The second view's line seen end on: its sweep is a line, no surface
        var ex = Record.Exception(() =>
        {
            var r = SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Segment(P(0, 0, -5), P(0, 5, -5)), V(0, 1, 0));
            Say("end-on line", r);
        });
        output.WriteLine(ex?.GetType().FullName + ": " + ex?.Message);
        Assert.True(ex is ArgumentException && ex.Message.Contains("end on", StringComparison.Ordinal), ex?.ToString());
    }

    [Fact]
    public void R8b_a_second_view_circle_seen_edge_on()
    {
        // The circle in the xy plane seen along y: its sweep folds back on itself
        var ex = Record.Exception(() =>
        {
            var r = SectionCurve.FromViews(Segment(P(-3, -3, 0.5), P(3, 3, 0.5)), V(0, 0, 1), Circle(P(0, 0, 0), Z, 2), V(0, 1, 0));
            Say("edge-on circle", r);
            if (r.IsSuccess)
                output.WriteLine($"{r.Value.Report} from {r.Value.Edge.StartPoint()} to {r.Value.Edge.EndPoint()}");
        });
        output.WriteLine(ex?.GetType().FullName + ": " + ex?.Message);
        Assert.True(ex is null or ArgumentException, ex?.ToString());
    }

    [Fact]
    public void R9_curved_second_views_cost_and_truth()
    {
        // Plan circle r = 2 about z; elevation (seen along y) a circle r = 2.5 in the xz plane: x² + z² = 6.25 on x² + y² = 4
        var w = Stopwatch.StartNew();
        var made = SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Circle(P(0, 0, 0), Y, 2.5), V(0, 1, 0),
                                          new SectionCurveOptions { Near = P(0, 0, 3) });
        output.WriteLine($"{w.ElapsedMilliseconds} ms");
        Say("curved views", made);
        Assert.True(made.IsSuccess);
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge, 4000).Max(q => Math.Max(Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 2), Math.Abs(Math.Sqrt(q.X * q.X + q.Z * q.Z) - 2.5)));
        output.WriteLine($"deviation {r.Deviation.Value:G3} found {worst:G3} branches {r.Branches} pieces {r.Pieces}");
        Assert.True(r.Deviation.Value >= worst);
        Assert.True(Along(made.Value.Edge).All(q => q.Z > 0));
    }

    [Fact]
    public void R10_two_views_overlapping_in_part_say_the_curve_is_shortened()
    {
        // Plan: x from -5 to 5 on y = 0; elevation: x from -2 to 2, z = x / 2. The two-view curve spans x from -2 to 2 only
        var made = SectionCurve.FromViews(Segment(P(-5, 0, 0), P(5, 0, 0)), V(0, 0, 1), Segment(P(-2, 0, -1), P(2, 0, 1)), V(0, 1, 0));
        Say("part overlap", made);
        Assert.True(made.IsSuccess);
        output.WriteLine($"{made.Value.Report} from {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()}");
        // The report says the curve covers x from -2 to 2 of the plan's -5 to 5
        Assert.Equal(0.3, made.Value.Report.Start!.Value, 6);
        Assert.Equal(0.7, made.Value.Report.End!.Value, 6);
    }

    [Fact]
    public void R5b_a_shallow_crossing_section_asked_within_1e_6_is_not_26e_6_off()
    {
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var face = Assert.Single(NetworkSurface.Make(sections, rails).Value.Faces());
        double k = 1e-4, c = (1 - k) / 10;
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0, -c), new Direction3D(-0.1, -0.1, 1), new Direction3D(1, 0, 0.1))), (new Interval(-2, 14), new Interval(-2, 14))).Value;
        var made = SectionCurve.Make(face, plane, new SectionCurveOptions { Near = P(6, 6, 3), Tolerance = 1e-6 });
        Say("k 1e-4 at 1e-6", made);
        if (made.IsFailure)
            return;
        // Plan distance from the hyperbola (x − 1)(y − 1) = k, to first order: |g| / |grad g|
        double worst = Along(made.Value.Edge, 4000).Max(q => Math.Abs((q.X - 1) * (q.Y - 1) - k) / Math.Sqrt((q.X - 1) * (q.X - 1) + (q.Y - 1) * (q.Y - 1)));
        output.WriteLine($"deviation {made.Value.Report.Deviation.Value:G3}, plan distance to the true curve {worst:G3}");
        // Asked tighter than the section reaches but within the default it is given, said (decision 3703), and its report
        // states at least what it reached: never a curve said within 1e-6 that is 2.6e-5 off
        if (made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.CurveToleranceUnmet) is { } unmet)
        {
            Assert.True(made.Value.Report.Deviation.Value >= 0.9 * worst, $"states {made.Value.Report.Deviation.Value:G3} for {worst:G3}");
            Assert.True(unmet.TryGetValue("default", out double byDefault) && worst <= byDefault);
            return;
        }
        Assert.True(worst <= 1e-6, $"accepted within 1e-6 but {worst:G3} from the true section");
    }
}
