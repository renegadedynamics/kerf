// ProjectedCurve and SectionCurve (decisions 94701 to 94705). Every expected figure is worked out here from closed forms
// (a circle, a cylinder, a sphere, a plane), and every result is checked by evaluating the edge made at points of its own,
// never through the code's report alone.
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);
    private static Vector3D V(double x, double y, double z) => new(x, y, z);
    private static readonly Direction3D Z = new(0, 0, 1), X = new(1, 0, 0), Y = new(0, 1, 0);

    private static Face Plane(Point3D origin, Direction3D normal, Direction3D x, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(origin, normal, x)), (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static Face Cylinder(Point3D origin, Direction3D axis, Direction3D x, double r, double v0, double v1) =>
        Face.FromSurface(new CylindricalSurface(new CoordinateSystem(origin, axis, x), r), (new Interval(0, 2 * Math.PI), new Interval(v0, v1))).Value;

    private static Face Sphere(Point3D center, double r) =>
        Face.FromSurface(new SphericalSurface(new CoordinateSystem(center, Z, X), r), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value;

    private static Edge Circle(Point3D center, Direction3D normal, double r) => ShapeFactory.Circle(new Circle3D(new Frame3D(center, normal), r)).Value;

    private static Edge Segment(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    // The edge's points at n + 1 fractions of its length
    private static List<Point3D> Along(Edge edge, int n = 400) => [.. Enumerable.Range(0, n + 1).Select(i => edge.PositionAt((double)i / n))];

    private static string Codes<T>(Result<T> r) => string.Join(", ", r.Diagnostics.Select(d => d.Code.ToString()));

    // ---- ProjectedCurve along a direction ----

    [Fact]
    public void A_circle_projected_down_onto_a_plane_is_the_same_circle_on_it_measured_and_warned_as_a_fit()
    {
        var made = ProjectedCurve.Make(Circle(P(1, 2, 5), Z, 2), [Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10)], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsSuccess, Codes(made));
        var curve = made.Value;
        double worst = Along(curve.Edge).Max(q => Math.Max(Math.Abs(q.Z), Math.Abs((q - P(1, 2, 0)).Magnitude - 2)));
        output.WriteLine($"deviation {curve.Report.Deviation.Value:G3} (measured here {worst:G3}), tolerance {curve.Report.AppliedTolerance.Value:G3}, pieces {curve.Report.Pieces}");
        Assert.True(worst <= curve.Report.AppliedTolerance.Value, $"{worst}");
        Assert.True(curve.Report.Deviation.Value <= curve.Report.AppliedTolerance.Value);
        // Only the largest few peaks refined, not every input span: at least (decision 97601)
        Assert.Equal(FigureBasis.AtLeast, curve.Report.Deviation.Basis);
        // The default: 1e-5 of the size (about 28), no longer capped at 1e-4 (decision 97804)
        Assert.Equal(ToleranceTerm.Feature, curve.Report.AppliedTolerance.Term);
        Assert.InRange(curve.Report.AppliedTolerance.Value, 2e-4, 4e-4);
        Assert.True(curve.Edge.IsClosed);
        Assert.Equal((0.0, 1.0), (curve.Report.Start, curve.Report.End));
        Assert.Equal(1, curve.Report.Branches);
        Assert.False(curve.Report.Exact);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.CurveApproximate);
        Assert.True(warning.TryGetValue("deviation", out double said) && said == curve.Report.Deviation.Value);
    }

    [Fact]
    public void A_line_projected_onto_a_plane_is_exact_and_not_warned()
    {
        var made = ProjectedCurve.Make(Segment(P(-3, 1, 4), P(3, 2, 7)), [Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10)], new ProjectionOptions { Direction = V(0, 0, 1) });
        Assert.True(made.IsSuccess, Codes(made));
        Assert.True(made.Value.Report.Exact);
        Assert.Empty(made.Diagnostics);
        Assert.True((made.Value.Edge.StartPoint() - P(-3, 1, 0)).Magnitude < 1e-12);
        Assert.True((made.Value.Edge.EndPoint() - P(3, 2, 0)).Magnitude < 1e-12);
    }

    [Fact]
    public void A_line_running_off_the_face_is_cut_where_the_face_ends_and_the_report_says_where()
    {
        // From x = -10 to 10 over a face from x = -5 to 5: the middle half
        var made = ProjectedCurve.Make(Segment(P(-10, 0, 3), P(10, 0, 3)), [Plane(P(0, 0, 0), Z, X, -5, 5, -1, 1)], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        Assert.Equal(0.25, r.Start, 9);
        Assert.Equal(0.75, r.End, 9);
        Assert.True((made.Value.Edge.StartPoint() - P(-5, 0, 0)).Magnitude < 1e-8, made.Value.Edge.StartPoint().ToString());
        Assert.True((made.Value.Edge.EndPoint() - P(5, 0, 0)).Magnitude < 1e-8, made.Value.Edge.EndPoint().ToString());
    }

    [Fact]
    public void A_line_projected_across_a_cylinder_meets_it_twice_and_is_refused_unless_a_near_point_chooses()
    {
        // The cylinder r = 3 about the x axis; a line above it, along x, projected along z meets its top and its bottom
        var cylinder = Cylinder(P(-5, 0, 0), X, Y, 3, 0, 10);
        var line = Segment(P(-2, 0, 10), P(2, 0, 10));
        var refused = ProjectedCurve.Make(line, [cylinder], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(refused.IsFailure);
        var error = Assert.Single(refused.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, error.Code);
        Assert.True(error.TryGetValue("branches", out double branches) && branches == 2);
        Assert.Equal(4, error.Shapes.Length);   // the curve, the face, and the two curves found

        foreach (double side in (double[])[1, -1])
        {
            var chosen = ProjectedCurve.Make(line, [cylinder], new ProjectionOptions { Direction = V(0, 0, -1), Near = P(0, 0, 5 * side) });
            Assert.True(chosen.IsSuccess, Codes(chosen));
            Assert.Equal(2, chosen.Value.Report.Branches);
            Assert.All(Along(chosen.Value.Edge), q => Assert.True(Math.Abs(q.Z - 3 * side) < 1e-9 && Math.Abs(q.Y) < 1e-9, q.ToString()));
        }
    }

    [Fact]
    public void A_circle_projected_onto_a_cylinder_follows_its_closed_form_all_round()
    {
        // A circle r = 1 about (0, 10, 0) in the xz plane, projected along -y onto the cylinder x² + y² = 9 about z: the front,
        // y = √(9 − x²), at x = cos θ, z = sin θ; the back is the other branch
        var cylinder = Cylinder(P(0, 0, -5), Z, X, 3, 0, 10);
        var made = ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 1), [cylinder], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        Assert.Equal(2, r.Branches);
        Assert.True(made.Value.Edge.IsClosed);
        double worst = 0;
        foreach (var q in Along(made.Value.Edge))
            worst = Math.Max(worst, Math.Max(Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 3), Math.Abs(Math.Sqrt(q.X * q.X + q.Z * q.Z) - 1)));
        output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}, pieces {r.Pieces}");
        Assert.True(worst <= r.AppliedTolerance.Value, $"{worst}");
        Assert.True(Along(made.Value.Edge).All(q => q.Y > 0));
    }

    [Fact]
    public void A_line_across_a_ridge_of_two_faces_bends_at_the_ridge_exactly()
    {
        // A roof z = 5 − |x|: two planes meeting along the y axis at z = 5
        double s = Math.Sqrt(0.5);
        var left = Plane(P(0, 0, 5), new Direction3D(-s, 0, s), Y, -1, 1, 0, 5 / s);    // x ≤ 0 side
        var right = Plane(P(0, 0, 5), new Direction3D(s, 0, s), Y, -1, 1, -5 / s, 0);
        var made = ProjectedCurve.Make(Segment(P(-4, 0.5, 20), P(4, 0.5, 20)), [left, right], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        output.WriteLine($"deviation {r.Deviation.Value:G3}, pieces {r.Pieces}, start {made.Value.Edge.StartPoint()}, end {made.Value.Edge.EndPoint()}");
        Assert.Equal(2, r.Pieces);
        Assert.True(r.Exact);
        Assert.All(Along(made.Value.Edge), q => Assert.True(Math.Abs(q.Z - (5 - Math.Abs(q.X))) < 1e-8 && Math.Abs(q.Y - 0.5) < 1e-9, q.ToString()));
        Assert.True((made.Value.Edge.PositionAt(0.5) - P(0, 0.5, 5)).Magnitude < 1e-8);
    }

    [Fact]
    public void A_curve_whose_projection_misses_the_faces_is_refused()
    {
        var made = ProjectedCurve.Make(Circle(P(50, 0, 5), Z, 2), [Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10)], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.ProjectionMisses, Assert.Single(made.Diagnostics, d => d.IsError).Code);
        Assert.Throws<ModelingException>(() => new ProjectedCurve(Circle(P(50, 0, 5), Z, 2), [Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10)], new ProjectionOptions { Direction = V(0, 0, -1) }));
    }

    [Fact]
    public void A_wire_with_a_corner_keeps_its_corner_on_the_cylinder()
    {
        // Two lines meeting at (0, 0, 10) at a right angle in plan, projected down onto the cylinder r = 3 about x: z = √(9 − y²)
        var wire = Wire.FromEdges([Segment(P(-2, -2, 10), P(0, 0, 10)), Segment(P(0, 0, 10), P(2, -2, 10))]).Value;
        var made = ProjectedCurve.Make(wire, [Cylinder(P(-5, 0, 0), X, Y, 3, 0, 10)], new ProjectionOptions { Direction = V(0, 0, -1), Near = P(0, 0, 5) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge).Max(q => Math.Abs(q.Z - Math.Sqrt(9 - q.Y * q.Y)));
        output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}, pieces {r.Pieces}");
        Assert.Equal(2, r.Pieces);
        Assert.True(worst <= r.AppliedTolerance.Value);
        // The corner is where it was, on the cylinder's top
        Assert.True(Along(made.Value.Edge).Min(q => (q - P(0, 0, 3)).Magnitude) < 1e-9);
    }

    [Fact]
    public void A_closed_curve_running_off_the_face_through_its_own_start_is_one_arc_across_its_start()
    {
        // The circle r = 2 about (-4, 0, 5) starts at (-2, 0, 5), inside the face x from -5 to 5; it runs off at x = -5
        var made = ProjectedCurve.Make(Circle(P(-4, 0, 5), Z, 2), [Plane(P(0, 0, 0), Z, X, -5, 5, -5, 5)], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        Assert.Equal(1, r.Branches);
        // The arc kept is where x ≥ -5: cos θ ≥ -1/2, θ from -120° to 120°: it starts at 240° of the turn and runs on through
        // the circle's start to 120°, so its start is further along than its end
        Assert.Equal(2.0 / 3, r.Start, 6);
        Assert.Equal(1.0 / 3, r.End, 6);
        Assert.True(Math.Abs(made.Value.Edge.StartPoint().X + 5) < 1e-8 && Math.Abs(made.Value.Edge.EndPoint().X + 5) < 1e-8);
        Assert.True(Math.Abs(made.Value.Edge.Length - 2 * (4 * Math.PI / 3)) < 1e-4);
        Assert.True(made.Value.Edge.PositionAt(0.5).X > -2.001);
    }

    [Fact]
    public void A_circle_wider_than_a_cylinder_falls_into_four_arcs_each_ending_at_the_silhouette()
    {
        // The circle r = 4 about (0, 10, 0) in the xz plane, along -y onto the cylinder r = 3 about z: where |x| < 3, front and
        // back, above and below: four curves. Near the front top, the arc y = √(9 − x²), z = √(16 − x²)
        var cylinder = Cylinder(P(0, 0, -5), Z, X, 3, 0, 10);
        var circle = Circle(P(0, 10, 0), Y, 4);
        var refused = ProjectedCurve.Make(circle, [cylinder], new ProjectionOptions { Direction = V(0, -1, 0) });
        output.WriteLine(string.Join("; ", refused.Diagnostics.Select(d => d.Message)));
        foreach (var shape in refused.Diagnostics.SelectMany(d => d.Shapes).Skip(2))
            output.WriteLine(shape.Type == ShapeKind.Wire ? $"{((Wire)shape).StartPoint()} to {((Wire)shape).EndPoint()}" : shape.Type.ToString());
        Assert.True(refused.IsFailure);
        var error = Assert.Single(refused.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, error.Code);
        Assert.True(error.TryGetValue("branches", out double n) && n == 4, n.ToString());

        var watch = Stopwatch.StartNew();
        var made = ProjectedCurve.Make(circle, [cylinder], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 5, 4) });
        output.WriteLine($"{watch.ElapsedMilliseconds} ms; {Codes(made)}; {made.Diagnostics.FirstOrDefault()?.Message}");
        if (made.IsSuccess)
        {
            var r = made.Value.Report;
            double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 3), Math.Abs(Math.Sqrt(q.X * q.X + q.Z * q.Z) - 4)));
            output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}, pieces {r.Pieces}, from {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()}");
            Assert.True(worst <= r.AppliedTolerance.Value);
            Assert.True(Along(made.Value.Edge).All(q => q.Y > -1e-6 && q.Z > 0));
            // It reaches the silhouette x = ±3 (to the tolerance: the projection's slope is infinite there)
            Assert.True(Math.Abs(Math.Abs(made.Value.Edge.StartPoint().X) - 3) < 1e-6 && Math.Abs(Math.Abs(made.Value.Edge.EndPoint().X) - 3) < 1e-6);
        }
        else
        {
            Assert.Equal(ModelingDiagnostics.CurveInexact, Assert.Single(made.Diagnostics, d => d.IsError).Code);
        }
    }

    [Fact]
    public void Projected_square_onto_two_faces_the_nearest_jumps_between_them_and_the_curve_falls_in_two()
    {
        // Two parallel plates, z = 0 under x < 0 and z = 1 under x > 0 but offset in y, so the nearest point from a line along
        // x at y = 0, z = 3 jumps from one to the other where they overlap in plan
        var low = Plane(P(0, 0, 0), Z, X, -5, 1, -1, 1);
        var high = Plane(P(0, 0, 1), Z, X, 0, 5, -1, 1);
        var refused = ProjectedCurve.Make(Segment(P(-4, 0, 3), P(4, 0, 3)), [low, high]);
        output.WriteLine(string.Join("; ", refused.Diagnostics.Select(d => d.Message)));
        foreach (var shape in refused.Diagnostics.SelectMany(d => d.Shapes).Skip(3))
            output.WriteLine(shape.Type == ShapeKind.Wire ? $"{((Wire)shape).StartPoint()} to {((Wire)shape).EndPoint()}" : shape.Type.ToString());
        Assert.True(refused.IsFailure);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, Assert.Single(refused.Diagnostics, d => d.IsError).Code);
        var made = ProjectedCurve.Make(Segment(P(-4, 0, 3), P(4, 0, 3)), [low, high], new ProjectionOptions { Near = P(4, 0, 1) });
        Assert.True(made.IsSuccess, Codes(made));
        Assert.All(Along(made.Value.Edge), q => Assert.True(Math.Abs(q.Z - 1) < 1e-12 && q.X >= -1e-9, q.ToString()));
        Assert.True(Math.Abs(made.Value.Edge.StartPoint().X) < 1e-8, made.Value.Edge.StartPoint().ToString());
    }

    [Fact]
    public void A_curve_projected_onto_a_freeform_face_is_measured_against_it()
    {
        // The network surface z = x y / 10 over [0, 10]²: a circle about (5, 5) projected down lies on z = x y / 10
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var surface = NetworkSurface.Make(sections, rails).Value;
        var face = Assert.Single(surface.Faces());
        var made = ProjectedCurve.Make(Circle(P(5, 5, 20), Z, 3), [face], new ProjectionOptions { Direction = V(0, 0, -1) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(q.Z - q.X * q.Y / 10), Math.Abs((q - P(5, 5, q.Z)).Magnitude - 3)));
        output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}");
        Assert.True(worst <= r.AppliedTolerance.Value);

        // And the section of that face with the plane x = 4 is the line z = 0.4 y
        var cut = SectionCurve.Make(face, Plane(P(4, 0, 0), X, Y, -1, 11, -1, 11));
        Assert.True(cut.IsSuccess, Codes(cut));
        double off = Along(cut.Value.Edge).Max(q => Math.Max(Math.Abs(q.X - 4), Math.Abs(q.Z - 0.4 * q.Y)));
        output.WriteLine($"section deviation {cut.Value.Report.Deviation.Value:G3}, measured here {off:G3}, exact {cut.Value.Report.Exact}");
        Assert.True(off <= cut.Value.Report.AppliedTolerance.Value);
        Assert.True(cut.Value.Report.Deviation.Value >= off - 1e-14);
        Assert.Equal(FigureBasis.AtLeast, cut.Value.Report.Deviation.Basis);
    }

    [Fact]
    public void Each_is_fast_enough_to_drag()
    {
        var plane = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        var cylinder = Cylinder(P(0, 0, -5), Z, X, 3, 0, 10);
        var sphere = Sphere(P(0, 0, 0), 1);
        var cases = new (string Name, Func<bool> Run)[]
        {
            ("circle onto a plane", () => ProjectedCurve.Make(Circle(P(1, 2, 5), Z, 2), [plane], new ProjectionOptions { Direction = V(0, 0, -1) }).IsSuccess),
            ("circle onto a cylinder", () => ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 1), [cylinder], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) }).IsSuccess),
            ("circle square onto a sphere", () => ProjectedCurve.Make(Circle(P(0, 0, 0), Z, 5), [sphere]).IsSuccess),
            ("plane through a sphere", () => SectionCurve.Make(Plane(P(0, 0, 0.5), Z, X, -5, 5, -5, 5), sphere).IsSuccess),
            ("two views", () => SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Segment(P(-5, 0, -2.5), P(5, 0, 2.5)), V(0, 1, 0)).IsSuccess),
        };
        foreach (var (name, run) in cases)
        {
            Assert.True(run(), name);
            var times = new List<double>();
            for (int i = 0; i < 5; i++)
            {
                var watch = Stopwatch.StartNew();
                run();
                times.Add(watch.Elapsed.TotalMilliseconds);
            }
            times.Sort();
            output.WriteLine($"{name}: median {times[2]:F1} ms");
            Assert.True(times[2] < 2000, $"{name}: {times[2]} ms");
        }
    }

    // ---- ProjectedCurve square to the faces ----

    [Fact]
    public void A_circle_round_a_sphere_projected_square_to_it_is_its_equator()
    {
        var made = ProjectedCurve.Make(Circle(P(1, 1, 1), Z, 5), [Sphere(P(1, 1, 1), 2)]);
        Assert.True(made.IsSuccess, Codes(made));
        double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(q.Z - 1), Math.Abs((q - P(1, 1, 1)).Magnitude - 2)));
        output.WriteLine($"deviation {made.Value.Report.Deviation.Value:G3}, measured here {worst:G3}");
        Assert.True(worst <= made.Value.Report.AppliedTolerance.Value);
        Assert.True(made.Value.Edge.IsClosed);
    }

    [Fact]
    public void A_line_beside_a_cylinder_projected_square_to_it_lies_on_it_along_its_axis()
    {
        // The line x = 5, y = 0 beside the cylinder r = 2 about z: its nearest points are x = 2, y = 0
        var made = ProjectedCurve.Make(Segment(P(5, 0, 1), P(5, 0, 4)), [Cylinder(P(0, 0, 0), Z, X, 2, 0, 5)]);
        Assert.True(made.IsSuccess, Codes(made));
        Assert.All(Along(made.Value.Edge), q => Assert.True(Math.Abs(q.X - 2) < 1e-9 && Math.Abs(q.Y) < 1e-9, q.ToString()));
        Assert.True(made.Value.Report.Exact);
    }

    // ---- SectionCurve of two faces ----

    [Fact]
    public void A_plane_cuts_a_sphere_in_its_exact_circle()
    {
        var made = SectionCurve.Make(Plane(P(0, 0, 0.5), Z, X, -5, 5, -5, 5), Sphere(P(0, 0, 0), 1));
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        output.WriteLine($"deviation {r.Deviation.Value:G3}, pieces {r.Pieces}, exact {r.Exact}");
        Assert.All(Along(made.Value.Edge), q => Assert.True(Math.Abs(q.Z - 0.5) < 1e-12 && Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - Math.Sqrt(0.75)) < 1e-12, q.ToString()));
        Assert.True(made.Value.Edge.IsClosed);
        Assert.True(r.Exact);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.CurveApproximate);
    }

    [Fact]
    public void Two_crossing_cylinders_meet_in_two_curves_one_chosen_by_a_near_point()
    {
        // r = 1 about x through r = 2 about z: two closed curves, at x ≥ √3 and x ≤ −√3; on both, y² + z² = 1 and x² + y² = 4.
        // A near point equally far from both, on the y axis, chooses neither
        var thin = Cylinder(P(-5, 0, 0), X, Y, 1, 0, 10);
        var thick = Cylinder(P(0, 0, -5), Z, X, 2, 0, 10);
        var refused = SectionCurve.Make(thin, thick);
        Assert.True(refused.IsFailure);
        var error = Assert.Single(refused.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, error.Code);
        Assert.True(error.TryGetValue("branches", out double n) && n == 2, n.ToString());

        var tie = SectionCurve.Make(thin, thick, new SectionCurveOptions { Near = P(0, 3, 0) });
        Assert.Equal(ModelingDiagnostics.IntersectionCount, Assert.Single(tie.Diagnostics, d => d.IsError).Code);

        var made = SectionCurve.Make(thin, thick, new SectionCurveOptions { Near = P(3, 0, 0) });
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(Math.Sqrt(q.Y * q.Y + q.Z * q.Z) - 1), Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 2)));
        output.WriteLine($"deviation {r.Deviation.Value:G3} (measured here {worst:G3}), pieces {r.Pieces}, exact {r.Exact}, tolerance {r.AppliedTolerance.Value:G3}");
        Assert.True(worst <= r.AppliedTolerance.Value, $"{worst}");
        Assert.True(r.Deviation.Value >= worst, "the report's figure must not understate what is found here");
        Assert.True(Along(made.Value.Edge).All(q => q.X > 1.7));
        Assert.True(made.Value.Edge.IsClosed);
    }

    [Fact]
    public void Faces_that_dont_meet_are_refused_with_no_branches()
    {
        var made = SectionCurve.Make(Plane(P(0, 0, 3), Z, X, -5, 5, -5, 5), Sphere(P(0, 0, 0), 1));
        Assert.True(made.IsFailure);
        var error = Assert.Single(made.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, error.Code);
        Assert.True(error.TryGetValue("branches", out double n) && n == 0);
    }

    [Fact]
    public void A_sphere_resting_on_a_plane_only_touches_it_and_is_refused_as_tangent()
    {
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, -5, 5), Sphere(P(0, 0, 1), 1));
        Assert.True(made.IsFailure);
        var error = Assert.Single(made.Diagnostics, d => d.IsError);
        output.WriteLine(error.Message);
        Assert.Equal(ModelingDiagnostics.IntersectionTangent, error.Code);
    }

    [Fact]
    public void A_cylinder_lying_on_a_plane_is_tangent_along_a_line_taken_only_in_closed_form()
    {
        // The cylinder r = 1 about the line y = 0, z = 1 touches the plane z = 0 along the x axis. The kernel's answer is a
        // line in closed form (taken, at the right place) or none (refused): never a curve beside it
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, -5, 5), Cylinder(P(-3, 0, 1), X, Y, 1, 0, 6));
        output.WriteLine(made.IsSuccess ? $"made: {made.Value.Edge.StartPoint()} to {made.Value.Edge.EndPoint()}" : string.Join("; ", made.Diagnostics.Select(d => d.Message)));
        if (made.IsSuccess)
            Assert.All(Along(made.Value.Edge), q => Assert.True(Math.Abs(q.Y) < 1e-9 && Math.Abs(q.Z) < 1e-9, q.ToString()));
        else
            Assert.Contains(made.Diagnostics, d => d.IsError && (d.Code == ModelingDiagnostics.IntersectionTangent && !d.TryGetValue("overlap", out _)
                                                                 || d.Code == ModelingDiagnostics.IntersectionCount));
        // Today the kernel gives the line, in closed form, at its place
        Assert.True(made.IsSuccess);
    }

    // ---- SectionCurve from two views ----

    [Fact]
    public void A_plan_circle_and_a_sloping_elevation_line_make_an_ellipse_through_their_closed_form()
    {
        // Plan: x² + y² = 4, seen along z. Elevation: z = x/2, seen along y. The curve: (2 cos θ, 2 sin θ, cos θ)
        var made = SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Segment(P(-5, 0, -2.5), P(5, 0, 2.5)), V(0, 1, 0));
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 2), Math.Abs(q.Z - q.X / 2)));
        output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}, exact {r.Exact}");
        Assert.True(worst <= r.AppliedTolerance.Value);
        Assert.True(made.Value.Edge.IsClosed);
    }

    [Fact]
    public void Two_views_along_one_direction_are_an_argument_error()
    {
        Assert.ThrowsAny<ArgumentException>(() => SectionCurve.FromViews(Circle(P(0, 0, 0), Z, 2), V(0, 0, 1), Segment(P(-5, 0, 0), P(5, 0, 0)), V(0, 0, -3)));
    }

    [Fact]
    public void The_guides_example_builds()
    {
        var part = new Box(100, 100, 20);
        double top = part.Faces().GroupBy(Axis3D.ZAxis).Last().Single().Center().Z;
        var onTop = ProjectedCurve.Make(new CenterArc(new Point3D(0, 0, 50), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)),
                                        part.Faces().GroupBy(Axis3D.ZAxis).Last(), new ProjectionOptions { Direction = new Vector3D(0, 0, -1) });
        Assert.True(onTop.TryGetValue(out var curve), Codes(onTop));
        Assert.All(Along(curve.Edge), q => Assert.True(Math.Abs(q.Z - top) < 1e-12 && Math.Abs(Math.Sqrt(q.X * q.X + q.Y * q.Y) - 10) <= curve.Report.AppliedTolerance.Value));
        Assert.Equal((0.0, 1.0), (curve.Report.Start, curve.Report.End));
    }

    // ---- Attacks ----

    [Fact]
    public void A_line_through_a_spheres_center_projected_square_to_it_goes_to_two_points_and_is_refused()
    {
        // Each half's nearest point of the sphere is the one point where its line leaves: no stretch of curve, two touches
        var made = ProjectedCurve.Make(Segment(P(-2, 0, 0), P(2, 0, 0)), [Sphere(P(0, 0, 0), 5)]);
        Assert.True(made.IsFailure);
        var error = Assert.Single(made.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.ProjectionMisses, error.Code);
        // Two, and the center itself, where every point of the sphere is nearest
        Assert.True(error.TryGetValue("touches", out double touches) && touches >= 2, touches.ToString());
    }

    [Fact]
    public void Faces_lying_on_each_other_are_refused_as_meeting_in_a_region_not_said_not_to_meet()
    {
        var face = Plane(P(0, 0, 0), Z, X, -1, 1, -1, 1);
        var made = SectionCurve.Make(face, Plane(P(0.5, 0, 0), Z, X, -1, 1, -1, 1));
        Assert.True(made.IsFailure);
        var error = Assert.Single(made.Diagnostics, d => d.IsError);
        output.WriteLine(error.Message);
        Assert.Equal(ModelingDiagnostics.IntersectionTangent, error.Code);
        Assert.True(error.TryGetValue("overlap", out double overlap) && overlap == 1);
    }

    [Fact]
    public void A_freeform_face_cut_by_a_sphere_is_on_both_by_their_closed_forms()
    {
        // z = x y / 10 over [0, 10]² against the sphere r = 3 about (5, 5, 2.5): on the curve both z − x y / 10 = 0 and
        // |q − c| = 3, measured here from the closed forms
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var face = Assert.Single(NetworkSurface.Make(sections, rails).Value.Faces());
        var made = SectionCurve.Make(face, Sphere(P(5, 5, 2.5), 3));
        Assert.True(made.IsSuccess, Codes(made));
        var r = made.Value.Report;
        double worst = Along(made.Value.Edge).Max(q => Math.Max(Math.Abs(q.Z - q.X * q.Y / 10) / Math.Sqrt(1 + (q.X * q.X + q.Y * q.Y) / 100), Math.Abs((q - P(5, 5, 2.5)).Magnitude - 3)));
        output.WriteLine($"deviation {r.Deviation.Value:G3}, measured here {worst:G3}, pieces {r.Pieces}, exact {r.Exact}");
        Assert.True(worst <= r.AppliedTolerance.Value);
        Assert.True(r.Deviation.Value >= worst);
        Assert.True(made.Value.Edge.IsClosed);
    }

    [Fact]
    public void A_section_with_a_time_limit_too_short_ends_with_its_own_failure()
    {
        var made = SectionCurve.Make(Plane(P(0, 0, 0.5), Z, X, -5, 5, -5, 5), Sphere(P(0, 0, 0), 1), new SectionCurveOptions { Timeout = TimeSpan.FromTicks(1) });
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurveTimedOut, Assert.Single(made.Diagnostics, d => d.IsError).Code);
    }

    [Fact]
    public void The_same_inputs_give_the_same_curve_on_many_threads()
    {
        var cylinder = Cylinder(P(0, 0, -5), Z, X, 3, 0, 10);
        Edge Run() => ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 1), [cylinder], new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0) }).Value.Edge;
        var first = Run();
        var all = new Edge[8];
        Parallel.For(0, all.Length, i => all[i] = Run());
        foreach (var e in all)
            for (int k = 0; k <= 20; k++)
                Assert.Equal(first.PositionAt(k / 20.0), e.PositionAt(k / 20.0));
    }

    // ---- Arguments and time ----

    [Fact]
    public void Arguments_wrong_on_their_own_are_argument_errors()
    {
        var face = Plane(P(0, 0, 0), Z, X, -1, 1, -1, 1);
        var line = Segment(P(0, 0, 1), P(1, 0, 1));
        Assert.ThrowsAny<ArgumentNullException>(() => ProjectedCurve.Make(null!, [face]));
        Assert.ThrowsAny<ArgumentException>(() => ProjectedCurve.Make(line, []));
        Assert.ThrowsAny<ArgumentException>(() => ProjectedCurve.Make(line, [face], new ProjectionOptions { Direction = V(0, 0, 0) }));
        Assert.ThrowsAny<ArgumentException>(() => ProjectedCurve.Make(line, [face], new ProjectionOptions { Tolerance = 0 }));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ProjectedCurve.Make(line, [face], new ProjectionOptions { Timeout = TimeSpan.Zero }));
        Assert.ThrowsAny<ArgumentException>(() => SectionCurve.Make(default, face));
    }

    [Fact]
    public void A_time_limit_too_short_ends_the_work_with_its_own_failure()
    {
        var watch = Stopwatch.StartNew();
        var made = ProjectedCurve.Make(Circle(P(0, 10, 0), Y, 1), [Cylinder(P(0, 0, -5), Z, X, 3, 0, 10)],
                                       new ProjectionOptions { Direction = V(0, -1, 0), Near = P(0, 10, 0), Timeout = TimeSpan.FromTicks(1) });
        output.WriteLine($"{watch.ElapsedMilliseconds} ms");
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurveTimedOut, Assert.Single(made.Diagnostics, d => d.IsError).Code);
    }
}
