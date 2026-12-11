// Points fixed in space from geometry and numbers (decisions 84001 and 84002), and the variant sweep the brief asks: each
// fraction at the ends, the middle and 1e-12 from an end, on every kind of curve, reversed, across a seam, tiny and huge
using Kerf.Geometry;
using Kerf.Construction;
using System.Globalization;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class ReferencePointsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Point3D Q(double s, double x, double y, double z = 0) => new(x * s, y * s, z * s);

    // The curves of the sweep, at a scale
    public static TheoryData<string, double> Curves()
    {
        var data = new TheoryData<string, double>();
        foreach (var name in (string[])["line", "arc", "circle", "ellipse", "spline", "periodic", "line-reversed", "arc-reversed", "spline-reversed", "periodic-reversed"])
            foreach (double scale in (double[])[1e-3, 1, 1e4])
                data.Add(name, scale);
        return data;
    }

    private static Edge Curve(string name, double s)
    {
        Edge edge = name.Replace("-reversed", "", StringComparison.Ordinal) switch
        {
            "line" => new Line(Q(s, 0, 0), Q(s, 10, 4, 3)).Edge,
            "arc" => new ThreePointArc(Q(s, 0, 0), Q(s, 5, 3), Q(s, 10, 0)).Edge,
            "circle" => new CenterArc(Q(s, 1, 2), 5 * s, Angle.Zero, Angle.FullTurn).Edge,
            "ellipse" => new EllipticalCenterArc(Q(s, 0, 0), 10 * s, 1 * s).Edge,
            "spline" => new Spline(Q(s, 0, 0), Q(s, 3, 5, 1), Q(s, 7, -2, 2), Q(s, 10, 1)).Edge,
            _ => new Spline([Q(s, 10, 0), Q(s, 3, 6), Q(s, -8, 7), Q(s, -6, -2), Q(s, 2, -9)], periodic: true).Edge,
        };
        return name.EndsWith("-reversed", StringComparison.Ordinal) ? edge.Reversed() : edge;
    }

    // An independent arc length: the polygon through 200 000 points of the edge, as it runs, and the point at a fraction of it
    private static Point3D ByPolygon(Edge edge, double fraction)
    {
        var curve = edge.AsCurve();
        const int n = 200_000;
        var points = new Point3D[n + 1];
        for (int i = 0; i <= n; i++)
        {
            double t = (double)i / n;
            double u = edge.IsForward ? curve.Range.Minimum + t * (curve.Range.Maximum - curve.Range.Minimum)
                                      : curve.Range.Maximum - t * (curve.Range.Maximum - curve.Range.Minimum);
            points[i] = curve.Evaluate(u);
        }
        var cumulative = new double[n + 1];
        for (int i = 1; i <= n; i++)
            cumulative[i] = cumulative[i - 1] + points[i].DistanceTo(points[i - 1]);
        double target = fraction * cumulative[n];
        int k = Array.BinarySearch(cumulative, target);
        if (k >= 0)
            return points[k];
        k = ~k;
        if (k > n)
            return points[n];
        double w = (target - cumulative[k - 1]) / (cumulative[k] - cumulative[k - 1]);
        return points[k - 1] + (points[k] - points[k - 1]) * w;
    }

    [Theory]
    [MemberData(nameof(Curves))]
    public void Along_is_the_point_at_that_fraction_of_the_arc_length_as_the_edge_runs(string name, double scale)
    {
        var edge = Curve(name, scale);
        double length = edge.Length;
        foreach (double f in (double[])[0, 1e-12, 0.25, 0.5, 0.75, 1 - 1e-12, 1])
        {
            var at = ReferencePoints.Along(edge, f).Value;
            Assert.True(at.DistanceTo(ByPolygon(edge, f)) <= 1e-7 * length, $"{name} at {f}: {at} against {ByPolygon(edge, f)}");
            Assert.True(edge.DistanceTo(at) <= 1e-9 * length + 1e-12);
        }
        Assert.True(ReferencePoints.Along(edge, 0).Value.DistanceTo(edge.StartPoint()) <= 1e-14 * length);
        Assert.True(ReferencePoints.Along(edge, 1).Value.DistanceTo(edge.EndPoint()) <= 1e-14 * length);
        // The inverse
        foreach (double f in (double[])[0.1, 0.5, 0.9])
            Assert.Equal(f, edge.ParameterAtPoint(ReferencePoints.Along(edge, f).Value), 7);
    }

    [Theory]
    [InlineData(-1e-12)]
    [InlineData(1 + 1e-12)]
    [InlineData(double.NaN)]
    public void A_fraction_outside_0_to_1_is_the_caller_s_mistake(double fraction)
    {
        var edge = Curve("line", 1);
        Assert.Throws<ArgumentException>(() => ReferencePoints.Along(edge, fraction));
        Assert.Throws<ArgumentException>(() => ReferencePoints.Between(edge, edge.StartPoint(), edge.EndPoint(), fraction));
    }

    [Theory]
    [MemberData(nameof(Curves))]
    public void Between_runs_along_the_curve_from_the_first_point_to_the_second(string name, double scale)
    {
        var edge = Curve(name, scale);
        var a = ReferencePoints.Along(edge, 0.2).Value;
        var b = ReferencePoints.Along(edge, 0.6).Value;
        double length = edge.Length;
        // Forward, and with the points the other way: backwards on an open curve, round through the seam on a closed one
        Assert.True(ReferencePoints.Between(edge, a, b, 0.5).Value.DistanceTo(ByPolygon(edge, 0.4)) <= 1e-7 * length);
        var back = ReferencePoints.Between(edge, b, a, 0.25).Value;
        var expected = edge.IsClosed ? ByPolygon(edge, 0.6 + 0.25 * 0.6) : ByPolygon(edge, 0.6 - 0.25 * 0.4);
        Assert.True(back.DistanceTo(expected) <= 1e-7 * length, $"{name}: {back} against {expected}");
        Assert.Equal(0, ReferencePoints.Between(edge, a, b, 0).Value.DistanceTo(a), 9);
        Assert.True(ReferencePoints.Between(edge, a, b, 1).Value.DistanceTo(b) <= 1e-9 * length);
        Assert.Equal(0, ReferencePoints.Between(edge, a, a, 0.5).Value.DistanceTo(a), 9);
    }

    [Fact]
    public void Between_points_either_side_of_a_closed_curve_s_seam_crosses_it()
    {
        var circle = new CenterArc(P(0, 0), 10, Angle.Zero, Angle.FullTurn).Edge;
        // From 315° on round to 45°: halfway is the seam, at 0°
        var a = P(10 * Math.Cos(-Math.PI / 4), 10 * Math.Sin(-Math.PI / 4));
        var b = P(10 * Math.Cos(Math.PI / 4), 10 * Math.Sin(Math.PI / 4));
        Assert.True(ReferencePoints.Between(circle, a, b, 0.5).Value.DistanceTo(P(10, 0)) <= 1e-9);
        // and from 45° round to 315°: halfway is 180°
        Assert.True(ReferencePoints.Between(circle, b, a, 0.5).Value.DistanceTo(P(-10, 0)) <= 1e-9);
        // The seam itself as an end
        Assert.True(ReferencePoints.Between(circle, P(10, 0), P(-10, 0), 0.5).Value.DistanceTo(P(0, 10)) <= 1e-9);
        Assert.True(ReferencePoints.Between(circle, P(-10, 0), P(10, 0), 0.5).Value.DistanceTo(P(0, -10)) <= 1e-9);
    }

    [Fact]
    public void Between_refuses_a_point_off_the_curve_saying_how_far()
    {
        var edge = Curve("arc", 1);
        var result = ReferencePoints.Between(edge, edge.StartPoint(), P(5, 3.001), 0.5);
        Assert.Equal(ModelingDiagnostics.PointNotOnCurve, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("distance", out double d) && Math.Abs(d - 0.001) < 1e-6);
        Assert.True(result.Error.TryGetValue("which", out double which) && which == 1);
    }

    [Fact]
    public void Along_a_wire_runs_its_edges_one_after_another_as_they_run_in_it()
    {
        var wire = Wire.FromEdgesInAnyOrder([new Line(P(0, 0), P(10, 0)).Edge, new Line(P(10, 0), P(10, 30)).Edge]).Value;
        Assert.Equal(0, ReferencePoints.Along(wire, 0.5).Value.DistanceTo(P(10, 10)), 12);
        Assert.Equal(0, ReferencePoints.Along(wire, 0.125).Value.DistanceTo(P(5, 0)), 12);
        // Reversed, it runs from the other end
        var reversed = (Wire)wire.Reversed();
        Assert.Equal(0, ReferencePoints.Along(reversed, 0.125).Value.DistanceTo(P(10, 25)), 12);
        Assert.Equal(0, ReferencePoints.Between(wire, P(5, 0), P(10, 20), 0.5).Value.DistanceTo(P(10, 7.5)), 12);
    }

    // ---- faces ----

    [Fact]
    public void OnFace_takes_fractions_of_the_parameter_box_and_refuses_a_point_outside_the_trimmed_face()
    {
        var plate = new Box(20, 20, 2) - new Cylinder(4, 10);
        var top = plate.Faces().GroupBy(Axis3D.ZAxis).Last()[0];
        // The box is ±10: (0.25, 0.25) is a corner's quarter, (0.5, 0.5) the hole
        var inside = ReferencePoints.OnFace(top, 0.1, 0.1);
        Assert.True(inside.IsSuccess);
        Assert.Equal(1, inside.Value.Z, 9);
        var hole = ReferencePoints.OnFace(top, 0.5, 0.5);
        Assert.Equal(ModelingDiagnostics.PointOutsideFace, hole.Error!.Code);
        // A disc's box corners are outside it
        var disc = new Cylinder(5, 2).Faces().GroupBy(Axis3D.ZAxis).Last()[0];
        Assert.Equal(ModelingDiagnostics.PointOutsideFace, ReferencePoints.OnFace(disc, 0, 0).Error!.Code);
        Assert.Throws<ArgumentException>(() => ReferencePoints.OnFace(top, -0.1, 0.5));
    }

    // ---- frames ----

    [Fact]
    public void Cylindrical_turns_right_handed_from_the_reference_about_the_axis()
    {
        var axis = new Axis3D(P(1, 2, 3), new Direction3D(0, 0, 1));
        var x = new Vector3D(1, 0, 0);
        Assert.Equal(P(1, 7, 8), ReferencePoints.Cylindrical(axis, x, 5, Angle.FromDegrees(90), 5));
        Assert.Equal(P(6, 2, 3), ReferencePoints.Cylindrical(axis, x, 5, Angle.FromDegrees(360), 0));
        Assert.Equal(P(-4, 2, -7), ReferencePoints.Cylindrical(axis, x, 5, Angle.FromDegrees(-180), -10));
        // Radius 0 is on the axis whatever the angle
        Assert.Equal(P(1, 2, 13), ReferencePoints.Cylindrical(axis, x, 0, Angle.FromDegrees(37), 10));
        // A reference not square to the axis is made square
        Assert.Equal(P(6, 2, 3), ReferencePoints.Cylindrical(axis, new Vector3D(2, 0, 7), 5, Angle.Zero, 0));
        var p = ReferencePoints.Cylindrical(axis, x, 5, Angle.FromDegrees(30), 1);
        Assert.Equal(0, p.DistanceTo(P(1 + 5 * Math.Cos(Math.PI / 6), 2 + 5 * Math.Sin(Math.PI / 6), 4)), 12);
        Assert.Throws<ArgumentException>(() => ReferencePoints.Cylindrical(axis, new Vector3D(0, 0, 2), 5, Angle.Zero, 0));
        Assert.Throws<ArgumentException>(() => ReferencePoints.Cylindrical(axis, new Vector3D(0, 0, 0), 5, Angle.Zero, 0));
        Assert.Throws<ArgumentException>(() => ReferencePoints.Cylindrical(axis, x, -1, Angle.Zero, 0));
        Assert.Throws<ArgumentException>(() => ReferencePoints.Cylindrical(axis, x, 1, Angle.Zero, double.PositiveInfinity));
    }

    [Fact]
    public void Spherical_has_exact_poles_and_quarter_turns()
    {
        var axis = new Axis3D(P(0, 0, 0), new Direction3D(0, 0, 1));
        var x = new Vector3D(1, 0, 0);
        Assert.Equal(P(0, 0, 5), ReferencePoints.Spherical(axis, x, 5, Angle.FromDegrees(123), Angle.FromDegrees(90)));
        Assert.Equal(P(0, 0, -5), ReferencePoints.Spherical(axis, x, 5, Angle.FromDegrees(-7), Angle.FromDegrees(-90)));
        Assert.Equal(P(0, 5, 0), ReferencePoints.Spherical(axis, x, 5, Angle.FromDegrees(90), Angle.Zero));
        var p = ReferencePoints.Spherical(axis, x, 2, Angle.FromDegrees(45), Angle.FromDegrees(30));
        Assert.Equal(2, p.DistanceTo(P(0, 0, 0)), 12);
        Assert.Equal(1, p.Z, 12);
        Assert.Throws<ArgumentException>(() => ReferencePoints.Spherical(axis, x, 5, Angle.Zero, Angle.FromDegrees(90.000001)));
    }

    // ---- an edge through a face ----

    [Fact]
    public void Intersection_is_the_one_point_or_a_failure_saying_how_many()
    {
        var cube = new Box(10, 10, 10);
        var top = cube.Faces().GroupBy(Axis3D.ZAxis).Last()[0];
        Assert.Equal(0, ReferencePoints.Intersection(new Line(P(1, 1, -20), P(1, 1, 20)).Edge, top).Value.DistanceTo(P(1, 1, 5)), 9);
        // Missing the face (its plane is crossed outside it), and stopping short of it
        Assert.Equal(0, Count(ReferencePoints.Intersection(new Line(P(20, 1, -20), P(20, 1, 20)).Edge, top)));
        Assert.Equal(0, Count(ReferencePoints.Intersection(new Line(P(1, 1, -20), P(1, 1, 0)).Edge, top)));
        // An arc through it twice
        var arc = new ThreePointArc(P(-3, 0, 0), P(0, 0, 7), P(3, 0, 0)).Edge;
        Assert.Equal(2, Count(ReferencePoints.Intersection(arc, top)));
        // Touching a cylinder's side: one point
        var side = new Cylinder(5, 10).Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Equal(0, ReferencePoints.Intersection(new Line(P(5, -10, 0), P(5, 10, 0)).Edge, side).Value.DistanceTo(P(5, 0, 0)), 5);
        // Lying in the face
        var lying = ReferencePoints.Intersection(new Line(P(-1, -1, 5), P(1, 1, 5)).Edge, top);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, lying.Error!.Code);
        Assert.True(lying.Error.TryGetValue("stretches", out double s) && s == 1);

        static int Count(Result<Point3D> r)
        {
            if (r.IsSuccess)
                return 1;
            Assert.Equal(ModelingDiagnostics.IntersectionCount, r.Error!.Code);
            Assert.True(r.Error.TryGetValue("count", out double c));
            return (int)c;
        }
    }

    // The review's input: a cubic whose span [30, 30.3] lies in z = 0 exactly (x 18.88 to 19.24), against a face only
    // 0.289 wide inside that stretch, and the same scaled
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void An_edge_lying_in_a_face_narrower_than_any_sampling_is_a_stretch_not_a_point(double s)
    {
        Point3D[] control = [Q(s, 0, 0, -5), Q(s, 2, 0, 5), Q(s, 4, 0, 5), Q(s, 5, 0, 0), Q(s, 15, 0, 0), Q(s, 25, 0, 0), Q(s, 35, 0, 0), Q(s, 40, 0, 5), Q(s, 42, 0, 5)];
        var edge = new BSpline(control, [0, 0, 0, 0, 10, 20, 30, 30.3, 45, 50, 50, 50, 50], 3).Edge;
        var face = new Rectangle(0.289 * s, 1 * s).Faces()[0].AsShape().Moved(Placement.At(Q(s, 19.06, 0, 0))).As<Face>();
        var result = ReferencePoints.Intersection(edge, face);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, result.Error?.Code);
        Assert.True(result.Error!.TryGetValue("stretches", out double stretches) && stretches == 1, result.Error.Message);
        Assert.True(result.Error.TryGetValue("count", out double count) && count == 0, result.Error.Message);
        // Against a large face: its one crossing and the stretch
        var large = ReferencePoints.Intersection(edge, new Rectangle(100 * s, 100 * s).Faces()[0]);
        Assert.True(large.Error!.TryGetValue("stretches", out stretches) && stretches == 1, large.Error.Message);
        Assert.True(large.Error.TryGetValue("count", out count) && count == 1, large.Error.Message);
    }

    [Fact]
    public void A_shorter_stretch_and_a_face_narrower_still_are_a_stretch()
    {
        Point3D[] control = [P(0, 0, -5), P(2, 0, 5), P(4, 0, 5), P(5, 0, 0), P(6, 0, 0), P(7, 0, 0), P(8, 0, 0), P(10, 0, 5), P(12, 0, 5)];
        var edge = new BSpline(control, [0, 0, 0, 0, 10, 20, 30, 30.1, 45, 50, 50, 50, 50], 3).Edge;
        var curve = edge.AsCurve();
        var (a, b) = (curve.Evaluate(30), curve.Evaluate(30.1));
        var mid = curve.Evaluate(30.05);
        var face = new Rectangle(a.DistanceTo(b) * 0.8, 1).Faces()[0].AsShape().Moved(Placement.At(P(mid.X, 0, 0))).As<Face>();
        var result = ReferencePoints.Intersection(edge, face);
        Assert.True(result.Error!.TryGetValue("stretches", out double stretches) && stretches == 1, result.Error.Message);
    }

    [Fact]
    public void A_line_on_a_planar_face_is_settled_exactly()
    {
        // A long line across a small face lies in it for 0.5
        var across = ReferencePoints.Intersection(new Line(P(-50, 0), P(50, 0)).Edge, new Rectangle(0.5, 0.5).Faces()[0]);
        Assert.True(across.Error!.TryGetValue("stretches", out double stretches) && stretches == 1);
        Assert.True(across.Error.TryGetValue("count", out double count) && count == 0);
        // Touching only a corner is one point
        Assert.Equal(0, ReferencePoints.Intersection(new Line(P(0, 1), P(1, 0)).Edge, new Rectangle(1, 1).Faces()[0]).Value.DistanceTo(P(0.5, 0.5)), 12);
        // Along a side, and parallel but off the plane
        var side = ReferencePoints.Intersection(new Line(P(-2, -0.5), P(2, -0.5)).Edge, new Rectangle(1, 1).Faces()[0]);
        Assert.True(side.Error!.TryGetValue("stretches", out stretches) && stretches == 1);
        var above = ReferencePoints.Intersection(new Line(P(-2, 0, 1e-3), P(2, 0, 1e-3)).Edge, new Rectangle(1, 1).Faces()[0]);
        Assert.True(above.Error!.TryGetValue("count", out count) && count == 0);
        Assert.True(above.Error.TryGetValue("stretches", out stretches) && stretches == 0);
        // In and out of a face with a hole: two stretches
        var holed = new Rectangle(10, 10).Faces()[0].AsShape().As<Face>();
        var ring = (new Rectangle(10, 10) - new Circle(2)).Faces()[0];
        var twice = ReferencePoints.Intersection(new Line(P(-20, 0), P(20, 0)).Edge, ring);
        Assert.True(twice.Error!.TryGetValue("stretches", out stretches) && stretches == 2, twice.Error.Message);
        _ = holed;
    }

    // Review 2's flat touches: a Bezier of degree k with z = (2t - 1)^k and x = 4t - 2, touching z = 0 at the origin.
    // The run near the surface shrinks by 100^(1/k) a step: a quarter-power touch is a point, found at the touch however
    // many hits the kernel gives along it; from the eighth power on (kept to 0.56 and more) it can't be told from a
    // stretch, and fails loudly
    [Theory]
    [InlineData(4, 1.0, true)]
    [InlineData(4, 1e4, true)]
    [InlineData(8, 1.0, false)]
    [InlineData(8, 1e4, false)]
    [InlineData(12, 1.0, false)]
    [InlineData(12, 1e4, false)]
    [InlineData(16, 1.0, false)]
    [InlineData(16, 1e4, false)]
    public void A_flat_touch_is_a_point_at_the_touch_or_unsettled(int k, double s, bool point)
    {
        var control = Enumerable.Range(0, k + 1).Select(i => Q(s, 4.0 * i / k - 2, 0, (k - i) % 2 == 0 ? 1 : -1)).ToArray();
        var result = ReferencePoints.Intersection(new Bezier(control).Edge, new Rectangle(10 * s, 10 * s).Faces()[0]);
        if (point)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.True(result.Value.DistanceTo(Point3D.Origin) <= 1e-6 * s, $"{result.Value}");
        }
        else
            Assert.Equal(ModelingDiagnostics.IntersectionUnsettled, result.Error?.Code);
    }

    // Review 2's S7: the kernel's two hits either side of a quadratic touch, at a large size, are one point
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e4)]
    public void Hits_along_one_touch_are_one_point(double s)
    {
        var touch = new Bezier(Q(s, -2, 0, 1), Q(s, 0, 0, -1), Q(s, 2, 0, 1)).Edge;
        var result = ReferencePoints.Intersection(touch, new Rectangle(10 * s, 10 * s).Faces()[0]);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.DistanceTo(Point3D.Origin) <= 1e-6 * s, $"{result.Value}");
    }

    // Review 3's M3: an ellipse inside a cylinder touches it at (5s, 0, 0) and crosses it at (-4.75s, ±1.561s, 0); the face,
    // 190 degrees of the cylinder from -20, holds the touch and one crossing, so there are two points. At small sizes
    // neither the kernel's roots nor the section gives the touch: the distance's minima do
    private static Face PartCylinder(double s) =>
        new Cylinder(5 * s, 10 * s, Angle.FromDegrees(190), Placement.At(Q(s, 0, 0, -5), Angle.Zero, Angle.Zero, Angle.FromDegrees(-20)), Align.None)
            .Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    [InlineData(1.0)]
    public void A_touch_no_root_finds_is_found_by_the_distance_s_minima(double s)
    {
        var arc = new EllipticalCenterArc(Q(s, -1, 0), 6 * s, 2 * s, Angle.FromDegrees(-10), Angle.FromDegrees(180)).Edge;
        var result = ReferencePoints.Intersection(arc, PartCylinder(s));
        Assert.Equal(ModelingDiagnostics.IntersectionCount, result.Error?.Code);
        Assert.True(result.Error!.TryGetValue("count", out double count) && count == 2, result.Error.Message);
    }

    // The review's sixteen variants: the full ellipse with its seam at thirteen angles (at 0 the seam is at the touch), and
    // open arcs from -30, -10 and -60 degrees
    public static TheoryData<string, double> TouchVariants()
    {
        var data = new TheoryData<string, double>();
        foreach (double s in new[] { 1e-3, 1e-2, 1.0, 1e4 })
        {
            foreach (int seam in new[] { 0, 30, 60, 90, 120, 150, 180, 200, 220, 250, 280, 310, 340 })
                data.Add($"seam {seam}", s);
            foreach (int start in new[] { -30, -10, -60 })
                data.Add($"arc {start}", s);
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(TouchVariants))]
    public void Every_variant_of_the_touch_and_crossing_is_two_points(string variant, double s)
    {
        double angle = double.Parse(variant.Split(' ')[1], CultureInfo.InvariantCulture);
        var edge = variant.StartsWith("seam", StringComparison.Ordinal)
            ? new EllipticalCenterArc(Q(s, -1, 0), 6 * s, 2 * s, Angle.FromDegrees(angle), Angle.FromDegrees(360)).Edge
            : new EllipticalCenterArc(Q(s, -1, 0), 6 * s, 2 * s, Angle.FromDegrees(angle), Angle.FromDegrees(170 - angle)).Edge;
        var result = ReferencePoints.Intersection(edge, PartCylinder(s));
        Assert.Equal(ModelingDiagnostics.IntersectionCount, result.Error?.Code);
        Assert.True(result.Error!.TryGetValue("count", out double count) && count == 2, result.Error.Message);
    }

    // Review 3's S9: touches at a closed edge's seam, its runs going on round it
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e4)]
    public void A_circle_touching_a_plane_at_its_seam_touches_it_in_one_point(double s)
    {
        var circle = new CenterArc(Q(s, 0, 0), 5 * s, Angle.Zero, Angle.FullTurn).Edge;
        var side = new Rectangle(40 * s, 40 * s).Faces()[0].AsShape().Moved(Placement.At(Q(s, 5, 0, 0), Angle.Zero, Angle.FromDegrees(90))).As<Face>();
        var result = ReferencePoints.Intersection(circle, side);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.DistanceTo(Q(s, 5, 0, 0)) <= 1e-9 * s + 1e-12, $"{result.Value}");
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e4)]
    public void An_ellipse_touching_at_its_seam_is_settled(double s)
    {
        // Against the plane z = 0, the ellipse standing up with its seam (270 degrees) at the touch
        var standing = new EllipticalCenterArc(Q(s, 0, 0), 5 * s, 2 * s, Angle.FromDegrees(270), Angle.FromDegrees(360)).Edge
            .AsShape().Moved(Placement.At(Q(s, 0, 0, 2), Angle.FromDegrees(90))).As<Edge>();
        var onPlane = ReferencePoints.Intersection(standing, new Rectangle(40 * s, 40 * s).Faces()[0]);
        Assert.True(onPlane.IsSuccess, onPlane.Error?.Message);
        Assert.True(onPlane.Value.Z is var z && Math.Abs(z) <= 1e-9 * s + 1e-12, $"{onPlane.Value}");
        // Against the cylinder, the seam (0 degrees) at the touch: the touch and one crossing
        var full = new EllipticalCenterArc(Q(s, -1, 0), 6 * s, 2 * s, Angle.Zero, Angle.FromDegrees(360)).Edge;
        var inCylinder = ReferencePoints.Intersection(full, PartCylinder(s));
        Assert.True(inCylinder.Error!.TryGetValue("count", out double count) && count == 2, inCylinder.Error.Message);
    }

    // Review 3's S10: a simple touch refined by Newton's steps on the distance's slope, to 1e-12 of the size (asked: 1e-9),
    // against review 2's 4.6e-7 (an arc of radius 1e5) and 3.2e-4 (the parabola at 1e4)
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e3)]
    [InlineData(1e5)]
    public void An_arc_touching_a_plane_is_found_to_the_arithmetic(double r)
    {
        var arc = new ThreePointArc(P(-r * Math.Sin(0.5), 0, r - r * Math.Cos(0.5)), P(0, 0, 0), P(r * Math.Sin(0.5), 0, r - r * Math.Cos(0.5))).Edge;
        var result = ReferencePoints.Intersection(arc, new Rectangle(4 * r, 4 * r).Faces()[0]);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.DistanceTo(Point3D.Origin) <= 1e-12 * r, $"{result.Value}");
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e3)]
    [InlineData(1e4)]
    public void A_parabola_touching_a_plane_is_found_to_the_arithmetic(double s)
    {
        double x0 = 0.37 * s, x1 = -2 * s, x2 = 3 * s, c = 0.8;
        Point3D On(double x) => P(x, 0, c * (x - x0) * (x - x0) / s);
        var parabola = new Bezier(On(x1), P((x1 + x2) / 2, 0, c / s * ((x1 - x0) * (x2 - x0))), On(x2)).Edge;
        var result = ReferencePoints.Intersection(parabola, new Rectangle(40 * s, 40 * s).Faces()[0]);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(Math.Abs(result.Value.X - x0) <= 1e-12 * s, $"{result.Value}");
    }

    // A cubic z = f(x) from x = from to x = to as the Bezier that is exactly it, in the plane y = 0
    private static Edge CubicCurve(Func<double, double> f, Func<double, double> slope, double from, double to)
    {
        double h = (to - from) / 3;
        return new Bezier(P(from, 0, f(from)), P(from + h, 0, f(from) + h * slope(from)), P(to - h, 0, f(to) - h * slope(to)), P(to, 0, f(to))).Edge;
    }

    // Review 4's M4: z = x (x - 0.1)^2 crosses the plane at 0 and touches it at 0.1. Run from 1 to -1, the kernel's
    // intersection gives only the touch, the extrema only the touch, the section nothing; the proof finds the crossing
    [Theory]
    [InlineData(1.0, 1.0)]
    [InlineData(1.0, -1.0)]
    [InlineData(1e4, 1.0)]
    [InlineData(1e4, -1.0)]
    public void A_crossing_no_source_finds_beside_a_touch_is_found(double s, double direction)
    {
        var edge = CubicCurve(x => x * (x / s - 0.1) * (x / s - 0.1), x => (x / s - 0.1) * (x / s - 0.1) + 2 * x / s * (x / s - 0.1), -direction * s, direction * s);
        var result = ReferencePoints.Intersection(edge, new Rectangle(10 * s, 10 * s).Faces()[0]);
        Assert.Equal(ModelingDiagnostics.IntersectionCount, result.Error?.Code);
        Assert.True(result.Error!.TryGetValue("count", out double count) && count == 2, result.Error.Message);
    }

    // A crossing and a touch a gap apart, from 1e-1 down to 1e-4: z = H u (u - 1)^2 with u = x / gap and H = 1, so that each
    // keeps its own run within the tolerance (the crossing's about 1e-6 of the gap long, the touch's about 1e-3 of it)
    [Theory]
    [InlineData(1e-1)]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    public void A_crossing_and_a_touch_however_close_are_two_points(double gap)
    {
        double F(double x) => x / gap * (x / gap - 1) * (x / gap - 1);
        double Slope(double x) => ((x / gap - 1) * (x / gap - 1) + 2 * x / gap * (x / gap - 1)) / gap;
        foreach (var (from, to) in new[] { (-gap, 2 * gap), (2 * gap, -gap) })
        {
            var result = ReferencePoints.Intersection(CubicCurve(F, Slope, from, to), new Rectangle(10, 10).Faces()[0]);
            Assert.Equal(ModelingDiagnostics.IntersectionCount, result.Error?.Code);
            Assert.True(result.Error!.TryGetValue("count", out double count) && count == 2, $"from {from}: {result.Error.Message}");
        }
    }

    // The same pair with the slope a^2 at the crossing (z = x (x - a)^2 on [-1, 1]): for a gap of 1e-2 or less the curve is
    // within the tolerance of the plane all the way from the crossing to the touch, one meeting, which is one point or
    // unsettled; for 1e-1, two points
    [Theory]
    [InlineData(1e-1)]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    public void A_crossing_and_a_touch_in_one_run_are_one_point_or_unsettled(double a)
    {
        foreach (double direction in new[] { 1.0, -1.0 })
        {
            var edge = CubicCurve(x => x * (x - a) * (x - a), x => (x - a) * (x - a) + 2 * x * (x - a), -direction, direction);
            var result = ReferencePoints.Intersection(edge, new Rectangle(10, 10).Faces()[0]);
            if (a > 0.05)
                Assert.True(result.Error?.TryGetValue("count", out double count) == true && count == 2, result.Error?.Message);
            else if (result.IsSuccess)
                Assert.True(Math.Abs(result.Value.Z) <= 1e-6 && result.Value.X >= -0.01 && result.Value.X <= a + 0.01, $"{result.Value}");
            else
                Assert.Equal(ModelingDiagnostics.IntersectionUnsettled, result.Error?.Code);
        }
    }

    [Fact]
    public void A_curve_grazing_a_face_touches_it_in_one_point()
    {
        var graze = new Spline(P(0, 0, 1), P(5, 0, 0), P(10, 0, 1)).Edge;
        var at = ReferencePoints.Intersection(graze, new Rectangle(100, 100).Faces()[0]);
        Assert.True(at.IsSuccess, at.Error?.Message);
        Assert.True(at.Value.DistanceTo(P(5, 0, 0)) < 1e-6);
        var arc = ReferencePoints.Intersection(new ThreePointArc(P(-1, 0), P(0, 1), P(1, 0)).Edge, new Rectangle(100, 100).Faces()[0]);
        Assert.True(arc.Error!.TryGetValue("stretches", out double stretches) && stretches == 1, arc.Error.Message);
    }

    [Fact]
    public void Points_are_found_alike_from_many_threads()
    {
        var edge = Curve("spline", 1);
        var expected = Enumerable.Range(0, 64).Select(i => ReferencePoints.Along(edge, i / 63.0).Value).ToArray();
        var found = new Point3D[64];
        Parallel.For(0, 64, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => found[i] = ReferencePoints.Along(Curve("spline", 1), i / 63.0).Value);
        Assert.Equal(expected, found);
    }
}
