// Points fixed in space from geometry and numbers (decisions 84001 and 84002), and the variant sweep the brief asks: each
// fraction at the ends, the middle and 1e-12 from an end, on every kind of curve, reversed, across a seam, tiny and huge
using Kerf.Geometry;
using Kerf.Construction;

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
            Assert.Equal(f, ReferencePoints.FractionAt(edge, ReferencePoints.Along(edge, f).Value).Value, 7);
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
        Assert.Equal(ModelingDiagnostics.PointNotOnCurve, ReferencePoints.FractionAt(edge, P(0, 1)).Error!.Code);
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
