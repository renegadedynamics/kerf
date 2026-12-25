// A closed Spline is the same curve whichever of its points comes first (decision 84507, issue 209).
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class ClosedSplineTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Point3D[] Round(int n, double radius = 12) =>
        [.. Enumerable.Range(0, n).Select(i => P(radius * Math.Cos(i * Math.Tau / n), radius * Math.Sin(i * Math.Tau / n)))];

    private static readonly Dictionary<string, Point3D[]> Sets = new()
    {
        ["round of 3"] = Round(3),
        ["round of 5"] = Round(5),
        ["round of 12"] = Round(12),
        ["three uneven"] = [P(0, 0), P(10, 1), P(3, 7)],
        ["blob"] = [P(10, 0), P(3, 6), P(-8, 7), P(-6, -2), P(2, -9)],
        ["uneven"] = [P(0, 0), P(0.1, 0), P(10, 0), P(10, 3), P(9.8, 3.1), P(0, 4)],
        ["in space"] = [P(20, 0, 0), P(0, 10, 8), P(-20, 0, 3), P(0, -10, -6), P(5, -3, 10)],
        ["there and back"] = [P(0, 0), P(5, 2), P(9, 0), P(5, 2 + 1e-4)],
    };

    public static TheoryData<string> Names() => new(Sets.Keys);

    private static double Extent(IEnumerable<SplinePoint> points) => points.Max(p => p.Point.DistanceTo(points.First().Point));

    // The most two closed curves of one length are apart, position for position by length from `from`'s start, b begun at `offset`
    private static double Apart(Edge a, Edge b, double offset, bool reversed = false)
    {
        double worst = 0;
        for (int k = 0; k < 400; k++)
        {
            double u = a.Range.Minimum + a.Range.Length * k / 400, v = reversed ? offset - u : u + offset;
            double period = b.Range.Length;
            v -= period * Math.Floor(v / period);
            worst = Math.Max(worst, a.AsCurve().Evaluate(u).DistanceTo(b.AsCurve().Evaluate(v)));
        }
        return worst;
    }

    private static double Chords(IReadOnlyList<SplinePoint> points, int count) =>
        Enumerable.Range(0, count).Sum(i => points[i].Point.DistanceTo(points[(i + 1) % points.Count].Point));

    // The bend either side of each point, by the curve's own second derivative just inside the pieces
    private static double LargestBendJump(Edge edge, IReadOnlyList<SplinePoint> points, Func<int, bool> counted)
    {
        var curve = edge.AsCurve();
        double period = Chords(points, points.Count), worst = 0, size = 0;
        for (int i = 0; i < points.Count; i++)
        {
            double at = Chords(points, i), h = 1e-7 * period;
            var after = curve.Derivative(at + h, 2);
            var before = curve.Derivative(i == 0 ? period - h : at - h, 2);
            size = Math.Max(size, after.Magnitude);
            if (counted(i))
                worst = Math.Max(worst, (after - before).Magnitude);
        }
        return worst / size;
    }

    [Theory]
    [MemberData(nameof(Names))]
    public void The_curve_is_the_same_whichever_point_comes_first_and_either_way_round(string name)
    {
        SplinePoint[] points = [.. Sets[name].Select(p => new SplinePoint(p))];
        var first = new Spline(points, periodic: true).Edge;
        Assert.True(first.IsClosed);
        double extent = Extent(points);
        for (int k = 0; k < points.Length; k++)
        {
            var begun = new Spline([.. points.Skip(k), .. points.Take(k)], periodic: true).Edge;
            Assert.True(Apart(first, begun, -Chords(points, k)) <= 1e-12 * extent, $"begun at {k}: {Apart(first, begun, -Chords(points, k)):G3}");
        }
        var back = new Spline([points[0], .. points.Skip(1).Reverse()], periodic: true).Edge;
        Assert.True(Apart(first, back, back.Range.Length, reversed: true) <= 1e-12 * extent);
        // Through every point, its direction and bend running on over each
        for (int i = 0; i < points.Length; i++)
            Assert.True(first.AsCurve().Evaluate(Chords(points, i)).DistanceTo(points[i].Point) <= 1e-13 * extent);
        Assert.True(LargestBendJump(first, points, _ => true) < 1e-4, $"{LargestBendJump(first, points, _ => true):G3}");
    }

    [Fact]
    public void Points_on_a_circle_give_a_curve_as_even_as_they_are()
    {
        // Through 5 points on a circle of 12 it strayed 0.572 beside the first and 0.113 opposite
        foreach (int n in new[] { 3, 5, 6, 12, 300 })
        {
            var curve = new Spline(Round(n), periodic: true).Edge.AsCurve();
            var range = new Spline(Round(n), periodic: true).Edge.Range;
            var off = Enumerable.Range(0, n).Select(s => Enumerable.Range(0, 101)
                .Max(j => Math.Abs(curve.Evaluate(range.Minimum + range.Length * (s + j / 100.0) / n).DistanceTo(P(0, 0)) - 12))).ToArray();
            output.WriteLine($"{n}: {string.Join(" ", off.Select(o => o.ToString("F4")))}");
            Assert.True(off.Max() - off.Min() < 1e-11);
        }
    }

    [Fact]
    public void With_tangents_the_curve_is_as_even_and_bends_on_over_the_free_points()
    {
        var plane = new Frame3D(P(0, 0), new Direction3D(1, 1, 0), new Direction3D(0, 0, 1));
        foreach (var condition in new SplineTangent[] { new SplineTangent.Along(new Vector3D(1, 0.2, 0)), new SplineTangent.TangentTo(plane) })
            foreach (double? weight in new double?[] { null, 0.6 })
            {
                SplinePoint[] points = [P(10, 0), new SplinePoint(P(3, 6)) { Weight = weight }.With(condition), P(-8, 7), P(-6, -2), P(2, -9)];
                var first = new Spline(points, periodic: true).Edge;
                for (int k = 0; k < points.Length; k++)
                {
                    var begun = new Spline([.. points.Skip(k), .. points.Take(k)], periodic: true).Edge;
                    Assert.True(Apart(first, begun, -Chords(points, k)) <= 1e-11 * 20, $"{condition}, {weight}, begun at {k}: {Apart(first, begun, -Chords(points, k)):G3}");
                }
                Assert.True(LargestBendJump(first, points, i => i != 1) < 1e-4);
            }
    }

    [Fact]
    public void A_curve_that_stops_at_its_first_point_is_made()
    {
        // Out and back over one path: the curve's speed at its two ends is nothing, which the kernel would read as no tangent
        Point3D[] points = [P(0, 0), P(5, 2), P(9, 0), P(5, 2)];
        var first = Spline.Make(points, periodic: true);
        Assert.True(first.IsSuccess);
        var begun = new Spline([points[1], points[2], points[3], points[0]], periodic: true).Edge;
        SplinePoint[] given = [.. points.Select(p => new SplinePoint(p))];
        Assert.True(Apart(first.Value.Edge, begun, -Chords(given, 1)) < 1e-11);
    }

    // ---- review 1 ----

    private static SplinePoint Along(double x, double y, double dx, double dy) => new SplinePoint(P(x, y)).With(new SplineTangent.Along(new Vector3D(dx, dy, 0)));

    [Theory]
    [InlineData(5)]
    [InlineData(0.5)]
    [InlineData(0.01)]
    [InlineData(1e-4)]
    [InlineData(0)]
    public void A_direction_asked_at_a_tip_is_taken_however_near_the_points_beside_it_are(double gap)
    {
        // Its length came from those points and went to nothing with the gap: a flat line of 18, 90 degrees from the direction
        SplinePoint[] points = [Along(0, 0, 0, -1), P(5, -gap), P(10, 0), P(5, gap)];
        var first = new Spline(points, periodic: true).Edge;
        for (int k = 0; k < 4; k++)
        {
            var edge = new Spline([.. points.Skip(k), .. points.Take(k)], periodic: true).Edge;
            Assert.True(Apart(first, edge, -Chords(points, k)) < 1e-11 * 10);
        }
        var speed = first.AsCurve().Derivative(0, 1);
        Assert.InRange(speed.Magnitude, 1 - 1e-12, 1 + 1e-12);
        Assert.True(SplineBuilder.AngleBetween(speed, new Vector3D(0, -1, 0)) < 1e-9);
        // Asked for, the direction rounds the tip: the curve goes out to a side of it. With none asked, the tip is as sharp as its points
        Assert.True(gap > 0.5 || first.Length > new Spline(points.Select(p => p.Point), periodic: true).Length);
    }

    [Fact]
    public void The_reported_flat_line_is_a_loop()
    {
        var loop = new Spline([Along(0, 0, 0, 1), P(5, 0), P(9, 0), P(5, 0)], periodic: true);
        output.WriteLine($"length {loop.Length}");
        Assert.True(loop.Length > 18.5);
        Assert.True(loop.TangentAt(0).AngleTo(new Vector3D(0, 1, 0)).Degrees < 1e-6);
    }

    [Fact]
    public void A_direction_asked_where_a_plane_meets_a_curve_that_stops_is_refused_not_made_up()
    {
        // Out and back over one line, the curve stops at its ends: it has no direction to take into a plane there
        var plane = new Frame3D(P(0, 0), new Direction3D(1, 1, 0), new Direction3D(0, 0, 1));
        var face = (Face)global::Kerf.Construction.Primitives.Box(4, 4, 4).Value.Shape.Faces().OrderBy(f => f.Center().X).Last();
        foreach (var condition in new SplineTangent[] { new SplineTangent.TangentTo(plane), new SplineTangent.TangentToFace(face) })
        {
            var at = condition is SplineTangent.TangentTo ? P(0, 0) : face.Center();
            Point3D Out(double x) => at + new Vector3D(x, 0.5 * x, 0);
            var flat = Spline.Make([new SplinePoint(at).With(condition), Out(5), Out(9), Out(5)], periodic: true);
            Assert.Equal(ModelingDiagnostics.SplineTangentUndefined, flat.Error?.Code);
            // Where it runs on, the direction is in the plane, at the speed of one asked outright
            var made = Spline.Make([new SplinePoint(at).With(condition), Out(5), Out(9), Out(5) + new Vector3D(0, 3, 0)], periodic: true);
            Assert.True(made.IsSuccess, made.Error?.Message);
            var speed = made.Value.Edge.AsCurve().Derivative(0, 1);
            Assert.InRange(speed.Magnitude, 1 - 1e-12, 1 + 1e-12);
            Assert.True(Math.Abs(speed.Dot(condition is SplineTangent.TangentTo ? new Vector3D(1, 1, 0).Normalized() : face.NormalAt(at))) < 1e-9);
        }
    }

    [Fact]
    public void Two_splines_out_and_back_joined_smooth_make_a_lens_or_say_why_not()
    {
        var there = new Spline([Along(0, 0, 0, 1), P(10, 0)]);
        var back = new Spline([P(10, 0), P(0, 0)]);
        var lens = Curve.Join([there, back], [0, 1]);
        Assert.True(lens.IsSuccess, lens.Error?.Message);
        Assert.All(lens.Value.Joins().Value, j => Assert.True(j.Smooth));
        var face = FillOutline(lens.Value).Value;
        output.WriteLine($"area {face.Area}");
        Assert.True(face.IsValid && face.Area > 10);
        Assert.True(lens.Value.Edges()[0].PositionAt(0.5).Y > 1 && lens.Value.Edges()[1].PositionAt(0.5).Y < -1);
        // With no direction anywhere, both stop where they turn, and there is none to share
        var flat = Curve.Join([new Spline([P(0, 0), P(10, 0)]), back], [0, 1]);
        Assert.Equal(ModelingDiagnostics.JoinNotSmooth, flat.Error?.Code);
        Assert.Contains("turns straight back", flat.Error!.Message, StringComparison.Ordinal);
        // Three points on a line, the same: what is left of the derivative is rounding, and pointed anywhere
        var three = Curve.Join([new Spline([P(0, 0), P(5, 2), P(9, 0)]), new Spline([P(9, 0), P(5, 2), P(0, 0)])], [0, 1]);
        Assert.Equal(ModelingDiagnostics.JoinNotSmooth, three.Error?.Code);
    }

    [Theory]
    [InlineData(1e103)]   // a curve of NaN was given here
    [InlineData(1e150)]
    [InlineData(1e155)]
    [InlineData(1e300)]
    public void Points_too_far_apart_to_measure_are_refused(double size)
    {
        foreach (SplinePoint start in new[] { new SplinePoint(P(0, 0)), Along(0, 0, 1, 0) })
            Assert.Equal(ModelingDiagnostics.SplineFailed, Spline.Make([start, P(size, 0), P(0, size)], periodic: true).Error?.Code);
    }

    [Fact]
    public void Points_as_far_apart_as_can_be_evaluated_make_the_same_curve_as_near_ones()
    {
        foreach (SplinePoint start in new[] { new SplinePoint(P(0, 0)), Along(0, 0, 1, -1) })
            Assert.Equal(new Spline([start, P(1, 0), P(0, 1)], periodic: true).Length,
                         new Spline([start, P(1e101, 0), P(0, 1e101)], periodic: true).Length / 1e101, 1e-12);
    }

    [Fact]
    public void A_weight_too_small_to_hold_the_direction_asks_for_a_larger_one()
    {
        var tiny = Spline.Make([Along(0, 0, 0, 1) with { Weight = 1e-300 }, P(5, 0), P(0, 5)], periodic: true);
        Assert.Equal(ModelingDiagnostics.SplineFailed, tiny.Error?.Code);
        Assert.Contains("Give the point a larger Weight.", tiny.Error!.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(1e200)]
    [InlineData(1e308)]
    public void A_weight_that_overflows_is_refused(double weight) =>
        Assert.Equal(ModelingDiagnostics.SplineFailed, Spline.Make([Along(0, 0, 1, 0) with { Weight = weight }, P(5, 0), P(0, 5)], periodic: true).Error?.Code);

    [Fact]
    public void Every_point_is_on_the_curve_far_out_and_however_uneven_the_steps()
    {
        // Up to 2.4e-8 of the extent off, where a pole was reached from a piece ten thousandth of its neighbour's length
        var r = new Random(4);
        double U(double a, double b) => a + (b - a) * r.NextDouble();
        foreach (double off in new[] { 0, 1e5 })
            foreach (double least in new[] { 1, 1e-2, 1e-4 })
                for (int k = 0; k < 100; k++)
                {
                    var points = Enumerable.Range(0, r.Next(3, 30)).Select(_ => P(off + U(-10, 10), off + U(-10, 10))).ToList();
                    for (int j = 1; j < points.Count; j += 3)
                        points[j] = points[j - 1] + new Vector3D(U(1, 2), U(-1, 1), 0) * least;
                    var curve = new Spline(points, periodic: true).Edge.AsCurve();
                    double at = 0;
                    for (int i = 0; i < points.Count; at += points[i].DistanceTo(points[(i + 1) % points.Count]), i++)
                        Assert.InRange(curve.Evaluate(at).DistanceTo(points[i]), 0, 1e-9 * 20);
                }
    }

    // The upgrade note's recipe for a tangent: the old curve is the kernel's, given the tangent times the weight
    [Fact]
    public void The_curve_with_a_tangent_as_it_was_is_the_kernels_as_the_upgrade_note_says()
    {
        Point3D[] points = [P(10, 0), P(3, 6), P(-8, 7), P(-6, -2), P(2, -9)];
        var direction = new Vector3D(1, 0.2, 0).Normalized();
        var was = BSplineCurve3D.Interpolate(points, new InterpolationOptions
        {
            Periodic = true, Tolerance = 1e-6, ScaleTangents = false,
            Tangents = [default, direction * 0.6, default, default, default],
        }).Value;
        // As the base (1fb32e834) made it, by its length and its place at 0.3 of its parameter
        var edge = global::Kerf.Construction.ShapeFactory.FromCurve(was).Value;
        output.WriteLine($"{edge.Length:R} {edge.PositionAt(0.3)}");
        Check.AlmostEqual(OldLength, edge.Length, 9);
        var now = new Spline([points[0], new SplinePoint(points[1]) { Weight = 0.6 }.With(new SplineTangent.Along(direction)), .. points[2..].Select(p => new SplinePoint(p))], periodic: true);
        Assert.True(Math.Abs(now.Length - edge.Length) > 1e-3);
    }

    private const double OldLength = 56.108800310522376;

    [Fact]
    public void The_curve_as_it_was_is_the_kernels_as_the_upgrade_note_says()
    {
        var points = Round(5);
        var was = new Curve(global::Kerf.Construction.ShapeFactory.FromCurve(
            BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true, Tolerance = 1e-6 }).Value).Value);
        Check.AlmostEqual(75.6287, was.Length, 4);
        Check.AlmostEqual(75.0336, new Spline(points, periodic: true).Length, 4);
    }

    // And for a join: each spline given the direction the old curve has at each join. What held those was the kernel's one closed
    // curve through all the points; with them given, Join makes each spline as it did, weights and conditions of its own kept
    [Fact]
    public void A_join_as_it_was_is_made_by_giving_the_old_directions_as_the_upgrade_note_says()
    {
        Point3D[] points = [P(0, 0), P(6, 3), P(12, 1), P(15, 8), P(9, 14), P(3, 11), P(-4, 6)];
        int[][] parts = [[0, 1, 2], [2, 3, 4, 5], [5, 6, 0]];
        var whole = KernelSpline.Closed(points).Edges()[0];
        Vector3D Old(int i) => whole.AsCurve().Derivative(points.Take(i).Zip(points.Skip(1), (a, b) => a.DistanceTo(b)).Sum(), 1);
        SplinePoint At(int i, bool end)
        {
            var point = new SplinePoint(points[i]) { Weight = i == 2 ? 0.7 : null };
            return end ? point.With(new SplineTangent.Along(Old(i))) : point;
        }
        Spline[] Parts(bool given) => [.. parts.Select(p => new Spline([.. p.Select((i, k) => At(i, given && (k == 0 || k == p.Length - 1)))]))];
        var expected = Parts(true);
        var made = Curve.Join(Parts(true), [0, 1, 2]).Value.Edges();
        var now = Curve.Join(Parts(false), [0, 1, 2]).Value.Edges();
        for (int i = 0; i < 3; i++)
            for (int k = 0; k <= 10; k++)
                Assert.InRange(made[i].PositionAt(k / 10.0).DistanceTo(expected[i].Edge.PositionAt(k / 10.0)), 0, 1e-12);
        Assert.True(now[0].PositionAt(0.5).DistanceTo(made[0].PositionAt(0.5)) > 1e-3);
    }

    [Fact]
    public void A_face_a_loft_and_a_sweep_of_one_are_made()
    {
        var blob = new Spline(Sets["blob"], periodic: true);
        var face = FillOutline(blob).Value;
        Assert.True(face.IsValid);
        Assert.True(Extrude(face, 5).Value.IsValid);
        var loft = Loft([face, (Sketch)(Placement.Translation(0, 0, 8) * face)]);
        Assert.True(loft.IsSuccess);
        var ring = new Spline(Sets["in space"], periodic: true);
        var tube = Sweep((Sketch)(ring.PlacementAt(0) * new Circle(1)), ring);
        Assert.True(tube.IsSuccess, tube.IsSuccess ? "" : tube.Error!.Message);
    }
}
