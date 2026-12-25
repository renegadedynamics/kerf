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

    [Fact]
    public void The_curve_as_it_was_is_the_kernels_as_the_upgrade_note_says()
    {
        var points = Round(5);
        var was = new Curve(global::Kerf.Construction.ShapeFactory.FromCurve(
            BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true, Tolerance = 1e-6 }).Value).Value);
        Check.AlmostEqual(75.6287, was.Length, 4);
        Check.AlmostEqual(75.0336, new Spline(points, periodic: true).Length, 4);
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
