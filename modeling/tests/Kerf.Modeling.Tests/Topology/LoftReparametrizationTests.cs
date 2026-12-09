// ITEM24 (decision 62001): a curve composed with a strictly increasing cubic map is the same curve, of three times its
// degree, with the continuity its knots carry, and its ends kept exactly; the map is proved increasing from its poles.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class LoftReparametrizationTests
{
    // A map bent hard but increasing, u − s·sin(2πu)/2π (its slope 1 − s·cos 2πu), through its nodes
    private static LoftMap Bent(int spans = 16, double strength = 0.9)
    {
        var nodes = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var values = nodes.Select(u => u - strength * Math.Sin(2 * Math.PI * u) / (2 * Math.PI)).ToArray();
        return LoftMap.Interpolating(nodes, values)!;
    }

    public static TheoryData<string> Curves => ["line", "cubic spline", "spline with a corner", "rational quadratic", "rational quartic", "rational spline", "reversed spline"];

    private static HCurve Curve(string name) => name switch
    {
        "line" => new HCurve(1, [0, 0, 1, 1], [H4.Of(new Point3D(1, 2, 3), 1), H4.Of(new Point3D(11, -4, 7), 1)]),
        "cubic spline" => new HCurve(3, [0, 0, 0, 0, 0.3, 0.55, 1, 1, 1, 1], [.. new[] { (0.0, 0.0), (2, 5), (6, 6), (9, 1), (12, -3), (15, 2) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, 0.1 * p.Item1), 1))]),
        // A knot of full multiplicity: the curve turns a corner there, and the composed curve must keep it as C0
        "spline with a corner" => new HCurve(2, [0, 0, 0, 0.4, 0.4, 1, 1, 1], [.. new[] { (0.0, 0.0), (3, 4), (5, 0), (8, 3), (10, -1) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, 0), 1))]),
        // A half circle's quarter: weights 1, cos 45°, 1
        "rational quadratic" => new HCurve(2, [0, 0, 0, 1, 1, 1], [H4.Of(new Point3D(10, 0, 0), 1), H4.Of(new Point3D(10, 10, 0), Math.Sqrt(0.5)), H4.Of(new Point3D(0, 10, 0), 1)]),
        "rational quartic" => new HCurve(4, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [H4.Of(new Point3D(5, 0, 0), 1), H4.Of(new Point3D(5, 4, 1), 0.8), H4.Of(new Point3D(1, 6, 2), 1.1), H4.Of(new Point3D(-4, 4, 1), 0.7), H4.Of(new Point3D(-5, 0, 0), 1)]),
        "rational spline" => new HCurve(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [H4.Of(new Point3D(0, 0, 0), 1), H4.Of(new Point3D(1, 3, 0), 2), H4.Of(new Point3D(4, 4, 1), 0.5), H4.Of(new Point3D(6, 1, 0), 1.5), H4.Of(new Point3D(8, 0, 0), 1)]),
        "reversed spline" => new HCurve(3, [0, 0, 0, 0, 0.45, 0.7, 1, 1, 1, 1], [.. new[] { (15.0, 2.0), (12, -3), (9, 1), (6, 6), (2, 5), (0, 0) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, -p.Item2), 1))]),
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [MemberData(nameof(Curves))]
    public void A_composed_curve_is_the_curve_at_the_mapped_parameter(string name)
    {
        var curve = Curve(name);
        var map = Bent();
        Assert.True(map.Increasing);
        var (composed, bound) = LoftComposition.Compose(curve, map)!.Value;
        Assert.Equal(3 * curve.Degree, composed.Degree);
        Assert.InRange(bound, 0, 1e-12);
        // Its ends exactly, and every point within the bound (and roundoff) of the curve's at the mapped parameter
        Assert.Equal(curve.Poles[0], composed.Poles[0]);
        Assert.Equal(curve.Poles[^1], composed.Poles[^1]);
        for (int i = 0; i <= 2000; i++)
        {
            var u = i / 2000.0;
            Assert.InRange(composed.PointAt(u).DistanceTo(curve.PointAt(map.At(u))), 0, 1e-12);
        }
        // Polynomial in, polynomial out: weights of exactly 1
        if (!curve.IsRational)
            Assert.All(composed.Poles, h => Assert.Equal(1, h.W));
    }

    [Fact]
    public void The_composed_knots_carry_the_continuity_of_the_map_and_the_curve()
    {
        var map = Bent();
        // At the map's knots C2 (9 − 2 = 7 times for a cubic's 9); where the map reaches the curve's corner, C0 (6 times
        // for a quadratic's 6)
        var smooth = LoftComposition.Compose(Curve("cubic spline"), map)!.Value.Curve;
        foreach (var (_, times) in smooth.InnerKnots())
            Assert.Equal(7, times);
        var corner = LoftComposition.Compose(Curve("spline with a corner"), map)!.Value.Curve;
        var at = map.Inverse(0.4);
        Assert.Contains(corner.InnerKnots(), k => Math.Abs(k.U - at) < 1e-12 && k.Times == 6);
        // Across the corner the composed curve still turns: its tangents either side are the curve's
        var (before, after) = (corner.TangentAt(at - 1e-9), corner.TangentAt(at + 1e-9));
        Assert.True(before.Dot(after) < 0.99);
    }

    [Fact]
    public void A_map_is_proved_increasing_or_not_at_all()
    {
        // Interpolating values that go back is not increasing; nor is a bend too strong for its nodes
        var nodes = new[] { 0, 0.25, 0.5, 0.75, 1 };
        Assert.False(LoftMap.Interpolating(nodes, [0, 0.4, 0.3, 0.8, 1])!.Increasing);
        Assert.True(Bent(16, 0.9).Increasing);
        Assert.False(Bent(4, 1.6).Increasing);
        // Its inverse undoes it
        var map = Bent();
        for (int i = 0; i <= 100; i++)
            Assert.Equal(i / 100.0, map.At(map.Inverse(i / 100.0)), 1e-14);
        // Too few nodes for a cubic
        Assert.Null(LoftMap.Interpolating([0, 0.5, 1], [0, 0.5, 1]));
    }
}
