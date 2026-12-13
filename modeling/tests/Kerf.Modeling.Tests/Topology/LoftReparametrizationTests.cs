// ITEM24 (decision 3075): a curve composed with a strictly increasing cubic map is the same curve, of three times its
// degree; the map is proved increasing from its poles. ONELOFT (decision 90101): the loft's curve is that composition
// fitted, at a lower degree where it can be, within a proved 1e-8 mm, with the continuity the knots carry and its ends
// kept exactly.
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

    /// <summary>
    /// The exact composition C(φ(u)), of degree 3p (decision 3075's loft curve, now the measure a fit is proved against,
    /// decision 90101): its Bézier pieces between the map's knots and where the map reaches the curve's, joined C0.
    /// </summary>
    internal static HCurve Exact(HCurve curve, LoftMap map)
    {
        var composition = new LoftComposition(curve, map);
        var ends = map.Knots.Skip(1).SkipLast(1).Concat(composition.Breaks().Select(b => b.U)).Where(u => u > 1e-12 && u < 1 - 1e-12)
            .Order().Aggregate(new List<double> { 0 }, (list, u) => { if (u - list[^1] > 1e-12) list.Add(u); return list; });
        ends.Add(1);
        var n = 3 * curve.Degree;
        var knots = new List<double>();
        var poles = new List<H4>();
        for (int j = 0; j + 1 < ends.Count; j++)
        {
            var piece = composition.Span(ends[j], ends[j + 1]).Select(h => composition.Shifted(h, 1)).ToArray();
            poles.AddRange(j == 0 ? piece : piece.Skip(1));
            for (int m = 0; m < (j == 0 ? n + 1 : n); m++)
                knots.Add(ends[j]);
        }
        for (int m = 0; m <= n; m++)
            knots.Add(1);
        return new HCurve(n, [.. knots], [.. poles]);
    }

    [Theory]
    [MemberData(nameof(Curves))]
    public void A_composed_curve_is_the_curve_at_the_mapped_parameter(string name)
    {
        var curve = Curve(name);
        var map = Bent();
        Assert.True(map.Increasing);
        var composed = Exact(curve, map);
        Assert.Equal(3 * curve.Degree, composed.Degree);
        for (int i = 0; i <= 2000; i++)
        {
            var u = i / 2000.0;
            Assert.InRange(composed.PointAt(u).DistanceTo(curve.PointAt(map.At(u))), 0, 1e-12);
        }
    }

    // ONELOFT (decision 90101): the loft's curve is a fit at the column's degree, raised only where that can't come within
    // 1e-8 mm on the composition's own spans; at 3p, whose space holds the composition, it always can
    public static TheoryData<string, int> Fits => new()
    {
        { "line", 1 }, { "cubic spline", 3 }, { "cubic spline", 9 }, { "spline with a corner", 2 }, { "spline with a corner", 6 },
        { "rational quadratic", 2 }, { "rational quadratic", 6 }, { "rational quartic", 12 }, { "rational spline", 9 }, { "reversed spline", 9 },
    };

    [Theory]
    [MemberData(nameof(Fits))]
    public void A_fit_is_within_its_proved_bound_of_the_curve_at_the_mapped_parameter(string name, int degree)
    {
        var curve = Curve(name);
        var map = Bent();
        var finer = degree >= 3 * curve.Degree;
        var fitted = LoftFit.Fit([new LoftComposition(curve, map)], degree, [1e-8], 4096, finer);
        if (fitted is not { } fit)
        {
            // Only below the composition's degree may a fit on its spans fail
            Assert.False(finer);
            return;
        }
        var (made, bound) = (fit.Curves[0], fit.Bounds[0]);
        Assert.Equal(degree, made.Degree);
        Assert.InRange(bound, 0, 1e-8);
        // Its ends exactly, and every point within the bound of the curve's at the mapped parameter
        Assert.Equal(curve.Poles[0], made.Poles[0]);
        Assert.Equal(curve.Poles[^1], made.Poles[^1]);
        for (int i = 0; i <= 2000; i++)
        {
            var u = i / 2000.0;
            Assert.InRange(made.PointAt(u).DistanceTo(curve.PointAt(map.At(u))), 0, bound + 1e-14);
        }
        // Polynomial in, polynomial out: weights of exactly 1
        if (!curve.IsRational)
            Assert.All(made.Poles, h => Assert.Equal(1, h.W));
        // No more poles than the exact composition's, below its degree
        if (!finer)
            Assert.True(made.Poles.Length <= Exact(curve, map).Poles.Length);
    }

    [Fact]
    public void A_fit_far_from_the_origin_is_proved_as_near()
    {
        // The same cubic 4e5 mm out: the bound is held about the curve's start, so its rounding is the curve's size's
        var curve = Curve("cubic spline");
        var far = new HCurve(curve.Degree, curve.Knots, [.. curve.Poles.Select(h => H4.Of(h.Point + new Vector3D(4e5, -3e5, 2e5), 1))]);
        var fit = LoftFit.Fit([new LoftComposition(far, Bent())], 9, [1e-8], 4096, true);
        Assert.NotNull(fit);
        Assert.InRange(fit.Value.Bounds[0], 0, 1e-8);
    }

    [Fact]
    public void The_fitted_knots_carry_the_continuity_of_the_map_and_the_curve()
    {
        var map = Bent();
        // At the map's knots C2 (a cubic's knots there once); where the map reaches the curve's corner, C0 (a quadratic's
        // twice)
        var smooth = LoftFit.Fit([new LoftComposition(Curve("cubic spline"), map)], 3, [1e-8], 4096, true)!.Value.Curves[0];
        foreach (var u in map.Knots.Skip(4).SkipLast(4))
            Assert.Contains(smooth.InnerKnots(), k => Math.Abs(k.U - u) < 1e-12);
        var corner = LoftFit.Fit([new LoftComposition(Curve("spline with a corner"), map)], 6, [1e-8], 4096, true)!.Value.Curves[0];
        var at = map.Inverse(0.4);
        Assert.Contains(corner.InnerKnots(), k => Math.Abs(k.U - at) < 1e-12 && k.Times == 6);
        // Across the corner the fitted curve still turns: its tangents either side are the curve's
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
