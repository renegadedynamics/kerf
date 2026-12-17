// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// Lengths, and positions by length, on B-splines with spans only a few units in the last place of their knots wide
/// (decision 92101): the reference is <see cref="ExactSpans"/>, the spline's spans extracted as Bézier arcs in exact rationals.
/// </summary>
public class NarrowSpanLengthTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // The poles of the crowded-knot wave (decision 3151), x = 0.25 i, z = 0.5 sin 0.3 i, on knots crowded toward the end
    // (1 - (1 - k)^power) or about 0.5
    private static (Point3D[] Poles, double[] Distinct, double[] Flat) Wave(int degree, int count, int power, string where)
    {
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        int spans = count - degree;
        var distinct = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).Select(k => where switch
        {
            "end" => 1 - Math.Pow(1 - k, power),
            "start1" => 1 + Math.Pow(k, power),
            _ => 0.5 + Math.Sign(k - 0.5) * Math.Pow(Math.Abs(2 * k - 1), power) / 2,
        }).ToArray();
        distinct[0] = where == "start1" ? 1 : 0;
        distinct[^1] = where == "start1" ? 2 : 1;
        var flat = Enumerable.Repeat(distinct[0], degree).Concat(distinct).Concat(Enumerable.Repeat(distinct[^1], degree)).ToArray();
        return (poles, distinct, flat);
    }

    private static BSplineCurve3D Make(Point3D[] poles, double[] distinct, int degree, double[]? weights = null) =>
        new(poles, distinct, distinct.Select((_, i) => i == 0 || i == distinct.Length - 1 ? degree + 1 : 1).ToArray(), degree,
            weights: weights);

    // The least span in units in the last place of its knots
    private static double LeastUlps(double[] distinct) => Enumerable.Range(1, distinct.Length - 1).Min(i =>
        (distinct[i] - distinct[i - 1]) / (Math.BitIncrement(Math.Abs(distinct[i])) - Math.Abs(distinct[i])));

    // How near a point by length can be: 1e-7, or four times what one ulp of the parameter moves the point in the narrowest
    // span (decision 3149's bar): in a span of an ulp or two, no parameter gives a point nearer than about its chord
    private static double Bar(ExactSpans exact) => Math.Max(1e-7, 4 * Enumerable.Range(1, exact.Knots.Length - 1).Max(i =>
    {
        double ulps = (exact.Knots[i] - exact.Knots[i - 1]) / (Math.BitIncrement(Math.Abs(exact.Knots[i])) - Math.Abs(exact.Knots[i]));
        return (exact.At(i - 1, 1) - exact.At(i - 1, 0)).Magnitude / Math.Max(1, ulps);
    }));

    public static TheoryData<int, int, string> Cases()
    {
        var data = new TheoryData<int, int, string>();
        foreach (int degree in new[] { 3, 5, 9 })
            foreach (int power in new[] { 5, 6, 7, 8 })
                data.Add(degree, power, "end");
        foreach (int degree in new[] { 3, 5 })
            data.Add(degree, 8, "middle");
        return data;
    }

    [Theory] // the open item of decision 3151: 1-(1-k)⁸ at degree 9 measured 1.2% long; now right within 1e-9
    [MemberData(nameof(Cases))]
    public void A_spline_with_spans_a_few_ulps_wide_has_its_exact_length(int degree, int power, string where)
    {
        var (poles, distinct, flat) = Wave(degree, 100, power, where);
        BSplineCurve3D spline;
        try
        {
            spline = Make(poles, distinct, degree);
        }
        catch (ArgumentException)
        {
            // Knots an ulp or so apart are refused when the spline is made (OCCT's "Knots interval values too close")
            Assert.True(LeastUlps(distinct) < 10, $"refused at {LeastUlps(distinct)} ulps");
            return;
        }

        var exact = new ExactSpans(poles, flat, degree);
        var edge = ShapeFactory.FromCurve(spline).Value;
        var curve = new Curve([edge]);
        double total = exact.Length;
        Assert.Equal(total, edge.Length, 1e-9 * total);
        Assert.Equal(total, curve.Length, 1e-9 * total);
    }

    [Theory] // on knots 1 + k^power on [1, 2] the crowded spans come first, and base moved every point past them by its error
    [InlineData(9, 8, "start1")] // spans from an ulp or two
    [InlineData(9, 7, "start1")] // from about 90 ulps
    [InlineData(5, 7, "start1")]
    [InlineData(9, 8, "end")]
    [InlineData(9, 7, "end")]
    [InlineData(5, 7, "end")]
    [InlineData(3, 6, "end")]
    [InlineData(5, 5, "end")]
    public void Points_by_length_on_and_past_ulp_wide_spans_are_at_the_nearest_parameter(int degree, int power, string where)
    {
        var (poles, distinct, flat) = Wave(degree, 100, power, where);
        BSplineCurve3D spline;
        try
        {
            spline = Make(poles, distinct, degree);
        }
        catch (ArgumentException)
        {
            Assert.True(LeastUlps(distinct) < 10, $"refused at {LeastUlps(distinct)} ulps");
            return;
        }

        var exact = new ExactSpans(poles, flat, degree);
        var edge = ShapeFactory.FromCurve(spline).Value;
        var curve = edge.AsCurve();
        double total = exact.Length, first = curve.Range.Minimum, slack = 1e-9 * total;
        Assert.Equal(total, edge.Length, slack);
        // The parameter given is within two ulps of the length asked for, the exact length from the start to two ulps below
        // it short of that length and to two above it past it: in a span a few ulps wide no parameter is nearer, and in a
        // wide one two ulps are far below 1e-9 of the length
        foreach (double f in new[] { 0, 1e-4, 1e-3, 0.005, 0.01, 0.25, 0.5, 0.75, 0.99, 0.995, 0.999, 0.9995, 0.9999, 0.99995, 1 })
        {
            double target = f * total, u = curve.ParameterAtLength(target, first).Value;
            double below = exact.LengthTo(Math.BitDecrement(Math.BitDecrement(u))), above = exact.LengthTo(Math.BitIncrement(Math.BitIncrement(u)));
            Assert.True(below <= target + slack && above >= target - slack, $"{f}: the length to the parameter {u:R} two ulps either side is {below:R} to {above:R}, for {target:R}");
            // The edge's position is the point at that parameter, asked for by the curve's own length
            double own = curve.ParameterAtLength(curve.Length * f, first).Value;
            Assert.True((edge.PositionAt(f) - curve.Evaluate(own)).Magnitude < 1e-12, $"{f}: the position isn't at the parameter");
        }

        // Past the crowd every span is wide, and the point is the exact one within 1e-7
        if (where == "start1")
        {
            foreach (double f in new[] { 0.25, 0.5, 0.75, 1 })
            {
                double off = (edge.PositionAt(f) - exact.AtLength(f * total)).Magnitude;
                Assert.True(off < 1e-7, $"{f}: {off} off");
            }
        }
    }

    [Fact] // the edge's location (a translation and a scale) and a rational spline: the local evaluation carries both
    public void A_located_scaled_rational_spline_on_ulp_wide_spans_has_its_exact_length()
    {
        var (poles, distinct, flat) = Wave(5, 60, 8, "end");
        var weights = poles.Select((_, i) => 1 + 0.5 * Math.Cos(0.7 * i)).ToArray();
        var exact = new ExactSpans(poles, flat, 5, weights);
        var edge = ShapeFactory.FromCurve(Make(poles, distinct, 5, weights)).Value;
        Assert.Equal(exact.Length, edge.Length, 1e-9 * exact.Length);
        var moved = edge.Translated(new Vector3D(3, -2, 7));
        Assert.Equal(exact.Length, moved.Length, 1e-9 * exact.Length);
        var scaled = edge.Scaled(2.5);
        Assert.Equal(2.5 * exact.Length, scaled.Length, 2.5e-9 * exact.Length);
    }

    [Fact] // a wire's parameter runs on from the edge before it, here 1 + the spline's: its narrow spans are measured in the edge's own
    public void A_curve_of_an_ulp_wide_spline_and_a_line_has_the_sum_of_their_exact_lengths()
    {
        var (poles, distinct, flat) = Wave(9, 100, 8, "end");
        var exact = new ExactSpans(poles, flat, 9);
        var line = new Line(poles[^1], poles[^1] + new Vector3D(4, 0, 0));
        var joined = new Curve([Wire.FromEdges([ShapeFactory.FromCurve(Make(poles, distinct, 9)).Value, (Edge)line]).Value]);
        double total = exact.Length + 4;
        Assert.Equal(total, joined.Length, 1e-9 * total);
        // Along the line after the crowded end: base put these 0.325 back along it
        foreach (double d in new[] { 0.5, 2, 4 })
        {
            double off = (joined.PositionAt((exact.Length + d) / total) - (poles[^1] + new Vector3D(d, 0, 0))).Magnitude;
            Assert.True(off < 1e-7, $"{d} along the line: {off} off");
        }

        double half = (joined.PositionAt(0.5 * exact.Length / total) - exact.AtLength(0.5 * exact.Length)).Magnitude;
        Assert.True(half < 1e-7, $"halfway along the spline: {half} off");
    }

    [Fact] // a periodic spline's narrow spans are measured on its non-periodic twin (fix-up 1: refusing them was a false refusal,
           // base measured this one right); the reference is the twin's spans in exact rationals
    public void A_periodic_spline_with_ulp_wide_spans_has_its_exact_length()
    {
        int n = 40, degree = 5;
        var poles = Enumerable.Range(0, n).Select(i => new Point3D(10 * Math.Cos(2 * Math.PI * i / n), 10 * Math.Sin(2 * Math.PI * i / n), Math.Sin(6 * Math.PI * i / n))).ToArray();
        var knots = Enumerable.Range(0, n + 1).Select(i => 1 - Math.Pow(1 - (double)i / n, 8)).ToArray();
        knots[^1] = 1;
        var spline = new BSplineCurve3D(poles, knots, Enumerable.Repeat(1, n + 1).ToArray(), degree, periodic: true);
        var twin = spline.WithNonPeriodic();
        var exact = new ExactSpans([.. twin.ControlPoints], [.. twin.KnotSequence], degree);
        var edge = ShapeFactory.FromCurve(spline).Value;
        output.WriteLine($"exact {exact.Length:R}, edge {edge.Length:R}");
        Assert.Equal(exact.Length, edge.Length, 1e-9 * exact.Length);
        Assert.Equal(exact.Length, spline.LengthBetween(spline.FirstParameter, spline.LastParameter), 1e-9 * exact.Length);
        Assert.True((edge.PositionAt(0.5) - exact.AtLength(0.5 * exact.Length)).Magnitude < 1e-7);
    }

    [Fact] // a near miss: uniform knots near 1 are measured as before (no span is narrow)
    public void An_ordinary_spline_keeps_its_length()
    {
        var (poles, distinct, flat) = Wave(5, 40, 1, "end");
        var exact = new ExactSpans(poles, flat, 5);
        var edge = ShapeFactory.FromCurve(Make(poles, distinct, 5)).Value;
        Assert.Equal(exact.Length, edge.Length, 1e-9 * exact.Length);
        Assert.Equal(exact.Length, new Curve([edge]).Length, 1e-9 * exact.Length);
    }
}
