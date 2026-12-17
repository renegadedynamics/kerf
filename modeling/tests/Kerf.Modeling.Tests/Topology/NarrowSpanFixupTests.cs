// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// Review 1 of decision 92101's lane: periodic splines and offsets of splines with spans a few ulps wide, measured (refusing
/// them was a false refusal), points by length on a periodic one (OCCT's search had them 2.1e-3 off), and points by length on
/// narrow spans at large knots (Solve's absolute gate left them 0.283 off). References: <see cref="ExactSpans"/> on the
/// spline or its non-periodic twin, and closed forms (a line spline's length and points; a convex curve's offset, L + 2π d).
/// </summary>
public class NarrowSpanFixupTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static BSplineCurve3D Make(Point3D[] poles, double[] distinct, int degree, double[]? weights = null) =>
        new(poles, distinct, distinct.Select((_, i) => i == 0 || i == distinct.Length - 1 ? degree + 1 : 1).ToArray(), degree,
            weights: weights);

    // A closed periodic spline of 40 poles on a circle of 10 (z a wave when wavy, else an ellipse 10 by 6 in the plane), degree 5,
    // knots 1 - (1 - k)^power: its last spans are a few ulps wide
    private static BSplineCurve3D Periodic(int power, bool wavy = true)
    {
        int n = 40;
        var poles = Enumerable.Range(0, n).Select(i => wavy
            ? new Point3D(10 * Math.Cos(2 * Math.PI * i / n), 10 * Math.Sin(2 * Math.PI * i / n), Math.Sin(6 * Math.PI * i / n))
            : new Point3D(10 * Math.Cos(2 * Math.PI * i / n), 6 * Math.Sin(2 * Math.PI * i / n), 0)).ToArray();
        var knots = Enumerable.Range(0, n + 1).Select(i => 1 - Math.Pow(1 - (double)i / n, power)).ToArray();
        knots[^1] = 1;
        return new BSplineCurve3D(poles, knots, Enumerable.Repeat(1, n + 1).ToArray(), 5, periodic: true);
    }

    private static ExactSpans Exact(BSplineCurve3D open) =>
        new([.. open.ControlPoints], [.. open.KnotSequence], open.Degree, open.IsRational ? [.. open.Weights] : null);

    [Theory] // review 1, finding 1: refused, where base measured them within 1e-11 of the twin
    [InlineData(6)]
    [InlineData(7)]
    [InlineData(8)]
    public void A_periodic_spline_with_narrow_spans_has_its_twins_exact_length(int power)
    {
        var periodic = Periodic(power);
        var exact = Exact(periodic.WithNonPeriodic());
        double total = exact.Length;
        Assert.Equal(total, periodic.LengthBetween(periodic.FirstParameter, periodic.LastParameter), 1e-9 * total);
        var edge = ShapeFactory.FromCurve(periodic).Value;
        Assert.Equal(total, edge.Length, 1e-9 * total);
        Assert.Equal(total, new Curve([edge]).Length, 1e-9 * total);
        Assert.Equal(exact.Length - exact.LengthTo(0.9), periodic.LengthBetween(0.9, 1), 1e-9 * total);
    }

    [Theory] // review 1, finding 2: OCCT's search on a periodic curve integrated the narrow spans at the parameter (p = 8, 0.999
             // of the rest from 0.9: 2.1e-3 off); now walked span by span, round the period as often as the length asks
    [InlineData(6)]
    [InlineData(8)]
    public void Points_by_length_on_a_periodic_spline_with_narrow_spans_are_the_exact_ones(int power)
    {
        var periodic = Periodic(power);
        var exact = Exact(periodic.WithNonPeriodic());
        double total = exact.Length, from = 0.9, before = exact.LengthTo(from), rest = total - before;
        var edgeCurve = ShapeFactory.FromCurve(periodic).Value.AsCurve();
        double worst = 0;
        void Check(double length, double expectedFromStart)
        {
            Point3D expected = exact.AtLength(expectedFromStart);
            double u = periodic.ParameterAtLength(length, from).Value, v = edgeCurve.ParameterAtLength(length, from).Value;
            double off = Math.Max((periodic.Evaluate(u) - expected).Magnitude, (edgeCurve.Evaluate(v) - expected).Magnitude);
            output.WriteLine($"{length:R} from {from}: u {u:R}, {off:E2} off");
            worst = Math.Max(worst, off);
            Assert.True(off < 1e-7, $"{length} along from {from}: {off} off");
        }

        foreach (double f in new[] { 0.5, 0.9, 0.99, 0.999 })
            Check(f * rest, before + f * rest);
        // Past the period's end, round again; and backwards past its start
        Check(rest + 0.5 * total, 0.5 * total);
        Check(rest + 2.25 * total, 0.25 * total);
        Check(-(before + 0.25 * total), 0.75 * total);
        // The parameter past the end runs on by whole periods, as OCCT's search does round a periodic curve
        double past = periodic.ParameterAtLength(rest + 0.5 * total, from).Value;
        Assert.InRange(past, periodic.LastParameter, periodic.LastParameter + 1);
        output.WriteLine($"worst {worst:E2}");
    }

    [Theory] // review 1, finding 1: an offset of a spline with narrow spans was refused; a closed convex curve's outward offset
             // by d is L + 2π d long, and base was within 6e-11 to 3.6e-9 of it
    [InlineData(6)]
    [InlineData(7)]
    [InlineData(8)]
    public void An_offset_of_a_spline_with_narrow_spans_is_L_plus_two_pi_d_long(int power)
    {
        var open = Periodic(power, wavy: false).WithNonPeriodic();
        double l = Exact(open).Length, d = 0.5, expected = l + 2 * Math.PI * d;
        var offset = new OffsetCurve3D(open, d, new Direction3D(0, 0, 1));
        double got = offset.LengthBetween(offset.FirstParameter, offset.LastParameter);
        output.WriteLine($"power {power}: L {l:R}, offset {got:R} ({got - expected:E2})");
        Assert.Equal(expected, got, 1e-9 * expected);
        var edge = ShapeFactory.FromCurve(offset).Value;
        Assert.Equal(expected, edge.Length, 1e-9 * expected);
        Assert.Equal(expected, new Curve([edge]).Length, 1e-9 * expected);
        // The point halfway along by length: the length from it to the end is the other half
        double u = offset.ParameterAtLength(0.5 * expected, offset.FirstParameter).Value;
        Assert.Equal(0.5 * expected, offset.LengthBetween(u, offset.LastParameter), 1e-9 * expected);
    }

    // A straight line as a spline: poles (i, 0, 0), knots [shift, shift + scale] with five spans `ulps` units in the last place
    // wide at the top; x is monotone, so the length is the poles' span and the point at length s is at x = s
    private static (BSplineCurve3D Spline, double Length) LineSpline(int degree, double ulps, double shift, double scale, bool rational)
    {
        double top = shift + scale, ulp = top - Math.BitDecrement(top);
        var distinct = new List<double> { shift, shift + (0.25 * scale), shift + (0.5 * scale), shift + (0.75 * scale) };
        for (int m = 5; m >= 1; m--)
            distinct.Add(top - (m * ulps * ulp));
        distinct.Add(top);
        int n = distinct.Count - 1 + degree;
        var poles = Enumerable.Range(0, n).Select(i => new Point3D(i, 0, 0)).ToArray();
        double[]? w = rational ? poles.Select((_, i) => 1 + (0.5 * Math.Cos(0.7 * i))).ToArray() : null;
        return (Make(poles, [.. distinct], degree, w), n - 1);
    }

    [Theory] // review 1, finding 3: Solve's narrow gate was absolute (1e-9), so at large knots, and just above 1e7 ulps, the bracket
             // closed to 1e-15 of the parameter (4 to 9 ulps) and the nearest parameter wasn't picked: 0.283 off at knots 1e6
    [InlineData(3, 1e3, 0, 1, false)]
    [InlineData(3, 5e6, 0, 1, false)]
    [InlineData(3, 9e6, 0, 1, false)]
    [InlineData(3, 1.1e7, 0, 1, false)]
    [InlineData(3, 3e7, 0, 1, false)]
    [InlineData(3, 1e8, 0, 1, false)]
    [InlineData(5, 1.1e7, 0, 1, false)]
    [InlineData(5, 2e7, 0, 1, false)]
    [InlineData(5, 50, 0, 1, false)]
    [InlineData(5, 50, 0, 1, true)]
    [InlineData(5, 50, -3, 1, false)]   // negative knots [-3, -2]
    [InlineData(5, 50, 0, 1e6, false)]  // knots to 1e6
    [InlineData(5, 50, 1e9, 1, false)]  // knots about 1e9
    [InlineData(9, 50, 0, 1, true)]
    public void A_line_spline_with_narrow_spans_has_its_length_and_its_points_at_the_nearest_parameter(int degree, double ulps, double shift, double scale, bool rational)
    {
        var (spline, exact) = LineSpline(degree, ulps, shift, scale, rational);
        var edge = ShapeFactory.FromCurve(spline).Value;
        var curve = edge.AsCurve();
        Assert.Equal(exact, edge.Length, 1e-9 * exact);
        Assert.Equal(exact, new Curve([edge]).Length, 1e-9 * exact);
        double first = curve.Range.Minimum, last = curve.Range.Maximum, worst = 0;
        // How far from the length asked for the nearest parameter within 64 ulps of u puts the point: no point by length can be
        // nearer, and in a span of a few ulps that is a pole's width
        double Nearest(double u, double target)
        {
            double best = Math.Abs(curve.Evaluate(u).X - target), v = u, w = u;
            for (int k = 0; k < 64; k++)
            {
                v = Math.BitIncrement(v);
                w = Math.BitDecrement(w);
                if (v <= last)
                    best = Math.Min(best, Math.Abs(curve.Evaluate(v).X - target));
                if (w >= first)
                    best = Math.Min(best, Math.Abs(curve.Evaluate(w).X - target));
            }

            return best;
        }

        foreach (double f in new[] { 0.1, 0.5, 0.9, 0.99, 0.999, 0.9999, 0.99999, 1 })
        {
            double target = f * exact, u = curve.ParameterAtLength(target, first).Value;
            double off = Math.Abs(curve.Evaluate(u).X - target), best = Nearest(u, target);
            worst = Math.Max(worst, off - best);
            Assert.True(off - best < 1e-7 * exact, $"{f}: {off} off, where the nearest parameter is {best} off");
            // The edge's position by length is that point (base: 0.283 from the end at knots to 1e6)
            double position = Math.Abs(edge.PositionAt(f).X - target);
            Assert.True(position - best < 1e-7 * exact, $"PositionAt({f}): {position} off, where the nearest parameter is {best} off");
        }

        output.WriteLine($"worst excess over the nearest parameter {worst:E2}");
    }

    [Theory] // the crowded spline second in a wire, forwards and backwards: the wire's parameter, 1 + the edge's, is coarser
    [InlineData(9, 8, false)]
    [InlineData(9, 7, false)]
    [InlineData(5, 7, false)]
    [InlineData(9, 8, true)]
    [InlineData(5, 7, true)]
    public void A_wire_with_the_crowded_spline_second_has_its_exact_length(int degree, int power, bool backwards)
    {
        var poles = Enumerable.Range(0, 100).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        int spans = 100 - degree;
        var distinct = Enumerable.Range(0, spans + 1).Select(i => 1 - Math.Pow(1 - ((double)i / spans), power)).ToArray();
        distinct[0] = 0;
        distinct[^1] = 1;
        var flat = Enumerable.Repeat(0.0, degree).Concat(distinct).Concat(Enumerable.Repeat(1.0, degree)).ToArray();
        BSplineCurve3D spline;
        try
        {
            spline = Make(poles, distinct, degree);
        }
        catch (ArgumentException)
        {
            return; // knots an ulp apart, refused when the spline is made
        }

        var exact = new ExactSpans(poles, flat, degree);
        Edge line = backwards ? new Line(poles[^1] + new Vector3D(4, 0, 0), poles[^1]) : new Line(poles[0] - new Vector3D(4, 0, 0), poles[0]);
        var wire = Wire.FromEdges([line, ShapeFactory.FromCurve(spline).Value]).Value;
        var joined = new Curve([wire]);
        double total = exact.Length + 4;
        Assert.Equal(total, wire.Length, 1e-9 * total);
        Assert.Equal(total, joined.Length, 1e-9 * total);
        double offMid = (joined.PositionAt((4 + (exact.Length / 2)) / total) - exact.AtLength(exact.Length / 2)).Magnitude;
        Assert.True(offMid < 1e-6, $"the spline's middle is {offMid} off");
    }

    // An edge on the plane z = 0 along a 2D line spline, with no 3D curve: poles (i, 0), five spans `ulps` wide at the top of
    // [0, 1] when crowded, else none; its length is the poles' span
    private static (Edge Edge, double Length) OnPlaneAlone(bool crowded)
    {
        const int degree = 5;
        var distinct = new List<double> { 0, 0.25, 0.5, 0.75 };
        double ulp = 1 - Math.BitDecrement(1.0);
        if (crowded)
        {
            for (int m = 5; m >= 1; m--)
                distinct.Add(1 - (m * 50 * ulp));
        }
        else
        {
            distinct.Add(0.9);
        }

        distinct.Add(1);
        int n = distinct.Count - 1 + degree;
        var poles = Enumerable.Range(0, n).Select(i => new Point2D(i, 0)).ToArray();
        var mults = distinct.Select((_, i) => i == 0 || i == distinct.Count - 1 ? degree + 1 : 1).ToArray();
        var pcurve = new BSplineCurve2D(poles, [.. distinct], mults, degree);
        var surface = new PlaneSurface(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        return (Edge.FromCurve(pcurve, surface, computeCurve3D: false).Value, n - 1);
    }

    [Fact] // review 1's coverage: an edge with no 3D curve isn't evaluated from a narrow span's start, so where such a span holds
           // a pole's worth of curve its length is refused, the Modeling way; base measured this line 13 long as 8
    public void An_edge_on_a_surface_alone_with_a_narrow_span_is_refused_loudly()
    {
        var (edge, _) = OnPlaneAlone(crowded: true);
        var length = Assert.Throws<ModelingException>(() => edge.Length);
        Assert.Contains("curve on a surface", length.Message, StringComparison.Ordinal);
        // The kernel's double member throws its refusal carrying the diagnostic; Modeling's position fails as Modeling fails
        var kernel = Assert.ThrowsAny<ResultFailureException>(() => edge.AsCurve().Length);
        Assert.Contains("curve on a surface", kernel.Message, StringComparison.Ordinal);
        Assert.False(edge.AsCurve().ParameterAtLength(1, edge.AsCurve().Range.Minimum).IsSuccess);
        var position = Assert.Throws<ModelingException>(() => edge.PositionAt(0.5));
        Assert.Contains("curve on a surface", position.Message, StringComparison.Ordinal);
        output.WriteLine(position.Message);
    }

    [Fact] // the near miss: the same edge on ordinary knots is measured as before
    public void An_edge_on_a_surface_alone_on_ordinary_knots_is_measured()
    {
        var (edge, exact) = OnPlaneAlone(crowded: false);
        Assert.Equal(exact, edge.Length, 1e-9 * exact);
        Assert.Equal(exact, edge.AsCurve().Length, 1e-9 * exact);
        Assert.Equal(0.5 * exact, edge.PositionAt(0.5).X, 1e-7);
    }
}
