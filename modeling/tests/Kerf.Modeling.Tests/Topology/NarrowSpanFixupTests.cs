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
}
