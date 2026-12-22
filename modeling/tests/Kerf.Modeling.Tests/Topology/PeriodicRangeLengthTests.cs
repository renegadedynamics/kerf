// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// Lengths along a periodic B-spline over a range that isn't its own period (decision 92103): the same curve, so the twin's
/// length over the range taken into the period, turn by turn. The reference is the non-periodic twin's spans in exact
/// rationals (<see cref="ExactSpans"/>), on ordinary knots (p = 1) and knots crowded a few ulps toward 1 (p = 8).
/// </summary>
public class PeriodicRangeLengthTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static BSplineCurve3D Periodic(int power)
    {
        int n = 40;
        var poles = Enumerable.Range(0, n).Select(i => new Point3D(10 * Math.Cos(2 * Math.PI * i / n), 10 * Math.Sin(2 * Math.PI * i / n), Math.Sin(6 * Math.PI * i / n))).ToArray();
        var knots = Enumerable.Range(0, n + 1).Select(i => 1 - Math.Pow(1 - (double)i / n, power)).ToArray();
        knots[^1] = 1;
        return new BSplineCurve3D(poles, knots, Enumerable.Repeat(1, n + 1).ToArray(), 5, periodic: true);
    }

    private static ExactSpans Exact(BSplineCurve3D periodic)
    {
        var twin = periodic.WithNonPeriodic();
        return new ExactSpans([.. twin.ControlPoints], [.. twin.KnotSequence], twin.Degree);
    }

    // The length from 0 to x along the curve of period [0, 1]: whole turns, then the twin's length into the period
    private static double Along(ExactSpans exact, double x)
    {
        double turns = Math.Floor(x);
        return (turns * exact.Length) + exact.LengthTo(x - turns);
    }

    [Theory] // review 2: over [1.5, 2.5] the ordinary spline measured 0, the crowded one 61.01 for 63.73
    [InlineData(1, 0.5, 1.5)]
    [InlineData(1, 1.5, 2.5)]
    [InlineData(1, -0.5, 0.5)]
    [InlineData(1, 3.0, 4.0)]
    [InlineData(1, 0.2, 2.7)]
    [InlineData(1, -1.25, -0.5)]
    [InlineData(1, 0.25, 0.75)]
    [InlineData(8, 0.5, 1.5)]
    [InlineData(8, 1.5, 2.5)]
    [InlineData(8, -0.5, 0.5)]
    [InlineData(8, 3.0, 4.0)]
    [InlineData(8, 0.2, 2.7)]
    [InlineData(8, 1.9, 2.0)]
    public void A_periodic_spline_over_any_range_has_its_twins_length_turn_by_turn(int power, double from, double to)
    {
        var periodic = Periodic(power);
        var exact = Exact(periodic);
        double expected = Along(exact, to) - Along(exact, from);
        double got = periodic.LengthBetween(from, to), back = periodic.LengthBetween(to, from);
        output.WriteLine($"p {power} [{from}, {to}]: {got:R} for {expected:R} ({got - expected:E2})");
        Assert.Equal(expected, got, 1e-9 * Math.Max(1, expected));
        Assert.Equal(got, back);
    }

    [Theory] // points by length from a parameter outside the period, ordinary and crowded
    [InlineData(1, 1.5, 0.3)]
    [InlineData(1, -0.7, 1.4)]
    [InlineData(1, 2.5, -0.3)]
    [InlineData(8, 1.5, 0.3)]
    [InlineData(8, -0.7, 1.4)]
    [InlineData(8, 2.5, -0.3)]
    public void Points_by_length_from_outside_the_period_are_the_twins(int power, double from, double turns)
    {
        var periodic = Periodic(power);
        var exact = Exact(periodic);
        double length = turns * exact.Length, target = Along(exact, from) + length;
        double within = target - (Math.Floor(target / exact.Length) * exact.Length);
        double u = periodic.ParameterAtLength(length, from).Value;
        double off = (periodic.Evaluate(u) - exact.AtLength(within)).Magnitude;
        output.WriteLine($"p {power}: {length:R} from {from}: u {u:R}, {off:E2} off");
        Assert.True(off < 1e-7, $"{off} off");
        Assert.Equal(Math.Abs(length), periodic.LengthBetween(from, u), 1e-9 * Math.Max(1, Math.Abs(length)));
    }

    [Theory] // an edge over a later period: its length, its curve's, its middle
    [InlineData(1, 1.5)]
    [InlineData(8, 1.5)]
    [InlineData(8, -0.5)]
    [InlineData(1, 3.25)]
    public void An_edge_over_a_later_period_has_a_whole_turns_length(int power, double from)
    {
        var periodic = Periodic(power);
        var exact = Exact(periodic);
        var edge = Edge.FromCurve(periodic, new Interval(from, from + 1)).Value;
        output.WriteLine($"p {power} from {from}: edge {edge.Length:R}, curve {edge.AsCurve().Length:R}, whole {exact.Length:R}");
        Assert.Equal(exact.Length, edge.Length, 1e-9 * exact.Length);
        Assert.Equal(exact.Length, edge.AsCurve().Length, 1e-9 * exact.Length);
        Assert.Equal(exact.Length, new Curve([edge]).Length, 1e-9 * exact.Length);
        double half = Along(exact, from) + (0.5 * exact.Length);
        Point3D middle = exact.AtLength(half - (Math.Floor(half / exact.Length) * exact.Length));
        Assert.True((edge.PositionAt(0.5) - middle).Magnitude < 1e-7, $"the middle is {(edge.PositionAt(0.5) - middle).Magnitude} off");
    }
}
