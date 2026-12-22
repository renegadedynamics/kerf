// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// Positions and placements on B-splines whose knots crowd at the start, the middle or the end (decisions 3205, 3151),
/// checked against the spline's own de Boor evaluation and arc length, computed here and not by the kernel.
/// </summary>
public class CrowdedKnotPositionTests
{
    private sealed class Spline
    {
        public required double[][] Poles;
        public required double[] Flat; // the full knot vector, with multiplicities
        public required double[] Distinct;
        public required int Degree;

        // de Boor at u[k] + offset on the given poles, degree and knot vector, in span k: t - u[j] is taken as (u[k] - u[j]) +
        // offset, exact where the knots are near each other, so a span a few ulps wide is evaluated at the full precision of
        // its offset and not at the parameters representable about it
        private static double[] DeBoor(double[][] poles, double[] u, int p, int k, double offset)
        {
            var d = new double[p + 1][];
            for (int j = 0; j <= p; j++)
                d[j] = (double[])poles[j + k - p].Clone();
            for (int r = 1; r <= p; r++)
                for (int j = p; j >= r; j--)
                {
                    double a = (u[k] - u[j + k - p] + offset) / (u[j + 1 + k - r] - u[j + k - p]);
                    for (int c = 0; c < 3; c++)
                        d[j][c] = (1 - a) * d[j - 1][c] + a * d[j][c];
                }
            return d[p];
        }

        // The point in distinct span s, offset from its start
        public Point3D At(int s, double offset)
        {
            var v = DeBoor(Poles, Flat, Degree, s + Degree, offset);
            return new Point3D(v[0], v[1], v[2]);
        }

        private double[][]? _derivative;

        public Vector3D Derivative(int s, double offset)
        {
            // The derivative's poles p (P[i+1] - P[i]) / (u[i+p+1] - u[i+1]), on the knot vector without its ends
            _derivative ??= Enumerable.Range(0, Poles.Length - 1).Select(i => Enumerable.Range(0, 3)
                .Select(c => Degree * (Poles[i + 1][c] - Poles[i][c]) / (Flat[i + Degree + 1] - Flat[i + 1])).ToArray()).ToArray();
            var v = DeBoor(_derivative, Flat[1..^1], Degree - 1, s + Degree - 1, offset);
            return new Vector3D(v[0], v[1], v[2]);
        }

        private static readonly double[] GaussX = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
                                                   0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
        private static readonly double[] GaussW = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
                                                   0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

        // The length of span s from offset a to offset b: 8-point Gauss on 16 pieces (the speed is smooth within a span)
        public double Length(int s, double a, double b)
        {
            double sum = 0, h = (b - a) / 16;
            for (int piece = 0; piece < 16; piece++)
            {
                double mid = a + (piece + 0.5) * h;
                for (int g = 0; g < 8; g++)
                    sum += GaussW[g] * Derivative(s, mid + 0.5 * h * GaussX[g]).Magnitude;
            }
            return sum * h / 2;
        }

        private double[]? _cumulative;

        public double[] Cumulative => _cumulative ??= Accumulate();

        private double[] Accumulate()
        {
            var at = new double[Distinct.Length];
            for (int s = 0; s + 1 < Distinct.Length; s++)
                at[s + 1] = at[s] + Length(s, 0, Distinct[s + 1] - Distinct[s]);
            return at;
        }

        // The span and offset at a length from the start: the span by the lengths at the knots, then bisection on the length in it
        public (int Span, double Offset) ParameterAt(double length)
        {
            int s = Math.Clamp(Array.FindLastIndex(Cumulative, l => l <= length), 0, Distinct.Length - 2);
            double lo = 0, hi = Distinct[s + 1] - Distinct[s], rest = length - Cumulative[s];
            while (true)
            {
                double mid = 0.5 * (lo + hi);
                if (mid <= lo || mid >= hi)
                    return (s, mid);
                if (Length(s, 0, mid) < rest) lo = mid; else hi = mid;
            }
        }

        public Point3D AtLength(double length) => ParameterAt(length) is var (s, o) ? At(s, o) : default;
    }

    // The poles of review 1's wave, x = 0.25 i, z = 0.5 sin 0.3 i; the knots at k^power, crowded at the start, the middle or the end
    private static Spline Wave(int degree, int count, int power, string where)
    {
        var poles = Enumerable.Range(0, count).Select(i => new[] { 0.25 * i, 0, 0.5 * Math.Sin(0.3 * i) }).ToArray();
        int spans = count - degree;
        var distinct = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).Select(k => where switch
        {
            "start" => Math.Pow(k, power),
            "end" => 1 - Math.Pow(1 - k, power),
            _ => 0.5 + Math.Sign(k - 0.5) * Math.Pow(Math.Abs(2 * k - 1), power) / 2,
        }).ToArray();
        distinct[0] = 0;
        distinct[^1] = 1;
        var flat = Enumerable.Repeat(0.0, degree).Concat(distinct).Concat(Enumerable.Repeat(1.0, degree)).ToArray();
        return new Spline { Poles = poles, Flat = flat, Distinct = distinct, Degree = degree };
    }

    private static BSplineCurve3D Make(Spline s) => new(s.Poles.Select(p => new Point3D(p[0], p[1], p[2])).ToArray(), s.Distinct,
        s.Distinct.Select((_, i) => i == 0 || i == s.Distinct.Length - 1 ? s.Degree + 1 : 1).ToArray(), s.Degree);

    // How near a point can be placed: 1e-7, or four times what one unit in the last place of the parameter moves the point at
    // the worst knot (decision 3149: on knots k⁸ about 0.5 one ulp moves it 2.4e-5)
    private static double Bar(Spline s) =>
        Math.Max(1e-7, 4 * Enumerable.Range(1, s.Distinct.Length - 2)
            .Max(i => (s.At(i, 0) - s.At(i - 1, Math.BitDecrement(s.Distinct[i]) - s.Distinct[i - 1])).Magnitude));

    private static readonly double[] Fractions = [0, 0.001, 0.005, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99, 0.995, 0.999, 1];

    public static TheoryData<int, int, string> Cases()
    {
        var data = new TheoryData<int, int, string>();
        foreach (int degree in new[] { 3, 5, 9 })
            for (int power = 2; power <= 8; power++)
                foreach (string where in new[] { "start", "middle", "end" })
                    data.Add(degree, power, where);
        return data;
    }

    [Theory]
    [MemberData(nameof(Cases))] // review 1's S1 is (3, 4, "start"): the point at 0.005 of the length was 4.3e-3 from the right one
    public void A_position_on_crowded_knots_is_at_its_length(int degree, int power, string where)
    {
        var s = Wave(degree, 100, power, where);
        BSplineCurve3D spline;
        try
        {
            spline = Make(s);
        }
        catch (Exception e) when (e is not Xunit.Sdk.XunitException)
        {
            // Knots closer than the spline's own resolution (k⁸ toward 1 or about 0.5) are refused when it is made, loudly
            Assert.False(string.IsNullOrEmpty(e.Message));
            Assert.True(power >= 6 && where != "start", $"{e.Message}");
            return;
        }

        // Spans fewer than 1e7 ulps of their knots wide (crowded toward 1 or about 0.5) are measured from their start
        // (decision 92101): the length is held to the same answer (before, 1.2% out at k⁸ degree 9 toward 1). This bar for a
        // point, read at the knots, is tighter than the curve's resolution inside such spans; NarrowSpanLengthTests holds
        // those points to the nearest parameter instead
        var edge = ShapeFactory.FromCurve(spline).Value;
        var curve = new Curve([edge]);
        double total = s.Cumulative[^1], bar = Bar(s);
        Assert.Equal(total, edge.Length, 1e-9 * total);
        Assert.Equal(total, curve.Length, 1e-9 * total);
        double leastUlps = Enumerable.Range(1, s.Distinct.Length - 1).Min(i =>
            (s.Distinct[i] - s.Distinct[i - 1]) / (Math.BitIncrement(Math.Abs(s.Distinct[i])) - Math.Abs(s.Distinct[i])));
        if (leastUlps < 1e7)
        {
            Assert.NotEqual("start", where);
            return;
        }

        foreach (double f in Fractions)
        {
            var right = s.AtLength(f * total);
            double edgeOff = (edge.PositionAt(f) - right).Magnitude, curveOff = (curve.PositionAt(f) - right).Magnitude;
            Assert.True(edgeOff < bar, $"{f}: the edge's point is {edgeOff} off (bar {bar})");
            Assert.True(curveOff < bar, $"{f}: the curve's point is {curveOff} off (bar {bar})");
        }
    }

    [Fact] // review 1's B1: knots 1-(1-k)⁴ on 97 spans overflowed the stack in Frenet's singular branch, which no caller can catch
    public void A_placement_on_knots_crowded_at_the_end_is_on_the_curve_along_it()
    {
        var s = Wave(3, 100, 4, "end");
        var curve = new Curve([ShapeFactory.FromCurve(Make(s)).Value]);
        double total = s.Cumulative[^1];
        foreach (double f in Fractions.Concat(Enumerable.Range(1, 19).Select(i => i / 20.0)))
        {
            var (span, offset) = s.ParameterAt(f * total);
            var placement = curve.PlacementAt(f);
            double off = (placement.Origin - s.At(span, offset)).Magnitude;
            Assert.True(off < 1e-7, $"{f}: the origin is {off} off the curve's point at that length");
            Vector3D z = placement.Frame.ZDirection, d = s.Derivative(span, offset).Normalized();
            Assert.True(z.Cross(d).Magnitude < 1e-6 && z.Dot(d) > 0, $"{f}: z {z} against the tangent {d}");
            Assert.Equal(0, placement.Frame.XDirection.Dot(z), 1e-9);
        }
    }
}
