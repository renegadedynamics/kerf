// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// A curve's placements on a B-spline whose knots crowd at one place (decision 90521): the wire's parameter is found by
/// projection, which seeds from samples even in the parameter and missed most of such a curve.
/// </summary>
public class CrowdedKnotPlacementTests
{
    // The poles of review 1's wave (x = 0.25 i, z = 0.5 sin 0.3 i: a planar curve), the knots k⁸ (toward 0) or k⁸ about 0.5
    private static (BSplineCurve3D Spline, double[] Knots) Wave(int degree, int count, bool middle)
    {
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        int spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)
            .Select(k => middle ? 0.5 + Math.Sign(k - 0.5) * Math.Pow(Math.Abs(2 * k - 1), 8) / 2 : Math.Pow(k, 8)).ToArray();
        var mults = knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        return (new BSplineCurve3D(poles, knots, mults, degree), knots);
    }

    // The spline's parameter nearest a point, found without the kernel's projection: 16 samples in every knot span, then a
    // golden-section search about the nearest sample
    private static double Nearest(BSplineCurve3D spline, double[] knots, Point3D point)
    {
        var samples = new List<double>();
        for (int s = 0; s + 1 < knots.Length; s++)
            for (int j = 0; j < 16; j++)
                samples.Add(knots[s] + j / 16.0 * (knots[s + 1] - knots[s]));
        samples.Add(knots[^1]);
        double Distance(double t) => (spline.Evaluate(t) - point).Magnitude;
        int best = 0;
        for (int i = 1; i < samples.Count; i++)
            if (Distance(samples[i]) < Distance(samples[best]))
                best = i;
        double a = samples[Math.Max(0, best - 1)], b = samples[Math.Min(samples.Count - 1, best + 1)];
        const double g = 0.6180339887498949;
        for (int k = 0; k < 200 && b > a; k++)
        {
            double c = b - g * (b - a), d = a + g * (b - a);
            if (Distance(c) < Distance(d)) b = d; else a = c;
        }
        return (a + b) / 2;
    }

    // The length along the spline from its start to each knot, independent of the kernel: Simpson's rule on 64 panels of every
    // span, the speed from the spline's derivative (exact for its polynomial pieces to far below the tolerances here)
    private static double[] LengthsAtKnots(BSplineCurve3D spline, double[] knots)
    {
        var at = new double[knots.Length];
        for (int s = 0; s + 1 < knots.Length; s++)
        {
            double a = knots[s], h = (knots[s + 1] - a) / 64, sum = 0;
            for (int j = 0; j <= 64; j++)
                sum += (j == 0 || j == 64 ? 1 : j % 2 == 1 ? 4 : 2) * spline.Derivative(a + j * h, 1).Magnitude;
            at[s + 1] = at[s] + sum * h / 3;
        }
        return at;
    }

    [Theory]
    [InlineData(9, 300)] // review 1's wave: Length 80.3628 for 80.6520, PositionAt(0) at the fifth pole, 100 of 101 positions off
    [InlineData(5, 200)] // PositionAt(0) at (0.605, 0, 0.328)
    public void A_curve_on_crowded_knots_is_measured_and_walked_by_its_length(int degree, int count)
    {
        var (spline, knots) = Wave(degree, count, false);
        var edge = ShapeFactory.FromCurve(spline).Value;
        var curve = new Curve([edge]);
        var lengths = LengthsAtKnots(spline, knots);
        double total = lengths[^1];
        Assert.Equal(total, edge.Length, 1e-5); // Simpson on 64 panels a span is good to about 1e-6 here; the base was 0.29 short
        Assert.Equal(total, curve.Length, 1e-5);
        for (int i = 0; i <= 20; i++)
        {
            double f = i / 20.0;
            foreach (var position in new[] { edge.PositionAt(f), curve.PositionAt(f) })
            {
                // The point's length from the start, by the independent lengths: up to the knot before it, then Simpson to it
                double t = Nearest(spline, knots, position);
                Assert.True((spline.Evaluate(t) - position).Magnitude < 1e-7, $"{f}: off the curve");
                int s = Math.Max(0, Array.FindLastIndex(knots, k => k <= t));
                s = Math.Min(s, knots.Length - 2);
                double a = knots[s], h = (t - a) / 64, sum = 0;
                for (int j = 0; j <= 64; j++)
                    sum += (j == 0 || j == 64 ? 1 : j % 2 == 1 ? 4 : 2) * spline.Derivative(a + j * h, 1).Magnitude;
                double along = lengths[s] + sum * h / 3;
                Assert.True(Math.Abs(along - f * total) < 1e-5, $"{f}: {along} along the curve for {f * total}");
            }
        }
    }

    [Theory]
    [InlineData(9, 300, false)] // review 1's P2: threw "Failed to find point on curve" at 11 of 21 positions, 0 to 0.5
    [InlineData(3, 101, true)] // k⁸ about 0.5: threw at 0.5
    public void A_curve_on_crowded_knots_is_placed_on_it_along_its_tangent(int degree, int count, bool middle)
    {
        var (spline, knots) = Wave(degree, count, middle);
        var curve = new Curve([ShapeFactory.FromCurve(spline).Value]);
        // How far one unit in the last place of the parameter moves the point at worst (decision 90381): on knots k⁸ about 0.5
        // the spans by 0.5 are 1e-14 wide and an ulp there moves it 2.4e-5, so no parameter gives a point nearer the curve's
        // than that; elsewhere, and on knots k⁸ from 0, it is below 1e-13 and the bar is 1e-7
        double ulp = knots.Where(k => k > 0 && k < 1).Max(k => (spline.Evaluate(k) - spline.Evaluate(Math.BitDecrement(k))).Magnitude);
        double near = Math.Max(1e-7, 4 * ulp);
        Placement? previous = null;
        for (int i = 0; i <= 10; i++)
        {
            double f = i / 10.0;
            var placement = curve.PlacementAt(f);
            var origin = placement.Origin;
            // On the curve, at the position asked for
            double t = Nearest(spline, knots, origin);
            Assert.True((spline.Evaluate(t) - origin).Magnitude < near, $"{f}: {(spline.Evaluate(t) - origin).Magnitude} off the curve");
            Assert.True((curve.PositionAt(f) - origin).Magnitude < near, $"{f}: not at PositionAt");
            // z along the derivative, x and y unit and square to it
            var frame = placement.Frame;
            Vector3D z = frame.ZDirection, x = frame.XDirection;
            var d1 = spline.Derivative(t, 1).Normalized();
            Assert.True(z.Cross(d1).Magnitude < 1e-6 && z.Dot(d1) > 0, $"{f}: tangent {z} against {d1}");
            Assert.Equal(0, x.Dot(z), 1e-9);
            Assert.Equal(1, x.Magnitude, 1e-9);
            // MinimalTwist on a planar curve: the x direction turns no more than the tangent does
            if (previous is { } p)
            {
                double turnX = p.Frame.XDirection.AngleRadiansTo(frame.XDirection), turnZ = p.Frame.ZDirection.AngleRadiansTo(frame.ZDirection);
                Assert.True(turnX <= turnZ + 1e-6, $"{f}: x turned {turnX} where the tangent turned {turnZ}");
            }
            previous = placement;
        }
    }
}
