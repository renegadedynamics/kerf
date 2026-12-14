// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// A curve's placements on a B-spline whose knots crowd at one place (decision 90321): the wire's parameter is found by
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

    [Theory(Skip = "Open (lane FB): the Curve's PositionAt at positions 0 to 0.45 of k⁸ knots isn't on the wire's curve (PositionAt(0) = (1.079, 0, 0.475), the spline starts at (0, 0, 0)); see decision 90321")]
    [InlineData(9, 300, false)] // review 1's P2: threw "Failed to find point on curve" at 11 of 21 positions, 0 to 0.5
    [InlineData(3, 101, true)] // k⁸ about 0.5: threw at 0.5
    public void A_curve_on_crowded_knots_is_placed_on_it_along_its_tangent(int degree, int count, bool middle)
    {
        var (spline, knots) = Wave(degree, count, middle);
        var curve = new Curve([ShapeFactory.FromCurve(spline).Value]);
        Placement? previous = null;
        for (int i = 0; i <= 10; i++)
        {
            double f = i / 10.0;
            var placement = curve.PlacementAt(f);
            var origin = placement.Origin;
            // On the curve, at the position asked for
            double t = Nearest(spline, knots, origin);
            Assert.True((spline.Evaluate(t) - origin).Magnitude < 1e-7, $"{f}: {(spline.Evaluate(t) - origin).Magnitude} off the curve");
            Assert.True((curve.PositionAt(f) - origin).Magnitude < 1e-7, $"{f}: not at PositionAt");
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
