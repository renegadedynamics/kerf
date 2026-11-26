// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>
/// How far an approximation is from what it stands for, measured densely at the same parameter (decision 11306): at the
/// approximation's knots and at points spread between each two, as <c>CheckedApproximation</c> checks <c>ToBSpline</c>'s
/// (decision 3212). AdvApprox's own figure, its error at the points it fitted, isn't a measure of the fit between them,
/// and its "done" is given when it stops cutting, within the tolerance or not; so each approximator's result carries this
/// figure, and that's what says whether it is within.
/// </summary>
/// <remarks>
/// Sampled, so a lower bound on the largest distance, which is taken with AdvApprox's figure, the larger of the two. Eight
/// points between knots: an approximation's error is smooth inside a span, its largest seen within a few per cent (the
/// mesh measure's sampling, decision 10209, found between 1.04 and 1.12 times between samples on a triangle; a span's
/// polynomial error, of degree at most the fit's, is tighter at eight points).
/// </remarks>
internal static class FitDeviation
{
    private const int Between = 8;

    // The parameters checked: each span's ends and the points between
    private static IEnumerable<double> Parameters(int knotCount, Func<int, double> knot, int between = Between)
    {
        for (int i = 1; i <= knotCount; i++)
        {
            double a = knot(i);
            yield return a;
            if (i == knotCount)
            {
                yield break;
            }

            double b = knot(i + 1);
            for (int k = 1; k <= between; k++)
            {
                yield return a + (b - a) * k / (between + 1);
            }
        }
    }

    /// <summary>The largest distance found between <paramref name="curve"/> and <paramref name="fit"/>.</summary>
    public static double Of(CurveAdaptorBase curve, BSplineCurve3D fit)
    {
        double largest = 0;
        foreach (double t in Parameters(fit.KnotCount, fit.Knot))
        {
            largest = Math.Max(largest, curve.Value(t).DistanceTo(fit.Evaluate(t)));
        }

        return largest;
    }

    /// <summary>The largest distance found between <paramref name="curve"/> and <paramref name="fit"/>, and the largest along
    /// each coordinate.</summary>
    public static (double Distance, double X, double Y) Of(Curve2DAdaptorBase curve, BSplineCurve2D fit)
    {
        double largest = 0, x = 0, y = 0;
        foreach (double t in Parameters(fit.KnotCount, fit.Knot))
        {
            Point2D a = curve.Value(t), b = fit.Evaluate(t);
            largest = Math.Max(largest, a.DistanceTo(b));
            x = Math.Max(x, Math.Abs(a.X - b.X));
            y = Math.Max(y, Math.Abs(a.Y - b.Y));
        }

        return (largest, x, y);
    }

    /// <summary>The largest distance found between <paramref name="surface"/> and <paramref name="fit"/>, over a grid of each
    /// knot span's ends and the points between, both ways: eight between where the grid stays within 40,000 points, fewer
    /// (at least one) on a surface of many spans, whose spans are then short.</summary>
    public static double Of(SurfaceAdaptorBase surface, BSplineSurface fit)
    {
        int cells = Math.Max(1, (fit.UKnotCount - 1) * (fit.VKnotCount - 1));
        int between = Math.Clamp((int)Math.Sqrt(40_000.0 / cells) - 1, 1, Between);
        double[] us = [.. Parameters(fit.UKnotCount, fit.UKnot, between)], vs = [.. Parameters(fit.VKnotCount, fit.VKnot, between)];
        double largest = 0;
        foreach (double u in us)
        {
            foreach (double v in vs)
            {
                largest = Math.Max(largest, surface.Value(u, v).DistanceTo(fit.Evaluate(u, v)));
            }
        }


        return largest;
    }
}
