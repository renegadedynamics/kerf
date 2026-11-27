// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>
/// How far an approximation is from what it stands for, measured densely (decision 11306): the one measure every
/// approximator's result and the corner fillings carry. AdvApprox's own figure, its error at the points it fitted, isn't a
/// measure of the fit between them, and its "done" is given when it stops cutting, within the tolerance or not.
/// </summary>
/// <remarks>
/// <para>
/// The points measured are the ends of every span of both the source and the fit, the union of their breaks (a B-spline's
/// every knot, as the source's breaks of continuity at C3, so a narrow bump between two of the fit's knots has its own
/// points), and eight points spread between each two. An approximation's error is a smooth function within such a span,
/// polynomial on both sides of it, so eight points see its largest to within a few per cent. Sampled, not proved: a lower
/// bound on the largest distance, taken with AdvApprox's own figure where the caller has it, the larger of the two.
/// </para>
/// <para>
/// A point that can't be measured (a projection that finds no foot) leaves the measure incomplete, which its callers
/// report as unconfirmed, never as within.
/// </para>
/// </remarks>
internal static class FitDeviation
{
    private const int Between = 8;

    /// <summary>What a measure found: the largest distance at the points measured, and whether every point was measured.</summary>
    internal readonly record struct Measure(double Largest, bool Complete);

    /// <summary>
    /// The shared measure: <paramref name="at"/> at the union of <paramref name="breaks"/> (the source's and the fit's span
    /// ends) and <paramref name="between"/> points spread between each two; <paramref name="at"/> gives a point's
    /// distance, or null where it can't be measured.
    /// </summary>
    public static Measure Sample(IEnumerable<double> breaks, Func<double, double?> at, int between = Between)
    {
        double[] cuts = [.. breaks.Where(double.IsFinite).Distinct().Order()];
        double largest = 0;
        bool complete = true;
        void Take(double t)
        {
            if (at(t) is { } d)
            {
                largest = Math.Max(largest, d);
            }
            else
            {
                complete = false;
            }
        }

        for (int i = 0; i < cuts.Length; i++)
        {
            Take(cuts[i]);
            if (i + 1 == cuts.Length)
            {
                break;
            }

            for (int k = 1; k <= between; k++)
            {
                Take(cuts[i] + (cuts[i + 1] - cuts[i]) * k / (between + 1));
            }
        }

        return new Measure(largest, complete);
    }

    // The source's breaks at C3 (each knot of a cubic B-spline) within [a, b], a and b included
    private static IEnumerable<double> Breaks(CurveAdaptorBase curve, double a, double b)
    {
        int count = curve.NbIntervals(Continuity.C3);
        var cuts = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(cuts, Continuity.C3);
        return [a, b, .. Enumerable.Range(1, count + 1).Select(i => cuts[i]).Where(t => t > a && t < b)];
    }

    private static IEnumerable<double> Breaks(Curve2DAdaptorBase curve, double a, double b)
    {
        int count = curve.NbIntervals(Continuity.C3);
        var cuts = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(cuts, Continuity.C3);
        return [a, b, .. Enumerable.Range(1, count + 1).Select(i => cuts[i]).Where(t => t > a && t < b)];
    }

    private static IEnumerable<double> Knots(int count, Func<int, double> knot) => Enumerable.Range(1, count).Select(knot);

    /// <summary>The largest distance found between <paramref name="curve"/> and <paramref name="fit"/> at the same parameter.</summary>
    public static double Of(CurveAdaptorBase curve, BSplineCurve3D fit)
    {
        double a = fit.FirstParameter, b = fit.LastParameter;
        return Sample([.. Breaks(curve, a, b), .. Knots(fit.KnotCount, fit.Knot)],
                      t => curve.Value(t).DistanceTo(fit.Evaluate(t))).Largest;
    }

    /// <summary>The largest distance found between <paramref name="curve"/> and <paramref name="fit"/>, and the largest along
    /// each coordinate.</summary>
    public static (double Distance, double X, double Y) Of(Curve2DAdaptorBase curve, BSplineCurve2D fit)
    {
        double x = 0, y = 0;
        double a = fit.FirstParameter, b = fit.LastParameter;
        double largest = Sample([.. Breaks(curve, a, b), .. Knots(fit.KnotCount, fit.Knot)], t =>
        {
            Point2D p = curve.Value(t), q = fit.Evaluate(t);
            x = Math.Max(x, Math.Abs(p.X - q.X));
            y = Math.Max(y, Math.Abs(p.Y - q.Y));
            return p.DistanceTo(q);
        }).Largest;
        return (largest, x, y);
    }

    /// <summary>
    /// The largest distance found between <paramref name="surface"/> and <paramref name="fit"/> at the same parameters, over
    /// the grid of both ways' breaks (the source's at C3 and the fit's knots) and the points between: eight between where
    /// the grid stays within 40,000 points, fewer (at least one) on a surface of many spans, whose spans are then short.
    /// </summary>
    public static double Of(SurfaceAdaptorBase surface, BSplineSurface fit)
    {
        double u0 = fit.UKnot(1), u1 = fit.UKnot(fit.UKnotCount), v0 = fit.VKnot(1), v1 = fit.VKnot(fit.VKnotCount);
        double[] us = [.. SurfaceBreaks(surface, true, u0, u1).Concat(Knots(fit.UKnotCount, fit.UKnot)).Distinct().Order()];
        double[] vs = [.. SurfaceBreaks(surface, false, v0, v1).Concat(Knots(fit.VKnotCount, fit.VKnot)).Distinct().Order()];
        int cells = Math.Max(1, (us.Length - 1) * (vs.Length - 1));
        int between = Math.Clamp((int)Math.Sqrt(40_000.0 / cells) - 1, 1, Between);
        double largest = 0;
        Sample(us, u =>
        {
            largest = Math.Max(largest, Sample(vs, v => surface.Value(u, v).DistanceTo(fit.Evaluate(u, v)), between).Largest);
            return 0;
        }, between);
        return largest;
    }

    private static IEnumerable<double> SurfaceBreaks(SurfaceAdaptorBase surface, bool inU, double a, double b)
    {
        int count = inU ? surface.NbUIntervals(Continuity.C3) : surface.NbVIntervals(Continuity.C3);
        var cuts = new NCollection_Array1<double>(1, count + 1);
        if (inU)
        {
            surface.UIntervals(cuts, Continuity.C3);
        }
        else
        {
            surface.VIntervals(cuts, Continuity.C3);
        }
        return [a, b, .. Enumerable.Range(1, count + 1).Select(i => cuts[i]).Where(t => t > a && t < b)];
    }
}
