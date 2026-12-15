// Kerf (decision 90424): the bounds of a B-spline segment, shared by curves, surfaces and laws.

using Kerf.Engine;
using Kerf.Engine.Foundation;

namespace Kerf.Geometry;

/// <summary>
/// The bounds of a B-spline's <c>Segment</c> and how near a knot they may be moved onto it (decision 90424), shared by
/// curves, surfaces and laws: clamped to the knot range within OCCT's eps, then an eps capped by the gaps next to each bound
/// only, and moved onto a knot only where that changes the geometry by less than <see cref="Precision.Confusion"/>.
/// </summary>
internal static class SegmentBounds
{
    /// <summary><paramref name="b"/>, or the end knot if it lies outside the range [<paramref name="first"/>,
    /// <paramref name="last"/>] by no more than <paramref name="eps"/> (OCCT's eps): OCCT merges such a bound with the end
    /// knot. A periodic direction, or a bound farther out, is left as it is.</summary>
    internal static double Clamp(double b, double first, double last, double eps, bool periodic)
    {
        if (periodic)
        {
            return b;
        }

        if (b < first && first - b <= eps)
        {
            return first;
        }

        return b > last && b - last <= eps ? last : b;
    }

    /// <summary>
    /// OCCT's <paramref name="eps"/>, capped at half the gaps on each side of every knot within eps of
    /// <paramref name="b1"/> or <paramref name="b2"/>, and, where that cap lowered it (the knots about the bound are
    /// crowded), under half a bound's distance to a knot within eps of it when moving it there could change the geometry by
    /// 1e-7 or more (decision 90426): <paramref name="slope"/>(lo, hi) bounds the
    /// derivative's magnitude between two parameters of one span (in a periodic direction, over the whole curve; infinity
    /// if unknown).
    /// </summary>
    internal static double Eps(NCollection_Array1<double> knots, bool periodic, double eps, double b1, double b2,
                               Func<double, double, double> slope)
    {
        eps = Near(knots, periodic, eps, b1, slope);
        return Near(knots, periodic, eps, b2, slope);
    }

    private static double Near(NCollection_Array1<double> knots, bool periodic, double eps, double b,
                               Func<double, double, double> slope)
    {
        int lo = knots.Lower(), hi = knots.Upper();
        if (hi <= lo || double.IsNaN(b))
        {
            return eps;
        }

        // The span [knots[i], knots[i + 1]] that b lies in, the last one at the end
        int i = lo, j = hi;
        while (j - i > 1)
        {
            int m = (i + j) >> 1;
            if (b < knots.Value(m))
            {
                j = m;
            }
            else
            {
                i = m;
            }
        }

        // Every knot within eps of b caps eps at half the gaps on both sides of it: then at most one knot is within eps of b,
        // and the index search after the insertion can't step past a second. Spans with no end within eps of b don't count,
        // so a crowd a span away from the bound leaves OCCT's eps as it was.
        double window = eps;
        for (int k = i; k >= lo && b - knots.Value(k) <= window; k--)
        {
            eps = Math.Min(eps, GapsAround(knots, k, periodic));
        }

        for (int k = i + 1; k <= hi && knots.Value(k) - b <= window; k++)
        {
            eps = Math.Min(eps, GapsAround(knots, k, periodic));
        }

        // Only where the knots about b are crowded (the gaps above lowered eps): elsewhere OCCT's merge stands as it is, which
        // its parity on ordinary data needs (a line with |C'| = 837 whose bound is 2.06e-10 from its end knot: OCCT merges
        // them, moving the end 1.7e-7; the full run's AIX.brep and Booleans with crossings 1e-10 apart, decision 90426)
        if (eps >= window)
        {
            return eps;
        }

        foreach (double k in (ReadOnlySpan<double>)[knots.Value(i), knots.Value(i + 1)])
        {
            double d = Math.Abs(b - k);
            if (d > 0 && d <= eps && !(d * slope(Math.Min(b, k), Math.Max(b, k)) < Precision.Confusion()))
            {
                // Moving b onto k could move the segment's end by the tolerance or more: insert b where it was asked
                eps = d / 2;
            }
        }

        return eps;
    }

    // Half the lesser gap on either side of knots[k] (wrapped in a periodic direction)
    private static double GapsAround(NCollection_Array1<double> knots, int k, bool periodic)
    {
        int lo = knots.Lower(), hi = knots.Upper();
        double g = double.PositiveInfinity;
        if (k > lo)
        {
            g = knots.Value(k) - knots.Value(k - 1);
        }
        else if (periodic)
        {
            g = knots.Value(hi) - knots.Value(hi - 1);
        }

        if (k < hi)
        {
            g = Math.Min(g, knots.Value(k + 1) - knots.Value(k));
        }
        else if (periodic)
        {
            g = Math.Min(g, knots.Value(lo + 1) - knots.Value(lo));
        }

        return g / 2;
    }

    /// <summary>
    /// A bound on the derivative's magnitude over [<paramref name="lo"/>, <paramref name="hi"/>], inside one span of a
    /// non-periodic B-spline of degree <paramref name="deg"/> with flat knots <paramref name="flat"/> (1-based, as its poles):
    /// the largest derivative pole of that span, deg × <paramref name="step"/>(i) / (flat[i + deg + 1] − flat[i + 1]), where
    /// step(i) is the largest |P(i+1) − P(i)| (over every row of a surface), times (wmax/wmin)² over the span's poles if
    /// <paramref name="weightRatio"/> is given.
    /// </summary>
    internal static double Slope(NCollection_Array1<double> flat, int deg, double lo, double hi, Func<int, double> step,
                                 Func<int, int, double>? weightRatio)
    {
        double mid = 0.5 * (lo + hi);
        int s = flat.Lower() + deg, last = flat.Upper() - deg - 1;
        while (s < last && !(mid < flat.Value(s + 1)))
        {
            s++;
        }

        double m = 0;
        for (int i = s - deg; i < s; i++)
        {
            double den = flat.Value(i + deg + 1) - flat.Value(i + 1);
            if (den > 0)
            {
                m = Math.Max(m, deg * step(i) / den);
            }
        }

        if (weightRatio is not null)
        {
            double r = weightRatio(s - deg, s);
            m *= r * r;
        }

        return m;
    }

    /// <summary>
    /// A bound on the derivative's magnitude anywhere on a periodic B-spline of degree <paramref name="deg"/> with
    /// <paramref name="nPoles"/> poles and flat knots <paramref name="flat"/>: deg × the largest wrapped pole step, where
    /// <paramref name="step"/>(i) is |P(i mod n + 1) − P(i)| for i in 1..n (over every row of a surface), over the least
    /// positive deg-wide knot gap flat[j + deg + 1] − flat[j + 1], times <paramref name="weightRatio"/>² (wmax/wmin over every
    /// weight, 1 if polynomial). Every derivative pole is bounded by this, so it bounds the derivative of every span.
    /// </summary>
    internal static double PeriodicSlope(NCollection_Array1<double> flat, int deg, int nPoles, Func<int, double> step,
                                         double weightRatio)
    {
        double maxStep = 0;
        for (int i = 1; i <= nPoles; i++)
        {
            maxStep = Math.Max(maxStep, step(i));
        }

        double minDen = double.PositiveInfinity;
        for (int j = flat.Lower(); j + deg + 1 <= flat.Upper(); j++)
        {
            double den = flat.Value(j + deg + 1) - flat.Value(j + 1);
            if (den > 0)
            {
                minDen = Math.Min(minDen, den);
            }
        }

        // No positive gap or a NaN: unknown, so never move a bound onto a knot
        double m = deg * maxStep / minDen * weightRatio * weightRatio;
        return double.IsNaN(m) || minDen == double.PositiveInfinity ? double.PositiveInfinity : m;
    }

    /// <summary>wmax/wmin over <paramref name="weights"/>[from..to].</summary>
    internal static double Ratio(Func<int, double> weights, int from, int to)
    {
        double wMin = double.PositiveInfinity, wMax = 0;
        for (int i = from; i <= to; i++)
        {
            double w = weights(i);
            wMin = Math.Min(wMin, w);
            wMax = Math.Max(wMax, w);
        }

        return wMin > 0 ? wMax / wMin : double.PositiveInfinity;
    }
}
