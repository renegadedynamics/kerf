// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;

namespace Kerf.Construction;

// Kerf (decision 98201): the fold proof's own rounding, bounded rigorously with the machinery of decision 97701
// (ProofRounding, Enclosure). Each piece carries ρ (Error), relative to its poles' weights, and S (Scale), bounding the
// exact poles' points' coordinates: every homogeneous coordinate is within ρ·S·W of the exact patch's, and every weight
// within ρ·W. The tests read bounds derived from them, never a margin chosen as many times a typical rounding; the old
// margins are kept as floors, so no surface is proved that wasn't before.
internal sealed partial class FaceFoldProof
{
    // √3 rounded upward: a vector whose coordinates are each within e lies within √3·e
    private const double Root3 = 1.7320508075688774;

    // The length of a unit vector as the proof computes one (a vector over its computed length; the axes' sums over theirs):
    // within a few ulps of 1, taken as at most 1 + 16u
    private const double UnitLength = 1 + (16 * ProofRounding.U);

    // The rounding of the cross product's length and the dot product of two such unit vectors (ProofRounding.ProductError)
    private static double UnitProductError() => ProofRounding.ProductError(UnitLength, UnitLength);

    /// <summary>An upper bound on the exact angle between two computed unit vectors (atan2 widened by its rounding).</summary>
    internal static double AngleUp(V a, V b) => ProofRounding.AngleAbove(a.Cross(b).Length, a.Dot(b), UnitProductError());

    /// <summary>A lower bound on the exact angle between two computed unit vectors, at least 0.</summary>
    internal static double AngleDown(V a, V b) => ProofRounding.AngleBelow(a.Cross(b).Length, a.Dot(b), UnitProductError());

    /// <summary>
    /// The angle a vector of computed length <paramref name="length"/> may turn through where it is within
    /// <paramref name="error"/> of the exact one, upward: asin of the ratio, the ratio rounded up and the length's own
    /// rounding (3u) taken off, asin widened by 8 ulps (ProofRounding's stated accuracy of the platform's asin). NaN where
    /// the ratio passes a quarter: a direction known to less than a sixth of a right angle is no direction.
    /// </summary>
    internal static double Slack(double error, double length)
    {
        double ratio = ProofRounding.DivUp(error, ProofRounding.Down(length * (1 - (4 * ProofRounding.U))));
        return ratio <= 0.25 ? ProofRounding.Up(Math.Asin(ratio) * (1 + (8 * ProofRounding.U))) : double.NaN;
    }

    /// <summary>
    /// The bound, each coordinate, on a Bézier product's control vectors Σ c·w·d − Σ c′·g·h against the exact ones, where
    /// each sum's factors c (products and quotients of exact binomials, computed within γ_5) sum to 1 for every result,
    /// w and g are scalars (weights or their differences), d and h vectors, each given as the most its computed value can
    /// be (Max) and its distance from the exact (Error): the data's error wErr·dMax + (wMax + wErr)·dErr (and g, h alike),
    /// plus each term's rounding (γ_9: the factor's γ_5, two products, a difference, a product) and the sum's over
    /// <paramref name="terms"/> terms, γ_n of the terms' sizes.
    /// </summary>
    internal static double ProductError(double wMax, double wErr, double dMax, double dErr, double gMax, double gErr, double hMax, double hErr, int terms)
    {
        double data = ProofRounding.AddUp(
            ProofRounding.AddUp(ProofRounding.MulUp(wErr, dMax), ProofRounding.MulUp(ProofRounding.AddUp(wMax, wErr), dErr)),
            ProofRounding.AddUp(ProofRounding.MulUp(gErr, hMax), ProofRounding.MulUp(ProofRounding.AddUp(gMax, gErr), hErr)));
        double size = ProofRounding.AddUp(ProofRounding.MulUp(wMax, dMax), ProofRounding.MulUp(gMax, hMax));
        return ProofRounding.AddUp(ProofRounding.MulUp(data, 1 + ProofRounding.Gamma(5)), ProofRounding.MulUp(ProofRounding.Gamma(terms + 10), size));
    }

    /// <summary>
    /// The relative bound and scale of the surface's Bézier poles as the proof reads them (decision 98201): OCCT's cutting
    /// of the surface into patches (Segment, InsertUKnot: de Boor's steps on homogeneous poles, bounded by
    /// <see cref="ProofRounding.ConversionRelative"/> as the classifier's patches are, decision 97701), each pole then read
    /// back as a point (x·w / w) and multiplied by its weight again (H.Of): the point within d = PointError(ρc, S, |p|),
    /// the product within W·((1 + ρc)·(d + u·|p|) + S·ρc) of the exact x·W. Infinite where the weights aren't positive or
    /// the bound passes a half.
    /// </summary>
    internal static double ReadRelative(double conversion, double scale, double largestPoint)
    {
        if (!(conversion < 0.5) || !(scale > 0) || !double.IsFinite(scale))
        {
            return double.PositiveInfinity;
        }

        double read = ProofRounding.PointError(conversion, scale, largestPoint);
        double coordinate = ProofRounding.AddUp(ProofRounding.MulUp(1 + conversion, ProofRounding.AddUp(read, ProofRounding.MulUp(ProofRounding.U, largestPoint))),
            ProofRounding.MulUp(scale, conversion));
        return ProofRounding.DivUp(coordinate, scale);
    }

    // The t in [0, 1] at which a de Casteljau cut of [lo, hi] (each known within an enclosure: a range's ends after an
    // earlier cut) is at or below `at` (or, `above`, at or above it) in exact arithmetic, lo + t·(hi − lo) bounded by
    // Enclosure, and the enclosure of the cut; NaN where t can't be brought there
    private static (double T, Enclosure Cut) Outward(Enclosure lo, Enclosure hi, double at, bool above)
    {
        double t = Math.Clamp((at - lo.Low) / (hi.High - lo.Low), 0, 1), step = 0;
        for (int k = 0; k < 80; k++)
        {
            // At t = 1 (or 0) the cut is the span's own end exactly (de Casteljau's steps are then copies)
            Enclosure cut = t == 1 ? hi : t == 0 ? lo : lo + (Enclosure.Of(t) * (hi - lo));
            if (above ? cut.Low >= at : cut.High <= at)
            {
                return (t, cut);
            }

            // Stepped outward by a step doubling each time (a narrow span far from 0 needs many ulps of t to pass the
            // enclosure's own width), at most to the span's end
            step = step == 0 ? Math.Max(Math.BitIncrement(t) - t, double.Epsilon) : 2 * step;
            t = above ? Math.Min(1, t + step) : Math.Max(0, t - step);
        }

        return (double.NaN, default);
    }

    // A grid's span of patches along u (or v) cut by de Casteljau at t, its rows kept below t (low) or above
    private static void CutSpan(H[,] grid, bool alongU, int span, int degree, double t, bool keepLow)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        var line = new H[degree + 1];
        var kept = new H[degree + 1];
        for (int r = 0; r < (alongU ? nv : nu); r++)
        {
            for (int i = 0; i <= degree; i++)
                line[i] = alongU ? grid[span * degree + i, r] : grid[r, span * degree + i];
            kept[keepLow ? 0 : degree] = keepLow ? line[0] : line[degree];
            for (int level = 1; level <= degree; level++)
            {
                for (int i = 0; i <= degree - level; i++)
                    line[i] = (1 - t) * line[i] + t * line[i + 1];
                if (keepLow)
                    kept[level] = line[0];
                else
                    kept[degree - level] = line[degree - level];
            }
            for (int i = 0; i <= degree; i++)
            {
                if (alongU)
                    grid[span * degree + i, r] = kept[i];
                else
                    grid[r, span * degree + i] = kept[i];
            }
        }
    }

    // The knots at or outside [a, b], for a periodic direction counted round its period: the greatest at or below a and the
    // least at or above b; where those span more than a period (b − a a whole turn, or a and b in one span round it), a
    // whole period from the lower, which holds the same points of the surface (a periodic surface is the same each turn)
    private static (double Low, double High, bool Whole) KnotsAround(IReadOnlyList<double> knots, bool periodic, double a, double b)
    {
        var (first, last) = (knots[0], knots[^1]);
        if (!periodic)
        {
            double low = first, high = last;
            foreach (var k in knots)
            {
                if (k <= a)
                    low = k;
                if (k >= b)
                {
                    high = k;
                    break;
                }
            }
            return (low, high, false);
        }
        var period = last - first;
        double below = double.NegativeInfinity, above = double.PositiveInfinity;
        var turn = Math.Floor((a - first) / period);
        for (var m = turn - 1; m <= turn + 2; m++)
            foreach (var k in knots)
            {
                var shifted = k + m * period;
                if (shifted <= a)
                    below = Math.Max(below, shifted);
            }
        turn = Math.Floor((b - first) / period);
        for (var m = turn - 1; m <= turn + 2; m++)
            foreach (var k in knots)
            {
                var shifted = k + m * period;
                if (shifted >= b)
                    above = Math.Min(above, shifted);
            }
        if (!double.IsFinite(below) || !double.IsFinite(above) || above - below > period)
            return (below, below + period, true);
        return (below, above, false);
    }
}
