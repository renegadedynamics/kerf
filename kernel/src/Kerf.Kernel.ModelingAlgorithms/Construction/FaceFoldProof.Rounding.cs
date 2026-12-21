// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;
using Kerf.Geometry;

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

    /// <summary>
    /// Decision 99002: a non-periodic surface's Bézier patches over [ka, kb] × [kc, kd] (knots of its own), made by Kerf's
    /// own Boehm insertion on homogeneous poles with each pole's rounding bound carried beside it (as the loft's,
    /// decision 98205: <see cref="BlendBound"/>), not OCCT's Segment and InsertUKnot bounded by a level for every knot
    /// (SplinePatches.ConversionError, decision 97701). The poles' points and weights, the distinct knots, and
    /// the largest bound of the poles kept (relative to their weights, S the surface's poles' points' size); null where
    /// the surface is periodic, a knot's multiplicity passes the degree, or the bounds can't be carried (the caller then
    /// converts as before).
    /// </summary>
    internal static (V[,] Points, double[,] Weights, double[] Ku, double[] Kv, double Error)? CarriedPatches(
        BSplineSurface given, double ka, double kb, double kc, double kd, CancellationToken cancellation)
    {
        if (given.IsUPeriodic || given.IsVPeriodic)
            return null;
        var (p, q) = (given.UDegree, given.VDegree);
        var (nu, nv) = (given.UControlPointCount, given.VControlPointCount);
        var flatU = Flat(given.UKnots, given.UMultiplicities);
        var flatV = Flat(given.VKnots, given.VMultiplicities);
        if (flatU.Count != nu + p + 1 || flatV.Count != nv + q + 1)
            return null;
        var points = given.ControlPoints;
        var weights = given.Weights;
        // The stored poles times their weights: each coordinate within u·W·|P| ≤ u·S·W of the exact product, so 2u
        var grid = new H[nu, nv];
        var rho = new double[nu, nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                var pt = points[i, j];
                var w = weights[i, j];
                if (!(w > 0) || !double.IsFinite(w))
                    return null;
                grid[i, j] = H.Of(new V(pt.X, pt.Y, pt.Z), w);
                rho[i, j] = 2 * ProofRounding.U;
            }
        // Along u (each column of poles a curve), then along v
        if (Converted(grid, rho, flatU, p, ka, kb, true, cancellation) is not { } alongU)
            return null;
        if (Converted(alongU.Grid, alongU.Rho, flatV, q, kc, kd, false, cancellation) is not { } both)
            return null;
        var (mu, mv) = (both.Grid.GetLength(0), both.Grid.GetLength(1));
        var outPoints = new V[mu, mv];
        var outWeights = new double[mu, mv];
        double error = 0;
        for (int i = 0; i < mu; i++)
            for (int j = 0; j < mv; j++)
            {
                var h = both.Grid[i, j];
                (outPoints[i, j], outWeights[i, j]) = (h.Point, h.W);
                error = Math.Max(error, both.Rho[i, j]);
            }
        if (!(error < 0.25))
            return null;
        return (outPoints, outWeights, alongU.Distinct, both.Distinct, error);
    }

    private static List<double> Flat(IReadOnlyList<double> knots, IReadOnlyList<int> multiplicities)
    {
        var flat = new List<double>();
        for (int k = 0; k < knots.Count; k++)
            for (int m = 0; m < multiplicities[k]; m++)
                flat.Add(knots[k]);
        return flat;
    }

    // One direction of CarriedPatches: every distinct knot in [a, b] inside the range raised to the degree, by Boehm's
    // insertion on each line of poles with its bounds, and the poles of the spans over [a, b] kept
    private static (H[,] Grid, double[,] Rho, double[] Distinct)? Converted(H[,] grid, double[,] rho, List<double> flat, int degree,
                                                                           double a, double b, bool inU, CancellationToken cancellation)
    {
        var (first, last) = (flat[0], flat[^1]);
        var distinct = flat.Where(k => k >= a && k <= b).Distinct().ToArray();
        if (distinct.Length < 2 || distinct[0] != a || distinct[^1] != b)
            return null;
        var inserted = new List<double>();
        foreach (var k in distinct)
        {
            var times = flat.Count(x => x == k);
            var target = k == first || k == last ? degree + 1 : degree;
            if (times > target)
                return null;
            for (int t = times; t < target; t++)
                inserted.Add(k);
        }
        var lines = inU ? grid.GetLength(1) : grid.GetLength(0);
        var count = inU ? grid.GetLength(0) : grid.GetLength(1);
        var kept = (distinct.Length - 1) * degree + 1;
        var outGrid = inU ? new H[kept, lines] : new H[lines, kept];
        var outRho = inU ? new double[kept, lines] : new double[lines, kept];
        int start = -1;
        for (int line = 0; line < lines; line++)
        {
            Cancellation.ThrowIfRequested(cancellation);
            var poles = new List<H>(count + inserted.Count);
            var bounds = new List<double>(count + inserted.Count);
            for (int i = 0; i < count; i++)
            {
                poles.Add(inU ? grid[i, line] : grid[line, i]);
                bounds.Add(inU ? rho[i, line] : rho[line, i]);
            }
            var knots = new List<double>(flat);
            foreach (var u in inserted)
                if (!InsertCarried(poles, bounds, knots, degree, u))
                    return null;
            // The first span over [a, b]: its index the last knot equal to a; its poles from that less the degree
            if (start < 0)
                start = knots.LastIndexOf(a) - degree;
            if (start < 0 || start + kept > poles.Count)
                return null;
            for (int i = 0; i < kept; i++)
                if (inU)
                    (outGrid[i, line], outRho[i, line]) = (poles[start + i], bounds[start + i]);
                else
                    (outGrid[line, i], outRho[line, i]) = (poles[start + i], bounds[start + i]);
        }
        return (outGrid, outRho, distinct);
    }

    // Boehm's insertion of one knot u (inside the range), each blend's bound BlendBound of its two poles'; false where a
    // bound can't be carried
    private static bool InsertCarried(List<H> poles, List<double> bounds, List<double> knots, int p, double u)
    {
        // The span k: knots[k] ≤ u < knots[k + 1]
        int k = knots.FindLastIndex(x => x <= u);
        if (k < p || k >= poles.Count)
            return false;
        var newPoles = new H[poles.Count + 1];
        var newBounds = new double[poles.Count + 1];
        for (int i = 0; i <= k - p; i++)
            (newPoles[i], newBounds[i]) = (poles[i], bounds[i]);
        for (int i = k - p + 1; i <= k; i++)
        {
            var alpha = (u - knots[i]) / (knots[i + p] - knots[i]);
            newBounds[i] = BlendBound(alpha, poles[i], poles[i - 1], bounds[i], bounds[i - 1]);
            if (!double.IsFinite(newBounds[i]))
                return false;
            newPoles[i] = alpha * poles[i] + (1 - alpha) * poles[i - 1];
        }
        for (int i = k + 1; i <= poles.Count; i++)
            (newPoles[i], newBounds[i]) = (poles[i - 1], bounds[i - 1]);
        poles.Clear();
        poles.AddRange(newPoles);
        bounds.Clear();
        bounds.AddRange(newBounds);
        knots.Insert(k + 1, u);
        return true;
    }

    /// <summary>
    /// The bound on a Boehm blend α̃·a + fl(1 − α̃)·c of two computed poles, each within its ρ of the exact (decision 98205's
    /// <c>HCurve.BlendBound</c>, the same derivation): ρ_max + 8u·(1 + σ), σ the two poles' exact weights' ratio, at most
    /// the computed ratio times (1 + ρ_max)/(1 − ρ_max); infinite where ρ_max isn't under a quarter, α̃ isn't in [0, 1] or
    /// a weight isn't positive and finite.
    /// </summary>
    internal static double BlendBound(double alpha, H a, H c, double rhoA, double rhoC)
    {
        var most = Math.Max(rhoA, rhoC);
        if (!(most < 0.25) || !(alpha >= 0 && alpha <= 1) || !(a.W > 0 && c.W > 0) || !double.IsFinite(a.W) || !double.IsFinite(c.W))
            return double.PositiveInfinity;
        var ratio = ProofRounding.DivUp(Math.Max(a.W, c.W), Math.Min(a.W, c.W));
        var sigma = ProofRounding.MulUp(ratio, ProofRounding.DivUp(ProofRounding.AddUp(1, most), ProofRounding.Down(1 - most)));
        return ProofRounding.AddUp(most, ProofRounding.MulUp(8 * ProofRounding.U, ProofRounding.AddUp(1, sigma)));
    }
}
