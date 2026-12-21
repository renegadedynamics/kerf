using Kerf.Engine.Numerics;

namespace Kerf.Modeling;

// Kerf (decision 98202): the loft fold proof's own rounding bounded rigorously, with the kernel's machinery (decision
// 97701; ProofRounding and Enclosure compiled in from the kernel's source), as the face fold proof's is (decision 98201).
// Each patch carries ρ (Error), relative to its poles' weights, and S (Scale), bounding the exact poles' points'
// coordinates: every homogeneous coordinate is within ρ·S·W of the exact patch's, every weight within ρ·W. The normals'
// cones widen each control vector by the angle its derived bound can turn it through (0.12.1 widened none, and dropped
// those under 1e-12 of the largest), the joined proof's by the same bound (0.12.1's reasoned 1e-13 kept as a floor), and
// the crossing search's boxes and planes by the poles' points' bound.
internal static partial class ControlledLoft
{
    // √3 rounded upward: a vector whose coordinates are each within e lies within √3·e
    private const double Root3 = 1.7320508075688774;

    // √2 rounded upward
    private const double Root2 = 1.4142135623730951;

    // A computed unit vector's length (a vector over its computed length; an axis's sum over its own): within 16u of 1
    private const double UnitLength = 1 + (16 * ProofRounding.U);

    private static double UnitProductError() => ProofRounding.ProductError(UnitLength, UnitLength);

    // Upper and lower bounds on the exact angle between two computed unit vectors (atan2 and its rounding)
    private static double AngleUp(Vector3D a, Vector3D b) => ProofRounding.AngleAbove(a.Cross(b).Magnitude, a.Dot(b), UnitProductError());

    private static double AngleDown(Vector3D a, Vector3D b) => ProofRounding.AngleBelow(a.Cross(b).Magnitude, a.Dot(b), UnitProductError());

    // Two cones of S_u and S_v that prove the normal never vanishes (and a convex rectangle they cover one-to-one): the
    // axes' angle bounded below and above, the sums upward, against 0.12.1's margins of 1e-9
    private static bool Transverse((Vector3D Axis, double Spread) u, (Vector3D Axis, double Spread) v) =>
        ProofRounding.Down(ProofRounding.Down(AngleDown(u.Axis, v.Axis) - u.Spread) - v.Spread) > 1e-9
        && ProofRounding.AddUp(ProofRounding.AddUp(AngleUp(u.Axis, v.Axis), u.Spread), v.Spread) < Math.PI - 1e-9;

    // The angle a vector of computed length `length` may turn through, within `error` of the exact: asin of the ratio,
    // upward (the length's rounding taken off, asin widened by 8 ulps); NaN where the ratio passes a quarter
    private static double Slack(double error, double length)
    {
        double ratio = ProofRounding.DivUp(error, ProofRounding.Down(length * (1 - (4 * ProofRounding.U))));
        return ratio <= 0.25 ? ProofRounding.Up(Math.Asin(ratio) * (1 + (8 * ProofRounding.U))) : double.NaN;
    }

    // Decision 99001: n·x bounded below and above for every exact vector within `each` of x in every coordinate, n taken
    // as stored (a direction tested needn't be exact, only its products with the exact vectors bounded): the dot's three
    // products and two sums within γ_3 of Σ|n_i·x_i|, itself computed within γ_3 (so γ_4 of the computed sum), and the
    // exact vector's offset within ‖n‖₁·each, ‖n‖₁ computed within γ_2
    private static double DotError(Vector3D n, Vector3D x, double each)
    {
        double terms = Math.Abs(n.X * x.X) + Math.Abs(n.Y * x.Y) + Math.Abs(n.Z * x.Z);
        double l1 = Math.Abs(n.X) + Math.Abs(n.Y) + Math.Abs(n.Z);
        return ProofRounding.AddUp(ProofRounding.MulUp(ProofRounding.Gamma(4), terms),
                                   ProofRounding.MulUp(ProofRounding.MulUp(l1, 1 + ProofRounding.Gamma(2)), each));
    }

    private static double DotLow(Vector3D n, Vector3D x, double each) => ProofRounding.Down(n.Dot(x) - DotError(n, x, each));

    private static double DotHigh(Vector3D n, Vector3D x, double each) => ProofRounding.AddUp(n.Dot(x), DotError(n, x, each));

    // Decision 99001: (p − o)·n bounded below and above for every exact point within `reach` of p in every coordinate: the
    // difference's roundings (u of each coordinate) and the dot's, as DotError's
    private static (double Low, double High) Offset(Point3D p, Point3D o, Vector3D n, double reach)
    {
        var d = p - o;
        double terms = Math.Abs(n.X * d.X) + Math.Abs(n.Y * d.Y) + Math.Abs(n.Z * d.Z);
        double l1 = Math.Abs(n.X) + Math.Abs(n.Y) + Math.Abs(n.Z);
        double error = ProofRounding.AddUp(ProofRounding.MulUp(ProofRounding.Gamma(5), terms),
                                           ProofRounding.MulUp(ProofRounding.MulUp(l1, 1 + ProofRounding.Gamma(2)), reach));
        double dot = n.Dot(d);
        return (ProofRounding.Down(dot - error), ProofRounding.AddUp(dot, error));
    }

    // The bound, each coordinate, on a Bézier product's control vectors Σ c·w·d − Σ c′·g·h against the exact ones (each
    // sum's binomial factors summing to 1, computed within γ_5): the data's error and each term's and the sum's rounding
    // (as the face fold proof's, decision 98201)
    private static double NumeratorError(double wMax, double wErr, double dMax, double dErr, double gMax, double gErr, double hMax, double hErr, int terms)
    {
        double data = ProofRounding.AddUp(
            ProofRounding.AddUp(ProofRounding.MulUp(wErr, dMax), ProofRounding.MulUp(ProofRounding.AddUp(wMax, wErr), dErr)),
            ProofRounding.AddUp(ProofRounding.MulUp(gErr, hMax), ProofRounding.MulUp(ProofRounding.AddUp(gMax, gErr), hErr)));
        double size = ProofRounding.AddUp(ProofRounding.MulUp(wMax, dMax), ProofRounding.MulUp(gMax, hMax));
        return ProofRounding.AddUp(ProofRounding.MulUp(data, 1 + ProofRounding.Gamma(5)), ProofRounding.MulUp(ProofRounding.Gamma(terms + 10), size));
    }

    /// <summary>
    /// S for a column's Bézier patches (decision 98205): the grid's points' and the tips' largest coordinate, a few ulps
    /// over (the points read back as x·w / w are within u of the grid's). Every pole the insertions make lies in the hull
    /// of the grid's, so S bounds them all. Infinite where a weight isn't positive and finite. Each patch's ρ is its
    /// poles', carried through the insertions that reached them (<c>HCurve.InsertKnots</c> with bounds; decision 98205
    /// replaced decision 98202's count of a level for every knot inserted, which refused sliver spans).
    /// </summary>
    private static double PatchScale(H4[,] grid, IEnumerable<Point3D> tips)
    {
        double scale = 0;
        foreach (var h in grid)
        {
            if (!(h.W > 0) || !double.IsFinite(h.W))
                return double.PositiveInfinity;
            var p = h.Point;
            scale = Math.Max(scale, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
        }
        foreach (var t in tips)
            scale = Math.Max(scale, Math.Max(Math.Abs(t.X), Math.Max(Math.Abs(t.Y), Math.Abs(t.Z))));
        return ProofRounding.MulUp(scale, 1 + (8 * ProofRounding.U));
    }

    /// <summary>
    /// For tests (decision 98202): the control vectors of S_u's (or S_v's) numerator over a Bézier patch of these
    /// homogeneous poles, as the normals' cones read them (rational: the product A_d·w − A·w_d; else the poles'
    /// differences), with the rigorous bound on each (Fixed + PerLength × its length), the poles within
    /// <paramref name="error"/> of the exact relative to their weights, <paramref name="scale"/> bounding the exact points.
    /// </summary>
    internal static (Vector3D[] Vectors, double Fixed, double PerLength) ControlVectorsOf(H4[,] poles, bool inU, double error, double scale)
    {
        var patch = new Patch { P = poles.GetLength(0) - 1, Q = poles.GetLength(1) - 1, Poles = poles, U0 = 0, U1 = 1, V0 = 0, V1 = 1, Error = error, Scale = scale };
        var (p, q) = (patch.P, patch.Q);
        var rational = false;
        foreach (var h in poles)
            rational |= h.W != poles[0, 0].W;
        var (m, n) = inU ? (p, q + 1) : (p + 1, q);
        var (spatial, weight) = (new Vector3D[m * n], new double[m * n]);
        patch.DifferenceFor(inU, spatial, weight);
        var vectors = spatial;
        if (rational)
        {
            vectors = new Vector3D[(inU ? 2 * p : 2 * p + 1) * (inU ? 2 * q + 1 : 2 * q)];
            patch.NumeratorFor(spatial, weight, inU ? p - 1 : p, inU ? q : q - 1, vectors);
        }
        var (fixedError, perLength) = patch.VectorBound(inU, rational);
        return (vectors, fixedError, perLength);
    }

    /// <summary>
    /// For tests (decision 99001): a Bézier patch's directions from a tip, X − W·T of its poles (the row v = 1 left out
    /// where it reaches the tip there), with each one's bound, the poles within <paramref name="error"/> of the exact
    /// relative to their weights, <paramref name="scale"/> bounding the exact points.
    /// </summary>
    internal static (Vector3D[] Vectors, double[] Errors) DirectionsOf(H4[,] poles, double error, double scale, Point3D tip, bool reaches)
    {
        var patch = new Patch
        {
            P = poles.GetLength(0) - 1, Q = poles.GetLength(1) - 1, Poles = poles, U0 = 0, U1 = 1, V0 = 0, V1 = 1, Error = error, Scale = scale,
            EndTip = reaches ? tip : null,
        };
        return patch.DirectionsFrom(tip, reaches)!.Value;
    }

    /// <summary>For tests (decision 99001): the bounds on a point's distance from a chord a cap's outline reads.</summary>
    internal static (double Low, double High) ChordDistanceOf((double X, double Y) p, double ax, double ay, double bx, double by) =>
        CapOutline.ChordDistance(p, ax, ay, bx, by);

    private sealed partial class Patch
    {
        public void DifferenceFor(bool inU, Span<Vector3D> spatial, Span<double> weight) => Difference(inU, spatial, weight);

        public void NumeratorFor(ReadOnlySpan<Vector3D> ad, ReadOnlySpan<double> wd, int dp, int dq, Span<Vector3D> result) => Numerator(ad, wd, dp, dq, result);

        /// <summary>
        /// Kerf (decision 98202): ρ, the poles' bound relative to their weights against the exact patch's, and S, bounding
        /// the exact poles' points' coordinates; a cut's pieces carry <see cref="ProofRounding.CutRelative"/> of it.
        /// </summary>
        public double Error { get; init; }
        public double Scale { get; init; }

        /// <summary>The most any pole's point, as computed (x·w / w), lies from the exact pole's, each coordinate.</summary>
        public double Reach => ProofRounding.PointError(Error, Scale, ProofRounding.MulUp(2, Scale));

        // The bound a cut's pieces carry: de Casteljau's levels (positive combinations) and a tip's row recomputed
        private double CutError(int degree) => ProofRounding.AddUp(ProofRounding.CutRelative(Error, degree), 4 * ProofRounding.U);

        // The heaviest weight and largest homogeneous coordinate; false where a weight isn't positive and finite
        private bool Sizes(out double heaviest, out double coordinate)
        {
            (heaviest, coordinate) = (0, 0);
            foreach (var h in Poles)
            {
                if (!(h.W > 0) || !double.IsFinite(h.W) || !double.IsFinite(h.X) || !double.IsFinite(h.Y) || !double.IsFinite(h.Z))
                    return false;
                heaviest = Math.Max(heaviest, h.W);
                coordinate = Math.Max(coordinate, Math.Max(Math.Abs(h.X), Math.Max(Math.Abs(h.Y), Math.Abs(h.Z))));
            }
            return true;
        }

        // The poles' absolute bounds, each coordinate: weights within E_W = ρ·W̃ / (1 − ρ), coordinates within S·E_W
        private (double Weight, double Coordinate) Bounds(double heaviest)
        {
            if (!(Error < 0.5) || !double.IsFinite(Scale))
                return (double.PositiveInfinity, double.PositiveInfinity);
            var weight = ProofRounding.DivUp(ProofRounding.MulUp(Error, heaviest), ProofRounding.Down(1 - Error));
            return (weight, ProofRounding.MulUp(Scale, weight));
        }

        /// <summary>
        /// The rigorous bound on each of S_u's (or S_v's) numerator's control vectors against the exact (decision 98202):
        /// <c>Fixed</c> + <c>PerLength</c> × its length. Rational, the product A_d·w − A·w_d (<see cref="NumeratorError"/>);
        /// not, the poles' differences, the numerator over w being Σ b·(a_i − w_d,i·p) with the exact w_d,i within
        /// 2·degree·E_W of the computed (nothing) and the points within S. Infinite where the patch can't be read.
        /// </summary>
        internal (double Fixed, double PerLength) VectorBound(bool inU, bool rational)
        {
            if (!Sizes(out var heaviest, out var coordinate))
                return (double.PositiveInfinity, 0);
            var (ew, ex) = Bounds(heaviest);
            var degree = inU ? P : Q;
            if (!rational)
            {
                var fixedError = ProofRounding.MulUp(Root3, ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ex),
                    ProofRounding.MulUp(ProofRounding.MulUp(2 * degree, ew), Scale)));
                return (fixedError, ProofRounding.AddUp(2 * ProofRounding.U, ProofRounding.MulUp(Root3, ProofRounding.Gamma(3))));
            }
            // The differences' largest as computed (a small patch's are far under its poles' size), their rounding γ_3 of them
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var (spatial, weight) = (new Vector3D[m * n], new double[m * n]);
            Difference(inU, spatial, weight);
            double adMax = 0, wdMax = 0;
            foreach (var x in spatial)
                adMax = Math.Max(adMax, Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z))));
            foreach (var x in weight)
                wdMax = Math.Max(wdMax, Math.Abs(x));
            var adErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ex), ProofRounding.MulUp(ProofRounding.Gamma(3), adMax));
            var wdErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ew), ProofRounding.MulUp(ProofRounding.Gamma(3), wdMax));
            return (ProofRounding.MulUp(Root3, NumeratorError(heaviest, ew, adMax, adErr, wdMax, wdErr, coordinate, ex, (P + 1) * (Q + 1))),
                    2 * ProofRounding.U);
        }

        /// <summary>
        /// The bound on Hh's control vectors (the tip's factor taken out, decision 3252) against the exact Hh = f·(X − W·T),
        /// each coordinate (√3 for a vector), and on the tip numerator Hh_u·w − Hh·w_u's (decision 98202).
        /// </summary>
        internal (double Factored, double Numerator) TipBounds(ReadOnlySpan<Vector3D> hh)
        {
            if (!Sizes(out var heaviest, out var coordinate))
                return (double.PositiveInfinity, double.PositiveInfinity);
            var (ew, ex) = Bounds(heaviest);
            var t = (EndTip ?? StartTip)!.Value;
            var tip = Math.Max(Math.Abs(t.X), Math.Max(Math.Abs(t.Y), Math.Abs(t.Z)));
            double hhMax = 0;
            foreach (var x in hh)
                hhMax = Math.Max(hhMax, Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z))));
            var data = ProofRounding.AddUp(ex, ProofRounding.MulUp(ew, tip));
            var rounding = ProofRounding.MulUp(ProofRounding.Gamma(5), ProofRounding.AddUp(coordinate, ProofRounding.MulUp(heaviest, tip)));
            var hhErr = ProofRounding.MulUp(ProofRounding.MulUp(Q, ProofRounding.AddUp(data, rounding)), 1 + ProofRounding.Gamma(2));
            var dMax = ProofRounding.MulUp(ProofRounding.MulUp(2 * P, hhMax), 1 + ProofRounding.Gamma(2));
            var wuMax = ProofRounding.MulUp(ProofRounding.MulUp(2 * P, heaviest), 1 + ProofRounding.Gamma(2));
            var dErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * P, hhErr), ProofRounding.MulUp(ProofRounding.Gamma(2), dMax));
            var wuErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * P, ew), ProofRounding.MulUp(ProofRounding.Gamma(2), wuMax));
            return (ProofRounding.MulUp(Root3, hhErr),
                    ProofRounding.MulUp(Root3, NumeratorError(heaviest, ew, dMax, dErr, wuMax, wuErr, hhMax, hhErr, 2 * (P + 1) * (Q + 1))));
        }
    }

    // The cone the control vectors (m by n) span, each widened by the angle its bound (fixed + perLength × its length) can
    // turn it through, as an axis and the largest angle from it, upward; null where it reaches a right angle, a corner's
    // vector (the derivative itself there) is too short to point anywhere for sure, or any vector is (decision 98202:
    // 0.12.1 dropped vectors under 1e-12 of the largest, whose directions the rounding leaves unknown, and widened none)
    private static (Vector3D Axis, double Spread)? Cone(ReadOnlySpan<Vector3D> vectors, int m, int n, double fixedError, double perLength)
    {
        double largest = 0;
        foreach (var x in vectors)
            largest = Math.Max(largest, x.Magnitude);
        if (!(largest > 0) || !double.IsFinite(fixedError))
            return null;
        var floor = 1e-12 * largest;
        if (!(vectors[0].Magnitude > floor && vectors[(m - 1) * n].Magnitude > floor && vectors[n - 1].Magnitude > floor && vectors[m * n - 1].Magnitude > floor))
            return null;
        var sum = new Vector3D(0, 0, 0);
        Span<double> slacks = vectors.Length <= 256 ? stackalloc double[vectors.Length] : new double[vectors.Length];
        for (int k = 0; k < vectors.Length; k++)
        {
            var length = vectors[k].Magnitude;
            var slack = Slack(ProofRounding.AddUp(fixedError, ProofRounding.MulUp(perLength, length)), length);
            if (!(slack >= 0))
                return null;
            slacks[k] = slack;
            sum += vectors[k] / length;
        }
        if (!(sum.Magnitude > 0))
            return null;
        var axis = sum / sum.Magnitude;
        double spread = 0;
        for (int k = 0; k < vectors.Length; k++)
            spread = Math.Max(spread, ProofRounding.AddUp(AngleUp(axis, vectors[k] / vectors[k].Magnitude), slacks[k]));
        return spread < Math.PI / 2 - 1e-9 ? (axis, spread) : null;
    }
}
