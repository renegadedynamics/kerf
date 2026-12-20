// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;

namespace Kerf.Construction;

// The pieces the fold proof works on (decision 93001): rational Bézier patches of the face's surface in homogeneous form,
// each with its rectangle of the face's parameters, and the cones that bound its derivatives' directions. The maths is
// 0.12.1's loft proof (decisions 2714, 3252 and 3422, Kerf.Modeling's ControlledLoft.Folds, .FoldsJoined and .Tips),
// ported here for any face; the loft's own code is left as it is.
internal sealed partial class FaceFoldProof
{
    /// <summary>A vector, light and exact: the proof's own arithmetic, the same operations in the same order each time.</summary>
    internal readonly record struct V(double X, double Y, double Z)
    {
        public static V operator +(V a, V b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static V operator -(V a, V b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static V operator -(V a) => new(-a.X, -a.Y, -a.Z);
        public static V operator *(double s, V a) => new(s * a.X, s * a.Y, s * a.Z);
        public static V operator /(V a, double s) => new(a.X / s, a.Y / s, a.Z / s);
        public double Dot(V b) => X * b.X + Y * b.Y + Z * b.Z;
        public V Cross(V b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
        public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
    }

    /// <summary>A homogeneous pole: the point times its weight, and the weight.</summary>
    internal readonly record struct H(double X, double Y, double Z, double W)
    {
        public static H operator +(H a, H b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
        public static H operator -(H a, H b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
        public static H operator *(double s, H a) => new(s * a.X, s * a.Y, s * a.Z, s * a.W);
        public V Spatial => new(X, Y, Z);
        public V Point => new(X / W, Y / W, Z / W);
        public static H Of(V point, double w) => new(w * point.X, w * point.Y, w * point.Z, w);
    }

    /// <summary>A cone of directions: its unit axis and the largest angle of any direction it holds from the axis.</summary>
    internal readonly record struct Cone(V Axis, double Spread);

    // The angle between two vectors, by atan2 (well conditioned near 0 and π)
    internal static double Angle(V a, V b) => Math.Atan2(a.Cross(b).Length, a.Dot(b));

    // Two cones of S_u and S_v that prove the surface one-to-one over a convex rectangle their pieces cover (and its normal
    // never vanishing there): neither holds a direction along or against one the other holds
    // Kerf (decision 98201): the angle between the axes bounded below and above (atan2 and its rounding), the sums upward
    internal static bool Transverse(Cone u, Cone v)
    {
        var (low, high) = (AngleDown(u.Axis, v.Axis), AngleUp(u.Axis, v.Axis));
        return ProofRounding.Down(ProofRounding.Down(low - u.Spread) - v.Spread) > 1e-9
               && ProofRounding.AddUp(ProofRounding.AddUp(high, u.Spread), v.Spread) < Math.PI - 1e-9;
    }

    /// <summary>
    /// The cone that holds unit directions each widened by its own slack: their mean's direction and the largest angle
    /// from it, plus the slack; null where that reaches a right angle (0.12.1's <c>Spanned</c>).
    /// </summary>
    internal static Cone? Spanned(List<(V Unit, double Slack)> directions)
    {
        var sum = new V(0, 0, 0);
        foreach (var (unit, _) in directions)
            sum += unit;
        if (!(sum.Length > 0))
            return null;
        var axis = sum / sum.Length;
        double spread = 0;
        // Kerf (decision 98201): each angle bounded above (atan2 and its rounding), the slack added upward
        foreach (var (unit, slack) in directions)
            spread = Math.Max(spread, ProofRounding.AddUp(AngleUp(axis, unit), slack));
        return spread < Math.PI / 2 - 1e-9 ? new Cone(axis, spread) : null;
    }

    /// <summary>
    /// A cone holding several cones: every direction d of cone i has angle(axis, d) ≤ angle(axis, a_i) + spread_i, by the
    /// triangle inequality on the sphere. Null where that reaches a right angle.
    /// </summary>
    internal static Cone? Union(List<Cone> cones)
    {
        var sum = new V(0, 0, 0);
        foreach (var c in cones)
            sum += c.Axis;
        if (!(sum.Length > 0))
            return null;
        var axis = sum / sum.Length;
        double spread = 0;
        foreach (var c in cones)
            spread = Math.Max(spread, ProofRounding.AddUp(AngleUp(axis, c.Axis), c.Spread));
        return spread < Math.PI / 2 - 1e-9 ? new Cone(axis, spread) : null;
    }

    /// <summary>The binomial coefficients up to 64, each by the same loop (exact to n = 51; a numerator reaches 2 × 25).</summary>
    private static class Binomials
    {
        private const int Most = 64;
        private static readonly double[] Values = Table();

        public static double Of(int n, int k) => Values[n * (Most + 1) + k];

        private static double[] Table()
        {
            var table = new double[(Most + 1) * (Most + 1)];
            for (int n = 0; n <= Most; n++)
                for (int k = 0; k <= n; k++)
                {
                    double result = 1;
                    for (int i = 1; i <= k; i++)
                        result = result * (n - k + i) / i;
                    table[n * (Most + 1) + k] = result;
                }
            return table;
        }
    }

    // The Bernstein polynomials of a degree at t, and their derivatives
    private static void Bernstein(int degree, double t, Span<double> values, Span<double> derivatives)
    {
        if (degree == 0)
        {
            values[0] = 1;
            derivatives[0] = 0;
            return;
        }
        Span<double> lower = stackalloc double[degree + 1];
        lower[0] = 1;
        for (int d = 1; d < degree; d++)
            for (int i = d; i >= 0; i--)
                lower[i] = (i < d ? (1 - t) * lower[i] : 0) + (i > 0 ? t * lower[i - 1] : 0);
        for (int i = 0; i <= degree; i++)
        {
            values[i] = (i < degree ? (1 - t) * lower[i] : 0) + (i > 0 ? t * lower[i - 1] : 0);
            derivatives[i] = degree * ((i > 0 ? lower[i - 1] : 0) - (i < degree ? lower[i] : 0));
        }
    }

    /// <summary>
    /// A rational Bézier patch of the surface, in homogeneous form, over [U0, U1] × [V0, V1] of the face's parameters (after
    /// any exchange of u and v the proof made). <see cref="TipLow"/> (<see cref="TipHigh"/>) says its row v = V0 (V1) lies on
    /// a pole, every pole of the row the point <see cref="LowTip"/> (<see cref="HighTip"/>). A patch may reach both poles
    /// (a lemon in one span of v): each row keeps its own point, and the patch is proved only once halved across.
    /// </summary>
    internal sealed class Piece
    {
        public required int P { get; init; }
        public required int Q { get; init; }
        public required H[,] Poles { get; init; }
        public required double U0 { get; init; }
        public required double U1 { get; init; }
        public required double V0 { get; init; }
        public required double V1 { get; init; }
        public int DepthU { get; init; }
        public int DepthV { get; init; }
        public int Depth => DepthU + DepthV;
        public bool TipLow { get; init; }
        public bool TipHigh { get; init; }
        public V LowTip { get; init; }
        public V HighTip { get; init; }

        /// <summary>
        /// Kerf (decision 98201): ρ, the bound relative to each pole's weight on its homogeneous coordinates' distance from
        /// the exact patch's (within ρ·<see cref="Scale"/>·W of the exact x·W, and ρ·W of W), and S, bounding the exact
        /// poles' points' coordinates. A cut's pieces carry <see cref="ProofRounding.CutRelative"/> of it.
        /// </summary>
        public double Error { get; init; }
        public double Scale { get; init; }

        /// <summary>The most any pole's point, as computed (x·w / w), lies from the exact pole's, each coordinate.</summary>
        public double Reach => ProofRounding.PointError(Error, Scale, ProofRounding.MulUp(2, Scale));

        // The one tip a patch on a single pole reaches (the tip factor's and the directions' from it; a patch reaching both
        // poles is never proved or parted by them, see Directions and FromTip)
        public V Tip => TipHigh && !TipLow ? HighTip : LowTip;

        /// <summary>The leaf's cones of S_u and S_v, once proved (<see cref="Proved"/>); null where not.</summary>
        public Cone? ConeU { get; private set; }
        public Cone? ConeV { get; private set; }

        private (V Min, V Max)? _box;
        private (Piece Low, Piece High)? _halves;
        private (Piece Low, Piece High)? _bent;

        // The box of the poles: the patch's points are weighted means of them, with positive weights
        public (V Min, V Max) Box()
        {
            if (_box is { } made)
                return made;
            double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue;
            double x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
            foreach (var h in Poles)
            {
                var p = h.Point;
                (x0, y0, z0) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z));
                (x1, y1, z1) = (Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
            }
            var box = (new V(x0, y0, z0), new V(x1, y1, z1));
            _box = box;
            return box;
        }

        public double Diagonal() { var (a, b) = Box(); return (b - a).Length; }

        /// <summary>The patch halved across its longer side (the larger first derivative at its middle), made once.</summary>
        public (Piece Low, Piece High) Halves()
        {
            if (_halves is { } made)
                return made;
            var (_, su, sv) = Evaluate(0.5, 0.5);
            var halves = Split(su.Length >= sv.Length, 0.5);
            _halves = halves;
            return halves;
        }

        /// <summary>
        /// The patch halved across the way its poles bend more (the largest second difference of its poles' points each
        /// way), or across its longer side where they bend alike; made once.
        /// </summary>
        public (Piece Low, Piece High) Bent()
        {
            if (_bent is { } made)
                return made;
            double bendU = 0, bendV = 0;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                {
                    var p = Poles[i, j].Point;
                    if (i > 0 && i < P)
                        bendU = Math.Max(bendU, (Poles[i - 1, j].Point - 2 * p + Poles[i + 1, j].Point).Length);
                    if (j > 0 && j < Q)
                        bendV = Math.Max(bendV, (Poles[i, j - 1].Point - 2 * p + Poles[i, j + 1].Point).Length);
                }
            var halves = bendU > 2 * bendV ? Split(true, 0.5) : bendV > 2 * bendU ? Split(false, 0.5) : Halves();
            _bent = halves;
            return halves;
        }

        /// <summary>The patch split at t of its own [0, 1] along u or v, by de Casteljau; a tip's row snapped back to the tip.</summary>
        public (Piece Low, Piece High) Split(bool inU, double t)
        {
            var (low, high) = (new H[P + 1, Q + 1], new H[P + 1, Q + 1]);
            var degree = inU ? P : Q;
            var line = new H[degree + 1];
            for (int r = 0; r <= (inU ? Q : P); r++)
            {
                for (int i = 0; i <= degree; i++)
                    line[i] = inU ? Poles[i, r] : Poles[r, i];
                if (inU)
                    (low[0, r], high[degree, r]) = (line[0], line[degree]);
                else
                    (low[r, 0], high[r, degree]) = (line[0], line[degree]);
                for (int level = 1; level <= degree; level++)
                {
                    for (int i = 0; i <= degree - level; i++)
                        line[i] = t == 0.5 ? 0.5 * (line[i] + line[i + 1]) : (1 - t) * line[i] + t * line[i + 1];
                    if (inU)
                        (low[level, r], high[degree - level, r]) = (line[0], line[degree - level]);
                    else
                        (low[r, level], high[r, degree - level]) = (line[0], line[degree - level]);
                }
            }
            var (um, vm) = (t == 0.5 ? (U0 + U1) / 2 : U0 + t * (U1 - U0), t == 0.5 ? (V0 + V1) / 2 : V0 + t * (V1 - V0));
            // Kerf (decision 98201): de Casteljau's levels, positive combinations (ProofRounding.CutRelative), and a tip's
            // row recomputed as w·T (its weight's bound and the product's ulp: 4u more)
            var error = ProofRounding.AddUp(ProofRounding.CutRelative(Error, degree), 4 * ProofRounding.U);
            Piece a, b;
            if (inU)
            {
                a = new Piece { P = P, Q = Q, Poles = low, U0 = U0, U1 = um, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV, TipLow = TipLow, TipHigh = TipHigh, LowTip = LowTip, HighTip = HighTip, Error = error, Scale = Scale };
                b = new Piece { P = P, Q = Q, Poles = high, U0 = um, U1 = U1, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV, TipLow = TipLow, TipHigh = TipHigh, LowTip = LowTip, HighTip = HighTip, Error = error, Scale = Scale };
            }
            else
            {
                // Halved across, only the half that keeps a tip's row reaches the tip
                a = new Piece { P = P, Q = Q, Poles = low, U0 = U0, U1 = U1, V0 = V0, V1 = vm, DepthU = DepthU, DepthV = DepthV + 1, TipLow = TipLow, LowTip = LowTip, Error = error, Scale = Scale };
                b = new Piece { P = P, Q = Q, Poles = high, U0 = U0, U1 = U1, V0 = vm, V1 = V1, DepthU = DepthU, DepthV = DepthV + 1, TipHigh = TipHigh, HighTip = HighTip, Error = error, Scale = Scale };
            }
            a.SnapTips();
            b.SnapTips();
            return (a, b);
        }

        // Each tip's row its own tip to the bit, keeping its weights: de Casteljau's means of w·T round by an ulp or so, and the
        // tip's factor takes the row as exactly T (a change to the surface of that rounding, far under any tolerance)
        private void SnapTips()
        {
            for (int i = 0; i <= P; i++)
            {
                if (TipLow)
                    Poles[i, 0] = H.Of(LowTip, Poles[i, 0].W);
                if (TipHigh)
                    Poles[i, Q] = H.Of(HighTip, Poles[i, Q].W);
            }
        }

        /// <summary>
        /// The patch cut to [u0, u1] × [v0, v1] (in its own parameters, within them) by de Casteljau; a cut thinner than a
        /// millionth of the patch is widened to that within it, so its poles are never differences of rounding alone (a
        /// larger piece's cones hold a smaller one's). Kerf (decision 98201): the range first widened by
        /// <paramref name="slackU"/> and <paramref name="slackV"/> each way (within the patch), the most the labels of the
        /// pieces' ranges may lie from their exact ranges, so the part cut holds the whole of the rectangle's.
        /// </summary>
        public Piece Cut(double u0, double u1, double v0, double v1, double slackU, double slackV)
        {
            (u0, u1) = Widened(u0 - slackU, u1 + slackU, U0, U1);
            (v0, v1) = Widened(v0 - slackV, v1 + slackV, V0, V1);
            var piece = this;
            if (u1 < piece.U1)
                piece = piece.Split(true, (u1 - piece.U0) / (piece.U1 - piece.U0)).Low;
            if (u0 > piece.U0)
                piece = piece.Split(true, (u0 - piece.U0) / (piece.U1 - piece.U0)).High;
            if (v1 < piece.V1)
                piece = piece.Split(false, (v1 - piece.V0) / (piece.V1 - piece.V0)).Low;
            if (v0 > piece.V0)
                piece = piece.Split(false, (v0 - piece.V0) / (piece.V1 - piece.V0)).High;
            return piece;

            static (double, double) Widened(double from, double to, double low, double high)
            {
                from = Math.Max(from, low);
                to = Math.Min(to, high);
                var least = 1e-6 * (high - low);
                if (to - from >= least)
                    return (from, to);
                var middle = Math.Clamp((from + to) / 2, low + least / 2, high - least / 2);
                return (middle - least / 2, middle + least / 2);
            }
        }

        /// <summary>The point and first derivatives at (s, t) of the patch's own [0, 1]².</summary>
        public (V S, V Su, V Sv) Evaluate(double s, double t)
        {
            Span<double> bu = stackalloc double[P + 1], du = stackalloc double[P + 1];
            Span<double> bv = stackalloc double[Q + 1], dv = stackalloc double[Q + 1];
            Bernstein(P, s, bu, du);
            Bernstein(Q, t, bv, dv);
            H h = default, hu = default, hv = default;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                {
                    var pole = Poles[i, j];
                    h += (bu[i] * bv[j]) * pole;
                    hu += (du[i] * bv[j]) * pole;
                    hv += (bu[i] * dv[j]) * pole;
                }
            var point = h.Point;
            V Of(H d) => new V(d.X - point.X * d.W, d.Y - point.Y * d.W, d.Z - point.Z * d.W) / h.W;
            return (point, Of(hu), Of(hv));
        }

        /// <summary>
        /// As <see cref="Evaluate"/>, but at a tip S_u with the tip's factor taken out, (Hh_u·w − Hh·w_u)/w², which has S_u's
        /// direction off the tip and its limit on it.
        /// </summary>
        public (V S, V Su, V Sv) Sampled(double s, double t)
        {
            var made = Evaluate(s, t);
            if (TipLow == TipHigh)
                return made;
            var hh = Factored();
            Span<double> bu = stackalloc double[P + 1], du = stackalloc double[P + 1];
            Span<double> bv = stackalloc double[Q + 1], dv = stackalloc double[Q + 1];
            Span<double> bh = stackalloc double[Q], dh = stackalloc double[Q];
            Bernstein(P, s, bu, du);
            Bernstein(Q, t, bv, dv);
            Bernstein(Q - 1, t, bh, dh);
            double w = 0, wu = 0;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                    (w, wu) = (w + bu[i] * bv[j] * Poles[i, j].W, wu + du[i] * bv[j] * Poles[i, j].W);
            var (g, gu) = (new V(0, 0, 0), new V(0, 0, 0));
            for (int i = 0; i <= P; i++)
                for (int j = 0; j < Q; j++)
                    (g, gu) = (g + (bu[i] * bh[j]) * hh[i * Q + j], gu + (du[i] * bh[j]) * hh[i * Q + j]);
            return (made.S, (w * gu - wu * g) / (w * w), made.Sv);
        }

        /// <summary>
        /// Proves the patch's normal never vanishes and the patch one-to-one (decision 93001): S_u's and S_v's cones (from
        /// <see cref="Directions"/>) are each narrower than a right angle and <see cref="Transverse"/>. Keeps them.
        /// </summary>
        public bool Proved()
        {
            var (along, across) = (new List<(V, double)>(), new List<(V, double)>());
            if (!Directions(true, along) || !Directions(false, across))
                return false;
            if (Spanned(along) is not { } cu || Spanned(across) is not { } cv || !Transverse(cu, cv))
                return false;
            (ConeU, ConeV) = (cu, cv);
            return true;
        }

        private bool Rational()
        {
            var w = Poles[0, 0].W;
            foreach (var h in Poles)
                if (h.W != w)
                    return true;
            return false;
        }

        // The largest homogeneous pole, the heaviest weight and the largest homogeneous coordinate; false where a weight
        // isn't positive and finite
        private bool Sizes(out double size, out double heaviest, out double coordinate)
        {
            (size, heaviest, coordinate) = (0, 0, 0);
            foreach (var h in Poles)
            {
                if (!(h.W > 0) || !double.IsFinite(h.W) || !double.IsFinite(h.X) || !double.IsFinite(h.Y) || !double.IsFinite(h.Z))
                    return false;
                (size, heaviest) = (Math.Max(size, h.Spatial.Length), Math.Max(heaviest, h.W));
                coordinate = Math.Max(coordinate, Math.Max(Math.Abs(h.X), Math.Max(Math.Abs(h.Y), Math.Abs(h.Z))));
            }
            return true;
        }

        // The largest coordinate of computed vectors and the largest size of computed scalars
        private static (double Vectors, double Scalars) Largest(ReadOnlySpan<V> vectors, ReadOnlySpan<double> scalars)
        {
            double a = 0, b = 0;
            foreach (var x in vectors)
                a = Math.Max(a, Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z))));
            foreach (var x in scalars)
                b = Math.Max(b, Math.Abs(x));
            return (a, b);
        }

        // Kerf (decision 98201): the poles' absolute bounds, each coordinate: weights within E_W = ρ·W̃ / (1 − ρ) (W ≤ W̃ /
        // (1 − ρ) of the heaviest computed weight W̃), homogeneous coordinates within E_X = S·E_W. Infinite where ρ isn't
        // below a half
        private (double Weight, double Coordinate) Bounds(double heaviest)
        {
            if (!(Error < 0.5) || !double.IsFinite(Scale))
                return (double.PositiveInfinity, double.PositiveInfinity);
            var weight = ProofRounding.DivUp(ProofRounding.MulUp(Error, heaviest), ProofRounding.Down(1 - Error));
            return (weight, ProofRounding.MulUp(Scale, weight));
        }

        // Kerf (decision 98201): the largest coordinate of the tip numerator's Hh (computed) and its bound against the exact
        // Hh = f·(X − W·T), each coordinate: f ≤ Q times the data's E_X + E_W·|T| and the rounding of W·T, the difference,
        // the factor f (a quotient) and the product, γ_5 of |X̃| + W̃·|T|, all times 1 + γ_2
        private (double Largest, double Error) FactoredBounds(V[] hh, double heaviest, double coordinate)
        {
            var (ew, ex) = Bounds(heaviest);
            var tip = Math.Max(Math.Abs(Tip.X), Math.Max(Math.Abs(Tip.Y), Math.Abs(Tip.Z)));
            double largest = 0;
            foreach (var x in hh)
                largest = Math.Max(largest, Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z))));
            var data = ProofRounding.AddUp(ex, ProofRounding.MulUp(ew, tip));
            var rounding = ProofRounding.MulUp(ProofRounding.Gamma(5), ProofRounding.AddUp(coordinate, ProofRounding.MulUp(heaviest, tip)));
            var error = ProofRounding.MulUp(ProofRounding.MulUp(Q, ProofRounding.AddUp(data, rounding)), 1 + ProofRounding.Gamma(2));
            return (largest, error);
        }

        /// <summary>
        /// The unit directions of the control vectors of S_u's (or S_v's) numerator over the patch (A_d·w − A·w_d; the
        /// poles' differences where the weights are all one value; at a tip's row, for S_u, the tip numerator
        /// Hh_u·w − Hh·w_u), each with the angle its rounding may turn it through, added to <paramref name="into"/>; false
        /// where a weight isn't positive, the patch reaches two tips, or any vector is too short for its direction to be
        /// known (so none vanishes, and their positive combinations don't either).
        /// </summary>
        public bool Directions(bool inU, List<(V Unit, double Slack)> into)
        {
            if (!ControlVectors(inU, out var vectors, out var error, out var fixedError, out var perLength))
                return false;
            foreach (var x in vectors)
            {
                var length = x.Length;
                if (!double.IsFinite(length))
                    return false;
                var bound = Math.Max(error, ProofRounding.AddUp(fixedError, ProofRounding.MulUp(perLength, length)));
                // Too short to point anywhere for sure: a direction known to within a sixth of a right angle at least
                var slack = Slack(bound, length);
                if (!(slack >= 0))
                    return false;
                into.Add((x / length, slack));
            }
            return true;
        }

        /// <summary>
        /// The control vectors <see cref="Directions"/> reads, with 0.12.1's allowance (<paramref name="floor"/>) and the
        /// rigorous bound on each one's distance from the exact numerator's control vector (decision 98201):
        /// <paramref name="fixedError"/> + <paramref name="perLength"/> × its length (the latter including the unit
        /// vector's own division). False where the patch can't be read.
        /// </summary>
        internal bool ControlVectors(bool inU, out V[] vectors, out double floor, out double fixedError, out double perLength)
        {
            (vectors, floor, fixedError, perLength) = ([], 0, double.PositiveInfinity, 0);
            if (!Sizes(out var size, out var heaviest, out var coordinate))
                return false;
            if (TipLow && TipHigh)
                return false;
            // 0.12.1's allowance, kept as a floor (decision 98201): the rounding of the knot insertion and of the cuts' de
            // Casteljau steps, the differences and the numerator's sums, each a few ulps of the largest pole for each level
            // of the degrees, "bounded a thousand times over"
            var reach = P + Q + 1;
            double error;
            // Kerf (decision 98201): the rigorous bound on each control vector's distance from the exact numerator's, as
            // `fixedError` + `perLength` × its length (the latter the rounding that scales with the vector itself, and the
            // unit vector's own division, 2u)
            var (ew, ex) = Bounds(heaviest);
            perLength = 2 * ProofRounding.U;
            var degree = inU ? P : Q;
            if (inU && (TipLow || TipHigh))
            {
                vectors = new V[2 * P * 2 * Q];
                var hh = Factored();
                TipNumerator(hh, vectors);
                // Hh is at most Q times the poles' differences from the tip, twice the size
                error = 1e-13 * reach * 8 * P * Q * heaviest * (size + heaviest * Tip.Length);
                // Hh_u·w − Hh·w_u: d = P·(Hh' − Hh) within 2P·E_Hh and its rounding, w_u = P·(w' − w) within 2P·E_W and its
                var (hhMax, hhErr) = FactoredBounds(hh, heaviest, coordinate);
                var dMax = ProofRounding.MulUp(ProofRounding.MulUp(2 * P, hhMax), 1 + ProofRounding.Gamma(2));
                var wuMax = ProofRounding.MulUp(ProofRounding.MulUp(2 * P, heaviest), 1 + ProofRounding.Gamma(2));
                var dErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * P, hhErr), ProofRounding.MulUp(ProofRounding.Gamma(2), dMax));
                var wuErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * P, ew), ProofRounding.MulUp(ProofRounding.Gamma(2), wuMax));
                fixedError = ProofRounding.MulUp(Root3, ProductError(heaviest, ew, dMax, dErr, wuMax, wuErr, hhMax, hhErr, 2 * (P + 1) * (Q + 1)));
            }
            else if (Rational())
            {
                var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
                var (spatial, weight) = (new V[m * n], new double[m * n]);
                Difference(inU, spatial, weight);
                vectors = new V[(inU ? 2 * P : 2 * P + 1) * (inU ? 2 * Q + 1 : 2 * Q)];
                Numerator(spatial, weight, inU ? P - 1 : P, inU ? Q : Q - 1, vectors);
                error = 1e-13 * reach * 4 * (inU ? P : Q) * heaviest * size;
                // A_d·w − A·w_d: A_d = degree·(X' − X) within 2·degree·E_X and the difference's and product's γ_2, w_d alike
                // (the differences' largest as computed: a small piece's are far under its poles' size; their rounding γ_3 of them)
                var (adMax, wdMax) = Largest(spatial, weight);
                var adErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ex), ProofRounding.MulUp(ProofRounding.Gamma(3), adMax));
                var wdErr = ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ew), ProofRounding.MulUp(ProofRounding.Gamma(3), wdMax));
                fixedError = ProofRounding.MulUp(Root3, ProductError(heaviest, ew, adMax, adErr, wdMax, wdErr, coordinate, ex, (P + 1) * (Q + 1)));
            }
            else
            {
                var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
                var weight = new double[m * n];
                vectors = new V[m * n];
                Difference(inU, vectors, weight);
                error = 1e-13 * reach * (inU ? P : Q) * size;
                // The weights as computed are one value, the exact ones within E_W of it: the numerator over w is
                // Σ b·(a_i − w_d,i·p(s, t)), a positive combination of vectors each within |w_d,i|·S of the exact a_i
                // (|w_d,i| ≤ 2·degree·E_W, the points within S), a_i = degree·(X' − X) within 2·degree·E_X of the computed
                // and its difference's and product's γ_2 (γ_3 of the computed vector's coordinates)
                fixedError = ProofRounding.MulUp(Root3, ProofRounding.AddUp(ProofRounding.MulUp(2 * degree, ex),
                    ProofRounding.MulUp(ProofRounding.MulUp(2 * degree, ew), Scale)));
                perLength = ProofRounding.AddUp(perLength, ProofRounding.MulUp(Root3, ProofRounding.Gamma(3)));
            }
            floor = error;
            return double.IsFinite(fixedError);
        }

        /// <summary>
        /// The directions from the tip of every point of a patch that reaches it: Hh's control vectors (S − T = v·Hh/w, or
        /// (1 − v)·Hh/w), each with its rounding's angle; false where any is too short to point anywhere for sure.
        /// </summary>
        public bool FromTip(List<(V Unit, double Slack)> into)
        {
            if (!Sizes(out var size, out var heaviest, out var coordinate) || TipLow == TipHigh)
                return false;
            // 0.12.1's allowance kept as a floor; Kerf (decision 98201): Hh's rigorous bound (FactoredBounds), and the unit's
            var error = 1e-13 * (P + Q + 1) * 4 * Q * heaviest * (size + heaviest * Tip.Length);
            var (hh, fixedError) = FactoredVectors();
            if (!double.IsFinite(fixedError))
                return false;
            foreach (var x in hh)
            {
                var length = x.Length;
                if (!double.IsFinite(length))
                    return false;
                var slack = Slack(Math.Max(error, ProofRounding.AddUp(fixedError, ProofRounding.MulUp(2 * ProofRounding.U, length))), length);
                if (!(slack >= 0))
                    return false;
                into.Add((x / length, slack));
            }
            return true;
        }

        /// <summary>
        /// Hh's control vectors, from a patch on one tip, and the rigorous bound on each one's distance from the exact
        /// (decision 98201; <see cref="FactoredBounds"/>, √3 times its coordinates'); infinite where the patch can't be read.
        /// </summary>
        internal (V[] Vectors, double Error) FactoredVectors()
        {
            if (!Sizes(out _, out var heaviest, out var coordinate) || TipLow == TipHigh)
                return ([], double.PositiveInfinity);
            var hh = Factored();
            return (hh, ProofRounding.MulUp(Root3, FactoredBounds(hh, heaviest, coordinate).Error));
        }

        // A_u's or A_v's control vectors (the poles' differences, times the degree) and w_u's or w_v's, row by row
        private void Difference(bool inU, Span<V> spatial, Span<double> weight)
        {
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var scale = inU ? P : Q;
            for (int i = 0; i < m; i++)
                for (int j = 0; j < n; j++)
                {
                    var d = inU ? Poles[i + 1, j] - Poles[i, j] : Poles[i, j + 1] - Poles[i, j];
                    spatial[i * n + j] = scale * d.Spatial;
                    weight[i * n + j] = scale * d.W;
                }
        }

        // A_d·w − A·w_d as a Bézier patch: each product's control points by the product rule for Bernstein bases
        private void Numerator(ReadOnlySpan<V> ad, ReadOnlySpan<double> wd, int dp, int dq, Span<V> result)
        {
            var (degreeU, degreeV) = (dp + P, dq + Q);
            result.Clear();
            for (int i1 = 0; i1 <= dp; i1++)
                for (int j1 = 0; j1 <= dq; j1++)
                    for (int i2 = 0; i2 <= P; i2++)
                    {
                        var across = Binomials.Of(dp, i1) * Binomials.Of(P, i2) / Binomials.Of(degreeU, i1 + i2);
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = across * Binomials.Of(dq, j1) * Binomials.Of(Q, j2) / Binomials.Of(degreeV, j1 + j2);
                            var h = Poles[i2, j2];
                            var at = i1 * (dq + 1) + j1;
                            result[(i1 + i2) * (degreeV + 1) + j1 + j2] += scale * (h.W * ad[at] - wd[at] * h.Spatial);
                        }
                    }
        }

        // Hh's control vectors, (P + 1) by Q, row by row: A − wT = (1 − v)·Hh at a tip on the row v = 1, v·Hh on v = 0
        private V[] Factored()
        {
            var hh = new V[(P + 1) * Q];
            for (int i = 0; i <= P; i++)
                for (int j = 0; j < Q; j++)
                {
                    var (jj, f) = TipHigh ? (j, (double)Q / (Q - j)) : (j + 1, (double)Q / (j + 1));
                    var h = Poles[i, jj];
                    hh[i * Q + j] = f * (h.Spatial - h.W * Tip);
                }
            return hh;
        }

        // Hh_u·w − Hh·w_u as a Bézier patch of degree (2P − 1, 2Q − 1), 2P by 2Q control vectors
        private void TipNumerator(V[] hh, Span<V> result)
        {
            var (du, dv) = (2 * P - 1, 2 * Q - 1);
            result.Clear();
            for (int i1 = 0; i1 < P; i1++)
                for (int j1 = 0; j1 < Q; j1++)
                {
                    var d = P * (hh[(i1 + 1) * Q + j1] - hh[i1 * Q + j1]);
                    for (int i2 = 0; i2 <= P; i2++)
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = Binomials.Of(P - 1, i1) * Binomials.Of(P, i2) / Binomials.Of(du, i1 + i2)
                                        * Binomials.Of(Q - 1, j1) * Binomials.Of(Q, j2) / Binomials.Of(dv, j1 + j2);
                            result[(i1 + i2) * (dv + 1) + j1 + j2] += scale * Poles[i2, j2].W * d;
                        }
                }
            for (int i1 = 0; i1 <= P; i1++)
                for (int j1 = 0; j1 < Q; j1++)
                    for (int i2 = 0; i2 < P; i2++)
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = Binomials.Of(P, i1) * Binomials.Of(P - 1, i2) / Binomials.Of(du, i1 + i2)
                                        * Binomials.Of(Q - 1, j1) * Binomials.Of(Q, j2) / Binomials.Of(dv, j1 + j2);
                            var wu = P * (Poles[i2 + 1, j2].W - Poles[i2, j2].W);
                            result[(i1 + i2) * (dv + 1) + j1 + j2] -= scale * wu * hh[i1 * Q + j1];
                        }
        }

        /// <summary>
        /// A vanishing normal seen in the patch at a point <paramref name="inside"/> the face (<c>Vanishes</c>, with its
        /// parameters: a pinch, a fold, or a crease where a derivative stalls, told apart by the caller), or its normal
        /// turning over between its corners and middle, or vanishing on the face's boundary (<c>Vanishes</c> false: perhaps
        /// a fold, perhaps a bend too sharp to tell from one, or a corner where two sides meet tangent, which a valid face
        /// may have). The normal vanishes where S_u and S_v are parallel to a billionth of a radian at the sample, or either
        /// is a billionth of its largest over the samples: each measured at its own sample, as a rational patch's speed may
        /// vary by millions across it.
        /// </summary>
        public (V At, double U, double V, bool Vanishes)? Folds(Func<double, double, bool> inside)
        {
            ReadOnlySpan<(double, double)> at = [(0.5, 0.5), (0, 0), (1, 0), (0, 1), (1, 1), (0.5, 0), (0.5, 1), (0, 0.5), (1, 0.5)];
            Span<V> normals = stackalloc V[at.Length];
            Span<V> points = stackalloc V[at.Length];
            Span<double> speedU = stackalloc double[at.Length], speedV = stackalloc double[at.Length];
            double fastestU = 0, fastestV = 0;
            for (int i = 0; i < at.Length; i++)
            {
                var (s, su, sv) = Sampled(at[i].Item1, at[i].Item2);
                (points[i], normals[i], speedU[i], speedV[i]) = (s, su.Cross(sv), su.Length, sv.Length);
                (fastestU, fastestV) = (Math.Max(fastestU, speedU[i]), Math.Max(fastestV, speedV[i]));
            }
            (V At, double U, double V, bool Vanishes)? edge = null;
            for (int i = 0; i < at.Length; i++)
                if (!(normals[i].Length > 1e-9 * speedU[i] * speedV[i]) || !(speedU[i] > 1e-9 * fastestU) || !(speedV[i] > 1e-9 * fastestV))
                {
                    var (u, v) = (U0 + at[i].Item1 * (U1 - U0), V0 + at[i].Item2 * (V1 - V0));
                    if (inside(u, v))
                        return (points[i], u, v, true);
                    edge ??= (points[i], u, v, false);
                }
            if (edge is not null)
                return edge;
            for (int i = 0; i < at.Length; i++)
                for (int j = i + 1; j < at.Length; j++)
                    if (normals[i].Dot(normals[j]) < 0)
                    {
                        var (s, t) = ((at[i].Item1 + at[j].Item1) / 2, (at[i].Item2 + at[j].Item2) / 2);
                        return (Evaluate(s, t).S, U0 + s * (U1 - U0), V0 + t * (V1 - V0), false);
                    }
            return null;
        }
    }
}
