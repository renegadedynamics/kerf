using System.Collections.Immutable;

namespace Kerf.Modeling;

// A Curvature end's proof on B-spline and Bézier faces, trimmed or not (decision 3208). The face's foot path along a
// piece is fitted (its feet at the piece's Chebyshev–Lobatto points, interpolated in the piece's parameter): any path P
// will do, as the face's form is a function of the foot alone. Where Φ(P(λ)) is within δ of the loft's point S(λ), the
// true foot lies within e of P(λ) in the face's parameters wherever σ_min·e > 2δ over the box P ± e (σ_min the least
// stretch over a convex set of matrices holding the face's Jacobian across the box, which holds the chord's mean
// Jacobian too, so that the surface's turning is counted; decision 3216); where that box is one cell's, the foot lies
// within |g(P)|/(σ_min² − d·M) of P too, g = Jᵀ(Φ − S)
// (near 0 at the fitted feet however far the section lies off the face), d and M the most |Φ − S| and second
// derivatives over the box. The face's patch, composed exactly over the narrower box in Taylor-model arithmetic, holds
// its form at the true foot. A piece
// whose feet range over more than one cell of the patches (across a knot line, or a closed face's seam) is bounded
// against each cell's polynomial over the whole box and the largest taken: at each point the true foot is in one of
// them. Pieces are first cut where the feet cross knot lines (by bisection), so that is rare and narrow.
internal static partial class ControlledLoft
{
    // How many cells of a face's patches one piece's feet may range over before it is halved instead
    private const int MostProofCells = 4;

    // How many points of a span are footed to find where it crosses a face's knot lines
    private const int ProofCrossingPoints = 33;

    // How many times a foot's box is widened again from the least stretch of the cells it met (PatchBounded)
    private const int MostFootWidenings = 3;

    // Why a piece is unresolved where its foot's box can't be closed (3208's existence box; the known class of decision
    // 3219); loft-not-proved's message adds what the user can do where the first unresolved piece is this one
    internal const string FootUnplaced = "the face's foot can't be placed closely enough across it";

    /// <summary>
    /// A face's B-spline or Bézier patches as the proof reads them: homogeneous poles, flat knots, and whether each
    /// direction wraps (a periodic surface, read as its non-periodic copy, or a closed one: its seam is a knot line
    /// crossed into the first cell again, the period on).
    /// </summary>
    private sealed class PatchFace
    {
        public required LoftBasis UBasis { get; init; }
        public required LoftBasis VBasis { get; init; }
        public required H4[,] Poles { get; init; }
        // The homogeneous poles in the proof's frame as double-doubles: w·(x − origin) with the difference exact and the
        // product within 4u² of it (decision 3208), the weight exact
        public required (Dd X, Dd Y, Dd Z, double W)[,] Exact { get; init; }
        // Whether any weight differs from 1: where none does, the weight is 1 everywhere and nothing is divided by it
        public required bool Rational { get; init; }
        public required bool WrapU { get; init; }
        public required bool WrapV { get; init; }
        // The poles' largest coordinate and weight (for the rounding of what is made from them)
        public required double Most { get; init; }
        public required double MostWeight { get; init; }

        public int P => UBasis.Degree;
        public int Q => VBasis.Degree;
        public double U0 => UBasis.Knots[P];
        public double U1 => UBasis.Knots[UBasis.PoleCount];
        public double V0 => VBasis.Knots[Q];
        public double V1 => VBasis.Knots[VBasis.PoleCount];

        private List<(Vector3D Lo, Vector3D Hi)>? _cellBoxes;

        // The subdivided Clear's work that doesn't depend on the box it clears (decision 3220): each cell's parameter
        // box (its depth 0, in the order it pushes them) and the surface's coordinate ranges over each parameter box it
        // has enclosed (null where the cell's model couldn't be formed), so each is formed once per face, not per piece
        private (double S0, double S1, double T0, double T1)[]? _cells;
        private Dictionary<(double S0, double S1, double T0, double T1), ((double Lo, double Hi) X, (double Lo, double Hi) Y, (double Lo, double Hi) Z)?>? _ranges;

        /// <summary>Each cell's parameter box, in the order the subdivided Clear pushes them.</summary>
        public (double S0, double S1, double T0, double T1)[] CellBoxes()
        {
            if (_cells is null)
            {
                var cells = new List<(double, double, double, double)>();
                var (us, _) = LoftBasis.DistinctKnots(UBasis.Knots);
                var (vs, _) = LoftBasis.DistinctKnots(VBasis.Knots);
                for (int i = 0; i + 1 < us.Length; i++)
                    for (int j = 0; j + 1 < vs.Length; j++)
                        if (us[i] >= U0 && us[i + 1] <= U1 && vs[j] >= V0 && vs[j + 1] <= V1)
                            cells.Add((us[i], us[i + 1], vs[j], vs[j + 1]));
                _cells = [.. cells];
            }
            return _cells;
        }

        /// <summary>The surface's coordinate ranges over a parameter box, formed by <paramref name="form"/> once.</summary>
        public ((double Lo, double Hi) X, (double Lo, double Hi) Y, (double Lo, double Hi) Z)? RangesOver((double S0, double S1, double T0, double T1) cell, Func<PatchFace, (double S0, double S1, double T0, double T1), ((double Lo, double Hi) X, (double Lo, double Hi) Y, (double Lo, double Hi) Z)?> form)
        {
            _ranges ??= [];
            if (!_ranges.TryGetValue(cell, out var ranges))
                _ranges[cell] = ranges = form(this, cell);
            return ranges;
        }

        /// <summary>
        /// Whether a box (in the proof's frame) is further than <paramref name="holds"/> from every point of the surface:
        /// each cell lies in its poles' hull (the weights positive), so in their box, here widened by the division's
        /// rounding. The face is part of the surface, so it holds no point of such a box.
        /// </summary>
        public bool Clear((Vector3D Lo, Vector3D Hi) box, double holds)
        {
            if (_cellBoxes is null)
            {
                _cellBoxes = [];
                for (int i = P; i < UBasis.PoleCount; i++)
                {
                    if (!(UBasis.Knots[i + 1] > UBasis.Knots[i]))
                        continue;
                    for (int j = Q; j < VBasis.PoleCount; j++)
                    {
                        if (!(VBasis.Knots[j + 1] > VBasis.Knots[j]))
                            continue;
                        var (lo, hi) = (new Vector3D(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity), new Vector3D(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity));
                        var positive = true;
                        for (int a = i - P; a <= i; a++)
                            for (int c = j - Q; c <= j; c++)
                            {
                                var h = Poles[a, c];
                                positive &= h.W > 0;
                                var (x, y, z) = (h.X / h.W, h.Y / h.W, h.Z / h.W);
                                lo = new(Math.Min(lo.X, x), Math.Min(lo.Y, y), Math.Min(lo.Z, z));
                                hi = new(Math.Max(hi.X, x), Math.Max(hi.Y, y), Math.Max(hi.Z, z));
                            }
                        if (!positive)
                            (lo, hi) = (new(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity), new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity));
                        var slack = 4 * TaylorModel.Unit * Math.Max(Math.Max(Math.Abs(lo.X), Math.Abs(hi.X)), Math.Max(Math.Max(Math.Abs(lo.Y), Math.Abs(hi.Y)), Math.Max(Math.Abs(lo.Z), Math.Abs(hi.Z))));
                        _cellBoxes.Add((new(lo.X - slack, lo.Y - slack, lo.Z - slack), new(hi.X + slack, hi.Y + slack, hi.Z + slack)));
                    }
                }
            }
            foreach (var (lo, hi) in _cellBoxes)
                if (!(lo.X - holds > box.Hi.X || hi.X + holds < box.Lo.X || lo.Y - holds > box.Hi.Y || hi.Y + holds < box.Lo.Y || lo.Z - holds > box.Hi.Z || hi.Z + holds < box.Lo.Z))
                    return false;
            return true;
        }

        /// <summary>The surface's patches, in the proof's frame (its coordinates less <paramref name="origin"/>).</summary>
        public static PatchFace? Of(Surface surface, Vector3D origin)
        {
            switch (surface)
            {
                case TrimmedSurface t:
                    return Of(t.BasisSurface, origin);
                case BSplineSurface b:
                    {
                        var (wrapU, wrapV) = (b.IsUPeriodic || b.IsUClosed, b.IsVPeriodic || b.IsVClosed);
                        if (b.IsUPeriodic)
                            b = b.WithUNonPeriodic();
                        if (b.IsVPeriodic)
                            b = b.WithVNonPeriodic();
                        return Made([.. b.UKnotSequence], [.. b.VKnotSequence], b.UDegree, b.VDegree, b.ControlPoints, b.IsURational || b.IsVRational ? b.Weights : null, wrapU, wrapV, origin);
                    }
                case BezierSurface z:
                    {
                        var (p, q) = (z.UDegree, z.VDegree);
                        double[] Clamped(int d) => [.. Enumerable.Repeat(0.0, d + 1), .. Enumerable.Repeat(1.0, d + 1)];
                        return Made(Clamped(p), Clamped(q), p, q, z.ControlPoints, z.IsURational || z.IsVRational ? z.Weights : null, z.IsUClosed, z.IsVClosed, origin);
                    }
            }
            return null;
        }

        private static PatchFace? Made(double[] u, double[] v, int p, int q, Grid<Point3D> points, Grid<double>? weights, bool wrapU, bool wrapV, Vector3D origin)
        {
            var (nu, nv) = (points.RowCount, points.ColumnCount);
            if (u.Length != nu + p + 1 || v.Length != nv + q + 1)
                return null;
            var poles = new H4[nu, nv];
            var exact = new (Dd X, Dd Y, Dd Z, double W)[nu, nv];
            double most = 0, mostWeight = 0;
            var rational = false;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    var w = weights is { } wg ? wg[i, j] : 1.0;
                    rational |= w != 1;
                    var at = points[i, j];
                    poles[i, j] = H4.Of(new Point3D(at.X - origin.X, at.Y - origin.Y, at.Z - origin.Z), w);
                    exact[i, j] = (Weighted(at.X, origin.X, w), Weighted(at.Y, origin.Y, w), Weighted(at.Z, origin.Z, w), w);
                    most = Math.Max(most, Math.Max(Math.Max(Math.Abs(poles[i, j].X), Math.Abs(poles[i, j].Y)), Math.Abs(poles[i, j].Z)));
                    mostWeight = Math.Max(mostWeight, Math.Abs(w));
                }
            return new() { UBasis = new LoftBasis(p, u), VBasis = new LoftBasis(q, v), Poles = poles, Exact = exact, Rational = rational, WrapU = wrapU, WrapV = wrapV, Most = most, MostWeight = mostWeight };
        }

        /// <summary>
        /// <see cref="Partials"/>'s derivatives to every order of the cell's polynomial (p, q) at (s, t), each a ball holding
        /// the exact value (decision 3208): the basis functions' derivatives (The NURBS Book, A2.3) and the sums over the
        /// poles, first along u for each row of poles, then along v, in double-double ball arithmetic from the exact knots,
        /// parameters and poles. Null where a ball can't be formed (a knot difference's ball holding 0).
        /// </summary>
        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
        public (DdBall X, DdBall Y, DdBall Z, DdBall W)[,]? PartialsExact(int su, int sv, double s, double t)
        {
            var (p, q) = (P, Q);
            if (BasisBalls(UBasis, su, s) is not { } nu || BasisBalls(VBasis, sv, t) is not { } nv)
                return null;
            // The poles' balls: their double-double values within 4u² of w·(x − origin) (Weighted's one rounding, the
            // product's low part, at most u·|w·lo| ≤ u²|w·x| and the sum's)
            var e = new (DdBall X, DdBall Y, DdBall Z, DdBall W)[p + 1, q + 1];
            for (int a = 0; a <= p; a++)
                for (int j = 0; j <= q; j++)
                {
                    DdBall x = default, y = default, z = default, w = default;
                    for (int i = 0; i <= p; i++)
                    {
                        var n = nu[a, i];
                        var pole = Exact[su - p + i, sv - q + j];
                        x += n * Pole(pole.X, pole.W);
                        y += n * Pole(pole.Y, pole.W);
                        z += n * Pole(pole.Z, pole.W);
                        w += n * DdBall.Exact(pole.W);
                    }
                    e[a, j] = (x, y, z, w);
                }
            var d = new (DdBall X, DdBall Y, DdBall Z, DdBall W)[p + 1, q + 1];
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= q; b++)
                {
                    DdBall x = default, y = default, z = default, w = default;
                    for (int j = 0; j <= q; j++)
                    {
                        var m = nv[b, j];
                        x += m * e[a, j].X;
                        y += m * e[a, j].Y;
                        z += m * e[a, j].Z;
                        w += m * e[a, j].W;
                    }
                    d[a, b] = (x, y, z, w);
                }
            return d;
        }

        /// <summary>The cell holding parameter x in one direction: its span, and the periods taken off to reach it.</summary>
        public (int Span, double Shift) Cell(double x, bool inU)
        {
            var (basis, wrap, lo, hi) = inU ? (UBasis, WrapU, U0, U1) : (VBasis, WrapV, V0, V1);
            double shift = 0;
            if (wrap && (x < lo || x >= hi))
            {
                var period = hi - lo;
                shift = Math.Floor((x - lo) / period) * period;
                if (x - shift >= hi)
                    shift += period;
            }
            return (basis.Span(x - shift), shift);
        }

        /// <summary>A parameter kept on the face: wrapped directions as they are (the cell wraps), others clamped to it.</summary>
        public double Kept(double x, bool inU)
        {
            // Off a face's edge its surface runs on (its end cells' polynomials), a quarter of its range, so the feet of
            // points beside the face are found on it and the face shown not to hold them (PatchBounded)
            var (wrap, lo, hi) = inU ? (WrapU, U0, U1) : (WrapV, V0, V1);
            return wrap ? x : Math.Clamp(x, lo - (hi - lo) / 4, hi + (hi - lo) / 4);
        }

        public double Period(bool inU) => inU ? U1 - U0 : V1 - V0;

        /// <summary>Whether a foot lies beyond the face's edge in a direction that doesn't wrap (on its surface run on).</summary>
        public bool Beyond((double S, double T) foot) => !WrapU && (foot.S < U0 || foot.S > U1) || !WrapV && (foot.T < V0 || foot.T > V1);

        /// <summary>
        /// The homogeneous partial derivatives of one cell's polynomial at (s, t) (the cell's own polynomial, wherever
        /// (s, t) is), orders up to (du, dv), and for each Σ|N_u^(a)|·Σ|N_v^(b)|: for the feet's Newton steps (Evaluate2);
        /// the proof's models take <see cref="PartialsExact"/>.
        /// </summary>
        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
        public (H4[,] D, double[,] Size) Partials(int su, int sv, double s, double t, int du, int dv)
        {
            var nu = UBasis.Derivatives(su, s, du);
            var nv = VBasis.Derivatives(sv, t, dv);
            var (p, q) = (P, Q);
            var d = new H4[du + 1, dv + 1];
            var size = new double[du + 1, dv + 1];
            Span<double> au = stackalloc double[du + 1];
            Span<double> av = stackalloc double[dv + 1];
            for (int a = 0; a <= du; a++)
                for (int i = 0; i <= p; i++)
                    au[a] += a <= p ? Math.Abs(nu[a, i]) : 0;
            for (int b = 0; b <= dv; b++)
                for (int j = 0; j <= q; j++)
                    av[b] += b <= q ? Math.Abs(nv[b, j]) : 0;
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                {
                    var pole = Poles[su - p + i, sv - q + j];
                    for (int a = 0; a <= Math.Min(du, p); a++)
                        for (int b = 0; b <= Math.Min(dv, q); b++)
                            d[a, b] += (nu[a, i] * nv[b, j]) * pole;
                }
            for (int a = 0; a <= du; a++)
                for (int b = 0; b <= dv; b++)
                    size[a, b] = au[a] * av[b];
            return (d, size);
        }

        /// <summary>The face's point and derivatives to second order at (s, t) (The NURBS Book, eq. 4.20).</summary>
        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
        public (Vector3D S, Vector3D Su, Vector3D Sv, Vector3D Suu, Vector3D Suv, Vector3D Svv) Evaluate2(double s, double t)
        {
            var (su, shu) = Cell(s, true);
            var (sv, shv) = Cell(t, false);
            Span<H4> h = stackalloc H4[9];
            if (!Partials2(su, sv, s - shu, t - shv, h))
            {
                var (d, _) = Partials(su, sv, s - shu, t - shv, 2, 2);
                for (int a = 0; a <= 2; a++)
                    for (int b = 0; b <= 2; b++)
                        h[a * 3 + b] = d[a, b];
            }
            var w = h[0].W;
            var s0 = new Vector3D(h[0].X / w, h[0].Y / w, h[0].Z / w);
            var du = (h[3].Spatial - h[3].W * s0) / w;
            var dv = (h[1].Spatial - h[1].W * s0) / w;
            var duu = (h[6].Spatial - 2 * h[3].W * du - h[6].W * s0) / w;
            var duv = (h[4].Spatial - h[3].W * dv - h[1].W * du - h[4].W * s0) / w;
            var dvv = (h[2].Spatial - 2 * h[1].W * dv - h[2].W * s0) / w;
            return (s0, du, dv, duu, duv, dvv);
        }

        /// <summary>
        /// <see cref="Partials"/>'s derivatives to (2, 2) into <paramref name="d"/> (row a·3 + b), the same arithmetic in
        /// the same order, without allocating (each foot's Newton step); false where the degrees are too high or too low
        /// for it (the caller takes <see cref="Partials"/>).
        /// </summary>
        private bool Partials2(int su, int sv, double s, double t, Span<H4> d)
        {
            var (p, q) = (P, Q);
            if (p < 2 || q < 2 || p > 32 || q > 32)
                return false;
            Span<double> nu = stackalloc double[3 * (p + 1)];
            Span<double> nv = stackalloc double[3 * (q + 1)];
            if (!UBasis.DerivativesInto(su, s, 2, nu) || !VBasis.DerivativesInto(sv, t, 2, nv))
                return false;
            d[..9].Clear();
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                {
                    var pole = Poles[su - p + i, sv - q + j];
                    for (int a = 0; a <= 2; a++)
                        for (int b = 0; b <= 2; b++)
                            d[a * 3 + b] += (nu[a * (p + 1) + i] * nv[b * (q + 1) + j]) * pole;
                }
            return true;
        }

        /// <summary>
        /// The foot of p on the face from a start near it: Newton's method on the squared distance with its full Hessian
        /// (a Gauss–Newton step where that isn't positive), wrapped directions left unwrapped, others kept on the face.
        /// </summary>
        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
        public (double S, double T) Foot(Vector3D p, (double S, double T) start)
        {
            var (s, t) = start;
            var (ls, lt) = (1e-15 * Math.Max(1, Period(true)), 1e-15 * Math.Max(1, Period(false)));
            for (int iteration = 0; iteration < 40; iteration++)
            {
                var d = Evaluate2(s, t);
                var r = p - d.S;
                var (gs, gt) = (d.Su.Dot(r), d.Sv.Dot(r));
                var (a, b, c) = (d.Su.Dot(d.Su), d.Su.Dot(d.Sv), d.Sv.Dot(d.Sv));
                var (h11, h12, h22) = (a - d.Suu.Dot(r), b - d.Suv.Dot(r), c - d.Svv.Dot(r));
                var det = h11 * h22 - h12 * h12;
                if (!(det > 0 && h11 > 0))
                    (h11, h12, h22, det) = (a, b, c, a * c - b * b);
                if (!(det > 0))
                    break;
                var (ds, dt) = ((h22 * gs - h12 * gt) / det, (h11 * gt - h12 * gs) / det);
                var (ns, nt) = (Kept(s + ds, true), Kept(t + dt, false));
                var moved = Math.Abs(ns - s) <= ls && Math.Abs(nt - t) <= lt;
                (s, t) = (ns, nt);
                if (moved)
                    break;
            }
            return (s, t);
        }
    }

    /// <summary>
    /// Σ_ab coefficient_ab·model_ab, the coefficients' rounding (each within <paramref name="slack"/> of its exact
    /// value's terms) and the sum's own in the remainder: each coefficient of the result a sum of n_j products that
    /// aren't zero (zeros add nothing), so within γ_(n_j) of their magnitudes (Higham, the dot product's bound), |λ^j| ≤ 1.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static TaylorModel Combined(ReadOnlySpan<double> coefficients, ReadOnlySpan<TaylorModel> models, double slack)
    {
        var r = default(TaylorModel);
        double remainder = 0;
        Span<double> sizes = stackalloc double[TaylorModel.Count];
        Span<int> terms = stackalloc int[TaylorModel.Count];
        sizes.Clear();
        terms.Clear();
        for (int i = 0; i < coefficients.Length; i++)
        {
            var co = coefficients[i];
            if (co == 0)
                continue;
            ref readonly var m = ref models[i];
            for (int j = 0; j <= TaylorModel.Order; j++)
            {
                var c = m.C[j];
                if (c == 0)
                    continue;
                var v = co * c;
                r.C[j] += v;
                sizes[j] += Math.Abs(v);
                terms[j]++;
            }
            remainder += Math.Abs(co) * m.R;
        }
        double rounding = 0;
        for (int j = 0; j <= TaylorModel.Order; j++)
            if (terms[j] > 0)
                rounding += TaylorModel.Gamma(terms[j] + 1) * sizes[j];
        r.R = (remainder + rounding + slack) * (1 + 128 * TaylorModel.Unit);
        return r;
    }

    // w·(x − o): the difference exact (TwoSum), the product's high part exact (TwoProd) and its low part rounded once
    private static Dd Weighted(double x, double o, double w)
    {
        var d = Dd.TwoSum(x, -o);
        return w == 1 ? d : Dd.Mul(d, Dd.Of(w));
    }

    private static DdBall Pole(Dd v, double w) => w == 1 ? DdBall.Exact(v) : new DdBall(v, 4 * TaylorModel.Unit * TaylorModel.Unit * Math.Abs(v.Hi) * (1 + 1e-10));

    /// <summary>
    /// The basis functions' derivatives at u of one span, to its degree (The NURBS Book, A2.3, the same steps as
    /// <see cref="LoftBasis.Derivatives"/>), in double-double ball arithmetic: [k, i] holds N_i^(k)(u) exactly. The
    /// recurrence is the span's polynomials wherever u is. Null where a knot difference's ball holds 0.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static DdBall[,]? BasisBalls(LoftBasis basis, int span, double u)
    {
        int p = basis.Degree;
        var knots = basis.Knots;
        var ndu = new DdBall[p + 1, p + 1];
        var left = new DdBall[p + 1];
        var right = new DdBall[p + 1];
        ndu[0, 0] = DdBall.Exact(1);
        for (int j = 1; j <= p; j++)
        {
            left[j] = DdBall.Exact(Dd.TwoSum(u, -knots[span + 1 - j]));
            right[j] = DdBall.Exact(Dd.TwoSum(knots[span + j], -u));
            var saved = default(DdBall);
            for (int r = 0; r < j; r++)
            {
                ndu[j, r] = right[r + 1] + left[j - r];
                if (DdBall.Quotient(ndu[r, j - 1], ndu[j, r]) is not { } temp)
                    return null;
                ndu[r, j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j, j] = saved;
        }
        var ders = new DdBall[p + 1, p + 1];
        for (int j = 0; j <= p; j++)
            ders[0, j] = ndu[j, p];
        var a = new DdBall[2, p + 1];
        for (int r = 0; r <= p; r++)
        {
            int s1 = 0, s2 = 1;
            a[0, 0] = DdBall.Exact(1);
            for (int k = 1; k <= p; k++)
            {
                var d = default(DdBall);
                int rk = r - k, pk = p - k;
                if (r >= k)
                {
                    if (DdBall.Quotient(a[s1, 0], ndu[pk + 1, rk]) is not { } first)
                        return null;
                    a[s2, 0] = first;
                    d = a[s2, 0] * ndu[rk, pk];
                }
                int j1 = rk >= -1 ? 1 : -rk;
                int j2 = r - 1 <= pk ? k - 1 : p - r;
                for (int j = j1; j <= j2; j++)
                {
                    if (DdBall.Quotient(a[s1, j] - a[s1, j - 1], ndu[pk + 1, rk + j]) is not { } next)
                        return null;
                    a[s2, j] = next;
                    d += a[s2, j] * ndu[rk + j, pk];
                }
                if (r <= pk)
                {
                    if (DdBall.Quotient(-a[s1, k - 1], ndu[pk + 1, r]) is not { } last)
                        return null;
                    a[s2, k] = last;
                    d += a[s2, k] * ndu[r, pk];
                }
                ders[k, r] = d;
                (s1, s2) = (s2, s1);
            }
        }
        // p!/(p − k)!, exact in double-double (under 2^106)
        var factor = DdBall.Exact(p);
        for (int k = 1; k <= p; k++)
        {
            for (int j = 0; j <= p; j++)
                ders[k, j] = ders[k, j] * factor;
            factor = factor * DdBall.Exact(p - k);
        }
        return ders;
    }

    /// <summary>One cell's surface over the box (s₀ + Δs, t₀ + Δt): its point and derivatives to second order.</summary>
    private readonly record struct CellOnPiece(TaylorVector S, TaylorVector Ds, TaylorVector Dt, TaylorVector Dss, TaylorVector Dst, TaylorVector Dtt);

    /// <summary>
    /// One cell of a patch face composed over a box of its parameters (decision 3208): the cell's polynomial's Taylor
    /// expansion at the box's centre (exact: degree p × q), its powers of Δs and Δt formed once, each derivative a sum
    /// over them, then the rational surface's derivatives; to first order only where <paramref name="second"/> is false.
    /// Null where its weight can't be bounded.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static CellOnPiece? CellModel(PatchFace patch, (int Span, double Shift) cu, (int Span, double Shift) cv, double s0, double t0, in TaylorModel ds, in TaylorModel dt, bool second)
    {
        var (p, q) = (patch.P, patch.Q);
        var (cs, ct) = (s0 - cu.Shift, t0 - cv.Shift);
        if (patch.PartialsExact(cu.Span, cv.Span, cs, ct) is not { } d)
            return null;
        var count = (p + 1) * (q + 1);
        // Its work, charged to the loft's budget by the piece it is composed for (decision 97503)
        s_cellPoles += count * (second ? 6 : 3);
        var powers = new TaylorModel[count];
        var su = new TaylorModel[p + 1];
        var tu = new TaylorModel[q + 1];
        (su[0], tu[0]) = (TaylorModel.Constant(1), TaylorModel.Constant(1));
        for (int a = 1; a <= p; a++)
            su[a] = su[a - 1] * ds;
        for (int b = 1; b <= q; b++)
            tu[b] = tu[b - 1] * dt;
        var (sMost, tMost) = (ds.MostAbs(), dt.MostAbs());
        for (int a = 0; a <= p; a++)
            for (int b = 0; b <= q; b++)
                powers[a * (q + 1) + b] = b == 0 ? su[a] : a == 0 ? tu[b] : su[a] * tu[b];
        // 1/(a!·b!) as balls (the factorials exact in double-double), and |Δs|^a·|Δt|^b over the box
        var inverse = new DdBall[p + 1, q + 1];
        var reach = new double[p + 1, q + 1];
        {
            var facS = new DdBall[p + 1];
            var facT = new DdBall[q + 1];
            (facS[0], facT[0]) = (DdBall.Exact(1), DdBall.Exact(1));
            for (int a = 1; a <= p; a++)
                facS[a] = facS[a - 1] * DdBall.Exact(a);
            for (int b = 1; b <= q; b++)
                facT[b] = facT[b - 1] * DdBall.Exact(b);
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= q; b++)
                {
                    if (DdBall.Quotient(DdBall.Exact(1), facS[a] * facT[b]) is not { } f)
                        return null;
                    inverse[a, b] = f;
                    reach[a, b] = Math.Pow(sMost, a) * Math.Pow(tMost, b) * (1 + 64 * TaylorModel.Unit);
                }
        }
        var co = new double[4][];
        for (int c = 0; c < 4; c++)
            co[c] = new double[count];
        // Each coefficient D_(a+k)(b+l)/(a!·b!) a ball rounded to a double: its radius times |Δs^a·Δt^b| over the box is
        // how far the rounded coefficient's term can stray from the exact one's, summed into the slack (decision 3208)
        (TaylorVector Spatial, TaylorModel W) Quantity(int k, int l)
        {
            Span<double> slack = stackalloc double[4];
            for (int c = 0; c < 4; c++)
                Array.Clear(co[c]);
            for (int a = 0; a + k <= p; a++)
                for (int b = 0; b + l <= q; b++)
                {
                    var h = d[a + k, b + l];
                    var f = inverse[a, b];
                    var i = a * (q + 1) + b;
                    var (x, rx) = (h.X * f).Rounded;
                    var (y, ry) = (h.Y * f).Rounded;
                    var (z, rz) = (h.Z * f).Rounded;
                    var (w, rw) = (h.W * f).Rounded;
                    (co[0][i], co[1][i], co[2][i], co[3][i]) = (x, y, z, w);
                    slack[0] += rx * reach[a, b];
                    slack[1] += ry * reach[a, b];
                    slack[2] += rz * reach[a, b];
                    slack[3] += rw * reach[a, b];
                }
            // the slack's own sums, of at most count nonnegative terms, raised past their rounding
            var raise = 1 + TaylorModel.Gamma(count + 2);
            return (new TaylorVector(Combined(co[0], powers, slack[0] * raise), Combined(co[1], powers, slack[1] * raise), Combined(co[2], powers, slack[2] * raise)), Combined(co[3], powers, slack[3] * raise));
        }
        var (a00, w00) = Quantity(0, 0);
        var (a10, w10) = Quantity(1, 0);
        var (a01, w01) = Quantity(0, 1);
        // Not rational: the weight is 1 everywhere (each weight 1, the basis a partition of unity), so the surface and its
        // derivatives are the homogeneous ones', nothing divided
        if (!patch.Rational)
        {
            if (!second)
                return new CellOnPiece(a00, a10, a01, default, default, default);
            return new CellOnPiece(a00, a10, a01, Quantity(2, 0).Spatial, Quantity(1, 1).Spatial, Quantity(0, 2).Spatial);
        }
        if (!TaylorModel.TryPow(w00, -1, out var iw))
            return null;
        var f0 = iw * a00;
        var fs = iw * (a10 - w10 * f0);
        var ft = iw * (a01 - w01 * f0);
        if (!second)
            return new CellOnPiece(f0, fs, ft, default, default, default);
        var (a20, w20) = Quantity(2, 0);
        var (a11, w11) = Quantity(1, 1);
        var (a02, w02) = Quantity(0, 2);
        var fss = iw * (a20 - 2 * (w10 * fs) - w20 * f0);
        var fst = iw * (a11 - w10 * ft - w01 * fs - w11 * f0);
        var ftt = iw * (a02 - 2 * (w01 * ft) - w02 * f0);
        return new CellOnPiece(f0, fs, ft, fss, fst, ftt);
    }

    /// <summary>
    /// A patch cell's form in the loft's frame: II(a, b) = (α₁β₁·L + (α₁β₂ + α₂β₁)·M + α₂β₂·N)/det^(5/2), with
    /// (α₁, α₂) = adj(G)·(Φ_s·a, Φ_t·a), L = Φ_ss·N_F (N_F = Φ_s × Φ_t unnormalised) and det = |N_F|²; and its least
    /// stretch, σ_min² ≥ det/(E + G). Null where det can't be bounded below.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static (FaceOnPiece Form, double LeastStretch)? CellForm(in CellOnPiece cell, in LoftOnPiece loft)
    {
        var normal = cell.Ds.Cross(cell.Dt);
        var det = normal.Dot(normal);
        if (!TaylorModel.TryPow(det, -2.5, out var k))
            return null;
        var (e, f, g) = (cell.Ds.Dot(cell.Ds), cell.Ds.Dot(cell.Dt), cell.Dt.Dot(cell.Dt));
        var (l, m, n) = (cell.Dss.Dot(normal), cell.Dst.Dot(normal), cell.Dtt.Dot(normal));
        var (ds, dt) = (cell.Ds, cell.Dt);
        (TaylorModel, TaylorModel) In(in TaylorVector a)
        {
            var (sa, ta) = (ds.Dot(a), dt.Dot(a));
            return (g * sa - f * ta, e * ta - f * sa);
        }
        var (t1, t2) = In(loft.T);
        var (x1, x2) = In(loft.X);
        var along = k * (t1 * t1 * l + 2 * (t1 * t2 * m) + t2 * t2 * n);
        var twist = k * (t1 * x1 * l + (t1 * x2 + t2 * x1) * m + t2 * x2 * n);
        var across = k * (x1 * x1 * l + 2 * (x1 * x2 * m) + x2 * x2 * n);
        // n_F·N_L for the unit n_F
        if (!TaylorModel.TryPow(det, -0.5, out var unit))
            return null;
        return (new FaceOnPiece(along, twist, across, normal.Dot(loft.N) * unit), LeastStretch(det, e + g));
    }

    private static double LeastStretch(in TaylorModel det, in TaylorModel trace)
    {
        var (lo, _) = det.Range();
        var (_, hi) = trace.Range();
        return lo > 0 && hi > 0 ? Math.Sqrt(lo / hi) * (1 - 1e-14) : 0;
    }

    /// <summary>Each direction's cells a range of parameters [lo, hi] meets (null where more than the most).</summary>
    private static List<(int Span, double Shift)>? CellsOver(PatchFace patch, double lo, double hi, bool inU)
    {
        var cells = new List<(int Span, double Shift)>();
        var basis = inU ? patch.UBasis : patch.VBasis;
        var wrap = inU ? patch.WrapU : patch.WrapV;
        var cell = patch.Cell(lo, inU);
        for (int guard = 0; guard <= MostProofCells; guard++)
        {
            cells.Add(cell);
            var end = basis.Knots[cell.Span + 1] + cell.Shift;
            if (!(end <= hi))
                return cells;
            // The next cell by its index (not found again at the knot line, which the period's rounding can put back in
            // this cell), across a wrapped direction's seam the first again, the period on
            var (span, shift) = (cell.Span + 1, cell.Shift);
            while (span < basis.PoleCount && !(basis.Knots[span + 1] > basis.Knots[span]))
                span++;
            if (span >= basis.PoleCount)
            {
                if (!wrap)
                    return cells;
                (span, shift) = (basis.Degree, shift + patch.Period(inU));
                while (span < basis.PoleCount && !(basis.Knots[span + 1] > basis.Knots[span]))
                    span++;
            }
            cell = (span, shift);
        }
        return null;
    }

    /// <summary>The proof's start for a face's feet: the last foot found on it, else Kerf's own there, refined.</summary>
    private static (double S, double T) FootStart(PatchFace patch, Face faceShape, Point3D p, EndProof proof, FaceCache cache, double holds)
        => FootStart(patch, faceShape, p, V(p) - proof.Origin, proof, cache, holds, out _);

    /// <summary>The proof's start for a face's feet, and where the last foot found is the start, p's foot from it (found
    /// on the way, so the caller needn't seek it again: FootNear). <paramref name="q"/> is p in the proof's frame, the
    /// face's feet sought from it (the face's own projection from p).</summary>
    private static (double S, double T) FootStart(PatchFace patch, Face faceShape, Point3D p, Vector3D q, EndProof proof, FaceCache cache, double holds, out (double S, double T)? found)
    {
        // The last piece's foot where it leads to this point's, else the face's own projection (onto the face, its edge
        // the nearest where the point lies beside it)
        found = null;
        if (proof.Feet.TryGetValue(faceShape, out var last))
        {
            var foot = patch.Foot(q, last);
            var distance = (patch.Evaluate2(foot.S, foot.T).S - q).Magnitude;
            if (distance <= 10 * holds)
            {
                // A foot beyond the face's edge, on its surface run on, may be a far loop of that surface passing near the
                // point (a rational face's run-on, where its weights fall), the point's foot on the face itself nearer:
                // the face's own projection's is taken where it is nearer
                if (patch.Beyond(foot) && FaceNormal(faceShape, p, cache, holds).Uv is { } on)
                {
                    var other = patch.Foot(q, (on.U, on.V));
                    if ((patch.Evaluate2(other.S, other.T).S - q).Magnitude < distance)
                    {
                        found = other;
                        return (on.U, on.V);
                    }
                }
                found = foot;
                return last;
            }
        }
        var uv = FaceNormal(faceShape, p, cache, holds).Uv ?? ((patch.U0 + patch.U1) / 2, (patch.V0 + patch.V1) / 2);
        return (uv.U, uv.V);
    }

    /// <summary>The foot of p, its wrapped coordinates taken nearest <paramref name="near"/>.</summary>
    private static (double S, double T) FootNear(PatchFace patch, Vector3D p, (double S, double T) near) => FootNear(patch, patch.Foot(p, near), near);

    /// <summary>A foot found from <paramref name="near"/>, its wrapped coordinates taken nearest it.</summary>
    private static (double S, double T) FootNear(PatchFace patch, (double S, double T) foot, (double S, double T) near)
    {
        var (s, t) = foot;
        if (patch.WrapU)
            s -= Math.Round((s - near.S) / patch.Period(true)) * patch.Period(true);
        if (patch.WrapV)
            t -= Math.Round((t - near.T) / patch.Period(false)) * patch.Period(false);
        return (s, t);
    }

    private static Vector3D V(Point3D p) => new(p.X, p.Y, p.Z);

    /// <summary>
    /// A piece [a, b] bounded against a patch face (decision 3208): the feet fitted, the gap δ, the residual |g| and
    /// least stretch with the path exact (e = 0), then the path widened by e = 2.2δ/σ_min, checked to hold that e with its
    /// own σ_min (across cells, of their hull; decision 3216); in one cell, the box narrowed to |g|/(σ² − d·M) (<see
    /// cref="Narrower"/>); each cell the box meets bounded, the largest taken. A point (a = b) is measured at its foot.
    /// </summary>
    private static PieceOutcome PatchBounded(ProofRow row, Column column, double v, double a, double b, in LoftOnPiece loft, PatchFace patch, Face faceShape, EndProof proof, FaceCache cache, double size, double holds)
    {
        var none = new PieceOutcome(double.PositiveInfinity, default, default, "");
        var off = none with { Off = true, Why = "no face holds it" };
        // Whether the box is shown clear of the face's surface (so the face holds none of the piece): asked only where the
        // path's feet don't already show the face near it (ShownNear), as the answer is then no. Where it is yes, the feet
        // this piece found are forgotten, as if they were never sought
        var box = BoxOf(loft);
        var hadFeet = proof.Feet.TryGetValue(faceShape, out var feetBefore);
        bool? clear = null;
        bool Cleared()
        {
            if (clear is null)
            {
                clear = patch.Clear(box, holds) || Clear(patch, box, holds);
                if (clear.Value)
                {
                    if (hadFeet)
                        proof.Feet[faceShape] = feetBefore;
                    else
                        proof.Feet.Remove(faceShape);
                }
            }
            return clear.Value;
        }
        const int n = TaylorModel.Order;
        var (centre, half) = ((a + b) / 2, (b - a) / 2);
        Span<double> ss = stackalloc double[n + 1];
        // The feet found at the piece's middle and ends, before they are interpolated (FootShownNear)
        Span<double> rawS = stackalloc double[3];
        Span<double> rawT = stackalloc double[3];
        Span<double> ts = stackalloc double[n + 1];
        // The loft's points whose feet are sought, in the proof's frame from the row's poles there: far from the origin
        // the surface's own evaluation rounds at the coordinates' size (1e-11 at 1e5), and feet fitted to that noise
        // across a tiny piece swing the path off the loft by as much, the gap and so e and the bound with it (decision
        // 3215). Any path is sound (the gap is measured from it); this one is the loft's, to its rounding in the frame
        Vector3D InFrame(double u) => V(row.Basis.Evaluate(row.Rows[0], u).Point);
        var start = Evaluate(column.Grid, column.Basis, column.VBasis, half > 0 ? a : centre, v).S;
        var foot = FootStart(patch, faceShape, start, InFrame(half > 0 ? a : centre), proof, cache, holds, out var found);
        if (half > 0)
        {
            for (int i = 0; i <= n; i++)
            {
                var u = centre - half * Math.Cos(Math.PI * i / n);
                // The first point is the start's, whose foot from the start FootStart may have found already
                foot = i == 0 && found is { } f0 ? FootNear(patch, f0, foot)
                    : FootNear(patch, InFrame(i == 0 ? a : i == n ? b : u), foot);
                // Across a seam the feet run on, unwrapped (a piece's end at the seam may find its foot either side)
                if (i > 0)
                    foot = (Unwrapped(foot.S, ss[i - 1], patch.WrapU, patch.Period(true)), Unwrapped(foot.T, ts[i - 1], patch.WrapV, patch.Period(false)));
                (ss[i], ts[i]) = foot;
            }
            proof.Feet[faceShape] = (ss[n / 2], ts[n / 2]);
            (rawS[0], rawT[0], rawS[1], rawT[1], rawS[2], rawT[2]) = (ss[n / 2], ts[n / 2], ss[0], ts[0], ss[n], ts[n]);
            Interpolated(ss);
            Interpolated(ts);
        }
        else
        {
            foot = found is { } f0 ? FootNear(patch, f0, foot) : FootNear(patch, InFrame(centre), foot);
            proof.Feet[faceShape] = foot;
            (ss[0], ts[0]) = foot;
        }
        var (s0, t0) = (ss[0], ts[0]);
        ss[0] = ts[0] = 0;
        var ds = TaylorModel.Polynomial(ss[..(half > 0 ? n + 1 : 1)]);
        var dt = TaylorModel.Polynomial(ts[..(half > 0 ? n + 1 : 1)]);
        // The path exact: how far the face's point along it strays from the loft's (δ), how far it is from being a foot
        // (|g|, g = Jᵀ(Φ − S): 0 at a true foot however far the section lies off the face; decision 3216), and the
        // face's least stretch
        double gap = 0, stretch = double.PositiveInfinity, tangential = 0;
        var cells = Cells(patch, s0, t0, ds, dt);
        if (cells is null)
            return Cleared() ? off : none with { Why = "its feet range over too many of the face's patches" };
        foreach (var (cu, cv) in cells)
        {
            if (CellModel(patch, cu, cv, s0, t0, ds, dt, second: false) is not { } first)
                return Cleared() ? off : none with { Why = "the face's weight varies too much across it" };
            var miss = first.S - loft.S;
            gap = Math.Max(gap, miss.MostLength());
            var (gs, gt) = (first.Ds.Dot(miss).MostAbs(), first.Dt.Dot(miss).MostAbs());
            tangential = Math.Max(tangential, Math.Sqrt(gs * gs + gt * gt) * (1 + 4 * TaylorModel.Unit));
            var normal = first.Ds.Cross(first.Dt);
            var nn = normal.Dot(normal);
            stretch = Math.Min(stretch, LeastStretch(nn, first.Ds.Dot(first.Ds) + first.Dt.Dot(first.Dt)));
        }
        if (!ShownNear(patch, s0, t0, ds, dt, cells, gap, box, holds) && !(half > 0 && FootShownNear(row, patch, a, b, rawS, rawT, box, holds)) && Cleared())
            return off;
        if (!(gap <= holds))
        {
            return none with { Why = "the face doesn't hold all of it" };
        }
        if (!(stretch > 0))
            return none with { Why = "the face's parameters are singular across it" };
        // A point is measured at its foot; a piece over the path widened by e
        var e = half > 0 ? 2.2 * gap / stretch : 0;
        var (pathS, pathT) = (ds, dt);
        if (e > 0)
        {
            (ds, dt) = (ds.Widened(e), dt.Widened(e));
            cells = Cells(patch, s0, t0, ds, dt);
            if (cells is null)
                return none with { Why = "its feet range over too many of the face's patches" };
        }
        // Feet beyond the face's edge (on its surface run on), further than the hold from it however the surface bends there
        // (its least stretch times the parameters' margin, four times over): the face holds none of the piece. The hold is
        // the loft's (1e-6 of the section's size, a micron at least), the one by which the section's runs were matched to
        // the face's edges (decision 3279): a run's face holds the section that far past its edge, its surface run on
        // there, as the search measures it
        {
            var margin = 4 * holds / stretch;
            var ((slo, shi), (tlo, thi)) = ((s0 + ds).Range(), (t0 + dt).Range());
            if (!patch.WrapU && (shi < patch.U0 - margin || slo > patch.U1 + margin) || !patch.WrapV && (thi < patch.V0 - margin || tlo > patch.V1 + margin))
                return none with { Off = true, Why = "no face holds it" };
        }
        // Where the widened box meets a cell of smaller stretch than the path's (a closed face's tiny-arc cell beside the
        // path's), e is taken again from the least stretch of every cell the box met and the box widened from the path by
        // it, at most MostFootWidenings times: the check below is the same however e was chosen (decision 3208).
        // The check (decision 3216): Φ(X) − Φ(P) = J̄(X − P), J̄ the mean of J along the segment, so it lies in any convex
        // set holding J over the box: in one cell, the cell's model (per λ, each entry within its remainder of its
        // polynomial: a box of matrices); across cells, their hull (HullStretch). The least stretch σ bounded over that set
        // bounds J̄'s, |Φ(X) − Φ(P)| ≥ σ|X − P|, the surface's turning within the box counted; where σ·e > 2δ the nearest
        // point of the box to the loft's (its Φ within 2δ of Φ(P)) is inside the disc of radius e about P, a foot (g = 0)
        // and, as 3208 takes it, the true one
        // The forms bounded over each cell's model, the largest taken; null where a cell's normal can't be bounded
        static PieceOutcome? Bounded(CellOnPiece[] forms, in LoftOnPiece loft, double size)
        {
            var outcome = new PieceOutcome(double.PositiveInfinity, default, default, "");
            double worst = 0;
            foreach (var cell in forms)
            {
                if (CellForm(cell, loft) is not { } form)
                    return null;
                var bounded = FormsBounded(loft, form.Form, size);
                if (!(bounded.Worst <= worst))
                {
                    worst = bounded.Worst;
                    outcome = new(bounded.Worst, bounded.Twist, bounded.Across, double.IsFinite(bounded.Worst) ? "" : "the loft's normal turns from the face's across it", bounded.Value);
                }
            }
            return outcome;
        }
        for (int widening = 0; ; widening++)
        {
            var models = new CellOnPiece[cells.Count];
            double least = double.PositiveInfinity;
            for (int i = 0; i < cells.Count; i++)
            {
                var (cu, cv) = cells[i];
                if (CellModel(patch, cu, cv, s0, t0, ds, dt, second: true) is not { } cell)
                    return none with { Why = "the face's normal varies too much across it" };
                models[i] = cell;
                // The cell's stretch over the whole box (its polynomial wherever the box is), else over the part of the box
                // in the cell's own range, where its polynomial is the face's surface and a foot in the cell lies
                var normal = cell.Ds.Cross(cell.Dt);
                var stretchHere = LeastStretch(normal.Dot(normal), cell.Ds.Dot(cell.Ds) + cell.Dt.Dot(cell.Dt));
                if (e > 0 && cells.Count == 1 && !(2 * gap <= e * stretchHere))
                    stretchHere = Math.Max(stretchHere, StretchInCell(patch, cu, cv, s0, t0, ds, dt));
                least = Math.Min(least, stretchHere);
            }
            // Across cells, the hull of their models (correlated in λ), else of their parts in each cell's own range
            var firm = least;
            if (e > 0 && cells.Count > 1)
            {
                firm = HullStretch(models);
                if (!(2 * gap < e * firm))
                    firm = Math.Max(firm, HullStretchInCells(patch, cells, s0, t0, ds, dt));
            }
            if (e == 0 || 2 * gap < e * firm)
            {
                // The foot placed in the box: where the box is one cell's (its polynomial, smooth, the face's surface over
                // all of it), the foot is placed again from g, far closer where the section lies off the face (decision
                // 3216), and the forms bounded over that narrower box
                var forms = models;
                var (box0, reach) = (models[0], e);
                if (e > 0 && cells.Count == 1 && Narrower(models[0], loft, least, tangential) is { } near && near < e)
                {
                    var (ns, nt) = (pathS.Widened(near), pathT.Widened(near));
                    if (Cells(patch, s0, t0, ns, nt) is [var only] && only == cells[0] && CellModel(patch, only.U, only.V, s0, t0, ns, nt, second: true) is { } narrow)
                        (forms, box0, reach) = ([narrow], narrow, near);
                }
                var outcome = Bounded(forms, loft, size);
                // Where that leaves the piece past the tolerance (or unbounded), the foot is placed again by interval
                // Newton (Krawczyk; decision 3218) from the box it is known to lie in, else from a small box about the
                // path with the rest of the first box shown to hold no foot; the lesser bound taken (the foot lies in both)
                if (e > 0 && cells.Count == 1 && !(outcome?.Worst <= CurvatureTolerance))
                {
                    var closer = Krawczyk(patch, cells[0], s0, t0, pathS, pathT, reach, reach, box0, loft);
                    if (closer is null && reach == e)
                        closer = KrawczykInflated(patch, cells[0], s0, t0, pathS, pathT, e, loft);
                    if (closer is { } c && Bounded([c], loft, size) is { } better && (outcome is null || better.Worst < outcome.Value.Worst))
                        outcome = better;
                }
                if (outcome is not { } result)
                    return none with { Why = "the face's normal varies too much across it" };
                // The face holds the whole piece (its path within the hold); that it holds none of it isn't shown for a patch
                return result with { Holds = true };
            }
            var wider = 2.2 * gap / firm;
            if (widening >= MostFootWidenings || !(firm > 0) || !(wider > e))
                return none with { Why = FootUnplaced };
            e = wider;
            (ds, dt) = (pathS.Widened(e), pathT.Widened(e));
            cells = Cells(patch, s0, t0, ds, dt);
            if (cells is null)
                return none with { Why = "its feet range over too many of the face's patches" };
        }
    }

    /// <summary>
    /// The least stretch over the hull of several cells' first derivatives across a piece's box (decision 3216), per λ:
    /// each entry of the first cell's model widened by how far every other cell's strays from it (the difference's
    /// model's size, its remainders included), so that it holds each cell's value at each λ; the stretch over that
    /// (convex) set bounds the mean J̄ along any segment in the box, whichever cells the segment crosses.
    /// </summary>
    private static double HullStretch(CellOnPiece[] models)
    {
        static TaylorModel Hull(CellOnPiece[] models, Func<CellOnPiece, TaylorModel> entry)
        {
            var first = entry(models[0]);
            double most = 0;
            for (int i = 1; i < models.Length; i++)
                most = Math.Max(most, (entry(models[i]) - first).MostAbs());
            return first.Widened(most);
        }
        var ds = new TaylorVector(Hull(models, m => m.Ds.X), Hull(models, m => m.Ds.Y), Hull(models, m => m.Ds.Z));
        var dt = new TaylorVector(Hull(models, m => m.Dt.X), Hull(models, m => m.Dt.Y), Hull(models, m => m.Dt.Z));
        return HulledStretch(ds, dt);
    }

    /// <summary>
    /// The least stretch over a set of Jacobians [Φ_s Φ_t] enclosed entry by entry: the larger of det/(E + G) and, by
    /// Gershgorin's discs on the metric [[E, F], [F, G]], min(E, G) − |F|. Across cells whose speeds differ (a closed
    /// face's tiny arc beside a long one, the same direction at different speeds) E ranges widely and det/(E + G) reads
    /// far below the least stretch; with the columns near square to each other the discs read it closely.
    /// </summary>
    private static double HulledStretch(in TaylorVector ds, in TaylorVector dt)
    {
        var normal = ds.Cross(dt);
        var byDet = LeastStretch(normal.Dot(normal), ds.Dot(ds) + dt.Dot(dt));
        // The discs from each entry's range alone (as intervals: a Taylor model's square doesn't know it is one, and with
        // the hull's wide remainders reads below 0)
        ReadOnlySpan<TaylorModel> s = [ds.X, ds.Y, ds.Z];
        ReadOnlySpan<TaylorModel> t = [dt.X, dt.Y, dt.Z];
        double e = 0, g = 0, f = 0;
        for (int k = 0; k < 3; k++)
        {
            var (slo, shi) = s[k].Range();
            var (tlo, thi) = t[k].Range();
            static double LeastSquare(double lo, double hi) => lo > 0 ? lo * lo : hi < 0 ? hi * hi : 0;
            e += LeastSquare(slo, shi);
            g += LeastSquare(tlo, thi);
            f += Math.Max(Math.Abs(slo), Math.Abs(shi)) * Math.Max(Math.Abs(tlo), Math.Abs(thi));
        }
        var discs = Math.Min(e, g) * (1 - 8 * TaylorModel.Unit) - f * (1 + 8 * TaylorModel.Unit);
        return Math.Max(byDet, discs > 0 ? Math.Sqrt(discs) * (1 - 4 * TaylorModel.Unit) : 0);
    }

    /// <summary>
    /// As <see cref="HullStretch"/>, of each cell's polynomial over only the part of the box in its own range (<see
    /// cref="InCell"/>; a cell's run-on beyond it, which no foot reaches, left out): each entry's range over every λ
    /// hulled across the cells, a constant enclosed. 0 where a cell can't be bounded.
    /// </summary>
    private static double HullStretchInCells(PatchFace patch, List<((int Span, double Shift) U, (int Span, double Shift) V)> cells, double s0, double t0, in TaylorModel ds, in TaylorModel dt)
    {
        var lo = new double[6];
        var hi = new double[6];
        Array.Fill(lo, double.PositiveInfinity);
        Array.Fill(hi, double.NegativeInfinity);
        foreach (var (cu, cv) in cells)
        {
            var (empty, cell) = InCell(patch, cu, cv, s0, t0, ds, dt);
            if (empty)
                continue;
            if (cell is not { } c)
                return 0;
            ReadOnlySpan<TaylorModel> entries = [c.Ds.X, c.Ds.Y, c.Ds.Z, c.Dt.X, c.Dt.Y, c.Dt.Z];
            for (int k = 0; k < 6; k++)
            {
                var (l, h) = entries[k].Range();
                (lo[k], hi[k]) = (Math.Min(lo[k], l), Math.Max(hi[k], h));
            }
        }
        if (!(lo[0] <= hi[0]))
            return double.PositiveInfinity;
        static TaylorModel Enclosed(double[] lo, double[] hi, int k)
        {
            var (mid, rad) = ((lo[k] + hi[k]) / 2, (hi[k] - lo[k]) / 2);
            return TaylorModel.Constant(mid).Widened(rad + 4 * TaylorModel.Unit * Math.Max(Math.Abs(lo[k]), Math.Abs(hi[k])));
        }
        var hs = new TaylorVector(Enclosed(lo, hi, 0), Enclosed(lo, hi, 1), Enclosed(lo, hi, 2));
        var ht = new TaylorVector(Enclosed(lo, hi, 3), Enclosed(lo, hi, 4), Enclosed(lo, hi, 5));
        return HulledStretch(hs, ht);
    }

    /// <summary>
    /// How close to the path the foot lies (decision 3216), where the foot is already placed in a box of one cell (its
    /// polynomial smooth over all of it): g(X) = J(X)ᵀ(Φ(X) − S) has the derivative JᵀJ + Σₖ(Φ − S)ₖ·∇²Φₖ, at least
    /// m = σ² − d·M times the unit over the box (σ its least stretch, d the most |Φ − S| over it, M = √(|Φ_ss|² +
    /// 2|Φ_st|² + |Φ_tt|²) the most the second derivatives bend a unit step), so g is strongly monotone there; the foot F
    /// in the box has g(F) = 0, hence m|F − P|² ≤ (g(F) − g(P))·(F − P) ≤ |g(P)||F − P| and |F − P| ≤ |g(P)|/m (m the
    /// largest of σ² − d·M and the bounds on the derivative's least eigenvalue entry by entry, below). At a
    /// foot found by Newton g(P) is near 0 however far the section lies off the face, unlike the gap δ that sets the box.
    /// Null where m isn't shown positive. The doubles' rounding is on the side of a larger answer.
    /// </summary>
    private static double? Narrower(in CellOnPiece cell, in LoftOnPiece loft, double stretch, double tangential)
    {
        var miss = cell.S - loft.S;
        var reach = miss.MostLength();
        var (kss, kst, ktt) = (cell.Dss.MostLength(), cell.Dst.MostLength(), cell.Dtt.MostLength());
        var bend = Math.Sqrt(kss * kss + 2 * kst * kst + ktt * ktt) * (1 + 4 * TaylorModel.Unit);
        var monotone = stretch * stretch * (1 - 4 * TaylorModel.Unit) - reach * bend * (1 + 4 * TaylorModel.Unit);
        // The derivative itself entry by entry, A = [[E + r·Φ_ss, F + r·Φ_st], [F + r·Φ_st, G + r·Φ_tt]] (r = Φ − S), its
        // least eigenvalue at least Gershgorin's min(A₁₁, A₂₂) − |A₁₂| and, where it is shown positive definite,
        // det/trace: on a face bunched in one direction (stretch 1e-3 along it, 5 across) σ² − d·M takes the across
        // bending against the along stretch, where r·Φ_ss (the offset normal to the face, Φ_ss along it) is near 0
        var a11 = cell.Ds.Dot(cell.Ds) + miss.Dot(cell.Dss);
        var a12 = cell.Ds.Dot(cell.Dt) + miss.Dot(cell.Dst);
        var a22 = cell.Dt.Dot(cell.Dt) + miss.Dot(cell.Dtt);
        var (lo11, lo22, most12) = (a11.Range().Lo, a22.Range().Lo, a12.MostAbs());
        monotone = Math.Max(monotone, (Math.Min(lo11, lo22) - most12) * (1 - 8 * TaylorModel.Unit));
        if (lo11 > 0 && lo22 > 0)
        {
            var (det, trace) = ((a11 * a22 - a12 * a12).Range().Lo, (a11 + a22).Range().Hi);
            if (det > 0 && trace > 0)
                monotone = Math.Max(monotone, det / trace * (1 - 4 * TaylorModel.Unit));
        }
        if (!(monotone > 0) || !double.IsFinite(tangential))
            return null;
        return tangential / monotone * (1 + 8 * TaylorModel.Unit);
    }

    // How many times Krawczyk's operator is applied to the foot's box, each while it at least halves the box
    private const int MostKrawczykSteps = 8;

    /// <summary>
    /// The foot's box narrowed by Krawczyk's operator (interval Newton; decision 3218), where the foot F(λ) is known to
    /// lie in the box X(λ) = (Δs ± r, Δt ± r) about the path P (3208/90210: F the nearest point of X to the loft's S, so
    /// g(F) = 0, g = Jᵀ(Φ − S)) and X lies in the one cell <paramref name="cell"/>, whose polynomial is the face's
    /// surface, smooth, over all of it; <paramref name="model"/> is that cell's second-order model over X. Per λ,
    /// K(X) = y − C·g(y) + (I − C·A(X))(X − y), y the box's centre (exact polynomials), A = g' = JᵀJ + Σₖ(Φ − S)ₖ∇²Φₖ (the
    /// face's bending counted) enclosed over X by the model, C a constant matrix (A's middle inverted).
    /// Any zero of g in X lies in K(X) whatever C is: x* − y = −C·g(y) + (I − C·J̄)(x* − y), J̄ the mean of A along the
    /// segment y→x*, which lies in X (convex), so each entry of C·J̄ lies in the enclosure of C·A over X; so F ∈ K(X).
    /// Krawczyk's test, K(X) inside X's interior at every λ, shows besides that g has exactly one zero in X (F); K is taken
    /// only where it passes, else null (the caller's box stands). Repeated while the box at least halves. The Taylor
    /// models' arithmetic counts its own rounding (outward), the doubles' here are rounded on the side of a larger box.
    /// Returns the cell's model over the last box taken.
    /// </summary>
    private static CellOnPiece? Krawczyk(PatchFace patch, ((int Span, double Shift) U, (int Span, double Shift) V) cell, double s0, double t0, TaylorModel ys, TaylorModel yt, double rs, double rt, CellOnPiece model, in LoftOnPiece loft)
    {
        const double up = 1 + 16 * TaylorModel.Unit;
        CellOnPiece? taken = null;
        for (int step = 0; step < MostKrawczykSteps; step++)
        {
            // g at the centre (its exact polynomials: the cell's first-order model there)
            if (CellModel(patch, cell.U, cell.V, s0, t0, ys, yt, second: false) is not { } at)
                return taken;
            var miss = at.S - loft.S;
            var (gs, gt) = (at.Ds.Dot(miss), at.Dt.Dot(miss));
            // A over the box (symmetric: ∂g_s/∂t = Φ_s·Φ_t + r·Φ_st = ∂g_t/∂s)
            var r = model.S - loft.S;
            var a11 = model.Ds.Dot(model.Ds) + r.Dot(model.Dss);
            var a12 = model.Ds.Dot(model.Dt) + r.Dot(model.Dst);
            var a22 = model.Dt.Dot(model.Dt) + r.Dot(model.Dtt);
            var (m11, m12, m22) = (a11.At(0), a12.At(0), a22.At(0));
            var det = m11 * m22 - m12 * m12;
            if (!(Math.Abs(det) > 0) || !double.IsFinite(det))
                return taken;
            var (c11, c12, c22) = (m22 / det, -m12 / det, m11 / det);
            if (!double.IsFinite(c11) || !double.IsFinite(c12) || !double.IsFinite(c22))
                return taken;
            // The Newton step −C·g(y) and I − C·A over the box
            var (ns, nt) = (-(c11 * gs + c12 * gt), -(c12 * gs + c22 * gt));
            var (k11, k12) = (1 - (c11 * a11 + c12 * a12), -(c11 * a12 + c12 * a22));
            var (k21, k22) = (-(c12 * a11 + c22 * a12), 1 - (c12 * a12 + c22 * a22));
            var ps = (k11.MostAbs() * rs + k12.MostAbs() * rt) * up;
            var pt = (k21.MostAbs() * rs + k22.MostAbs() * rt) * up;
            // Krawczyk's test, at every λ: |step| + radius < the box's radius about y
            var (ws, wt) = ((ns.MostAbs() + ps) * up, (nt.MostAbs() + pt) * up);
            if (!(ws < rs) || !(wt < rt))
                return taken;
            // The new box: centre y − C·g(y) (its polynomial), radius the step's remainder and the second-order part
            var (ks, kt) = (ys + ns, yt + nt);
            var (rks, rkt) = ((ks.R + ps) * up, (kt.R + pt) * up);
            (ks.R, kt.R) = (0, 0);
            var (xs, xt) = (ks.Widened(rks), kt.Widened(rkt));
            if (Cells(patch, s0, t0, xs, xt) is not [var only] || only != cell || CellModel(patch, cell.U, cell.V, s0, t0, xs, xt, second: true) is not { } narrow)
                return taken;
            taken = model = narrow;
            var halved = rks <= 0.5 * rs && rkt <= 0.5 * rt;
            (ys, yt, rs, rt) = (ks, kt, rks, rkt);
            if (!halved)
                break;
        }
        return taken;
    }

    // How many times the small box about the path is grown (by 16) for Krawczyk's test and the exclusion around it
    private const int MostKrawczykInflations = 4;

    // How many boxes the exclusion around the small box may test (KrawczykInflated)
    private const int MostExclusionBoxes = 256;

    /// <summary>
    /// The foot placed by Krawczyk's operator from a small box about the path, where its test fails on the first box
    /// P ± e (decision 3218): there g's Jacobian can be near singular somewhere in the box (a face bunched to a near
    /// stop, its stretch along 6e-5 against 5 across: (Φ − S)·Φ_ss as large as Φ_s² and of either sign), so no constant
    /// C makes I − C·A small over it, though the foot is regular. The small box X = P ± ρ (ρ from the Newton step at the
    /// path, grown by 16 up to <see cref="MostKrawczykInflations"/> times) passes the test: g has exactly one zero in X.
    /// The foot F lies in the first box, g(F) = 0 (3216); the rest of that box, P ± e less X, is shown to hold no zero of
    /// g: cut into shells about X (by 4 outwards, halved where needed, at most <see cref="MostExclusionBoxes"/> boxes),
    /// each box's g_s or g_t enclosed by the cell's model over it and shown not to hold 0. So F lies in X, it is X's one
    /// zero, and lies in K(X) and its narrowings (<see cref="Krawczyk"/>). Null where any of this isn't shown.
    /// </summary>
    private static CellOnPiece? KrawczykInflated(PatchFace patch, ((int Span, double Shift) U, (int Span, double Shift) V) cell, double s0, double t0, TaylorModel ys, TaylorModel yt, double e, in LoftOnPiece loft)
    {
        // The Newton step at the path, from g and A there
        if (CellModel(patch, cell.U, cell.V, s0, t0, ys, yt, second: true) is not { } at)
            return null;
        var miss = at.S - loft.S;
        var (gs, gt) = (at.Ds.Dot(miss), at.Dt.Dot(miss));
        var (m11, m12, m22) = ((at.Ds.Dot(at.Ds) + miss.Dot(at.Dss)).At(0), (at.Ds.Dot(at.Dt) + miss.Dot(at.Dst)).At(0), (at.Dt.Dot(at.Dt) + miss.Dot(at.Dtt)).At(0));
        var det = m11 * m22 - m12 * m12;
        if (!(Math.Abs(det) > 0) || !double.IsFinite(det))
            return null;
        var (c11, c12, c22) = (m22 / det, -m12 / det, m11 / det);
        var floor = Math.ScaleB(e, -40);
        var rs = Math.Max(8 * (c11 * gs + c12 * gt).MostAbs(), floor);
        var rt = Math.Max(8 * (c12 * gs + c22 * gt).MostAbs(), floor);
        for (int grown = 0; grown <= MostKrawczykInflations && double.IsFinite(rs + rt); grown++, rs *= 16, rt *= 16)
        {
            if (!(rs < e / 4) || !(rt < e / 4))
                return null;
            var (xs, xt) = (ys.Widened(rs), yt.Widened(rt));
            if (Cells(patch, s0, t0, xs, xt) is not [var only] || only != cell || CellModel(patch, cell.U, cell.V, s0, t0, xs, xt, second: true) is not { } model)
                return null;
            if (Krawczyk(patch, cell, s0, t0, ys, yt, rs, rt, model, loft) is not { } closer)
                continue;
            int boxes = 0;
            if (NoFootAround(patch, cell, s0, t0, ys, yt, rs, rt, e, loft, ref boxes))
                return closer;
        }
        return null;
    }

    /// <summary>
    /// Whether g = Jᵀ(Φ − S) is shown to have no zero in the box P ± e less P ± (rs, rt), per λ (<see
    /// cref="KrawczykInflated"/>): shells about the inner box in t (s over all of ±e), then in s (t within ±rt), each
    /// growing by 4 outwards, each halved (up to 3 times) where its enclosure of g holds 0, at most <see
    /// cref="MostExclusionBoxes"/> boxes in all.
    /// </summary>
    private static bool NoFootAround(PatchFace patch, ((int Span, double Shift) U, (int Span, double Shift) V) cell, double s0, double t0, TaylorModel ys, TaylorModel yt, double rs, double rt, double e, in LoftOnPiece loft, ref int boxes)
    {
        for (int side = -1; side <= 1; side += 2)
        {
            for (double lo = rt; lo < e; lo *= 4)
            {
                var hi = Math.Min(4 * lo, e);
                var (tl, th) = side > 0 ? (lo, hi) : (-hi, -lo);
                if (!NoFootIn(patch, cell, s0, t0, ys, yt, (-e, e), (tl, th), loft, 3, ref boxes))
                    return false;
            }
            for (double lo = rs; lo < e; lo *= 4)
            {
                var hi = Math.Min(4 * lo, e);
                var (sl, sh) = side > 0 ? (lo, hi) : (-hi, -lo);
                if (!NoFootIn(patch, cell, s0, t0, ys, yt, (sl, sh), (-rt, rt), loft, 3, ref boxes))
                    return false;
            }
        }
        return true;
    }

    /// <summary>
    /// Whether the box (P_s + [sl, sh], P_t + [tl, th]) is shown to hold no zero of g at any λ: the cell's first-order
    /// model over it, g_s's or g_t's enclosure clear of 0; else its halves (along its longer side in the face's own
    /// measure), down to <paramref name="depth"/> more times.
    /// </summary>
    private static bool NoFootIn(PatchFace patch, ((int Span, double Shift) U, (int Span, double Shift) V) cell, double s0, double t0, TaylorModel ys, TaylorModel yt, (double Lo, double Hi) s, (double Lo, double Hi) t, in LoftOnPiece loft, int depth, ref int boxes)
    {
        const double up = 1 + 16 * TaylorModel.Unit;
        if (++boxes > MostExclusionBoxes)
            return false;
        var bs = (ys + (s.Lo + s.Hi) / 2).Widened((s.Hi - s.Lo) / 2 * up);
        var bt = (yt + (t.Lo + t.Hi) / 2).Widened((t.Hi - t.Lo) / 2 * up);
        if (Cells(patch, s0, t0, bs, bt) is not [var only] || only != cell || CellModel(patch, cell.U, cell.V, s0, t0, bs, bt, second: false) is not { } model)
            return false;
        var miss = model.S - loft.S;
        var (gsLo, gsHi) = model.Ds.Dot(miss).Range();
        var (gtLo, gtHi) = model.Dt.Dot(miss).Range();
        if (gsLo > 0 || gsHi < 0 || gtLo > 0 || gtHi < 0)
            return true;
        if (depth == 0)
            return false;
        // Halved along the side the face stretches more across
        var alongS = (s.Hi - s.Lo) * model.Ds.MostLength() >= (t.Hi - t.Lo) * model.Dt.MostLength();
        if (alongS)
        {
            var mid = (s.Lo + s.Hi) / 2;
            return NoFootIn(patch, cell, s0, t0, ys, yt, (s.Lo, mid), t, loft, depth - 1, ref boxes) && NoFootIn(patch, cell, s0, t0, ys, yt, (mid, s.Hi), t, loft, depth - 1, ref boxes);
        }
        var half = (t.Lo + t.Hi) / 2;
        return NoFootIn(patch, cell, s0, t0, ys, yt, s, (t.Lo, half), loft, depth - 1, ref boxes) && NoFootIn(patch, cell, s0, t0, ys, yt, s, (half, t.Hi), loft, depth - 1, ref boxes);
    }


    /// <summary>
    /// A cell's least stretch over the part of a piece's box (s₀ + Δs, t₀ + Δt) in the cell's own parameter range, where
    /// its polynomial is the face's surface (decision 3208): the box's parameter ranges (widened by the sums' rounding)
    /// cut to the cell's knots (widened by theirs; a face's end cell runs on past its edge, as the surface does), the
    /// cell's polynomial enclosed over what is left. Infinite where none is left (no foot lies in the cell), 0 where it
    /// can't be bounded.
    /// </summary>
    private static double StretchInCell(PatchFace patch, (int Span, double Shift) cu, (int Span, double Shift) cv, double s0, double t0, in TaylorModel ds, in TaylorModel dt)
    {
        var (empty, cell) = InCell(patch, cu, cv, s0, t0, ds, dt);
        if (empty)
            return double.PositiveInfinity;
        if (cell is not { } c)
            return 0;
        var normal = c.Ds.Cross(c.Dt);
        return LeastStretch(normal.Dot(normal), c.Ds.Dot(c.Ds) + c.Dt.Dot(c.Dt));
    }

    /// <summary>
    /// A cell's polynomial to first order over the part of a piece's box in the cell's own range (<see
    /// cref="StretchInCell"/>): empty where none of the box is, null where it can't be bounded.
    /// </summary>
    private static (bool Empty, CellOnPiece? Cell) InCell(PatchFace patch, (int Span, double Shift) cu, (int Span, double Shift) cv, double s0, double t0, in TaylorModel ds, in TaylorModel dt)
    {
        static (double Lo, double Hi) Cut(PatchFace patch, (int Span, double Shift) c, double x0, in TaylorModel d, bool inU)
        {
            var (dlo, dhi) = d.Range();
            var w = 4 * TaylorModel.Unit * (Math.Abs(x0) + Math.Abs(dlo) + Math.Abs(dhi));
            var (lo, hi) = (x0 + dlo - w, x0 + dhi + w);
            var (basis, wrap) = inU ? (patch.UBasis, patch.WrapU) : (patch.VBasis, patch.WrapV);
            var (k0, k1) = (basis.Knots[c.Span] + c.Shift, basis.Knots[c.Span + 1] + c.Shift);
            var (w0, w1) = (4 * TaylorModel.Unit * Math.Abs(k0), 4 * TaylorModel.Unit * Math.Abs(k1));
            var first = !wrap && c.Span == basis.Degree;
            var last = !wrap && c.Span == basis.PoleCount - 1;
            return (first ? lo : Math.Max(lo, k0 - w0), last ? hi : Math.Min(hi, k1 + w1));
        }
        var (slo, shi) = Cut(patch, cu, s0, ds, true);
        var (tlo, thi) = Cut(patch, cv, t0, dt, false);
        if (!(slo <= shi && tlo <= thi))
            return (true, null);
        var (sc, tc) = ((slo + shi) / 2, (tlo + thi) / 2);
        var (hs, ht) = ((shi - slo) / 2 * (1 + 1e-12) + 4 * TaylorModel.Unit * Math.Abs(sc), (thi - tlo) / 2 * (1 + 1e-12) + 4 * TaylorModel.Unit * Math.Abs(tc));
        return (false, CellModel(patch, cu, cv, sc, tc, TaylorModel.Affine(0, hs), TaylorModel.Constant(0).Widened(ht), second: false));
    }

    /// <summary>
    /// Whether a piece's path is shown to come within half the hold of the face's surface (decision 3213), so that neither
    /// <see cref="PatchFace.Clear"/> nor <see cref="Clear"/> can show its box further than the hold from it and they needn't
    /// be asked: each cell's polynomial over the path is within <paramref name="gap"/> of the loft's point, and where the
    /// path runs past the face's edge (feet on its surface run on) by δ in its parameters, the point at the edge (on the
    /// face, so in a cell's hull and in a box <see cref="Clear"/> keeps) is within δ times the cell's largest stretch over
    /// the path's box of that. Half the hold leaves the clear tests' rounding (of coordinates under 10¹² holds) far below
    /// the rest.
    /// </summary>
    private static bool ShownNear(PatchFace patch, double s0, double t0, in TaylorModel ds, in TaylorModel dt, List<((int Span, double Shift) U, (int Span, double Shift) V)> cells, double gap, (Vector3D Lo, Vector3D Hi) box, double holds)
    {
        if (!(gap <= holds / 2))
            return false;
        var far = Math.Max(Math.Max(Math.Max(Math.Abs(box.Lo.X), Math.Abs(box.Hi.X)), Math.Max(Math.Abs(box.Lo.Y), Math.Abs(box.Hi.Y))), Math.Max(Math.Abs(box.Lo.Z), Math.Abs(box.Hi.Z)));
        if (!(far <= 1e12 * holds))
            return false;
        var (dslo, dshi) = ds.Range();
        var (dtlo, dthi) = dt.Range();
        // The path's parameters' box, widened by the sums' rounding
        var (slo, shi) = (s0 + dslo, s0 + dshi);
        var (tlo, thi) = (t0 + dtlo, t0 + dthi);
        var (ws, wt) = (4 * TaylorModel.Unit * (Math.Abs(s0) + Math.Abs(dslo) + Math.Abs(dshi)), 4 * TaylorModel.Unit * (Math.Abs(t0) + Math.Abs(dtlo) + Math.Abs(dthi)));
        (slo, shi, tlo, thi) = (slo - ws, shi + ws, tlo - wt, thi + wt);
        // How far past the face's edge each way (none where it wraps); the box must meet the face
        double Past(bool wrap, double lo, double hi, double l, double h)
        {
            if (wrap)
                return 0;
            if (!(lo <= h && hi >= l))
                return double.PositiveInfinity;
            return Math.Max(0, Math.Max(l - lo, hi - h)) * (1 + 1e-12);
        }
        var (ps, pt) = (Past(patch.WrapU, slo, shi, patch.U0, patch.U1), Past(patch.WrapV, tlo, thi, patch.V0, patch.V1));
        if (!double.IsFinite(ps) || !double.IsFinite(pt))
            return false;
        if (ps == 0 && pt == 0)
            return true;
        // Each cell's stretch over the path's box (its polynomial wherever the box is), as Clear encloses a cell
        var (sc, tc) = ((slo + shi) / 2, (tlo + thi) / 2);
        var (hs, ht) = ((shi - slo) / 2 * (1 + 1e-12) + 4 * TaylorModel.Unit * Math.Abs(sc), (thi - tlo) / 2 * (1 + 1e-12) + 4 * TaylorModel.Unit * Math.Abs(tc));
        var (bs, bt) = (TaylorModel.Affine(0, hs), TaylorModel.Constant(0).Widened(ht));
        double extra = 0;
        foreach (var (cu, cv) in cells)
        {
            if (CellModel(patch, cu, cv, sc, tc, bs, bt, second: false) is not { } cell)
                return false;
            extra = Math.Max(extra, cell.Ds.MostLength() * ps + cell.Dt.MostLength() * pt);
        }
        return gap + extra * (1 + 1e-12) <= holds / 2;
    }

    /// <summary>
    /// Whether one of a piece's feet (its middle's, else an end's) is shown within half the hold of the loft's point there
    /// (decision 3213): the loft's row at that point and the face's cells at the foot each a point's model, and
    /// <see cref="ShownNear"/> of that one point. Where the path fitted through the feet strays too far to show it
    /// (a wide piece, before it is halved), a foot still shows the face near the piece, so that it isn't clear of it.
    /// </summary>
    private static bool FootShownNear(ProofRow row, PatchFace patch, double a, double b, ReadOnlySpan<double> s, ReadOnlySpan<double> t, (Vector3D Lo, Vector3D Hi) box, double holds)
    {
        var zero = TaylorModel.Constant(0);
        for (int k = 0; k < 3; k++)
        {
            var u = k == 0 ? (a + b) / 2 : k == 1 ? a : b;
            if (LoftModel(row, u, u) is not { } loft || Cells(patch, s[k], t[k], zero, zero) is not { } cells)
                continue;
            double gap = 0;
            foreach (var (cu, cv) in cells)
            {
                if (CellModel(patch, cu, cv, s[k], t[k], zero, zero, second: false) is not { } cell)
                {
                    gap = double.PositiveInfinity;
                    break;
                }
                gap = Math.Max(gap, (cell.S - loft.S).MostLength());
            }
            if (ShownNear(patch, s[k], t[k], zero, zero, cells, gap, box, holds))
                return true;
        }
        return false;
    }

    /// <summary>
    /// Whether a box (in the proof's frame) is further than the hold from every point of the face's surface, found by
    /// cutting its parameters into boxes (each cell's, then quarters, ten times at most) and enclosing the surface over
    /// each (a cell's Taylor model over one parameter, the other its remainder), those far from it set aside. Where
    /// its poles' hulls lie too close to tell (a face beside the piece, its cells' hulls over it).
    /// </summary>
    private static bool Clear(PatchFace patch, (Vector3D Lo, Vector3D Hi) box, double holds)
    {
        const int most = 10;
        var boxes = new Stack<(double S0, double S1, double T0, double T1, int Depth)>();
        foreach (var (s0, s1, t0, t1) in patch.CellBoxes())
            boxes.Push((s0, s1, t0, t1, 0));
        var budget = 4096;
        while (boxes.Count > 0)
        {
            var (s0, s1, t0, t1, depth) = boxes.Pop();
            if (--budget < 0)
                return false;
            if (patch.RangesOver((s0, s1, t0, t1), RangesOf) is not { } ranges)
                return false;
            var (x, y, z) = ranges;
            if (x.Lo - holds > box.Hi.X || x.Hi + holds < box.Lo.X || y.Lo - holds > box.Hi.Y || y.Hi + holds < box.Lo.Y || z.Lo - holds > box.Hi.Z || z.Hi + holds < box.Lo.Z)
                continue;
            if (depth >= most)
                return false;
            var (sm, tm) = ((s0 + s1) / 2, (t0 + t1) / 2);
            boxes.Push((s0, sm, t0, tm, depth + 1));
            boxes.Push((sm, s1, t0, tm, depth + 1));
            boxes.Push((s0, sm, tm, t1, depth + 1));
            boxes.Push((sm, s1, tm, t1, depth + 1));
        }
        return true;
    }

    /// <summary>
    /// The surface's coordinate ranges over a parameter box as <see cref="Clear"/> encloses it: the cell's Taylor model
    /// over s, t its remainder; null where the model can't be formed.
    /// </summary>
    private static ((double Lo, double Hi) X, (double Lo, double Hi) Y, (double Lo, double Hi) Z)? RangesOf(PatchFace patch, (double S0, double S1, double T0, double T1) cell)
    {
        var (sc, tc) = ((cell.S0 + cell.S1) / 2, (cell.T0 + cell.T1) / 2);
        var ds = TaylorModel.Affine(0, (cell.S1 - cell.S0) / 2);
        var dt = TaylorModel.Constant(0).Widened((cell.T1 - cell.T0) / 2);
        if (CellModel(patch, patch.Cell(sc, true), patch.Cell(tc, false), sc, tc, ds, dt, second: false) is not { } model)
            return null;
        return (model.S.X.Range(), model.S.Y.Range(), model.S.Z.Range());
    }

    /// <summary>A wrapped parameter moved by whole periods to lie within half a period of <paramref name="near"/>.</summary>
    private static double Unwrapped(double x, double near, bool wrap, double period)
    {
        if (!wrap || !(period > 0))
            return x;
        return x - Math.Round((x - near) / period) * period;
    }

    /// <summary>The cells a box (s₀ + Δs, t₀ + Δt) meets, every pair; null where more than the most.</summary>
    private static List<((int Span, double Shift) U, (int Span, double Shift) V)>? Cells(PatchFace patch, double s0, double t0, in TaylorModel ds, in TaylorModel dt)
    {
        var (slo, shi) = ds.Range();
        var (tlo, thi) = dt.Range();
        if (CellsOver(patch, s0 + slo, s0 + shi, true) is not { } us || CellsOver(patch, t0 + tlo, t0 + thi, false) is not { } vs || us.Count * vs.Count > MostProofCells)
            return null;
        return [.. us.SelectMany(cu => vs.Select(cv => (cu, cv)))];
    }

    /// <summary>
    /// Values at the Chebyshev–Lobatto points −cos(πi/n), i = 0..n, replaced by their interpolant's monomial
    /// coefficients in λ (Newton's divided differences, then expanded).
    /// </summary>
    private static void Interpolated(Span<double> values)
    {
        var m = values.Length - 1;
        Span<double> xs = stackalloc double[m + 1];
        for (int i = 0; i <= m; i++)
            xs[i] = -Math.Cos(Math.PI * i / m);
        Span<double> dd = stackalloc double[m + 1];
        values.CopyTo(dd);
        for (int k = 1; k <= m; k++)
            for (int i = m; i >= k; i--)
                dd[i] = (dd[i] - dd[i - 1]) / (xs[i] - xs[i - k]);
        values.Clear();
        for (int k = m; k >= 0; k--)
        {
            for (int j = m; j >= 1; j--)
                values[j] = values[j - 1] - xs[k] * values[j];
            values[0] = -xs[k] * values[0] + dd[k];
        }
    }

    /// <summary>
    /// Where a span is first cut for the proof: its ends, and on a patch face (the column's own face), wherever the
    /// section's feet cross one of its knot lines or its seam, found among <see cref="ProofCrossingPoints"/> feet and each
    /// placed by bisection. Only a guide: a crossing missed (a graze between feet) is still bounded, against both cells.
    /// </summary>
    private static List<double> ProofBreaks(Section section, ImmutableArray<Face> faces, Column column, double v, double lo, double hi, Face hint, FaceCache cache, EndProof proof, double holds)
    {
        var breaks = new List<double> { lo };
        if (proof.Of(hint, cache) is not { Kind: ProofKind.Patch, Patch: { } patch } || patch.UBasis.PoleCount == patch.P + 1 && patch.VBasis.PoleCount == patch.Q + 1 && !patch.WrapU && !patch.WrapV)
            return [lo, hi];
        (double S, double T) FootAt(double u, (double S, double T) near) => FootNear(patch, V(Evaluate(column.Grid, column.Basis, column.VBasis, u, v).S) - proof.Origin, near);
        // A cell's index each way, the wraps counted, so a seam crossed is a change too
        (int, int) Id((double S, double T) f)
        {
            var (cu, cv) = (patch.Cell(f.S, true), patch.Cell(f.T, false));
            return (cu.Span + (int)Math.Round(cu.Shift / Math.Max(patch.Period(true), 1e-300)) * patch.UBasis.PoleCount,
                cv.Span + (int)Math.Round(cv.Shift / Math.Max(patch.Period(false), 1e-300)) * patch.VBasis.PoleCount);
        }
        var start = FootStart(patch, hint, Evaluate(column.Grid, column.Basis, column.VBasis, lo, v).S, proof, cache, holds);
        var (prevU, prevFoot) = (lo, FootAt(lo, start));
        var prevId = Id(prevFoot);
        for (int i = 1; i < ProofCrossingPoints; i++)
        {
            var u = i == ProofCrossingPoints - 1 ? hi : lo + (hi - lo) * i / (ProofCrossingPoints - 1);
            var foot = FootAt(u, prevFoot);
            var id = Id(foot);
            if (id != prevId)
                foreach (var inU in new[] { true, false })
                {
                    var (x0, x1) = inU ? (prevFoot.S, foot.S) : (prevFoot.T, foot.T);
                    var basis = inU ? patch.UBasis : patch.VBasis;
                    var period = patch.Period(inU);
                    var wrap = inU ? patch.WrapU : patch.WrapV;
                    // Every knot line (and seam, the period on) strictly between the two feet
                    var lines = new List<double>();
                    var (a, b) = (Math.Min(x0, x1), Math.Max(x0, x1));
                    var shifts = wrap ? Enumerable.Range((int)Math.Floor((a - basis.Knots[0]) / period) - 1, (int)Math.Ceiling((b - a) / period) + 3).Select(k => k * period) : [0.0];
                    foreach (var shift in shifts)
                        foreach (var k in basis.Knots.Distinct())
                            if (k + shift > a && k + shift < b && (wrap || k > basis.Knots[0] && k < basis.Knots[^1]))
                                lines.Add(k + shift);
                    foreach (var line in lines.Distinct())
                    {
                        var (l, r) = (prevU, u);
                        var below = x0 < line;
                        var near = prevFoot;
                        for (int step = 0; step < 60 && r - l > 1e-15 * Math.Max(1, Math.Abs(u)); step++)
                        {
                            var m = (l + r) / 2;
                            var f = FootAt(m, near);
                            if (((inU ? f.S : f.T) < line) == below)
                                (l, near) = (m, f);
                            else
                                r = m;
                        }
                        breaks.Add((l + r) / 2);
                    }
                }
            (prevU, prevFoot, prevId) = (u, foot, id);
        }
        breaks.Add(hi);
        breaks.Sort();
        // Pieces narrower than a billionth of the span are taken with their neighbours
        var kept = new List<double> { lo };
        foreach (var x in breaks)
            if (x - kept[^1] > 1e-9 * (hi - lo))
                kept.Add(x);
        kept[^1] = hi;
        return kept;
    }
}
