using System.Collections.Immutable;

namespace Kerf.Modeling;

// A Curvature end's proof on B-spline and Bézier faces, trimmed or not (decision 90202). The face's foot path along a
// piece is fitted (its feet at the piece's Chebyshev–Lobatto points, interpolated in the piece's parameter): any path P
// will do, as the face's form is a function of the foot alone. Where Φ(P(λ)) is within δ of the loft's point S(λ), the
// true foot lies within e = 2δ/σ_min of P(λ) in the face's parameters (σ_min the face's least stretch over that box), so
// the face's patch, composed exactly over P ± e in Taylor-model arithmetic, holds its form at the true foot. A piece
// whose feet range over more than one cell of the patches (across a knot line, or a closed face's seam) is bounded
// against each cell's polynomial over the whole box and the largest taken: at each point the true foot is in one of
// them. Pieces are first cut where the feet cross knot lines (by bisection), so that is rare and narrow.
internal static partial class ControlledLoft
{
    // How many cells of a face's patches one piece's feet may range over before it is halved instead
    private const int MostProofCells = 4;

    // How many points of a span are footed to find where it crosses a face's knot lines
    private const int ProofCrossingPoints = 33;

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
            double most = 0, mostWeight = 0;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    var w = weights is { } wg ? wg[i, j] : 1.0;
                    var at = points[i, j];
                    poles[i, j] = H4.Of(new Point3D(at.X - origin.X, at.Y - origin.Y, at.Z - origin.Z), w);
                    most = Math.Max(most, Math.Max(Math.Max(Math.Abs(poles[i, j].X), Math.Abs(poles[i, j].Y)), Math.Abs(poles[i, j].Z)));
                    mostWeight = Math.Max(mostWeight, Math.Abs(w));
                }
            return new() { UBasis = new LoftBasis(p, u), VBasis = new LoftBasis(q, v), Poles = poles, WrapU = wrapU, WrapV = wrapV, Most = most, MostWeight = mostWeight };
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

        /// <summary>
        /// The homogeneous partial derivatives of one cell's polynomial at (s, t) (the cell's own polynomial, wherever
        /// (s, t) is), orders up to (du, dv), and for each the bound Σ|N_u^(a)|·Σ|N_v^(b)| its rounding is taken from (times
        /// the poles' largest coordinate, or weight).
        /// </summary>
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
        public (Vector3D S, Vector3D Su, Vector3D Sv, Vector3D Suu, Vector3D Suv, Vector3D Svv) Evaluate2(double s, double t)
        {
            var (su, shu) = Cell(s, true);
            var (sv, shv) = Cell(t, false);
            var (h, _) = Partials(su, sv, s - shu, t - shv, 2, 2);
            var w = h[0, 0].W;
            var s0 = new Vector3D(h[0, 0].X / w, h[0, 0].Y / w, h[0, 0].Z / w);
            var du = (h[1, 0].Spatial - h[1, 0].W * s0) / w;
            var dv = (h[0, 1].Spatial - h[0, 1].W * s0) / w;
            var duu = (h[2, 0].Spatial - 2 * h[1, 0].W * du - h[2, 0].W * s0) / w;
            var duv = (h[1, 1].Spatial - h[1, 0].W * dv - h[0, 1].W * du - h[1, 1].W * s0) / w;
            var dvv = (h[0, 2].Spatial - 2 * h[0, 1].W * dv - h[0, 2].W * s0) / w;
            return (s0, du, dv, duu, duv, dvv);
        }

        /// <summary>
        /// The foot of p on the face from a start near it: Newton's method on the squared distance with its full Hessian
        /// (a Gauss–Newton step where that isn't positive), wrapped directions left unwrapped, others kept on the face.
        /// </summary>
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
    /// value's terms) and the sum's own in the remainder.
    /// </summary>
    private static TaylorModel Combined(ReadOnlySpan<double> coefficients, ReadOnlySpan<TaylorModel> models, double slack)
    {
        var r = default(TaylorModel);
        double remainder = 0, size = 0;
        for (int i = 0; i < coefficients.Length; i++)
        {
            var co = coefficients[i];
            if (co == 0)
                continue;
            ref readonly var m = ref models[i];
            for (int j = 0; j <= TaylorModel.Order; j++)
                r.C[j] += co * m.C[j];
            var a = Math.Abs(co);
            remainder += a * m.R;
            size += a * m.Magnitude();
        }
        r.R = (remainder + TaylorModel.Gamma(2 * coefficients.Length + 2) * size + slack) * (1 + 128 * TaylorModel.Unit);
        return r;
    }

    /// <summary>One cell's surface over the box (s₀ + Δs, t₀ + Δt): its point and derivatives to second order.</summary>
    private readonly record struct CellOnPiece(TaylorVector S, TaylorVector Ds, TaylorVector Dt, TaylorVector Dss, TaylorVector Dst, TaylorVector Dtt);

    /// <summary>
    /// One cell of a patch face composed over a box of its parameters (decision 90202): the cell's polynomial's Taylor
    /// expansion at the box's centre (exact: degree p × q), its powers of Δs and Δt formed once, each derivative a sum
    /// over them, then the rational surface's derivatives; to first order only where <paramref name="second"/> is false.
    /// Null where its weight can't be bounded.
    /// </summary>
    private static CellOnPiece? CellModel(PatchFace patch, (int Span, double Shift) cu, (int Span, double Shift) cv, double s0, double t0, in TaylorModel ds, in TaylorModel dt, bool second)
    {
        var (p, q) = (patch.P, patch.Q);
        var (cs, ct) = (s0 - cu.Shift, t0 - cv.Shift);
        var (d, size) = patch.Partials(cu.Span, cv.Span, cs, ct, p, q);
        var count = (p + 1) * (q + 1);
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
        var factorial = new double[Math.Max(p, q) + 1];
        factorial[0] = 1;
        for (int i = 1; i < factorial.Length; i++)
            factorial[i] = factorial[i - 1] * i;
        // two more roundings than the sums take: each pole's move into the proof's frame and its weighting (PatchFace.Made)
        var gamma = TaylorModel.Gamma(8 * (p + q) + 34);
        var co = new double[4][];
        for (int c = 0; c < 4; c++)
            co[c] = new double[count];
        (TaylorVector Spatial, TaylorModel W) Quantity(int k, int l)
        {
            double slack = 0;
            for (int c = 0; c < 4; c++)
                Array.Clear(co[c]);
            for (int a = 0; a + k <= p; a++)
                for (int b = 0; b + l <= q; b++)
                {
                    var h = d[a + k, b + l];
                    var f = 1 / (factorial[a] * factorial[b]);
                    var i = a * (q + 1) + b;
                    (co[0][i], co[1][i], co[2][i], co[3][i]) = (h.X * f, h.Y * f, h.Z * f, h.W * f);
                    slack += size[a + k, b + l] * f * Math.Pow(sMost, a) * Math.Pow(tMost, b);
                }
            slack *= gamma;
            var spatial = slack * patch.Most;
            return (new TaylorVector(Combined(co[0], powers, spatial), Combined(co[1], powers, spatial), Combined(co[2], powers, spatial)), Combined(co[3], powers, slack * patch.MostWeight));
        }
        var (a00, w00) = Quantity(0, 0);
        var (a10, w10) = Quantity(1, 0);
        var (a01, w01) = Quantity(0, 1);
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
        return (new FaceOnPiece(along, twist, across, normal.Dot(loft.N) * unit), Stretch(det, e + g));
    }

    private static double Stretch(in TaylorModel det, in TaylorModel trace)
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
        var x = lo;
        for (int guard = 0; guard <= MostProofCells; guard++)
        {
            var cell = patch.Cell(x, inU);
            cells.Add(cell);
            var end = basis.Knots[cell.Span + 1] + cell.Shift;
            var last = !(inU ? patch.WrapU : patch.WrapV) && cell.Span == basis.PoleCount - 1;
            if (!(end <= hi) || last)
                return cells;
            x = end;
        }
        return null;
    }

    /// <summary>The proof's start for a face's feet: the last foot found on it, else Kerf's own there, refined.</summary>
    private static (double S, double T) FootStart(PatchFace patch, Face faceShape, Point3D p, EndProof proof, FaceCache cache, double holds)
    {
        // The last piece's foot where it leads to this point's, else the face's own projection (onto the face, its edge
        // the nearest where the point lies beside it)
        var q = V(p) - proof.Origin;
        if (proof.Feet.TryGetValue(faceShape, out var last))
        {
            var foot = patch.Foot(q, last);
            if ((patch.Evaluate2(foot.S, foot.T).S - q).Magnitude <= 10 * holds)
                return last;
        }
        var uv = FaceNormal(faceShape, p, cache, holds).Uv ?? ((patch.U0 + patch.U1) / 2, (patch.V0 + patch.V1) / 2);
        return (uv.U, uv.V);
    }

    /// <summary>The foot of p, its wrapped coordinates taken nearest <paramref name="near"/>.</summary>
    private static (double S, double T) FootNear(PatchFace patch, Vector3D p, (double S, double T) near)
    {
        var (s, t) = patch.Foot(p, near);
        if (patch.WrapU)
            s -= Math.Round((s - near.S) / patch.Period(true)) * patch.Period(true);
        if (patch.WrapV)
            t -= Math.Round((t - near.T) / patch.Period(false)) * patch.Period(false);
        return (s, t);
    }

    private static Vector3D V(Point3D p) => new(p.X, p.Y, p.Z);

    /// <summary>
    /// A piece [a, b] bounded against a patch face (decision 90202): the feet fitted, the gap δ and least stretch with the
    /// path exact (e = 0), then everything over the path widened by e = 2.2δ/σ_min, checked to hold that e with its own
    /// σ_min; each cell the box meets bounded, the largest taken. A point (a = b) is measured at its foot.
    /// </summary>
    private static PieceOutcome PatchBounded(ProofRow row, Column column, double v, double a, double b, in LoftOnPiece loft, PatchFace patch, Face faceShape, EndProof proof, FaceCache cache, double size, double holds)
    {
        var none = new PieceOutcome(double.PositiveInfinity, default, default, "");
        if (patch.Clear(BoxOf(loft), holds) || Clear(patch, BoxOf(loft), holds))
            return none with { Off = true, Why = "no face holds it" };
        const int n = TaylorModel.Order;
        var (centre, half) = ((a + b) / 2, (b - a) / 2);
        Span<double> ss = stackalloc double[n + 1];
        Span<double> ts = stackalloc double[n + 1];
        var start = Evaluate(column.Grid, column.Basis, column.VBasis, half > 0 ? a : centre, v).S;
        var foot = FootStart(patch, faceShape, start, proof, cache, holds);
        if (half > 0)
        {
            for (int i = 0; i <= n; i++)
            {
                var u = centre - half * Math.Cos(Math.PI * i / n);
                foot = FootNear(patch, V(Evaluate(column.Grid, column.Basis, column.VBasis, i == 0 ? a : i == n ? b : u, v).S) - proof.Origin, foot);
                // Across a seam the feet run on, unwrapped (a piece's end at the seam may find its foot either side)
                if (i > 0)
                    foot = (Unwrapped(foot.S, ss[i - 1], patch.WrapU, patch.Period(true)), Unwrapped(foot.T, ts[i - 1], patch.WrapV, patch.Period(false)));
                (ss[i], ts[i]) = foot;
            }
            proof.Feet[faceShape] = (ss[n / 2], ts[n / 2]);
            Interpolated(ss);
            Interpolated(ts);
        }
        else
        {
            foot = FootNear(patch, V(start) - proof.Origin, foot);
            proof.Feet[faceShape] = foot;
            (ss[0], ts[0]) = foot;
        }
        var (s0, t0) = (ss[0], ts[0]);
        ss[0] = ts[0] = 0;
        var ds = TaylorModel.Polynomial(ss[..(half > 0 ? n + 1 : 1)]);
        var dt = TaylorModel.Polynomial(ts[..(half > 0 ? n + 1 : 1)]);
        // The path exact: how far the face's point along it strays from the loft's, and the face's least stretch
        double gap = 0, stretch = double.PositiveInfinity;
        var cells = Cells(patch, s0, t0, ds, dt);
        if (cells is null)
            return none with { Why = "its feet range over too many of the face's patches" };
        foreach (var (cu, cv) in cells)
        {
            if (CellModel(patch, cu, cv, s0, t0, ds, dt, second: false) is not { } first)
                return none with { Why = "the face's weight varies too much across it" };
            gap = Math.Max(gap, (first.S - loft.S).MostLength());
            var normal = first.Ds.Cross(first.Dt);
            var nn = normal.Dot(normal);
            stretch = Math.Min(stretch, Stretch(nn, first.Ds.Dot(first.Ds) + first.Dt.Dot(first.Dt)));
        }
        if (!(gap <= holds))
        {
            var held = none with { Why = "the face doesn't hold all of it" };
            return stretch > 0 ? TurnedBeside(patch, loft, s0, t0, ds, dt, gap, holds, stretch, held) : held;
        }
        if (!(stretch > 0))
            return none with { Why = "the face's parameters are singular across it" };
        // A point is measured at its foot; a piece over the path widened by e
        var e = half > 0 ? 2.2 * gap / stretch : 0;
        if (e > 0)
        {
            (ds, dt) = (ds.Widened(e), dt.Widened(e));
            cells = Cells(patch, s0, t0, ds, dt);
            if (cells is null)
                return none with { Why = "its feet range over too many of the face's patches" };
        }
        // Feet beyond the face's edge (on its surface run on), further than the edge's hold from it however the surface
        // bends there (its least stretch times the parameters' margin, four times over): the face holds none of the piece.
        // The edge's hold is the loft's (1e-6 of the section's size, a micron at least) but for a section under a
        // millimetre no more than the kernel's precision past 1e-6 of its size: a neighbor run on a micron past its edge
        // at a ten-micron section drifts from its own form there by a ten-thousandth of it
        {
            var margin = 4 * Math.Min(holds, Math.Max(1e-6 * size, 1e-7)) / stretch;
            var ((slo, shi), (tlo, thi)) = ((s0 + ds).Range(), (t0 + dt).Range());
            if (!patch.WrapU && (shi < patch.U0 - margin || slo > patch.U1 + margin) || !patch.WrapV && (thi < patch.V0 - margin || tlo > patch.V1 + margin))
                return none with { Off = true, Why = "no face holds it" };
        }
        var outcome = none;
        double worst = 0, cosLo = 1, cosHi = 0;
        foreach (var (cu, cv) in cells)
        {
            if (CellModel(patch, cu, cv, s0, t0, ds, dt, second: true) is not { } cell || CellForm(cell, loft) is not { } form)
                return none with { Why = "the face's normal varies too much across it" };
            if (e > 0 && !(2 * gap <= e * form.LeastStretch))
                return none with { Why = "the face's foot can't be placed closely enough across it" };
            var (lo, hi) = Cosines(loft, form.Form.Facing);
            (cosLo, cosHi) = (Math.Min(cosLo, lo), Math.Max(cosHi, hi));
            var bounded = Bounded(loft, form.Form, size);
            if (!(bounded.Worst <= worst))
            {
                worst = bounded.Worst;
                outcome = new(bounded.Worst, bounded.Twist, bounded.Across, double.IsFinite(bounded.Worst) ? "" : "the loft's normal turns from the face's across it", bounded.Value);
            }
        }
        // The face holds the whole piece (its path within the hold); that it holds none of it isn't shown for a patch
        return outcome with { Holds = true, CosLo = cosLo, CosHi = cosHi };
    }

    /// <summary>
    /// How far a face that doesn't hold all of a piece is turned from the loft wherever it may hold a point of it (decision
    /// 90204): a point the face holds is within the hold of it, and the piece's point within the gap of the path's, so
    /// its foot lies within the hold and the gap of the path, and (as for e, by the face's least stretch) its parameters
    /// within 2.2 (gap + hold) / σ_min of the path's. The face's normal over the path widened by that, against the
    /// loft's, gives the cosines a nearer face makes it give way by (a corner of patches, its neighbor square to the loft).
    /// Unknown (it stands) where the widened path meets too many cells.
    /// </summary>
    private static PieceOutcome TurnedBeside(PatchFace patch, in LoftOnPiece loft, double s0, double t0, in TaylorModel ds, in TaylorModel dt, double gap, double holds, double stretch, PieceOutcome held)
    {
        var m = 2.2 * (gap + holds) / stretch;
        var (ws, wt) = (ds.Widened(m), dt.Widened(m));
        if (Cells(patch, s0, t0, ws, wt) is not { } cells)
            return held;
        double cosLo = 1, cosHi = 0;
        var (llo, lhi) = loft.N.Dot(loft.N).Range();
        foreach (var (cu, cv) in cells)
        {
            if (CellModel(patch, cu, cv, s0, t0, ws, wt, second: false) is not { } first)
                return held;
            var normal = first.Ds.Cross(first.Dt);
            var facing = loft.N.Dot(normal);
            var (nlo, nhi) = normal.Dot(normal).Range();
            if (!(llo > 0 && nlo > 0))
                return held;
            cosLo = Math.Min(cosLo, facing.LeastAbs() / Math.Sqrt(lhi * nhi) * (1 - 1e-14));
            cosHi = Math.Max(cosHi, Math.Min(1, facing.MostAbs() / Math.Sqrt(llo * nlo) * (1 + 1e-14)));
        }
        return held with { CosLo = cosLo, CosHi = cosHi };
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
        var (us, _) = LoftBasis.DistinctKnots(patch.UBasis.Knots);
        var (vs, _) = LoftBasis.DistinctKnots(patch.VBasis.Knots);
        for (int i = 0; i + 1 < us.Length; i++)
            for (int j = 0; j + 1 < vs.Length; j++)
                if (us[i] >= patch.U0 && us[i + 1] <= patch.U1 && vs[j] >= patch.V0 && vs[j + 1] <= patch.V1)
                    boxes.Push((us[i], us[i + 1], vs[j], vs[j + 1], 0));
        var budget = 4096;
        while (boxes.Count > 0)
        {
            var (s0, s1, t0, t1, depth) = boxes.Pop();
            if (--budget < 0)
                return false;
            var (sc, tc) = ((s0 + s1) / 2, (t0 + t1) / 2);
            var ds = TaylorModel.Affine(0, (s1 - s0) / 2);
            var dt = TaylorModel.Constant(0).Widened((t1 - t0) / 2);
            if (CellModel(patch, patch.Cell(sc, true), patch.Cell(tc, false), sc, tc, ds, dt, second: false) is not { } cell)
                return false;
            var (x, y, z) = (cell.S.X.Range(), cell.S.Y.Range(), cell.S.Z.Range());
            if (x.Lo - holds > box.Hi.X || x.Hi + holds < box.Lo.X || y.Lo - holds > box.Hi.Y || y.Hi + holds < box.Lo.Y || z.Lo - holds > box.Hi.Z || z.Hi + holds < box.Lo.Z)
                continue;
            if (depth >= most)
                return false;
            var (sm, tm) = (sc, tc);
            boxes.Push((s0, sm, t0, tm, depth + 1));
            boxes.Push((sm, s1, t0, tm, depth + 1));
            boxes.Push((s0, sm, tm, t1, depth + 1));
            boxes.Push((sm, s1, tm, t1, depth + 1));
        }
        return true;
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
