// Kerf: freeform surfaces as exact rational Bézier patches, with bounds on their derivatives and normals, for the
// edge–face intersection (decision 3230).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// One rational Bézier patch of a surface, exactly: (N + 1) × (M + 1) poles taken from an <see cref="Anchor"/> near them
/// (row i along u, column j along v), positive weights, and the rectangle it covers in the surface's track space (the
/// surface's parameters where they are affine on the patch, else a parameter affine on each patch and C1 across them). Its
/// parts are cut from the whole patch's poles, so the rounding of a part is one cut's, however deep (as <see cref="Piece"/>).
/// </summary>
internal sealed class Patch
{
    private static readonly double[,] Binomials = MakeBinomials(64);

    private readonly Patch? _root;
    private readonly double _s0, _s1, _t0, _t1;
    private NormalInfo? _normal;
    private (bool, double)? _graph;

    internal Patch(Vec anchor, Vec[] poles, double[] weights, int n, int m, (double U0, double U1, double V0, double V1) track, double blur)
    {
        Anchor = anchor;
        Poles = poles;
        Weights = weights;
        N = n;
        M = m;
        (U0, U1, V0, V1) = track;
        Blur = blur;
        _s1 = 1;
        _t1 = 1;
        double scale = 0;
        foreach (Vec p in poles)
        {
            scale = Math.Max(scale, p.Size);
        }

        Scale = scale;
        Rational = weights.Any(w => w != weights[0]);
    }

    private Patch(Patch root, (double S0, double S1, double T0, double T1) range, Vec[] poles, double[] weights)
    {
        _root = root;
        (_s0, _s1, _t0, _t1) = range;
        Anchor = root.Anchor;
        Poles = poles;
        Weights = weights;
        N = root.N;
        M = root.M;
        U0 = root.U0 + (_s0 * (root.U1 - root.U0));
        U1 = _s1 >= 1 ? root.U1 : root.U0 + (_s1 * (root.U1 - root.U0));
        V0 = root.V0 + (_t0 * (root.V1 - root.V0));
        V1 = _t1 >= 1 ? root.V1 : root.V0 + (_t1 * (root.V1 - root.V0));
        Blur = root.Blur;
        Scale = root.Scale;
        Rational = root.Rational;
        RegionU = root.RegionU;
        RegionV = root.RegionV;
    }

    internal Vec Anchor { get; }

    /// <summary>The poles from <see cref="Anchor"/>, index i·(M + 1) + j.</summary>
    internal Vec[] Poles { get; }

    internal double[] Weights { get; }

    internal int N { get; }

    internal int M { get; }

    /// <summary>The track-space rectangle the patch covers.</summary>
    internal double U0 { get; }

    /// <inheritdoc cref="U0"/>
    internal double U1 { get; }

    /// <inheritdoc cref="U0"/>
    internal double V0 { get; }

    /// <inheritdoc cref="U0"/>
    internal double V1 { get; }

    /// <summary>How far, at most, the patch lies from the surface it stands for, by the rounding of its making.</summary>
    internal double Blur { get; }

    /// <summary>The largest pole's size, from the anchor, of the whole patch: the cuts' rounding is in proportion to it.</summary>
    internal double Scale { get; }

    internal bool Rational { get; }

    /// <summary>The surface's C1 region the patch lies in, along u and along v (C0 knot lines part regions).</summary>
    internal int RegionU { get; set; }

    /// <inheritdoc cref="RegionU"/>
    internal int RegionV { get; set; }

    internal Patch Root => _root ?? this;

    /// <summary>The box of the poles, in global coordinates (it holds the patch, the weights being positive).</summary>
    internal (Vec Min, Vec Max) Box()
    {
        Vec min = Poles[0], max = Poles[0];
        foreach (Vec p in Poles)
        {
            min = Vec.Min(min, p);
            max = Vec.Max(max, p);
        }

        return (Anchor + min, Anchor + max);
    }

    /// <summary>The part on [a0, a1] × [b0, b1] of its own parameters, cut from the whole patch's homogeneous poles.</summary>
    internal Patch Restricted(double a0, double a1, double b0, double b1)
    {
        Patch root = Root;
        double ds = _s1 - _s0, dt = _t1 - _t0;
        double s0 = a0 <= 0 ? _s0 : _s0 + (a0 * ds), s1 = a1 >= 1 ? _s1 : _s0 + (a1 * ds);
        double t0 = b0 <= 0 ? _t0 : _t0 + (b0 * dt), t1 = b1 >= 1 ? _t1 : _t0 + (b1 * dt);
        return root.Cut(s0, s1, t0, t1);
    }

    private Patch Cut(double s0, double s1, double t0, double t1)
    {
        int n = N, m = M, count = (n + 1) * (m + 1);
        var h = new double[4][];
        for (int c = 0; c < 4; c++)
        {
            h[c] = new double[count];
        }

        for (int k = 0; k < count; k++)
        {
            double w = Weights[k];
            h[0][k] = Poles[k].X * w;
            h[1][k] = Poles[k].Y * w;
            h[2][k] = Poles[k].Z * w;
            h[3][k] = w;
        }

        var line = new double[Math.Max(n, m) + 1];
        var scratch = new double[line.Length];
        for (int c = 0; c < 4; c++)
        {
            if (s0 > 0 || s1 < 1)
            {
                for (int j = 0; j <= m; j++)
                {
                    for (int i = 0; i <= n; i++)
                    {
                        line[i] = h[c][(i * (m + 1)) + j];
                    }

                    Restrict(line.AsSpan(0, n + 1), scratch, s0, s1);
                    for (int i = 0; i <= n; i++)
                    {
                        h[c][(i * (m + 1)) + j] = line[i];
                    }
                }
            }

            if (t0 > 0 || t1 < 1)
            {
                for (int i = 0; i <= n; i++)
                {
                    Restrict(h[c].AsSpan(i * (m + 1), m + 1), scratch, t0, t1);
                }
            }
        }

        var poles = new Vec[count];
        for (int k = 0; k < count; k++)
        {
            double w = h[3][k];
            poles[k] = new Vec(h[0][k] / w, h[1][k] / w, h[2][k] / w);
        }

        return new Patch(this, (s0, s1, t0, t1), poles, h[3]);
    }

    /// <summary>The coefficients of a polynomial on [0, 1] made those of its part on [a, b] (de Casteljau, in place).</summary>
    internal static void Restrict(Span<double> c, double[] scratch, double a, double b)
    {
        int n = c.Length - 1;
        Span<double> t = scratch.AsSpan(0, n + 1);
        if (b < 1)
        {
            c.CopyTo(t);
            for (int r = 1; r <= n; r++)
            {
                for (int k = 0; k <= n - r; k++)
                {
                    t[k] = ((1 - b) * t[k]) + (b * t[k + 1]);
                }

                c[r] = t[0];
            }
        }

        if (a > 0)
        {
            double x = b < 1 ? a / b : a;
            c.CopyTo(t);
            for (int r = 1; r <= n; r++)
            {
                for (int k = 0; k <= n - r; k++)
                {
                    t[k] = ((1 - x) * t[k]) + (x * t[k + 1]);
                }

                c[n - r] = t[n - r];
            }
        }
    }

    /// <summary>The point and its derivatives to the second at (s, t) of the patch's own parameters, from the anchor.</summary>
    internal void Evaluate(double s, double t, out Vec p, out Vec ps, out Vec pt, out Vec pss, out Vec pst, out Vec ptt)
    {
        Span<double> bs = stackalloc double[N + 1], s1 = stackalloc double[N + 1], s2 = stackalloc double[N + 1];
        Span<double> bt = stackalloc double[M + 1], t1 = stackalloc double[M + 1], t2 = stackalloc double[M + 1];
        Basis(N, s, bs, s1, s2);
        Basis(M, t, bt, t1, t2);
        Vec h = default, hs = default, ht = default, hss = default, hst = default, htt = default;
        double w = 0, ws = 0, wt = 0, wss = 0, wst = 0, wtt = 0;
        for (int i = 0; i <= N; i++)
        {
            for (int j = 0; j <= M; j++)
            {
                int k = (i * (M + 1)) + j;
                double wk = Weights[k];
                Vec hk = Poles[k] * wk;
                double a = bs[i] * bt[j], a_s = s1[i] * bt[j], a_t = bs[i] * t1[j];
                double a_ss = s2[i] * bt[j], a_st = s1[i] * t1[j], a_tt = bs[i] * t2[j];
                h += hk * a;
                hs += hk * a_s;
                ht += hk * a_t;
                hss += hk * a_ss;
                hst += hk * a_st;
                htt += hk * a_tt;
                w += wk * a;
                ws += wk * a_s;
                wt += wk * a_t;
                wss += wk * a_ss;
                wst += wk * a_st;
                wtt += wk * a_tt;
            }
        }

        double iw = 1 / w;
        p = h * iw;
        ps = (hs - (p * ws)) * iw;
        pt = (ht - (p * wt)) * iw;
        pss = (hss - (ps * (2 * ws)) - (p * wss)) * iw;
        pst = (hst - (pt * ws) - (ps * wt) - (p * wst)) * iw;
        ptt = (htt - (pt * (2 * wt)) - (p * wtt)) * iw;
    }

    // The Bernstein basis of degree n at s, and its first and second derivatives
    private static void Basis(int n, double s, Span<double> b, Span<double> d1, Span<double> d2)
    {
        Span<double> sp = stackalloc double[n + 1], cp = stackalloc double[n + 1];
        sp[0] = 1;
        cp[0] = 1;
        for (int k = 1; k <= n; k++)
        {
            sp[k] = sp[k - 1] * s;
            cp[k] = cp[k - 1] * (1 - s);
        }

        static double At(ReadOnlySpan<double> sp, ReadOnlySpan<double> cp, int d, int i) => i < 0 || i > d ? 0 : Binomials[d, i] * sp[i] * cp[d - i];
        for (int i = 0; i <= n; i++)
        {
            b[i] = At(sp, cp, n, i);
            d1[i] = n >= 1 ? n * (At(sp, cp, n - 1, i - 1) - At(sp, cp, n - 1, i)) : 0;
            d2[i] = n >= 2 ? n * (n - 1) * (At(sp, cp, n - 2, i - 2) - (2 * At(sp, cp, n - 2, i - 1)) + At(sp, cp, n - 2, i)) : 0;
        }
    }

    /// <summary>
    /// Bounds on the patch's derivatives over its own parameters, from the differences of its homogeneous poles (the hull
    /// holds a Bézier's derivatives): with H = w·(S − P₀₀), S_s = (H_s − w_s(S − P₀₀)) / w, S_ss = (H_ss − 2w_s S_s −
    /// w_ss(S − P₀₀)) / w, S_st = (H_st − w_s S_t − w_t S_s − w_st(S − P₀₀)) / w, and |S − P₀₀| at most the poles' reach.
    /// </summary>
    internal PatchBounds Bounds()
    {
        int n = N, m = M, cols = m + 1;
        Vec p0 = Poles[0];
        double reach = 0, wMin = double.MaxValue, wMax = 0;
        var h = new Vec[Poles.Length];
        for (int k = 0; k < Poles.Length; k++)
        {
            Vec d = Poles[k] - p0;
            reach = Math.Max(reach, d.Length);
            wMin = Math.Min(wMin, Weights[k]);
            wMax = Math.Max(wMax, Weights[k]);
            h[k] = d * Weights[k];
        }

        double hs = 0, ws = 0, ht = 0, wt = 0, hss = 0, wss = 0, htt = 0, wtt = 0, hst = 0, wst = 0;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                int k = (i * cols) + j;
                if (i < n)
                {
                    hs = Math.Max(hs, (h[k + cols] - h[k]).Length);
                    ws = Math.Max(ws, Math.Abs(Weights[k + cols] - Weights[k]));
                }

                if (j < m)
                {
                    ht = Math.Max(ht, (h[k + 1] - h[k]).Length);
                    wt = Math.Max(wt, Math.Abs(Weights[k + 1] - Weights[k]));
                }

                if (i + 1 < n)
                {
                    hss = Math.Max(hss, (h[k + (2 * cols)] - (h[k + cols] * 2) + h[k]).Length);
                    wss = Math.Max(wss, Math.Abs(Weights[k + (2 * cols)] - (2 * Weights[k + cols]) + Weights[k]));
                }

                if (j + 1 < m)
                {
                    htt = Math.Max(htt, (h[k + 2] - (h[k + 1] * 2) + h[k]).Length);
                    wtt = Math.Max(wtt, Math.Abs(Weights[k + 2] - (2 * Weights[k + 1]) + Weights[k]));
                }

                if (i < n && j < m)
                {
                    hst = Math.Max(hst, (h[k + cols + 1] - h[k + cols] - h[k + 1] + h[k]).Length);
                    wst = Math.Max(wst, Math.Abs(Weights[k + cols + 1] - Weights[k + cols] - Weights[k + 1] + Weights[k]));
                }
            }
        }

        hs *= n;
        ws *= n;
        ht *= m;
        wt *= m;
        hss *= n * (n - 1);
        wss *= n * (n - 1);
        htt *= m * (m - 1);
        wtt *= m * (m - 1);
        hst *= n * m;
        wst *= n * m;
        // Each figure a little up for the rounding of the differences themselves
        const double up = 1 + 1e-12;
        double su = up * (hs + (ws * reach)) / wMin, sv = up * (ht + (wt * reach)) / wMin;
        double suu = up * (hss + (2 * ws * su) + (wss * reach)) / wMin;
        double suv = up * (hst + (ws * sv) + (wt * su) + (wst * reach)) / wMin;
        double svv = up * (htt + (2 * wt * sv) + (wtt * reach)) / wMin;
        return new PatchBounds(reach, su, sv, suu, suv, svv, wMin, wMax);
    }

    /// <summary>
    /// The patch's normals: the polynomial D whose direction is S_s × S_t's (H the homogeneous poles from a pole,
    /// D = w·(H_s × H_t) + w_t·(H × H_s) + w_s·(H_t × H) = w³·(S_s × S_t); for a polynomial patch S_s × S_t itself), the cone
    /// holding its coefficients' directions (so every normal of the patch where D isn't nought), a lower bound on |S_s × S_t|,
    /// and bounds on D's derivatives (for an offset's normal). Coefficients exactly nought (a pole's degenerate row) hold no
    /// direction and are skipped; they leave the lower bound nought.
    /// </summary>
    internal NormalInfo Normal() => _normal ??= MakeNormal();

    private NormalInfo MakeNormal()
    {
        int n = N, m = M, cols = m + 1;
        if (n < 1 || m < 1)
        {
            return NormalInfo.None;
        }

        Vec[] d;
        double[] mag;
        int dn, dm;
        double divisor;
        Vec p0 = Poles[0];
        if (!Rational)
        {
            var ps = new Vec[n * cols];
            var pt = new Vec[(n + 1) * m];
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= m; j++)
                {
                    int k = (i * cols) + j;
                    if (i < n)
                    {
                        ps[(i * cols) + j] = (Poles[k + cols] - Poles[k]) * n;
                    }

                    if (j < m)
                    {
                        pt[(i * m) + j] = (Poles[k + 1] - Poles[k]) * m;
                    }
                }
            }

            (d, mag) = Cross(ps, Sizes(ps), n - 1, m, pt, Sizes(pt), n, m - 1);
            (dn, dm) = ((2 * n) - 1, (2 * m) - 1);
            divisor = 1;
        }
        else
        {
            var hh = new Vec[Poles.Length];
            for (int k = 0; k < Poles.Length; k++)
            {
                hh[k] = (Poles[k] - p0) * Weights[k];
            }

            var ws = new double[n * cols];
            var wt = new double[(n + 1) * m];
            double wMax = 0;
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= m; j++)
                {
                    int k = (i * cols) + j;
                    wMax = Math.Max(wMax, Weights[k]);
                    if (i < n)
                    {
                        ws[(i * cols) + j] = (Weights[k + cols] - Weights[k]) * n;
                    }

                    if (j < m)
                    {
                        wt[(i * m) + j] = (Weights[k + 1] - Weights[k]) * m;
                    }
                }
            }

            var (hs, hsm, ht, htm) = Steps(p0, n, m);
            var (a, am) = Times(Weights, n, m, Cross(hs, hsm, n - 1, m, ht, htm, n, m - 1), (2 * n) - 1, (2 * m) - 1);
            var (b, bm) = Times(wt, n, m - 1, Cross(hh, Sizes(hh), n, m, hs, hsm, n - 1, m), (2 * n) - 1, 2 * m);
            var (c, cm) = Times(ws, n - 1, m, Cross(ht, htm, n, m - 1, hh, Sizes(hh), n, m), 2 * n, (2 * m) - 1);
            d = new Vec[a.Length];
            mag = new double[a.Length];
            for (int k = 0; k < a.Length; k++)
            {
                d[k] = a[k] + b[k] + c[k];
                mag[k] = am[k] + bm[k] + cm[k];
            }

            (dn, dm) = ((3 * n) - 1, (3 * m) - 1);
            divisor = wMax * wMax * wMax;
        }

        // Each coefficient's rounding: a few units for each of its terms, of their magnitudes (and of the differences of
        // the poles they were made from, counted in the same magnitudes)
        double gamma = 16 * (dn + dm + 8) * Bernstein.Unit;
        Vec sum = default;
        foreach (Vec v in d)
        {
            sum += v;
        }

        double length = sum.Length;
        if (!(length > 0))
        {
            return NormalInfo.None;
        }

        Vec axis = sum * (1 / length);
        double cosMin = 1, dMin = double.MaxValue, largest = 0, dropped = 0;
        bool zero = false, rounded = false;
        int counted = 0;
        foreach (Vec v in d)
        {
            largest = Math.Max(largest, v.Length);
        }

        for (int k = 0; k < d.Length; k++)
        {
            Vec v = d[k];
            if (v.X == 0 && v.Y == 0 && v.Z == 0 && mag[k] == 0)
            {
                zero = true;
                continue;
            }

            double along = axis.Dot(v), size = v.Length, e = gamma * mag[k];
            if (size <= e || size <= 1e-10 * largest)
            {
                // Nought within its rounding: a pole's, whose equal poles come out a few units of their coordinates apart
                // (in a part cut from the patch, or as given: a revolved semicircle's first pole), so its terms' own
                // magnitudes don't bound it, and beside the largest coefficient it is rounding. As an exact nought, it says
                // nothing of the normals' directions (review 5's M3, where a pole's parts were otherwise never one sheet).
                // How large beside the largest is kept, so the band can tell whether it could turn the normals by more than
                // its tolerance allows (review 6's N1)
                // Its true size is at most size + e (review 11's P2: one dropped by its own rounding was not counted)
                dropped = Math.Max(dropped, (size + e) / largest);

                // Not an exact nought: its true value (within e of this one) can point anywhere, and where it rules, near
                // a corner, so can the normal: the cone doesn't hold there (review 11's P2)
                rounded = true;
                zero = true;
                continue;
            }

            counted++;
            if (!(along > e))
            {
                return NormalInfo.None;
            }

            // The cone holds every direction within the coefficient's rounding of it
            cosMin = Math.Min(cosMin, (along - e) / (size + e));
            dMin = Math.Min(dMin, along - e);
        }

        if (counted == 0)
        {
            return NormalInfo.None;
        }

        if (zero)
        {
            dMin = 0;
        }

        int dc = dm + 1;
        double dS = 0, dT = 0, dSS = 0, dST = 0, dTT = 0, aS = 0, aT = 0, eMax = 0;
        for (int i = 0; i <= dn; i++)
        {
            for (int j = 0; j <= dm; j++)
            {
                int k = (i * dc) + j;
                eMax = Math.Max(eMax, gamma * mag[k]);
                if (i < dn)
                {
                    Vec step = d[k + dc] - d[k];
                    dS = Math.Max(dS, step.Length);
                    aS = Math.Max(aS, axis.Cross(step).Length);
                }

                if (j < dm)
                {
                    Vec step = d[k + 1] - d[k];
                    dT = Math.Max(dT, step.Length);
                    aT = Math.Max(aT, axis.Cross(step).Length);
                }

                if (i + 1 < dn)
                {
                    dSS = Math.Max(dSS, (d[k + (2 * dc)] - (d[k + dc] * 2) + d[k]).Length);
                }

                if (j + 1 < dm)
                {
                    dTT = Math.Max(dTT, (d[k + 2] - (d[k + 1] * 2) + d[k]).Length);
                }

                if (i < dn && j < dm)
                {
                    dST = Math.Max(dST, (d[k + dc + 1] - d[k + dc] - d[k + 1] + d[k]).Length);
                }
            }
        }

        const double up = 1 + 1e-12;
        // The cone a little wider for the rounding (the coefficients' own, against the smallest's size)
        double cosHalf = Math.Max(-1, cosMin - 1e-12);
        // The true coefficients' steps: each coefficient is within eMax of the one computed, so a step within 2·eMax of its
        // computed one, and a second difference (three coefficients, weights 1, 2, 1; or four, a twist) within 4·eMax (review
        // 10's N1 and P1: D's derivatives were bounded by the computed steps alone, and exact arithmetic over a reweighted
        // sphere's tiny parts found |D_s| up to 1.2e-5 of itself above that; most of it was the steps of hh rounded beyond
        // eMax, now made so that they aren't (Steps), after which exact arithmetic over the same 1,800 parts finds every
        // corner coefficient within 0.014·eMax; a second difference's own evaluation, rounded against the coefficients' sizes,
        // adds under 3u·max mag, about 0.02·eMax, within γ's slack: review 11's N1)
        double rS = dS + (2 * eMax), rT = dT + (2 * eMax);
        // The tangential parts of D_s and D_t, |N × D_e| (review 9's S1′): N is within the cone, so |N − axis| ≤ √(2(1 − cos
        // half)), and axis × D_e is a polynomial whose coefficients are axis × D_e's, each a step of D's coefficients, each
        // within its rounding (so two roundings a step) and the cross product's own (a few units of the step's size); the
        // chord's term is taken on the true steps, rS and rT, and so is the cap, |D_e| itself
        double chord = Math.Sqrt(2 * (1 - cosHalf));
        double ts = up * dn * (aS + (2 * eMax) + (8 * Bernstein.Unit * dS) + (chord * rS));
        double tt = up * dm * (aT + (2 * eMax) + (8 * Bernstein.Unit * dT) + (chord * rT));
        double ds = up * rS * dn, dt = up * rT * dm;
        return new NormalInfo(true, axis, cosHalf, dMin, dMin / divisor, ds, dt, up * (dSS + (4 * eMax)) * dn * (dn - 1), up * (dST + (4 * eMax)) * dn * dm,
            up * (dTT + (4 * eMax)) * dm * (dm - 1))
        {
            Dropped = dropped,
            Held = !rounded,
            Ts = Math.Min(ts, ds),
            Tt = Math.Min(tt, dt),
        };
    }

    /// <summary>
    /// Whether the patch lies one to one over the plane square to its normal cone's axis (review 6's S2): with its normals
    /// within a right angle of the axis, it is then one sheet over that plane, which a patch can fail to be with every normal
    /// so (a ramp wound round the axis lies over itself). Shown by the tangents' cones in that plane: S_s's and S_t's
    /// coefficients projected there lie in cones C_s and C_t, and where ±C_s and ±C_t share no direction no two places
    /// differ by a nought sum (the difference of two places is a step along s, a positive sum of S_s's coefficients, then
    /// one along t). Coefficients nought within rounding (a pole's row) add nothing and are skipped, as for the normals.
    /// False where the normals have no cone within a right angle of their axis.
    /// </summary>
    internal (bool OneToOne, double Dropped) Graph() => _graph ??= MakeGraph();

    private (bool OneToOne, double Dropped) MakeGraph()
    {
        NormalInfo cone = Normal();
        if (!cone.Valid || !(cone.CosHalf > 0) || N < 1 || M < 1)
        {
            return (false, 0);
        }

        var (su, sv, sn, sm, tn, tm) = TangentNets();
        Vec axis = cone.Axis;
        var cs = Cone2(su, axis, 16 * (sn + sm + 8) * Bernstein.Unit);
        var ct = Cone2(sv, axis, 16 * (tn + tm + 8) * Bernstein.Unit);
        if (cs is not var (ds, hs2, drs) || ct is not var (dt, ht2, drt))
        {
            return (false, 0);
        }

        // The lines of the two cones' middles apart by more than their half-angles together: ±C_s and ±C_t share nothing
        double between = Math.Acos(Math.Min(1, Math.Abs(ds.Dot(dt))));
        return (hs2 + ht2 + 1e-9 < between, Math.Max(drs, drt));
    }

    /// <summary>
    /// The nets of the tangents S_s and S_t over the patch's own parameters, each coefficient with the magnitude its rounding
    /// is counted against, and their degrees (s, t): a polynomial patch's are S_s and S_t themselves; a rational patch's are
    /// w²·S_s = H_s·w − H·w_s and w²·S_t (H the homogeneous poles from the first pole), a positive factor common to both, so
    /// they hold the tangents' directions and, at each place, the tangents up to that one factor. Needs N, M at least 1.
    /// </summary>
    internal ((Vec[] Net, double[] Magnitude) S, (Vec[] Net, double[] Magnitude) T, int SN, int SM, int TN, int TM) TangentNets()
    {
        int n = N, m = M, cols = m + 1;
        (Vec[] Net, double[] Magnitude) su, sv;
        int sn, sm, tn, tm;
        if (!Rational)
        {
            var ps = new Vec[n * cols];
            var ms = new double[n * cols];
            var pt = new Vec[(n + 1) * m];
            var mt = new double[(n + 1) * m];
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= m; j++)
                {
                    int k = (i * cols) + j;
                    if (i < n)
                    {
                        ps[(i * cols) + j] = (Poles[k + cols] - Poles[k]) * n;
                        ms[(i * cols) + j] = (Poles[k + cols].Length + Poles[k].Length) * n;
                    }

                    if (j < m)
                    {
                        pt[(i * m) + j] = (Poles[k + 1] - Poles[k]) * m;
                        mt[(i * m) + j] = (Poles[k + 1].Length + Poles[k].Length) * m;
                    }
                }
            }

            (su, sv) = ((ps, ms), (pt, mt));
            (sn, sm, tn, tm) = (n - 1, m, n, m - 1);
        }
        else
        {
            // S_s = (H_s·w − H·w_s) / w², its direction the numerator's (H from the first pole, as for the normals)
            Vec p0 = Poles[0];
            var hh = new Vec[Poles.Length];
            for (int k = 0; k < Poles.Length; k++)
            {
                hh[k] = (Poles[k] - p0) * Weights[k];
            }

            var ws = new double[n * cols];
            var wt = new double[(n + 1) * m];
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= m; j++)
                {
                    int k = (i * cols) + j;
                    if (i < n)
                    {
                        ws[(i * cols) + j] = (Weights[k + cols] - Weights[k]) * n;
                    }

                    if (j < m)
                    {
                        wt[(i * m) + j] = (Weights[k + 1] - Weights[k]) * m;
                    }
                }
            }

            var (hs, hsm, ht, htm) = Steps(p0, n, m);
            su = Less(Times(Weights, n, m, (hs, hsm), n - 1, m), Times(ws, n - 1, m, (hh, Sizes(hh)), n, m));
            sv = Less(Times(Weights, n, m, (ht, htm), n, m - 1), Times(wt, n, m - 1, (hh, Sizes(hh)), n, m));
            (sn, sm, tn, tm) = ((2 * n) - 1, 2 * m, 2 * n, (2 * m) - 1);
        }

        return (su, sv, sn, sm, tn, tm);
    }

    private static (Vec[] Net, double[] Magnitude) Less((Vec[] Net, double[] Magnitude) a, (Vec[] Net, double[] Magnitude) b)
    {
        var r = new Vec[a.Net.Length];
        var mr = new double[a.Net.Length];
        for (int k = 0; k < r.Length; k++)
        {
            r[k] = a.Net[k] - b.Net[k];
            mr[k] = a.Magnitude[k] + b.Magnitude[k];
        }

        return (r, mr);
    }

    // The cone in the plane square to the axis holding a tangent net's coefficients there (and every direction within each
    // one's rounding): its middle and half-angle, and how large beside the largest are those taken as nought; null where
    // they lie in no open half-plane or one comes within its rounding of the axis
    private static (Vec Middle, double Half, double Dropped)? Cone2((Vec[] Net, double[] Magnitude) net, Vec axis, double gamma)
    {
        double largest = 0;
        foreach (Vec v in net.Net)
        {
            largest = Math.Max(largest, v.Length);
        }

        Vec sum = default;
        double dropped = 0;
        var kept = new List<(Vec Q, double E)>();
        for (int k = 0; k < net.Net.Length; k++)
        {
            Vec v = net.Net[k];
            double size = v.Length, e = gamma * net.Magnitude[k];
            if (size <= e || size <= 1e-10 * largest)
            {
                // Its true size is at most size + e (review 11's P2: one dropped by its own rounding was not counted)
                dropped = Math.Max(dropped, (size + e) / largest);

                continue;
            }

            Vec q = v - (axis * axis.Dot(v));
            double length = q.Length;
            if (!(length > e))
            {
                return null;
            }

            sum += q * (1 / length);
            kept.Add((q, e));
        }

        double total = sum.Length;
        if (kept.Count == 0 || !(total > 1e-9 * kept.Count))
        {
            return null;
        }

        Vec middle = sum * (1 / total);
        double cosMin = 1;
        foreach (var (q, e) in kept)
        {
            double along = middle.Dot(q);
            if (!(along > e))
            {
                return null;
            }

            cosMin = Math.Min(cosMin, (along - e) / (q.Length + e));
        }

        return (middle, Math.Acos(Math.Clamp(cosMin, -1, 1)), dropped);
    }

    private static double[] Sizes(Vec[] v) => [.. v.Select(x => x.Length)];

    // The steps of the weighted poles hh = (P − p0)·w, along s then t, times the degree, and the magnitudes they are rounded
    // against. Each is w₁(P₁ − P₀) + (w₁ − w₀)(P₀ − p0), not hh₁ − hh₀: that difference keeps hh's own rounding, against
    // its size, however small the step comes out (review 10's P1: on a sphere's thin parts the steps' rounding, against
    // their size, came to some hundreds of times the coefficients' allowance, and D's derivatives were bounded too low;
    // counted against hh's size instead, thin parts of a degree-7 sphere with weights 1/√2 to 64 were all refused at
    // scale 1e4)
    private (Vec[] S, double[] SM, Vec[] T, double[] TM) Steps(Vec p0, int n, int m)
    {
        int cols = m + 1;
        var s = new Vec[n * cols];
        var sm = new double[s.Length];
        var t = new Vec[(n + 1) * m];
        var tm = new double[t.Length];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                int k = (i * cols) + j;
                Vec from = Poles[k] - p0;
                if (i < n)
                {
                    Vec step = Poles[k + cols] - Poles[k];
                    double dw = Weights[k + cols] - Weights[k];
                    s[(i * cols) + j] = ((step * Weights[k + cols]) + (from * dw)) * n;
                    sm[(i * cols) + j] = ((step.Length * Weights[k + cols]) + (from.Length * Math.Abs(dw))) * n;
                }

                if (j < m)
                {
                    Vec step = Poles[k + 1] - Poles[k];
                    double dw = Weights[k + 1] - Weights[k];
                    t[(i * m) + j] = ((step * Weights[k + 1]) + (from * dw)) * m;
                    tm[(i * m) + j] = ((step.Length * Weights[k + 1]) + (from.Length * Math.Abs(dw))) * m;
                }
            }
        }

        return (s, sm, t, tm);
    }

    // The product net of two vector nets by the cross product, and the net of the products of their magnitudes
    private static (Vec[] Net, double[] Magnitude) Cross(Vec[] a, double[] ma, int an, int am, Vec[] b, double[] mb, int bn, int bm)
    {
        int rn = an + bn, rm = am + bm;
        var r = new Vec[(rn + 1) * (rm + 1)];
        var mr = new double[r.Length];
        for (int i1 = 0; i1 <= an; i1++)
        {
            for (int i2 = 0; i2 <= bn; i2++)
            {
                double fu = Binomials[an, i1] * Binomials[bn, i2] / Binomials[rn, i1 + i2];
                for (int j1 = 0; j1 <= am; j1++)
                {
                    int ka = (i1 * (am + 1)) + j1;
                    Vec x = a[ka];
                    for (int j2 = 0; j2 <= bm; j2++)
                    {
                        double f = fu * Binomials[am, j1] * Binomials[bm, j2] / Binomials[rm, j1 + j2];
                        int k = ((i1 + i2) * (rm + 1)) + j1 + j2, kb = (i2 * (bm + 1)) + j2;
                        r[k] += x.Cross(b[kb]) * f;
                        mr[k] += ma[ka] * mb[kb] * f;
                    }
                }
            }
        }

        return (r, mr);
    }

    private static (Vec[] Net, double[] Magnitude) Times(double[] a, int an, int am, (Vec[] Net, double[] Magnitude) b, int bn, int bm)
    {
        int rn = an + bn, rm = am + bm;
        var r = new Vec[(rn + 1) * (rm + 1)];
        var mr = new double[r.Length];
        for (int i1 = 0; i1 <= an; i1++)
        {
            for (int i2 = 0; i2 <= bn; i2++)
            {
                double fu = Binomials[an, i1] * Binomials[bn, i2] / Binomials[rn, i1 + i2];
                for (int j1 = 0; j1 <= am; j1++)
                {
                    double x = a[(i1 * (am + 1)) + j1];
                    for (int j2 = 0; j2 <= bm; j2++)
                    {
                        double f = fu * Binomials[am, j1] * Binomials[bm, j2] / Binomials[rm, j1 + j2];
                        int k = ((i1 + i2) * (rm + 1)) + j1 + j2, kb = (i2 * (bm + 1)) + j2;
                        r[k] += b.Net[kb] * (x * f);
                        mr[k] += Math.Abs(x) * b.Magnitude[kb] * f;
                    }
                }
            }
        }

        return (r, mr);
    }

    private static double[,] MakeBinomials(int size)
    {
        var c = new double[size, size];
        for (int n = 0; n < size; n++)
        {
            c[n, 0] = 1;
            for (int k = 1; k <= n; k++)
            {
                c[n, k] = c[n - 1, k - 1] + (k < n ? c[n - 1, k] : 0);
            }
        }

        return c;
    }
}

/// <summary>Bounds over a patch's own parameters: the poles' reach from the first, the first and second derivatives'
/// lengths, and the weights' range.</summary>
internal readonly record struct PatchBounds(double Reach, double Su, double Sv, double Suu, double Suv, double Svv, double WMin, double WMax);

/// <summary>
/// A patch's normal cone and the bounds an offset needs (see <see cref="Patch.Normal"/>): <see cref="Valid"/> false where
/// the coefficients' directions lie in no open half-space (then nothing is said of the normals).
/// </summary>
internal sealed record NormalInfo(bool Valid, Vec Axis, double CosHalf, double DMin, double CrossMin, double Ds, double Dt, double Dss, double Dst, double Dtt)
{
    /// <summary>The largest coefficient taken as nought beside the largest (not by its own rounding), over the largest's
    /// size: where it alone isn't nought, within about this share of the patch's size of a corner, the normal may leave the
    /// cone (review 6's N1).</summary>
    internal double Dropped { get; init; }

    /// <summary>Whether the cone holds every normal of the part: no coefficient was taken as nought but exact noughts (an
    /// exact nought adds nothing to D, a sum of the others with weights not negative, so the normal stays within their
    /// cone). False where one was taken as nought within its rounding: its true value, within that rounding of the one
    /// computed, may point anywhere, and so may the normal near the corner it rules (review 11's P2). Then its true size is
    /// counted in <see cref="Dropped"/>, and the band reads the cone for a side (one sheet, `Monotone`) only where that
    /// share of the part's size is under a hundredth of the tolerance (review 6's N1 rule); <see cref="DMin"/> is nought, so
    /// <see cref="Ts"/> and <see cref="Tt"/> are not read. An offset's cell box still takes the cone (decision 3230: the
    /// coordinator's ruling is asked). <see cref="Ds"/>, <see cref="Dt"/> and the second-derivative bounds take every
    /// coefficient, dropped or not, and hold either way.</summary>
    internal bool Held { get; init; }

    /// <summary>Bounds on the tangential parts of D's derivatives, |N × D_s| and |N × D_t| over the patch, N the unit normal
    /// (so |N_s| ≤ Ts / |D|, where Ds / |D| counts D's change of length too); at most Ds and Dt. All of these allow for each
    /// coefficient's rounding. The cone, Ts and Tt hold only where <see cref="DMin"/> is above nought (exact arithmetic finds
    /// Ts and Tt up to 10 times too small where it is nought, review 11's P2); see <see cref="Held"/>.</summary>
    internal double Ts { get; init; }

    internal double Tt { get; init; }

    internal static NormalInfo None { get; } = new(false, default, -1, 0, 0, 0, 0, 0, 0, 0);
}
