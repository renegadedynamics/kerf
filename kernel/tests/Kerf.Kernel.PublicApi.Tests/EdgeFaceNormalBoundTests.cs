// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using System.Reflection;
using Kerf.Measurement;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The bounds a freeform patch's normal cone gives an offset (decision 89608, step 7): over random parts of rational
/// patches, D = w³·S_s × S_t and its derivatives worked out in exact rational arithmetic from the part's own poles and
/// weights, never above <c>NormalInfo.Ts</c>/<c>Tt</c> (|N × D_e|) or <c>Ds</c>/<c>Dt</c> (|D_e|). Review 10's check: on a
/// reweighted sphere's tiny parts |D_e| was up to 1.2e-5 of itself above Ds, the steps' rounding not counted.
/// The internals are read by reflection, as the review did.
/// </summary>
public class EdgeFaceNormalBoundTests
{
    private static readonly Assembly Algorithms = typeof(MeetingOptions).Assembly;
    private static readonly Type VecType = Algorithms.GetType("Kerf.Engine.Intersection.EdgeFace.Vec", throwOnError: true)!;
    private static readonly Type PatchType = Algorithms.GetType("Kerf.Engine.Intersection.EdgeFace.Patch", throwOnError: true)!;
    private const BindingFlags Inner = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;

    public static TheoryData<string> Families => ["sphere-octant", "semicircle-rho4", "semicircle-rho0.2-5", "semicircle-rho10-0.1", "torus-inner", "random33", "random44",
        "pole-last-1e-9", "pole-last-1e-12", "pole-last-0"];

    [Theory]
    [MemberData(nameof(Families))]
    public void A_rational_patchs_normal_bounds_hold_in_exact_arithmetic_over_random_parts(string family)
    {
        var (poles, weights, n, m) = Family(family);
        object root = MakePatch(poles, weights, n, m);
        MethodInfo restricted = PatchType.GetMethod("Restricted", Inner)!, normal = PatchType.GetMethod("Normal", Inner)!;
        var rng = new Random(family.Sum(c => (int)c));
        int valid = 0;
        for (int it = 0; it < 60; it++)
        {
            // Parts 1 to 1e-6 wide, up to ten times longer one way, many within 1e-12 of an edge, at either end (review 10's
            // and 11's: the pole-last families' pole is at the far end)
            double size = Math.Min(1, Math.Pow(10, -6 * rng.NextDouble())), size2 = Math.Min(1, size * Math.Pow(10, 2 * (rng.NextDouble() - 0.5)));
            double a0 = rng.Next(4) == 0 ? Math.Pow(10, -12 * rng.NextDouble()) * (1 - size)
                : rng.Next(4) == 0 ? (1 - size) * (1 - Math.Pow(10, -12 * rng.NextDouble())) : rng.NextDouble() * (1 - size);
            double b0 = rng.Next(3) == 0 ? Math.Pow(10, -12 * rng.NextDouble()) * (1 - size2)
                : rng.Next(3) == 0 ? (1 - size2) * (1 - Math.Pow(10, -12 * rng.NextDouble())) : rng.NextDouble() * (1 - size2);
            object part = restricted.Invoke(root, [a0, a0 + size, b0, b0 + size2])!;
            object info = normal.Invoke(part, null)!;
            if (!(bool)Get(info, "Valid"))
            {
                continue;
            }

            valid++;
            double ts = (double)Get(info, "Ts"), tt = (double)Get(info, "Tt"), ds = (double)Get(info, "Ds"), dt = (double)Get(info, "Dt");
            double dss = (double)Get(info, "Dss"), dst = (double)Get(info, "Dst"), dtt = (double)Get(info, "Dtt"), dMin = (double)Get(info, "DMin");
            bool held = (bool)Get(info, "Held");
            var partPoles = ((Array)Get(part, "Poles")).Cast<object>().Select(Coordinates).ToArray();
            var partWeights = (double[])Get(part, "Weights");
            string part0 = $"{family} part [{a0:G17}, +{size:G3}] x [{b0:G17}, +{size2:G3}]";

            // The hull claims themselves (review 11's S1), on D's exact Bézier coefficients: Ds ≥ dn·max |Δ_s d|, Dss ≥
            // dn(dn − 1)·max |Δ²_ss d|, Dst ≥ dn·dm·max |Δ_st d|, and along t likewise; squared to stay exact
            var (coefficients, dn, dm) = Coefficients(partPoles, partWeights, n, m);
            var (mS, mT, mSS, mST, mTT) = Differences(coefficients, dn, dm);
            Assert.True(mS * Q.Of(dn * dn) <= Q.Of(ds) * Q.Of(ds), $"hull: dn·max|Δs d| above Ds: {part0}");
            Assert.True(mT * Q.Of(dm * dm) <= Q.Of(dt) * Q.Of(dt), $"hull: dm·max|Δt d| above Dt: {part0}");
            Assert.True(mSS * Q.Of(Math.Pow(dn * (dn - 1), 2)) <= Q.Of(dss) * Q.Of(dss), $"hull: dn(dn-1)·max|Δss d| above Dss: {part0}");
            Assert.True(mST * Q.Of(Math.Pow(dn * dm, 2)) <= Q.Of(dst) * Q.Of(dst), $"hull: dn·dm·max|Δst d| above Dst: {part0}");
            Assert.True(mTT * Q.Of(Math.Pow(dm * (dm - 1), 2)) <= Q.Of(dtt) * Q.Of(dtt), $"hull: dm(dm-1)·max|Δtt d| above Dtt: {part0}");
            double[] axis = Coordinates(Get(info, "Axis"));
            double cosHalf = (double)Get(info, "CosHalf");
            foreach (var (s, t) in new[] { (0, 0), (0, 2), (2, 0), (2, 2), (1, 1), (0, 1), (1, 0) })
            {
                var (d, dS, dT) = Exact(partPoles, partWeights, n, m, new Q(s, 2), new Q(t, 2));
                Q length2 = Dot(d, d);
                if (length2.N.IsZero)
                {
                    continue;
                }

                // |D × D_e| / |D| ≤ Te and |D_e| ≤ De, squared to stay exact
                string at = $"{family} part [{a0:G17}, +{size:G3}] x [{b0:G17}, +{size2:G3}] at ({s}/2, {t}/2)";
                // Ts and Tt, and the cone, hold only where no coefficient was dropped within its rounding (review 11's P2)
                if (dMin > 0)
                {
                    Assert.True(Dot(Cross(d, dS), Cross(d, dS)) <= Q.Of(ts) * Q.Of(ts) * length2, $"|N x D_s| above Ts: {at}");
                    Assert.True(Dot(Cross(d, dT), Cross(d, dT)) <= Q.Of(tt) * Q.Of(tt) * length2, $"|N x D_t| above Tt: {at}");
                }

                if (held)
                {
                    Assert.True(InCone(d, axis, cosHalf), $"normal outside a held cone: {at}");
                }

                Assert.True(Dot(dS, dS) <= Q.Of(ds) * Q.Of(ds), $"|D_s| above Ds: {at}");
                Assert.True(Dot(dT, dT) <= Q.Of(dt) * Q.Of(dt), $"|D_t| above Dt: {at}");
            }
        }

        Assert.True(valid >= 40, $"only {valid} of 60 parts had a normal cone");
    }

    /// <summary>
    /// Review 11's P2: where a coefficient of D is nought only within its rounding, its true value can point anywhere, and so
    /// can the normal near the corner it rules. On the reviewer's part of the e⁶/e⁻⁶ semicircle sphere at scale 1e-6
    /// (nb2's <c>semi-rho403-0.00248</c>) the exact normal leaves the cone; the cone is marked not held, and the coefficient's
    /// true size (its computed size plus its rounding) is counted in <c>Dropped</c>, which before stayed nought.
    /// </summary>
    [Fact]
    public void A_part_with_a_coefficient_nought_only_within_its_rounding_counts_its_true_size_as_dropped()
    {
        var (poles, weights, n, m) = Family("semicircle-e6");
        object root = MakePatch(poles.Select(q => q.Select(c => c * 1e-6).ToArray()).ToArray(), weights, n, m);
        double a0 = 0.30801033146999135, a1 = 0.18871603788878888, b0 = 0.76740461232143964, b1 = 0.23259538767700499;
        object part = PatchType.GetMethod("Restricted", Inner)!.Invoke(root, [a0, a0 + a1, b0, b0 + b1])!;
        object info = PatchType.GetMethod("Normal", Inner)!.Invoke(part, null)!;
        Assert.True((bool)Get(info, "Valid"));
        Assert.Equal(0.0, (double)Get(info, "DMin"));
        Assert.False((bool)Get(info, "Held"));
        // The coefficient's true share of the largest is now counted (it was nought), so the band takes the part as one sheet,
        // or as Monotone, only where that share of the part's size is under a hundredth of the tolerance (Negligible)
        Assert.True((double)Get(info, "Dropped") > 0);

        // Why: the exact normal somewhere on the part lies outside the cone (so a reader trusting it would be wrong)
        var partPoles = ((Array)Get(part, "Poles")).Cast<object>().Select(Coordinates).ToArray();
        var partWeights = (double[])Get(part, "Weights");
        double[] axis = Coordinates(Get(info, "Axis"));
        double cosHalf = (double)Get(info, "CosHalf");
        bool outside = false;
        for (int s = 0; s <= 2 && !outside; s++)
        {
            for (int t = 0; t <= 2 && !outside; t++)
            {
                var (d, _, _) = Exact(partPoles, partWeights, n, m, new Q(s, 2), new Q(t, 2));
                outside = !Dot(d, d).N.IsZero && !InCone(d, axis, cosHalf);
            }
        }

        Assert.True(outside, "the exact normal stayed within the cone on review 11's part");
    }

    // Whether D lies within the cone about the axis of half-angle acos(cosHalf), exactly (cosHalf ≥ 0 taken as given)
    private static bool InCone(Q[] d, double[] axis, double cosHalf)
    {
        Q along = Dot(d, [Q.Of(axis[0]), Q.Of(axis[1]), Q.Of(axis[2])]);
        Q a2 = Dot([Q.Of(axis[0]), Q.Of(axis[1]), Q.Of(axis[2])], [Q.Of(axis[0]), Q.Of(axis[1]), Q.Of(axis[2])]);
        if (cosHalf <= 0)
        {
            return along >= Q.Zero || cosHalf < 0;
        }

        // along ≥ cosHalf·|D|·|axis|, both sides not negative
        return along >= Q.Zero && along * along >= Q.Of(cosHalf) * Q.Of(cosHalf) * Dot(d, d) * a2;
    }

    // D's exact Bézier coefficients from the part's poles and weights, by the same product formulas as the code (nb2's
    // Coeffs): D = W·(H_s × H_t) + W_t·(H × H_s) + W_s·(H_t × H), degree 3n − 1 by 3m − 1
    private static (Q[][] D, int Dn, int Dm) Coefficients(double[][] p, double[] weights, int n, int m)
    {
        int cols = m + 1;
        Q[] w = weights.Select(Q.Of).ToArray();
        var hh = new Q[p.Length][];
        for (int k = 0; k < p.Length; k++)
        {
            hh[k] = Scale(w[k], [Q.Of(p[k][0]) - Q.Of(p[0][0]), Q.Of(p[k][1]) - Q.Of(p[0][1]), Q.Of(p[k][2]) - Q.Of(p[0][2])]);
        }

        var hs = new Q[n * cols][];
        var ws = new Q[n * cols];
        var ht = new Q[(n + 1) * m][];
        var wt = new Q[(n + 1) * m];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                int k = (i * cols) + j;
                if (i < n)
                {
                    hs[(i * cols) + j] = Scale(new Q(n, 1), Sum(hh[k + cols], Scale(new Q(-1, 1), hh[k])));
                    ws[(i * cols) + j] = new Q(n, 1) * (w[k + cols] - w[k]);
                }

                if (j < m)
                {
                    ht[(i * m) + j] = Scale(new Q(m, 1), Sum(hh[k + 1], Scale(new Q(-1, 1), hh[k])));
                    wt[(i * m) + j] = new Q(m, 1) * (w[k + 1] - w[k]);
                }
            }
        }

        var a = Product(w, n, m, Product(hs, n - 1, m, ht, n, m - 1), (2 * n) - 1, (2 * m) - 1);
        var b = Product(wt, n, m - 1, Product(hh, n, m, hs, n - 1, m), (2 * n) - 1, 2 * m);
        var c = Product(ws, n - 1, m, Product(ht, n, m - 1, hh, n, m), 2 * n, (2 * m) - 1);
        var d = new Q[a.Length][];
        for (int k = 0; k < a.Length; k++)
        {
            d[k] = Sum(a[k], b[k], c[k]);
        }

        return (d, (3 * n) - 1, (3 * m) - 1);
    }

    // The largest squared first and second differences of a net (along s, t; ss, st, tt)
    private static (Q S, Q T, Q SS, Q ST, Q TT) Differences(Q[][] d, int dn, int dm)
    {
        Q mS = Q.Zero, mT = Q.Zero, mSS = Q.Zero, mST = Q.Zero, mTT = Q.Zero;
        Q minus = new(-1, 1), minus2 = new(-2, 1);
        int dc = dm + 1;
        for (int i = 0; i <= dn; i++)
        {
            for (int j = 0; j <= dm; j++)
            {
                int k = (i * dc) + j;
                if (i < dn)
                {
                    mS = Max(mS, Square(Sum(d[k + dc], Scale(minus, d[k]))));
                }

                if (j < dm)
                {
                    mT = Max(mT, Square(Sum(d[k + 1], Scale(minus, d[k]))));
                }

                if (i + 1 < dn)
                {
                    mSS = Max(mSS, Square(Sum(d[k + (2 * dc)], Scale(minus2, d[k + dc]), d[k])));
                }

                if (j + 1 < dm)
                {
                    mTT = Max(mTT, Square(Sum(d[k + 2], Scale(minus2, d[k + 1]), d[k])));
                }

                if (i < dn && j < dm)
                {
                    mST = Max(mST, Square(Sum(d[k + dc + 1], Scale(minus, d[k + dc]), Scale(minus, d[k + 1]), d[k])));
                }
            }
        }

        return (mS, mT, mSS, mST, mTT);
    }

    private static Q Square(Q[] v) => Dot(v, v);

    private static Q Max(Q a, Q b) => a >= b ? a : b;

    // The Bernstein product of two nets (a scalar one times a vector one, or two vector ones crossed), as the code's Times
    // and Cross make it
    private static Q[][] Product(Q[] a, int an, int am, Q[][] b, int bn, int bm) => Product(an, am, bn, bm, (i, k) => Scale(a[i], b[k]));

    private static Q[][] Product(Q[][] a, int an, int am, Q[][] b, int bn, int bm) => Product(an, am, bn, bm, (i, k) => Cross(a[i], b[k]));

    private static Q[][] Product(int an, int am, int bn, int bm, Func<int, int, Q[]> term)
    {
        int rn = an + bn, rm = am + bm;
        var r = new Q[(rn + 1) * (rm + 1)][];
        for (int k = 0; k < r.Length; k++)
        {
            r[k] = [Q.Zero, Q.Zero, Q.Zero];
        }

        for (int i1 = 0; i1 <= an; i1++)
        {
            for (int i2 = 0; i2 <= bn; i2++)
            {
                for (int j1 = 0; j1 <= am; j1++)
                {
                    for (int j2 = 0; j2 <= bm; j2++)
                    {
                        Q f = new(Binomial(an, i1) * Binomial(bn, i2) * Binomial(am, j1) * Binomial(bm, j2), Binomial(rn, i1 + i2) * Binomial(rm, j1 + j2));
                        int k = ((i1 + i2) * (rm + 1)) + j1 + j2;
                        r[k] = Sum(r[k], Scale(f, term((i1 * (am + 1)) + j1, (i2 * (bm + 1)) + j2)));
                    }
                }
            }
        }

        return r;
    }

    private static object Get(object o, string name) => o.GetType().GetProperty(name, Inner)!.GetValue(o)!;

    private static double[] Coordinates(object v) => [(double)Get(v, "X"), (double)Get(v, "Y"), (double)Get(v, "Z")];

    private static object MakeVec(double x, double y, double z) => Activator.CreateInstance(VecType, x, y, z)!;

    private static object MakePatch(double[][] p, double[] w, int n, int m)
    {
        var poles = Array.CreateInstance(VecType, p.Length);
        for (int k = 0; k < p.Length; k++)
        {
            poles.SetValue(MakeVec(p[k][0] - p[0][0], p[k][1] - p[0][1], p[k][2] - p[0][2]), k);
        }

        ConstructorInfo ctor = PatchType.GetConstructors(BindingFlags.Instance | BindingFlags.NonPublic).First(c => c.GetParameters().Length == 7);
        return ctor.Invoke([MakeVec(p[0][0], p[0][1], p[0][2]), poles, w, n, m, (0.0, 1.0, 0.0, 1.0), 0.0]);
    }

    // Review 10's surfaces: a sphere's octant at the pole; the cubic semicircle meridian swept round a quarter, its weights
    // reparametrised by ρ^j (and the quarter's by ρu^i); a torus at its inner equator; random rational graphs, weights e^±3
    private static (double[][] Poles, double[] Weights, int N, int M) Family(string name)
    {
        double h = Math.Sqrt(0.5);
        double[] cx = [1, 1, 0], cy = [0, 1, 1], wu = [1, h, 1];
        switch (name)
        {
            case "sphere-octant":
            {
                double[] r = [0, 1, 1], z = [1, 1, 0];
                return Grid(2, 2, (i, j) => ([cx[i] * r[j], cy[i] * r[j], z[j]], wu[i] * wu[j]));
            }

            case "torus-inner":
            {
                double[] vc = [0, -1, -1], vs = [1, 1, 0];
                return Grid(2, 2, (i, j) => ([cx[i] * (1 + (0.3 * vc[j])), cy[i] * (1 + (0.3 * vc[j])), 0.3 * vs[j]], wu[i] * wu[j]));
            }

            case "random33":
            case "random44":
            {
                int deg = name == "random33" ? 3 : 4;
                var rng = new Random(deg);
                return Grid(deg, deg, (i, j) => ([(double)i / deg, (double)j / deg, 0.8 * (rng.NextDouble() - 0.5)], Math.Exp((rng.NextDouble() - 0.5) * 6)));
            }

            case "pole-last-1e-9":
            case "pole-last-1e-12":
            case "pole-last-0":
            {
                // Review 11's: the octant with its pole row last (the first pole on the equator), the pole's poles this far
                // apart, and weights e^±6 on the pole's row (e^±1.8 elsewhere): near-degenerate steps beside a large P − p0
                double gap = name == "pole-last-1e-9" ? 1e-9 : name == "pole-last-1e-12" ? 1e-12 : 0;
                double[] r = [0, 1, 1], z = [1, 1, 0];
                return Grid(2, 2, (i, j) =>
                {
                    int jj = 2 - j;
                    double[] q = [(cx[i] * r[jj]) + (jj == 0 ? gap * i : 0), (cy[i] * r[jj]) - (jj == 0 ? gap * i * 0.7 : 0), z[jj]];
                    return (q, wu[i] * wu[jj] * Math.Exp(6 * (i == 1 ? 1 : -1) * (jj == 0 ? 1 : 0.3)));
                });
            }

            case "semicircle-e6":
            {
                // nb2's semi-rho403-0.00248: the cubic semicircle meridian's weights by e^(2j), the quarter's by e^(-6i)
                double[] r = [0, 2, 2, 0], z = [-1, -1, 1, 1], w = [1, 1.0 / 3, 1.0 / 3, 1];
                return Grid(2, 3, (i, j) => ([cx[i] * r[j], cy[i] * r[j], z[j]], wu[i] * Math.Pow(Math.Exp(-6), i) * w[j] * Math.Pow(Math.Exp(6), j / 3.0)));
            }

            default:
            {
                var (rho, rhoU) = name switch { "semicircle-rho4" => (4.0, 1.0), "semicircle-rho0.2-5" => (0.2, 5.0), _ => (10.0, 0.1) };
                double[] r = [0, 2, 2, 0], z = [-1, -1, 1, 1], w = [1, 1.0 / 3, 1.0 / 3, 1];
                return Grid(2, 3, (i, j) => ([cx[i] * r[j], cy[i] * r[j], z[j]], wu[i] * Math.Pow(rhoU, i) * w[j] * Math.Pow(rho, j)));
            }
        }
    }

    private static (double[][] Poles, double[] Weights, int N, int M) Grid(int n, int m, Func<int, int, (double[] P, double W)> at)
    {
        var p = new double[(n + 1) * (m + 1)][];
        var w = new double[p.Length];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                (p[(i * (m + 1)) + j], w[(i * (m + 1)) + j]) = at(i, j);
            }
        }

        return (p, w, n, m);
    }

    // D = W(H_s × H_t) + W_t(H × H_s) + W_s(H_t × H), H = Σ B·w·(P − P₀), W = Σ B·w, and D_s, D_t, all exact at (s, t)
    private static (Q[] D, Q[] Ds, Q[] Dt) Exact(double[][] p, double[] w, int n, int m, Q s, Q t)
    {
        var h = new Q[6][];
        var wd = new Q[6];
        for (int q = 0; q < 6; q++)
        {
            h[q] = [Q.Zero, Q.Zero, Q.Zero];
            wd[q] = Q.Zero;
        }

        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                int k = (i * (m + 1)) + j;
                Q wk = Q.Of(w[k]);
                // 0: value, 1: s, 2: t, 3: ss, 4: st, 5: tt
                Q[] b = [B(n, i, s) * B(m, j, t), DB(n, i, s) * B(m, j, t), B(n, i, s) * DB(m, j, t), DDB(n, i, s) * B(m, j, t), DB(n, i, s) * DB(m, j, t), B(n, i, s) * DDB(m, j, t)];
                for (int q = 0; q < 6; q++)
                {
                    Q bw = b[q] * wk;
                    for (int c = 0; c < 3; c++)
                    {
                        h[q][c] += bw * (Q.Of(p[k][c]) - Q.Of(p[0][c]));
                    }

                    wd[q] += bw;
                }
            }
        }

        Q[] hv = h[0], hs = h[1], ht = h[2], hss = h[3], hst = h[4], htt = h[5];
        Q W = wd[0], Ws = wd[1], Wt = wd[2], Wss = wd[3], Wst = wd[4], Wtt = wd[5];
        Q[] d = Sum(Scale(W, Cross(hs, ht)), Scale(Wt, Cross(hv, hs)), Scale(Ws, Cross(ht, hv)));
        Q[] dS = Sum(Scale(Ws, Cross(hs, ht)), Scale(W, Sum(Cross(hss, ht), Cross(hs, hst))), Scale(Wst, Cross(hv, hs)), Scale(Wt, Cross(hv, hss)),
            Scale(Wss, Cross(ht, hv)), Scale(Ws, Sum(Cross(hst, hv), Cross(ht, hs))));
        Q[] dT = Sum(Scale(Wt, Cross(hs, ht)), Scale(W, Sum(Cross(hst, ht), Cross(hs, htt))), Scale(Wtt, Cross(hv, hs)), Scale(Wt, Sum(Cross(ht, hs), Cross(hv, hst))),
            Scale(Wst, Cross(ht, hv)), Scale(Ws, Cross(htt, hv)));
        return (d, dS, dT);
    }

    private static Q B(int n, int i, Q x)
    {
        if (i < 0 || i > n)
        {
            return Q.Zero;
        }

        Q r = new(Binomial(n, i), 1);
        for (int q = 0; q < i; q++)
        {
            r *= x;
        }

        for (int q = 0; q < n - i; q++)
        {
            r *= Q.One - x;
        }

        return r;
    }

    private static Q DB(int n, int i, Q x) => new Q(n, 1) * (B(n - 1, i - 1, x) - B(n - 1, i, x));

    private static Q DDB(int n, int i, Q x) => new Q(n, 1) * (DB(n - 1, i - 1, x) - DB(n - 1, i, x));

    private static BigInteger Binomial(int n, int k)
    {
        BigInteger r = 1;
        for (int i = 1; i <= k; i++)
        {
            r = r * (n - k + i) / i;
        }

        return r;
    }

    private static Q[] Cross(Q[] a, Q[] b) => [(a[1] * b[2]) - (a[2] * b[1]), (a[2] * b[0]) - (a[0] * b[2]), (a[0] * b[1]) - (a[1] * b[0])];

    private static Q Dot(Q[] a, Q[] b) => (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]);

    private static Q[] Scale(Q a, Q[] x) => [a * x[0], a * x[1], a * x[2]];

    private static Q[] Sum(params Q[][] v)
    {
        Q[] r = [Q.Zero, Q.Zero, Q.Zero];
        foreach (Q[] x in v)
        {
            for (int c = 0; c < 3; c++)
            {
                r[c] += x[c];
            }
        }

        return r;
    }

    // An exact rational, its denominator positive
    private readonly record struct Q
    {
        public Q(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0)
            {
                (n, d) = (-n, -d);
            }

            BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
            (N, D) = g > 1 ? (n / g, d / g) : (n, d);
        }

        public BigInteger N { get; }

        public BigInteger D { get; }

        public static Q Zero => new(0, 1);

        public static Q One => new(1, 1);

        public static Q Of(double x)
        {
            if (x == 0)
            {
                return Zero;
            }

            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0)
            {
                exp++;
            }
            else
            {
                mantissa |= 1L << 52;
            }

            exp -= 1075;
            BigInteger n = mantissa, d = 1;
            if (exp > 0)
            {
                n <<= exp;
            }
            else
            {
                d <<= -exp;
            }

            return new Q(bits < 0 ? -n : n, d);
        }

        public static Q operator +(Q a, Q b) => new((a.N * b.D) + (b.N * a.D), a.D * b.D);

        public static Q operator -(Q a, Q b) => new((a.N * b.D) - (b.N * a.D), a.D * b.D);

        public static Q operator *(Q a, Q b) => new(a.N * b.N, a.D * b.D);

        public static bool operator <=(Q a, Q b) => a.N * b.D <= b.N * a.D;

        public static bool operator >=(Q a, Q b) => a.N * b.D >= b.N * a.D;
    }
}
