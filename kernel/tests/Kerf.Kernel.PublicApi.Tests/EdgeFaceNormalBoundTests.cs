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

    public static TheoryData<string> Families => ["sphere-octant", "semicircle-rho4", "semicircle-rho0.2-5", "semicircle-rho10-0.1", "torus-inner", "random33", "random44"];

    [Theory]
    [MemberData(nameof(Families))]
    public void A_rational_patchs_normal_bounds_hold_in_exact_arithmetic_over_random_parts(string family)
    {
        var (poles, weights, n, m) = Family(family);
        object root = MakePatch(poles, weights, n, m);
        MethodInfo restricted = PatchType.GetMethod("Restricted", Inner)!, normal = PatchType.GetMethod("Normal", Inner)!;
        var rng = new Random(family.Sum(c => (int)c));
        int valid = 0;
        for (int it = 0; it < 40; it++)
        {
            // Parts 1 to 1e-6 wide, up to ten times longer one way, a quarter of them within 1e-12 of an edge (review 10's)
            double size = Math.Min(1, Math.Pow(10, -6 * rng.NextDouble())), size2 = Math.Min(1, size * Math.Pow(10, 2 * (rng.NextDouble() - 0.5)));
            double a0 = rng.Next(4) == 0 ? Math.Pow(10, -12 * rng.NextDouble()) * (1 - size) : rng.NextDouble() * (1 - size);
            double b0 = rng.Next(3) == 0 ? Math.Pow(10, -12 * rng.NextDouble()) * (1 - size2) : rng.NextDouble() * (1 - size2);
            object part = restricted.Invoke(root, [a0, a0 + size, b0, b0 + size2])!;
            object info = normal.Invoke(part, null)!;
            if (!(bool)Get(info, "Valid"))
            {
                continue;
            }

            valid++;
            double ts = (double)Get(info, "Ts"), tt = (double)Get(info, "Tt"), ds = (double)Get(info, "Ds"), dt = (double)Get(info, "Dt");
            var partPoles = ((Array)Get(part, "Poles")).Cast<object>().Select(Coordinates).ToArray();
            var partWeights = (double[])Get(part, "Weights");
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
                Assert.True(Dot(Cross(d, dS), Cross(d, dS)) <= Q.Of(ts) * Q.Of(ts) * length2, $"|N x D_s| above Ts: {at}");
                Assert.True(Dot(Cross(d, dT), Cross(d, dT)) <= Q.Of(tt) * Q.Of(tt) * length2, $"|N x D_t| above Tt: {at}");
                Assert.True(Dot(dS, dS) <= Q.Of(ds) * Q.Of(ds), $"|D_s| above Ds: {at}");
                Assert.True(Dot(dT, dT) <= Q.Of(dt) * Q.Of(dt), $"|D_t| above Dt: {at}");
            }
        }

        Assert.True(valid >= 30, $"only {valid} of 40 parts had a normal cone");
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
