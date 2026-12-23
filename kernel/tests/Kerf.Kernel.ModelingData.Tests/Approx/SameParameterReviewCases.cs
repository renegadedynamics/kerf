// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The random edges of review 4 of lane HMV (decision 99803), kept as the review's probe made them so that a seed names
/// the same edge: a spline surface (periodic in u or not, degrees 1 to 11, uneven and repeated knots, clamped or not)
/// under a curve on it of degree 1 to 11, with a 3D curve whose poles lie on the surface along it, moved by a jitter, or
/// a line from end to end. Mode 0: parameters in [0, 1] and a surface of size 1 at the origin. Mode 1: the parameters
/// of the surface and the curves shifted and scaled, and the surface scaled and moved up to 1e6 from the origin.
/// </summary>
internal static class SameParameterReviewCases
{
    private static NCollection_Array1<T> A<T>(params T[] v) => NCollection_Array1<T>.From(v);

    private static string F(FormattableString s) => FormattableString.Invariant(s);

    private sealed class Src(double[] g) { int _i; public double D() => g[_i++ % g.Length]; public int I(int lo, int hi) => Math.Min(hi - 1, lo + (int)(D() * (hi - lo))); public T Of<T>(params T[] a) => a[I(0, a.Length)]; }

    internal sealed record Case(CurveAdaptor C, CurveAdaptor2D P, SurfaceAdaptor S, double F0, double L0, double Size, string Say);

    internal static Case? Of(int mode, int seed) => Make(Genes(seed * 31 + mode), mode);

    static (double[] K, int[] M, int NP, double[] G) Knots(Src r, int d, int n, bool per)
    {
        int style = r.I(0, 5); var w = new double[n];
        for (int i = 0; i < n; i++) w[i] = style switch { 0 or 1 => 1, 2 => 0.1 + r.D(), 3 => Math.Pow(10, -4 * r.D()), _ => i % 3 == 1 ? Math.Pow(10, -9 * r.D()) : 1 };
        double sum = w.Sum(), at = 0; var k = new double[n + 1]; for (int i = 0; i < n; i++) { at += w[i]; k[i + 1] = i == n - 1 ? 1 : at / sum; }
        bool multi = r.D() < 0.4, open = !per && r.D() < 0.2; int[] m = new int[n + 1];
        for (int i = 0; i <= n; i++) m[i] = multi ? r.I(1, d + 1) : 1;
        if (!per) { m[0] = m[n] = open ? r.I(1, d + 1) : d + 1; } else m[n] = m[0];
        var flat = new List<double>(); for (int i = 0; i <= n; i++) for (int j = 0; j < m[i]; j++) flat.Add(k[i]);
        int np = per ? m.Skip(1).Sum() : flat.Count - d - 1;
        if (np < d + 1 || np < 2) return Knots(new Src([0.1, 0.1, 0.9, 0.9, 0.5]), d, Math.Max(n, d + 2), per);
        double[] g = per ? [.. Enumerable.Range(0, np).Select(i => (double)i / np)] : [.. Enumerable.Range(0, np).Select(i => flat.Skip(i + 1).Take(d).Sum() / d)];
        return (k, m, np, g);
    }

    static Case? Make(double[] genes, int mode)
    {
        try
        {
            var r = new Src(genes); bool per = r.D() < 0.35; int du = r.D() < 0.7 ? r.I(1, 5) : r.I(5, 12), dv = r.I(1, 5), nu = r.I(1, 60), nv = r.I(1, 12);
            var (ku, mu, pu, gu) = Knots(r, du, per ? Math.Max(nu, du + 2) : nu, per); var (kv, mv, pv, gv) = Knots(r, dv, nv, false);
            double uo = mode == 0 ? 0 : r.Of(0.0, 0, 1000, 1e6, -5), us = mode == 0 ? 1 : r.Of(1.0, 1, 1e-3, 1e3), t0 = mode == 0 ? 0 : r.Of(0.0, 0, 1000, 1e6, -5), tl = mode == 0 ? 1 : r.Of(1.0, 1, 1e-3, 1e3);
            double sc = mode == 0 ? 1 : Math.Pow(10, 6 * r.D() - 3), off = mode == 0 ? 0 : r.Of(0.0, 0, 1e3, 1e6), amp = sc * Math.Pow(10, -6 * r.D()), wild = r.D() < 0.3 ? 1 : 0.05;
            var poles = new NCollection_Array2<Point3D>(1, pu, 1, pv);
            for (int i = 1; i <= pu; i++) for (int j = 1; j <= pv; j++)
                { double x = gu[i - 1], y = gv[j - 1], h = amp * (Math.Sin(7 * x + 3) + wild * (r.D() - .5)); poles[i, j] = per ? new Point3D(off + (sc + h) * Math.Cos(2 * Math.PI * x), off + (sc + h) * Math.Sin(2 * Math.PI * x), off + 5 * sc * y) : new Point3D(off + sc * x, off + sc * y, off + h); }
            var s = new BSplineSurface(poles, A([.. ku.Select(x => uo + us * x)]), A(kv), A(mu), A(mv), du, dv, per, false); var sa = new SurfaceAdaptor(s);
            int dp = r.D() < 0.4 ? 1 : r.D() < 0.7 ? r.I(1, 5) : r.I(5, 12), sp = r.I(1, 7); var (kp, mp, pp, gp) = Knots(r, dp, sp, false);
            double turns = per ? (r.D() < .5 ? 1 : 12) * (r.D() + 0.2) : 0, a = per ? 3 * r.D() - 1 : r.D(), b = per ? a + turns : r.D(), va = r.D(), vb = r.D() < .3 ? va : r.D(), wob = r.D() < .3 ? 0 : Math.Pow(10, -14 * r.D() - 1);
            double C1(double x) => per ? x : Math.Clamp(x, 0, 1);
            var q = Enumerable.Range(0, pp).Select(i => new Point2D(uo + us * C1(a + (b - a) * gp[i] + wob * (r.D() - .5)), Math.Clamp(va + (vb - va) * gp[i] + wob * (r.D() - .5), 0, 1))).ToArray();
            double T(double x) => x >= 1 ? t0 + tl : t0 + tl * x; double f = t0, l = t0 + tl;
            var p2 = new BSplineCurve2D(A(q), A([.. kp.Select(T)]), A(mp), dp); var pa = new CurveAdaptor2D(p2, f, l);
            // the 3D curve: poles at the surface's points, with jitter; or, one in four, a line from end to end
            int cd = r.D() < .7 ? 3 : r.I(1, 12), cs = r.I(1, per ? 60 : 20); double jit = r.D() < .4 ? 0 : amp * Math.Pow(10, -6 * r.D()); CurveAdaptor ca;
            if (r.D() < .25) { var x0 = pa.Value(f); var y0 = sa.Value(x0.X, x0.Y); var x1 = pa.Value(l); var y1 = sa.Value(x1.X, x1.Y); ca = new CurveAdaptor(new BSplineCurve3D(A(y0, y1), A(f, l), A(2, 2), 1), f, l); }
            else { var (kc, mc, pc, gc) = Knots(r, cd, cs, false); ca = new CurveAdaptor(new BSplineCurve3D(A([.. gc.Select(g => { var x = pa.Value(Math.Clamp(T(Math.Clamp(g, 0, 1)), f, l)); var y = sa.Value(x.X, x.Y); return new Point3D(y.X + jit * (r.D() - .5), y.Y + jit * (r.D() - .5), y.Z + jit * (r.D() - .5)); })]), A([.. kc.Select(T)]), A(mc), cd), f, l); }
            return new Case(ca, pa, sa, f, l, 3 * off + 5 * sc, F($"per {per} du {du} dv {dv} nu {nu} uo {uo} us {us} t0 {t0} tl {tl} sc {sc:G3} off {off} amp {amp:G3} dp {dp} sp {sp} wob {wob:G2} jit {jit:G2} turns {turns:G3}"));
        }
        catch (Exception e) when (e is not OutOfMemoryException) { return null; }
    }
    static double[] Genes(int seed) { var r = new Random(seed); return [.. Enumerable.Range(0, 1500).Select(_ => r.NextDouble())]; }
}
