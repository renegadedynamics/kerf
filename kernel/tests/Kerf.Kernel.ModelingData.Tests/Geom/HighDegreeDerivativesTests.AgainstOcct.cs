// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The tests that switch <c>BSplCLib</c>'s OCCT-path flag (process-wide) run alone, after the parallel ones.
/// </summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class OcctPathSwitch
{
    public const string Name = "OCCT path switch";
}

/// <summary>
/// Decision 90228 (review 1's probes P1, P2 and P9): the stable path against exact fractions where the adaptor's third
/// derivative is weakest (uniform simple knots, periodic curves) and outside the domain (extrapolation), each case
/// also evaluated on OCCT's path in the same process (<c>BSplCLib.SetOcctAtEveryDegree</c>). Each asserts the stable
/// path's worst under a bound per path near its measured worst, and never above OCCT's error on the same case.
/// Decision 90227: a Segment that makes weights of both signs takes the stable path, and is right.
/// </summary>
public partial class HighDegreeDerivativesTests
{
    /// <summary>The review's seed, so these are its cases.</summary>
    private const ulong ReviewSeed = 0x1234567887654321UL;

    /// <summary>The span index k (t_k ≤ u &lt; t_k+1, nonempty; from the left t_k &lt; u ≤ t_k+1), clamped to the first and last span.</summary>
    private static int SpanIndex(double[] flat, int p, double u, bool fromLeft)
    {
        int n = flat.Length - p - 1;
        int first = p, last = n - 1;
        while (flat[first + 1] == flat[first]) first++;
        while (flat[last + 1] == flat[last]) last--;
        if (u < flat[first]) return first;
        if (u >= flat[last + 1]) return last;
        for (int i = first; i <= last; i++)
        {
            if (flat[i + 1] == flat[i]) continue;
            bool inside = fromLeft ? u > flat[i] && u <= flat[i + 1] : u >= flat[i] && u < flat[i + 1];
            if (inside) return i;
        }
        return last;
    }

    /// <summary>As <see cref="Derivatives"/>, in the given span (so that it extrapolates on both sides).</summary>
    private static Q[][] DerivativesInSpan(Q[][] poles, Q[] knots, int degree, Q u, int nmax, int k)
    {
        int dim = poles[0].Length;
        var result = new Q[nmax + 1][];
        Q[][] p = poles;
        Q[] t = knots;
        int deg = degree;
        BigInteger factor = 1;
        for (int r = 0; r <= nmax; r++)
        {
            if (deg < 0)
            {
                result[r] = Enumerable.Repeat(new Q(0, 1), dim).ToArray();
                continue;
            }
            var d = new Q[deg + 1][];
            for (int j = 0; j <= deg; j++) d[j] = (Q[])p[j + k - deg].Clone();
            for (int l = 1; l <= deg; l++)
                for (int j = deg; j >= l; j--)
                {
                    Q alpha = (u - t[j + k - deg]) / (t[j + 1 + k - l] - t[j + k - deg]);
                    Q beta = new Q(1, 1) - alpha;
                    for (int c = 0; c < dim; c++) d[j][c] = beta * d[j - 1][c] + alpha * d[j][c];
                }
            result[r] = d[deg].Select(x => new Q(x.N * factor, x.D)).ToArray();
            if (deg == 0) { deg = -1; continue; }
            var dp = new Q[p.Length - 1][];
            for (int i = 0; i < dp.Length; i++)
            {
                Q span = t[i + deg + 1] - t[i + 1];
                dp[i] = new Q[dim];
                for (int c = 0; c < dim; c++) dp[i][c] = span.IsZero ? new Q(0, 1) : (p[i + 1][c] - p[i][c]) / span;
            }
            factor *= deg;
            p = dp;
            t = t[1..^1];
            deg--;
            k--;
        }
        return result;
    }

    private static double Err(double[] e, Vector3D a, double s)
    {
        double err = Math.Sqrt(Math.Pow(a.X - e[0], 2) + Math.Pow(a.Y - e[1], 2) + Math.Pow(a.Z - e[2], 2)) / s;
        return double.IsNaN(err) ? double.PositiveInfinity : err;
    }

    private static NCollection_Array1<double> A(double[] x)
    {
        var a = new NCollection_Array1<double>(1, x.Length);
        for (int i = 0; i < x.Length; i++) a[i + 1] = x[i];
        return a;
    }

    private static NCollection_Array1<int> A(int[] x)
    {
        var a = new NCollection_Array1<int>(1, x.Length);
        for (int i = 0; i < x.Length; i++) a[i + 1] = x[i];
        return a;
    }

    private static NCollection_Array1<Point3D> A(Point3D[] x)
    {
        var a = new NCollection_Array1<Point3D>(1, x.Length);
        for (int i = 0; i < x.Length; i++) a[i + 1] = x[i];
        return a;
    }

    /// <summary>The paths whose error is bounded separately: the geometry (D0, D3, DN 4), the adaptor's D0 .. D2, its D3.</summary>
    private static readonly string[] Paths = ["geometry", "adaptor D0-D2", "adaptor D3"];

    /// <summary>
    /// The worst error per path (<see cref="Paths"/>) of a curve on the stable path and on OCCT's, against the exact
    /// derivatives on the given flat knots and homogeneous poles, at (u, the parameter in the reference's frame, from
    /// the left).
    /// </summary>
    private (double[] Stable, double[] Occt) Compare(Func<Curve3D> make, double[] flat, Q[][] h, int degree,
                                                     IEnumerable<(double U, double URef, bool Left)> pars)
    {
        var stable = new double[3];
        var occt = new double[3];
        Q[] fq = flat.Select(Q.Of).ToArray();
        var at = pars.ToArray();
        var exact = at.Select(x => Quotient(DerivativesInSpan(h, fq, degree, Q.Of(x.URef), 4, SpanIndex(flat, degree, x.URef, x.Left)))).ToArray();
        foreach (bool onOcct in new[] { false, true })
        {
            var worst = onOcct ? occt : stable;
            global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(onOcct);
            try
            {
                Curve3D c = make();
                var a = new CurveAdaptor(c);
                for (int i = 0; i < at.Length; i++)
                {
                    double u = at[i].U;
                    double[][] e = exact[i];
                    double[] sc = Scales(e);
                    Point3D p0 = c.EvalD0(u);
                    var d3 = c.EvalD3(u);
                    worst[0] = new[]
                    {
                        worst[0], Err(e[0], new Vector3D(p0.X, p0.Y, p0.Z), sc[0]), Err(e[1], d3.D1, sc[1]),
                        Err(e[2], d3.D2, sc[2]), Err(e[3], d3.D3, sc[3]), Err(e[4], c.EvalDN(u, 4), sc[4]),
                    }.Max();
                    Point3D a0 = a.EvalD0(u);
                    var a3 = a.EvalD3(u);
                    worst[1] = new[]
                    {
                        worst[1], Err(e[0], new Vector3D(a0.X, a0.Y, a0.Z), sc[0]),
                        Err(e[0], new Vector3D(a3.Point.X, a3.Point.Y, a3.Point.Z), sc[0]), Err(e[1], a3.D1, sc[1]),
                        Err(e[2], a3.D2, sc[2]),
                    }.Max();
                    worst[2] = Math.Max(worst[2], Err(e[3], a3.D3, sc[3]));
                }
            }
            finally
            {
                global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(false);
            }
        }
        return (stable, occt);
    }

    /// <summary>
    /// Checks one case: per path, the stable path's worst under <paramref name="bounds"/> and not above twice OCCT's,
    /// unless both are at the rounding's level (under 1e-12, the stable path's own); prints both. Twice: the one case
    /// where the stable path measured above OCCT's is the adaptor's D3 on a periodic non-rational degree-15 curve,
    /// 7.5e-12 against 6.1e-12 (the cache differences the span's rounded Bezier poles three times, decision 90228).
    /// </summary>
    private void Judge(string name, (double[] Stable, double[] Occt) r, double[] bounds, List<string> bad,
                       string[]? paths = null, double floor = 1e-12)
    {
        paths ??= Paths;
        output.WriteLine($"{name}: " + string.Join("; ", paths.Select((p, i) => $"{p} {r.Stable[i]:E1} (OCCT {r.Occt[i]:E1})")));
        for (int i = 0; i < paths.Length; i++)
        {
            Track($"{name.Split(' ')[0]} {paths[i]}", r.Stable[i], name);
            if (!(r.Stable[i] < bounds[i])) bad.Add($"{name}: {paths[i]} {r.Stable[i]:E2} past {bounds[i]:E0}");
            if (!(r.Stable[i] <= Math.Max(2 * r.Occt[i], floor))) bad.Add($"{name}: {paths[i]} {r.Stable[i]:E2} worse than twice OCCT's {r.Occt[i]:E2}");
        }
    }

    /// <summary>The paths of a surface: the geometry (D0 .. D3), the adaptor's D0 and D1, its D2.</summary>
    private static readonly string[] SurfacePaths = ["geometry", "adaptor D0-D1", "adaptor D2"];

    /// <summary>
    /// As <see cref="Compare"/>, for a surface (<see cref="SurfacePaths"/>), at points (u, v) inside the domain.
    /// </summary>
    private (double[] Stable, double[] Occt) CompareSurface(SurfaceCase c, IEnumerable<(double U, double V)> pars)
    {
        var stable = new double[3];
        var occt = new double[3];
        var at = pars.ToArray();
        var exact = at.Select(x => Exact(c, x.U, x.V, false, false)).ToArray();
        foreach (bool onOcct in new[] { false, true })
        {
            var worst = onOcct ? occt : stable;
            global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(onOcct);
            try
            {
                Surface s = Make(c);
                var a = new SurfaceAdaptor(s);
                for (int i = 0; i < at.Length; i++)
                {
                    var (u, v) = at[i];
                    double[,][] e = exact[i];
                    double[] sc = Scales(e);
                    static Vector3D V(Point3D p) => new(p.X, p.Y, p.Z);
                    var d3 = s.EvalD3(u, v);
                    worst[0] = new[]
                    {
                        worst[0], Err(e[0, 0], V(s.EvalD0(u, v)), sc[0]), Err(e[0, 0], V(d3.Point), sc[0]),
                        Err(e[1, 0], d3.D1U, sc[1]), Err(e[0, 1], d3.D1V, sc[1]), Err(e[2, 0], d3.D2U, sc[2]),
                        Err(e[0, 2], d3.D2V, sc[2]), Err(e[1, 1], d3.D2UV, sc[2]), Err(e[3, 0], d3.D3U, sc[3]),
                        Err(e[0, 3], d3.D3V, sc[3]), Err(e[2, 1], d3.D3UUV, sc[3]), Err(e[1, 2], d3.D3UVV, sc[3]),
                    }.Max();
                    var a1 = a.EvalD1(u, v);
                    worst[1] = new[]
                    {
                        worst[1], Err(e[0, 0], V(a.EvalD0(u, v)), sc[0]), Err(e[0, 0], V(a1.Point), sc[0]),
                        Err(e[1, 0], a1.D1U, sc[1]), Err(e[0, 1], a1.D1V, sc[1]),
                    }.Max();
                    var a2 = a.EvalD2(u, v);
                    worst[2] = new[]
                    {
                        worst[2], Err(e[0, 0], V(a2.Point), sc[0]), Err(e[1, 0], a2.D1U, sc[1]), Err(e[0, 1], a2.D1V, sc[1]),
                        Err(e[2, 0], a2.D2U, sc[2]), Err(e[0, 2], a2.D2V, sc[2]), Err(e[1, 1], a2.D2UV, sc[2]),
                    }.Max();
                }
            }
            finally
            {
                global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(false);
            }
        }
        return (stable, occt);
    }

    /// <summary>
    /// Simple knots alternating in length 1 and 1 / <paramref name="ratio"/> (review 2, B1), <paramref name="spans"/>
    /// spans, clamped ends of multiplicity degree + 1.
    /// </summary>
    private static (double[] Knots, int[] Mults) Alternating(int degree, int spans, double ratio)
    {
        var knots = new double[spans + 1];
        for (int i = 1; i <= spans; i++) knots[i] = knots[i - 1] + (i % 2 == 0 ? 1.0 : 1.0 / ratio);
        int[] mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        return (knots, mults);
    }

    /// <summary>Random weights in [1, 10^spread] (sixteenths), spread past 4 at degree 6 to 14 (1 and 5 first).</summary>
    private double[] SpreadWeights(int count, int degree, double spread)
    {
        double[] w = Enumerable.Range(0, count).Select(_ => Math.Round(Math.Pow(10, spread * Next()) * 16) / 16).ToArray();
        if (degree <= 14 && w.Max() <= 4 * w.Min()) { w[0] = 1; w[1] = 5; }
        return w;
    }

    [Fact]
    public void Unequal_spans_curve_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 2, B1 (its R2_B and R2_E): neighboring spans 10 to 1000 times apart in length, inside the domain. The
        // adaptors' cache took its derivative poles by differencing the span's Bezier poles, which a short span between
        // long ones holds close together at the size of the long spans' geometry: up to 2e6 times OCCT's D3. It now
        // differences the exact de Boor poles and converts each order (decision 90231)
        _state = ReviewSeed;
        var bad = new List<string>();
        // (the review's grid, degrees 6 to 20, ratios 3 to 1000, weights to 10 and 100, measured all within twice OCCT's
        // and under 6e-12; here a part of it, the exact reference being slow at high degree)
        foreach (int degree in new[] { 6, 9, 12, 15, 20 })
            foreach (double ratio in new[] { 10.0, 1000.0 })
                foreach (double spread in new[] { 0.0, 2.0 })
                {
                    if (degree <= 14 && spread == 0) continue;
                    UnequalCurve(degree, ratio, spread, "unequal", bad);
                }
        Conclude(bad);
    }

    [Fact]
    public void Either_side_of_the_exact_construction_threshold_derivatives_are_never_worse_than_OCCTs()
    {
        // decision 90231: the caches build a span's derivative poles from the exact de Boor poles only where a local
        // knot interval is more than 3 times the span (BernsteinForm.ExactSpanRatio), else by differences of its Bezier
        // poles (round 5's cheaper way): spans 2.9 and 3.1 times shorter than their neighbors take one way each
        _state = ReviewSeed;
        var bad = new List<string>();
        foreach (int degree in new[] { 6, 12, 20 })
            foreach (double ratio in new[] { 2.9, 3.1 })
                foreach (double spread in new[] { 0.0, 2.0 })
                {
                    if (degree <= 14 && spread == 0) continue;
                    UnequalCurve(degree, ratio, spread, "threshold", bad);
                }
        foreach (var (du, dv, spread) in new (int, int, double)[] { (20, 3, 0), (10, 10, 2), (3, 20, 2) })
            foreach (double ratio in new[] { 2.9, 3.1 })
                UnequalSurface(du, dv, ratio, spread, "threshold-surface", bad);
        Conclude(bad);
    }

    private void UnequalCurve(int degree, double ratio, double spread, string tag, List<string> bad)
    {
        var (knots, mults) = Alternating(degree, degree + 5, ratio);
        int n = mults.Sum() - degree - 1;
        var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
        double[]? w = spread == 0 ? null : SpreadWeights(n, degree, spread);
        double[] flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
        Curve3D Make() => w is null
            ? new BSplineCurve3D(A(poles), A(knots), A(mults), degree)
            : new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree);
        // six spans in the middle, three short and three long
        var pars = Enumerable.Range((knots.Length - 1) / 2 - 3, 6)
            .SelectMany(i => new[] { 0.13, 0.5, 0.91 }.Select(f => knots[i] + f * (knots[i + 1] - knots[i])))
            .Select(u => (u, u, false));
        var r = Compare(Make, flat, Homogeneous(poles, w), degree, pars);
        Judge($"{tag} degree {degree} ratio {ratio} spread 1e{spread}", r, UnequalBounds, bad);
    }

    [Fact]
    public void Unequal_spans_2D_curve_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 3, S3: the 2D adaptor's cache rows are 2 or 3 wide (ConvertNarrow at another width than 3D's)
        _state = ReviewSeed ^ 5;
        var bad = new List<string>();
        foreach (var (degree, spread) in new[] { (12, 2.0), (20, 0.0), (20, 2.0) })
            UnequalCurve2D(degree, 1000, spread, bad);
        Conclude(bad);
    }

    private void UnequalCurve2D(int degree, double ratio, double spread, List<string> bad)
    {
        var (knots, mults) = Alternating(degree, degree + 5, ratio);
        int n = mults.Sum() - degree - 1;
        var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), 0)).ToArray();
        double[]? w = spread == 0 ? null : SpreadWeights(n, degree, spread);
        double[] flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
        Q[] fq = flat.Select(Q.Of).ToArray();
        Q[][] h = Homogeneous(poles, w);
        double[] us = Enumerable.Range((knots.Length - 1) / 2 - 3, 6)
            .SelectMany(i => new[] { 0.13, 0.5, 0.91 }.Select(f => knots[i] + f * (knots[i + 1] - knots[i]))).ToArray();
        var exact = us.Select(u => Quotient(DerivativesInSpan(h, fq, degree, Q.Of(u), 3, SpanIndex(flat, degree, u, false)))).ToArray();
        var stable = new double[3];
        var occt = new double[3];
        static Vector3D V(Vector2D v) => new(v.X, v.Y, 0);
        foreach (bool onOcct in new[] { false, true })
        {
            var worst = onOcct ? occt : stable;
            global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(onOcct);
            try
            {
                var p2 = poles.Select(p => new Point2D(p.X, p.Y)).ToArray();
                var c = w is null ? new BSplineCurve2D(p2, knots, mults, degree) : new BSplineCurve2D(p2, knots, mults, degree, weights: w);
                var a = new CurveAdaptor2D(c);
                for (int i = 0; i < us.Length; i++)
                {
                    double[][] e = exact[i];
                    double[] sc = Scales(e);
                    var d3 = c.EvalD3(us[i]);
                    worst[0] = new[]
                    {
                        worst[0], Err(e[0], new Vector3D(d3.Point.X, d3.Point.Y, 0), sc[0]), Err(e[1], V(d3.D1), sc[1]),
                        Err(e[2], V(d3.D2), sc[2]), Err(e[3], V(d3.D3), sc[3]),
                    }.Max();
                    Point2D a0 = a.EvalD0(us[i]);
                    var a3 = a.EvalD3(us[i]);
                    worst[1] = new[]
                    {
                        worst[1], Err(e[0], new Vector3D(a0.X, a0.Y, 0), sc[0]),
                        Err(e[0], new Vector3D(a3.Point.X, a3.Point.Y, 0), sc[0]), Err(e[1], V(a3.D1), sc[1]),
                        Err(e[2], V(a3.D2), sc[2]),
                    }.Max();
                    worst[2] = Math.Max(worst[2], Err(e[3], V(a3.D3), sc[3]));
                }
            }
            finally
            {
                global::Kerf.Engine.Geometry.Splines.BSplCLib.SetOcctAtEveryDegree(false);
            }
        }
        Judge($"unequal-2D degree {degree} ratio {ratio} spread 1e{spread}", (stable, occt), UnequalBounds, bad);
    }

    /// <summary>Unequal spans, curves, per path (decision 90231): measured 4.9e-12, 3.3e-12, 4.9e-12 (round 5's cache:
    /// D3 up to 1.6e-4 on the review's grid).</summary>
    private static readonly double[] UnequalBounds = [1e-11, 1e-11, 1e-11];

    [Fact]
    public void Unequal_spans_surface_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 2, B1 on surfaces: spans alternating in length in both directions (ratio 10 to 1000); the cache's
        // derivatives along the larger degree and across both difference exact de Boor poles now (decision 90231)
        _state = ReviewSeed;
        var bad = new List<string>();
        (int, int, double)[] shapes = [(20, 3, 0), (3, 20, 2), (15, 16, 0), (8, 3, 1), (10, 10, 2)];
        foreach (var (du, dv, spread) in shapes)
            foreach (double ratio in new[] { 10.0, 1000.0 })
                UnequalSurface(du, dv, ratio, spread, "unequal-surface", bad);
        // review 3, S3: one direction uniform, the other unequal, so the derivatives across are taken by rows while
        // those along are exact, and the reverse (both orders of the degrees)
        foreach (var (du, dv, spread) in new (int, int, double)[] { (20, 3, 0), (3, 20, 2) })
            foreach (var (ru, rv) in new (double, double)[] { (1, 1000), (1000, 1) })
                UnequalSurface(du, dv, ru, rv, spread, "mixed-surface", bad);
        Conclude(bad);
    }

    private void UnequalSurface(int du, int dv, double ratio, double spread, string tag, List<string> bad)
        => UnequalSurface(du, dv, ratio, ratio, spread, tag, bad);

    private void UnequalSurface(int du, int dv, double ratioU, double ratioV, double spread, string tag, List<string> bad)
    {
        const int spans = 5;
        var (uk, um) = Alternating(du, spans, ratioU);
        var (vk, vm) = Alternating(dv, spans, ratioV);
        int nu = um.Sum() - du - 1, nv = vm.Sum() - dv - 1;
        var poles = new Point3D[nu, nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                poles[i, j] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
        double[,]? weights = null;
        if (spread > 0)
        {
            double[] flat = SpreadWeights(nu * nv, Math.Max(du, dv), spread);
            weights = new double[nu, nv];
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                    weights[i, j] = flat[i * nv + j];
        }
        string name = ratioU == ratioV ? $"{tag} {du}x{dv} ratio {ratioU} spread 1e{spread}"
                                       : $"{tag} {du}x{dv} ratios ({ratioU}, {ratioV}) spread 1e{spread}";
        var c = new SurfaceCase(name, du, dv, uk, um, vk, vm, poles, weights);
        var pars = new List<(double, double)>();
        for (int i = 0; i < spans; i++)
        {
            int j = (2 * i + 1) % spans;
            foreach (var (f, g) in new[] { (0.13, 0.91), (0.91, 0.13) })
                pars.Add((uk[i] + f * (uk[i + 1] - uk[i]), vk[j] + g * (vk[j + 1] - vk[j])));
        }
        Judge(name, CompareSurface(c, pars), UnequalSurfaceBounds, bad, SurfacePaths);
    }

    /// <summary>
    /// Unequal spans, surfaces, per path (decision 90231): measured 2.4e-12, 1.1e-12, 1.4e-12. Before the cache took its
    /// local parameter's rounded span middle into account, the adaptor was 7.0e-12 (D0, D1) and 1.2e-10 (D2) on spans
    /// near u or v = 2 (ulp(2) over a half span of 5e-4).
    /// </summary>
    private static readonly double[] UnequalSurfaceBounds = [5e-12, 5e-12, 5e-12];


    private void Conclude(List<string> bad)
    {
        foreach (var (path, (err, what)) in _worstByPath) output.WriteLine($"  {path}: worst {err:E2} ({what})");
        foreach (string b in bad) output.WriteLine("FAILED: " + b);
        Assert.True(bad.Count == 0, $"{bad.Count} failed; the first: {bad.FirstOrDefault()}");
    }

    [Fact]
    public void Extrapolated_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 1, P1: degree 8 to 25, Bezier and 3 spans, weights 1, 1 .. 100 .. 1 and 1 .. 10^4 .. 1, at u from
        // -0.3 to 1.3 (up to 1.2 span lengths out). Outside [0, 1] the Bernstein form's terms alternate in sign, so the
        // adaptors evaluate the geometry there (decision 90230); OCCT's power form is far worse there. Review 2 (S1):
        // also an end span that is a Bezier span (interior multiplicity = degree), which the geometry extrapolates by
        // the Bernstein form (BohmBezier, as a Bezier curve): at the rounding's level, up to about 7e-12 where OCCT's
        // is 2e-13 to 3e-12, so for that shape the factor of 2 applies above 1e-11 (decision 90231)
        _state = ReviewSeed;
        var bad = new List<string>();
        foreach (int degree in new[] { 8, 15, 20, 25 })
            foreach (int shape in new[] { 0, 1, 2 })
                foreach (double spread in new[] { 0.0, 2.0, 4.0 })
                {
                    if (degree <= 14 && spread == 0) continue;
                    bool multi = shape > 0;
                    double[] knots = multi ? [0, 0.25, 0.5, 1] : [0, 1];
                    int[] mults = shape == 0 ? [degree + 1, degree + 1]
                        : shape == 1 ? [degree + 1, 1, 2, degree + 1]
                        : [degree + 1, degree, 1, degree + 1];
                    int n = mults.Sum() - degree - 1;
                    var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
                    double[]? w = spread == 0 ? null : Tent(n, spread);
                    double[] flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
                    Curve3D Make() => w is null
                        ? (multi ? new BSplineCurve3D(A(poles), A(knots), A(mults), degree) : new BezierCurve3D(A(poles)))
                        : (multi ? new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree) : new BezierCurve3D(A(poles), A(w)));
                    var pars = new[] { -0.02, -0.1, -0.3, 1.02, 1.1, 1.3 }.Select(u => (u, u, false));
                    var r = Compare(Make, flat, Homogeneous(poles, w), degree, pars);
                    string kind = shape == 0 ? "Bezier" : shape == 1 ? "3 spans" : "3 spans, a Bezier end span";
                    Judge($"extrapolated degree {degree} {kind} spread 1e{spread}", r, ExtrapolatedBounds, bad, floor: shape == 2 ? 1e-11 : 1e-12);
                }
        Conclude(bad);
    }

    /// <summary>
    /// Extrapolated, per path (decisions 90228, 90230): measured worst 2.6e-11 (geometry), 2.0e-12 (adaptor D0 .. D2),
    /// 7.5e-12 (adaptor D3), all on the 3-span degree-25 curve with weights to 10^4. OCCT's geometry is 2e-5 to 4e-3
    /// off there, its adaptor 3e-10 to 7e-8. Round 4's adaptors extrapolated their span's Bernstein form, whose terms
    /// alternate outside [0, 1] (2.4e-8 / 5.3e-8, up to 29 times OCCT's adaptor); off the span they now evaluate the
    /// geometry (90230), so the factor against OCCT is the usual 2.
    /// </summary>
    private static readonly double[] ExtrapolatedBounds = [1e-10, 1e-11, 3e-11];

    [Fact]
    public void Periodic_curves_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 1, P2: periodic B-splines of degree 8 (weights to 100), 15 and 20 (non-rational and weights to 100),
        // at the knots, inside, one period on and one period back; the exact reference on the unrolled poles (the
        // shift found by D0, whose path is de Boor's, unchanged)
        _state = ReviewSeed;
        var bad = new List<string>();
        foreach (int degree in new[] { 8, 15, 20 })
            foreach (double spread in new[] { 0.0, 2.0 })
            {
                if (degree <= 14 && spread == 0) continue;
                double[] knots = [0, 0.3, 0.55, 1, 1.4];
                int[] mults = [1, 1, 1, 1, 1];
                int n = mults.Sum() - mults[^1];
                if (n < degree + 1)
                {
                    int m = degree + 2;
                    knots = Enumerable.Range(0, m).Select(i => i * 0.25 + (i % 3) * 0.03).ToArray();
                    mults = Enumerable.Repeat(1, m).ToArray();
                    n = m - 1;
                }
                double period = knots[^1] - knots[0];
                var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
                double[]? w = spread == 0 ? null : Enumerable.Range(0, n).Select(i => Math.Round(Math.Pow(10, spread * Next()))).ToArray();
                Curve3D Make() => w is null
                    ? new BSplineCurve3D(A(poles), A(knots), A(mults), degree, true)
                    : new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree, true);
                var curve = (BSplineCurve3D)Make();
                double[] flat = curve.KnotSequence.ToArray();
                Q[] fq = flat.Select(Q.Of).ToArray();
                int ext = flat.Length - degree - 1;
                int shift = -1;
                for (int s = 0; s < n && shift < 0; s++)
                {
                    var hq = Homogeneous(Enumerable.Range(0, ext).Select(i => poles[(i + s) % n]).ToArray(),
                                         w is null ? null : Enumerable.Range(0, ext).Select(i => w[(i + s) % n]).ToArray());
                    bool ok = true;
                    foreach (double u in new[] { knots[0] + 0.1, knots[0] + 0.7 * period })
                    {
                        double[] e = Quotient(DerivativesInSpan(hq, fq, degree, Q.Of(u), 0, SpanIndex(flat, degree, u, false)))[0];
                        Point3D p = curve.EvalD0(u);
                        if (Math.Abs(p.X - e[0]) + Math.Abs(p.Y - e[1]) + Math.Abs(p.Z - e[2]) > 1e-8) ok = false;
                    }
                    if (ok) shift = s;
                }
                Assert.True(shift >= 0, $"no shift of the poles matches the periodic curve of degree {degree}");
                var h = Homogeneous(Enumerable.Range(0, ext).Select(i => poles[(i + shift) % n]).ToArray(),
                                    w is null ? null : Enumerable.Range(0, ext).Select(i => w[(i + shift) % n]).ToArray());
                var pars = new List<(double, double, bool)>();
                foreach (double kk in knots[..^1])
                {
                    pars.Add((kk, kk, false));
                    pars.Add((kk + 0.1, kk + 0.1, false));
                    pars.Add((kk + period, kk, false));                // one period on
                    pars.Add((kk - period + 0.05, kk + 0.05, false));  // one period back
                    pars.Add((kk - 2e-9, kk - 2e-9 < knots[0] ? kk - 2e-9 + period : kk - 2e-9, true));
                }
                var r = Compare(Make, flat, h, degree, pars);
                Judge($"periodic degree {degree} {(w is null ? "non-rational" : "weights to 100")}", r,
                      w is null ? PeriodicBounds : PeriodicWeightedBounds, bad);
            }
        Conclude(bad);
    }

    /// <summary>Periodic, per path (measured worst, round 4: see decision 90228).</summary>
    private static readonly double[] PeriodicBounds = [5e-12, 5e-12, 3e-11];          // measured 6.7e-13, 6.7e-13, 9.7e-12
    private static readonly double[] PeriodicWeightedBounds = [1e-11, 1e-11, 3e-10];  // measured 2.9e-12, 2.3e-12, 1.1e-10

    [Fact]
    public void Uniform_knots_derivatives_are_bounded_and_never_worse_than_OCCTs()
    {
        // review 1, P9: B-splines on simple (uniform, and alternately perturbed) knots, degree 8 to 25, 24 trials, at
        // 10 random points in the domain; all local knots distinct, the adaptor's D3 at its weakest (the (p / h)^3 of
        // differencing the span's Bezier poles)
        _state = ReviewSeed;
        var bad = new List<string>();
        for (int trial = 0; trial < 24; trial++)
        {
            int degree = new[] { 15, 16, 18, 20, 25, 8, 10, 12 }[trial % 8];
            double spread = degree <= 14 ? 1.0 : (trial % 3 == 0 ? 0.0 : (trial % 3 == 1 ? 0.6 : 2.0));
            int distinct = degree + 6 + trial % 5;
            double[] knots = Enumerable.Range(0, distinct).Select(i => i / 8.0 + (i % 2) * (trial % 2) / 64.0).ToArray();
            int[] mults = Enumerable.Range(0, distinct).Select(i => i == 0 || i == distinct - 1 ? degree + 1 : 1).ToArray();
            int n = mults.Sum() - degree - 1;
            var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
            double[]? w = spread == 0 ? null : Enumerable.Range(0, n).Select(_ => Math.Round(Math.Pow(10, spread * Next()) * 16) / 16).ToArray();
            double[] flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
            var pars = Enumerable.Range(0, 10).Select(_ => knots[0] + (knots[^1] - knots[0]) * Next()).Select(u => (u, u, false)).ToArray();
            Curve3D Make() => w is null
                ? new BSplineCurve3D(A(poles), A(knots), A(mults), degree)
                : new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree);
            var r = Compare(Make, flat, Homogeneous(poles, w), degree, pars);
            Judge($"uniform degree {degree} knots {distinct} spread 1e{spread}", r, UniformBounds, bad);
        }
        Conclude(bad);
    }

    /// <summary>Uniform simple knots, per path (measured worst, round 4: see decision 90228).</summary>
    private static readonly double[] UniformBounds = [5e-12, 5e-12, 2e-11];  // measured 1.1e-12, 6.9e-13, 5.2e-12

    [Fact]
    public void A_segment_whose_weights_change_sign_takes_the_stable_path_and_is_right()
    {
        // review 1, S4 (decision 90227): weights alternating 1 / 3.99 (within the weight gate: OCCT's Segment, to the
        // bit), then the piece [0.9, -0.1], whose weights run from negative to positive (the curve has a pole in it);
        // the piece takes the stable path by rule (a weight at zero or below), and its values are right against exact
        // fractions on its own poles and weights, away from the pole
        var bad = new List<string>();
        for (int degree = 6; degree <= 14; degree++)
        {
            var p = new NCollection_Array1<Point3D>(1, degree + 1);
            var w = new NCollection_Array1<double>(1, degree + 1);
            for (int i = 1; i <= degree + 1; i++)
            {
                p[i] = new Point3D(i, i * i % 5, 1);
                w[i] = i % 2 == 0 ? 1.0 : 3.99;
            }
            var piece = new BezierCurve3D(p, w);
            piece.Segment(0.9, -0.1);
            var poles = Enumerable.Range(1, degree + 1).Select(piece.Pole).ToArray();
            var weights = Enumerable.Range(1, degree + 1).Select(piece.Weight).ToArray();
            Assert.True(weights.Min() < 0 && weights.Max() > 0, $"degree {degree}: the piece's weights {string.Join(", ", weights)}");
            Assert.True(global::Kerf.Engine.Geometry.Splines.BSplCLib.TakesStablePath(degree, weights), $"degree {degree}: not on the stable path");
            double[] flat = Enumerable.Repeat(0.0, degree + 1).Concat(Enumerable.Repeat(1.0, degree + 1)).ToArray();
            Q[][] h = Homogeneous(poles, weights);
            // away from the pole: the exact weight at least 1/100 of the largest pole weight
            double wmax = weights.Max(Math.Abs);
            var pars = new[] { 0.0, 0.1, 0.25, 0.4, 0.5, 0.6, 0.75, 0.9, 1.0 }
                .Where(s => Math.Abs(Quotient1Weight(h, flat, degree, s)) > 0.01 * wmax)
                .Select(s => (s, s, s == 1.0)).ToArray();
            Assert.True(pars.Length >= 4, $"degree {degree}: only {pars.Length} points away from the pole");
            var r = Compare(() => piece, flat, h, degree, pars);
            Judge($"segment degree {degree} weights {weights.Min():G3} .. {weights.Max():G3}", r, SignChangeBounds, bad);
        }
        Conclude(bad);

        static double Quotient1Weight(Q[][] h, double[] flat, int degree, double s)
            => DerivativesInSpan(h, flat.Select(Q.Of).ToArray(), degree, Q.Of(s), 0, degree)[0][3].ToDouble();
    }

    /// <summary>A piece with weights of both signs, per path (measured worst, round 4: see decision 90227).</summary>
    private static readonly double[] SignChangeBounds = [2e-12, 2e-12, 2e-12];  // measured 5.2e-13, 2.6e-13, 5.1e-13

    [Fact]
    public void Grids_off_the_span_equal_the_geometry_bit_for_bit()
    {
        // review 3, S2 (its R3_D): the grid evaluators take the cache's Bernstein form only on its span
        // (ExtrapolatesBernstein) and evaluate the geometry off it, outside the domain; parameters sorted, as the
        // B-spline grids require
        _state = ReviewSeed ^ 11;
        var bad = new List<string>();
        double[] us = [-0.3, -0.2, -0.1, -1e-9, 0.0, 0.1, 0.2, 0.3, 0.7, 0.9, 1.0, 1.0 + 1e-9, 1.1, 1.2, 1.3];
        static bool Off(double x) => x < 0 || x > 1;
        foreach (int degree in new[] { 8, 20 })
        {
            double[] knots = [0, 0.25, 0.5, 1];
            int[] mults = [degree + 1, 1, 2, degree + 1];
            int n = mults.Sum() - degree - 1;
            var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
            double[] w = SpreadWeights(n, degree, 2);
            var c = new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree);
            var g = new global::Kerf.Engine.Geometry.Evaluation.Grid.BSplineCurveGrid(c).EvaluateGridD3(A(us));
            var p2 = poles.Select(p => new Point2D(p.X, p.Y)).ToArray();
            var c2 = new BSplineCurve2D(p2, knots, mults, degree, weights: w);
            var g2 = new global::Kerf.Engine.Geometry.Evaluation.Grid.BSplineCurveGrid2D(c2).EvaluateGridD3(A(us));
            var bp = Enumerable.Range(0, degree + 1).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
            double[] bw = SpreadWeights(degree + 1, degree, 2);
            var bz = new BezierCurve3D(A(bp), A(bw));
            var gb = new global::Kerf.Engine.Geometry.Evaluation.Grid.BezierCurveGrid(bz).EvaluateGridD3(A(us));
            var bz2 = new BezierCurve2D(bp.Select(p => new Point2D(p.X, p.Y)).ToArray(), bw);
            var gb2 = new global::Kerf.Engine.Geometry.Evaluation.Grid.BezierCurveGrid2D(bz2).EvaluateGridD3(A(us));
            for (int i = 0; i < us.Length; i++)
            {
                if (!Off(us[i])) continue;
                if (!g[i + 1].Equals(c.EvalD3(us[i]))) bad.Add($"B-spline degree {degree} at {us[i]:R}");
                if (!g2[i + 1].Equals(c2.EvalD3(us[i]))) bad.Add($"2D B-spline degree {degree} at {us[i]:R}");
                if (!gb[i + 1].Equals(bz.EvalD3(us[i]))) bad.Add($"Bezier degree {degree} at {us[i]:R}");
                if (!gb2[i + 1].Equals(bz2.EvalD3(us[i]))) bad.Add($"2D Bezier degree {degree} at {us[i]:R}");
            }
            // a rational B-spline surface, degree x 3 (weights to 100, so degree 8 is past the weight gate and on the
            // stable path too; below it the grid extrapolates OCCT's cache, as OCCT): off in u only, in v only, in both
            double[] sw = SpreadWeights(4 * n, degree, 2);
            var sc = new SurfaceCase("grid", degree, 3, knots, mults, [0, 1], [4, 4], new Point3D[n, 4], new double[n, 4]);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < 4; j++)
                {
                    sc.Poles[i, j] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
                    sc.Weights![i, j] = sw[4 * i + j];
                }
            var s = (BSplineSurface)Make(sc);
            double[] vs = [-0.2, 0.3, 0.6, 1.2];
            var gs = new global::Kerf.Engine.Geometry.Evaluation.Grid.BSplineSurfaceGrid(s).EvaluateGridD2(A(us), A(vs));
            int offCount = 0;
            for (int i = 0; i < us.Length; i++)
                for (int j = 0; j < vs.Length; j++)
                {
                    if (!Off(us[i]) && !Off(vs[j])) continue;
                    offCount++;
                    if (!gs[i + 1, j + 1].Equals(s.EvalD2(us[i], vs[j]))) bad.Add($"surface degree {degree} at ({us[i]:R}, {vs[j]:R})");
                }
            Assert.Equal(us.Length * vs.Length - 7 * 2, offCount);
        }
        Assert.True(bad.Count == 0, $"{bad.Count} differ from the geometry: " + string.Join("; ", bad));
    }
}
