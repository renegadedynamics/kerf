// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decisions 90220 and 90221: the derivatives of high-degree Bezier and B-spline curves and surfaces, by the geometry
/// (D0 .. D3, DN) and by the adaptors (their cache), against exact rational arithmetic on the same poles, weights and
/// knots (the textbook global de Boor scheme and derivative poles, then the quotient rule, in fractions); and a
/// degree-elevated circle against its closed form. Degrees above the gate (15) up to 25, one surface with a low-degree direction (5),
/// and (decision 90224) rational spans of degree 6 to 14 whose weights spread past the weight gate (by 100 and 10^4),
/// rational with weights spread by 10^4 and not, one span and several (a double interior knot among them), at each
/// span's ends and just inside them. Each path has its own bound, near its measured worst (decision 90228), so that a
/// stable path that lost accuracy would fail. The class runs alone (<see cref="OcctPathSwitch"/>): its tests against
/// OCCT's path switch the process-wide flag.
/// </summary>
[Collection(OcctPathSwitch.Name)]
public partial class HighDegreeDerivativesTests(ITestOutputHelper output)
{
    /// <summary>
    /// Decision 90228: the bound per path, relative to the largest derivative of the same or lower order, inside the
    /// domain. Measured worst (round 4): the geometry (D0 .. D3, DN, every span kind) 1.19e-12; the adaptors' D0 .. D2
    /// 1.18e-12; the adaptors' D3 1.05e-12 here (these cases have clamped-heavy local knots; on uniform and periodic
    /// knots it reaches 1e-11, see <see cref="AdaptorD3Tol"/>). About 4× the measured worst, so a regression to 5e-11
    /// fails.
    /// </summary>
    private const double GeomTol = 5e-12;
    private const double AdaptorTol = 5e-12;

    /// <summary>
    /// The adaptors' third derivative: the cache differences the span's Bezier poles three times, which amplifies the
    /// conversion's rounding by about (p / h)^3; measured up to 9.7e-12 inside the domain (periodic degree 20,
    /// uniform degree 18 to 25) and 1.1e-10 on a periodic degree-20 curve with weights to 100 (bounded separately in
    /// the <c>…AgainstOcct</c> tests, where each case is also compared with OCCT's error on the same curve).
    /// </summary>
    private const double AdaptorD3Tol = 2e-11;

    private static double Tolerance(string what, int order)
        => !what.Contains("adaptor") ? GeomTol : order >= 3 ? AdaptorD3Tol : AdaptorTol;

    // ---- exact arithmetic ----

    private readonly struct Q
    {
        public readonly BigInteger N, D;

        public Q(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0) { n = -n; d = -d; }
            BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
            if (!g.IsOne && !g.IsZero) { n /= g; d /= g; }
            N = n; D = d;
        }

        public static Q Of(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool negative = bits < 0;
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0) exponent++; else mantissa |= 1L << 52;
            exponent -= 1075;
            BigInteger n = negative ? -mantissa : mantissa;
            return exponent >= 0 ? new Q(n << exponent, 1) : new Q(n, BigInteger.One << -exponent);
        }

        public static Q operator +(Q a, Q b) => new(a.N * b.D + b.N * a.D, a.D * b.D);
        public static Q operator -(Q a, Q b) => new(a.N * b.D - b.N * a.D, a.D * b.D);
        public static Q operator *(Q a, Q b) => new(a.N * b.N, a.D * b.D);
        public static Q operator /(Q a, Q b) => new(a.N * b.D, a.D * b.N);
        public static Q operator *(int k, Q a) => new(k * a.N, a.D);
        public bool IsZero => N.IsZero;
        public double ToDouble() => (double)N / (double)D is var d && double.IsFinite(d) ? d : Math.Exp(BigInteger.Log(BigInteger.Abs(N)) - BigInteger.Log(D)) * N.Sign;
    }

    /// <summary>The order-0 .. nmax derivatives at u of the B-spline of the poles (rows of values) on the flat knots.</summary>
    private static Q[][] Derivatives(Q[][] poles, Q[] knots, int degree, Q u, int nmax, bool fromLeft)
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
            result[r] = DeBoor(p, t, deg, u, fromLeft).Select(x => new Q(x.N * factor, x.D)).ToArray();
            if (deg == 0) { deg = -1; continue; }
            // derivative poles, degree - 1, on the knots without the first and the last
            var dp = new Q[p.Length - 1][];
            for (int i = 0; i < dp.Length; i++)
            {
                Q span = t[i + deg + 1] - t[i + 1];
                dp[i] = new Q[dim];
                for (int k = 0; k < dim; k++) dp[i][k] = span.IsZero ? new Q(0, 1) : (p[i + 1][k] - p[i][k]) / span;
            }
            factor *= deg;
            p = dp;
            t = t[1..^1];
            deg--;
        }
        return result;
    }

    private static Q[] DeBoor(Q[][] poles, Q[] t, int p, Q u, bool fromLeft)
    {
        int n = poles.Length;
        int k = p;
        // the span [t_k, t_k+1) holding u, k in [p, n - 1]; from the left, (t_k, t_k+1]
        for (int i = p; i < n; i++)
        {
            Q a = u - t[i], b = t[i + 1] - u;
            bool inside = fromLeft ? a.N.Sign > 0 && b.N.Sign >= 0 : a.N.Sign >= 0 && b.N.Sign > 0;
            if (inside && (t[i + 1] - t[i]).N.Sign > 0) { k = i; break; }
            if (i == n - 1) k = i;
        }
        var d = new Q[p + 1][];
        for (int j = 0; j <= p; j++) d[j] = (Q[])poles[j + k - p].Clone();
        for (int r = 1; r <= p; r++)
            for (int j = p; j >= r; j--)
            {
                Q alpha = (u - t[j + k - p]) / (t[j + 1 + k - r] - t[j + k - p]);
                Q beta = new Q(1, 1) - alpha;
                for (int c = 0; c < d[j].Length; c++) d[j][c] = beta * d[j - 1][c] + alpha * d[j][c];
            }
        return d[p];
    }

    private static long Binomial(int n, int k)
    {
        long r = 1;
        for (int i = 1; i <= k; i++) r = r * (n - k + i) / i;
        return r;
    }

    /// <summary>The exact curve derivatives 0 .. nmax (3 values each) from the homogeneous ones (last value the weight).</summary>
    private static double[][] Quotient(Q[][] h)
    {
        int dim = h[0].Length - 1;
        var s = new Q[h.Length][];
        for (int k = 0; k < h.Length; k++)
        {
            s[k] = new Q[dim];
            for (int c = 0; c < dim; c++)
            {
                Q v = h[k][c];
                for (int i = 1; i <= k; i++) v -= new Q(Binomial(k, i), 1) * h[i][dim] * s[k - i][c];
                s[k][c] = v / h[0][dim];
            }
        }
        return s.Select(row => row.Select(x => x.ToDouble()).ToArray()).ToArray();
    }

    // ---- the cases ----

    private ulong _state = 0x2545F4914F6CDD1DUL;

    private double Next()
    {
        _state ^= _state << 13; _state ^= _state >> 7; _state ^= _state << 17;
        return (_state >> 11) * (1.0 / (1UL << 53));
    }

    /// <summary>A value with few significant bits, so the fractions stay small.</summary>
    private double Coarse(double scale) => Math.Round((2 * Next() - 1) * 64) / 64 * scale;

    private sealed record CurveCase(string Name, int Degree, double[] Knots, int[] Mults, Point3D[] Poles, double[]? Weights)
    {
        public double[] Flat() => Knots.SelectMany((k, i) => Enumerable.Repeat(k, Mults[i])).ToArray();
    }

    /// <summary>Weights 1 .. 10^spread .. 1 (a tent, as the G2 lane's faces), rounded to integers.</summary>
    private static double[] Tent(int count, double spread)
        => Enumerable.Range(0, count).Select(i => Math.Round(Math.Pow(10, spread * (1 - Math.Abs(2.0 * i / (count - 1) - 1))))).ToArray();

    private IEnumerable<CurveCase> CurveCases()
    {
        // degree 6 to 14: rational spans with weights spread past the weight gate only (decision 90224); the rest there is
        // OCCT's, to the bit (LowDegreeEvaluationBitsTests)
        foreach (int degree in new[] { 6, 9, 12, 14, 15, 16, 20, 25 })
        {
            foreach (bool multi in new[] { false, true })
            {
                double[] knots = multi ? [0, 0.25, 0.5, 1] : [0, 1];
                int[] mults = multi ? [degree + 1, 1, 2, degree + 1] : [degree + 1, degree + 1];
                int n = mults.Sum() - degree - 1;
                var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
                string shape = multi ? "3 spans" : "Bezier";
                if (degree > 14)
                {
                    yield return new CurveCase($"degree {degree} {shape} non-rational", degree, knots, mults, poles, null);
                }
                else
                {
                    yield return new CurveCase($"degree {degree} {shape} weights 1..100..1", degree, knots, mults, poles, Tent(n, 2));
                }
                yield return new CurveCase($"degree {degree} {shape} weights 1..1e4..1", degree, knots, mults, poles, Tent(n, 4));
            }
        }
    }

    private static Curve3D Make(CurveCase c)
    {
        var poles = new NCollection_Array1<Point3D>(1, c.Poles.Length);
        for (int i = 0; i < c.Poles.Length; i++) poles[i + 1] = c.Poles[i];
        if (c.Knots.Length == 2)
        {
            if (c.Weights is null) return new BezierCurve3D(poles);
            var bw = new NCollection_Array1<double>(1, c.Weights.Length);
            for (int i = 0; i < c.Weights.Length; i++) bw[i + 1] = c.Weights[i];
            return new BezierCurve3D(poles, bw);
        }
        var knots = new NCollection_Array1<double>(1, c.Knots.Length);
        var mults = new NCollection_Array1<int>(1, c.Knots.Length);
        for (int i = 0; i < c.Knots.Length; i++) { knots[i + 1] = c.Knots[i]; mults[i + 1] = c.Mults[i]; }
        if (c.Weights is null) return new BSplineCurve3D(poles, knots, mults, c.Degree);
        var w = new NCollection_Array1<double>(1, c.Weights.Length);
        for (int i = 0; i < c.Weights.Length; i++) w[i + 1] = c.Weights[i];
        return new BSplineCurve3D(poles, w, knots, mults, c.Degree);
    }

    private static Q[][] Homogeneous(Point3D[] poles, double[]? weights)
        => poles.Select((p, i) =>
        {
            double w = weights?[i] ?? 1.0;
            Q qw = Q.Of(w);
            return new[] { Q.Of(p.X) * qw, Q.Of(p.Y) * qw, Q.Of(p.Z) * qw, qw };
        }).ToArray();

    /// <summary>Each span's ends and just inside them, and a point inside.</summary>
    private IEnumerable<(double U, bool FromLeft)> Params(double[] knots)
    {
        for (int i = 0; i + 1 < knots.Length; i++)
        {
            double a = knots[i], b = knots[i + 1], len = b - a;
            yield return (a, false);
            yield return (a + 1e-7 * len, false);
            yield return (a + (0.2 + 0.6 * Next()) * len, false);
            yield return (b - 1e-7 * len, true);
            if (i + 2 == knots.Length) yield return (b, true);
        }
    }

    private readonly List<string> _failures = [];

    private void Report()
    {
        output.WriteLine($"worst relative error {_worst:E2} ({_worstWhat})");
        foreach (var (path, (err, what)) in _worstByPath) output.WriteLine($"  {path}: worst {err:E2} ({what})");
        foreach (string f in _failures.Take(40)) output.WriteLine(f);
        Assert.True(_failures.Count == 0, $"{_failures.Count} values off; the first: {_failures.FirstOrDefault()}");
    }

    private static double Norm(double[] v) => Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);

    /// <summary>For each order k, the largest norm of the curve's derivatives of order up to k, and 1.</summary>
    private static double[] Scales(double[][] e)
    {
        var s = new double[e.Length];
        double m = 1.0;
        for (int k = 0; k < e.Length; k++) s[k] = m = Math.Max(m, Norm(e[k]));
        return s;
    }

    /// <summary>For each total order k, the largest norm of the surface's partials of total order up to k, and 1.</summary>
    private static double[] Scales(double[,][] e)
    {
        var s = new double[4];
        double m = 1.0;
        for (int k = 0; k <= 3; k++)
        {
            for (int a = 0; a <= k; a++) m = Math.Max(m, Norm(e[a, k - a]));
            s[k] = m;
        }
        return s;
    }

    private double _worst;
    private string _worstWhat = "";
    private readonly SortedDictionary<string, (double Err, string What)> _worstByPath = [];

    private void Track(string path, double err, string what)
    {
        if (!_worstByPath.TryGetValue(path, out var w) || err > w.Err) _worstByPath[path] = (err, what);
    }

    /// <summary>The error relative to the largest derivative of order up to <paramref name="order"/> (and 1).</summary>
    private void Near(double[] exact, double[] scales, Vector3D actual, string what, int order)
    {
        double s = scales[order];
        double err = Math.Sqrt(Math.Pow(actual.X - exact[0], 2) + Math.Pow(actual.Y - exact[1], 2) + Math.Pow(actual.Z - exact[2], 2)) / s;
        if (err > _worst) { _worst = err; _worstWhat = what; }
        double tol = Tolerance(what, order);
        Track(!what.Contains("adaptor") ? "geometry" : order >= 3 ? "adaptor D3" : "adaptor D0-D2", err, what);
        if (!(err < tol)) _failures.Add($"{what}: {actual} against exact ({exact[0]:R}, {exact[1]:R}, {exact[2]:R}), relative error {err:E2} (bound {tol:E0})");
    }

    [Fact]
    public void Curve_derivatives_by_the_geometry_and_the_adaptor_are_exact()
    {
        foreach (CurveCase c in CurveCases())
        {
            Curve3D curve = Make(c);
            var adaptor = new CurveAdaptor(curve);
            Q[] flat = c.Flat().Select(Q.Of).ToArray();
            Q[][] h = Homogeneous(c.Poles, c.Weights);
            foreach (var (u, fromLeft) in Params(c.Knots))
            {
                double[][] e = Quotient(Derivatives(h, flat, c.Degree, Q.Of(u), 4, fromLeft));
                double[] all = Scales(e);
                string at = $"{c.Name} at u = {u:R}";
                Point3D p0 = curve.EvalD0(u);
                Near(e[0], all, new Vector3D(p0.X, p0.Y, p0.Z), $"{at}: D0", 0);
                var d3 = curve.EvalD3(u);
                Near(e[0], all, new Vector3D(d3.Point.X, d3.Point.Y, d3.Point.Z), $"{at}: D3 point", 0);
                Near(e[1], all, d3.D1, $"{at}: D3 C'", 1);
                Near(e[2], all, d3.D2, $"{at}: D3 C''", 2);
                Near(e[3], all, d3.D3, $"{at}: D3 C'''", 3);
                var d1 = curve.EvalD1(u);
                Near(e[0], all, new Vector3D(d1.Point.X, d1.Point.Y, d1.Point.Z), $"{at}: D1 point", 0);
                Near(e[1], all, d1.D1, $"{at}: D1 C'", 1);
                var d2 = curve.EvalD2(u);
                Near(e[2], all, d2.D2, $"{at}: D2 C''", 2);
                for (int n = 1; n <= 4; n++) Near(e[n], all, curve.EvalDN(u, n), $"{at}: DN {n}", n);
                // the adaptor (its cache inside the spans)
                Point3D a0 = adaptor.EvalD0(u);
                Near(e[0], all, new Vector3D(a0.X, a0.Y, a0.Z), $"{at}: adaptor D0", 0);
                var a1 = adaptor.EvalD1(u);
                Near(e[1], all, a1.D1, $"{at}: adaptor D1", 1);
                var a2 = adaptor.EvalD2(u);
                Near(e[0], all, new Vector3D(a2.Point.X, a2.Point.Y, a2.Point.Z), $"{at}: adaptor D2 point", 0);
                Near(e[1], all, a2.D1, $"{at}: adaptor D2 C'", 1);
                Near(e[2], all, a2.D2, $"{at}: adaptor D2 C''", 2);
                var a3 = adaptor.EvalD3(u);
                Near(e[3], all, a3.D3, $"{at}: adaptor D3 C'''", 3);
            }
        }
        Report();
    }

    [Fact]
    public void A_2D_curves_derivatives_by_the_geometry_and_the_adaptor_are_exact()
    {
        const int degree = 20;
        double[] knots = [0, 0.3, 1];
        int[] mults = [degree + 1, 2, degree + 1];
        int n = mults.Sum() - degree - 1;
        var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), 0)).ToArray();
        double[] weights = Tent(n, 3);
        var p2 = new NCollection_Array1<Point2D>(1, n);
        var w = new NCollection_Array1<double>(1, n);
        for (int i = 0; i < n; i++) { p2[i + 1] = new Point2D(poles[i].X, poles[i].Y); w[i + 1] = weights[i]; }
        var k = new NCollection_Array1<double>(1, 3);
        var m = new NCollection_Array1<int>(1, 3);
        for (int i = 0; i < 3; i++) { k[i + 1] = knots[i]; m[i + 1] = mults[i]; }
        var curve = new BSplineCurve2D(p2, w, k, m, degree);
        var adaptor = new CurveAdaptor2D(curve);
        Q[] flat = knots.SelectMany((x, i) => Enumerable.Repeat(x, mults[i])).Select(Q.Of).ToArray();
        Q[][] h = Homogeneous(poles, weights);
        foreach (var (u, fromLeft) in Params(knots))
        {
            double[][] e = Quotient(Derivatives(h, flat, degree, Q.Of(u), 3, fromLeft));
            double[] all = Scales(e);
            string at = $"2D degree 20 at u = {u:R}";
            var d2 = curve.EvalD2(u);
            Near(e[0], all, new Vector3D(d2.Point.X, d2.Point.Y, 0), $"{at}: D2 point", 0);
            Near(e[1], all, new Vector3D(d2.D1.X, d2.D1.Y, 0), $"{at}: D2 C'", 1);
            Near(e[2], all, new Vector3D(d2.D2.X, d2.D2.Y, 0), $"{at}: D2 C''", 2);
            Point2D a0 = adaptor.EvalD0(u);
            Near(e[0], all, new Vector3D(a0.X, a0.Y, 0), $"{at}: adaptor D0", 0);
            var a3 = adaptor.EvalD3(u);
            Near(e[1], all, new Vector3D(a3.D1.X, a3.D1.Y, 0), $"{at}: adaptor C'", 1);
            Near(e[2], all, new Vector3D(a3.D2.X, a3.D2.Y, 0), $"{at}: adaptor C''", 2);
            Near(e[3], all, new Vector3D(a3.D3.X, a3.D3.Y, 0), $"{at}: adaptor C'''", 3);
        }
        Report();
    }

    // ---- surfaces ----

    private sealed record SurfaceCase(string Name, int UDegree, int VDegree, double[] UKnots, int[] UMults, double[] VKnots,
                                      int[] VMults, Point3D[,] Poles, double[,]? Weights);

    private IEnumerable<SurfaceCase> SurfaceCases()
    {
        (int, int, bool, bool)[] shapes =
        [
            (20, 3, false, true),   // the G2 lane's kind of face: Bezier, steep weights
            (3, 20, false, true),   // the same transposed (the cache's rows along v)
            (15, 16, true, false),  // multi-span, non-rational, both above the gate
            (20, 2, true, true),    // multi-span, rational
            (15, 5, true, true),    // one direction above the gate, one a typical low degree
            (8, 3, false, true),    // degree 6 to 14 with spread weights (decision 90224): Bezier
            (3, 10, true, true),    // the same transposed, multi-span
            (14, 6, true, true),    // both directions past the weight gate's degree
        ];
        foreach (var (du, dv, multi, rational) in shapes)
        {
            double[] uk = multi ? [0, 0.4, 1] : [0, 1];
            int[] um = multi ? [du + 1, 1, du + 1] : [du + 1, du + 1];
            double[] vk = multi ? [-1, 0.5, 2] : [0, 1];
            int[] vm = multi ? [dv + 1, 2, dv + 1] : [dv + 1, dv + 1];
            int nu = um.Sum() - du - 1, nv = vm.Sum() - dv - 1;
            var poles = new Point3D[nu, nv];
            var weights = new double[nu, nv];
            double[] tu = Tent(nu, 4), tv = Tent(nv, 1);
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    poles[i, j] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
                    weights[i, j] = du >= dv ? tu[i] * tv[j] : Tent(nv, 4)[j] * Tent(nu, 1)[i];
                }
            string name = $"{du}x{dv} {(multi ? "multi-span" : "Bezier")} {(rational ? "rational" : "non-rational")}";
            yield return new SurfaceCase(name, du, dv, uk, um, vk, vm, poles, rational ? weights : null);
        }
    }

    private static Surface Make(SurfaceCase c)
    {
        int nu = c.Poles.GetLength(0), nv = c.Poles.GetLength(1);
        var poles = new NCollection_Array2<Point3D>(1, nu, 1, nv);
        var weights = new NCollection_Array2<double>(1, nu, 1, nv);
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                poles[i + 1, j + 1] = c.Poles[i, j];
                weights[i + 1, j + 1] = c.Weights?[i, j] ?? 1.0;
            }
        if (c.UKnots.Length == 2 && c.VKnots.Length == 2)
            return c.Weights is null ? new BezierSurface(poles) : new BezierSurface(poles, weights);
        NCollection_Array1<double> K(double[] k) { var a = new NCollection_Array1<double>(1, k.Length); for (int i = 0; i < k.Length; i++) a[i + 1] = k[i]; return a; }
        NCollection_Array1<int> M(int[] m) { var a = new NCollection_Array1<int>(1, m.Length); for (int i = 0; i < m.Length; i++) a[i + 1] = m[i]; return a; }
        return c.Weights is null
            ? new BSplineSurface(poles, K(c.UKnots), K(c.VKnots), M(c.UMults), M(c.VMults), c.UDegree, c.VDegree)
            : new BSplineSurface(poles, weights, K(c.UKnots), K(c.VKnots), M(c.UMults), M(c.VMults), c.UDegree, c.VDegree);
    }

    /// <summary>The exact partial derivatives S_ab, a + b ≤ 3, as [a, b] → 3 values.</summary>
    private static double[,][] Exact(SurfaceCase c, double u, double v, bool uLeft, bool vLeft)
    {
        int nu = c.Poles.GetLength(0), nv = c.Poles.GetLength(1);
        Q[] fu = c.UKnots.SelectMany((x, i) => Enumerable.Repeat(x, c.UMults[i])).Select(Q.Of).ToArray();
        Q[] fv = c.VKnots.SelectMany((x, i) => Enumerable.Repeat(x, c.VMults[i])).Select(Q.Of).ToArray();
        // along v for each row of poles, then along u
        var rows = new Q[nu][][];
        for (int i = 0; i < nu; i++)
        {
            var row = Enumerable.Range(0, nv).Select(j =>
            {
                Q w = Q.Of(c.Weights?[i, j] ?? 1.0);
                Point3D p = c.Poles[i, j];
                return new[] { Q.Of(p.X) * w, Q.Of(p.Y) * w, Q.Of(p.Z) * w, w };
            }).ToArray();
            rows[i] = Derivatives(row, fv, c.VDegree, Q.Of(v), 3, vLeft);
        }
        var a = new Q[4, 4][];
        for (int b = 0; b <= 3; b++)
        {
            Q[][] column = Enumerable.Range(0, nu).Select(i => rows[i][b]).ToArray();
            Q[][] du = Derivatives(column, fu, c.UDegree, Q.Of(u), 3 - b, uLeft);
            for (int k = 0; k <= 3 - b; k++) a[k, b] = du[k];
        }
        var s = new Q[4, 4][];
        var result = new double[4, 4][];
        for (int total = 0; total <= 3; total++)
            for (int k = 0; k <= total; k++)
            {
                int l = total - k;
                s[k, l] = new Q[3];
                for (int cc = 0; cc < 3; cc++)
                {
                    Q value = a[k, l][cc];
                    for (int i = 0; i <= k; i++)
                        for (int j = 0; j <= l; j++)
                            if (i + j > 0)
                                value -= new Q(Binomial(k, i) * Binomial(l, j), 1) * a[i, j][3] * s[k - i, l - j][cc];
                    s[k, l][cc] = value / a[0, 0][3];
                }
                result[k, l] = s[k, l].Select(x => x.ToDouble()).ToArray();
            }
        return result;
    }

    [Fact]
    public void Surface_derivatives_by_the_geometry_and_the_adaptor_are_exact()
    {
        foreach (SurfaceCase c in SurfaceCases())
        {
            Surface surface = Make(c);
            var adaptor = new SurfaceAdaptor(surface);
            var us = Params(c.UKnots).ToArray();
            var vs = Params(c.VKnots).ToArray();
            for (int i = 0; i < us.Length; i++)
            {
                var (u, uLeft) = us[i];
                var (v, vLeft) = vs[(3 * i + 1) % vs.Length];
                double[,][] e = Exact(c, u, v, uLeft, vLeft);
                double[] all = Scales(e);
                double[] scale1 = all;
                string at = $"{c.Name} at ({u:R}, {v:R})";
                Point3D p0 = surface.EvalD0(u, v);
                Near(e[0, 0], all, new Vector3D(p0.X, p0.Y, p0.Z), $"{at}: D0", 0);
                var d3 = surface.EvalD3(u, v);
                Near(e[0, 0], all, new Vector3D(d3.Point.X, d3.Point.Y, d3.Point.Z), $"{at}: D3 point", 0);
                Near(e[1, 0], all, d3.D1U, $"{at}: S_u", 1);
                Near(e[0, 1], all, d3.D1V, $"{at}: S_v", 1);
                Near(e[2, 0], all, d3.D2U, $"{at}: S_uu", 2);
                Near(e[0, 2], all, d3.D2V, $"{at}: S_vv", 2);
                Near(e[1, 1], all, d3.D2UV, $"{at}: S_uv", 2);
                Near(e[3, 0], all, d3.D3U, $"{at}: S_uuu", 3);
                Near(e[0, 3], all, d3.D3V, $"{at}: S_vvv", 3);
                Near(e[2, 1], all, d3.D3UUV, $"{at}: S_uuv", 3);
                Near(e[1, 2], all, d3.D3UVV, $"{at}: S_uvv", 3);
                var d1 = surface.EvalD1(u, v);
                Near(e[1, 0], scale1, d1.D1U, $"{at}: D1 S_u", 1);
                Near(e[0, 1], scale1, d1.D1V, $"{at}: D1 S_v", 1);
                var d2 = surface.EvalD2(u, v);
                Near(e[1, 1], all, d2.D2UV, $"{at}: D2 S_uv", 2);
                for (int nu = 0; nu <= 3; nu++)
                    for (int nv = 0; nu + nv <= 3; nv++)
                        if (nu + nv > 0) Near(e[nu, nv], all, surface.EvalDN(u, v, nu, nv), $"{at}: DN ({nu}, {nv})", nu + nv);
                // the adaptor (its cache inside the patches)
                Point3D a0 = adaptor.EvalD0(u, v);
                Near(e[0, 0], all, new Vector3D(a0.X, a0.Y, a0.Z), $"{at}: adaptor D0", 0);
                var a1 = adaptor.EvalD1(u, v);
                Near(e[1, 0], scale1, a1.D1U, $"{at}: adaptor D1 S_u", 1);
                Near(e[0, 1], scale1, a1.D1V, $"{at}: adaptor D1 S_v", 1);
                var a2 = adaptor.EvalD2(u, v);
                Near(e[0, 0], all, new Vector3D(a2.Point.X, a2.Point.Y, a2.Point.Z), $"{at}: adaptor D2 point", 0);
                Near(e[1, 0], all, a2.D1U, $"{at}: adaptor S_u", 1);
                Near(e[0, 1], all, a2.D1V, $"{at}: adaptor S_v", 1);
                Near(e[2, 0], all, a2.D2U, $"{at}: adaptor S_uu", 2);
                Near(e[0, 2], all, a2.D2V, $"{at}: adaptor S_vv", 2);
                Near(e[1, 1], all, a2.D2UV, $"{at}: adaptor S_uv", 2);
            }
        }
        Report();
    }

    [Fact]
    public void Off_the_domain_the_adaptors_evaluate_a_stable_path_curve_or_surface_by_the_geometry()
    {
        // decision 90230: outside a stable-path span's [start, end] (an end span asked for a parameter off the domain)
        // the adaptors' Bernstein cache would extrapolate with alternating terms (up to 30 times OCCT's adaptor), so
        // they evaluate the geometry itself; the same values to the bit, in every direction a surface can leave by
        foreach (SurfaceCase c in SurfaceCases())
        {
            Surface surface = Make(c);
            var adaptor = new SurfaceAdaptor(surface);
            double u0 = c.UKnots[0], u1 = c.UKnots[^1], v0 = c.VKnots[0], v1 = c.VKnots[^1];
            double um = 0.37 * u0 + 0.63 * u1, vm = 0.41 * v0 + 0.59 * v1;
            (double, double)[] off =
            [
                (u0 - 0.3 * (u1 - u0), vm), (u1 + 0.1 * (u1 - u0), vm), (um, v0 - 0.2 * (v1 - v0)), (um, v1 + 0.3 * (v1 - v0)),
                (u0 - 0.1 * (u1 - u0), v1 + 0.1 * (v1 - v0)),
            ];
            foreach (var (u, v) in off)
            {
                // the cache first built inside, then asked off (the order the adaptors meet in practice)
                adaptor.EvalD0(um, vm);
                string at = $"{c.Name} at ({u:R}, {v:R})";
                Assert.True(surface.EvalD0(u, v).Equals(adaptor.EvalD0(u, v)), $"{at}: D0");
                Assert.True(surface.EvalD1(u, v).Equals(adaptor.EvalD1(u, v)), $"{at}: D1");
                Assert.True(surface.EvalD2(u, v).Equals(adaptor.EvalD2(u, v)), $"{at}: D2");
            }
        }
        foreach (bool multi in new[] { false, true })
        {
            const int degree = 20;
            double[] knots = multi ? [0, 0.3, 1] : [0, 1];
            int[] mults = multi ? [degree + 1, 2, degree + 1] : [degree + 1, degree + 1];
            int n = mults.Sum() - degree - 1;
            double[] weights = Tent(n, 3);
            var p3 = new NCollection_Array1<Point3D>(1, n);
            var p2 = new NCollection_Array1<Point2D>(1, n);
            var w = new NCollection_Array1<double>(1, n);
            for (int i = 0; i < n; i++)
            {
                p3[i + 1] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
                p2[i + 1] = new Point2D(p3[i + 1].X, p3[i + 1].Y);
                w[i + 1] = weights[i];
            }
            var k = new NCollection_Array1<double>(1, knots.Length);
            var m = new NCollection_Array1<int>(1, knots.Length);
            for (int i = 0; i < knots.Length; i++) { k[i + 1] = knots[i]; m[i + 1] = mults[i]; }
            Curve3D curve = multi ? new BSplineCurve3D(p3, w, k, m, degree) : new BezierCurve3D(p3, w);
            Curve2D curve2d = multi ? new BSplineCurve2D(p2, w, k, m, degree) : new BezierCurve2D(p2, w);
            var adaptor = new CurveAdaptor(curve);
            var adaptor2d = new CurveAdaptor2D(curve2d);
            foreach (double u in new[] { -0.3, -0.02, 1.02, 1.3 })
            {
                adaptor.EvalD0(0.5);
                adaptor2d.EvalD0(0.5);
                string at = $"{(multi ? "B-spline" : "Bezier")} degree 20 at {u:R}";
                Assert.True(curve.EvalD0(u).Equals(adaptor.EvalD0(u)), $"{at}: D0");
                Assert.True(curve.EvalD1(u).Equals(adaptor.EvalD1(u)), $"{at}: D1");
                Assert.True(curve.EvalD2(u).Equals(adaptor.EvalD2(u)), $"{at}: D2");
                Assert.True(curve.EvalD3(u).Equals(adaptor.EvalD3(u)), $"{at}: D3");
                Assert.True(curve2d.EvalD0(u).Equals(adaptor2d.EvalD0(u)), $"{at}: 2D D0");
                Assert.True(curve2d.EvalD1(u).Equals(adaptor2d.EvalD1(u)), $"{at}: 2D D1");
                Assert.True(curve2d.EvalD2(u).Equals(adaptor2d.EvalD2(u)), $"{at}: 2D D2");
                Assert.True(curve2d.EvalD3(u).Equals(adaptor2d.EvalD3(u)), $"{at}: 2D D3");
            }
        }
    }

    // ---- Segment (decision 90225) ----

    [Fact]
    public void Segments_of_high_degree_and_weighted_Beziers_evaluate_as_the_original()
    {
        double worst = 0;
        string worstWhat = "";
        foreach (int degree in new[] { 8, 14, 20, 25 })
        {
            foreach (bool rational in new[] { false, true })
            {
                if (!rational && degree <= 14)
                {
                    continue; // OCCT's Segment, to the bit
                }
                var poles = new NCollection_Array1<Point3D>(1, degree + 1);
                var weights = new NCollection_Array1<double>(1, degree + 1);
                double[] tent = Tent(degree + 1, 4);
                for (int i = 1; i <= degree + 1; i++)
                {
                    poles[i] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
                    weights[i] = tent[i - 1];
                }
                foreach (var (u1, u2) in new[] { (0.3, 0.9), (0.9, 0.2), (-0.05, 1.02) })
                {
                    var original = rational ? new BezierCurve3D(poles, weights) : new BezierCurve3D(poles);
                    var piece = rational ? new BezierCurve3D(poles, weights) : new BezierCurve3D(poles);
                    piece.Segment(u1, u2);
                    for (int i = 0; i <= 20; i++)
                    {
                        double s = i / 20.0;
                        double err = original.EvalD0(u1 + s * (u2 - u1)).DistanceTo(piece.EvalD0(s)) / 10;
                        if (err > worst) { worst = err; worstWhat = $"curve degree {degree} {(rational ? "1..1e4..1" : "non-rational")} [{u1}, {u2}] at {s}"; }
                    }
                }
            }
        }
        foreach (var (du, dv) in new[] { (8, 3), (20, 3), (3, 16) })
        {
            var poles = new NCollection_Array2<Point3D>(1, du + 1, 1, dv + 1);
            var weights = new NCollection_Array2<double>(1, du + 1, 1, dv + 1);
            double[] tu = Tent(du + 1, du >= dv ? 4 : 1), tv = Tent(dv + 1, du >= dv ? 1 : 4);
            for (int i = 1; i <= du + 1; i++)
                for (int j = 1; j <= dv + 1; j++)
                {
                    poles[i, j] = new Point3D(Coarse(10), Coarse(10), Coarse(10));
                    weights[i, j] = tu[i - 1] * tv[j - 1];
                }
            var original = new BezierSurface(poles, weights);
            var piece = new BezierSurface(poles, weights);
            piece.Segment(0.2, 0.95, 0.9, 0.1);
            for (int i = 0; i <= 10; i++)
                for (int j = 0; j <= 10; j++)
                {
                    double s = i / 10.0, t = j / 10.0;
                    double err = original.EvalD0(0.2 + s * 0.75, 0.9 - t * 0.8).DistanceTo(piece.EvalD0(s, t)) / 10;
                    if (err > worst) { worst = err; worstWhat = $"surface {du}x{dv} at ({s}, {t})"; }
                }
        }
        output.WriteLine($"worst relative error {worst:E2} ({worstWhat})");
        // 1.7e-12 at the worst, on the piece reaching outside [0, 1] (extrapolation is not a convex combination);
        // OCCT's power-basis Segment (aa9183011): see decision 90225
        Assert.True(worst < 5e-12, $"worst relative error {worst:E2} ({worstWhat})");
    }

    // ---- closed form ----

    [Fact]
    public void A_quarter_circle_raised_to_degree_20_keeps_its_radius_tangent_and_curvature()
    {
        // the quarter of the circle of radius 7 as a rational quadratic, raised to degree 20, with knots inserted
        var poles = new NCollection_Array1<Point3D>(1, 3);
        poles[1] = new Point3D(7, 0, 0); poles[2] = new Point3D(7, 7, 0); poles[3] = new Point3D(0, 7, 0);
        var w = new NCollection_Array1<double>(1, 3);
        w[1] = 1; w[2] = Math.Sqrt(0.5); w[3] = 1;
        var k = new NCollection_Array1<double>(1, 2); k[1] = 0; k[2] = 1;
        var m = new NCollection_Array1<int>(1, 2); m[1] = 3; m[2] = 3;
        var curve = new BSplineCurve3D(poles, w, k, m, 2);
        curve.IncreaseDegree(20);
        curve.InsertKnot(0.3, 1);
        curve.InsertKnot(0.7, 3);
        var adaptor = new CurveAdaptor(curve);
        double worst = 0;
        for (int i = 0; i <= 200; i++)
        {
            double u = i / 200.0;
            foreach (var (p, d1, d2) in new[] { Geometry(curve.EvalD2(u)), Geometry(adaptor.EvalD2(u)) })
            {
                var r = new Vector3D(p.X, p.Y, p.Z);
                double radius = r.Magnitude;
                double radial = r.Dot(d1) / (radius * d1.Magnitude);
                double curvature = d1.CrossMagnitude(d2) / Math.Pow(d1.Magnitude, 3);
                worst = Math.Max(worst, Math.Max(Math.Abs(radius / 7 - 1), Math.Max(Math.Abs(radial), Math.Abs(curvature * 7 - 1))));
            }
        }
        output.WriteLine($"worst relative error {worst:E2}");
        Assert.True(worst < 1e-12, $"worst relative error {worst:E2}");

        static (Point3D, Vector3D, Vector3D) Geometry(Curve3D.ResD2 d) => (d.Point, d.D1, d.D2);
    }
}
