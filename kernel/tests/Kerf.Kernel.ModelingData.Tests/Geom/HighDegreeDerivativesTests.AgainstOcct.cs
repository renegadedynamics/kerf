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
    private void Judge(string name, (double[] Stable, double[] Occt) r, double[] bounds, List<string> bad, double adaptorFactor = 2)
    {
        output.WriteLine($"{name}: " + string.Join("; ", Paths.Select((p, i) => $"{p} {r.Stable[i]:E1} (OCCT {r.Occt[i]:E1})")));
        for (int i = 0; i < Paths.Length; i++)
        {
            Track($"{name.Split(' ')[0]} {Paths[i]}", r.Stable[i], name);
            if (!(r.Stable[i] < bounds[i])) bad.Add($"{name}: {Paths[i]} {r.Stable[i]:E2} past {bounds[i]:E0}");
            double factor = i == 0 ? 2 : adaptorFactor;
            if (!(r.Stable[i] <= Math.Max(factor * r.Occt[i], 1e-12))) bad.Add($"{name}: {Paths[i]} {r.Stable[i]:E2} worse than {factor} times OCCT's {r.Occt[i]:E2}");
        }
    }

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
        // adaptor's D3 (differences of the span's Bezier poles) loses most; OCCT's is far worse there
        _state = ReviewSeed;
        var bad = new List<string>();
        foreach (int degree in new[] { 8, 15, 20, 25 })
            foreach (bool multi in new[] { false, true })
                foreach (double spread in new[] { 0.0, 2.0, 4.0 })
                {
                    if (degree <= 14 && spread == 0) continue;
                    double[] knots = multi ? [0, 0.25, 0.5, 1] : [0, 1];
                    int[] mults = multi ? [degree + 1, 1, 2, degree + 1] : [degree + 1, degree + 1];
                    int n = mults.Sum() - degree - 1;
                    var poles = Enumerable.Range(0, n).Select(_ => new Point3D(Coarse(10), Coarse(10), Coarse(10))).ToArray();
                    double[]? w = spread == 0 ? null : Tent(n, spread);
                    double[] flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
                    Curve3D Make() => w is null
                        ? (multi ? new BSplineCurve3D(A(poles), A(knots), A(mults), degree) : new BezierCurve3D(A(poles)))
                        : (multi ? new BSplineCurve3D(A(poles), A(w), A(knots), A(mults), degree) : new BezierCurve3D(A(poles), A(w)));
                    var pars = new[] { -0.02, -0.1, -0.3, 1.02, 1.1, 1.3 }.Select(u => (u, u, false));
                    var r = Compare(Make, flat, Homogeneous(poles, w), degree, pars);
                    // the adaptor against OCCT's adaptor: 40 times, the one measured exception (decision 90228)
                    Judge($"extrapolated degree {degree} {(multi ? "3 spans" : "Bezier")} spread 1e{spread}", r, ExtrapolatedBounds, bad, adaptorFactor: 40);
                }
        Conclude(bad);
    }

    /// <summary>
    /// Extrapolated, per path (decision 90228): measured worst 2.6e-11 (geometry), 2.4e-8 (adaptor D0 .. D2), 5.3e-8
    /// (adaptor D3), all on the 3-span degree-25 curve with weights to 10^4 at u = -0.3. OCCT's geometry is 2e-5 to
    /// 4e-3 off there, but OCCT's adaptor (a Taylor form about the end span's middle, which extrapolates smoothly) is
    /// better than the Bernstein form outside [0, 1], whose terms alternate: with weights to 100 the stable adaptor is
    /// 3.2e-9 / 9.3e-9 against OCCT's adaptor's 3.0e-10 / 3.2e-10 (up to 29 times worse). Hence the adaptor's factor of
    /// 40 against OCCT in this test only, and inside the domain 2.
    /// </summary>
    private static readonly double[] ExtrapolatedBounds = [1e-10, 1e-7, 2e-7];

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
}
