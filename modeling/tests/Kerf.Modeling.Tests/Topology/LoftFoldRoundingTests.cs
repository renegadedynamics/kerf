// Decision 98202: the loft fold proof's normals' cones widen each control vector by a rigorous bound on its rounding;
// checked against exact rational arithmetic on the inputs a reasoned allowance misses (weights 2^-10 to 2^10, 1e6 from
// the origin, degrees to 9).
namespace Kerf.Modeling.Tests.Topology;

using System.Numerics;
using Kerf.Modeling;

public class LoftFoldRoundingTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // An exact rational, for the exact control vectors
    private readonly record struct R(BigInteger N, BigInteger D)
    {
        public static R Of(double x)
        {
            if (x == 0)
                return new R(0, 1);
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0)
                exponent = 1;
            else
                mantissa |= 1L << 52;
            exponent -= 1075;
            BigInteger n = bits < 0 ? -mantissa : mantissa;
            return exponent >= 0 ? new R(n << exponent, 1) : new R(n, BigInteger.One << -exponent);
        }

        public static R Int(long n) => new(n, 1);
        // Reduced by their gcd, so chains of Boehm's steps stay small
        private static R Reduced(BigInteger n, BigInteger d)
        {
            var g = BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new R(n, d) : new R(n / g, d / g);
        }
        public static R operator +(R a, R b) => Reduced((a.N * b.D) + (b.N * a.D), a.D * b.D);
        public static R operator -(R a, R b) => Reduced((a.N * b.D) - (b.N * a.D), a.D * b.D);
        public static R operator *(R a, R b) => Reduced(a.N * b.N, a.D * b.D);
        public static R operator /(R a, R b) => b.N.Sign < 0 ? Reduced(-a.N * b.D, a.D * -b.N) : Reduced(a.N * b.D, a.D * b.N);

        public double Distance(double x)
        {
            var d = this - Of(x);
            if (d.N.IsZero)
                return 0;
            long shift = 80 - ((long)BigInteger.Abs(d.N).GetBitLength() - (long)d.D.GetBitLength());
            BigInteger q = shift >= 0 ? (d.N << (int)shift) / d.D : d.N / (d.D << (int)-shift);
            return Math.Abs((double)q * Math.Pow(2, -shift));
        }
    }

    private static R Binomial(int n, int k)
    {
        BigInteger r = 1;
        for (int i = 1; i <= k; i++)
            r = r * (n - k + i) / i;
        return new R(r, 1);
    }

    // The exact control vectors in the proof's order: the poles' differences, or the product A_d·w − A·w_d
    private static R[][] Exact(H4[,] poles, bool inU, bool rational)
    {
        var (p, q) = (poles.GetLength(0) - 1, poles.GetLength(1) - 1);
        R[] H(int i, int j) => [R.Of(poles[i, j].X), R.Of(poles[i, j].Y), R.Of(poles[i, j].Z), R.Of(poles[i, j].W)];
        var (m, n) = inU ? (p, q + 1) : (p + 1, q);
        var degree = R.Int(inU ? p : q);
        var ad = new R[m * n][];
        var wd = new R[m * n];
        for (int i = 0; i < m; i++)
            for (int j = 0; j < n; j++)
            {
                var (a, b) = inU ? (H(i + 1, j), H(i, j)) : (H(i, j + 1), H(i, j));
                ad[i * n + j] = [degree * (a[0] - b[0]), degree * (a[1] - b[1]), degree * (a[2] - b[2])];
                wd[i * n + j] = degree * (a[3] - b[3]);
            }
        if (!rational)
            return ad;
        int dp = inU ? p - 1 : p, dq = inU ? q : q - 1, du = dp + p, dv = dq + q;
        var result = new R[(du + 1) * (dv + 1)][];
        for (int k = 0; k < result.Length; k++)
            result[k] = [R.Int(0), R.Int(0), R.Int(0)];
        for (int i1 = 0; i1 <= dp; i1++)
            for (int j1 = 0; j1 <= dq; j1++)
                for (int i2 = 0; i2 <= p; i2++)
                    for (int j2 = 0; j2 <= q; j2++)
                    {
                        var c = Binomial(dp, i1) * Binomial(p, i2) / Binomial(du, i1 + i2) * Binomial(dq, j1) * Binomial(q, j2) / Binomial(dv, j1 + j2);
                        var (h, at, into) = (H(i2, j2), i1 * (dq + 1) + j1, (i1 + i2) * (dv + 1) + j1 + j2);
                        for (int x = 0; x < 3; x++)
                            result[into][x] = result[into][x] + c * ((h[3] * ad[at][x]) - (wd[at] * h[x]));
                    }
        return result;
    }

    [Theory]
    [InlineData(3, 3, 0.0, 10.0, false, 1)]
    [InlineData(3, 3, 0.0, 10.0, true, 2)]
    [InlineData(3, 2, 1e6, 1.0, true, 3)]
    [InlineData(5, 4, 1e3, 1e-3, true, 4)]
    [InlineData(9, 2, 1e4, 3.0, true, 5)]
    [InlineData(3, 3, 1e6, 1.0, false, 6)]
    public void Each_control_vector_is_within_its_bound_of_the_exact(int p, int q, double at, double spread, bool rational, int seed)
    {
        var random = new Random(seed);
        var poles = new H4[p + 1, q + 1];
        double scale = 0;
        for (int i = 0; i <= p; i++)
            for (int j = 0; j <= q; j++)
            {
                var point = new Point3D(at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5));
                scale = Math.Max(scale, Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z))));
                // Weights powers of 2: the poles' products exact, so their bound starts at 0
                poles[i, j] = H4.Of(point, rational ? Math.Pow(2, random.Next(-10, 11)) : 4);
            }
        foreach (var inU in new[] { true, false })
        {
            var (vectors, fixedError, perLength) = ControlledLoft.ControlVectorsOf(poles, inU, 0, scale);
            var exact = Exact(poles, inU, rational);
            Assert.Equal(exact.Length, vectors.Length);
            for (int k = 0; k < vectors.Length; k++)
            {
                var (x, y, z) = (exact[k][0].Distance(vectors[k].X), exact[k][1].Distance(vectors[k].Y), exact[k][2].Distance(vectors[k].Z));
                var off = Math.Sqrt(x * x + y * y + z * z);
                var bound = fixedError + perLength * vectors[k].Magnitude;
                Assert.True(off <= bound, $"{(inU ? "u" : "v")} vector {k}: {off:G3} off, past its bound {bound:G3}");
            }
        }
    }

    // Decision 98205: each pole's bound carried through Boehm's insertions (HCurve.InsertKnots with bounds) holds the
    // computed poles against exact rational insertion: knots 1e-10 apart, weights 1e-3 to 1e3, 1e4 from the origin, the
    // knots inserted to full multiplicity and some halfway
    [Theory]
    [InlineData(3, false, 0.0, 1)]
    [InlineData(3, true, 0.0, 2)]
    [InlineData(3, true, 1e4, 3)]
    [InlineData(5, true, 1e4, 4)]
    [InlineData(2, true, 1e6, 5)]
    [InlineData(7, false, 1e3, 6)]
    public void Each_poles_carried_bound_holds_it_against_exact_insertion(int p, bool extremeWeights, double at, int seed)
    {
        var random = new Random(seed);
        // Knots: clamped, inner ones random with a pair 1e-10 apart and another 2.6e-9 apart
        var inner = new List<double> { 0.37, 0.37 + 1e-10, 0.6, 0.6 + 2.6e-9 };
        for (int k = 0; k < 6; k++)
            inner.Add(random.NextDouble());
        inner.Sort();
        var knots = new List<double>();
        for (int k = 0; k <= p; k++)
            knots.Add(0);
        knots.AddRange(inner);
        for (int k = 0; k <= p; k++)
            knots.Add(1);
        var n = knots.Count - p - 1;
        var poles = new H4[n];
        double scale = 0;
        for (int i = 0; i < n; i++)
        {
            var point = new Point3D(at + 10 * (random.NextDouble() - 0.5), at + 10 * (random.NextDouble() - 0.5), at + 10 * (random.NextDouble() - 0.5));
            scale = Math.Max(scale, Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z))));
            var w = extremeWeights ? (i % 2 == 0 ? 1e-3 : 1e3) * (1 + random.NextDouble()) : 1;
            poles[i] = H4.Of(point, w);
        }
        // The exact poles are these doubles; S bounds their points (each read back within an ulp: a few ulps over)
        scale *= 1 + 1e-15;
        var curve = new HCurve(p, [.. knots], (H4[])poles.Clone());
        double[]? bounds = new double[n];
        var inserted = new List<double>();
        foreach (var knot in inner.Distinct())
            for (int t = 1; t < p; t++)
                inserted.Add(knot);
        inserted.Add(0.5 * (inner[0] + inner[1]));
        inserted.Add(0.99);
        curve.InsertKnots(inserted, ref bounds);
        // Exact Boehm insertion in rationals, the same order
        var exactKnots = knots.Select(R.Of).ToList();
        var exact = poles.Select(h => new[] { R.Of(h.X), R.Of(h.Y), R.Of(h.Z), R.Of(h.W) }).ToList();
        foreach (var u in inserted)
        {
            var ru = R.Of(u);
            int k = p;
            while (k + 1 <= exact.Count - 1 && Compare(exactKnots[k + 1], ru) <= 0)
                k++;
            var next = new List<R[]>();
            for (int i = 0; i <= exact.Count; i++)
            {
                if (i <= k - p)
                    next.Add(exact[i]);
                else if (i <= k)
                {
                    var alpha = (ru - exactKnots[i]) / (exactKnots[i + p] - exactKnots[i]);
                    var beta = R.Int(1) - alpha;
                    next.Add([.. Enumerable.Range(0, 4).Select(c => alpha * exact[i][c] + beta * exact[i - 1][c])]);
                }
                else
                    next.Add(exact[i - 1]);
            }
            exact = next;
            exactKnots.Insert(k + 1, ru);
        }
        Assert.Equal(exact.Count, curve.Poles.Length);
        double worst = 0;
        for (int i = 0; i < exact.Count; i++)
        {
            var h = curve.Poles[i];
            var w = exact[i][3].Distance(0);
            var allowed = bounds![i] * scale * w;
            var off = Math.Max(exact[i][0].Distance(h.X), Math.Max(exact[i][1].Distance(h.Y), exact[i][2].Distance(h.Z)));
            Assert.True(off <= allowed, $"pole {i}: {off:G3} off, past {allowed:G3}");
            Assert.True(exact[i][3].Distance(h.W) <= bounds[i] * w, $"pole {i}'s weight");
            worst = Math.Max(worst, allowed > 0 ? off / allowed : 0);
        }
        output.WriteLine($"worst {worst:G3} of the bound; largest bound {bounds!.Max():G3}");
    }

    private static int Compare(R a, R b) => (a - b).N.Sign * (a - b).D.Sign;
}
