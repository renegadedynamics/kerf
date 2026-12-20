// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Geometry;
using Xunit.Abstractions;
using H = Kerf.Construction.FaceFoldProof.H;
using Piece = Kerf.Construction.FaceFoldProof.Piece;
using V = Kerf.Construction.FaceFoldProof.V;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Decision 98201: the fold proof's rounding (<see cref="FaceFoldProof"/>) bounded rigorously, checked against exact
/// rational arithmetic on the inputs a reasoned allowance misses: weights 2⁻¹⁰ to 2¹⁰, 1e6 from the origin, degrees to 9,
/// chains of cuts; the converter's patches with knots 1e-9 apart and weights 1e-3 to 1e3; and a rectangle whose bound
/// lies within Segment's tolerance of a knot.
/// </summary>
public class FoldProofRoundingTests(ITestOutputHelper output)
{
    // An exact rational (as ProofRoundingTests')
    internal readonly record struct Q(BigInteger N, BigInteger D)
    {
        public static Q Of(double x)
        {
            if (x == 0)
                return new Q(0, 1);
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool negative = bits < 0;
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0)
                exponent = 1;
            else
                mantissa |= 1L << 52;
            exponent -= 1075;
            BigInteger n = negative ? -mantissa : mantissa;
            return exponent >= 0 ? new Q(n << exponent, 1) : Reduced(n, BigInteger.One << -exponent);
        }

        public static Q Int(long n) => new(n, 1);

        private static Q Reduced(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0)
                (n, d) = (-n, -d);
            BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new Q(n, d) : new Q(n / g, d / g);
        }

        public static Q operator +(Q a, Q b) => Reduced((a.N * b.D) + (b.N * a.D), a.D * b.D);
        public static Q operator -(Q a, Q b) => Reduced((a.N * b.D) - (b.N * a.D), a.D * b.D);
        public static Q operator *(Q a, Q b) => Reduced(a.N * b.N, a.D * b.D);
        public static Q operator /(Q a, Q b) => Reduced(a.N * b.D, a.D * b.N);

        public double Distance(double x) => Math.Abs((this - Of(x)).ToDouble());

        public double ToDouble()
        {
            if (N.IsZero)
                return 0;
            long shift = 80 - ((long)BigInteger.Abs(N).GetBitLength() - (long)D.GetBitLength());
            BigInteger q = shift >= 0 ? (N << (int)shift) / D : N / (D << (int)-shift);
            return (double)q * Math.Pow(2, -shift);
        }
    }

    private static Q Binomial(int n, int k)
    {
        BigInteger r = 1;
        for (int i = 1; i <= k; i++)
            r = r * (n - k + i) / i;
        return new Q(r, 1);
    }

    // Exact homogeneous poles [i, j, (x·w, y·w, z·w, w)]
    private static Q[,][] Exact(H[,] poles)
    {
        var (nu, nv) = (poles.GetLength(0), poles.GetLength(1));
        var e = new Q[nu, nv][];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                e[i, j] = [Q.Of(poles[i, j].X), Q.Of(poles[i, j].Y), Q.Of(poles[i, j].Z), Q.Of(poles[i, j].W)];
        return e;
    }

    // The exact de Casteljau cut at the double t, as Piece.Split (t = 0.5 the mean, exactly the same)
    private static (Q[,][] Low, Q[,][] High) ExactSplit(Q[,][] h, bool inU, double t)
    {
        var (nu, nv) = (h.GetLength(0), h.GetLength(1));
        var (low, high) = (new Q[nu, nv][], new Q[nu, nv][]);
        int degree = (inU ? nu : nv) - 1;
        Q tq = Q.Of(t), one = Q.Int(1);
        for (int r = 0; r < (inU ? nv : nu); r++)
        {
            var line = new Q[degree + 1][];
            for (int i = 0; i <= degree; i++)
                line[i] = inU ? h[i, r] : h[r, i];
            void Set(Q[,][] into, int i, Q[] value)
            {
                if (inU)
                    into[i, r] = value;
                else
                    into[r, i] = value;
            }
            Set(low, 0, line[0]);
            Set(high, degree, line[degree]);
            for (int level = 1; level <= degree; level++)
            {
                for (int i = 0; i <= degree - level; i++)
                {
                    var (a, b) = (line[i], line[i + 1]);
                    line[i] = [.. Enumerable.Range(0, 4).Select(c => ((one - tq) * a[c]) + (tq * b[c]))];
                }
                Set(low, level, line[0]);
                Set(high, degree - level, line[degree - level]);
            }
        }
        return (low, high);
    }

    private static Q[] Sub(Q[] a, Q[] b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    private static Q[] Mul(Q s, Q[] a) => [s * a[0], s * a[1], s * a[2]];
    private static Q[] Add(Q[] a, Q[] b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    private static Q[] Zero() => [Q.Int(0), Q.Int(0), Q.Int(0)];

    // The exact control vectors the piece's ControlVectors computes, in its order (see FaceFoldProof.Piece)
    private static Q[][] ExactVectors(Q[,][] h, int p, int q, bool inU, bool rational, int tip, V tipPoint)
    {
        if (inU && tip != 0)
        {
            var hh = ExactFactored(h, p, q, tip == 2, tipPoint);
            int du = 2 * p - 1, dv = 2 * q - 1;
            var result = new Q[(du + 1) * (dv + 1)][];
            for (int k = 0; k < result.Length; k++)
                result[k] = Zero();
            for (int i1 = 0; i1 < p; i1++)
                for (int j1 = 0; j1 < q; j1++)
                {
                    var d = Mul(Q.Int(p), Sub(hh[(i1 + 1) * q + j1], hh[i1 * q + j1]));
                    for (int i2 = 0; i2 <= p; i2++)
                        for (int j2 = 0; j2 <= q; j2++)
                        {
                            var scale = Binomial(p - 1, i1) * Binomial(p, i2) / Binomial(du, i1 + i2) * Binomial(q - 1, j1) * Binomial(q, j2) / Binomial(dv, j1 + j2);
                            var at = (i1 + i2) * (dv + 1) + j1 + j2;
                            result[at] = Add(result[at], Mul(scale * h[i2, j2][3], d));
                        }
                }
            for (int i1 = 0; i1 <= p; i1++)
                for (int j1 = 0; j1 < q; j1++)
                    for (int i2 = 0; i2 < p; i2++)
                        for (int j2 = 0; j2 <= q; j2++)
                        {
                            var scale = Binomial(p, i1) * Binomial(p - 1, i2) / Binomial(du, i1 + i2) * Binomial(q - 1, j1) * Binomial(q, j2) / Binomial(dv, j1 + j2);
                            var wu = Q.Int(p) * (h[i2 + 1, j2][3] - h[i2, j2][3]);
                            var at = (i1 + i2) * (dv + 1) + j1 + j2;
                            result[at] = Sub(result[at], Mul(scale * wu, hh[i1 * q + j1]));
                        }
            return result;
        }
        var (m, n) = inU ? (p, q + 1) : (p + 1, q);
        var degree = inU ? p : q;
        var ad = new Q[m * n][];
        var wd = new Q[m * n];
        for (int i = 0; i < m; i++)
            for (int j = 0; j < n; j++)
            {
                var (a, b) = inU ? (h[i + 1, j], h[i, j]) : (h[i, j + 1], h[i, j]);
                ad[i * n + j] = Mul(Q.Int(degree), Sub(a, b));
                wd[i * n + j] = Q.Int(degree) * (a[3] - b[3]);
            }
        if (!rational)
            return ad;
        int dp = inU ? p - 1 : p, dq = inU ? q : q - 1;
        int degreeU = dp + p, degreeV = dq + q;
        var vectors = new Q[(degreeU + 1) * (degreeV + 1)][];
        for (int k = 0; k < vectors.Length; k++)
            vectors[k] = Zero();
        for (int i1 = 0; i1 <= dp; i1++)
            for (int j1 = 0; j1 <= dq; j1++)
                for (int i2 = 0; i2 <= p; i2++)
                    for (int j2 = 0; j2 <= q; j2++)
                    {
                        var scale = Binomial(dp, i1) * Binomial(p, i2) / Binomial(degreeU, i1 + i2) * Binomial(dq, j1) * Binomial(q, j2) / Binomial(degreeV, j1 + j2);
                        var at = i1 * (dq + 1) + j1;
                        var pole = h[i2, j2];
                        var term = Sub(Mul(pole[3], ad[at]), Mul(wd[at], pole));
                        var into = (i1 + i2) * (degreeV + 1) + j1 + j2;
                        vectors[into] = Add(vectors[into], Mul(scale, term));
                    }
        return vectors;
    }

    private static Q[][] ExactFactored(Q[,][] h, int p, int q, bool high, V tip)
    {
        var hh = new Q[(p + 1) * q][];
        Q[] t = [Q.Of(tip.X), Q.Of(tip.Y), Q.Of(tip.Z)];
        for (int i = 0; i <= p; i++)
            for (int j = 0; j < q; j++)
            {
                var (jj, f) = high ? (j, Q.Int(q) / Q.Int(q - j)) : (j + 1, Q.Int(q) / Q.Int(j + 1));
                var pole = h[i, jj];
                hh[i * q + j] = Mul(f, Sub(pole, Mul(pole[3], t)));
            }
        return hh;
    }

    private static double Off(Q[] exact, V computed)
    {
        var (x, y, z) = (exact[0].Distance(computed.X), exact[1].Distance(computed.Y), exact[2].Distance(computed.Z));
        return Math.Sqrt(x * x + y * y + z * z);
    }

    // A random piece: points near `at` of size `spread`, weights powers of 2 (exact products, so its bound starts at 0);
    // a tip's row (tip 1 low, 2 high) the point T times its weights
    private static Piece RandomPiece(Random random, int p, int q, double at, double spread, bool rational, int tip, out V tipPoint)
    {
        var poles = new H[p + 1, q + 1];
        double scale = 0;
        tipPoint = new V(at + spread * (random.NextDouble() - 0.5), at, at);
        for (int i = 0; i <= p; i++)
            for (int j = 0; j <= q; j++)
            {
                var w = rational ? Math.Pow(2, random.Next(-10, 11)) : 4;
                var point = (tip == 1 && j == 0) || (tip == 2 && j == q)
                    ? tipPoint
                    : new V(at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5));
                scale = Math.Max(scale, Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z))));
                poles[i, j] = H.Of(point, w);
            }
        return new Piece
        {
            P = p, Q = q, Poles = poles, U0 = 0, U1 = 1, V0 = 0, V1 = 1, Error = 0, Scale = scale,
            TipLow = tip == 1, TipHigh = tip == 2, LowTip = tipPoint, HighTip = tipPoint,
        };
    }

    // Every control vector the leaves' cones read (S_u's and S_v's numerators: differences, rational products, a tip's
    // factored numerator) is within its rigorous bound of the exact one, through chains of cuts at a half, 0.3 and 0.7:
    // weights 2⁻¹⁰ to 2¹⁰, 1e6 from the origin, pieces of 1e-3, degrees 2 to 9. And every pole's point within Reach
    [Theory]
    [InlineData(3, 3, 0.0, 10.0, false, 0, 1)]
    [InlineData(3, 3, 0.0, 10.0, true, 0, 2)]
    [InlineData(3, 2, 1e6, 1.0, true, 0, 3)]
    [InlineData(5, 4, 1e3, 1e-3, true, 0, 4)]
    [InlineData(9, 2, 1e4, 3.0, true, 0, 5)]
    [InlineData(3, 3, 1e6, 1.0, false, 0, 6)]
    [InlineData(3, 3, 0.0, 10.0, true, 1, 7)]
    [InlineData(4, 3, 1e5, 2.0, true, 2, 8)]
    [InlineData(2, 2, 1e6, 1e-2, false, 1, 9)]
    public void Control_vectors_and_points_are_within_their_bounds_of_the_exact(int p, int q, double at, double spread, bool rational, int tip, int seed)
    {
        var random = new Random(seed);
        var piece = RandomPiece(random, p, q, at, spread, rational, tip, out var tipPoint);
        var exact = Exact(piece.Poles);
        double[] ts = [0.5, 0.5, 0.3, 0.5, 0.7, 0.5, 0.5, 0.3];
        double worst = 0, worstFloor = 0, worstPoint = 0;
        for (int step = 0; step <= ts.Length; step++)
        {
            foreach (var inU in (ReadOnlySpan<bool>)[true, false])
            {
                Assert.True(piece.ControlVectors(inU, out var vectors, out var floor, out var fixedError, out var perLength));
                var expected = ExactVectors(exact, p, q, inU, rational, piece.TipLow ? 1 : piece.TipHigh ? 2 : 0, tipPoint);
                Assert.Equal(expected.Length, vectors.Length);
                for (int k = 0; k < vectors.Length; k++)
                {
                    var bound = fixedError + perLength * vectors[k].Length;
                    var off = Off(expected[k], vectors[k]);
                    Assert.True(off <= bound, $"step {step}, {(inU ? "u" : "v")} vector {k}: {off:G3} off, past its bound {bound:G3}");
                    worst = Math.Max(worst, off / bound);
                    worstFloor = Math.Max(worstFloor, off / floor);
                }
            }
            if (piece.TipLow != piece.TipHigh)
            {
                var (hh, error) = piece.FactoredVectors();
                var expected = ExactFactored(exact, p, q, piece.TipHigh, tipPoint);
                for (int k = 0; k < hh.Length; k++)
                    Assert.True(Off(expected[k], hh[k]) <= error, $"step {step}, Hh {k}: {Off(expected[k], hh[k]):G3} past {error:G3}");
            }
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                {
                    var w = exact[i, j][3];
                    var point = piece.Poles[i, j].Point;
                    var off = Math.Max((exact[i, j][0] / w).Distance(point.X), Math.Max((exact[i, j][1] / w).Distance(point.Y), (exact[i, j][2] / w).Distance(point.Z)));
                    Assert.True(off <= piece.Reach, $"step {step}, pole ({i}, {j}): its point {off:G3} off, past {piece.Reach:G3}");
                    worstPoint = Math.Max(worstPoint, off / piece.Reach);
                }
            if (step == ts.Length)
                break;
            // Along u and v in turn (along v only away from a tip's row: a tip patch halved across keeps it on one half)
            var alongU = step % 2 == 0;
            var (low, high) = piece.Split(alongU, ts[step]);
            var (exactLow, exactHigh) = ExactSplit(exact, alongU, ts[step]);
            var keepLow = !alongU && piece.TipLow ? true : !alongU && piece.TipHigh ? false : step % 3 != 0;
            (piece, exact) = keepLow ? (low, exactLow) : (high, exactHigh);
        }
        output.WriteLine($"worst: control vectors {worst:G3} of their bound ({worstFloor:G3} of 0.12.1's allowance), points {worstPoint:G3} of Reach");
    }

    // The converter's patches (Segment and InsertUKnot, as the proof cuts the surface) are within their bound of the exact
    // patches, found by exact knot insertion (Boehm) in homogeneous rationals: knots 1e-9 apart, weights 1e-3 to 1e3, 1e4
    // out (decision 97701's adversarial case for the classifier's converter, here for the fold proof's)
    [Theory]
    [InlineData(3, false, 21, false)]
    [InlineData(3, true, 22, false)]
    [InlineData(5, true, 23, false)]
    [InlineData(3, true, 24, true)]
    [InlineData(5, true, 25, true)]
    [InlineData(2, false, 26, true)]
    public void The_proofs_patches_are_within_their_bound_of_the_exact_patches(int degree, bool extremeWeights, int seed, bool nearKnots)
    {
        var random = new Random(seed);
        double[] knots = nearKnots ? [0, 0.37, 0.37 + 1e-9, 0.7, 1] : [0, 0.1, 0.37, 0.7, 1];
        int poles = knots.Length - 2 + degree + 1;
        var points = new Point3D[poles * 2];
        var weights = new double[poles * 2];
        for (int i = 0; i < poles; i++)
        {
            double w = extremeWeights ? (i % 2 == 0 ? 1e3 : 1e-3) * (1 + (0.1 * random.NextDouble())) : 1;
            for (int j = 0; j < 2; j++)
            {
                points[i * 2 + j] = new Point3D(1e4 + (random.NextDouble() * 10), random.NextDouble() * 10, j * 3.0 + random.NextDouble());
                weights[i * 2 + j] = w;
            }
        }
        int[] mults = [.. knots.Select((_, k) => k == 0 || k == knots.Length - 1 ? degree + 1 : 1)];
        var surface = new BSplineSurface(new Grid<Point3D>(points, poles, 2), knots, [0.0, 1.0], mults, [2, 2], degree, 1,
                                         weights: new Grid<double>(weights, poles, 2));
        var bezier = FaceFoldProof.Patches(surface, 0, 1, 0, 1, default, out var refused);
        Assert.True(bezier is not null, refused);
        Assert.Equal(knots, bezier.Ku);
        double worst = 0;
        for (int j = 0; j < 2; j++)
        {
            var row = new List<Q[]>();
            for (int i = 0; i < poles; i++)
            {
                Q w = Q.Of(weights[i * 2 + j]);
                var pt = points[i * 2 + j];
                row.Add([Q.Of(pt.X) * w, Q.Of(pt.Y) * w, Q.Of(pt.Z) * w, w]);
            }
            var flat = new List<Q>();
            for (int k = 0; k < knots.Length; k++)
                for (int m = 0; m < mults[k]; m++)
                    flat.Add(Q.Of(knots[k]));
            for (int k = 1; k < knots.Length - 1; k++)
                for (int times = 1; times < degree; times++)
                    (row, flat) = Inserted(row, flat, degree, Q.Of(knots[k]));
            Assert.Equal(row.Count, bezier.Grid.GetLength(0));
            for (int i = 0; i < row.Count; i++)
            {
                var e = row[i];
                var h = bezier.Grid[i, j];
                double weight = e[3].ToDouble();
                double[] computed = [h.X, h.Y, h.Z, h.W];
                for (int c = 0; c < 4; c++)
                {
                    double off = e[c].Distance(computed[c]) / (weight * (c == 3 ? 1 : bezier.Scale));
                    Assert.True(off <= bezier.Error, $"pole {i}: {off:G3} off relatively, past the bound {bezier.Error:G3}");
                    worst = Math.Max(worst, off);
                }
            }
        }
        output.WriteLine($"worst relative error {worst:G3} against the bound {bezier.Error:G3}");
    }

    // Boehm's insertion of the knot t once, exact
    private static (List<Q[]> Poles, List<Q> Knots) Inserted(List<Q[]> poles, List<Q> knots, int p, Q t)
    {
        int k = 0;
        while (k + 1 < knots.Count && (knots[k + 1] - t).N.Sign <= 0)
            k++;
        var result = new List<Q[]>();
        for (int i = 0; i <= poles.Count; i++)
        {
            if (i <= k - p)
                result.Add(poles[i]);
            else if (i > k)
                result.Add(poles[i - 1]);
            else
            {
                Q a = (t - knots[i]) / (knots[i + p] - knots[i]), one = Q.Int(1);
                result.Add([.. Enumerable.Range(0, 4).Select(c => (a * poles[i][c]) + ((one - a) * poles[i - 1][c]))]);
            }
        }
        var newKnots = new List<Q>(knots);
        newKnots.Insert(k + 1, t);
        return (result, newKnots);
    }

    // A sheet with a cusp line (S_u vanishes at u = c, the normal turning back across it), its rectangle starting 4e-10
    // before a knot with the cusp between: Segment, cutting at the rectangle, moved the bound onto the knot (inward),
    // so the strip holding the cusp was never looked at. (0.12.1's proof didn't prove this sheet all the same, for other
    // reasons, RND3 review: what discriminates the fix is that the patches now start at or before the bound, the strip
    // covered.) Cut at the knots around the rectangle and down to it by de Casteljau, it isn't proved. Beside it, the
    // same sheet from the knot on (the cusp 2e-10 outside) is proved: no false refusal
    [Fact]
    public void A_cusp_in_the_strip_between_a_bound_and_a_knot_within_Segments_tolerance_is_not_proved()
    {
        const double knot = 0.5, c = knot - 2e-10;
        // x = (u − c)², y = (u − c)³ over [0, 1], as a cubic Bézier in u (its poles from the polynomial's), v straight;
        // the knot inserted
        static Point3D At(double u, double v) => new((u - c) * (u - c), (u - c) * (u - c) * (u - c), v);
        // The cubic's Bézier poles from its values and derivatives at the ends
        static Point3D D(double u) => new(2 * (u - c), 3 * (u - c) * (u - c), 0);
        var rows = new Point3D[4];
        var (a0, a1) = (At(0, 0), At(1, 0));
        rows[0] = a0;
        rows[1] = new Point3D(a0.X + D(0).X / 3, a0.Y + D(0).Y / 3, 0);
        rows[2] = new Point3D(a1.X - D(1).X / 3, a1.Y - D(1).Y / 3, 0);
        rows[3] = a1;
        var flat = new Point3D[8];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 2; j++)
                flat[i * 2 + j] = new Point3D(rows[i].X, rows[i].Y, j);
        var surface = new BSplineSurface(new Grid<Point3D>(flat, 4, 2), [0.0, 1.0], [0.0, 1.0], [4, 4], [2, 2], 3, 1);
        surface.InsertUKnot(knot, 1, 0);
        // The hazard: Segment at a bound 4e-10 before the knot moves it onto the knot
        var segmented = new BSplineSurface(surface);
        segmented.Segment(knot - 4e-10, 1, 0, 1);
        output.WriteLine($"Segment at {knot - 4e-10:R} starts at {segmented.UKnots[0]:R}");
        var bezier = FaceFoldProof.Patches(surface, knot - 4e-10, 1, 0, 1, default, out _);
        Assert.NotNull(bezier);
        Assert.True(bezier.Ku[0] <= knot - 4e-10, $"the patches start at {bezier.Ku[0]:R}");
        var across = FaceFoldProof.Prove(surface, knot - 4e-10, 1, 0, 1);
        output.WriteLine($"across the cusp: {across.Outcome}, {across.Reason}");
        Assert.NotEqual(FaceFoldProof.Outcome.Proved, across.Outcome);
        var beside = FaceFoldProof.Prove(surface, knot, 1, 0, 1);
        output.WriteLine($"beside it: {beside.Outcome}, {beside.Reason}");
        Assert.Equal(FaceFoldProof.Outcome.Proved, beside.Outcome);
    }
}
