// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 97701: the proofs' rounding bounds (<see cref="ProofRounding"/>, <see cref="Enclosure"/>, the patches'
/// <c>Error</c>) checked against exact rational arithmetic, on the inputs a reasoned allowance misses: rational weights
/// 1e-3 to 1e3, far from the origin, high degree, cuts outside [0, 1].
/// </summary>
public class ProofRoundingTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private readonly Xunit.Abstractions.ITestOutputHelper _output = output;

    // An exact rational, for checking the bounds against the exact values
    private readonly record struct Q(BigInteger N, BigInteger D)
    {
        public static Q Of(double x)
        {
            if (x == 0)
            {
                return new Q(0, 1);
            }

            long bits = BitConverter.DoubleToInt64Bits(x);
            bool negative = bits < 0;
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0)
            {
                exponent = 1;
            }
            else
            {
                mantissa |= 1L << 52;
            }

            exponent -= 1075;
            BigInteger n = negative ? -mantissa : mantissa;
            return exponent >= 0 ? new Q(n << exponent, 1) : Reduced(n, BigInteger.One << -exponent);
        }

        private static Q Reduced(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0)
            {
                (n, d) = (-n, -d);
            }

            BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new Q(n, d) : new Q(n / g, d / g);
        }

        public static Q operator +(Q a, Q b) => Reduced((a.N * b.D) + (b.N * a.D), a.D * b.D);
        public static Q operator -(Q a, Q b) => Reduced((a.N * b.D) - (b.N * a.D), a.D * b.D);
        public static Q operator *(Q a, Q b) => Reduced(a.N * b.N, a.D * b.D);
        public static Q operator /(Q a, Q b) => Reduced(a.N * b.D, a.D * b.N);

        // |this − x| as a double (to a relative 1e-12 or so: far under the margins compared)
        public double Distance(double x) => Math.Abs((this - Of(x)).ToDouble());

        // To within an ulp: the quotient scaled to about 80 bits, divided exactly, then scaled back
        public double ToDouble()
        {
            if (N.IsZero)
            {
                return 0;
            }

            long shift = 80 - ((long)BigInteger.Abs(N).GetBitLength() - (long)D.GetBitLength());
            BigInteger q = shift >= 0 ? (N << (int)shift) / D : N / (D << (int)-shift);
            return (double)q * Math.Pow(2, -shift);
        }
    }

    // A patch of the given degrees, its poles (x·w, y·w, z·w, w) of points near `at` of size `spread`, weights 10^[-3, 3]
    private static SplinePatches.Patch RandomPatch(Random random, int p, int q, double at, double spread, bool extremeWeights)
    {
        var h = new double[(p + 1) * (q + 1) * 4];
        double scale = 0;
        for (int k = 0; k < (p + 1) * (q + 1); k++)
        {
            // A weight a power of 2, so the poles x·w are exact and the patch's bound starts at 0
            double w = extremeWeights ? Math.Pow(2, random.Next(-10, 11)) : 1;
            for (int c = 0; c < 3; c++)
            {
                double x = at + ((random.NextDouble() - 0.5) * spread);
                scale = Math.Max(scale, Math.Abs(x));
                h[(4 * k) + c] = x * w;
            }

            h[(4 * k) + 3] = w;
        }

        return new SplinePatches.Patch(h, p, q, 0, 1, 0, 1, Scale: scale);
    }

    // The exact de Casteljau cut of exact poles at the double t, the same as RayProof.Split
    private static (Q[] Low, Q[] High) ExactSplit(Q[] h, int p, int q, bool alongU, double t)
    {
        int nu = p + 1, nv = q + 1, count = alongU ? nu : nv, lines = alongU ? nv : nu;
        Q tq = Q.Of(t), one = Q.Of(1);
        var low = new Q[h.Length];
        var high = new Q[h.Length];
        for (int line = 0; line < lines; line++)
        {
            int Index(int s) => alongU ? (s * nv) + line : (line * nv) + s;
            var work = new Q[count * 4];
            for (int s = 0; s < count; s++)
            {
                for (int c = 0; c < 4; c++)
                {
                    work[(4 * s) + c] = h[(4 * Index(s)) + c];
                }
            }

            for (int c = 0; c < 4; c++)
            {
                low[(4 * Index(0)) + c] = work[c];
                high[(4 * Index(count - 1)) + c] = work[(4 * (count - 1)) + c];
            }

            for (int level = 1; level < count; level++)
            {
                for (int s = 0; s < count - level; s++)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        work[(4 * s) + c] = ((one - tq) * work[(4 * s) + c]) + (tq * work[(4 * (s + 1)) + c]);
                    }
                }

                for (int c = 0; c < 4; c++)
                {
                    low[(4 * Index(level)) + c] = work[c];
                    high[(4 * Index(count - 1 - level)) + c] = work[(4 * (count - 1 - level)) + c];
                }
            }
        }

        return (low, high);
    }

    // The largest relative error of the computed poles against the exact, in the sense of the patches' Error: each
    // coordinate's distance over S·W, the weight's over W (W the exact weight)
    private static double Largest(Q[] exact, double[] computed, double scale)
    {
        double most = 0;
        for (int k = 0; k < computed.Length; k++)
        {
            Q w = exact[(k / 4 * 4) + 3];
            double weight = w.ToDouble();
            most = Math.Max(most, exact[k].Distance(computed[k]) / (weight * (k % 4 == 3 ? 1 : scale)));
        }

        return most;
    }

    // Every cut's poles are within the patch's Error of the exact cut's, over chains of cuts at a half, inside [0, 1] and
    // past it (a patch carried on), for weights 1 and 1e-3 to 1e3, near the origin and 1e6 from it, degrees 3 to 25
    [Theory]
    [InlineData(3, 3, 0.0, false, 1)]
    [InlineData(3, 3, 1e6, true, 2)]
    [InlineData(7, 5, 1e4, true, 3)]
    [InlineData(25, 2, 1e3, true, 4)]
    public void A_cut_patchs_poles_are_within_its_bound_of_the_exact_cuts(int p, int q, double at, bool extremeWeights, int seed)
    {
        var random = new Random(seed);
        SplinePatches.Patch patch = RandomPatch(random, p, q, at, 10, extremeWeights);
        Q[] exact = [.. patch.Poles.Select(Q.Of)];
        double[] ts = [0.5, 0.5, 0.3, 0.5, -0.25, 0.5, 0.7, 1.3, 0.5, 0.5];
        double ratio = 0;
        for (int step = 0; step < ts.Length; step++)
        {
            bool alongU = step % 2 == 0;
            var (low, high) = RayProof.Split(patch, alongU, ts[step]);
            var (exactLow, exactHigh) = ExactSplit(exact, p, q, alongU, ts[step]);
            double off = Math.Max(Largest(exactLow, low.Poles, low.Scale), Largest(exactHigh, high.Poles, high.Scale));
            Assert.True(off <= low.Error, $"step {step}: the poles are {off:G3} off, past the bound {low.Error:G3}");
            ratio = Math.Max(ratio, off / low.Error);
            (patch, exact) = step % 3 == 0 ? (high, exactHigh) : (low, exactLow);
        }

    }

    // A B-spline face's Bézier patches, cut by OCCT's converter, are within their bound of the exact patches, found by
    // exact knot insertion (Boehm) in homogeneous rationals: knots that aren't dyadic, weights 1e-3 to 1e3, 1e4 out
    // Decision 97701's finding: two knots 1e-9 apart with weights 1e-3 to 1e3 (inserting one at the other's side, x near 1,
    // where 1 − x is computed from x and loses its digits) put a pole further from the exact than the reasoned allowance
    // of 1e-12 of the size reads; the rigorous bound, which counts the weights' spread, holds it
    [Theory]
    [InlineData(3, false, 11, false)]
    [InlineData(3, true, 12, false)]
    [InlineData(5, true, 13, false)]
    [InlineData(3, true, 14, true)]
    public void A_converted_faces_patches_are_within_their_bound_of_the_exact_patches(int degree, bool extremeWeights, int seed, bool nearKnots)
    {
        var random = new Random(seed);
        double worst = 0, oldWorst = 0;
        double[] knots = nearKnots ? [0, 0.37, 0.37 + 1e-9, 0.7, 1] : [0, 0.1, 0.37, 0.7, 1];
        int poles = knots.Length - 2 + degree + 1;
        var points = new NCollection_Array2<Point3D>(1, poles, 1, 2);
        var weights = new NCollection_Array2<double>(1, poles, 1, 2);
        for (int i = 1; i <= poles; i++)
        {
            double w = extremeWeights ? (i % 2 == 0 ? 1e3 : 1e-3) * (1 + (0.1 * random.NextDouble())) : 1;
            for (int j = 1; j <= 2; j++)
            {
                points[i, j] = new Point3D(1e4 + (random.NextDouble() * 10), random.NextDouble() * 10, j * 3.0);
                weights[i, j] = w;
            }
        }

        var uKnots = new NCollection_Array1<double>(1, knots.Length);
        var uMults = new NCollection_Array1<int>(1, knots.Length);
        for (int k = 0; k < knots.Length; k++)
        {
            uKnots[k + 1] = knots[k];
            uMults[k + 1] = k == 0 || k == knots.Length - 1 ? degree + 1 : 1;
        }

        var vKnots = new NCollection_Array1<double>(1, 2) { [1] = 0, [2] = 1 };
        var vMults = new NCollection_Array1<int>(1, 2) { [1] = 2, [2] = 2 };
        var surface = new BSplineSurface(points, weights, uKnots, vKnots, uMults, vMults, degree, 1);
        Face face = ShapeFactory.FromSurface(surface, boundary: null).Value;
        SplinePatches patches = SplinePatches.Of(face) ?? throw new InvalidOperationException("no patches");
        Assert.Equal(knots.Length - 1, patches.Patches.Length);

        // Exact: the homogeneous poles of each row along u, every inner knot raised to the degree by Boehm's insertion
        for (int j = 1; j <= 2; j++)
        {
            var row = new List<Q[]>();
            for (int i = 1; i <= poles; i++)
            {
                Q w = Q.Of(weights[i, j]);
                row.Add([Q.Of(points[i, j].X) * w, Q.Of(points[i, j].Y) * w, Q.Of(points[i, j].Z) * w, w]);
            }

            var flat = new List<Q>();
            for (int k = 0; k < knots.Length; k++)
            {
                for (int m = 0; m < uMults[k + 1]; m++)
                {
                    flat.Add(Q.Of(knots[k]));
                }
            }

            for (int k = 1; k < knots.Length - 1; k++)
            {
                for (int times = 1; times < degree; times++)
                {
                    (row, flat) = Inserted(row, flat, degree, Q.Of(knots[k]));
                }
            }

            for (int s = 0; s < patches.Patches.Length; s++)
            {
                SplinePatches.Patch patch = patches.Patches[s];
                for (int i = 0; i <= degree; i++)
                {
                    Q[] e = row[(s * degree) + i];
                    int at = ((i * 2) + (j - 1)) * 4;
                    double weight = e[3].ToDouble();
                    for (int c = 0; c < 4; c++)
                    {
                        double off = e[c].Distance(patch.Poles[at + c]) / (weight * (c == 3 ? 1 : patch.Scale));
                        Assert.True(off <= patch.Error, $"patch {s}, pole {i}: {off:G3} off relatively, past the bound {patch.Error:G3}");
                        worst = Math.Max(worst, off);
                        oldWorst = Math.Max(oldWorst, e[c].Distance(patch.Poles[at + c]) / (weight * 1e-12 * (1 + patch.Scale)));
                    }
                }
            }
        }
        _output.WriteLine($"worst relative error {worst:G3} against the bound {SplinePatches.Of(face)!.Patches.Max(p => p.Error):G3}; the old allowance's {oldWorst:G3} of it");
    }

    // Boehm's insertion of the knot t once, exact
    private static (List<Q[]> Poles, List<Q> Knots) Inserted(List<Q[]> poles, List<Q> knots, int p, Q t)
    {
        int k = 0;
        while (k + 1 < knots.Count && Compare(knots[k + 1], t) <= 0)
        {
            k++;
        }

        var result = new List<Q[]>();
        for (int i = 0; i <= poles.Count; i++)
        {
            if (i <= k - p)
            {
                result.Add(poles[i]);
            }
            else if (i > k)
            {
                result.Add(poles[i - 1]);
            }
            else
            {
                Q a = (t - knots[i]) / (knots[i + p] - knots[i]), one = Q.Of(1);
                result.Add([.. Enumerable.Range(0, 4).Select(c => (a * poles[i][c]) + ((one - a) * poles[i - 1][c]))]);
            }
        }

        var newKnots = new List<Q>(knots);
        newKnots.Insert(k + 1, t);
        return (result, newKnots);
    }

    private static int Compare(Q a, Q b) => (a - b).N.Sign;

    // The angle bounds bracket the exact angle where acos of the cosine loses it: at 1e-9 of a radian acos reads 0
    [Theory]
    [InlineData(1e-9)]
    [InlineData(3e-8)]
    [InlineData(1e-4)]
    [InlineData(0.3)]
    public void The_angle_bounds_bracket_the_exact_angle_where_acos_loses_it(double angle)
    {
        var a = new Vector3D(1, 0, 0);
        var v = new Vector3D(Math.Cos(angle), Math.Sin(angle), 0);
        // The exact angle between the two double vectors (review 2: not the platform's atan2, whose accuracy is what is
        // assumed): atan of their components' exact ratio by its series in rationals, to far under an ulp (t ≤ 0.31)
        Q t = Q.Of(v.Y) / Q.Of(v.X), sum = t, power = t, t2 = t * t;
        for (int k = 1; k < 40; k++)
        {
            power = power * t2;
            Q term = power / Q.Of(2 * k + 1);
            sum = k % 2 == 1 ? sum - term : sum + term;
        }

        double exact = sum.ToDouble();
        double error = ProofRounding.ProductError(a.Magnitude, v.Magnitude);
        double above = ProofRounding.AngleAbove(a.Cross(v).Magnitude, a.Dot(v), error);
        double below = ProofRounding.AngleBelow(a.Cross(v).Magnitude, a.Dot(v), error);
        Assert.True(above >= exact * (1 + 4e-16) && below <= exact * (1 - 4e-16), $"{below} {exact} {above}");
        Assert.True(above - below < 1e-13, $"the bracket is {above - below:G3} wide");
        if (angle < 1e-8)
        {
            Assert.Equal(0, Math.Acos(Math.Clamp(a.Dot(v) / v.Magnitude, -1, 1)));
        }
    }

    // Enclosure's operations hold the exact results of their ends
    [Fact]
    public void An_enclosures_operations_hold_the_exact_results()
    {
        var random = new Random(5);
        for (int trial = 0; trial < 2000; trial++)
        {
            double a = (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-5, 8)), b = (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-5, 8));
            Enclosure x = Enclosure.Of(a), y = Enclosure.Of(b);
            foreach ((Enclosure r, Q e) in new[] { (x + y, Q.Of(a) + Q.Of(b)), (x - y, Q.Of(a) - Q.Of(b)), (x * y, Q.Of(a) * Q.Of(b)) })
            {
                Assert.True(Compare(Q.Of(r.Low), e) <= 0 && Compare(e, Q.Of(r.High)) <= 0);
            }
        }
    }
}
