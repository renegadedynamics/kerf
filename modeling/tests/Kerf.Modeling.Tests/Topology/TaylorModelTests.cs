// The Taylor models a Curvature end's proof is built of (decision 90201): every operation's result encloses the operation
// on every function its operands stand for, rounding included. Checked on about 10⁵ random models per operation, each
// against the true function at many points evaluated in double-double (whose products of doubles are exact, so it reads
// the doubles' own rounding), with operands at the edges of their remainders, large constants against small variations
// (where rounding, not truncation, dominates) and powers near their q < 0.9 limit.
using Kerf.Modeling;

namespace Kerf.Modeling.Tests;

public class TaylorModelTests
{
    private const int K = TaylorModel.Order;

    // ---- double-double (Dekker, Knuth): about 106 bits ----
    private readonly record struct DD(double Hi, double Lo)
    {
        public static DD Of(double x) => new(x, 0);

        private static DD TwoSum(double a, double b)
        {
            var s = a + b;
            var v = s - a;
            return new(s, (a - (s - v)) + (b - v));
        }

        private static DD Quick(double a, double b)
        {
            var s = a + b;
            return new(s, b - (s - a));
        }

        public static DD operator +(DD a, DD b)
        {
            var s = TwoSum(a.Hi, b.Hi);
            var t = TwoSum(a.Lo, b.Lo);
            var lo = s.Lo + t.Hi;
            var u = Quick(s.Hi, lo);
            return Quick(u.Hi, u.Lo + t.Lo);
        }

        public static DD operator -(DD a) => new(-a.Hi, -a.Lo);

        public static DD operator -(DD a, DD b) => a + -b;

        public static DD operator *(DD a, DD b)
        {
            var p = a.Hi * b.Hi;
            var e = Math.FusedMultiplyAdd(a.Hi, b.Hi, -p);
            e += a.Hi * b.Lo + a.Lo * b.Hi;
            return Quick(p, e);
        }

        public static DD operator /(DD a, DD b)
        {
            var q1 = a.Hi / b.Hi;
            var r = a - b * Of(q1);
            var q2 = r.Hi / b.Hi;
            r -= b * Of(q2);
            var q3 = r.Hi / b.Hi;
            return Quick(q1, q2) + Of(q3);
        }

        public static DD Sqrt(DD a)
        {
            var x = Math.Sqrt(a.Hi);
            var r = a - Of(x) * Of(x);
            return Quick(x, r.Hi / (2 * x));
        }

        public double Value => Hi + Lo;
    }

    // A random model and a function it stands for: its polynomial plus a remainder function within R (at its edges ±R
    // a third of the time), each evaluated in double-double
    private sealed class Case
    {
        public TaylorModel Model;
        public double Rho, Freq, Phase;

        public DD At(double x)
        {
            var s = DD.Of(0);
            for (int j = K; j >= 0; j--)
                s = s * DD.Of(x) + DD.Of(Model.C[j]);
            var w = Rho * Model.R * Math.Cos(Freq * x + Phase);
            return s + DD.Of(w);
        }
    }

    private static Case Random(Random rng, double scale, double constant = double.NaN, double spread = double.NaN, bool remainder = true)
    {
        var c = new Case();
        var m = default(TaylorModel);
        for (int j = 0; j <= K; j++)
            m.C[j] = scale * (2 * rng.NextDouble() - 1) * Math.Pow(rng.NextDouble(), j % 3);
        if (!double.IsNaN(constant))
            m.C[0] = constant;
        if (!double.IsNaN(spread))
        {
            double s = 0;
            for (int j = 1; j <= K; j++)
                s += Math.Abs(m.C[j]);
            for (int j = 1; j <= K; j++)
                m.C[j] *= spread / s;
        }
        m.R = remainder && rng.Next(3) > 0 ? scale * Math.Pow(10, -1 - 12 * rng.NextDouble()) : 0;
        c.Model = m;
        c.Rho = rng.Next(3) switch { 0 => 1, 1 => -1, _ => 2 * rng.NextDouble() - 1 };
        c.Freq = 8 * rng.NextDouble();
        c.Phase = 6.3 * rng.NextDouble();
        return c;
    }

    // Points of [−1, 1]: its ends, its middle and others
    private static readonly double[] Points = [.. Enumerable.Range(0, 17).Select(i => -1 + i / 8.0), 0.3183098861837907, -0.7071067811865476];

    private static DD Poly(in TaylorModel m, double x)
    {
        var s = DD.Of(0);
        for (int j = K; j >= 0; j--)
            s = s * DD.Of(x) + DD.Of(m.C[j]);
        return s;
    }

    private static void Encloses(in TaylorModel result, Func<double, DD> truth, string what)
    {
        Assert.True(double.IsFinite(result.R) && result.R >= 0, $"{what}: remainder {result.R}");
        foreach (var x in Points)
        {
            var off = Math.Abs((truth(x) - Poly(result, x)).Value);
            Assert.True(off <= result.R, $"{what}: at {x} the function is {off:G17} from the polynomial, past its remainder {result.R:G17}");
        }
    }

    private const int Trials = 100_000;

    [Fact]
    public void Sums_differences_and_scalings_enclose_their_functions()
    {
        var rng = new Random(1);
        for (int trial = 0; trial < Trials; trial++)
        {
            var scale = Math.Pow(10, rng.Next(-6, 7));
            var (a, b) = (Random(rng, scale), Random(rng, scale * Math.Pow(10, rng.Next(-3, 4))));
            if (trial % 4 == 0)
                // A large constant, small variations: positions far from the origin
                (a, b) = (Random(rng, scale, constant: 1e5 * scale, spread: scale), Random(rng, scale, constant: -1e5 * scale + scale, spread: scale));
            var s = rng.NextDouble() * 20 - 10;
            Encloses(a.Model + b.Model, x => a.At(x) + b.At(x), "sum");
            Encloses(a.Model - b.Model, x => a.At(x) - b.At(x), "difference");
            Encloses(s * a.Model, x => DD.Of(s) * a.At(x), "scaling");
            Encloses(a.Model + s, x => a.At(x) + DD.Of(s), "shift");
            Encloses(-a.Model, x => -a.At(x), "negation");
        }
    }

    [Fact]
    public void Products_enclose_their_functions_truncation_and_rounding_included()
    {
        var rng = new Random(2);
        for (int trial = 0; trial < Trials; trial++)
        {
            var scale = Math.Pow(10, rng.Next(-4, 5));
            var (a, b) = trial % 3 == 0
                ? (Random(rng, scale, constant: 1e5 * scale, spread: scale, remainder: false), Random(rng, 1, constant: 3, spread: 1e-3, remainder: false))
                : (Random(rng, scale), Random(rng, 1));
            Encloses(a.Model * b.Model, x => a.At(x) * b.At(x), "product");
        }
    }

    [Theory]
    [InlineData(-1.0)]
    [InlineData(-0.5)]
    [InlineData(0.5)]
    public void Powers_enclose_their_functions_up_to_their_limit(double alpha)
    {
        var rng = new Random(3 + (int)(4 * alpha));
        int made = 0, refused = 0;
        for (int trial = 0; trial < Trials; trial++)
        {
            var scale = Math.Pow(10, rng.Next(-6, 7));
            var sign = alpha == -1 && rng.Next(2) == 0 ? -1.0 : 1.0;
            // The relative spread up to and a little past the limit q < 0.9 (half the trials past 0.5)
            var q = trial % 2 == 0 ? 0.5 + 0.42 * rng.NextDouble() : 0.5 * rng.NextDouble();
            var a = Random(rng, scale, constant: sign * scale, spread: q * scale);
            if (a.Model.R > 0.02 * scale)
                a.Model.R = 0.02 * scale * rng.NextDouble();
            if (!TaylorModel.TryPow(a.Model, alpha, out var p))
            {
                refused++;
                Assert.True(q + a.Model.R / scale > 0.89, $"refused at q {q}");
                continue;
            }
            made++;
            Encloses(p, x =>
            {
                var f = a.At(x);
                return alpha == -1 ? DD.Of(1) / f : alpha == 0.5 ? DD.Sqrt(f) : DD.Of(1) / DD.Sqrt(f);
            }, $"power {alpha}");
        }
        Assert.True(made > Trials * 0.9 && refused > 0, $"made {made}, refused {refused}");
    }

    [Fact]
    public void Ranges_hold_their_functions_and_are_tight_for_polynomials()
    {
        var rng = new Random(5);
        for (int trial = 0; trial < Trials; trial++)
        {
            var scale = Math.Pow(10, rng.Next(-6, 7));
            var a = trial % 4 == 0 ? Random(rng, scale, constant: 1e5 * scale, spread: scale) : Random(rng, scale);
            var (lo, hi) = a.Model.Range();
            for (int i = 0; i <= 40; i++)
            {
                var x = -1 + i / 20.0;
                var v = a.At(x);
                Assert.True((v - DD.Of(lo)).Value >= 0 && (DD.Of(hi) - v).Value >= 0, $"{v.Value:G17} outside [{lo:G17}, {hi:G17}]");
            }
        }
        // λ² − 1/4: its range [−1/4, 3/4], the crude bound's [−5/4, 3/4]; Bernstein's of degree 8, [−0.393, 3/4]: within
        // a seventh of the variation, and exact at the ends
        var t = default(TaylorModel);
        (t.C[0], t.C[2]) = (-0.25, 1);
        var (l, h) = t.Range();
        Assert.InRange(l, -0.4, -0.25);
        Assert.InRange(h, 0.75, 0.75 + 1e-12);
    }

    [Fact]
    public void A_vector_s_dot_and_cross_enclose_their_functions()
    {
        var rng = new Random(6);
        for (int trial = 0; trial < Trials / 10; trial++)
        {
            var c = Enumerable.Range(0, 6).Select(_ => Random(rng, 1)).ToArray();
            var a = new TaylorVector(c[0].Model, c[1].Model, c[2].Model);
            var b = new TaylorVector(c[3].Model, c[4].Model, c[5].Model);
            Encloses(a.Dot(b), x => c[0].At(x) * c[3].At(x) + c[1].At(x) * c[4].At(x) + c[2].At(x) * c[5].At(x), "dot");
            var cross = a.Cross(b);
            Encloses(cross.X, x => c[1].At(x) * c[5].At(x) - c[2].At(x) * c[4].At(x), "cross x");
            Encloses(cross.Z, x => c[0].At(x) * c[4].At(x) - c[1].At(x) * c[3].At(x), "cross z");
        }
    }
}
