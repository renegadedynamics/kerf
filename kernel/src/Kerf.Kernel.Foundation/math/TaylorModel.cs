// Kerf: Taylor models with interval coefficients, for proved bounds (decision 98301; not a port of an OCCT file).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Numerics;

/// <summary>
/// A Taylor model of a function f of τ over [−r, r] (decision 98301): a polynomial of degree at most the space's order
/// whose coefficients are intervals, and an interval remainder, such that for every τ in [−r, r] the exact f(τ) lies in
/// Σ a_k·τᵏ + <see cref="Rest"/> for some choice of each a_k in its interval. Made and combined only by
/// <see cref="TaylorSpace"/>, whose every operation rounds outward (<see cref="Enclosure"/>), so the claim holds for the
/// exact function, rounding included.
/// </summary>
internal readonly struct Taylor
{
    /// <summary>The coefficients a_0..a_n, as intervals.</summary>
    public readonly Enclosure[] Terms;

    /// <summary>The remainder: what the polynomial leaves of the function, anywhere on [−r, r].</summary>
    public readonly Enclosure Rest;

    public Taylor(Enclosure[] terms, Enclosure rest)
    {
        Terms = terms;
        Rest = rest;
    }

    /// <summary>The constant coefficient.</summary>
    public Enclosure Constant => Terms[0];
}

/// <summary>
/// The arithmetic of <see cref="Taylor"/> models of one order over one interval [−r, r] (decision 98301): sums,
/// products (terms past the order folded into the remainder by their range), the reciprocal (a geometric series with its
/// tail bounded), cosine and sine (a Taylor series with Lagrange's remainder), and the range. Every coefficient and bound
/// is an <see cref="Enclosure"/>, its ends rounded outward, so a model holds its function exactly.
/// </summary>
/// <remarks>
/// <see cref="Math.Cos"/>, <see cref="Math.Sin"/>, <see cref="Math.Cosh"/> and <see cref="Math.Sinh"/> are taken within 8 ulps of the exact value, as decision 97702 takes
/// Atan and Asin; a platform outside that voids the bounds that use them.
/// </remarks>
internal sealed class TaylorSpace
{
    private readonly Enclosure[] _powers;   // the range of τᵏ over [−r, r], k = 0..2n + 1

    public TaylorSpace(int order, double radius)
    {
        if (order < 1 || !(radius >= 0) || !double.IsFinite(radius))
        {
            throw new KernelArgumentOutOfRangeException(nameof(radius), radius, "A Taylor model needs an order of 1 or more and a finite radius of 0 or more.");
        }

        Order = order;
        Radius = radius;
        _powers = new Enclosure[(2 * order) + 2];
        double power = 1;
        for (int k = 0; k < _powers.Length; k++)
        {
            _powers[k] = k == 0 ? Enclosure.Of(1) : (k % 2 == 1 ? new Enclosure(-power, power) : new Enclosure(0, power));
            power = ProofRounding.MulUp(power, radius);
        }
    }

    /// <summary>The order n: the polynomials' largest degree.</summary>
    public int Order { get; }

    /// <summary>r: the models hold their functions for τ in [−r, r].</summary>
    public double Radius { get; }

    /// <summary>The range of τᵏ over [−r, r].</summary>
    public Enclosure Power(int k) => _powers[k];

    private Enclosure[] NewTerms()
    {
        var terms = new Enclosure[Order + 1];
        Array.Fill(terms, Enclosure.Of(0));
        return terms;
    }

    /// <summary>The constant function of the interval.</summary>
    public Taylor Constant(Enclosure value)
    {
        Enclosure[] terms = NewTerms();
        terms[0] = value;
        return new Taylor(terms, Enclosure.Of(0));
    }

    /// <summary>The constant function of a double.</summary>
    public Taylor Constant(double value) => Constant(Enclosure.Of(value));

    /// <summary>a + b·τ.</summary>
    public Taylor Affine(Enclosure a, Enclosure b)
    {
        Enclosure[] terms = NewTerms();
        terms[0] = a;
        terms[1] = b;
        return new Taylor(terms, Enclosure.Of(0));
    }

    /// <summary>f + g (a term exactly 0 in either is the other's, exactly, so a sparse model stays sparse).</summary>
    public Taylor Add(in Taylor f, in Taylor g)
    {
        var terms = new Enclosure[Order + 1];
        for (int k = 0; k <= Order; k++)
        {
            terms[k] = Sum(f.Terms[k], g.Terms[k]);
        }

        return new Taylor(terms, Sum(f.Rest, g.Rest));
    }

    // x + y, exact where either is exactly 0 (outward rounding would widen 0 + 0 to ±the least double)
    private static Enclosure Sum(Enclosure x, Enclosure y) => IsZero(x) ? y : IsZero(y) ? x : x + y;

    // x·y, exactly 0 where either is exactly 0 (y finite)
    private static Enclosure Product(Enclosure x, Enclosure y) => IsZero(x) || IsZero(y) ? Enclosure.Of(0) : x * y;

    /// <summary>f − g.</summary>
    public Taylor Subtract(in Taylor f, in Taylor g)
    {
        var terms = new Enclosure[Order + 1];
        for (int k = 0; k <= Order; k++)
        {
            terms[k] = Sum(f.Terms[k], Negate(g.Terms[k]));
        }

        return new Taylor(terms, Sum(f.Rest, Negate(g.Rest)));
    }

    /// <summary>f + c, c a constant interval.</summary>
    public Taylor Add(in Taylor f, Enclosure c)
    {
        var terms = (Enclosure[])f.Terms.Clone();
        terms[0] = terms[0] + c;
        return new Taylor(terms, f.Rest);
    }

    /// <summary>c·f, c a constant interval.</summary>
    public Taylor Scale(in Taylor f, Enclosure c)
    {
        var terms = new Enclosure[Order + 1];
        for (int k = 0; k <= Order; k++)
        {
            terms[k] = Product(f.Terms[k], c);
        }

        return new Taylor(terms, Product(f.Rest, c));
    }

    /// <summary>f·g: the terms past the order are folded into the remainder by their range.</summary>
    public Taylor Multiply(in Taylor f, in Taylor g)
    {
        Enclosure[] terms = NewTerms();
        Enclosure high = Enclosure.Of(0);
        int lastF = LastTerm(f), lastG = LastTerm(g);
        for (int i = 0; i <= lastF; i++)
        {
            Enclosure a = f.Terms[i];
            if (IsZero(a))
            {
                continue;
            }

            for (int j = 0; j <= lastG; j++)
            {
                if (IsZero(g.Terms[j]))
                {
                    continue;
                }

                Enclosure product = a * g.Terms[j];
                int k = i + j;
                if (k <= Order)
                {
                    terms[k] = terms[k] + product;
                }
                else
                {
                    high = high + (product * _powers[k]);
                }
            }
        }

        Enclosure rest = high;
        if (!IsZero(g.Rest))
        {
            rest = rest + (PolynomialRange(f) * g.Rest);
        }

        if (!IsZero(f.Rest))
        {
            rest = rest + (PolynomialRange(g) * f.Rest);
        }

        if (!IsZero(f.Rest) && !IsZero(g.Rest))
        {
            rest = rest + (f.Rest * g.Rest);
        }

        return new Taylor(terms, rest);
    }

    /// <summary>(a + b·τ)·f, cheaper than <see cref="Multiply"/>.</summary>
    public Taylor MultiplyAffine(in Taylor f, Enclosure a, Enclosure b)
    {
        var terms = new Enclosure[Order + 1];
        for (int k = 0; k <= Order; k++)
        {
            Enclosure term = Product(f.Terms[k], a);
            if (k > 0)
            {
                term = Sum(term, Product(f.Terms[k - 1], b));
            }

            terms[k] = term;
        }

        Enclosure rest = Product(Product(f.Terms[Order], b), _powers[Order + 1]);
        if (!IsZero(f.Rest))
        {
            rest = rest + (f.Rest * (a + (b * _powers[1])));
        }

        return new Taylor(terms, rest);
    }

    /// <summary>The range of the polynomial alone over [−r, r].</summary>
    public Enclosure PolynomialRange(in Taylor f)
    {
        Enclosure range = f.Terms[0];
        int last = LastTerm(f);
        for (int k = 1; k <= last; k++)
        {
            range = range + (f.Terms[k] * _powers[k]);
        }

        return range;
    }

    /// <summary>An interval holding f(τ) for every τ in [−r, r].</summary>
    public Enclosure Range(in Taylor f) => PolynomialRange(f) + f.Rest;

    /// <summary>
    /// 1/f, or false where f's range may hold 0 or f strays too far from its constant (the series' ratio at or past 1/2).
    /// </summary>
    public bool TryReciprocal(in Taylor f, out Taylor reciprocal)
    {
        reciprocal = default;
        Enclosure range = Range(f);
        if (!range.ExcludesZero)
        {
            return false;
        }

        double c = Middle(f.Terms[0]);
        if (c == 0 || !double.IsFinite(c))
        {
            return false;
        }

        Enclosure inverse = Enclosure.Of(1) / Enclosure.Of(c);
        // e = −(f − c)/c: |e| < 1/2 makes 1/(c + δ) = (1/c)·Σ eᵏ
        Taylor delta = Add(f, Enclosure.Of(-c));
        Taylor e = Scale(delta, Negate(inverse));
        double q = Range(e).Magnitude;
        if (!(q < 0.5))
        {
            return false;
        }

        Taylor sum = Constant(1);
        for (int k = 0; k < Order; k++)
        {
            sum = Add(Multiply(e, sum), Enclosure.Of(1));
        }

        // Σ over k > n of eᵏ: at most q^(n+1)/(1 − q)
        double tail = ProofRounding.DivUp(PowerUp(q, Order + 1), ProofRounding.Down(1 - q));
        reciprocal = Scale(new Taylor(sum.Terms, sum.Rest + new Enclosure(-tail, tail)), inverse);
        return true;
    }

    /// <summary>
    /// f^(−1/2), or false where f's range may hold 0 or less, or f strays too far from its constant (decision 98301:
    /// offsets' unit normals): with c the middle of f's constant and e = (f − c)/c, f^(−1/2) = c^(−1/2)·Σ b_k·eᵏ,
    /// b_k = binom(−1/2, k), every |b_k| ≤ 1, so the tail past the order is at most q^(n+1)/(1 − q) for |e| ≤ q; refused
    /// where q reaches 1/2. c^(−1/2) from Math.Sqrt, which rounds correctly, an ulp outward.
    /// </summary>
    public bool TryInverseSqrt(in Taylor f, out Taylor inverseSqrt)
    {
        inverseSqrt = default;
        Enclosure range = Range(f);
        if (!(range.Low > 0) || !double.IsFinite(range.High))
        {
            return false;
        }

        double c = Middle(f.Terms[0]);
        if (!(c > 0) || !double.IsFinite(c))
        {
            return false;
        }

        Taylor e = Scale(Add(f, Enclosure.Of(-c)), Enclosure.Of(1) / Enclosure.Of(c));
        double q = Range(e).Magnitude;
        if (!(q < 0.5))
        {
            return false;
        }

        // b_0 = 1, b_k = b_(k−1)·(1 − 2k)/(2k); Horner's scheme from b_n down
        var b = new Enclosure[Order + 1];
        b[0] = Enclosure.Of(1);
        for (int k = 1; k <= Order; k++)
        {
            b[k] = b[k - 1] * Enclosure.Of(1 - (2 * k)) / Enclosure.Of(2 * k);
        }

        Taylor sum = Constant(b[Order]);
        for (int k = Order - 1; k >= 0; k--)
        {
            sum = Add(Multiply(sum, e), b[k]);
        }

        double tail = ProofRounding.DivUp(PowerUp(q, Order + 1), ProofRounding.Down(1 - q));
        double root = Math.Sqrt(c);
        Enclosure scale = Enclosure.Of(1) / new Enclosure(Math.BitDecrement(root), Math.BitIncrement(root));
        inverseSqrt = Scale(new Taylor(sum.Terms, sum.Rest + new Enclosure(-tail, tail)), scale);
        return true;
    }

    /// <summary>
    /// cos f and sin f, as the series of each about f's constant's middle c to the order, with Lagrange's remainder
    /// |f − c|^(n+1)/(n+1)! (every derivative of cosine and sine is at most 1); false where that can't be bounded.
    /// </summary>
    public bool TryCosSin(in Taylor f, out Taylor cos, out Taylor sin)
    {
        cos = sin = default;
        double c = Middle(f.Terms[0]);
        if (!double.IsFinite(c))
        {
            return false;
        }

        Taylor delta = Add(f, Enclosure.Of(-c));
        double reach = Range(delta).Magnitude;
        if (!double.IsFinite(reach))
        {
            return false;
        }

        Enclosure cosC = Library(Math.Cos(c)), sinC = Library(Math.Sin(c));
        // The k-th derivatives of cos at c: cos, −sin, −cos, sin; of sin: sin, cos, −sin, −cos
        Taylor cosSum = Constant(cosC), sinSum = Constant(sinC);
        Taylor power = Constant(1);
        Enclosure factorial = Enclosure.Of(1);
        for (int k = 1; k <= Order; k++)
        {
            power = Multiply(power, delta);
            factorial = factorial / Enclosure.Of(k);
            Enclosure dCos = (k % 4) switch { 1 => Negate(sinC), 2 => Negate(cosC), 3 => sinC, _ => cosC };
            Enclosure dSin = (k % 4) switch { 1 => cosC, 2 => Negate(sinC), 3 => Negate(cosC), _ => sinC };
            cosSum = Add(cosSum, Scale(power, dCos * factorial));
            sinSum = Add(sinSum, Scale(power, dSin * factorial));
        }

        // reachⁿ⁺¹/(n + 1)!, upward
        double lagrange = PowerUp(reach, Order + 1);
        for (int k = 2; k <= Order + 1; k++)
        {
            lagrange = ProofRounding.DivUp(lagrange, k);
        }

        var tail = new Enclosure(-lagrange, lagrange);
        cos = new Taylor(cosSum.Terms, cosSum.Rest + tail);
        sin = new Taylor(sinSum.Terms, sinSum.Rest + tail);
        return true;
    }

    /// <summary>
    /// cosh f and sinh f, as the series of each about f's constant's middle c to the order, with Lagrange's remainder
    /// cosh(|c| + reach)·reach^(n+1)/(n+1)! (every derivative of either is at most that in size); false where that can't
    /// be bounded (decision 98301: hyperbolas).
    /// </summary>
    public bool TryCoshSinh(in Taylor f, out Taylor cosh, out Taylor sinh)
    {
        cosh = sinh = default;
        double c = Middle(f.Terms[0]);
        if (!double.IsFinite(c))
        {
            return false;
        }

        Taylor delta = Add(f, Enclosure.Of(-c));
        double reach = Range(delta).Magnitude;
        double most = Library(Math.Cosh(ProofRounding.AddUp(Math.Abs(c), reach))).High;
        if (!double.IsFinite(reach) || !double.IsFinite(most))
        {
            return false;
        }

        Enclosure coshC = Library(Math.Cosh(c)), sinhC = Library(Math.Sinh(c));
        Taylor coshSum = Constant(coshC), sinhSum = Constant(sinhC);
        Taylor power = Constant(1);
        Enclosure factorial = Enclosure.Of(1);
        for (int k = 1; k <= Order; k++)
        {
            power = Multiply(power, delta);
            factorial = factorial / Enclosure.Of(k);
            bool odd = k % 2 == 1;
            coshSum = Add(coshSum, Scale(power, (odd ? sinhC : coshC) * factorial));
            sinhSum = Add(sinhSum, Scale(power, (odd ? coshC : sinhC) * factorial));
        }

        double lagrange = ProofRounding.MulUp(most, PowerUp(reach, Order + 1));
        for (int k = 2; k <= Order + 1; k++)
        {
            lagrange = ProofRounding.DivUp(lagrange, k);
        }

        var tail = new Enclosure(-lagrange, lagrange);
        cosh = new Taylor(coshSum.Terms, coshSum.Rest + tail);
        sinh = new Taylor(sinhSum.Terms, sinhSum.Rest + tail);
        return true;
    }

    /// <summary>A platform elementary function's value as an interval holding the exact one (within 8 ulps).</summary>
    public static Enclosure Library(double value)
    {
        double ulp = Math.BitIncrement(Math.Abs(value)) - Math.Abs(value);
        return Enclosure.Of(value).Widened(8 * ulp);
    }

    /// <summary>−x.</summary>
    public static Enclosure Negate(Enclosure x) => new(-x.High, -x.Low);

    /// <summary>The interval's middle, a double inside it.</summary>
    public static double Middle(Enclosure x)
    {
        double middle = (0.5 * x.Low) + (0.5 * x.High);
        return Math.Clamp(middle, x.Low, x.High);
    }

    /// <summary>xⁿ for x ≥ 0, upward.</summary>
    public static double PowerUp(double x, int n)
    {
        double result = 1;
        for (int k = 0; k < n; k++)
        {
            result = ProofRounding.MulUp(result, x);
        }

        return result;
    }

    private static bool IsZero(Enclosure x) => x.Low == 0 && x.High == 0;

    private static int LastTerm(in Taylor f)
    {
        int last = f.Terms.Length - 1;
        while (last > 0 && IsZero(f.Terms[last]))
        {
            last--;
        }

        return last;
    }
}
