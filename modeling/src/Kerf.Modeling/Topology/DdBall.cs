using Kerf.Engine.Numerics;
using System.Runtime.CompilerServices;

namespace Kerf.Modeling;

/// <summary>
/// A double-double number hi + lo (|lo| ≤ u·|hi|, about 106 bits), and its arithmetic (Joldes, Muller and Popescu,
/// "Tight and rigorous error bounds for basic building blocks of double-word arithmetic", ACM TOMS 44, 2017), each with
/// its proven relative error bound: <see cref="Add"/> (their Algorithm 6) 3u²/(1 − 4u), <see cref="Mul"/> (Algorithm 12,
/// with a fused multiply–add) 4u², <see cref="Div"/> (Algorithm 17) 15u² + 56u³. Exact sums and products of doubles by
/// the error-free transforms (Knuth's TwoSum, the FMA's TwoProd), barring underflow (decision 3208).
/// </summary>
internal readonly record struct Dd(double Hi, double Lo)
{
    public static Dd Of(double x) => new(x, 0);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Dd TwoSum(double a, double b)
    {
        var s = a + b;
        var bb = s - a;
        return new(s, (a - (s - bb)) + (b - bb));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Dd FastTwoSum(double a, double b)
    {
        var s = a + b;
        return new(s, b - (s - a));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Dd TwoProd(double a, double b)
    {
        var p = a * b;
        return new(p, Math.FusedMultiplyAdd(a, b, -p));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Dd Add(Dd x, Dd y)
    {
        var s = TwoSum(x.Hi, y.Hi);
        var t = TwoSum(x.Lo, y.Lo);
        var c = s.Lo + t.Hi;
        var v = FastTwoSum(s.Hi, c);
        var w = t.Lo + v.Lo;
        return FastTwoSum(v.Hi, w);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Dd Mul(Dd x, Dd y)
    {
        var c = TwoProd(x.Hi, y.Hi);
        var tl0 = x.Lo * y.Lo;
        var tl1 = Math.FusedMultiplyAdd(x.Hi, y.Lo, tl0);
        var cl2 = Math.FusedMultiplyAdd(x.Lo, y.Hi, tl1);
        return FastTwoSum(c.Hi, c.Lo + cl2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Dd Div(Dd x, Dd y)
    {
        var th = x.Hi / y.Hi;
        // r = y·th (their Algorithm 9, a double-word times a double)
        var c = TwoProd(y.Hi, th);
        var r = FastTwoSum(c.Hi, Math.FusedMultiplyAdd(y.Lo, th, c.Lo));
        var dh = x.Hi - r.Hi;
        var dt = dh - r.Lo;
        var d = dt + x.Lo;
        return FastTwoSum(th, d / y.Hi);
    }

    public static Dd operator -(Dd x) => new(-x.Hi, -x.Lo);
}

/// <summary>
/// A ball of double-double centre and double radius: it stands for every real within <see cref="R"/> of
/// <see cref="V"/>, and each operation's result for every result of the operation on reals its operands stand for
/// (midpoint–radius arithmetic, Rump 1999): the operands' radii carried through exactly as the operation's first-order and
/// cross terms, plus its own rounding (the double-double bound above, of the result's size), the radius itself summed in
/// round-to-nearest and then raised by 128u (more than its few roundings take) and by 1e-300 (underflow in the
/// error-free transforms). The radius never needs the operands' errors to be relative: a basis derivative's cancellation
/// is carried as it happens (decision 3208).
/// </summary>
internal readonly record struct DdBall(Dd V, double R)
{
    private const double U = TaylorModel.Unit;
    private const double U2 = U * U;
    private const double Raise = 1 + 128 * U;
    private const double Tiny = 1e-300;

    public static DdBall Exact(double x) => new(Dd.Of(x), 0);

    public static DdBall Exact(Dd x) => new(x, 0);

    // |V| ≤ |Hi|(1 + u): the radii's terms in |V| are taken as |Hi|·(1 + 2u), within the raise
    private double Size => Math.Abs(V.Hi);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static DdBall operator +(DdBall a, DdBall b)
    {
        var v = Dd.Add(a.V, b.V);
        return new(v, (a.R + b.R + 4 * U2 * Math.Abs(v.Hi)) * Raise + Tiny);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static DdBall operator -(DdBall a, DdBall b) => a + new DdBall(-b.V, b.R);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static DdBall operator -(DdBall a) => new(-a.V, a.R);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static DdBall operator *(DdBall a, DdBall b)
    {
        var v = Dd.Mul(a.V, b.V);
        return new(v, (a.Size * b.R + a.R * b.Size + a.R * b.R + 5 * U2 * Math.Abs(v.Hi)) * Raise + Tiny);
    }

    /// <summary>a/b; null where b's ball holds 0 (or comes within its rounding of it).</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static DdBall? Quotient(DdBall a, DdBall b)
    {
        // |x/y − a/b| ≤ (r_a + |a/b|·r_b)/(|b| − r_b) for |x − a| ≤ r_a, |y − b| ≤ r_b < |b|
        // Kerf (decision 98203): downward
        var below = ProofRounding.Down(b.Size * (1 - 4 * U) - b.R);
        if (!(below > 0))
            return null;
        var v = Dd.Div(a.V, b.V);
        return new(v, ((a.R + Math.Abs(v.Hi) * b.R) / below * Raise + 16 * U2 * Math.Abs(v.Hi)) * Raise + Tiny);
    }

    /// <summary>The ball rounded to a double centre: the centre's low word moved into the radius.</summary>
    public (double Value, double Radius) Rounded => (V.Hi, ProofRounding.Up((R + Math.Abs(V.Lo)) * Raise));
}
