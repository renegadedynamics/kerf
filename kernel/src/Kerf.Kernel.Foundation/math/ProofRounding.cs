// Kerf: rigorous bounds on the rounding of the proofs' own arithmetic (decision 97701; not a port of an OCCT file).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Numerics;

/// <summary>
/// The rounding of IEEE double arithmetic, bounded rigorously for Kerf's proofs (decision 97701), with no change of the
/// rounding mode (.NET has none): standard forward error bounds, γ_n = n·u / (1 − n·u) for a chain of n operations with u
/// the unit roundoff 2⁻⁵³ (Higham, <i>Accuracy and Stability of Numerical Algorithms</i>, §3.1), and every bound itself
/// computed upward, by one ulp after each of its own operations (<see cref="Up(double)"/>), so the bound is never below
/// the error it bounds.
/// </summary>
/// <remarks>
/// <para>
/// Round to nearest errs by at most half an ulp of the result, so stepping the result one ulp outward
/// (<see cref="Math.BitIncrement"/>, <see cref="Math.BitDecrement"/>) holds the exact value; this holds for subnormal
/// results too, and fails only on overflow, where the bound is infinite and no proof holds.
/// </para>
/// <para>
/// A proof that reads the poles of a patch it has cut keeps, with them, a bound on every homogeneous coordinate's distance
/// from the exact patch's (<see cref="CutRelative"/>, <see cref="ConversionRelative"/>), and widens every test by it.
/// </para>
/// </remarks>
internal static class ProofRounding
{
    /// <summary>The unit roundoff of a double, 2⁻⁵³: the most a correctly rounded operation's relative error can be.</summary>
    public const double U = 1.1102230246251565e-16;

    /// <summary>γ_n = n·u / (1 − n·u), rounded upward: the bound on (1 + δ_1)…(1 + δ_n) − 1 over n roundings.</summary>
    public static double Gamma(int n)
    {
        double nu = Up(n * U);
        return nu < 0.5 ? Up(nu / Down(1 - nu)) : double.PositiveInfinity;
    }

    /// <summary>One ulp above <paramref name="x"/>: a value at least the exact one where x was rounded to nearest once.</summary>
    public static double Up(double x) => Math.BitIncrement(x);

    /// <summary>One ulp below <paramref name="x"/>.</summary>
    public static double Down(double x) => Math.BitDecrement(x);

    /// <summary>a + b, upward.</summary>
    public static double AddUp(double a, double b) => Up(a + b);

    /// <summary>a·b, upward.</summary>
    public static double MulUp(double a, double b) => Up(a * b);

    /// <summary>a / b, upward (b positive).</summary>
    public static double DivUp(double a, double b) => Up(a / b);

    /// <summary>xⁿ, upward, for x ≥ 1 (by squaring, each step upward).</summary>
    public static double PowUp(double x, int n)
    {
        double result = 1, power = x;
        for (int k = n; k > 0; k >>= 1)
        {
            if ((k & 1) != 0)
            {
                result = MulUp(result, power);
            }

            power = MulUp(power, power);
        }

        return result;
    }

    /// <summary>
    /// The relative bound on a de Casteljau cut's poles, inside [0, 1]. A patch's poles carry a bound ρ relative to their
    /// own weights: each computed homogeneous pole (X̃, W̃) is within ρ·S·W of the exact pole's coordinates and ρ·W of its
    /// weight, where W is the exact weight and S bounds the exact poles' points' size (|X| ≤ S·W, which every cut of the
    /// patch keeps, its points in the hull of the poles'). A step p ← (1 − t)·p + t·q with t in [0, 1] is a positive
    /// combination whose coefficients are each within u of their own size (1 − t is exact from 1/2 up, and rounds once
    /// below), so its result errs by at most ρ·S·W + γ_3·(1 + ρ)·S·W: after n levels (1 + γ_3)ⁿ·(1 + ρ) − 1, whatever the
    /// weights' spread.
    /// </summary>
    public static double CutRelative(double relative, int degree)
    {
        if (degree <= 0)
        {
            return relative;
        }

        double grown = MulUp(PowUp(AddUp(1, Gamma(3)), degree), AddUp(1, relative));
        return Up(grown - 1);
    }

    /// <summary>
    /// The relative bound on the poles of the Bézier patches OCCT's conversion (knot insertion by de Boor's scheme,
    /// BSplCLib.BoorScheme, on homogeneous coordinates) makes, against the exact patches, in the sense of
    /// <see cref="CutRelative"/>: each pole is reached by at most <paramref name="levels"/> steps p ← x·p + (1 − x)·q with
    /// x = (k_b − t)/(k_b − k_a) in [0, 1]. x is computed within γ_3 relatively where the knots are stored doubles, and
    /// within 8·u·K / s absolutely more where knots were shifted by a period (K the largest knot's size, s the least span);
    /// 1 − x is computed from x, so near x = 1 it is relatively far less accurate: a step errs by at most
    /// (12·u + 8·u·K / s)·S·(W_p + W_q), which against the result's weight is at most twice the weights' spread
    /// <paramref name="spread"/> (largest over least) times that. Earlier errors pass on through the computed coefficients
    /// x̃ and ỹ = fl(1 − x̃), which weigh the inputs' weights by at most W_out + (2γ_3 + u)·max(W_p, W_q), so grown by at most
    /// 1 + 8·u·spread a step (review 2: not 1 + 8·u).
    /// </summary>
    public static double ConversionRelative(int levels, double spread, double largestKnot, double leastSpan)
    {
        if (!(leastSpan > 0) || !double.IsFinite(largestKnot) || !double.IsFinite(spread))
        {
            return double.PositiveInfinity;
        }

        double perStep = MulUp(MulUp(2, spread), AddUp(12 * U, MulUp(8 * U, DivUp(largestKnot, Down(leastSpan)))));
        double growth = PowUp(AddUp(1, MulUp(8 * U, spread)), levels);
        return MulUp(MulUp(growth, levels), perStep);
    }

    /// <summary>
    /// The bound on a point's coordinate read from a homogeneous pole as x·w / w, the pole within
    /// <paramref name="relative"/> of the exact one (in the sense of <see cref="CutRelative"/>, S
    /// <paramref name="scale"/>): |X̃/W̃ − X/W| ≤ 2·ρ·S / (1 − ρ), and the division's rounding u·|x̃|. Infinite where ρ
    /// isn't below 1/2.
    /// </summary>
    public static double PointError(double relative, double scale, double coordinate)
    {
        if (!(relative < 0.5))
        {
            return double.PositiveInfinity;
        }

        return AddUp(DivUp(MulUp(MulUp(2, relative), scale), Down(1 - relative)), MulUp(U, Math.Abs(coordinate)));
    }

    /// <summary>
    /// The absolute bound on a homogeneous pole's coordinates (<paramref name="scale"/> times
    /// <paramref name="relative"/> times the weight, at most <paramref name="weight"/> as computed) and its weight's
    /// (relative times the weight), from the relative bound: the larger, max(S, 1)·ρ·W̃ / (1 − ρ).
    /// </summary>
    public static double AbsoluteError(double relative, double scale, double weight) =>
        relative < 0.5 ? DivUp(MulUp(MulUp(relative, Math.Max(scale, 1)), weight), Down(1 - relative)) : double.PositiveInfinity;

    /// <summary>
    /// The bound on the rounding of a placement p ↦ s·R·p + t computed as OCCT's Transforms does (the matrix's product, the
    /// scale, the translation: five roundings), for a point of size <paramref name="size"/> (largest coordinate):
    /// γ_5·(‖sR‖∞·size + ‖t‖∞), where <paramref name="matrixNorm"/> is ‖sR‖∞ and <paramref name="translation"/> ‖t‖∞.
    /// </summary>
    public static double PlacementError(double matrixNorm, double translation, double size) =>
        MulUp(Gamma(6), AddUp(MulUp(matrixNorm, size), translation));

    /// <summary>
    /// The bound on the absolute error of a cross product's length and a dot product of two vectors of lengths
    /// <paramref name="a"/> and <paramref name="b"/> as computed in doubles: γ_5·4·a·b (each component's two products and
    /// difference, or three products and two sums, then the length's squares, sum and root).
    /// </summary>
    public static double ProductError(double a, double b) => MulUp(MulUp(Gamma(5), 4), MulUp(a, b));

    /// <summary>
    /// The most a direction can turn where a vector of length <paramref name="length"/> moves by at most
    /// <paramref name="error"/>: asin(error / length) ≤ 2·error / length while that is at most 1/2; π past it.
    /// </summary>
    public static double TurnBound(double error, double length)
    {
        // The length as computed (squares, sum, root) is within 3u of the exact; 4u below it is below the exact
        double ratio = DivUp(error, Down(length * (1 - (4 * U))));
        return ratio <= 0.5 ? MulUp(2, ratio) : Math.PI;
    }

    /// <summary>
    /// An upper bound on the exact angle between two vectors whose cross product's length and dot product were computed
    /// as <paramref name="cross"/> and <paramref name="dot"/>, each within <paramref name="error"/>: atan2's value, widened
    /// by its own rounding (a few ulps) and by how far the point (dot, cross) may move (<see cref="TurnBound"/>).
    /// </summary>
    public static double AngleAbove(double cross, double dot, double error)
    {
        double angle = Math.Atan2(cross, dot);
        double length = Math.Sqrt((cross * cross) + (dot * dot));
        return AddUp(AddUp(angle, MulUp(8 * U, angle)), TurnBound(MulUp(error, 1.5), length));
    }

    /// <summary>A lower bound on that angle, at least 0 (see <see cref="AngleAbove"/>).</summary>
    public static double AngleBelow(double cross, double dot, double error)
    {
        double angle = Math.Atan2(cross, dot);
        double length = Math.Sqrt((cross * cross) + (dot * dot));
        return Math.Max(0, Down(Down(angle - (8 * U * angle)) - TurnBound(MulUp(error, 1.5), length)));
    }
}

/// <summary>
/// A closed interval of reals held in doubles, every operation's ends rounded outward by an ulp so it always holds the
/// exact result's range (decision 97701): Kerf's proofs' interval arithmetic.
/// </summary>
internal readonly record struct Enclosure(double Low, double High)
{
    /// <summary>The interval of one value.</summary>
    public static Enclosure Of(double value) => new(value, value);

    /// <summary>The interval holding every value.</summary>
    public static Enclosure Of(ReadOnlySpan<double> values)
    {
        double low = double.PositiveInfinity, high = double.NegativeInfinity;
        foreach (double v in values)
        {
            low = Math.Min(low, v);
            high = Math.Max(high, v);
        }

        return new Enclosure(low, high);
    }

    /// <summary>The interval widened by an absolute amount each way, the ends rounded outward.</summary>
    public Enclosure Widened(double by) => new(Math.BitDecrement(Low - by), Math.BitIncrement(High + by));

    /// <summary>The larger end's size.</summary>
    public double Magnitude => Math.Max(Math.Abs(Low), Math.Abs(High));

    /// <summary>True where 0 is outside the interval.</summary>
    public bool ExcludesZero => Low > 0 || High < 0;

    /// <summary>The sum, outward.</summary>
    public static Enclosure operator +(Enclosure x, Enclosure y) =>
        new(Math.BitDecrement(x.Low + y.Low), Math.BitIncrement(x.High + y.High));

    /// <summary>The difference, outward.</summary>
    public static Enclosure operator -(Enclosure x, Enclosure y) =>
        new(Math.BitDecrement(x.Low - y.High), Math.BitIncrement(x.High - y.Low));

    /// <summary>The product, outward.</summary>
    public static Enclosure operator *(Enclosure x, Enclosure y)
    {
        double p1 = x.Low * y.Low, p2 = x.Low * y.High, p3 = x.High * y.Low, p4 = x.High * y.High;
        return new Enclosure(Math.BitDecrement(Math.Min(Math.Min(p1, p2), Math.Min(p3, p4))),
                             Math.BitIncrement(Math.Max(Math.Max(p1, p2), Math.Max(p3, p4))));
    }

    /// <summary>The quotient, outward; the whole line where <paramref name="y"/> may hold 0 (decision 98301).</summary>
    public static Enclosure operator /(Enclosure x, Enclosure y)
    {
        if (!y.ExcludesZero)
        {
            return new Enclosure(double.NegativeInfinity, double.PositiveInfinity);
        }

        double q1 = x.Low / y.Low, q2 = x.Low / y.High, q3 = x.High / y.Low, q4 = x.High / y.High;
        return new Enclosure(Math.BitDecrement(Math.Min(Math.Min(q1, q2), Math.Min(q3, q4))),
                             Math.BitIncrement(Math.Max(Math.Max(q1, q2), Math.Max(q3, q4))));
    }
}
