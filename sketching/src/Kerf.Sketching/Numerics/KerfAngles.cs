namespace Kerf.Sketching.Numerics;

/// <summary>
/// Kerf's own angle functions, in degrees, from addition, subtraction, multiplication and division alone (decision 31003):
/// <see cref="Math"/>'s trigonometry may differ in its last bits between platforms and runtimes, which IEEE 754's basic
/// operations don't, so a reported angle and the cosine and sine of a driving one come out the same bit for bit
/// everywhere. Each is within a few units in the last place of the true value (sketching/docs/determinism.md; checked
/// against <see cref="Math"/> by <c>KerfAnglesTests</c>).
/// </summary>
/// <remarks>
/// Every sum here is evaluated in the order written, and nothing is fused: the C# compiler, the JIT and Mono's
/// WebAssembly AOT compile <c>a * b + c</c> as a multiplication and an addition, each rounded (sketching/docs/determinism.md).
/// Comparisons, negation, <see cref="Math.Abs(double)"/> and <see cref="Math.Round(double)"/> are exact, so they are used
/// too.
/// </remarks>
internal static class KerfAngles
{
    private const double Pi = 3.141592653589793;           // Math.PI, the double nearest π
    private const double HalfPi = 1.5707963267948966;      // the double nearest π/2
    private const double SixthPi = 0.5235987755982988;     // the double nearest π/6
    private const double DegreesPerRadian = 57.29577951308232;   // the double nearest 180/π
    private const double RadiansPerDegree = 0.017453292519943295; // the double nearest π/180
    private const double TanFifteenDegrees = 0.2679491924311227;  // tan(π/12), the reduction's threshold

    // √3, correctly rounded by IEEE 754's square root
    private static readonly double SqrtThree = Math.Sqrt(3.0);

    // atan's series on |z| <= tan(15°): z·(1 - z²/3 + z⁴/5 - …), 15 terms; the first neglected is below 2^-60·|z|
    private static readonly double[] AtanCoefficients = Series(15, k => (k % 2 == 0 ? 1.0 : -1.0) / (2 * k + 1));

    // sine's and cosine's series on |x| <= π/4: x·(1 - x²/3! + …) and 1 - x²/2! + …; the first neglected terms are below
    // 2^-60 of the result
    private static readonly double[] SinCoefficients = Series(10, k => (k % 2 == 0 ? 1.0 : -1.0) / Factorial(2 * k + 1));
    private static readonly double[] CosCoefficients = Series(11, k => (k % 2 == 0 ? 1.0 : -1.0) / Factorial(2 * k));

    /// <summary>The angle of (<paramref name="x"/>, <paramref name="y"/>) from the x axis, in degrees in (-180, 180]; 0 for (0, 0).</summary>
    public static double Atan2Degrees(double y, double x) => Atan2(y, x) * DegreesPerRadian;

    /// <summary>The angle of (<paramref name="x"/>, <paramref name="y"/>) from the x axis, in radians in (-π, π]; 0 for (0, 0).</summary>
    public static double Atan2(double y, double x)
    {
        double ax = Math.Abs(x), ay = Math.Abs(y);
        if (ax == 0 && ay == 0)
            return 0;
        double a = ay <= ax ? AtanUnit(ay / ax) : HalfPi - AtanUnit(ax / ay);
        if (x < 0)
            a = Pi - a;
        return y < 0 ? -a : a;
    }

    /// <summary>
    /// The cosine and sine of an angle in degrees. Multiples of 90° are exact (cos 90° is 0, sin 180° is 0), as the angle
    /// is reduced in degrees before it is turned into radians.
    /// </summary>
    public static (double Cos, double Sin) CosSinDegrees(double degrees)
    {
        double turns = Math.Round(degrees / 90.0);                // the nearest multiple of 90°, exactly
        double reduced = (degrees - turns * 90.0) * RadiansPerDegree;   // within ±45° (and a rounding), in radians
        double x2 = reduced * reduced;
        double s = reduced * Horner(SinCoefficients, x2);
        double c = Horner(CosCoefficients, x2);
        double quarter = turns - 4.0 * Math.Floor(turns / 4.0);   // 0, 1, 2 or 3, exactly
        return quarter switch
        {
            0 => (c, s),
            1 => (-s, c),
            2 => (-c, -s),
            _ => (s, -c),
        };
    }

    // atan(t) for 0 <= t <= 1, by atan(t) = π/6 + atan((t√3 - 1)/(t + √3)) above tan(15°), then its series
    private static double AtanUnit(double t)
    {
        if (t <= TanFifteenDegrees)
            return t * Horner(AtanCoefficients, t * t);
        double z = (t * SqrtThree - 1.0) / (t + SqrtThree);
        return SixthPi + z * Horner(AtanCoefficients, z * z);
    }

    // c[0] + u·(c[1] + u·(c[2] + …)), from the innermost term out
    private static double Horner(double[] c, double u)
    {
        double sum = c[^1];
        for (int k = c.Length - 2; k >= 0; k--)
            sum = c[k] + u * sum;
        return sum;
    }

    private static double[] Series(int count, Func<int, double> term)
    {
        var c = new double[count];
        for (int k = 0; k < count; k++)
            c[k] = term(k);
        return c;
    }

    // n! as a double: exact up to 22!, rounded once per step beyond (each step an IEEE multiplication)
    private static double Factorial(int n)
    {
        double f = 1;
        for (int k = 2; k <= n; k++)
            f *= k;
        return f;
    }
}
