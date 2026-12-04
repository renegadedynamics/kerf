// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

namespace Kerf.Meshing;

/// <summary>
/// The signs of the orientation determinants, exact on doubles (decision 3803): a mesh's checks decide whether two
/// triangles touch, and a sign read wrong there makes a crossing mesh look sound or a sound one look crossed. Each sign
/// is first taken in floating point and kept where it is past Shewchuk's error bound for that sum (his
/// <c>orient2d</c>/<c>orient3d</c> stage A bounds, which allow for the rounding of the differences too); otherwise it is
/// worked out again with integers, every double being an integer times a power of two, so the sign is the exact one.
/// </summary>
internal static class ExactPredicates
{
    // Shewchuk's ccwerrboundA and o3derrboundA, (3 + 16e)e and (7 + 56e)e for e = 2^-53
    private const double Epsilon = 1.1102230246251565e-16;
    private const double Orient2DBound = (3.0 + 16.0 * Epsilon) * Epsilon;
    private const double Orient3DBound = (7.0 + 56.0 * Epsilon) * Epsilon;

    // Below this the filters' bounds don't hold: they assume no product underflows, and products of numbers near 2^-357
    // do, so such a sign goes straight to the integers (the review's cases of 3 December 2026)
    private static readonly double Tiny = Math.ScaleB(1.0, -900);

    /// <summary>
    /// The sign of (b − a) × (c − a) in the plane of two coordinates: 1 where a, b, c run anticlockwise, −1 clockwise,
    /// 0 where they are in a line.
    /// </summary>
    public static int Orient2D(double ax, double ay, double bx, double by, double cx, double cy)
    {
        double left = (bx - ax) * (cy - ay), right = (by - ay) * (cx - ax);
        double det = left - right;
        double permanent = Math.Abs(left) + Math.Abs(right);
        double bound = Orient2DBound * permanent;
        if (permanent < Tiny)
        {
            return Orient2DExact(ax, ay, bx, by, cx, cy);
        }

        if (det > bound)
        {
            return 1;
        }

        if (-det > bound)
        {
            return -1;
        }

        return Orient2DExact(ax, ay, bx, by, cx, cy);
    }

    /// <summary>
    /// The sign of ((b − a) × (c − a)) · (d − a): 1 where d is on the side the triangle a, b, c faces (its corners
    /// anticlockwise seen from there), −1 behind it, 0 where the four points are in one plane.
    /// </summary>
    public static int Orient3D(ReadOnlySpan<double> p, int a, int b, int c, int d)
    {
        double ax = p[3 * a], ay = p[3 * a + 1], az = p[3 * a + 2];
        double ux = p[3 * b] - ax, uy = p[3 * b + 1] - ay, uz = p[3 * b + 2] - az;
        double vx = p[3 * c] - ax, vy = p[3 * c + 1] - ay, vz = p[3 * c + 2] - az;
        double wx = p[3 * d] - ax, wy = p[3 * d + 1] - ay, wz = p[3 * d + 2] - az;
        double vywz = vy * wz, vzwy = vz * wy, vzwx = vz * wx, vxwz = vx * wz, vxwy = vx * wy, vywx = vy * wx;
        double det = ux * (vywz - vzwy) + uy * (vzwx - vxwz) + uz * (vxwy - vywx);
        double permanent = (Math.Abs(vywz) + Math.Abs(vzwy)) * Math.Abs(ux) + (Math.Abs(vzwx) + Math.Abs(vxwz)) * Math.Abs(uy)
                           + (Math.Abs(vxwy) + Math.Abs(vywx)) * Math.Abs(uz);
        double bound = Orient3DBound * permanent;
        if (permanent < Tiny)
        {
            return Orient3DExact(p, a, b, c, d);
        }

        if (det > bound)
        {
            return 1;
        }

        if (-det > bound)
        {
            return -1;
        }

        return Orient3DExact(p, a, b, c, d);
    }

    private static int Orient2DExact(double ax, double ay, double bx, double by, double cx, double cy)
    {
        int shift = LeastExponent([ax, ay, bx, by, cx, cy]);
        BigInteger iax = Scaled(ax, shift), iay = Scaled(ay, shift), ibx = Scaled(bx, shift), iby = Scaled(by, shift);
        BigInteger icx = Scaled(cx, shift), icy = Scaled(cy, shift);
        return ((ibx - iax) * (icy - iay) - (iby - iay) * (icx - iax)).Sign;
    }

    private static int Orient3DExact(ReadOnlySpan<double> p, int a, int b, int c, int d)
    {
        Span<double> values = [p[3 * a], p[3 * a + 1], p[3 * a + 2], p[3 * b], p[3 * b + 1], p[3 * b + 2],
                               p[3 * c], p[3 * c + 1], p[3 * c + 2], p[3 * d], p[3 * d + 1], p[3 * d + 2]];
        int shift = LeastExponent(values);
        Span<BigInteger> v = new BigInteger[12];
        for (int i = 0; i < 12; i++)
        {
            v[i] = Scaled(values[i], shift);
        }

        BigInteger ux = v[3] - v[0], uy = v[4] - v[1], uz = v[5] - v[2];
        BigInteger vx = v[6] - v[0], vy = v[7] - v[1], vz = v[8] - v[2];
        BigInteger wx = v[9] - v[0], wy = v[10] - v[1], wz = v[11] - v[2];
        return (ux * (vy * wz - vz * wy) + uy * (vz * wx - vx * wz) + uz * (vx * wy - vy * wx)).Sign;
    }

    // The least binary exponent of the numbers' last bits, so that each is an integer once divided by 2^shift
    private static int LeastExponent(ReadOnlySpan<double> values)
    {
        int least = int.MaxValue;
        foreach (double x in values)
        {
            if (x != 0)
            {
                least = Math.Min(least, Decompose(x, out _));
            }
        }

        return least == int.MaxValue ? 0 : least;
    }

    // x as mantissa * 2^exponent, the mantissa an integer of up to 53 bits
    private static int Decompose(double x, out long mantissa)
    {
        long bits = BitConverter.DoubleToInt64Bits(x);
        int biased = (int)((bits >> 52) & 0x7FF);
        long fraction = bits & 0xFFFFFFFFFFFFFL;
        // A subnormal has no hidden bit and the least exponent
        mantissa = biased == 0 ? fraction : fraction | (1L << 52);
        int exponent = (biased == 0 ? 1 : biased) - 1075;
        if (bits < 0)
        {
            mantissa = -mantissa;
        }

        return exponent;
    }

    private static BigInteger Scaled(double x, int shift)
    {
        if (x == 0)
        {
            return BigInteger.Zero;
        }

        int exponent = Decompose(x, out long mantissa);
        return new BigInteger(mantissa) << (exponent - shift);
    }
}
