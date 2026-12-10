// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Splines;
using PLibCore = Kerf.Engine.Numerics.Polynomials.PLib;

namespace Kerf.Kernel.Foundation.Tests;

/// <summary>
/// Decision 61001: the cheaper evaluation of a surface's cache (the polynomial's columns a vector at a time, and a rational
/// surface's first derivatives without the mixed one) gives what the code before it gave, to the bit. Each piece is
/// compared with the code it replaced, kept here as it was, over random coefficients of every width and degree a cache
/// has (degree up to 25, both directions' columns, rational and not), at parameters across [-1, 1] and at its ends.
/// </summary>
public class FirstDerivativeBitsTests
{
    private static readonly double[] Ends = [-1.0, 1.0, 0.0, -0.0, 0.5, -0.999999999];

    private static IEnumerable<double> Parameters(Random random)
    {
        foreach (double end in Ends)
        {
            yield return end;
        }

        for (int i = 0; i < 6; i++)
        {
            yield return random.NextDouble() * 2.0 - 1.0;
        }
    }

    // Coefficients as a cache holds them: of mixed scale and sign, some exactly zero
    private static double[] Coefficients(Random random, int count)
    {
        var c = new double[count];
        for (int i = 0; i < count; i++)
        {
            c[i] = random.Next(10) == 0 ? 0.0 : (random.NextDouble() * 2.0 - 1.0) * Math.Pow(10, random.Next(-6, 7));
        }

        return c;
    }

    private static void SameBits(ReadOnlySpan<double> expected, ReadOnlySpan<double> actual, string what)
    {
        for (int i = 0; i < expected.Length; i++)
        {
            if (BitConverter.DoubleToInt64Bits(expected[i]) != BitConverter.DoubleToInt64Bits(actual[i]))
            {
                Assert.Fail($"{what}: element {i} is {actual[i]:R}, the code before gave {expected[i]:R}");
            }
        }
    }

    [Fact]
    public void Polynomial_values_and_derivatives_of_wide_columns_are_the_scalar_codes_to_the_bit()
    {
        var random = new Random(61001);
        int compared = 0;
        foreach (int dimension in new[] { 5, 6, 7, 8, 9, 12, 13, 16, 20, 24, 27, 32, 40, 104 })
        {
            for (int degree = 0; degree <= 25; degree++)
            {
                double[] coeffs = Coefficients(random, (degree + 1) * dimension);
                foreach (double par in Parameters(random))
                {
                    for (int order = 0; order <= 2; order++)
                    {
                        var expected = new double[3 * dimension];
                        var actual = new double[3 * dimension];
                        Reference(order, par, degree, dimension, coeffs, expected);
                        if (order == 0)
                        {
                            PLibCore.NoDerivativeEvalPolynomial(par, degree, dimension, degree * dimension, coeffs, actual);
                        }
                        else
                        {
                            PLibCore.EvalPolynomial(par, order, degree, dimension, coeffs, actual);
                        }

                        SameBits(expected.AsSpan(0, (order + 1) * dimension), actual.AsSpan(0, (order + 1) * dimension),
                                 $"order {order}, dimension {dimension}, degree {degree}, at {par:R}");
                        compared++;
                    }
                }
            }
        }

        Assert.True(compared > 1000);
    }

    [Fact]
    public void A_value_alone_is_the_value_beside_its_derivative_to_the_bit()
    {
        // The cache's D1 takes the value row alone where it took the value and the mixed derivative (decision 61001)
        var random = new Random(61002);
        foreach (int dimension in new[] { 1, 2, 3, 4, 5, 8, 16 })
        {
            for (int degree = 0; degree <= 25; degree++)
            {
                double[] coeffs = Coefficients(random, (degree + 1) * dimension);
                foreach (double par in Parameters(random))
                {
                    var alone = new double[dimension];
                    var beside = new double[2 * dimension];
                    PLibCore.NoDerivativeEvalPolynomial(par, degree, dimension, degree * dimension, coeffs, alone);
                    PLibCore.EvalPolynomial(par, 1, degree, dimension, coeffs, beside);
                    SameBits(beside.AsSpan(0, dimension), alone, $"dimension {dimension}, degree {degree}, at {par:R}");
                }
            }
        }
    }

    [Fact]
    public void A_rational_surfaces_first_derivatives_are_the_general_loops_to_the_bit()
    {
        var random = new Random(61003);
        for (int k = 0; k < 20000; k++)
        {
            // (0,0), (0,1), (1,0), (1,1) homogeneous derivatives, 3 coordinates and a weight each; weights from 1e-8 to 1e8
            var h = new double[16];
            for (int i = 0; i < 16; i++)
            {
                h[i] = (random.NextDouble() * 2.0 - 1.0) * Math.Pow(10, random.Next(-4, 5));
            }

            h[3] = Math.Pow(10, random.NextDouble() * 16.0 - 8.0);
            var expected = new double[12];
            SurfaceBSplSLib.RationalDerivative(1, 1, 1, 1, h, expected);
            var actual = (double[])h.Clone();
            SurfaceBSplSLib.RationalFirstDerivatives(actual);
            SameBits(expected.AsSpan(0, 9), actual.AsSpan(0, 9), $"case {k}");
        }
    }

    // PLib's evaluation as it was before decision 61001: the general recurrence for order 0 and the runtime loops for 1 and 2,
    // column by column within each degree step
    private static void Reference(int order, double par, int degree, int dimension, double[] coeffs, double[] result)
    {
        int top = degree * dimension;
        var r0 = new double[dimension];
        var r1 = new double[dimension];
        var r2 = new double[dimension];
        for (int i = 0; i < dimension; ++i)
        {
            r0[i] = coeffs[top + i];
        }

        int c = top;
        for (int deg = 0; deg < degree; ++deg)
        {
            c -= dimension;
            for (int i = 0; i < dimension; ++i)
            {
                double d1 = r1[i];
                double val = r0[i];
                if (order >= 2)
                {
                    r2[i] = r2[i] * par + d1 * 2.0;
                }

                if (order >= 1)
                {
                    r1[i] = d1 * par + val;
                }

                r0[i] = val * par + coeffs[c + i];
            }
        }

        r0.CopyTo(result, 0);
        if (order >= 1)
        {
            r1.CopyTo(result, dimension);
        }

        if (order >= 2)
        {
            r2.CopyTo(result, 2 * dimension);
        }
    }
}
