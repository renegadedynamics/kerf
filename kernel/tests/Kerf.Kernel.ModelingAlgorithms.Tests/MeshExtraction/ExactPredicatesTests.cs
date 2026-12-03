// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Meshing;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The exact orientation signs a mesh's crossing check stands on (decision 3803): on points a few units in the last
/// place from a line or a plane, where floating point's sign is often wrong, each sign is the exact one, checked against
/// integers worked out here independently.
/// </summary>
public class ExactPredicatesTests
{
    private const double Ulp = 1.0 / (1L << 53);

    // The exact sign by integers: every coordinate here is a multiple of 2^-60, so 2^60 times it is an integer
    private static int Exact2D(double ax, double ay, double bx, double by, double cx, double cy)
    {
        static BigInteger I(double x) => new BigInteger(Math.ScaleB(x, 60));
        return ((I(bx) - I(ax)) * (I(cy) - I(ay)) - (I(by) - I(ay)) * (I(cx) - I(ax))).Sign;
    }

    [Fact]
    public void Orient2D_is_exact_near_a_line_where_floating_point_isn_t()
    {
        // Shewchuk's example: a grid of points within a few units in the last place of the line through (12, 12) and (24, 24)
        int wrong = 0;
        for (int i = 0; i < 64; i++)
        {
            for (int j = 0; j < 64; j++)
            {
                double x = 0.5 + i * Ulp, y = 0.5 + j * Ulp;
                int exact = Exact2D(x, y, 12, 12, 24, 24);
                Assert.Equal(exact, ExactPredicates.Orient2D(x, y, 12, 12, 24, 24));
                double naive = (12 - x) * (24 - y) - (12 - y) * (24 - x);
                wrong += Math.Sign(naive) != exact ? 1 : 0;
            }
        }

        // The grid is one where floating point does get signs wrong, or the test would prove nothing
        Assert.True(wrong > 0);
    }

    [Fact]
    public void Orient3D_is_exact_for_a_point_a_unit_in_the_last_place_off_a_plane()
    {
        // The plane x + y + z = 1.5 through three points; a fourth on it, and one a unit in the last place either side
        double[] p = [1.5, 0, 0, 0, 1.5, 0, 0, 0, 1.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5 + Ulp, 0.5, 0.5, 0.5 - Ulp / 2];
        Assert.Equal(0, ExactPredicates.Orient3D(p, 0, 1, 2, 3));
        Assert.Equal(1, ExactPredicates.Orient3D(p, 0, 1, 2, 4));
        Assert.Equal(-1, ExactPredicates.Orient3D(p, 0, 1, 2, 5));
        // Far from the origin, where the differences round
        double[] q = [1e8 + 1.5, 1e8, 1e8, 1e8, 1e8 + 1.5, 1e8, 1e8, 1e8, 1e8 + 1.5, 1e8 + 0.5, 1e8 + 0.5, 1e8 + 0.5];
        Assert.Equal(0, ExactPredicates.Orient3D(q, 0, 1, 2, 3));
        // Tiny numbers, subnormal ones among them
        double[] tiny = [0, 0, 0, double.Epsilon, 0, 0, 0, double.Epsilon, 0, 0, 0, double.Epsilon];
        Assert.Equal(1, ExactPredicates.Orient3D(tiny, 0, 1, 2, 3));
    }
}
