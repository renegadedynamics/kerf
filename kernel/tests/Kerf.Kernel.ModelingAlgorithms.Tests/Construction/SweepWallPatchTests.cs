// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// The proof that a sweep's outline and its holes keep apart (decision 83205): what it calls apart must be, at every place, on
/// splines, rational ones and turning ones, as nothing after it looks for a crossing.
/// </summary>
public class SweepWallPatchTests
{
    private const int Pairs = 1000;

    // Two random pieces, moving and bending along the stretch, against their points, 13 by 13 at 11 places
    [Theory]
    [InlineData(1, false)]
    [InlineData(2, true)]
    [InlineData(3, false)]
    [InlineData(4, true)]
    public void What_is_proved_apart_is_never_nearer(int seed, bool rational)
    {
        var random = new Random(seed);
        int apart = 0;
        for (int n = 0; n < Pairs; n++)
        {
            var (a, b) = (Piece(random, rational, 0), Piece(random, rational, 1.5 * random.NextDouble()));
            var (proved, found, at, _) = a.Patch.Apart(b.Patch, double.PositiveInfinity);
            Assert.InRange(at, 0, 1);
            if (proved > 0)
            {
                apart++;
            }

            double nearest = double.PositiveInfinity;
            for (int k = 0; k <= 10; k++)
            {
                double v = k / 10.0;
                for (int i = 0; i <= 12; i++)
                {
                    var p = a.At(i / 12.0, v);
                    for (int j = 0; j <= 12; j++)
                    {
                        var q = b.At(j / 12.0, v);
                        nearest = Math.Min(nearest, Math.Sqrt((p.X - q.X) * (p.X - q.X) + (p.Y - q.Y) * (p.Y - q.Y)));
                    }
                }
            }

            Assert.True(proved <= nearest + 1e-12, $"pair {n}: proved {proved} apart, {nearest} found");
            // What it found is there to be found: no nearer than the two come
            Assert.True(found >= proved - 1e-12, $"pair {n}: found {found}, under {proved} proved");
        }

        Assert.True(apart > Pairs / 20, $"only {apart} proved apart");
    }

    // Halved, restricted and carried past its ends it is the same piece
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_piece_halved_or_restricted_is_the_same_piece(bool rational)
    {
        var random = new Random(9);
        for (int n = 0; n < 200; n++)
        {
            var piece = Piece(random, rational, 0);
            Same(piece.Patch.Across.First, 0, 0);
            Same(piece.Patch.Along.Second, 0, 0.5);
            Same(piece.Patch.Along.Second.Along.First, 0, 0.5);
            Same(piece.Patch.Restricted(0.3, 0.8), 0, 0.3);
            Same(piece.Patch.Restricted(0.3, 0.3), 0, 0.3);
            Same(piece.Patch.Restricted(-0.1, 0.2), 0, -0.1);
            Same(piece.Patch.Across.Second.Restricted(0.7, 1), 0.5, 0.7);
            Same(piece.Patch.Raised(7).Restricted(0.4, 1), 0, 0.4);

            void Same(SweepWallPatch part, double u, double v)
            {
                var (p, q) = (part.Corner(false), piece.At(u, v));
                Assert.Equal(q.X, p.X, 1e-9);
                Assert.Equal(q.Y, p.Y, 1e-9);
            }
        }
    }

    // Weights that change sign bound nothing
    [Fact]
    public void A_piece_without_positive_weights_proves_nothing()
    {
        double[] x = [0, 0, 1, 1], y = [0, 0, 0, 0];
        var bad = new SweepWallPatch(2, 2, x, y, [1, 1, -0.5, 1], 0, 1);
        var far = new SweepWallPatch(2, 2, [100, 100, 101, 101], y, null, 0, 1);
        Assert.False(bad.Apart(far, 1).Proved > 0);
        Assert.False(far.Apart(bad, 1).Proved > 0);
        Assert.False(bad.Clear(far) > 0);
    }

    private static (SweepWallPatch Patch, Func<double, double, (double X, double Y)> At) Piece(Random random, bool rational, double off)
    {
        const int rows = 4, columns = 4;
        var (hx, hy, w) = (new double[rows * columns], new double[rows * columns], new double[rows * columns]);
        double turn = 2 * Math.PI * random.NextDouble(), spin = 2 * random.NextDouble() - 1, step = random.NextDouble();
        for (int i = 0; i < rows; i++)
        {
            for (int k = 0; k < columns; k++)
            {
                double x = i / 3.0 - 0.5 + 0.1 * random.NextDouble(), y = 0.2 * random.NextDouble(), angle = turn + spin * k / 3;
                int at = i * columns + k;
                w[at] = rational ? 0.5 + random.NextDouble() : 1;
                hx[at] = w[at] * (x * Math.Cos(angle) - y * Math.Sin(angle) + off + step * k / 3);
                hy[at] = w[at] * (x * Math.Sin(angle) + y * Math.Cos(angle) + off);
            }
        }

        return (new SweepWallPatch(rows, columns, hx, hy, rational ? w : null, 0, 1), At);

        (double, double) At(double u, double v)
        {
            double sx = 0, sy = 0, sw = 0;
            for (int i = 0; i < rows; i++)
            {
                for (int k = 0; k < columns; k++)
                {
                    double b = Bernstein(i, u) * Bernstein(k, v);
                    (sx, sy, sw) = (sx + b * hx[i * columns + k], sy + b * hy[i * columns + k], sw + b * w[i * columns + k]);
                }
            }

            return (sx / sw, sy / sw);
        }
    }

    private static double Bernstein(int i, double t) => (i is 0 or 3 ? 1 : 3) * Math.Pow(t, i) * Math.Pow(1 - t, 3 - i);
}
