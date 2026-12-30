// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.CurveSurface;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>The curve and surface intersection's start points sorted: as OCCT's bubble sorts order them, bit for bit, and in no time where they are many.</summary>
public class SortStartPointsTests
{
    private static readonly double s_near = 10 * Precision.PConfusion();

    // As InterUtils had it, and OCCT has it
    private static void InTurns(double[] u, double[] v, double[] w)
    {
        bool sorted;
        do
        {
            sorted = true;
            for (int i = 1; i < w.Length; i++)
            {
                if (w[i] < w[i - 1])
                {
                    (w[i], w[i - 1]) = (w[i - 1], w[i]);
                    (u[i], u[i - 1]) = (u[i - 1], u[i]);
                    (v[i], v[i - 1]) = (v[i - 1], v[i]);
                    sorted = false;
                }
            }
        } while (!sorted);
        do
        {
            sorted = true;
            for (int i = 1; i < w.Length; i++)
            {
                if (w[i] - w[i - 1] < s_near)
                {
                    w[i] = w[i - 1];
                    if (u[i] < u[i - 1])
                    {
                        (u[i], u[i - 1]) = (u[i - 1], u[i]);
                        (v[i], v[i - 1]) = (v[i - 1], v[i]);
                        sorted = false;
                    }
                }
            }
        } while (!sorted);
        do
        {
            sorted = true;
            for (int i = 1; i < w.Length; i++)
            {
                if (w[i] - w[i - 1] < s_near && u[i] - u[i - 1] < s_near)
                {
                    u[i] = u[i - 1];
                    if (v[i] < v[i - 1])
                    {
                        (v[i], v[i - 1]) = (v[i - 1], v[i]);
                        sorted = false;
                    }
                }
            }
        } while (!sorted);
    }

    // Values of one kind: 0 any; 1 few, repeated; 2 steps just inside and just outside the tolerance; 3 the same about one value, where the steps' last bits count; 4 noughts of either
    // sign among tiny values; 5 all kinds. order: 0 as they come, 1 rising, 2 falling, 3 rising but for a few
    private static double[] Values(Random random, int count, int kind, int order)
    {
        double[] steps = [0, s_near, Math.BitDecrement(s_near), Math.BitIncrement(s_near), s_near / 2, s_near / 3, 0.999 * s_near, 1.001 * s_near, 2 * s_near];
        double about = random.Next(3) switch { 0 => 0, 1 => 17.25, _ => -3e5 }, walk = about;
        var values = new double[count];
        for (int i = 0; i < count; i++)
        {
            values[i] = (kind == 5 ? random.Next(5) : kind) switch
            {
                0 => random.NextDouble() * 20 - 10,
                1 => random.Next(4),
                2 => walk += steps[random.Next(steps.Length)],
                3 => about + steps[random.Next(steps.Length)] * random.Next(-3, 4),
                _ => random.Next(4) switch { 0 => 0.0, 1 => -0.0, 2 => s_near, _ => -double.Epsilon },
            };
        }
        if (order == 0 && kind == 2)
        {
            random.Shuffle(values);
        }
        if (order > 0)
        {
            Array.Sort(values);
        }
        if (order == 2)
        {
            Array.Reverse(values);
        }
        for (int i = 0; order == 3 && i < 3 && count > 1; i++)
        {
            int a = random.Next(count), b = random.Next(count);
            (values[a], values[b]) = (values[b], values[a]);
        }
        return values;
    }

    private static void Same(double[] u, double[] v, double[] w, string which)
    {
        InterUtils.SortedStartPoints points = new();
        for (int i = 0; i < w.Length; i++)
        {
            points.Append(u[i], v[i], w[i]);
        }
        InterUtils.SortStartPoints(points);
        InTurns(u, v, w);
        foreach ((double[] want, List<double> got) in new[] { (u, points.TabU), (v, points.TabV), (w, points.TabW) })
        {
            Assert.Equal(want.Length, got.Count);
            for (int i = 0; i < want.Length; i++)
            {
                if (BitConverter.DoubleToInt64Bits(want[i]) != BitConverter.DoubleToInt64Bits(got[i]))
                {
                    Assert.Fail($"{which}: at {i}, {want[i]:R} and {got[i]:R}");
                }
            }
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void The_order_is_the_bubble_sorts(int seed)
    {
        var random = new Random(seed);
        int[] counts = [0, 1, 2, 3, InterUtils.FewStartPoints, InterUtils.FewStartPoints + 1, 40, 64, 150, 400];
        foreach (int count in counts)
        {
            for (int kinds = 0; kinds < 6 * 6 * 6; kinds++)
            {
                (int ku, int kv, int kw, int order) = (kinds % 6, kinds / 6 % 6, kinds / 36, random.Next(4));
                Same(Values(random, count, ku, random.Next(4)), Values(random, count, kv, random.Next(4)), Values(random, count, kw, order), $"{count} points of kinds {ku} {kv} {kw} {order}");
            }
        }
    }

    [Fact]
    public void Values_that_are_not_finite_are_sorted_as_they_were()
    {
        var random = new Random(7);
        double[] odd = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, double.MaxValue, -double.MaxValue];
        for (int trial = 0; trial < 600; trial++)
        {
            int count = random.Next(2, 90);
            double[][] all = [Values(random, count, 5, random.Next(4)), Values(random, count, 5, random.Next(4)), Values(random, count, 5, random.Next(4))];
            for (int k = random.Next(1, 6); k > 0; k--)
            {
                all[random.Next(3)][random.Next(count)] = odd[random.Next(odd.Length)];
            }
            Same(all[0], all[1], all[2], $"trial {trial}");
        }
    }

    // 200,000 points in falling order: the bubble sort's swaps would be 2e10. The limit is far over what the sort takes, and far under that
    [Fact]
    public void Many_points_are_sorted_in_no_time()
    {
        InterUtils.SortedStartPoints points = new();
        for (int i = 0; i < 200_000; i++)
        {
            points.Append(i % 7, i % 11, 200_000 - i / 3);
        }
        using Cancellation.Scope limit = Cancellation.Within(TimeSpan.FromSeconds(20));
        InterUtils.SortStartPoints(points);
        Cancellation.ThrowIfRequested();
        Assert.True(points.TabW[0] < points.TabW[^1]);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(double.NaN)]
    public void A_cancel_is_heard(double first)
    {
        InterUtils.SortedStartPoints points = new();
        for (int i = 0; i < 1000; i++)
        {
            points.Append(i, i, i == 0 ? first : 1000 - i);
        }
        using var stop = new CancellationTokenSource();
        stop.Cancel();
        using Cancellation.Scope scope = Cancellation.Enter(stop.Token);
        Assert.Throws<OperationCanceledException>(() => InterUtils.SortStartPoints(points));
    }
}
