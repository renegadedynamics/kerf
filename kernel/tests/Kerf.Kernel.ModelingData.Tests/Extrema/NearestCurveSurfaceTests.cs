// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 96201: the sampled curve/surface extrema (GenExtCS, so ExtCS on a B-spline, Bézier or other sampled pair) add
/// the nearest pair after OCCT's where every extremum OCCT found is further than a pair already in hand. OCCT refines its
/// particle swarm's minimum with a root search of the distance's gradient, which can end at a saddle or at a bound short of
/// the minimum. Checked against a search of both shapes apart from the extrema (<see cref="Searched"/>).
/// </summary>
public class NearestCurveSurfaceTests(ITestOutputHelper output)
{
    // A bicubic Bézier patch over about 30 x 30, its poles' heights from the seed
    private static BezierSurface Patch(Random random)
    {
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[4 * i + j] = new Point3D(10 * i + 4 * (random.NextDouble() - 0.5), 10 * j + 4 * (random.NextDouble() - 0.5),
                    16 * (random.NextDouble() - 0.5));
            }
        }
        return new BezierSurface(new Grid<Point3D>(poles, 4, 4));
    }

    // A cubic Bézier curve with its poles in a box around the patch
    private static BezierCurve3D Arc(Random random)
    {
        var poles = new Point3D[4];
        for (int i = 0; i < 4; i++)
        {
            poles[i] = new Point3D(40 * random.NextDouble() - 5, 40 * random.NextDouble() - 5, 30 * (random.NextDouble() - 0.5));
        }
        return new BezierCurve3D(poles);
    }

    // The distance from p to the patch, a distance attained (so at least the least): the nearest node of a 41 x 41 grid,
    // the local search from it where it ends in the range, and the local search along each side of the patch from the
    // side's nearest node (the gradient need not vanish on a side)
    private static double Projected(SurfaceAdaptorBase s, Point3D p)
    {
        const int N = 40;
        double best = double.PositiveInfinity, bu = 0, bv = 0;
        for (int i = 0; i <= N; i++)
        {
            for (int j = 0; j <= N; j++)
            {
                double d = p.DistanceSquaredTo(s.Value((double)i / N, (double)j / N));
                if (d < best)
                {
                    (best, bu, bv) = (d, (double)i / N, (double)j / N);
                }
            }
        }
        var local = new GenLocateExtPS(s);
        local.Perform(p, bu, bv);
        if (local.IsDone)
        {
            local.Point().Parameter(out double u, out double v);
            if (u is >= 0 and <= 1 && v is >= 0 and <= 1)
            {
                best = Math.Min(best, p.DistanceSquaredTo(s.Value(u, v)));
            }
        }
        // Each side: golden section on the side's iso from around its nearest node
        for (int side = 0; side < 4; side++)
        {
            Func<double, Point3D> at = side switch
            {
                0 => w => s.Value(w, 0),
                1 => w => s.Value(w, 1),
                2 => w => s.Value(0, w),
                _ => w => s.Value(1, w),
            };
            best = Math.Min(best, GoldenMin(w => p.DistanceSquaredTo(at(w)), 0, 1, 4 * N));
        }
        return Math.Sqrt(best);
    }

    // The least of f over [a, b]: f at n + 1 even nodes, then golden section around every node lower than its neighbours
    private static double GoldenMin(Func<double, double> f, double a, double b, int n)
    {
        var values = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            values[i] = f(a + (b - a) * i / n);
        }
        double best = values.Min();
        for (int i = 0; i <= n; i++)
        {
            if ((i > 0 && values[i - 1] < values[i]) || (i < n && values[i + 1] < values[i]))
            {
                continue;
            }
            double lo = a + (b - a) * Math.Max(0, i - 1) / n, hi = a + (b - a) * Math.Min(n, i + 1) / n;
            const double R = 0.6180339887498949;
            double x1 = hi - R * (hi - lo), x2 = lo + R * (hi - lo), f1 = f(x1), f2 = f(x2);
            for (int k = 0; k < 60 && hi - lo > 1e-14; k++)
            {
                if (f1 < f2)
                {
                    (hi, x2, f2) = (x2, x1, f1);
                    x1 = hi - R * (hi - lo);
                    f1 = f(x1);
                }
                else
                {
                    (lo, x1, f1) = (x1, x2, f2);
                    x2 = lo + R * (hi - lo);
                    f2 = f(x2);
                }
            }
            best = Math.Min(best, Math.Min(f1, f2));
        }
        return best;
    }

    // The least distance between the curve (one span) and the patch, attained, by sampling the curve at 201 points and
    // refining every local minimum of their distances to the patch by golden section, each distance by Projected
    internal static double Searched(CurveAdaptorBase c, SurfaceAdaptorBase s) =>
        GoldenMin(t => Math.Pow(Projected(s, c.Value(t)), 2), c.FirstParameter(), c.LastParameter(), 200) is var d2
            ? Math.Sqrt(d2)
            : 0;

    private static double Least(ExtCS ext)
    {
        double least = double.PositiveInfinity;
        for (int i = 1; i <= ext.ExtCount; i++)
        {
            least = Math.Min(least, ext.SquareDistance(i));
        }
        return Math.Sqrt(least);
    }

    // The measurement behind decision 96201 (KERF_GCS_PROBE=1 to run): 150 random curve/patch pairs, ExtCS's least distance
    // with OCCT's extrema alone and now, against Searched
    [Fact]
    public void Probe_random_pairs()
    {
        if (Environment.GetEnvironmentVariable("KERF_GCS_PROBE") != "1")
        {
            return;
        }
        var random = new Random(9620);
        int farBefore = 0, farAfter = 0, none = 0, added = 0;
        double worstBefore = 0, worstAfter = 0, nearerThanSearch = 0;
        for (int n = 0; n < 150; n++)
        {
            var s = new SurfaceAdaptor(Patch(random));
            var c = new CurveAdaptor(Arc(random));
            GenExtCS.t_asOcct = true;
            ExtCS before;
            try
            {
                before = new ExtCS(c, s, 1e-9, 1e-9);
            }
            finally
            {
                GenExtCS.t_asOcct = false;
            }
            var after = new ExtCS(c, s, 1e-9, 1e-9);
            double searched = Searched(c, s);
            if (before.ExtCount == 0)
            {
                none++;
                output.WriteLine($"{n}: no extremum (searched {searched:R})");
                continue;
            }
            double b = Least(before), a = Least(after);
            if (after.ExtCount > before.ExtCount)
            {
                added++;
            }
            if (b - searched > 1e-6)
            {
                farBefore++;
                worstBefore = Math.Max(worstBefore, b - searched);
            }
            if (a - searched > 1e-6)
            {
                farAfter++;
                worstAfter = Math.Max(worstAfter, a - searched);
            }
            nearerThanSearch = Math.Max(nearerThanSearch, searched - a);
            if (b - searched > 1e-6 || a - searched > 1e-6 || a < b)
            {
                output.WriteLine($"{n}: OCCT {b:R} now {a:R} searched {searched:R} ({before.ExtCount} -> {after.ExtCount})");
            }
        }
        output.WriteLine($"far before {farBefore} (worst {worstBefore:R}), far after {farAfter} (worst {worstAfter:R}), " +
            $"added {added}, none {none}, now nearer than the search by up to {nearerThanSearch:R}");
    }
}
