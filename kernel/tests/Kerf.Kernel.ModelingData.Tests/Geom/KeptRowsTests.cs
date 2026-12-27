// Kerf: what a surface's cache keeps from one evaluation to the next at the same parameter gives a fresh cache's bits
// (decision 84208).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Splines;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Issue 196: an integration runs along one parameter of a patch with the other fixed, and the row of poles that the fixed one
/// leaves, which takes most of the work at degree 25, was evaluated again at every point.
/// </summary>
[Collection(OcctPathSwitch.Name)]
public class KeptRowsTests
{
    private const int Along = 40;

    // One patch, plain or rational, or four spans of uneven lengths each way (whose blocks across are their own)
    private static Surface Made(int nu, int nv, bool rational, bool spans)
    {
        var random = new Random(1960 + nu + nv);
        int extra = spans ? 3 : 0;
        var poles = new NCollection_Array2<Point3D>(1, nu + 1 + extra, 1, nv + 1 + extra);
        var weights = new NCollection_Array2<double>(1, nu + 1 + extra, 1, nv + 1 + extra);
        for (int i = 1; i <= nu + 1 + extra; i++)
        {
            for (int j = 1; j <= nv + 1 + extra; j++)
            {
                poles[i, j] = new Point3D(i + 0.3 * random.NextDouble(), j + 0.3 * random.NextDouble(), 4 * random.NextDouble());
                weights[i, j] = 1 + random.NextDouble();
            }
        }

        if (!spans)
        {
            return rational ? new BezierSurface(poles, weights) : new BezierSurface(poles);
        }

        static (NCollection_Array1<double> Knots, NCollection_Array1<int> Mults) Uneven(int degree)
        {
            var knots = new NCollection_Array1<double>(1, 5);
            var mults = new NCollection_Array1<int>(1, 5);
            double[] at = [0, 0.05, 0.5, 0.9, 1];
            for (int i = 1; i <= 5; i++)
            {
                knots[i] = at[i - 1];
                mults[i] = i is 1 or 5 ? degree + 1 : 1;
            }

            return (knots, mults);
        }

        var (ku, mu) = Uneven(nu);
        var (kv, mv) = Uneven(nv);
        return rational ? new BSplineSurface(poles, weights, ku, kv, mu, mv, nu, nv) : new BSplineSurface(poles, ku, kv, mu, mv, nu, nv);
    }

    [Theory]
    [InlineData(25, 25, false, false)]
    [InlineData(25, 18, false, false)]
    [InlineData(17, 24, true, false)]
    [InlineData(20, 20, false, true)]
    [InlineData(22, 16, true, true)]
    public void Points_along_a_patch_have_a_fresh_caches_bits_from_a_few_rows(int nu, int nv, bool rational, bool spans)
    {
        Surface surface = Made(nu, nv, rational, spans);
        var kept = new SurfaceAdaptor(surface);
        bool alongU = nu <= nv;
        int rows = 0;
        foreach (double at in (ReadOnlySpan<double>)[0.13, 0.13, 0.62, 0.13, 0.97])
        {
            for (int i = 0; i < Along; i++)
            {
                double t = (i + 0.5) / Along;
                var (u, v) = alongU ? (t, at) : (at, t);

                Counted(() => kept.EvalD1(u, v), ref rows, out Surface.ResD1 first);
                Assert.Equal(new SurfaceAdaptor(surface).EvalD1(u, v), first);

                // The second derivatives among them, whose rows are others
                if (i % 7 == 0)
                {
                    Counted(() => kept.EvalD2(u, v), ref rows, out Surface.ResD2 second);
                    Assert.Equal(new SurfaceAdaptor(surface).EvalD2(u, v), second);
                }
            }
        }

        // Without them kept, two or more rows for each point: at least 2 x 5 x 40
        Assert.InRange(rows, 1, spans ? 260 : 60);
    }

    private static void Counted<T>(Func<T> evaluate, ref int rows, out T result)
    {
        int before = SurfaceCache.s_rowsEvaluated;
        result = evaluate();
        rows += SurfaceCache.s_rowsEvaluated - before;
    }
}
