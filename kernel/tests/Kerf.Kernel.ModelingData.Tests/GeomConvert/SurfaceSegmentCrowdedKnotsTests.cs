// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 90422: <c>BSplineSurface.Segment</c> on u knots crowded closer than its tolerance (1e-9). Inserting a bound
/// merged it with the last knot within 1e-9 rather than the one it stands on, and the start was taken past a knot within
/// 1e-9: the segment lost spans and was off the surface. Checked against de Boor's algorithm on the poles and knots as
/// given, independent of the kernel's evaluation.
/// </summary>
public class SurfaceSegmentCrowdedKnotsTests
{
    private static Point3D DeBoor(IReadOnlyList<Point3D> poles, double[] flat, int p, double u)
    {
        int s = p;
        while (s < poles.Count - 1 && !(u < flat[s + 1]))
            s++;
        var d = new Point3D[p + 1];
        for (int j = 0; j <= p; j++)
            d[j] = poles[j + s - p];
        for (int r = 1; r <= p; r++)
            for (int j = p; j >= r; j--)
            {
                double den = flat[j + 1 + s - r] - flat[j + s - p], a = den == 0 ? 0 : (u - flat[j + s - p]) / den;
                d[j] = new Point3D((1 - a) * d[j - 1].X + a * d[j].X, (1 - a) * d[j - 1].Y + a * d[j].Y, (1 - a) * d[j - 1].Z + a * d[j].Z);
            }
        return d[p];
    }

    [Theory]
    [InlineData(30)]
    [InlineData(100)]
    public void SegmentKeepsEverySpanOfCrowdedKnots(int spans)
    {
        // Degree 3 x 3, u knots k⁸ from 0 (at 30 spans, gaps 1.5e-12 and 3.9e-10 first; at 100, 1e-16 and 2.6e-14)
        int nu = spans + 3, nv = 8;
        var ku = Enumerable.Range(0, spans + 1).Select(i => Math.Pow((double)i / spans, 8)).ToArray();
        var mu = ku.Select((_, i) => i == 0 || i == spans ? 4 : 1).ToArray();
        double[] kv = [0, 0.2, 0.4, 0.6, 0.8, 1.0];
        int[] mv = [4, 1, 1, 1, 1, 4];
        var poles = new Point3D[nu * nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                poles[i * nv + j] = new Point3D(0.25 * i, 0.5 * j, 0.5 * Math.Sin(0.3 * i) * Math.Cos(0.7 * j));
        var surface = new BSplineSurface(new Grid<Point3D>(poles, nu, nv), ku, kv, mu, mv, 3, 3);
        var fu = ku.SelectMany((k, i) => Enumerable.Repeat(k, mu[i])).ToArray();
        var fv = kv.SelectMany((k, i) => Enumerable.Repeat(k, mv[i])).ToArray();

        Point3D Reference(double u, double v)
        {
            var q = new Point3D[nu];
            for (int i = 0; i < nu; i++)
                q[i] = DeBoor(Enumerable.Range(0, nv).Select(j => poles[i * nv + j]).ToArray(), fv, 3, v);
            return DeBoor(q, fu, 3, u);
        }

        // The whole surface (was 0.29 off, a span lost), from inside the crowd (its start was moved onto the next knot
        // past it), and a piece of the crowd alone
        foreach (var (u1, u2, v1, v2) in new[] { (0.0, 1.0, 0.0, 1.0), (ku[1] + 0.3 * (ku[2] - ku[1]), 1.0, 0.0, 1.0), (0.0, ku[3], 0.2, 0.7) })
        {
            var piece = (BSplineSurface)surface.Copy();
            piece.Segment(u1, u2, v1, v2, 1e-9, 1e-9);
            Assert.Equal(u1, piece.UKnotSequence[0]);
            Assert.Equal(u2, piece.UKnotSequence[^1]);
            Assert.Equal(ku.Count(k => k > u1 && k < u2) + 2, piece.UKnots.Count);
            for (int i = 0; i < spans; i++)
                for (int k = 0; k <= 4; k++)
                {
                    double u = ku[i] + k / 4.0 * (ku[i + 1] - ku[i]);
                    if (u < u1 || u > u2)
                        continue;
                    foreach (double v in new[] { v1, 0.5 * (v1 + v2), v2 })
                        Assert.True((piece.Evaluate(u, v) - Reference(u, v)).Magnitude < 1e-12, $"[{u1}, {u2}] at ({u}, {v})");
                }
        }
    }
}
