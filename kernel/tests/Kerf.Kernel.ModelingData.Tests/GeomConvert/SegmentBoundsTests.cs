// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 90424: the bounds of <c>Segment</c> on curves and surfaces. A bound a hair outside the knot range is the end
/// knot (it threw once any two knots were closer than the tolerance, even 1e-13 apart in the middle), and a bound moves onto
/// a knot only where that moves the segment's end by less than 1e-7 (on k⁸ knots it was moved 5e-13 onto the knot at
/// 1.52e-12, and the segment started 0.011 off). Checked against de Boor's algorithm on the poles and knots as given.
/// </summary>
public class SegmentBoundsTests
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

    // Degree 3 knots over [0, 1]: "dup13" uniform over 20 spans with every third interior knot doubled 1e-13 apart (as
    // imported files have them); "cluster8" k⁸ over 30 spans (first gaps 1.5e-12, 3.9e-10)
    private static double[] Knots(string kind) => kind == "dup13"
        ? Enumerable.Range(0, 21).Select(i => i / 20.0).Select((k, i) => i >= 2 && i < 20 && i % 3 == 2 ? (i - 1) / 20.0 + 1e-13 : k).ToArray()
        : Enumerable.Range(0, 31).Select(i => Math.Pow(i / 30.0, 8)).ToArray();

    private static (Point3D[] Poles, int[] Mults, double[] Flat) Curve(double[] knots)
    {
        var mults = knots.Select((_, i) => i == 0 || i == knots.Length - 1 ? 4 : 1).ToArray();
        var poles = Enumerable.Range(0, knots.Length + 2).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        return (poles, mults, knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray());
    }

    public static TheoryData<string, double, double, double, double> Bounds => new()
    {
        // kind, u1, u2, the segment's expected start and end
        { "dup13", -1e-12, 1 + 1e-12, 0, 1 },
        { "dup13", -1e-10, 1 + 1e-10, 0, 1 },
        { "cluster8", -1e-12, 1 + 1e-12, 0, 1 },
        { "cluster8", -1e-10, 1 + 1e-10, 0, 1 },
        { "cluster8", 1e-12, 1 - 1e-12, 1e-12, 1 - 1e-12 },
    };

    [Theory]
    [MemberData(nameof(Bounds))]
    public void CurveSegmentClampsAndKeepsItsBounds(string kind, double u1, double u2, double start, double end)
    {
        var knots = Knots(kind);
        var (poles, mults, flat) = Curve(knots);
        var c3 = new BSplineCurve3D(poles, knots, mults, 3);
        var c2 = new BSplineCurve2D(poles.Select(p => new Point2D(p.X, p.Z)).ToArray(), knots, mults, 3);
        c3.Segment(u1, u2, 1e-9);
        c2.Segment(u1, u2, 1e-9);
        Assert.Equal(start, c3.FirstParameter);
        Assert.Equal(end, c3.LastParameter);
        Assert.Equal(start, c2.FirstParameter);
        Assert.Equal(end, c2.LastParameter);
        foreach (double u in knots.Zip(knots.Skip(1), (a, b) => (a + b) / 2).Append(start).Append(end).Where(u => u >= start && u <= end))
        {
            var r = DeBoor(poles, flat, 3, u);
            Assert.True((c3.Evaluate(u) - r).Magnitude < 1e-12, $"3D at {u}");
            Assert.True((c2.Evaluate(u) - new Point2D(r.X, r.Z)).Magnitude < 1e-12, $"2D at {u}");
        }
    }

    [Theory]
    [MemberData(nameof(Bounds))]
    public void SurfaceSegmentClampsAndKeepsItsBounds(string kind, double u1, double u2, double start, double end)
    {
        var ku = Knots(kind);
        var (row, mu, fu) = Curve(ku);
        int nu = row.Length, nv = 8;
        double[] kv = [0, 0.2, 0.4, 0.6, 0.8, 1.0];
        int[] mv = [4, 1, 1, 1, 1, 4];
        var fv = kv.SelectMany((k, i) => Enumerable.Repeat(k, mv[i])).ToArray();
        var poles = new Point3D[nu * nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                poles[i * nv + j] = new Point3D(0.25 * i, 0.5 * j, 0.5 * Math.Sin(0.3 * i) * Math.Cos(0.7 * j));
        var surface = new BSplineSurface(new Grid<Point3D>(poles, nu, nv), ku, kv, mu, mv, 3, 3);
        Point3D Reference(double u, double v)
        {
            var q = new Point3D[nu];
            for (int i = 0; i < nu; i++)
                q[i] = DeBoor(Enumerable.Range(0, nv).Select(j => poles[i * nv + j]).ToArray(), fv, 3, v);
            return DeBoor(q, fu, 3, u);
        }

        foreach (bool check in new[] { false, true })
        {
            var piece = (BSplineSurface)surface.Copy();
            if (check)
                piece.CheckAndSegment(u1, u2, 0, 1, 1e-9, 1e-9);
            else
                piece.Segment(u1, u2, 0, 1, 1e-9, 1e-9);
            Assert.Equal(start, piece.UKnotSequence[0]);
            Assert.Equal(end, piece.UKnotSequence[^1]);
            foreach (double u in ku.Zip(ku.Skip(1), (a, b) => (a + b) / 2).Append(start).Append(end).Where(u => u >= start && u <= end))
                foreach (double v in new[] { 0, 0.37, 1 })
                    Assert.True((piece.Evaluate(u, v) - Reference(u, v)).Magnitude < 1e-12, $"check {check} at ({u}, {v})");
        }
    }

    [Fact]
    public void BoundsFartherOutsideThanTheToleranceAreStillRefused()
    {
        // ±1e-7 against a tolerance of 1e-9: a range the curve doesn't have, refused as OCCT (and base) refuse it
        var knots = Knots("dup13");
        var (poles, mults, _) = Curve(knots);
        var c3 = new BSplineCurve3D(poles, knots, mults, 3);
        Assert.ThrowsAny<Exception>(() => c3.Segment(-1e-7, 1 + 1e-7, 1e-9));
    }
}
