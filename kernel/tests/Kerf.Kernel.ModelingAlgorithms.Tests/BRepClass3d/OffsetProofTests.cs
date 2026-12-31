// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 198103: a line's crossings with a face on the offset of a B-spline surface (<see cref="OffsetProof"/>). Judged without the
/// kernel's intersectors: the offset is where a point's distance from the surface, by a search of its own, is the offset.
/// </summary>
public class OffsetProofTests
{
    // Hills and hollows over 10 x 10, each point's height above the plane from its poles; rational where asked
    private static BSplineSurface Hills(bool rational)
    {
        var random = new Random(98103);
        var poles = new Point3D[49];
        double[] weights = new double[49];
        for (int i = 0; i < 7; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                poles[(7 * i) + j] = new Point3D(i * 10 / 6.0, j * 10 / 6.0, 1.6 * (random.NextDouble() - 0.5));
                weights[(7 * i) + j] = rational ? 1 + (0.4 * random.NextDouble()) : 1;
            }
        }

        double[] knots = [0, 1, 2, 3, 4];
        int[] times = [4, 1, 1, 1, 4];
        return new BSplineSurface(new Grid<Point3D>(poles, 7, 7), knots, knots, times, times, 3, 3, weights: rational ? new Grid<double>(weights, 7, 7) : default);
    }

    // How far the point is above the surface: from the nearest of a grid, then Newton's method on the two slopes
    private static double Above(BSplineSurface s, (Point3D P, double U, double V)[] grid, in Point3D q)
    {
        double least = double.MaxValue, u = 0, v = 0;
        foreach ((Point3D p, double a, double b) in grid)
        {
            double d = p.DistanceSquaredTo(q);
            if (d < least)
            {
                (least, u, v) = (d, a, b);
            }
        }

        for (int i = 0; i < 30; i++)
        {
            s.D2(u, v, out Point3D p, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
            var off = new Vector3D(q, p);
            double f = off.Dot(su), g = off.Dot(sv), a = su.Dot(su) + off.Dot(suu), b = su.Dot(sv) + off.Dot(suv), c = sv.Dot(sv) + off.Dot(svv), det = (a * c) - (b * b);
            (u, v) = (Math.Clamp(u - (((c * f) - (b * g)) / det), 0, 4), Math.Clamp(v - (((a * g) - (b * f)) / det), 0, 4));
        }

        s.D1(u, v, out Point3D at, out Vector3D tu, out Vector3D tv);
        return new Vector3D(at, q).Dot(tu.Cross(tv).Normalized());
    }

    [Theory]
    [InlineData(false, 0.3)]
    [InlineData(false, -0.4)]
    [InlineData(true, 0.3)]
    [InlineData(true, -0.4)]
    public void Random_lines_cross_where_the_distance_from_the_surface_is_the_offset(bool rational, double offset)
    {
        BSplineSurface hills = Hills(rational);
        var surface = new OffsetSurface(hills, offset);
        Placement placement = Placement.At(new Point3D(3, -2, 7));
        Shape moved = ((Shape)Face.FromSurface(surface).Value).Moved(placement);
        OffsetProof proof = Assert.IsType<OffsetProof>(OffsetProof.Of(moved.AllFaces().Single()));
        const int n = 81;
        var grid = new (Point3D, double, double)[n * n];
        for (int i = 0; i < n * n; i++)
        {
            (double u, double v) = (i / n * 4.0 / (n - 1), i % n * 4.0 / (n - 1));
            grid[i] = (hills.Value(u, v), u, v);
        }

        var random = new Random(3);
        int settled = 0, crossings = 0, several = 0;
        const int lines = 200;
        for (int i = 0; i < lines; i++)
        {
            // through the middle, half of them nearly along the hills, over a stretch that stays above the surface's own range
            var from = new Point3D(3.5 + (3 * random.NextDouble()), 3.5 + (3 * random.NextDouble()), offset + (0.6 * (random.NextDouble() - 0.5)));
            var direction = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, (random.NextDouble() - 0.5) * (i % 2 == 0 ? 0.1 : 2));
            var found = new List<RayProof.Crossing>();
            int allowance = 6000;
            if (proof.Crossings(new Line3D(from.Transformed(placement.Transform), direction), -2.5, 2.5, found, ref allowance) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            settled++;
            crossings += found.Count;
            several += found.Count > 1 ? 1 : 0;
            found.Sort((a, b) => a.W.CompareTo(b.W));
            Point3D At(double w) => from.Translated(new Vector3D(direction) * w);
            Assert.All(found, c => Assert.True(surface.Value(c.U, c.V).DistanceTo(At(c.W)) < 1e-9, $"line {i} at {c.W}: off the surface"));
            double[] ends = [-2.5, .. found.Select(c => c.W), 2.5];
            for (int k = 0; k + 1 < ends.Length; k++)
            {
                double low = ends[k], high = ends[k + 1];
                bool? above = null;
                for (int q = 1; q < 40; q++)
                {
                    double w = low + ((high - low) * q / 40);
                    if (w - low < 1e-4 || high - w < 1e-4)
                    {
                        continue;
                    }

                    bool here = Above(hills, grid, At(w)) > offset;
                    Assert.True((above ??= here) == here, $"line {i}: a crossing missed between {low} and {high}");
                    // the face's outward side is the surface's own, so a line that leaves goes above it
                    Assert.True(k == 0 || found[k - 1].Leaving == here, $"line {i}: the crossing at {low} goes the other way");
                }
            }
        }

        Assert.True(settled >= lines - (lines / 20), $"only {settled} of {lines} lines settled");
        Assert.True(crossings > lines / 2 && several > 3, $"{crossings} crossings, {several} lines with more than one");
    }
}
