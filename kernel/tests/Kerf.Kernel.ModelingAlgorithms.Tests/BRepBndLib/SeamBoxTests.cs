// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// K-40: a box holds what it bounds. A face on a periodic B-spline across its seam was bounded by a grid of samples (its
/// range lies past the surface's stored period), which a rational or uneven surface bulges past between samples.
/// </summary>
public class SeamBoxTests(ITestOutputHelper output)
{
    // The reviewer's probe: periodic in U, 8 spans of degree 3, each knot of multiplicity 2, rational (weights 0.3 to 4) and
    // non-uniform; degree 1 in V, its poles round Z at radii 2 to 13, at z = 0 and 1
    private static BSplineSurface Probe(int seed)
    {
        const int degree = 3, multiplicity = 2, spans = 8;
        int count = spans * multiplicity;
        var rng = new Random(seed);
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = 0.3 + 3.7 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = w;
        }
        return new BSplineSurface(new Grid<Point3D>(points, count, 2), Knots(rng, uniform: false), [0, 1], [.. Enumerable.Repeat(multiplicity, spans + 1)],
                                  [2, 2], degree, 1, uPeriodic: true, weights: new Grid<double>(weights, count, 2));
    }

    // A face from u = −0.5 to 0.5, kept as [7.5, 8.5]: its box was a grid of samples, 0.015 short of the face in y
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_rational_periodic_face_across_its_seam_is_held_by_its_box(int seed)
    {
        BSplineSurface surface = Probe(seed);
        Face face = Face.FromSurface(surface, (new Interval(-0.5, 0.5), new Interval(0, 1))).Value;
        var (u, v) = face.UVBounds;
        BoundingBox points = FacePoints(surface, u, v, 2000, 2);
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = face.BoundingBox(optimal);
            output.WriteLine($"uv {u} {v}, optimal {optimal}: box {box.Min} .. {box.Max}; points {points.Min} .. {points.Max}");
            Assert.True(Short(box, points, 0) <= 0, $"box {box.Min} .. {box.Max} misses points {points.Min} .. {points.Max}");
        }
    }

    // 8 spans over [0, 8], even or of random lengths
    private static double[] Knots(Random rng, bool uniform)
    {
        var lengths = Enumerable.Range(0, 8).Select(_ => uniform ? 1 : 0.3 + rng.NextDouble()).ToArray();
        double total = lengths.Sum();
        var knots = new double[9];
        for (int k = 1; k <= 8; k++)
        {
            knots[k] = knots[k - 1] + 8 * lengths[k - 1] / total;
        }
        knots[8] = 8;
        return knots;
    }

    private static BoundingBox FacePoints(Surface surface, Interval u, Interval v, int nu, int nv)
    {
        var points = new Point3D[(nu + 1) * (nv + 1)];
        for (int i = 0; i <= nu; i++)
        {
            for (int j = 0; j <= nv; j++)
            {
                points[i * (nv + 1) + j] = surface.Evaluate(u.Min + (u.Max - u.Min) * i / nu, v.Min + (v.Max - v.Min) * j / nv);
            }
        }
        return BoundingBox.Of(points);
    }

    // How far the points reach past the box, less the slack; 0 or less where it holds them
    private static double Short(BoundingBox box, BoundingBox points, double slack)
        => new[]
        {
            box.Min.X - points.Min.X, box.Min.Y - points.Min.Y, box.Min.Z - points.Min.Z,
            points.Max.X - box.Max.X, points.Max.Y - box.Max.Y, points.Max.Z - box.Max.Z,
        }.Max() - slack;
}
