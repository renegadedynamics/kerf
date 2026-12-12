// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>The tests that set the classifiers' index thresholds, which every classifier reads: one at a time.</summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class IndexThresholds
{
    public const string Name = "Classifier index thresholds";
}

/// <summary>
/// The point-on-face classifier of a face no shell holds on faces of many edges (decision 89901): the edges, vertices and
/// 2D polygons near a point are found in trees of their boxes, and the 2D classifier is made once and asked with each
/// tolerance. Its answers are those of a visit of every edge and of a classifier made for the tolerance, and its work
/// doesn't grow with the holes.
/// </summary>
[Collection(IndexThresholds.Name)]
public class LooseFacesManyEdgesTests
{
    // A k × k plate with a round hole of radius 0.3 in each unit square
    private static Face Plate(int k)
    {
        var outer = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(k, 0, 0), new Point3D(k, k, 0), new Point3D(0, k, 0)], closed: true).Value;
        var holes = new List<Wire>();
        for (int i = 0; i < k; i++)
        {
            for (int j = 0; j < k; j++)
            {
                holes.Add(ShapeFactory.FromEdges([ShapeFactory.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(i + 0.5, j + 0.5, 0), new Direction3D(0, 0, -1), Direction3D.UnitX), 0.3)).Value]).Value);
            }
        }

        return ShapeFactory.FromWires(outer, holes, checkResult: false).Value;
    }

    // A cylinder's side with 24 radial holes, one across the seam and one whose rim comes 0.01 radians from it
    private static Face HoledCylinder()
    {
        Shape part = Solid.Cylinder(5, 20).Value.Shape;
        for (int k = 0; k < 4; k++)
        {
            for (int a = 0; a < 6; a++)
            {
                double angle = (a * Math.PI / 3) + (k == 1 ? (0.4 / 5) + 0.01 : 0);
                var frame = new Frame3D(new Point3D(0, 0, 2 + (k * 5)), new Direction3D(Math.Cos(angle), Math.Sin(angle), 0), new Direction3D(0, 0, 1));
                part = part.Cut(Solid.Cylinder(0.4, 15, frame).Value.Shape).Value.Shape;
            }
        }

        return part.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s.Kind == SurfaceKind.Cylinder && f.IntegrateArea().Value > 100);
    }

    // Points between the holes, in them, by their rims (in and out by fractions and multiples of the tolerance, on the
    // plane and off it) and by the outer edges
    private static List<Point3D> PlatePoints(int k, double tol)
    {
        var rnd = new Random(11);
        var points = new List<Point3D>();
        for (int n = 0; n < 150; n++)
        {
            int i = rnd.Next(k), j = rnd.Next(k);
            double z = (rnd.NextDouble() - 0.5) * 4 * tol;
            points.Add(new Point3D(i + (0.1 * rnd.NextDouble()), j + rnd.NextDouble(), z));
            points.Add(new Point3D(i + 0.5 + (0.2 * rnd.NextDouble()), j + 0.5, z));
            double angle = rnd.NextDouble() * 2 * Math.PI;
            foreach (double off in new[] { -2, -0.97, -0.5, 0, 0.5, 0.97, 2, 10 })
            {
                double r = 0.3 + (off * tol);
                points.Add(new Point3D(i + 0.5 + (r * Math.Cos(angle)), j + 0.5 + (r * Math.Sin(angle)), z));
            }
            points.Add(new Point3D(rnd.NextDouble() * k, (rnd.NextDouble() - 0.5) * 4 * tol, z));
            points.Add(new Point3D(k + ((rnd.NextDouble() - 0.5) * 4 * tol), rnd.NextDouble() * k, z));
        }

        return points;
    }

    // Each point's answer, every tolerance in turn, the index thresholds set to the given value while the face's probe is
    // made and asked
    private static List<bool?> Answers(Face face, List<(Point3D Point, double Tolerance)> asked, int indexFrom)
    {
        int loose = LooseFaces.IndexFrom, planar = FaceClassifier2D.IndexFrom;
        try
        {
            LooseFaces.IndexFrom = FaceClassifier2D.IndexFrom = indexFrom;
            return [.. asked.Select(a => LooseFaces.IsOn(face, a.Point, a.Tolerance))];
        }
        finally
        {
            (LooseFaces.IndexFrom, FaceClassifier2D.IndexFrom) = (loose, planar);
        }
    }

    [Fact]
    public void A_perforated_plate_s_points_get_the_answers_a_visit_of_every_edge_gives()
    {
        // Two plates the same, so each makes its own probe: one with every edge visited, one indexed
        var asked = new List<(Point3D, double)>();
        foreach (double tol in new[] { 1e-7, 1.035e-6, 3e-7, 1e-4 })
        {
            asked.AddRange(PlatePoints(20, tol).Select(p => (p, tol)));
        }

        List<bool?> visited = Answers(Plate(20), asked, int.MaxValue);
        List<bool?> indexed = Answers(Plate(20), asked, 0);
        Assert.Equal(visited, indexed);
        // And they are right where it is clear: between the holes on, at a hole's center off, a rim within the tolerance on
        Face plate = Plate(20);
        Assert.True(LooseFaces.IsOn(plate, new Point3D(3.05, 7.5, 5e-7), 1e-6));
        Assert.False(LooseFaces.IsOn(plate, new Point3D(3.5, 7.5, 0), 1e-6));
        Assert.True(LooseFaces.IsOn(plate, new Point3D(3.5 + 0.3 + 5e-7, 7.5, 0), 1e-6));
        Assert.False(LooseFaces.IsOn(plate, new Point3D(3.5 + 0.3 - 2e-6, 7.5, 0), 1e-6));
        Assert.False(LooseFaces.IsOn(plate, new Point3D(3.05, 7.5, 2e-6), 1e-6));
    }

    [Fact]
    public void A_holed_cylinder_s_points_by_its_seam_and_holes_get_the_answers_a_visit_of_every_edge_gives()
    {
        Face side = HoledCylinder();
        var surface = new FaceSurfaceAdaptor(side);
        BrepTools.UVBounds(side, out double u1, out double u2, out double v1, out double v2);
        var rnd = new Random(5);
        var asked = new List<(Point3D, double)>();
        foreach (double tol in new[] { 1e-7, 1e-5, 1e-3 })
        {
            for (int n = 0; n < 400; n++)
            {
                // Near the seam half the time
                double u = n % 2 == 0 ? u1 + ((u2 - u1) * rnd.NextDouble()) : (rnd.NextDouble() - 0.5) * 1e-5;
                double v = v1 + ((v2 - v1) * rnd.NextDouble());
                surface.D1(u, v, out Point3D at, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                normal /= normal.Magnitude;
                asked.Add((at.Translated(normal * ((rnd.NextDouble() - 0.5) * 4 * tol)), tol));
            }
        }

        // The holes' rims, in and out
        for (var edges = new Explorer(side, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }

            for (int n = 0; n < 6; n++)
            {
                Point3D at = curve.Value(first + ((last - first) * (n + 0.3) / 6));
                foreach (double off in new[] { -3e-7, -5e-8, 5e-8, 3e-7, 2e-5 })
                {
                    asked.Add((new Point3D(at.X * (1 + (off / 5)), at.Y * (1 + (off / 5)), at.Z + off), 1e-7));
                }
            }
        }

        Assert.Equal(Answers(side, asked, int.MaxValue), Answers(HoledCylinder(), asked, 0));
    }

    [Fact]
    public void The_2D_classifier_asked_with_a_tolerance_answers_as_one_made_with_it()
    {
        foreach (Face face in new[] { Plate(12), HoledCylinder() })
        {
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            var rnd = new Random(3);
            var once = new FaceClassifier2D(face, 1e-9);
            foreach (double tol in new[] { 1e-9, 1e-7, 1.035e-6, 1e-4 })
            {
                var made = new FaceClassifier2D(face, tol);
                var points = Enumerable.Range(0, 600)
                    .Select(_ => new Point2D(u1 + ((u2 - u1) * ((1.2 * rnd.NextDouble()) - 0.1)), v1 + ((v2 - v1) * ((1.2 * rnd.NextDouble()) - 0.1)))).ToList();
                // One that visits every polygon: its index is made (none) by its first query, under the threshold
                var everyPolygon = new FaceClassifier2D(face, tol);
                int planar = FaceClassifier2D.IndexFrom;
                List<Containment> visited;
                try
                {
                    FaceClassifier2D.IndexFrom = int.MaxValue;
                    visited = [.. points.Select(p => everyPolygon.Perform(p))];
                }
                finally
                {
                    FaceClassifier2D.IndexFrom = planar;
                }

                for (int n = 0; n < points.Count; n++)
                {
                    Assert.Equal(visited[n], made.Perform(points[n]));
                    Assert.Equal(visited[n], once.PerformWith(points[n], tol, out _, out _));
                }
            }
        }
    }

    [Fact]
    public void The_work_of_a_point_inside_a_plate_of_many_holes_doesn_t_grow_with_the_holes()
    {
        long Work(Face plate, int k)
        {
            var rnd = new Random(2);
            var works = new List<long>();
            for (int n = 0; n < 60; n++)
            {
                var p = new Point3D(rnd.Next(k) + 0.05, rnd.Next(k) + 0.05 + (0.9 * rnd.NextDouble()), 3e-7);
                Assert.True(LooseFaces.IsOn(plate, p, n % 2 == 0 ? 1.035e-6 : 7e-7 + (n * 1e-9), out long work));
                works.Add(work);
            }
            works.Sort();
            return works[works.Count / 2];
        }

        long few = Work(Plate(5), 5), many = Work(Plate(70), 70);
        // A visit of every edge, vertex and polygon is 3 × 4,904 at 4,900 holes; the trees find a few, in log n nodes
        Assert.True(many < 400, $"{many} at 4,900 holes ({few} at 25)");
    }

    [Fact]
    public void A_plate_shared_across_threads_gives_each_point_its_answer()
    {
        Face plate = Plate(30);
        var asked = new List<(Point3D Point, double Tolerance)>();
        foreach (double tol in new[] { 1e-7, 1.035e-6, 5e-7 })
        {
            asked.AddRange(PlatePoints(30, tol).Take(400).Select(p => (p, tol)));
        }

        Face other = Plate(30);
        bool?[] serial = [.. asked.Select(a => LooseFaces.IsOn(other, a.Point, a.Tolerance))];
        var parallel = new bool?[asked.Count];
        Parallel.For(0, asked.Count, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => parallel[i] = LooseFaces.IsOn(plate, asked[i].Point, asked[i].Tolerance));
        Assert.Equal(serial, parallel);
    }
}
