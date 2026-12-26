// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Corners of four edges and more (lane MEC). The truth is worked out here apart from the fillets: a convex solid with every edge
/// rounded by r is what a ball of radius r inside it covers, whose volume is V + S r + M r^2 + 4/3 pi r^3 of the solid with its faces moved in by
/// r (Steiner's formula: S its area, M half the sum of its edges' lengths by the angles its faces turn through at them); and a round alone is a
/// cylinder between its two planes, so that any point can be held against the rounds asked.
/// </summary>
public class FilletManyEdgeCornerTests
{
    private static readonly MassOptions Precise = new() { Tolerance = 1e-12 };

    // A double pyramid on n points round the z axis: its two tips have n edges, its other corners four. Uneven: every point moved a little
    private static Point3D[] Points(int n, bool uneven)
    {
        var random = new Random(n);
        double J(double most) => uneven ? most * (2 * random.NextDouble() - 1) : 0;
        return [.. Enumerable.Range(0, n).Select(i => (Angle: 2 * Math.PI * (i + J(0.12)) / n, Radius: 10 + J(1), Height: 0.0))
                     .Select(p => new Point3D(p.Radius * Math.Cos(p.Angle), p.Radius * Math.Sin(p.Angle), p.Height)),
                new(J(0.6), J(0.6), 9 + J(1)), new(J(0.6), J(0.6), -8 + J(1))];
    }

    // The faces' planes, out of the solid: normal and distance
    private static (Vector3D Normal, double Distance, Point3D[] Points)[] Planes(Point3D[] p)
    {
        int n = p.Length - 2;
        return [.. new[] { n, n + 1 }.SelectMany(tip => Enumerable.Range(0, n).Select(i =>
        {
            Point3D a = p[i], b = p[(i + 1) % n], c = p[tip];
            Vector3D normal = new Vector3D(a, b).Cross(new Vector3D(a, c));
            normal /= normal.Magnitude;
            double distance = normal.Dot(new Vector3D(Point3D.Origin, a));
            return distance < 0 ? (-1.0 * normal, -distance, new[] { b, a, c }) : (normal, distance, new[] { a, b, c });
        }))];
    }

    private static Shape Solid(Point3D[] p)
    {
        var sewing = new Sewing(1e-6);
        foreach (var plane in Planes(p))
        {
            var polygon = new MakePolygon();
            foreach (Point3D q in plane.Points)
            {
                polygon.Add(q);
            }
            polygon.Close();
            sewing.Add(new MakeFace(polygon.Wire()).Shape());
        }
        sewing.Perform();
        var solid = new MakeSolid(sewing.SewedShape().AllShells()[0]);
        Shape made = solid.Shape();
        Assert.True(made.IntegrateVolume(Precise).Value > 0);
        return made;
    }

    // Steiner's formula on the solid with its planes moved in by r, its corners found three planes at a time
    private static double AllRounded((Vector3D Normal, double Distance, Point3D[] Points)[] planes, double r)
    {
        var corners = new List<(Point3D At, HashSet<int> On)>();
        for (int a = 0; a < planes.Length; a++)
        {
            for (int b = a + 1; b < planes.Length; b++)
            {
                for (int c = b + 1; c < planes.Length; c++)
                {
                    Vector3D x = planes[b].Normal.Cross(planes[c].Normal), y = planes[c].Normal.Cross(planes[a].Normal), z = planes[a].Normal.Cross(planes[b].Normal);
                    double det = planes[a].Normal.Dot(x);
                    if (Math.Abs(det) < 1e-9)
                    {
                        continue;
                    }
                    Point3D at = Point3D.Origin + (1 / det) * ((planes[a].Distance - r) * x + (planes[b].Distance - r) * y + (planes[c].Distance - r) * z);
                    double Over(int i) => planes[i].Normal.Dot(new Vector3D(Point3D.Origin, at)) - planes[i].Distance + r;
                    if (Enumerable.Range(0, planes.Length).All(i => Over(i) < 1e-9) && !corners.Exists(k => k.At.DistanceTo(at) < 1e-7))
                    {
                        corners.Add((at, [.. Enumerable.Range(0, planes.Length).Where(i => Math.Abs(Over(i)) < 1e-7)]));
                    }
                }
            }
        }
        double volume = 0, area = 0, bend = 0;
        for (int f = 0; f < planes.Length; f++)
        {
            Vector3D u = new Vector3D(planes[f].Points[0], planes[f].Points[1]), v = planes[f].Normal.Cross(u);
            var own = corners.FindAll(c => c.On.Contains(f));
            Point3D middle = Point3D.Origin + (1.0 / own.Count) * own.Aggregate(new Vector3D(0, 0, 0), (s, c) => s + new Vector3D(Point3D.Origin, c.At));
            own = [.. own.OrderBy(c => Math.Atan2(new Vector3D(middle, c.At).Dot(v), new Vector3D(middle, c.At).Dot(u)))];
            double face = 0;
            for (int i = 0; i < own.Count; i++)
            {
                var (p, q) = (own[i], own[(i + 1) % own.Count]);
                face += new Vector3D(middle, p.At).Cross(new Vector3D(middle, q.At)).Magnitude / 2;
                int other = p.On.Intersect(q.On).Single(k => k != f);
                bend += p.At.DistanceTo(q.At) * Math.Acos(Math.Clamp(planes[f].Normal.Dot(planes[other].Normal), -1, 1)) / 4; // each edge met twice
            }
            area += face;
            volume += face * (planes[f].Distance - r) / 3;
        }
        return volume + area * r + bend * r * r + 4 * Math.PI * r * r * r / 3;
    }

    private static Shape Made(Result<ShapeWithHistory<Shape>> result, bool quiet = true)
    {
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Shape.Validate().IsValid);
        if (quiet)
        {
            Assert.DoesNotContain(result.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        }
        return result.Value.Shape;
    }

    [Theory]
    [InlineData(4, false)]
    [InlineData(4, true)]
    [InlineData(5, false)]
    [InlineData(5, true)]
    [InlineData(6, true)]
    [InlineData(7, true)]
    public void Every_edge_of_a_double_pyramid_rounded_is_what_a_ball_inside_covers(int n, bool uneven)
    {
        Point3D[] points = Points(n, uneven);
        Shape solid = Solid(points);
        foreach (double r in new[] { 0.05, 0.4, 1.2 })
        {
            Shape made = Made(solid.Fillet(solid.AllEdges(), r));
            Assert.Equal(AllRounded(Planes(points), r), made.IntegrateVolume(Precise).Value, 1e-6);
            Assert.All(made.AllFaces(), static f => Assert.Contains(new FaceSurfaceAdaptor(f).GetType(), new[] { SurfaceKind.Plane, SurfaceKind.Cylinder, SurfaceKind.Sphere }));
        }
    }

    [Fact]
    public void The_same_corners_as_a_pocket_are_the_mirror_of_them()
    {
        Point3D[] points = Points(5, true);
        Shape solid = Solid(points), box = new MakeBox(new Point3D(-20, -20, -20), 40, 40, 40).Shape();
        Shape hollow = Kerf.Booleans.BooleanOperations.Cut([box], [solid]).Value.Shape;
        Edge[] inside = [.. hollow.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.X) < 15))];
        Assert.Equal(15, inside.Length);
        Shape made = Made(hollow.Fillet(inside, 0.4));
        Assert.Equal(64000 - AllRounded(Planes(points), 0.4), made.IntegrateVolume(Precise).Value, 1e-6);
    }

    // The two rounds asked: how far a point is outside what both leave
    private static double Outside(Point3D p, (Vector3D Normal, double Distance, Point3D[] Points)[] planes, (Vector3D A, Vector3D B, Point3D On, double Radius)[] rounds)
    {
        double worst = planes.Max(f => f.Normal.Dot(new Vector3D(Point3D.Origin, p)) - f.Distance);
        foreach (var (a, b, on, radius) in rounds)
        {
            double ab = a.Dot(b);
            Vector3D from = new(on + -radius / (1 + ab) * (a + b), p);
            double x = (from.Dot(a) - ab * from.Dot(b)) / (1 - ab * ab), y = (from.Dot(b) - ab * from.Dot(a)) / (1 - ab * ab);
            if (x > 0 && y > 0)
            {
                worst = Math.Max(worst, (x * a + y * b).Magnitude - radius);
            }
        }
        return worst;
    }

    private static IEnumerable<Point3D> Nodes(Face face)
    {
        float[] xyz = face.Mesh(new MeshOptions { LinearDeflection = 0.01 }).Value.NodePositions.ToArray();
        return Enumerable.Range(0, xyz.Length / 3).Select(i => new Point3D(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
    }

    [Theory]
    [InlineData(4, 0, 1, 1.0)] // beside each other
    [InlineData(4, 0, 2, 1.0)] // apart
    [InlineData(5, 0, 1, 1.0)]
    [InlineData(5, 0, 2, 1.0)]
    [InlineData(5, 0, 2, 1.7)] // radii that differ
    [InlineData(6, 0, 1, 1.7)]
    [InlineData(6, 0, 3, 1.0)]
    public void Two_rounds_at_a_tip_meet_in_the_miter(int n, int first, int second, double ratio)
    {
        Point3D[] points = Points(n, true);
        var planes = Planes(points);
        Shape solid = Solid(points);
        Edge At(int i) => solid.AllEdges().Single(e => e.AllVertices() is [var v, var w] && new[] { points[i], points[n] }.All(p => v.Point.DistanceTo(p) < 1e-5 || w.Point.DistanceTo(p) < 1e-5));
        Edge one = At(first), two = At(second);
        const double r = 0.5;
        ShapeWithHistory<Shape> made = solid.Fillet([new EdgeFillet(one, r), new EdgeFillet(two, ratio * r)]).Value;
        Shape shape = Made(solid.Fillet([new EdgeFillet(one, r), new EdgeFillet(two, ratio * r)]));
        (Vector3D, Vector3D, Point3D, double) Round(int i, double radius)
        {
            var beside = planes.Where(f => f.Points.Contains(points[i]) && f.Points.Contains(points[n])).ToArray();
            return (beside[0].Normal, beside[1].Normal, points[i], radius);
        }
        var rounds = new[] { Round(first, r), Round(second, ratio * r) };
        foreach (Face face in shape.AllFaces())
        {
            foreach (Point3D p in Nodes(face))
            {
                Assert.InRange(Outside(p, planes, rounds), -1e-5, 1e-5);
            }
        }

        // The other way round, mirrored, turned and scaled: the same
        double volume = shape.IntegrateVolume(Precise).Value;
        foreach ((double scale, Func<Point3D, Point3D> move) in new (double, Func<Point3D, Point3D>)[]
        {
            (1, static p => new(-p.X, p.Y, p.Z)),
            (1, static p => new(30 + (2 * p.X - p.Y + 2 * p.Z) / 3, (2 * p.X + 2 * p.Y - p.Z) / 3 - 20, 10 + (2 * p.Y + 2 * p.Z - p.X) / 3)),
            (0.1, static p => new(0.1 * p.X, 0.1 * p.Y, 0.1 * p.Z)),
            (25, static p => new(25 * p.X, 25 * p.Y, 25 * p.Z)),
        })
        {
            Point3D[] moved = [.. points.Select(move)];
            Shape other = Solid(moved);
            Edge Same(int i) => other.AllEdges().Single(e => new[] { moved[i], moved[n] }.All(p => e.AllVertices().Any(v => v.Point.DistanceTo(p) < 1e-5 * scale)));
            Shape there = Made(other.Fillet([new EdgeFillet(Same(first), scale * r), new EdgeFillet(Same(second), scale * ratio * r)]));
            Assert.Equal(volume, there.IntegrateVolume(Precise).Value / Math.Pow(scale, 3), 1e-7 * volume);
            Assert.Equal(shape.AllFaces().Length, there.AllFaces().Length);
        }
        Assert.Equal(volume, Made(solid.Fillet([new EdgeFillet(two, ratio * r), new EdgeFillet(one, r)])).IntegrateVolume(Precise).Value, 1e-7 * volume);

        // Each edge made a face of its own, and is gone; the faces beside it are changed, and one across the solid isn't
        Assert.Single(made.History.Generated(one));
        Assert.Single(made.History.Generated(two));
        Assert.True(made.History.IsRemoved(one) && made.History.IsRemoved(two));
        Assert.All(made.History.Generated(one).Concat(made.History.Generated(two)), g => Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(g)));
        foreach (Face face in solid.AllFaces())
        {
            bool cut = face.AllEdges().Any(e => e.IsSame(one) || e.IsSame(two));
            Face now = made.History.Modified(face) is { Count: > 0 } changed ? (Face)Assert.Single(changed) : face;
            Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(now));
            Assert.True(!cut || !now.IsSame(face));
        }
    }

    [Fact]
    public void A_corner_with_three_of_its_four_edges_rounded_is_built_and_warned_of()
    {
        Point3D[] points = Points(4, false);
        Shape solid = Solid(points);
        Edge[] edges = [.. solid.AllEdges().Where(e => e.AllVertices().Any(v => v.Point.Z > 5)).Take(3)];
        Result<ShapeWithHistory<Shape>> made = solid.Fillet(edges, 0.5);
        Made(made, quiet: false);
        Diagnostic warned = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.False(warned.IsError);
        Assert.Contains("(0, 0, 9)", warned.Message, StringComparison.Ordinal);
        Assert.Contains("where 4 edges meet and 3 of them are rounded", warned.Message, StringComparison.Ordinal);
        Assert.True(warned.TryGetValue("off", out double off) && off is > 0.005 and < 0.5);
        Assert.True(warned.TryGetValue("radius", out double radius) && radius == 0.5);
        Assert.Equal(4, warned.Shapes.Length);
    }

    [Fact]
    public void A_loop_through_corners_of_four_edges_is_mitred_at_each()
    {
        // The five edges round the middle: each corner has two of them and two up and down
        Point3D[] points = Points(5, true);
        var planes = Planes(points);
        Shape solid = Solid(points);
        Edge[] ring = [.. solid.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1))];
        Assert.Equal(5, ring.Length);
        const double r = 0.6;
        Shape made = Made(solid.Fillet(ring, r));
        var rounds = Enumerable.Range(0, 5).Select(i =>
        {
            var beside = planes.Where(f => f.Points.Contains(points[i]) && f.Points.Contains(points[(i + 1) % 5])).ToArray();
            return (beside[0].Normal, beside[1].Normal, points[i], r);
        }).ToArray();
        foreach (Face face in made.AllFaces())
        {
            foreach (Point3D p in Nodes(face))
            {
                Assert.InRange(Outside(p, planes, rounds), -1e-5, 1e-5);
            }
        }
        Assert.Equal(5, made.AllFaces().Count(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Cylinder));
    }
}
