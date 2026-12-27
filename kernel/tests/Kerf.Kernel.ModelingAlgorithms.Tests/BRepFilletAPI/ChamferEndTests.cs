// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A chamfer stops at its picked edge's end (the owner's ruling; decision 87801): where the edge ends at a wall standing on one of
/// its faces, at that wall's plane. Each volume is the chamfer's own prism, cut by the planes at its two ends.
/// </summary>
public class ChamferEndTests
{
    private static readonly BooleanOptions Merged = new() { Simplify = true };

    private static Shape Along(Vector3D way, params Point3D[] outline) =>
        Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(way).Value.Shape;

    // Outlines in yz drawn out along x, and in xz along y
    private static Shape AlongX(double from, double to, params (double Y, double Z)[] outline) =>
        Along(new Vector3D(to - from, 0, 0), [.. outline.Select(p => new Point3D(from, p.Y, p.Z))]);

    private static Shape AlongY(double from, double to, params (double X, double Z)[] outline) =>
        Along(new Vector3D(0, to - from, 0), [.. outline.Select(p => new Point3D(p.X, from, p.Z))]);

    private static Shape Fused(Shape one, Shape other) => BooleanOperations.Fuse([one], [other], Merged).Value.Shape;

    private static Shape Less(Shape one, params Shape[] others) => BooleanOperations.Cut([one], others, Merged).Value.Shape;

    private static Shape Shared(Shape one, Shape other) => BooleanOperations.Intersect([one], [other], Merged).Value.Shape;

    private static Edge EdgeAt(Shape shape, Point3D a, Point3D b) => shape.AllEdges().Single(e =>
        e.AllVertices() is { Length: 2 } ends && ((ends[0].Point.DistanceTo(a) < 1e-6 && ends[1].Point.DistanceTo(b) < 1e-6)
                                                  || (ends[0].Point.DistanceTo(b) < 1e-6 && ends[1].Point.DistanceTo(a) < 1e-6)));

    // A block 10 high to x = 10, its top running on from there to x = 15 at a slope, its front (y = 0 at z = 10) leaning; and an
    // upright on the level part, its front and the side the sloping edge ends at leaning too. In a pocket, all of it is a hollow
    private static Shape Stepped(bool pocket, double slope, double front, double uprightFront, double side)
    {
        Shape block = Shared(AlongX(0, 15, (-10 * front, 0), (15, 0), (15, 20), (10 * front, 20)),
                             AlongY(-30, 30, (0, 0), (15, 0), (15, 10 + 5 * slope), (10, 10), (0, 10)));
        Shape upright = Shared(AlongX(-1, 25, (0, 10), (15, 10), (15, 20), (10 * uprightFront, 20)),
                               AlongY(-30, 30, (0, 10), (10, 10), (10 + 10 * side, 20), (0, 20)));
        Shape body = Fused(block, upright);
        Shape around = Solid.Box(new Point3D(-5, -10, -5), new Point3D(15, 20, 30)).Value.Shape;
        return pocket ? Less(around, body) : body;
    }

    // The prism with this section between two planes: its area times the length of the line through its centroid
    private static double Prism(Point3D start, Point3D end, Vector3D topOut, Vector3D frontOut, double onTop, double onFront, Vector3D atStart, Vector3D atEnd)
    {
        Vector3D along = new Vector3D(start, end).Normalized();
        Vector3D top = along.Cross(topOut).Normalized(), down = along.Cross(frontOut).Normalized();
        top = (top.Dot(frontOut) > 0 ? top.Reversed() : top).Multiplied(onTop);
        down = (down.Dot(topOut) > 0 ? down.Reversed() : down).Multiplied(onFront);
        Vector3D centroid = top.Added(down).Multiplied(1 / 3.0);
        double from = -centroid.Dot(atStart) / along.Dot(atStart), to = start.DistanceTo(end) - (centroid.Dot(atEnd) / along.Dot(atEnd));
        return top.Cross(down).Magnitude / 2 * (to - from);
    }

    private static double Changed(Shape shape, Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
        return made.Value.Shape.IntegrateVolume().Value - shape.IntegrateVolume().Value;
    }

    public static TheoryData<bool, double, double, double, double> Walls
    {
        get
        {
            var data = new TheoryData<bool, double, double, double, double>();
            foreach (bool pocket in new[] { false, true })
            {
                foreach (double slope in new[] { -1, -0.3, 0.3 })
                {
                    foreach ((double front, double uprightFront, double side) in new[]
                             {
                                 (0.0, 0.0, 0.0), (0, 0, 0.3), (0, 0, -0.3), (0.3, 0.3, 0.3), (-0.3, 0, 0.3), (0, 0.3, 0), // the upright's side alone is a wall
                                 (0, -0.3, 0.3), (0.3, 0, -0.3), (0.3, -0.3, 0), (0.3, -0.3, -0.3), (0.3, -0.3, 0.3),      // its overhanging front is too
                             })
                    {
                        data.Add(pocket, slope, front, uprightFront, side);
                    }
                }
            }
            return data;
        }
    }

    [Theory]
    [MemberData(nameof(Walls))]
    public void A_chamfer_stops_at_the_wall_its_edge_ends_at(bool pocket, double slope, double front, double uprightFront, double side)
    {
        Shape body = Stepped(pocket, slope, front, uprightFront, side);
        Point3D at = new(10, 0, 10), end = new(15, 5 * slope * front, 10 + 5 * slope);
        Vector3D top = new Vector3D(-slope, 0, 1).Normalized(), out_ = new Vector3D(0, -1, front).Normalized();
        Edge edge = EdgeAt(body, at, end);
        Face onTop = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(15, 15, 10 + 5 * slope)) < 1e-6));
        double corner = Math.PI - Math.Acos(top.Dot(out_)), angle = Math.PI * 35 / 180;
        foreach ((EdgeChamfer spec, double d1, double d2) in new[]
                 {
                     (EdgeChamfer.Symmetric(edge, 1), 1.0, 1.0),
                     (EdgeChamfer.Distances(edge, 1, 1.6, onTop), 1, 1.6),
                     (EdgeChamfer.Distances(edge, 1.6, 1, onTop), 1.6, 1),
                     (EdgeChamfer.DistanceAngle(edge, 1, Angle.FromRadians(angle), onTop), 1, Math.Sin(angle) / Math.Sin(corner + angle)),
                 })
        {
            // Between two walls, the one met nearest the edge's end: here the upright's overhanging front, once, else its side
            Vector3D wall = slope == -1 && uprightFront < 0 && side < 0 && d2 > d1 ? new Vector3D(0, -1, uprightFront) : new Vector3D(1, 0, -side);
            double expected = Prism(at, end, top, out_, d1, d2, wall, new Vector3D(1, 0, 0));
            Assert.Equal(pocket ? expected : -expected, Changed(body, body.Chamfer([spec])), 1e-6);
        }
    }

    [Fact]
    public void A_wall_that_leans_back_a_little_under_the_upright_doesnt_take_the_end_from_the_floor()
    {
        // The upright's own corner edge, down to a floor falling away by 0.05 in x and a slab front leaning back 0.12: the chamfer goes to
        // the floor. Ended by the front's plane it would stop 0.6 / 0.12 = 5 short of it on the side face
        Shape slab = Shared(AlongX(-15, 15, (-1.2, 0), (15, 0), (15, 20), (1.2, 20)), AlongY(-30, 30, (-15, 0), (15, 0), (15, 10), (-10, 10), (-15, 9.75)));
        Shape body = Fused(slab, Solid.Box(new Point3D(-10, 0, 10), new Point3D(10, 15, 20)).Value.Shape);
        Point3D at = new(-10, 0, 10), end = new(-10, 0, 20);
        double expected = -Prism(at, end, new(-1, 0, 0), new(0, -1, 0), 0.6, 0.6, new Vector3D(-0.05, 0, 1), new Vector3D(0, 0, 1));
        Assert.Equal(expected, Changed(body, body.Chamfer([EdgeAt(body, at, end)], 0.6)), 1e-6);
    }

    [Fact]
    public void Mirrored_and_turned_the_chamfer_stops_at_the_same_wall()
    {
        Shape body = Stepped(false, -0.3, 0, 0, 0.3);
        double expected = -Prism(new(10, 0, 10), new(15, 0, 8.5), new(0.3, 0, 1), new(0, -1, 0), 1, 1, new(1, 0, -0.3), new(1, 0, 0));
        var turned = new Transform3D().WithRotation(new Axis3D(new Point3D(3, -7, 11), new Direction3D(1, 2, 3)), 0.7);
        foreach (Transform3D way in new[] { new Transform3D().WithMirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))), turned })
        {
            Shape placed = new Transform(body, way, true).Shape();
            Edge edge = EdgeAt(placed, new Point3D(10, 0, 10).Transformed(way), new Point3D(15, 0, 8.5).Transformed(way));
            Assert.Equal(expected, Changed(placed, placed.Chamfer([edge], 1)), 1e-6);
        }
    }

    [Fact]
    public void The_slab_with_an_upright_across_its_sloping_corners()
    {
        // Issue rig S7: a slab leaning in y, its corners cut at 45 degrees, and an upright whose sides stand where the cuts begin. The
        // chamfers of the slab's cut edges ran on into the upright, 0.418645 too much
        Shape slab = Less(AlongX(-14, 14, (-12.9, 9), (12.9, 9), (17.9, 29), (-7.9, 29)),
                          AlongY(-50, 50, (14, 25), (10, 29), (20, 40), (20, 25)), AlongY(-50, 50, (-14, 25), (-10, 29), (-20, 40), (-20, 25)));
        Shape body = Fused(slab, Solid.Box(new Point3D(-10, -7.9, 29), new Point3D(10, 17.9, 65)).Value.Shape);
        foreach ((double y, Vector3D out_) in new[] { (17.9, new Vector3D(0, 20, -5)), (-7.9, new Vector3D(0, -20, 5)) })
        {
            foreach (int side in new[] { 1, -1 })
            {
                Point3D at = new(10 * side, y, 29), end = new(14 * side, y - 1, 25);
                double expected = -Prism(at, end, new Vector3D(side, 0, 1).Normalized(), out_.Normalized(), 1, 1, new Vector3D(1, 0, 0), new Vector3D(1, 0, 0));
                Assert.Equal(expected, Changed(body, body.Chamfer([EdgeAt(body, at, end)], 1)), 1e-6);
            }
        }
    }

    [Fact]
    public void What_the_chamfer_was_made_of_is_in_its_history()
    {
        Shape body = Stepped(false, -0.3, 0, 0, 0.3);
        Edge edge = EdgeAt(body, new(10, 0, 10), new(15, 0, 8.5));
        ShapeWithHistory<Shape> made = body.Chamfer([edge], 1).Value;
        Face chamfer = ShapeCasts.Face(Assert.Single(made.History.Generated(edge)));
        Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(chamfer));
        Assert.Equal(body.AllFaces().Length + 1, made.Shape.AllFaces().Length);

        // No face is lost: each is in the result, or what it became is
        Assert.All(body.AllFaces(), f => Assert.True(made.Shape.AllFaces().Any(g => g.IsSame(f)) || made.History.Modified(f).Count == 1));
        Assert.Empty(body.Chamfer([edge], 1).Diagnostics.Where(static d => d.Code != ModelingToleranceApplied));
    }

    private static readonly DiagnosticCode ModelingToleranceApplied = new("modeling.tolerance-applied");
}
