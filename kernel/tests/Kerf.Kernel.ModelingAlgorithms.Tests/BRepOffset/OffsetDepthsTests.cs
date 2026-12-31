// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>Walls thin along their inner edges (decision 87904) and material a mitred offset lost (decision 87905).</summary>
public class OffsetDepthsTests
{
    private static Solid Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value;

    private static Solid One(Shape shape) => shape.AllSolids().Single();

    // A block 30 x 20 x 15 less a room, open at its top, its wall checked as one of 2 is
    private static Diagnostic? Wall(Shape room, JoinKind join)
    {
        Solid block = Box(0, 0, 0, 30, 20, 15);
        Face top = block.AsShape().AllFaces().Single(f => f.Bounds(optimal: true).Value.Minimum.Z > 15 - 1e-6);
        return OffsetVolumes.CheckFaces(block, -2, join, One(block.AsShape().Cut(room).Value.Shape), [top], "The wall");
    }

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_wall_thin_in_a_strip_beside_an_inner_edge_is_refused(JoinKind join)
    {
        Shape room = Box(2, 2, 2, 28, 18, 20);
        Assert.Null(Wall(room, join));
        // The same room, a strip 0.3 wide along the foot of one side let 0.8 into the wall
        Shape strip = Box(1.2, 5, 2, 3, 15, 2.3);
        Diagnostic? found = Wall(room.Fuse(strip).Value.Shape, join);
        Assert.NotNull(found);
        // At the strip's end, or the middle of an edge there
        Assert.Matches(@"its wall is 1\.[26] thick at \(1\.[26], ", found.Message);
    }

    // A block with a boss, moved in by 2 with mitred joins: what is left of the boss was not looked for where an edge is concave
    [Fact]
    public void A_boss_a_mitred_offset_lost_is_missed()
    {
        Solid part = One(Box(0, 0, 0, 40, 40, 20).AsShape().Fuse(Box(12, 12, 19, 28, 28, 40)).Value.Shape);
        Shape block = Box(2, 2, 2, 38, 38, 18), right = One(block.Fuse(Box(14, 14, 17, 26, 26, 38)).Value.Shape);
        Assert.Null(OffsetVolumes.CheckFaces(part, -2, JoinKind.Intersection, right, [], "The offset"));
        Diagnostic? found = OffsetVolumes.CheckFaces(part, -2, JoinKind.Intersection, block, [], "The offset");
        Assert.NotNull(found);
        Assert.Contains("lacks material", found.Message, StringComparison.Ordinal);
    }

    // A tray whose floor is two slopes that meet in a valley, one of them opened. The wall of the other, outwards with mitred joins, runs on from the
    // valley up to the opened slope's surface, however far: 28.65 for a wall of 1 at 1 degree (decision 96151). The volumes are worked out from the slopes
    [Theory]
    [InlineData(0.5)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(2.8)]
    [InlineData(2.9)]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(8)]
    [InlineData(10)]
    [InlineData(15)]
    [InlineData(20)]
    [InlineData(30)]
    [InlineData(40)]
    public void The_wall_of_a_shallow_valley_runs_on_to_the_opened_slope(double degrees)
    {
        foreach (double t in new[] { 0.02, 0.5, 1, 2 })
        {
            Valley(degrees, t, turned: false);
            Valley(degrees, t, turned: true);
        }
    }

    private static void Valley(double degrees, double t, bool turned)
    {
        double slope = Math.Tan(degrees * Math.PI / 180), top = 35 + slope * 41, up = t / Math.Cos(degrees * Math.PI / 180), end = up / (2 * slope);
        Point3D[] floor = [new(-41, -22.75, 20 + slope * 41), new(0, -22.75, 20), new(41, -22.75, 20 + slope * 41), new(41, -22.75, top + 5), new(-41, -22.75, top + 5)];
        Shape room = Face.FromWire(Wire.Polygon(floor, closed: true).Value).Value.Extrude(new Vector3D(0, 45.5, 0)).Value.Shape;
        Placement place = turned ? new Placement(new Transform3D().WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 0, 0)), Math.PI)) : default;
        Solid tray = One(Box(-52.5, -34.25, 0, 52.5, 34.25, top).AsShape().Cut(room).Value.Shape.Moved(place));
        double before = tray.AsShape().IntegrateVolume().Value;
        Face opened = tray.AsShape().AllFaces().Single(f => new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(f, false).GetType() == SurfaceKind.Plane
                                                 && OffsetWalls.Normal(f, f.AllVertices()[0].Point) is { } n && Math.Abs(n.X) > 1e-3 && Math.Abs(n.Z) > 1e-3 && f.AllVertices().Average(static v => v.Point.X) > 0);
        var made = tray.AsShape().ThickSolid([opened], t, new OffsetOptions { IntersectAllFaces = true, Join = JoinKind.Intersection });
        if (end > 41 - t)
        {
            // The wall runs on past the whole of the opening, which leaves nothing open
            Assert.False(made.IsSuccess);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        // Above the wall as far as it runs, above the opened slope from there, and above the wall on the other side
        double half = 41 - t, above = (top + t - 20 - up) * half - slope * half * half / 2 + (top + t - 20 - up) * end + slope * end * end / 2
                                      + (top + t - 20) * (half - end) - slope * (half * half - end * end) / 2;
        Assert.Equal((105 + 2 * t) * (68.5 + 2 * t) * (top + 2 * t) - before - 2 * (22.75 - t) * above, made.Value.Shape.IntegrateVolume().Value, 1e-6);
    }
}
