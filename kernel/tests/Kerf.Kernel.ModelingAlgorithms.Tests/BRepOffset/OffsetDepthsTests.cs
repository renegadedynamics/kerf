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
}
