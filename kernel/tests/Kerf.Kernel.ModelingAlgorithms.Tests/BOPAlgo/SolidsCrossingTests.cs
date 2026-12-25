// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A union of several is refused where two solids of its result go through each other (decision 84804): what overlap is found,
/// and that solids whose boxes meet but which are apart cost nothing to speak of. And a partition that lost an edge is made
/// again with a fuzzy value before it is refused (decision 84802).
/// </summary>
public class SolidsCrossingTests
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    private static Shape Box(double x, double y, double z, double a, double b, double c) =>
        Primitives.Box(new Point3D(x, y, z), new Point3D(x + a, y + b, z + c)).Value.Shape;

    private static Shape Rod(Point3D from, Vector3D along, double radius, double length) =>
        Primitives.Cylinder(radius, length, new Frame3D(from, new Direction3D(along))).Value.Shape;

    // The check of the union of a, one and two, as if one was joined to a and two left out of it, whole
    private static Diagnostic? LeftOut(Shape a, Shape one, Shape two)
    {
        Shape joined = BooleanOperations.Fuse([a], [one], Unchecked).Value.Shape;
        Shape made = Compound.Create([.. joined.AllSolids().Select(static s => s.AsShape()), two]).AsShape();
        return BooleanVolumes.Check(BooleanKind.Fuse, [a], [one, two], made);
    }

    public static TheoryData<string, double> Through => new()
    {
        { "rod", 0.05 }, { "rod", 0.2 }, { "rod", 1 }, { "rod", 1.4 },
        { "slab", 0.2 }, { "slab", 2 },
        { "plate", 3 }, { "plate", 10 },
    };

    [Theory]
    [MemberData(nameof(Through))]
    public void A_tool_left_whole_through_the_object_is_found(string kind, double thickness)
    {
        Shape cube = Box(0, 0, 0, 100, 100, 100), pin = Box(80, 80, 90, 10, 10, 30);
        Diagnostic? wrong = kind switch
        {
            // A rod of this radius across the tube, 3 thick, of a ring
            "rod" => LeftOut(Primitives.Torus(40, 1.5).Value.Shape, Rod(new(-40, 0, -20), new(0, 0, 1), 1, 40), Rod(new(30, -15.7, -15.9), new(0.5, 0.8, 0.8), thickness, 40)),
            // Sunk this deep into the cube's top
            "slab" => LeftOut(cube, pin, Box(-10, -10, 100 - thickness, 80, 80, 40)),
            // This thick, tilted, right through the cube
            _ => LeftOut(cube, pin, Primitives.Box(300, 300, thickness, new Frame3D(new Point3D(-100, -100, 50), new Direction3D(0.3, 0.2, 1), Direction3D.UnitX)).Value.Shape),
        };
        Assert.NotNull(wrong);
        Assert.Contains("go through each other", wrong.Message, StringComparison.Ordinal);
    }

    // A hundred slanting rods, all apart, nearly every two with boxes that meet: told apart without a point classified
    [Fact]
    public void Solids_apart_whose_boxes_meet_are_told_apart_without_points()
    {
        Shape[] rods = [.. Enumerable.Range(0, 100).Select(static i => Rod(new(i % 10 * 10, i / 10 * 10, 2), new(1, 1, 1), 1.5, 80))];
        Shape made = Compound.Create(rods).AsShape();
        int before = BooleanVolumes.s_pointsAsked;
        Assert.Null(BooleanVolumes.Check(BooleanKind.Fuse, [rods[0]], rods[1..], made));
        Assert.InRange(BooleanVolumes.s_pointsAsked - before, 0, 200);
    }

    // Rings linked as a chain, which no box tells apart: the lines find nothing inside two
    [Fact]
    public void Linked_rings_are_a_sound_union()
    {
        Shape[] rings = [.. Enumerable.Range(0, 8).Select(static i => Primitives.Torus(8, 1, new Frame3D(new Point3D(11 * i, 0, 0), i % 2 == 0 ? Direction3D.UnitY : Direction3D.UnitZ)).Value.Shape)];
        Shape made = BooleanOperations.Fuse([rings[0]], rings[1..]).Value.Shape;
        Assert.Equal(8, made.AllSolids().Count());
        Assert.Equal(8 * 2 * Math.PI * Math.PI * 8, made.IntegrateVolume().Value, 1e-3);
    }

    // A rod as thick as the ring's tube, through it: the first attempt loses an edge, and the second, with a fuzzy value, is
    // right. In both, 1.8305, is a count of 40 million points
    [Fact]
    public void A_partition_that_lost_an_edge_is_made_again()
    {
        const double turn = 1.0758618, radius = 0.7;
        Shape ring = Primitives.Torus(3, radius).Value.Shape, rod = Rod(new(3 * Math.Cos(turn), 3 * Math.Sin(turn), -9), new(0, 0, 1), radius, 18);
        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, BooleanOperations.Partition([ring, rod], Unchecked).Error?.Code);

        Result<ShapeWithHistory<Shape>> made = BooleanOperations.Partition([ring, rod]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, static d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
        Assert.Equal(4, made.Value.Shape.AllSolids().Count());
        Assert.Equal((2 * Math.PI * Math.PI * 3 * radius * radius) + (Math.PI * radius * radius * 18) - 1.8305, made.Value.Shape.IntegrateVolume().Value, 2e-3);
    }
}
