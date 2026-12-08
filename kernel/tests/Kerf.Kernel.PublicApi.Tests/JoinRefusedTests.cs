// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The tangent join is refused by every offset that takes a join (decision 2789; the owner's ruling of 24 November 2026 on
/// decision 1960): OCCT names it but never built it, so in 2D it gave mitres or nothing, and in 3D neither join step ran.
/// </summary>
public class JoinRefusedTests
{
    private static readonly OffsetOptions Tangent3D = new() { Join = JoinKind.Tangent };
    private static readonly Offset2DOptions Tangent2D = new() { Join = JoinKind.Tangent };

    private static void Refused(Diagnostic? error)
    {
        Assert.NotNull(error);
        Assert.Equal(OffsetDiagnostics.JoinRefused, error.Code);
        Assert.Contains("JoinKind.Arc", error.Message, StringComparison.Ordinal);
        Assert.Contains("JoinKind.Intersection", error.Message, StringComparison.Ordinal);
    }

    private static Face Top(Solid box) => box.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    [Fact]
    public void Every_3D_offset_refuses_the_tangent_join()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Refused(box.Offset(1, Tangent3D).Error);
        Refused(box.Offset(-1, Tangent3D).Error);
        Refused(box.ThickSolid([Top(box)], -1, Tangent3D).Error);
        Refused(box.ThickSolid([], 1, Tangent3D).Error);
        Refused(box.Hollow([Top(box)], -1, Tangent3D).Error);
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Refused(square.Thicken(2, Tangent3D).Error);
    }

    [Fact]
    public void Every_2D_offset_refuses_the_tangent_join()
    {
        // Outwards from a triangle, where the tangent join gave nothing, and inwards, where it gave mitres
        Wire triangle = Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(0, 10, 0)], closed: true).Value;
        Refused(triangle.Offset2D(1, Tangent2D).Error);
        Refused(triangle.Offset2D(-1, Tangent2D).Error);
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Refused(square.Offset2D(1, Tangent2D).Error);
        Wire line = Wire.Polygon([new(0, 0, 0), new(10, 0, 0)], closed: false).Value;
        Refused(line.Offset2D(1, square, Tangent2D).Error);
    }

    [Fact]
    public void A_join_that_isnt_a_value_of_the_enumeration_is_misuse()
    {
        // Not a choice a caller could have made (the API review's first principle): an argument exception, not a result
        Solid box = Solid.Box(1, 1, 1).Value;
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.Offset(0.1, new OffsetOptions { Join = (JoinKind)7 }));
        Wire triangle = Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(0, 10, 0)], closed: true).Value;
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => triangle.Offset2D(1, new Offset2DOptions { Join = (JoinKind)7 }));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => OffsetVolumes.Check(box, 1, (JoinKind)7, box, "The offset"));
    }

    [Fact]
    public void The_checks_refuse_the_tangent_join()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Shape grown = box.Offset(1, new OffsetOptions { Join = JoinKind.Intersection }).Value.Shape;
        Assert.Null(OffsetVolumes.Check(box, 1, JoinKind.Intersection, grown, "The offset"));
        Refused(OffsetVolumes.Check(box, 1, JoinKind.Tangent, grown, "The offset"));
        Refused(OffsetVolumes.CheckFaces(box, 1, JoinKind.Tangent, grown, [], "The offset"));
    }

    [Fact]
    public void Arc_and_intersection_joins_still_offset()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Assert.True(box.Offset(1).IsSuccess);
        Assert.True(box.Offset(1, new OffsetOptions { Join = JoinKind.Intersection }).IsSuccess);
        Wire triangle = Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(0, 10, 0)], closed: true).Value;
        Assert.True(triangle.Offset2D(1, new Offset2DOptions { Join = JoinKind.Intersection }).IsSuccess);
    }
}
