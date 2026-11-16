// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A face offset past a centre it curves about turns inside out, and OCCT built a solid from it that every check called valid
/// (decisions 32601 and 32604; Swarf's request 11): thickening refuses it, and an offset or wall that keeps such a face fails.
/// </summary>
public class OffsetLimitTests
{
    private static Face Round(Solid solid) => solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);

    private static Face Top(Solid solid) => solid.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    [Fact]
    public void A_cylinders_face_thickened_inwards_past_its_axis_is_refused_with_the_most_that_fits()
    {
        Face round = Round(Solid.Cylinder(5, 10).Value.Shape);
        // OCCT's own: 6 inwards made the tube of 4 inwards, valid and wrong
        Assert.Equal(Math.PI * (25 - 1) * 10, round.Thicken(-4).Value.Shape.IntegrateVolume(), 1e-6);
        Assert.Equal(Math.PI * (25 - 0.001 * 0.001) * 10, round.Thicken(-4.999).Value.Shape.IntegrateVolume(), 1e-6);
        foreach (double past in new[] { -5, -5.001, -6, -10, -11 })
        {
            var thick = round.Thicken(past);
            Assert.False(thick.IsSuccess);
            Assert.Equal(OffsetOperations.TooLarge, thick.Error!.Code);
            Assert.Contains("the most that fits is less than 5,", thick.Error.Message, StringComparison.Ordinal);
            Assert.True(thick.Error.Shapes.Single().IsSame(round));
        }
        // Outwards it curves away from its axis
        Assert.Equal(Math.PI * (36 - 25) * 10, round.Thicken(1).Value.Shape.IntegrateVolume(), 1e-6);
    }

    [Fact]
    public void Unchecked_thickening_is_left_to_OCCT()
    {
        Face round = Round(Solid.Cylinder(5, 10).Value.Shape);
        // As Kerf.Modeling asks, with no checks: OCCT's tube of 4 inwards
        var options = new OffsetOptions { Tolerance = 1e-5, Intersection = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
        Assert.Equal(Math.PI * (25 - 1) * 10, round.Thicken(-6, options with { CheckResult = false }).Value.Shape.IntegrateVolume(), 1e-6);
        Assert.Equal(OffsetOperations.TooLarge, round.Thicken(-6, options).Error!.Code);
    }

    [Fact]
    public void A_hollow_cylinder_whose_wall_passes_its_axis_fails_carrying_what_was_made()
    {
        Solid cylinder = Solid.Cylinder(5, 10).Value.Shape;
        Assert.True(cylinder.Hollow([Top(cylinder)], -4.9).IsSuccess);
        foreach (double past in new[] { -6, -9 })
        {
            var hollow = cylinder.Hollow([Top(cylinder)], past);
            Assert.False(hollow.IsSuccess);
            Assert.Equal(OffsetOperations.TooLarge, hollow.Error!.Code);
            Assert.StartsWith("The hollow solid is wrong: the cylindrical face of radius 5 was moved", hollow.Error.Message, StringComparison.Ordinal);
            Assert.True(hollow.TryGetInvalid(out _));
        }
    }
}
