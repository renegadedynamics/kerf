// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Modeling.Tests.Issues;

using BooleanKind = Kerf.Booleans.BooleanKind;

/// <summary>
/// Booleans of several solids on a side, none lost with nothing said (decision 87406): a ball of 7.5 that only touches a plate, a rod
/// through the ball, and a small ball half in the plate, added in every order. In 6 of the 24 one or two of them were gone.
/// </summary>
public class SeveralSolidsBooleanTests
{
    private static Part[] Parts() =>
    [
        (Part)(Placement.Translation(0, 0, 37) * new Box(120, 90, 6)),
        (Part)(Placement.Translation(4.5, 3, 26.5) * new Sphere(7.5)),
        (Part)(Placement.Translation(-14, 6, 17) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(4, 100)),
        (Part)(Placement.Translation(-15.5, -15.5, 30.5) * new Sphere(4)),
    ];

    // The plate, the ball and the rod less what they share, and the small ball less its cap of 0.5 in the plate
    private const double Plate = 64800, Ball = 1767.14587, Rod = 5026.54825, Shared = 31.01989, Small = 265.07188;

    [Fact]
    public void Solids_that_touch_are_kept_in_whatever_order_they_are_added()
    {
        Part[] parts = Parts();
        foreach (int[] order in from a in Enumerable.Range(0, 4) from b in Enumerable.Range(0, 4) from c in Enumerable.Range(0, 4)
                                where a != b && a != c && b != c select new[] { a, b, c, 6 - a - b - c })
        {
            Part sum = parts[order[0]];
            foreach (int i in order.Skip(1))
                sum = sum.Add(parts[i]).Value;
            Assert.Equal(Plate + Ball + Rod - Shared + Small, sum.Volume, 0.001);
            Assert.True(sum.IsValid);
        }
    }

    /// <summary>The check itself says a union, a cut or a common of several solids lost one, which no volume shows.</summary>
    [Fact]
    public void The_check_sees_a_solid_lost_from_several()
    {
        Part[] parts = Parts();
        Shape body = parts[2].Add(parts[1]).Value.Shape, plate = parts[0].Shape, small = parts[3].Shape;
        Shape plateAndSmall = parts[0].Add(parts[3]).Value.Shape;
        Assert.Contains("lost part of an input", BooleanVolumes.Check(BooleanKind.Fuse, [plate, body], [small], plateAndSmall)?.Message);
        Shape block = ((Part)(Placement.Translation(0, 0, 25) * new Box(200, 200, 200))).Shape;
        Assert.Contains("lost part of an input", BooleanVolumes.Check(BooleanKind.Intersect, [plate, body], [block], plate)?.Message);
        Shape apart = ((Part)(Placement.Translation(0, 0, 90) * new Box(1, 1, 1))).Shape;
        Assert.Contains("lost part of an input", BooleanVolumes.Check(BooleanKind.Cut, [plate, body], [apart, small], plate)?.Message);
        Assert.Null(BooleanVolumes.Check(BooleanKind.Intersect, [plate, body], [block], new Part([plate, body]).Shape));
    }

    /// <summary>A cone inside two joined rods, added to a plate with them at once, isn't kept as a solid of its own.</summary>
    [Fact]
    public void A_solid_inside_the_others_isn_t_kept_beside_them()
    {
        Part plate = (Part)(Placement.Translation(0, 0, 20.5) * new Box(60, 50, 6)), cone = (Part)(Placement.Translation(11, 3, 5.5) * new Cone(6, 3, 8));
        Part one = Bar(11, 3, 5, 7), other = Bar(11, 3, 11, 6.5);
        Assert.Equal(40189.29393, plate.Add([cone, one, other]).Value.Volume, 0.001);
    }

    /// <summary>A ball sticking out of a rod, cut from a block with the rod and a bar at once, is cut.</summary>
    [Fact]
    public void Each_tool_of_several_is_cut()
    {
        Part block = (Part)(Placement.Translation(0, 0, 12.75) * new Box(60, 50, 25.5)), ball = (Part)(Placement.Translation(-15, 0, 8) * new Sphere(2.5));
        Part post = (Part)(Placement.Translation(14, 6, 17) * new Box(5, 40, 5));
        Assert.Equal(67535.70767, block.Subtract([ball, Bar(14, 6, 8, 6.5), post]).Value.Volume, 0.001);
    }

    private static Part Bar(double x, double y, double z, double radius) =>
        (Part)(Placement.Translation(x, y, z) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(radius, 100));
}
