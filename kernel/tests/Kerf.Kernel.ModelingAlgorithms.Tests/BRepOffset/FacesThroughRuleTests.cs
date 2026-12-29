// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Booleans;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// The rule for faces moved past what is beside them (decision 88309), on ordinary parts: what the picked faces don't reach stays, at either end of the
/// layer they go through and within a hair of it; a smooth edge is no corner; and what could go as well as stay is refused. Volumes by hand.
/// </summary>
public class FacesThroughRuleTests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Pin(double radius, double low, double high) => Solid.Cylinder(radius, high - low, new Frame3D(new Point3D(0, 0, low), Direction3D.UnitZ)).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    private static Face[] AtZ(Shape s, double z) => [.. s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-6))];

    private static Face[] AtX(Shape s, double x) => [.. s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-6))];

    // A tray 40 by 30, from z = -10 to 10, its pocket 34 by 24 down to z = -7, with a round post of radius 3 on the pocket's floor
    private static Shape Tray(double top) => One(Box(-20, -15, -10, 20, 15, 10).Cut(Box(-17, -12, -7, 17, 12, 20)).Value.Shape.Fuse(Pin(3, -8, top)).Value.Shape);

    // The tray with its rim at a height and the post as it was
    private static double TrayVolume(double rim, double top) => 1200 * (rim + 10) - 816 * Math.Max(0, rim + 7) + Math.PI * 9 * (top + 7);

    // The rim moved down to just above, to, and just below the post's top (the far end of the layer at the top of what stands in it), to just above the
    // pocket's floor (the far end at the post's foot), and from just above and just below a post's top (the near end): the post isn't picked and isn't
    // reached, so it stays whole. A ten-millionth either side of an end is the end
    [Theory]
    [InlineData(6, -6)]
    [InlineData(6, -3.999)]
    [InlineData(6, -4)]
    [InlineData(6, -4.001)]
    [InlineData(6, -3.9999999)]
    [InlineData(6, -4.0000001)]
    [InlineData(6, -16.999)]
    [InlineData(6, -16.9999999)]
    [InlineData(9.999, -1)]
    [InlineData(10.001, -1)]
    [InlineData(12, -17)]
    public void A_post_in_a_tray_stays_wherever_the_rim_stops(double top, double by)
    {
        Shape part = Tray(top);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(TrayVolume(10 + by, top), Volume(made.Value.Shape), 0.001);
    }

    // The rim moved down to the pocket's floor and past it: the pocket goes, and the post in it could go with it as well as stand on the new top. Neither
    // is given without a word: refused, as before
    [Theory]
    [InlineData(-17)]
    [InlineData(-17.001)]
    [InlineData(-18)]
    public void A_post_in_a_tray_is_not_taken_with_the_pocket(double by)
    {
        Shape part = Tray(6);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsFailure, made.IsSuccess ? $"{Volume(made.Value.Shape)}" : "");
    }

    // The post's foot blended into the floor at radius 1: the skin runs on smoothly from the floor up the post, and the post still stays. The blend is
    // a ring of the corner's spandrel, (1 - pi/4) in area with its middle 0.2234 out from the post
    [Theory]
    [InlineData(-6)]
    [InlineData(-15.5)]
    [InlineData(-16.5)]
    public void A_post_with_a_blended_foot_stays(double by)
    {
        Shape tray = Tray(6);
        Edge[] foot = [.. tray.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z + 7) < 1e-6 && Math.Abs(v.Point.X) < 3.1 && Math.Abs(v.Point.Y) < 3.1))];
        Shape part = tray.Fillet(foot, 1).Value.Shape;
        double blend = 2 * Math.PI * (3 + (10 - 3 * Math.PI) / (3 * (4 - Math.PI))) * (1 - Math.PI / 4);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(TrayVolume(10 + by, 6) + blend, Volume(made.Value.Shape), 0.001);
    }

    // A slot 6 wide and 3 deep along a wall, the corners of its floor rounded at radius 1. The wall's two lands moved in: short of the rounds, the slot
    // is 1 shallower; into the rounds, the wall cuts through them where it comes; past the floor, the slot is gone, closed in as it was by the
    // faces beside the lands
    [Theory]
    [InlineData(-1)]
    [InlineData(-2.5)]
    [InlineData(-3.5)]
    [InlineData(-5)]
    public void A_wall_moved_in_past_a_slot_with_rounded_floor_corners(double by)
    {
        Shape slotted = One(Box(-20, -15, -10, 20, 15, 10).Cut(Box(17, -20, -3, 30, 20, 3)).Value.Shape);
        Edge[] corners = [.. slotted.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.X - 17) < 1e-6) && Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) < 1e-6)];
        Shape part = slotted.Fillet(corners, 1).Value.Shape;
        // the slot's section from its floor to the wall: 6 wide, less what the two rounds fill up to there
        double wall = 20 + by, deep = Math.Max(0, wall - 17), s = Math.Min(deep, 1);
        double filled = s - (Math.PI / 4 - ((1 - s) * Math.Sqrt(1 - (1 - s) * (1 - s)) + Math.Asin(1 - s)) / 2);
        double expected = 600 * (wall + 20) - 30 * (6 * deep - 2 * filled);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtX(part, 20), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 0.001);
    }
}
