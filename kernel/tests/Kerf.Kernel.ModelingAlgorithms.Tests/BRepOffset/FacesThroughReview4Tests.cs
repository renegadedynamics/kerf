// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Booleans;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>Review 4 of the moves and drafts that go past what is beside them (decision 88308): what it found at f90565554.</summary>
public class FacesThroughReview4Tests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Pin(double radius, double low, double high) => Solid.Cylinder(radius, high - low, new Frame3D(new Point3D(0, 0, low), Direction3D.UnitZ)).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    // A block whose x side is at 16 + lean * z, from z = -9 to 9 and y = -14 to 14
    private static Shape Leaning(double lean) => Face.FromWire(Wire.Polygon(
        [new(-16, -14, -9), new(16 - 9 * lean, -14, -9), new(16 + 9 * lean, -14, 9), new(-16, -14, 9)], closed: true).Value).Value.Extrude(new Vector3D(0, 28, 0)).Value.Shape;

    private static Face[] Top(Shape s, double z) => [.. s.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-6))];

    // A tray or a cup with a post on its floor, its rim lowered past the post's top. The post isn't touched: it stays as high as it was. Right on the base,
    // and at 24742f95e; refused since the judge takes the post's end for something left standing in the layer
    [Theory]
    [InlineData("tray, round post", 6, -6)]
    [InlineData("tray, round post", 9, -3)]
    [InlineData("tray, square post", 6, -6)]
    [InlineData("cup, hub", 5, -7)]
    public void A_post_on_a_trays_floor_stays_when_the_rim_goes_down_past_its_top(string what, double top, double by)
    {
        bool cup = what.StartsWith("cup", StringComparison.Ordinal), square = what.Contains("square", StringComparison.Ordinal);
        Shape outside = cup ? Pin(16, -10, 10) : Box(-20, -15, -10, 20, 15, 10), inside = cup ? Pin(13, -7, 20) : Box(-17, -12, -7, 17, 12, 20);
        Shape part = One(outside.Cut(inside).Value.Shape.Fuse(square ? Box(-3, -3, -8, 3, 3, top) : Pin(3, -8, top)).Value.Shape);
        double around = cup ? Math.PI * 256 : 1200, hollow = cup ? Math.PI * 169 : 816, post = square ? 36 : Math.PI * 9;

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 10), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(around * (20 + by) - hollow * (17 + by) + post * (top + 7), Volume(made.Value.Shape), 0.01);
    }

    // A block whose side leans, with a post that stands across its top edge and comes out of the leaning side further down. The top goes down past there: what
    // is left in front of the post (3 wide, 4 high, 9.6 of volume) stands on the new top, valid and with no warning
    [Theory]
    [InlineData(-0.4, 11, 13, -5.5)]
    [InlineData(-0.4, 10.5, 12.8, -5.5)]
    public void A_top_moved_down_leaves_no_fin_in_front_of_a_post(double lean, double from, double to, double by)
    {
        Shape part = One(Leaning(lean).Fuse(Box(from, -7, -7, to, -4, 12)).Value.Shape);
        double now = 9 + by, body = 28 * (32 * (now + 9) + lean / 2 * (now * now - 81));

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 9), by);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - (body + (to - from) * 3 * (12 - now))) < 0.01, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {body + (to - from) * 3 * (12 - now)}");
    }

    // The same the other way: the side leans out, and the top goes up past where the post is inside it. What is in front of the post was left empty
    [Fact]
    public void A_top_moved_up_leaves_no_pit_in_front_of_a_post()
    {
        Shape part = One(Leaning(0.3).Fuse(Box(16, -2, 5, 19, 1, 15)).Value.Shape);
        // the block to z = 13, the post above that, and what of it is outside the block, from z = 5 to 10
        const double expected = 28 * (32 * 22 + 0.15 * (169 - 81)) + 3 * 3 * 2 + 3 * 3.75;

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 9), 4);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - expected) < 0.01, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {expected}");
    }

    // A wall drafted outwards beside a notch in the top edge and a boss across it: the notch was given a lid, 0.22% of the volume, valid and with no warning
    [Fact]
    public void A_wall_drafted_out_puts_no_lid_on_a_notch_beside_a_boss()
    {
        double lean = -Math.Tan(5.89 * Math.PI / 180);
        double Old(double z) => 16 - 0.27 * z;
        double Now(double z) => Old(-9) + lean * (z + 9);
        Shape part = One(Leaning(-0.27).Cut(Box(14.28, 1.84, 3.41, 45, 8.22, 9.04)).Value.Shape.Fuse(Box(4.67, -4.49, 6.56, 17.56, 1.59, 11.92)).Value.Shape);
        Face[] wall = [.. part.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - Old(v.Point.Z)) < 1e-6))];
        double expected = 2.92 * 12.89 * 6.08;
        const int steps = 1000000;
        for (int i = 0; i < steps; i++)
        {
            double z = -9 + 18 * (i + 0.5) / steps, x = Now(z);
            expected += ((x + 16) * 28 - (z > 3.41 ? 6.38 * Math.Max(0, x - 14.28) : 0) + (z > 6.56 ? 6.08 * Math.Max(0, 17.56 - x) : 0)) * 18 / steps;
        }

        Result<ShapeWithHistory<Shape>> made = part.Draft(wall, Direction3D.UnitZ, Angle.FromDegrees(5.89), new Plane3D(new Point3D(0, 0, -9), Direction3D.UnitZ));

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - expected) < 0.05, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {expected}");
    }
}
