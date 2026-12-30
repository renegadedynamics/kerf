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

/// <summary>Review 5 of the moves and drafts that go past what is beside them (decision 88309): what it found at 225edaa32.</summary>
public class FacesThroughReview5Tests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Pin(double radius, double low, double high, double x = 0, double y = 0) => Solid.Cylinder(radius, high - low, new Frame3D(new Point3D(x, y, low), Direction3D.UnitZ)).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    private static Face[] Top(Shape s, double z) => [.. s.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-6))];

    // What stands between or on the walls, not picked, and the rim goes down past its top. It's cut off level with the rim (88309): that has to be said, in
    // words of its own and not by offset.unverified, which is about whether the solid was checked. The hub's bar was cut with nothing said at all
    [Theory]
    [InlineData("hub, bar across the bore", 5, -8)]
    [InlineData("tray, rib from wall to wall", 6, -6)]
    [InlineData("tray, short rib on one wall", 6, -6)]
    [InlineData("tray, screw boss on one wall", 6, -6)]
    [InlineData("channel, rib between the walls", 6, -6)]
    public void A_rib_cut_down_with_the_rim_is_said(string what, double top, double by)
    {
        Shape part = what[0] == 'h'
            ? Pin(30, -10, -4).Fuse(Pin(20, -6, 10).Cut(Pin(16, -20, 60)).Value.Shape).Value.Shape.Fuse(Box(-17, -1.5, -9, 17, 1.5, top)).Value.Shape
            : what[0] == 'c'
            ? Box(-20, -15, -10, 20, 15, 10).Cut(Box(-17, -20, -7, 17, 20, 60)).Value.Shape.Fuse(Box(-18, -1, -8, 18, 1, top)).Value.Shape
            : Box(-20, -15, -10, 20, 15, 10).Cut(Box(-17, -12, -7, 17, 12, 60)).Value.Shape.Fuse(
                what.Contains("boss", StringComparison.Ordinal) ? Pin(4, -8, top, 14) : Box(what.Contains("short", StringComparison.Ordinal) ? 12 : -18, -1, -8, 18, 1, top)).Value.Shape;
        part = One(part);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 10), by);

        Assert.True(made.IsFailure || made.Diagnostics.Any(d => d.Code.ToString() != "offset.unverified"),
            made.IsFailure ? "" : $"cut to {Volume(made.Value.Shape)}: {string.Join("; ", made.Diagnostics.Select(d => d.Message))}");
    }

    // An angle bracket with a gusset, and a hole through its upright that breaks the gusset's slope. The upright is made thicker, less than the gusset is
    // long: right on the base, refused since the judge doesn't take the hole's side, inside the gusset, for one that goes on
    [Theory(Skip = "Known loss (decision 88309): right on the base, refused by the judge, not mended in 0.14.0")]
    [InlineData(2, -3.2, 0.34)]
    [InlineData(2, -0.8, 0.34)]
    [InlineData(2, 0.8, 0.34)]
    [InlineData(3, -3.2, 1.3)]
    [InlineData(3, 0.8, 1.3)]
    public void An_upright_is_thickened_beside_a_gusset_that_a_hole_breaks(double radius, double y, double by)
    {
        Shape Bracket(double x) => One(Box(-20, -12, -10, 20, 12, -5).Fuse(Box(-20, -12, -10, x, 12, 12)).Value.Shape.Fuse(
            Face.FromWire(Wire.Polygon([new(-19.5, y, -9.5), new(-5 + 3.5 / 1.2, y, -9.5), new(-19.5, y, 11.4)], closed: true).Value).Value.Extrude(new Vector3D(0, 2.5, 0)).Value.Shape).Value.Shape.Cut(
            Solid.Cylinder(radius, 60, new Frame3D(new Point3D(-30, 0, 6), Direction3D.UnitX)).Value.Shape).Value.Shape);
        Shape part = Bracket(-14);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([.. part.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X + 14) < 1e-6))], by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Bracket(-14 + by)), Volume(made.Value.Shape), 0.001);
    }

    // A block whose wall leans in, and a round log that lies in its top edge and stands out past the wall. The wall is drafted out so that its plane passes the
    // log's end above the block's top, where there is no wall: right on the base, but the log was lengthened there (to 18.77), or the draft refused (to 18)
    [Theory]
    [InlineData(-0.37, 18.77, 9.5)]
    [InlineData(-0.37, 18.77, 10.5)]
    [InlineData(-0.37, 18, 10)]
    [InlineData(-0.3, 18.77, 9.5)]
    public void A_wall_drafted_out_leaves_a_round_logs_end_above_the_top(double lean, double end, double passes)
    {
        const double about = -2.5;
        double at = 16 + lean * about, now = (end - at) / (passes - about);
        Shape Part(double middle, double slope) => One(Face.FromWire(Wire.Polygon(
            [new(-16, -14, -9), new(middle - 9 * slope, -14, -9), new(middle + 9 * slope, -14, 9), new(-16, -14, 9)], closed: true).Value).Value.Extrude(new Vector3D(0, 28, 0)).Value.Shape.Fuse(
            Solid.Cylinder(2.17, end - 3, new Frame3D(new Point3D(3, -1.88, 9.5), Direction3D.UnitX)).Value.Shape).Value.Shape);
        Shape part = Part(16, lean);
        Face[] wall = [.. part.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - 16 - lean * v.Point.Z) < 1e-6))];

        Result<ShapeWithHistory<Shape>> made = part.Draft(wall, Direction3D.UnitZ, Angle.FromRadians(-Math.Atan(now)), new Plane3D(new Point3D(0, 0, about), Direction3D.UnitZ));

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(at - now * about, now)), Volume(made.Value.Shape), 0.001);
    }

    // A cone with a post across its rim, the top moved down to where the cone comes out in front of the post again: what is there above the new top goes. It
    // was left as a fin (0.047 of volume), as it is on the base, with nothing said
    [Theory]
    [InlineData(0.2, 15.5, 2)]
    [InlineData(0.2, 15.5, 3.5)]
    [InlineData(0.4, 15, 3.5)]
    public void A_cones_top_moved_down_leaves_no_fin_in_front_of_a_post(double slope, double front, double half)
    {
        Shape Part(double top) => One(Solid.Cone(16 + 9 * slope, 16 - slope * top, top + 9, new Frame3D(new Point3D(0, 0, -9), Direction3D.UnitZ)).Value.Shape.Fuse(Box(front - 4, -half, -8, front, half, 13)).Value.Shape);
        Shape part = Part(9);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 9), -7);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(2))) < 0.001, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Part(2))}");
    }

    private static Shape Leaning(double middle, double lean, double top) => Face.FromWire(Wire.Polygon(
        [new(-16, -14, -9), new(middle - 9 * lean, -14, -9), new(middle + top * lean, -14, top), new(-16, -14, top)], closed: true).Value).Value.Extrude(new Vector3D(0, 28, 0)).Value.Shape;

    // A block whose wall leans in, with a post that stands across its top edge, its outer face a hair past that edge. The top goes down: what the wall has in
    // front of the post was left standing as high as before, up to 0.3% of the volume, valid and with nothing said. The base refuses it. A post that is
    // 0.005 or more past the edge is refused as it should be
    [Theory]
    [InlineData(-0.1, 0.0005, -3)]
    [InlineData(-0.1, 0.002, -6.4)]
    [InlineData(-0.2, 0.0005, -6.4)]
    [InlineData(-0.2, 0.002, -3)]
    [InlineData(-0.2, 0.02, -3)]
    public void A_leaning_blocks_top_moved_down_leaves_no_fin_in_front_of_a_post(double lean, double past, double by)
    {
        double front = 16 + 9 * lean + past;
        Shape Part(double top) => One(Leaning(16, lean, top).Fuse(Box(front - 4.3, -4, -2.8, front, 4, 11.8)).Value.Shape);
        Shape part = Part(9);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 9), by);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(9 + by))) < 0.001, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Part(9 + by))}");
    }

    // A cone, and a round post across its rim, the top moved up past the post's end: right on the base, refused by the judge as part of a hollow left
    [Fact(Skip = "Known loss (decision 88309): right on the base, refused by the judge, not mended in 0.14.0")]
    public void A_cones_top_goes_up_past_a_round_posts_end()
    {
        Shape Part(double top) => One(Solid.Cone(15 + 9 * 0.41, 15 - 0.41 * top, top + 9, new Frame3D(new Point3D(0, 0, -9), Direction3D.UnitZ)).Value.Shape.Fuse(Pin(1.29, -3.97, 12.18, 10.44, 5.09)).Value.Shape);
        Shape part = Part(9);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 9), 6.057);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(15.057)), Volume(made.Value.Shape), 0.001);
    }

    // A clevis whose base is raised past the lowest point of the pin's hole through its lugs. The hole's lower part was filled in inside the lugs, over which no
    // picked face lies, with nothing said (at 33ab07620; the base and 225edaa32 refuse it)
    [Theory]
    [InlineData(2, 0, 0.3)]
    [InlineData(2, 3, 2)]
    [InlineData(3, 0, 2)]
    [InlineData(3, 3, 3)]
    public void A_clevis_base_raised_past_its_pins_hole_doesnt_fill_the_hole_unsaid(double radius, double x, double past)
    {
        Shape part = One(Box(-15, -10, -10, 15, 10, -6).Fuse(Box(-7, -10, -9, 7, -4, 12)).Value.Shape.Fuse(Box(-7, 5, -9, 7, 10, 12)).Value.Shape.Cut(
            Solid.Cylinder(radius, 40, new Frame3D(new Point3D(x, -20, 6), Direction3D.UnitY)).Value.Shape).Value.Shape);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, -6), 12 - radius + past);

        Assert.True(made.IsFailure || made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.CutLevel), made.IsFailure ? "" : $"{Volume(made.Value.Shape)}");
    }

    // The same on a round post with a cross hole or a slot through it, the plate it stands on raised past the hole's lowest point: the hole's lower part was
    // filled in inside the post, with nothing said (at b382c3a71; the base refuses it)
    [Theory]
    [InlineData(2.5, 0.9, 2.7, 1.4)]
    [InlineData(1.3, 0, 4, 3.8)]
    [InlineData(1.5, 0, 3, 2.5)]
    [InlineData(0, 0.9, 2.9, 3.7)]
    public void A_plate_raised_past_the_hole_across_its_post_doesnt_fill_the_hole_unsaid(double radius, double x, double z, double by)
    {
        Shape across = radius > 0 ? Solid.Cylinder(radius, 60, new Frame3D(new Point3D(x, -30, z), Direction3D.UnitY)).Value.Shape : Box(x - 1.9, -30, z, x + 1.9, 30, z + 3.5);
        Shape part = One(Box(-15, -12, -6, 15, 12, 0).Fuse(Pin(4.5, -3, 12).Cut(across).Value.Shape).Value.Shape);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 0), by);

        Assert.True(made.IsFailure || made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.CutLevel), made.IsFailure ? "" : $"{Volume(made.Value.Shape)}");
    }

    // The plate only just past the lowest point of a hole or a hollow in what stands on it: the thin bit was filled with nothing said (at 1743e0650), for
    // none of the places asked at lay on it
    [Theory]
    [InlineData("rib", 3.127)]
    [InlineData("rib", 3.2)]
    [InlineData("countersunk cone", 2.6)]
    [InlineData("bitten ball", 3.4)]
    public void A_plate_raised_just_past_a_hollows_lowest_point_doesnt_fill_it_unsaid(string kind, double by)
    {
        Shape stands = kind switch
        {
            "rib" => Box(-6.86, -1.68, -3, 6.86, 1.68, 13).Cut(Solid.Cylinder(1.37, 60, new Frame3D(new Point3D(-30, 0.84, 4.469), Direction3D.UnitX)).Value.Shape).Value.Shape,
            "countersunk cone" => Solid.Cone(4, 6, 15, new Frame3D(new Point3D(0, 0, -3), Direction3D.UnitZ)).Value.Shape.Cut(
                Solid.Cone(0.2, 1.8, 4.5, new Frame3D(new Point3D(0, 0.5, 4), Direction3D.UnitY)).Value.Shape).Value.Shape,
            _ => Solid.Sphere(5.91, new Frame3D(new Point3D(0, 0, 4.89), Direction3D.UnitZ)).Value.Shape.Cut(
                Solid.Sphere(1.87, new Frame3D(new Point3D(4.73, 0.5, 4.66), Direction3D.UnitZ)).Value.Shape).Value.Shape,
        };
        Shape part = One(Box(-16, -13, -6, 16, 13, 0).Fuse(stands).Value.Shape);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Top(part, 0), by);

        Assert.True(made.IsFailure || made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.CutLevel), made.IsFailure ? "" : $"{Volume(made.Value.Shape)}");
    }
}
