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

/// <summary>
/// The rows of the sweeps that were made where 0.13.1 refused and differ from a part built anew from its primitives (decisions 88302 and 88309),
/// one of each kind that needed something: a draft with no one answer, refused; a draft that leaves something hanging over, said; and a move that
/// carries on what the solid shows where the primitives know more. Volumes by hand.
/// </summary>
public class FacesThroughReferenceRowsTests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    // A block 20 by 20 by 10 with a pit in its top: a cone 1 in radius at its floor, 6 up, and 3 at the top, 10 up, so its apex is at 4
    private static Shape Pitted() => Box(-10, -10, 0, 10, 10, 10).Cut(Solid.Cone(1, 3, 4, new Frame3D(new Point3D(0, 0, 6), Direction3D.UnitZ)).Value.Shape).Value.Shape;

    private static Face[] Side(Shape s) => [.. s.AllFaces().Where(static f => f.TryGetSurface(out Surface? own) && own is ConicalSurface)];

    // The neutral plane at 2 is below the pit's apex at 4: it meets the cone only on its other half, in a circle of radius 1. Two cones go through that
    // circle at 10 degrees to the pull, one widening straight up from it and one coming to a point of its own between; a pit of the sweeps was given
    // the first, 286 of volume from the second, with nothing said (near nb 292.3). Refused
    [Fact]
    public void A_pits_cone_drafted_about_a_plane_beyond_its_apex_is_refused()
    {
        Shape part = Pitted();
        Result<ShapeWithHistory<Shape>> made = part.Draft(Side(part), Direction3D.UnitZ, Angle.FromDegrees(10), new Plane3D(new Point3D(0, 0, 2), Direction3D.UnitZ));
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, made.Error!.Code);
        Assert.Contains("beyond the cone's apex", made.Error!.Message, StringComparison.Ordinal);
        Assert.Contains("on the face's own side of the apex", made.Error!.Message, StringComparison.Ordinal);
    }

    // About the top, where the pit is 3 in radius, the same draft has one answer: the cone through that circle at 10 degrees to the pull, 3 - 4 tan 10
    // in radius at the floor. The pit is then a frustum 4 high between that radius and 3
    [Fact]
    public void A_pits_cone_drafted_about_a_plane_on_its_own_side_of_the_apex_is_the_cone_through_its_circle_there()
    {
        Shape part = Pitted();
        Result<ShapeWithHistory<Shape>> made = part.Draft(Side(part), Direction3D.UnitZ, Angle.FromDegrees(10), new Plane3D(new Point3D(0, 0, 10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        double floor = 3 - 4 * Math.Tan(10 * Math.PI / 180), pit = Math.PI * 4 / 3 * (9 + 3 * floor + floor * floor);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(4000 - pit, Volume(made.Value.Shape), 6);
    }

    // A block 40 by 30 by 20 whose side at x = 20 has a step cut in its top: 2 deep, back to x = 18
    private static Shape Stepped() => One(Box(-20, -15, -10, 20, 15, 10).Cut(Box(18, -20, 8, 30, 20, 30)).Value.Shape);

    private static Face[] At(Shape s, Func<Point3D, double> off) => [.. s.AllFaces().Where(f => f.TryGetSurface(out Surface? own) && own is PlaneSurface && f.AllVertices().All(v => Math.Abs(off(v.Point)) < 1e-6))];

    // The side below the step drafted 10 degrees about the bottom comes to x = 20 - 18 tan 10 = 16.83 at the step's level, 1.17 in under the block
    // above, whose riser is at 18. Three solids could be meant: the side leant all the way up (the riser gone), the riser carried down to meet it, or
    // the side leant as far as the step with the block left hanging over it. Kerf gives the last (decision 88302), and now says so: `ends` 108 and 374
    // of the sweeps came with nothing said, 131 and 13 of volume from the first.
    // Volume: below the step the block is 40 - (z + 10) tan 10 wide, over 18 of height, so 30 (40 * 18 - 162 tan 10); above it 38 by 2 by 30
    [Fact]
    public void A_side_drafted_in_under_a_step_leaves_it_hanging_and_says_so()
    {
        Shape part = Stepped();
        double tan = Math.Tan(10 * Math.PI / 180);
        Result<ShapeWithHistory<Shape>> made = part.Draft(At(part, static p => p.X - 20), Direction3D.UnitZ, Angle.FromDegrees(10), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(30 * (40 * 18 - 162 * tan) + 38 * 2 * 30, Volume(made.Value.Shape), 6);
        Diagnostic said = Assert.Single(made.Diagnostics);
        Assert.Equal(OffsetDiagnostics.LeftHanging, said.Code);
        Assert.Contains("left it hanging out past the face", said.Message, StringComparison.Ordinal);
        // (both pieces of the advice work here, in the two tests below, and on `ends` 108 and 374: with the riser picked too 22479.699 and
        // 23438.650, with 6.23 and 3.31 degrees 23301.158 and 23588.372, each the volume built anew, valid, and nothing said)
        Assert.Contains("pick its faces too, or draft less far", said.Message, StringComparison.Ordinal);
        // (it names the step's floor: the face beside the drafted one in whose plane the new underside lies)
        Shape named = Assert.Single(said.Shapes);
        Assert.True(named.IsSame(Assert.Single(At(part, static p => p.Z - 8))));
    }

    // Drafted less far, 5 degrees, the side stops short of the riser (20 - 18 tan 5 = 18.43): nothing hangs, and nothing is said
    [Fact]
    public void A_side_drafted_less_far_than_the_step_is_said_nothing_of()
    {
        Shape part = Stepped();
        double tan = Math.Tan(5 * Math.PI / 180);
        Result<ShapeWithHistory<Shape>> made = part.Draft(At(part, static p => p.X - 20), Direction3D.UnitZ, Angle.FromDegrees(5), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(30 * (40 * 18 - 162 * tan) + 38 * 2 * 30, Volume(made.Value.Shape), 6);
        Assert.Empty(made.Diagnostics);
    }

    // The riser picked too, both drafted 10 degrees about the bottom: each leans about its own line in the neutral plane, so the riser comes to
    // x = 18 - (z + 10) tan 10, 14.83 at the step's level, behind the side's top at 16.83. Nothing hangs and nothing is said: this is the way to have
    // the block above lean with the side. Volume: the side's part as before, and above the step 30 * (2 * 38 - 38 tan 10)
    [Fact]
    public void A_side_and_the_riser_above_it_drafted_together_hang_nothing()
    {
        Shape part = Stepped();
        double tan = Math.Tan(10 * Math.PI / 180);
        Face[] both = [.. At(part, static p => p.X - 20), .. At(part, static p => p.X - 18)];
        Result<ShapeWithHistory<Shape>> made = part.Draft(both, Direction3D.UnitZ, Angle.FromDegrees(10), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(30 * (40 * 18 - 162 * tan) + 30 * (2 * 38 - 38 * tan), Volume(made.Value.Shape), 6);
        Assert.Empty(made.Diagnostics);
    }

    // A drum 12.289 in radius with a pin along x through its side, 0.956 in radius, its axis at y = 0.938, z = 5.544, its end at x = 17.145; then the
    // rim chamfered by the plane x + z = 18.541, which also cuts the pin off: the pin ends in a slanted face in the chamfer's plane
    // (the sweep row's own dimensions)
    private const double Drum = 12.289480839059447, Pin = 0.9562944583577544, Height = 5.543591653512223, End = 17.144781411925695, Chamfer = 18.540529890936114,
                         By = (25.51217438688742 - Chamfer) / 1.4142135623730951;

    private static Shape Pinned(bool chamfered)
    {
        Shape drum = Solid.Cylinder(Drum, 2 * 9.263810654759318, new Frame3D(new Point3D(0, 0, -9.263810654759318), Direction3D.UnitZ)).Value.Shape;
        Shape pin = Solid.Cylinder(Pin, End, new Frame3D(new Point3D(0, 0.9377730916895777, Height), Direction3D.UnitX)).Value.Shape;
        Shape both = drum.Fuse(pin).Value.Shape;
        if (!chamfered)
        {
            return One(both);
        }
        // (all that lies past the plane, as the sweep's own tool has it: a slab 300 thick and 600 long and wide)
        double o = Chamfer / 2, h = 300 / Math.Sqrt(2);
        Shape corner = Face.FromWire(Wire.Polygon([new Point3D(o - h, -300, o + h), new Point3D(o + h, -300, o - h), new Point3D(o + 2 * h, -300, o), new Point3D(o, -300, o + 2 * h)], closed: true).Value).Value.Extrude(new Vector3D(0, 600, 0)).Value.Shape;
        return One(both.Cut(corner).Value.Shape);
    }

    // The chamfer moved out 4.93, past the drum's rim: the drum is whole again, and the pin, which the solid shows only as far as the chamfer, is
    // carried on to the moved plane, x + z = 18.541 + 4.93 sqrt 2, which its axis meets at x = 12.997 + 4.93 sqrt 2 = 19.97. A part built anew from
    // the primitives would end the pin at 17.145, where it ended before the chamfer cut it: nothing of the solid tells of that end, and Kerf doesn't
    // give it (near nb 508.2 of the sweeps: 8813.158 for the primitives' 8805.045).
    // Volume: the drum and the pin as far as 17.145, and a pin cut aslant, which holds what it would cut square at its axis: pi 0.956^2 (19.97 - 17.145)
    [Fact]
    public void A_pin_cut_off_by_a_chamfer_is_carried_on_with_it_and_not_ended_where_it_once_did()
    {
        Shape part = Pinned(chamfered: true);
        // (the chamfer on the rim and the pin's slanted end, one face; the drum's top has only the chamfer's two corners, so it is told apart by its normal)
        Face[] chamfer = [.. At(part, static p => p.X + p.Z - Chamfer).Where(static f => f.TryGetSurface(out Surface? own) && own is PlaneSurface flat && Math.Abs(flat.Plane.Axis.Direction.X) > 0.5)];
        Assert.Single(chamfer);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(chamfer, By);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double whole = Volume(Pinned(chamfered: false)), end = Chamfer - Height + By * Math.Sqrt(2);
        Assert.Equal(whole + Math.PI * Pin * Pin * (end - End), Volume(made.Value.Shape), 5);
    }

    // All that lies on the side of the plane through a point that its normal points to, as a slab 300 by 300 and 200 thick
    private static Shape Beyond(Point3D on, Vector3D normal)
    {
        Frame3D frame = new(on, new Direction3D(normal.Normalized()));
        Point3D corner = frame.Origin - new Vector3D(frame.XDirection) * 150 - new Vector3D(frame.YDirection) * 150;
        return Solid.Box(300, 300, 200, new Frame3D(corner, frame.ZDirection, frame.XDirection)).Value.Shape;
    }

    // A notch in the top of the side at x = 20, at its corner with y = -15: all that lies above the plane -x + y + z = -25.5 and above
    // -y + z = 21.5, as far back as x = 18. On the side it is a V with its foot at y = -13.5, z = 8, one arm reaching y = -15 at z = 9.5 and the
    // other the top at y = -11.5. The first plane rises going outward, one for one, and passes the top's level 0.5 outside the side
    private static Shape Notch() =>
        BooleanOperations.Intersect([BooleanOperations.Intersect([Beyond(new Point3D(20, -15, 9.5), new Vector3D(-1, 1, 1))], [Beyond(new Point3D(20, -13.5, 8), new Vector3D(0, -1, 1))]).Value.Shape],
            [Box(18, -40, -40, 80, 40, 40)]).Value.Shape;

    // The notched side drafted outward 20 degrees about z = 0, so that its top comes to x = 20 + 10 tan 20 = 23.64. The notch's rising face is
    // carried on with it past the level of the block's top, and the result keeps a fin under that face and above z = 10, up to z = 14.94, though the
    // top is itself a face beside the drafted one and is carried on everywhere else. The solid needs nothing it doesn't show to be right here: the
    // block built anew with the leaning side, less the same notch, is 23984.609; Kerf gives 23992.719, valid, with nothing said, and so does 0.13.1.
    // (Row edge 244 of the first attacker's sweep: 23896.028 for 23892.844, standing 2.37 above the top; 0.13.1 the same to six places.)
    // The cure is probably to end the notch's face at the top's plane; failing that, to refuse a new piece that lies beyond the plane of a flat face
    // of the solid beside the drafted one.
    [Fact(Skip = "Known fault, the same in 0.13.1, for 0.15.0: a notch's face carried on past the plane of the top leaves a fin above it (edge 244: 23896.028 for 23892.844)")]
    public void A_notch_whose_face_rises_past_the_top_as_the_side_is_drafted_out_leaves_nothing_above_the_top()
    {
        Shape part = One(Box(-20, -15, -10, 20, 15, 10).Cut(Notch()).Value.Shape);
        Face[] side = [.. At(part, static p => p.X - 20)];
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.Draft(side, Direction3D.UnitZ, Angle.FromDegrees(-20), new Plane3D(new Point3D(0, 0, 0), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double tan = Math.Tan(20 * Math.PI / 180);
        Shape leaning = Face.FromWire(Wire.Polygon([new Point3D(-20, -15, -10), new Point3D(20 - 10 * tan, -15, -10), new Point3D(20 + 10 * tan, -15, 10), new Point3D(-20, -15, 10)], closed: true).Value).Value
            .Extrude(new Vector3D(0, 30, 0)).Value.Shape;
        double anew = Volume(leaning.Cut(Notch()).Value.Shape);
        Assert.Equal(23984.609, anew, 3);
        Assert.True(made.Value.Shape.Bounds(optimal: true).Value.Maximum.Z < 10 + 1e-6, "the result stands above the block's top");
        Assert.Equal(anew, Volume(made.Value.Shape), 6);
    }

    // A block whose side leans in 8 degrees going up (through x = 20 at z = 0, so at x = 18.59 at the top), and a pocket in its top 4 wide and 4
    // deep that was cut from x = 12 as far as x = 19.5. The side is nearer than that at the pocket's depth, so the pocket breaks out through it:
    // the solid shows a slot open to the side, and nothing of an end wall at 19.5. Moved out by 1, the side is carried on with the slot's floor and
    // walls running out through it, as the solid shows them. A part built anew from the primitives would close the slot at 19.5 with a wall the
    // solid never had, and hold 6.168 more: 4 wide, over z from 6 to 10, from 19.5 to the moved side at 20 + 1 / cos 8 - z tan 8
    // (row 528 of the lane's second outward probe: 24479.7285 for the primitives' 24485.8965; 0.13.1 refuses).
    [Fact]
    public void A_pocket_that_breaks_out_through_a_leaning_side_is_a_slot_and_goes_on_through_the_side_moved_out()
    {
        double lean = 8 * Math.PI / 180;
        Shape Leaning(double by) => Box(-20, -15, -10, 60, 15, 10).Cut(Beyond(new Point3D(20 + by / Math.Cos(lean), 0, 0), new Vector3D(Math.Cos(lean), 0, Math.Sin(lean)))).Value.Shape;
        Shape part = One(Leaning(0).Cut(Box(12, -2, 6, 19.5, 2, 15)).Value.Shape);
        Face[] side = At(part, p => Math.Cos(lean) * (p.X - 20) + Math.Sin(lean) * p.Z);
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, 1);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double open = Volume(Leaning(1).Cut(Box(12, -2, 6, 60, 2, 15)).Value.Shape), closed = Volume(Leaning(1).Cut(Box(12, -2, 6, 19.5, 2, 15)).Value.Shape);
        Assert.Equal(24479.72853, open, 3);
        Assert.Equal(4 * (4 * (0.5 + 1 / Math.Cos(lean)) - 32 * Math.Tan(lean)), closed - open, 6);
        Assert.Equal(open, Volume(made.Value.Shape), 6);
    }

    // A block with a round side, 30 in radius about the upright line through x = -10, y = 0, and a slot in its top. The upright chamfer
    // x - y = 32 that its corner at y = -15 was to have doesn't touch it: x - y is 30.98 at most there. So the solid is the one without the
    // chamfer, and the round side moved out by 1 is that solid's side moved out, though x - y then reaches 32.13 and the chamfer's plane would
    // cut the new corner. A part built anew from the primitives would have that corner cut, 0.3703 less; nothing of the solid tells of it
    // (row 1920 of the lane's second outward probe: 23697.2125 for the primitives' 23696.8422; 0.13.1 refuses).
    [Fact]
    public void A_chamfer_that_never_touched_a_round_side_isnt_cut_into_it_when_the_side_is_moved_out()
    {
        Shape slot = Box(10, -12, 6, 60, -8, 15), chamfer = Beyond(new Point3D(17, -15, 0), new Vector3D(1, -1, 0));
        Shape Round(double by) => BooleanOperations.Intersect([Box(-20, -15, -10, 60, 15, 10)],
            [Solid.Cylinder(30 + by, 24, new Frame3D(new Point3D(-10, 0, -12), Direction3D.UnitZ)).Value.Shape]).Value.Shape.Cut(slot).Value.Shape;
        Shape part = One(Round(0).Cut(chamfer).Value.Shape);
        Assert.Equal(Volume(Round(0)), Volume(part), 6);
        Face[] side = [.. part.AllFaces().Where(static f => !(f.TryGetSurface(out Surface? own) && own is PlaneSurface))];
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, 1);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double whole = Volume(Round(1));
        Assert.Equal(23697.21, whole, 2);
        Assert.Equal(0.37, whole - Volume(Round(1).Cut(chamfer).Value.Shape), 2);
        Assert.Equal(whole, Volume(made.Value.Shape), 6);
    }
}
