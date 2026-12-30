// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// What review 6 of the drafts past what is beside them found: a countersink drafted steeper was refused where it runs on down its hole past its own
/// cone's apex (0.13.1 makes it); a pin drafted past its point came as two cones touching at it (in 0.13.1 too); and a pocket's ceiling carried on
/// past the pocket's own wall cut the top of a hole beside it off flat. Volumes by hand.
/// </summary>
public class FacesThroughReview6Tests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Cylinder(double r, double height, Point3D at, Direction3D along) => Solid.Cylinder(r, height, new Frame3D(at, along)).Value.Shape;

    private static Shape Cone(double r0, double r1, double z0, double z1) => Solid.Cone(r0, r1, z1 - z0, new Frame3D(new Point3D(0, 0, z0), Direction3D.UnitZ)).Value.Shape;

    private static Shape Cut(Shape s, Shape tool) => s.Cut(tool).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    private static Face[] On<TSurface>(Shape s) where TSurface : Surface => [.. s.AllFaces().Where(static f => f.TryGetSurface(out Surface? own) && own is TSurface)];

    private static Result<ShapeWithHistory<Shape>> Drafted(Shape s, Face[] faces, double degrees, double z) =>
        s.Draft(faces, Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, z), Direction3D.UnitZ));

    // A block 40 by 30 by 20 with a hole of radius r right through it, and a countersink that widens from it at z = 20 - depth to r + wide at the top,
    // so its cone's apex is r depth / wide below that. Drafted about z, the cone goes through the circle it has there at the new angle, and meets
    // the hole where it is r in radius: lower down than its own apex was in each of these
    [Theory]
    [InlineData(3, 4, 4, 10, 18)]
    [InlineData(2, 3, 3, 15, 20)]
    [InlineData(4, 3, 5, 15, 20)]
    public void A_countersink_drafted_steeper_runs_on_down_its_hole_past_its_own_apex(double r, double depth, double wide, double degrees, double z)
    {
        double mouth = 20 - depth, slope = wide / depth, apex = mouth - r / slope, tan = Math.Tan(degrees * Math.PI / 180);
        Shape part = One(Cut(Cut(Box(-20, -15, 0, 20, 15, 20), Cylinder(r, 40, new Point3D(0, 0, -10), Direction3D.UnitZ)), Cone(r, r + wide + 3 * slope, mouth, 23)));
        double circle = (z - apex) * slope, end = z - (circle - r) / tan, top = circle + tan * (20 - z);
        Assert.InRange(end, 0.1, apex - 0.1);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<ConicalSurface>(part), degrees, z);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(24000 - Math.PI * r * r * end - Math.PI * (20 - end) / 3 * (r * r + r * top + top * top), Volume(made.Value.Shape), 5);
    }

    // A pin 2 in radius and 20 high, by itself and on a block, drafted 20 degrees about its foot: it comes to a point 5.49 up, and the cone's other
    // half went on from there to 5.28 in radius at the top, 446 of volume for the point's 23, valid and with nothing said. Drafted 5 degrees it
    // is a frustum
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_pin_drafted_past_its_point_is_refused_and_not_opened_again_past_it(bool onBlock)
    {
        Shape pin = Cylinder(2, 20, new Point3D(0, 0, 0), Direction3D.UnitZ);
        Shape part = onBlock ? One(Box(-10, -10, -5, 10, 10, 0).Fuse(pin).Value.Shape) : pin;
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<CylindricalSurface>(part), 20, 0);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, made.Error!.Code);
        Assert.Contains("comes to a point before its end", made.Error!.Message, StringComparison.Ordinal);
        made = Drafted(part, On<CylindricalSurface>(part), 5, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        double top = 2 - 20 * Math.Tan(5 * Math.PI / 180);
        Assert.Equal((onBlock ? 2000 : 0) + Math.PI * 20 / 3 * (4 + 2 * top + top * top), Volume(made.Value.Shape), 5);
    }

    // A boss 2 in radius from 20 to 40, drafted 10 degrees about a plane 20 below its foot: it would come to a point 11.3 up, below its foot, and came
    // widening upwards instead, 1.5 in radius at the foot and 5.1 at the top, with nothing said
    [Fact]
    public void A_boss_drafted_about_a_plane_from_which_it_ends_below_its_foot_is_refused_and_not_turned_the_other_way()
    {
        Shape part = One(Box(-10, -10, 0, 10, 10, 20).Fuse(Cylinder(2, 25, new Point3D(0, 0, 15), Direction3D.UnitZ)).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<CylindricalSurface>(part), 10, 0);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Contains("comes to a point before its end", made.Error!.Message, StringComparison.Ordinal);
    }

    // The sweeps' near nb 601.5, its own dimensions: a drum that narrows upwards, a pocket in its side 12.792 from the axis with its wall at
    // y = 5.553 and its ceiling at z = 7.588, and beside it a round hole along x, 1.731 in radius about y = 6.967, z = 6.156, which breaks into the
    // pocket's wall. The side drafted 1.321 degrees about the foot moves out, and the hole goes on out with it, its top at 7.887. It came
    // with its top cut off flat at 7.588, the pocket's ceiling carried on past the pocket's own wall: 0.0424 of 12734, with nothing said. Refused; a
    // hole that is round all the way would be right too
    [Fact]
    public void A_pockets_ceiling_isnt_carried_on_past_the_pockets_wall_into_a_hole_beside_it()
    {
        const double h = 9.721811789889733, r = 14.173368665470448, lean = 0.06385959219832885, ceiling = 7.58765128676373;
        Shape part = Cone(r + lean * h, r - lean * h, -h, h);
        part = Cut(part, Box(12.791620328832241, -1.3148875517839982, 1.4472791984728057, 44.17336866547045, 5.55340192120215, ceiling));
        part = Cut(part, Cylinder(2.054367930672303, 57.45792307237736, new Point3D(8.872709405735467, 8.41991536105979, 2.5420769276226354), Direction3D.UnitZ));
        part = Cut(part, Cylinder(1.7308001521466303, 47.42550838525663, new Point3D(12.574491614743366, 6.967228783279298, 6.1564563636073695), Direction3D.UnitX));
        part = One(Cut(part, Cylinder(1.0710242696297467, 120, new Point3D(9.604758106942642, -60, -0.11722265710518887), Direction3D.UnitY)));
        // (atan 0.0230606162600936)
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<ConicalSurface>(part), Math.Atan(0.0230606162600936) * 180 / Math.PI, -h);
        Assert.True(made.IsFailure || !made.Value.Shape.AllFaces().Any(static f => f.TryGetSurface(out Surface? own) && own is PlaneSurface
                                                                                && f.AllVertices().All(static v => Math.Abs(v.Point.Z - ceiling) < 1e-6 && v.Point.Y > 5.6)),
                    "the hole's top is cut off flat in the plane of the pocket's ceiling");
    }
    // The sweeps' near nb 403.1, to three figures: a tapered drum cut off aslant by a plane at 45 degrees, x + z = 17.738, with a tapered post near its
    // edge that stands across the slant and out past the drum's side. The side moved 5.06 out: the slant goes on out behind the post, in a
    // piece apart from the rest of it. What is in the way between the two stood there before, so the piece is right. 0.13.1 refuses it; against
    // the same part built anew
    [Fact]
    public void A_slant_goes_on_out_behind_a_post_that_stands_across_it()
    {
        static Shape Part(double r)
        {
            Shape drum = Cone(r + 0.145 * 9.185, r - 0.145 * 9.185, -9.185, 9.185);
            Shape half = Cylinder(200, 200, new Point3D(17.738 / 2, 0, 17.738 / 2), new Direction3D(1, 0, 1));
            Shape post = Solid.Cone(4.570 + 0.150 * 8.885, 4.570 - 0.150 * 15.6, 24.485, new Frame3D(new Point3D(11.516, -0.355, -8.885), Direction3D.UnitZ)).Value.Shape;
            return One(Cut(drum, half).Fuse(post).Value.Shape);
        }
        Shape part = Part(12.284);
        Face side = On<ConicalSurface>(part).MaxBy(static f => f.AllVertices().Max(static v => -v.Point.X))!;
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], 5.06);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(12.284 + 5.06 * Math.Sqrt(1 + 0.145 * 0.145))), Volume(made.Value.Shape), 4);
    }
    private static Shape Neck(double top)
    {
        static Shape Round(double r0, double r1, double z0, double z1) => r0 == r1 ? Cylinder(r0, z1 - z0, new Point3D(0, 0, z0), Direction3D.UnitZ) : Cone(r0, r1, z0, z1);
        return One(Cut(Cone(21.5, 18.5, -10, 10), Cut(Cylinder(40, 16, new Point3D(0, 0, -8), Direction3D.UnitZ), Round(19.4, top, -8, 8))));
    }

    // A shaft that tapers from 21.5 to 18.5 in radius, with a neck 19.4 in radius in it (or 19.4 to 19.1) that runs out into the taper, drafted to 1 degree
    // about its foot: the new side is outside the neck all the way up, so the neck runs on to the top, and nothing of the upper part of the side is
    // left (rows odd 172, 92 and 285 of the second attacker's sweep; refused by 0.13.1). The shape is right by all that the solid shows, and it
    // is said that a face asked for is gone. Drafted to 7 degrees, nothing is
    [Theory]
    [InlineData(19.4, 1)]
    [InlineData(19.4, -1)]
    [InlineData(19.1, 1)]
    public void A_drafted_face_that_a_neck_runs_over_is_said_to_be_gone(double top, int pull)
    {
        Shape part = Neck(top);
        Face[] taper = [.. On<ConicalSurface>(part).Where(static f => f.AllVertices().Any(static v => Math.Abs(v.Point.Z) > 9.99))];
        Assert.Equal(2, taper.Length);
        var pulled = pull > 0 ? Direction3D.UnitZ : -Direction3D.UnitZ;
        Result<ShapeWithHistory<Shape>> made = part.Draft(taper, pulled, Angle.FromDegrees(1), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        double low = 21.5 - pull * 2 * Math.Tan(Math.PI / 180), end = 19.4 + (top - 19.4) * 18 / 16;
        Assert.Equal((Math.PI * 2 / 3 * (21.5 * 21.5 + 21.5 * low + low * low)) + (Math.PI * 18 / 3 * (19.4 * 19.4 + 19.4 * end + end * end)), Volume(made.Value.Shape), 4);
        Diagnostic said = Assert.Single(made.Diagnostics);
        Assert.Equal(OffsetDiagnostics.FaceGone, said.Code);
        Assert.Contains("A drafted face has no part left in the result", said.Message, StringComparison.Ordinal);
        Assert.True(Assert.Single(said.Shapes).IsSame(taper.MaxBy(static f => f.AllVertices().Max(static v => v.Point.Z))));
        // (turned less from the 8.53 degrees it has, as the message advises)
        made = part.Draft(taper, pulled, Angle.FromDegrees(pull * 7), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Empty(made.Diagnostics);
        Assert.All(taper, f => Assert.False(made.Value.History.IsRemoved(f)));
    }

    // A rounded block's side moved a long way in: nothing is gone, and nothing is said of it
    [Theory]
    [InlineData(-14)]
    [InlineData(9)]
    public void A_rounded_blocks_side_moved_a_long_way_isnt_said_to_be_gone(double by)
    {
        Shape box = Box(-15, -17, -6, 15, 17, 6);
        Shape part = box.Fillet([.. box.AllEdges().Where(static e => e.AllVertices().Select(static v => (v.Point.X, v.Point.Y)).Distinct().Count() == 1)], 2).Value.Shape;
        Face[] side = [.. part.AllFaces().Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 15) < 1e-6))];
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(part) + (by * 34 * 12), Volume(made.Value.Shape), 4);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.FaceGone);
    }

    // A rib 4 wide and 20 high on a block, its ends level with the block's, its sides drafted out about its foot until they stand out past the block's own
    // sides: 0.13.1 makes it. It was refused, the rib's end carried on only as far as the block's corner under it
    [Theory]
    [InlineData(10, 35)]
    [InlineData(3, 10)]
    [InlineData(20, 35)]
    public void A_ribs_sides_lean_out_past_the_block_under_it(double half, double degrees)
    {
        Shape part = One(Box(-half, -15, -5, half, 15, 0).Fuse(Box(-2, -15, 0, 2, 15, 20)).Value.Shape);
        Face[] sides = [.. part.AllFaces().Where(static f => f.AllVertices().All(static v => Math.Abs(Math.Abs(v.Point.X) - 2) < 1e-9) && f.AllVertices().Any(static v => v.Point.Z < 1))];
        Assert.Equal(2, sides.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, sides, -degrees, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Empty(made.Diagnostics);
        Assert.Equal((2 * half * 30 * 5) + (30 * 20 * (4 + 20 * Math.Tan(degrees * Math.PI / 180))), Volume(made.Value.Shape), 5);
    }

    // The sweeps' near nb 30.0, to three figures: a drum with a post across its side and a hole down its side beside the post, so that the side is in two pieces, a
    // sliver between the hole and the post and the rest. Drafted in 2.956 degrees the sliver is gone, and the part is right against the same part built anew. The
    // sliver is said to be gone, once
    [Fact]
    public void A_piece_of_a_drafted_side_that_is_gone_is_said_to_be()
    {
        const double half = 6.051;
        static Shape Part(double top) => One(Cut(Cone(14.01, top, -half, half), Cylinder(1.054, 60, new Point3D(12.571, 1.546, -1.431), Direction3D.UnitZ))
            .Fuse(Solid.Cone(4.572 + (0.15 * 5.751), 4.572 - (0.15 * 12.859), 18.61, new Frame3D(new Point3D(12.687, -3.442, -5.751), Direction3D.UnitZ)).Value.Shape).Value.Shape);
        Shape part = Part(14.0);
        Face[] side = [.. On<ConicalSurface>(part).Where(static f => f.TryGetSurface(out Surface? own) && own is ConicalSurface { SemiAngle.Radians: var lean } && Math.Abs(lean) < 0.01)];
        Assert.Equal(2, side.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, side, 2.956, -half);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(14.01 - (2 * half * Math.Tan(2.956 * Math.PI / 180)))), Volume(made.Value.Shape), 3);
        Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.FaceGone);
        Assert.True(Assert.Single(said.Shapes).IsSame(side.MinBy(static f => f.IntegrateArea().Value)));
    }

    // Five parts whose tapered round side is moved or drafted out, to two or three figures, all refused by 0.13.1: the sweeps' near 346.3 (a slot down the side, and
    // the rim cut off aslant beside it: the slot's wall was carried on over the slant, 36 too much of 14695.8), near nb 77.1 (a pocket's walls and a
    // slot), 251.2 and 251.3 (a pocket at the top, its back carried on past the pocket's end) and a pocket with a hole that breaks into it. None may come
    // back as anything but the part built anew
    [Theory]
    [InlineData("near 346.3")]
    [InlineData("near nb 77.1")]
    [InlineData("near nb 251.2")]
    [InlineData("near nb 251.3")]
    [InlineData("mate 58")]
    public void What_ends_a_slots_wall_isnt_run_over(string row)
    {
        (double r, double lean, double half, double turn, double by) = row switch
        {
            "near 346.3" => (18.719, 0.396, 5.719, 4.218, 0.0),
            "near nb 77.1" => (14.051, 0.083, 9.593, -1.256, 0.0),
            "near nb 251.2" => (12.448, 0.094, 7.221, -2.572, 0.0),
            "near nb 251.3" => (12.448, 0.094, 7.221, 0.0, 1.363),
            _ => (14.0, 0.103, 10.0, 0.0, 0.491),
        };
        Shape Part(double low, double high)
        {
            Shape drum = Cone(low, high, -half, half);
            return One(row switch
            {
                "near 346.3" => Cut(Cut(drum, Box(14.633, -9.910, -35, 60, -1.819, 35)), Cylinder(200, 200, new Point3D(22.883 / 2, 0, 22.883 / 2), new Direction3D(1, 0, 1))),
                "near nb 77.1" => Cut(Cut(Cut(drum, Box(12.844, -1.904, -60, 44, 2.368, 60)), Cylinder(2.137, 57, new Point3D(10.285, 6.280, 3.005), Direction3D.UnitZ)),
                                      Box(11.885, 6.583, -4.839, 13.402, 8.511, 60)),
                "mate 58" => Cut(Cut(drum, Box(12.71, 0.63, -7.84, 60, 5.66, -1.02)), Cylinder(2.32, 47, new Point3D(13.22, 5.51, -2.57), Direction3D.UnitX)),
                _ => Cut(Cut(drum, Cylinder(1.089, 120, new Point3D(9.985, -2.876, -60), Direction3D.UnitZ)), Box(11.164, -4.999, 5.026, 11.810, -0.170, 60))
                    .Fuse(Cylinder(2.586, 17.504, new Point3D(0, 0.694, 2.875), Direction3D.UnitX)).Value.Shape,
            });
        }
        double foot = r + lean * half, head = r - lean * half, wider = by * Math.Sqrt(1 + lean * lean);
        Shape part = Part(foot, head);
        // (a cone, or a trimmed one)
        Face[] side = [.. part.AllFaces().Where(static f => f.TryGetSurface(out Surface? own) && own is not (PlaneSurface or CylindricalSurface))];
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = by == 0 ? Drafted(part, side, turn, -half) : part.OffsetFaces(side, by);
        double anew = Volume(by == 0 ? Part(foot, foot - 2 * half * Math.Tan(turn * Math.PI / 180)) : Part(foot + wider, head + wider));
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - anew) < 1e-3, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)} for {anew}");
    }

    private const string MarkedRemoved = "Known fault for 0.15.0, older than these moves: History.Merge marks a face removed once all it generated is gone, though the face has an image";

    // A side of a box with its uprights rounded, moved as the sharp box's side with the rounds put back after: in past a ball and an end cut off aslant
    // (the sweeps' near 200.7), out past a boss with a pocket in it (561.4), and out with nothing in its way, as 0.13.1 makes it. The side is in the
    // result, moved, but the history of the first two gives it there and marks it removed as well: taking the rounds off merges histories, and the merge
    // marks a face removed where everything it generated is gone, whatever became of the face
    [Theory]
    [InlineData("in past an end cut off aslant", 16.804, -8.304, Skip = MarkedRemoved)]
    [InlineData("out past a boss", -12.760, 2.392, Skip = MarkedRemoved)]
    [InlineData("with nothing in its way", -12.760, 2.392)]
    public void A_moved_face_that_is_in_the_result_isnt_marked_removed(string row, double at, double by)
    {
        Shape Rounded(double x0, double x1, double y, double z, double r)
        {
            Shape box = Box(x0, -y, -z, x1, y, z);
            return box.Fillet([.. box.AllEdges().Where(static e => e.AllVertices() is [var one, var two] && Math.Abs(one.Point.Z - two.Point.Z) > 1)], r).Value.Shape;
        }
        Shape Part(double out1) => One(row switch
        {
            "in past an end cut off aslant" => Cut(Cut(Rounded(-16.804, 16.804 + out1, 17.669, 5.405, 3.769), Solid.Sphere(0.756, new Frame3D(new Point3D(-8.781, 1.273, 0.384), Direction3D.UnitZ)).Value.Shape),
                                                   Beyond(new Point3D(19.857 / 2, 0, 19.857 / 2), new Vector3D(1, 0, 1)))
                .Fuse(Cylinder(3.592, 13.078, new Point3D(-13.435, 4.242, -4.905), Direction3D.UnitZ)).Value.Shape,
            "out past a boss" => Cut(Rounded(-12.760 - out1, 12.760, 16.910, 7.413, 3.728).Fuse(Box(-11.308, 1.462, 0, -7.910, 7.592, 13.501)).Value.Shape,
                                     Cylinder(3.556, 34.658, new Point3D(-9.412, 1.822, 2.755), Direction3D.UnitZ)),
            _ => Rounded(-12.760 - out1, 12.760, 16.910, 7.413, 3.728),
        });
        Shape part = Part(0);
        // (a sliver of the pocket's floor has both its corners in the side)
        Face side = On<PlaneSurface>(part).Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - at) < 1e-6)).MaxBy(static f => f.IntegrateArea().Value);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(by)), Volume(made.Value.Shape), 5);
        Assert.NotEmpty(made.Value.History.Modified(side));
        Assert.DoesNotContain(part.AllFaces(), f => made.Value.History.IsRemoved(f) && made.Value.History.Modified(f).Any());
    }

    // What lies past a plane
    private static Shape Beyond(Point3D at, Vector3D normal)
    {
        Frame3D frame = new(at, new Direction3D(normal));
        Point3D corner = at - new Vector3D(frame.XDirection) * 150 - new Vector3D(frame.YDirection) * 150;
        return Solid.Box(300, 300, 200, new Frame3D(corner, frame.ZDirection, frame.XDirection)).Value.Shape;
    }
}
