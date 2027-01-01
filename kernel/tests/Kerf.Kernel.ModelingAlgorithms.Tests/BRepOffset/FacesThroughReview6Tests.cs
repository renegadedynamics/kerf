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

    // A block 16 wide, its side leaning (x = 30 + k z), with grooves along y in the side: each from z = Low to High at the side, its walls going out by
    // the slopes, Deep deep. The slopes are of walls that go on as far as they meet
    private readonly record struct Groove(double Low, double High, double Rise, double Fall, double Deep);

    private static Shape Prism(params (double X, double Z)[] corners) =>
        Face.FromWire(Wire.Polygon([.. corners.Select(static c => new Point3D(c.X, -60, c.Z))], closed: true).Value).Value.Extrude(new Vector3D(0, 120, 0)).Value.Shape;

    private static Shape Grooved(double k, Func<double, double> side, Groove[] grooves, bool whole = true)
    {
        Shape made = BooleanOperations.Intersect([Prism((-25, -10), (side(-10), -10), (side(10), 10), (-25, 10))], [Box(-100, -8, -20, 200, 8, 20)]).Value.Shape;
        foreach (Groove g in grooves)
        {
            double low = 30 + k * g.Low, high = 30 + k * g.High, back = Math.Min(low, high) - g.Deep;
            double Under(double x) => g.Low + g.Rise * (x - low);
            double Over(double x) => g.High + g.Fall * (x - high);
            double meet = g.Rise > g.Fall ? (g.High - g.Low + g.Rise * low - g.Fall * high) / (g.Rise - g.Fall) : 1e9;
            made = Cut(made, meet < 90 ? Prism((back, Under(back)), (meet, Under(meet)), (back, Over(back))) : Prism((back, Under(back)), (90, Under(90)), (90, Over(90)), (back, Over(back))));
        }
        return whole ? One(made) : made.Simplify().Value.Shape;
    }

    private static Face[] Side(Shape part, double k) =>
        [.. On<PlaneSurface>(part).Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - 30 - (k * v.Point.Z)) < 1e-6))];

    // Two grooves with a strip 0.05 wide between them, the side drafted out 47.6 degrees. The upper groove's lower wall falls past the lower groove's upper
    // wall and the strip closes up; further out the lower groove has closed too, and there the upper groove's wall came again and cut a wedge
    // in the new side, 20724.778 for 20795.189, valid and with nothing said. 0.13.1 refuses it
    // (just steeper than square to the side, the lower groove's wall is wrong; less, it's right, and may not be lost)
    [Theory]
    [InlineData(0.303, 0.052, 1.0962)]
    [InlineData(0.304, 0.052, 1.0962)]
    [InlineData(0.305, 0.052, 1.0962)]
    [InlineData(0.304, 0.5, 1.0962)]
    [InlineData(0.304, 0.052, 0.577)]
    [InlineData(0.304, 0.052, 0.268)]
    [InlineData(0.302, 0.052, 1.0962)]
    public void A_groove_wall_that_ended_at_the_groove_beside_it_doesnt_come_again_past_that_groove(double rise, double strip, double out1)
    {
        const double k = -0.302;
        Groove[] grooves = [new(-2.32, 2.675, rise, 0, 4.5), new(2.675 + strip, 3.675 + strip, -0.161, -0.322, 1.6)];
        Shape part = Grooved(k, static z => 30 + k * z, grooves);
        Face[] side = Side(part, k);
        Assert.Equal(3, side.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, side, -Math.Atan(out1) * 180 / Math.PI, -10);
        double anew = Volume(Grooved(k, z => 30 - 10 * k + out1 * (z + 10), grooves));
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - anew) < 1e-3, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)} for {anew}");
        Assert.True(made.IsSuccess || rise > 0.302);
    }

    // Two grooves in an upright side, one level and one that falls across it: moved out past where they cross, the side is in two solids, a bar between the
    // grooves loose. It was left out, with nothing said (the first: 19072 for 19104, the bar 2 by 2 by 16 over 2). 0.13.1 refuses all four.
    // Moved by less than where they cross, no bar comes loose (the third)
    [Theory]
    [InlineData(1.0, 6.0, false)]
    [InlineData(0.2, 4.0, false)]
    [InlineData(0.5, 3.0, false)]
    [InlineData(1.0, 30.0, true)]
    public void A_bar_that_two_grooves_cut_loose_isnt_left_out(double strip, double by, bool draft)
    {
        Groove[] grooves = [new(-1, 1, 0, 0, 4), new(1 + strip, 2 + strip, -1, -1, 2)];
        Shape part = Grooved(0, static _ => 30, grooves);
        Face[] side = Side(part, 0);
        Assert.Equal(3, side.Length);
        Result<ShapeWithHistory<Shape>> made = draft ? Drafted(part, side, -by, -10) : part.OffsetFaces(side, by);
        double anew = Volume(Grooved(0, z => draft ? 30 + (z + 10) * Math.Tan(by * Math.PI / 180) : 30 + by, grooves, whole: false));
        Assert.True(made.IsFailure || made.Value.Shape.AllSolids().Count() == 1 && Math.Abs(Volume(made.Value.Shape) - anew) < 1e-3, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)} for {anew}");
        Assert.True(made.IsSuccess || strip != 0.5);
    }

    // The same of a round side, and round a bore: two ring grooves, one level, one at 45 degrees that runs through it and out above. Past where it does, a ring
    // is loose. It was left out with nothing said: 5555.383 for 5585.752; drafted, 6498.7 for 11469.6. 0.13.1 refuses all; short of there, they're right
    [Theory]
    [InlineData("bar", 6.0, 2.0, 4.0, 5.0, false)]
    [InlineData("bar", 6.0, 2.0, 4.0, 3.5, false)]
    [InlineData("boss", 6.0, 2.0, 4.0, 5.0, false)]
    [InlineData("bore", 6.0, 2.0, 4.0, 5.0, false)]
    [InlineData("bar", 10.0, 1.0, 8.4, 40.0, true)]
    public void A_ring_that_two_ring_grooves_cut_loose_isnt_left_out(string of, double low, double wide, double mouth, double by, bool draft)
    {
        double at = of == "bore" ? 10 : 5, way = of == "bore" ? -1 : 1, t = Math.Tan(by * Math.PI / 180);
        double Side(double z) => at + way * (draft ? z * t : by);
        Shape Turned(params (double R, double Z)[] corners) =>
            Face.FromWire(Wire.Polygon([.. corners.Select(static c => new Point3D(c.R, 0, c.Z))], closed: true).Value).Value.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        Shape Part(bool moved)
        {
            double foot = moved ? Side(0) : at, top = moved ? Side(20) : at, back = at - way, far = at + way * (moved ? 20 : 1);
            far = of == "bore" ? Math.Max(far, 0) : far;
            Shape made = Turned((0, 0), (foot, 0), (top, 20), (0, 20));
            made = of switch
            {
                "bar" => made,
                "boss" => made.Fuse(Box(-15, -15, -4, 15, 15, 0)).Value.Shape,
                _ => Cut(Box(-20, -20, 0, 20, 20, 20), made),
            };
            foreach (Shape groove in new[] { Turned((back, low), (far, low), (far, low + wide), (back, low + wide)), Turned((back, mouth - 1), (far, mouth + Math.Abs(far - at)), (far, mouth + 1 + Math.Abs(far - at)), (back, mouth)) })
            {
                made = Cut(made, groove);
            }
            return made;
        }
        Shape part = One(Part(false));
        Face[] side = [.. On<CylindricalSurface>(part).Where(f => f.TryGetSurface(out Surface? own) && Math.Abs(((CylindricalSurface)own!).Radius - at) < 1e-9)];
        Assert.Equal(3, side.Length);
        Result<ShapeWithHistory<Shape>> made = draft ? Drafted(part, side, -by, 0) : part.OffsetFaces(side, by);
        if (by != 3.5)
        {
            Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)} for {Volume(Part(true))}");
            return;
        }
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(true)), Volume(made.Value.Shape), 5);
    }

    // A ring groove that opens into a slanted hole across it, the side moved out: a half plane through the axis meets the groove's one wall and the hole's far side,
    // and what lies between isn't all in both. The first form of the check read it so and refused both, right rows of the reader's
    [Theory]
    [InlineData("bar", 8.5, 5.0, 2.5, -1.0, -0.59, 2.0, 7.5, 0.5, -0.75, -0.69, 3.0, 1.0)]
    [InlineData("bore", 5.5, 9.0, 3.0, 0.0, 0.0, 1.0, 12.5, 1.0, -0.24, 0.87, 1.0, 2.0)]
    public void A_ring_groove_that_opens_into_a_hole_isnt_taken_for_filled(string of, double r, double low, double wide, double under, double over, double deep, double z, double hole, double e, double k, double dp, double by)
    {
        double way = of == "bore" ? -1 : 1, far = of == "bore" ? r - 0.02 : 40;
        Shape Turned(params (double R, double Z)[] corners) =>
            Face.FromWire(Wire.Polygon([.. corners.Select(static c => new Point3D(c.R, 0, c.Z))], closed: true).Value).Value.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        Shape Part(double side)
        {
            Shape made = Cylinder(side, 20, Point3D.Origin, Direction3D.UnitZ);
            made = of == "bore" ? Cut(Box(-15.5, -15.5, 0, 15.5, 15.5, 20), made) : made;
            made = Cut(made, Turned((r - way * deep, low - under * deep), (r + way * far, low + under * far), (r + way * far, low + wide + over * far), (r - way * deep, low + wide - over * deep)));
            double length = (of == "bore" ? r + dp - 0.02 : 60) * Math.Sqrt(1 + e * e + k * k);
            Shape tool = Cylinder(hole, length, new Point3D(r - way * dp, -e * dp, z - k * dp), new Direction3D(new Vector3D(way, e, k)));
            return Cut(made, of == "bore" ? Cut(tool, Box(-30, -30, -30, 0.02, 30, 60)) : tool);
        }
        Shape part = One(Part(r));
        Face[] side = [.. On<CylindricalSurface>(part).Where(f => f.TryGetSurface(out Surface? own) && Math.Abs(((CylindricalSurface)own!).Radius - r) < 1e-9)];
        Assert.NotEmpty(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(r + way * by)), Volume(made.Value.Shape), 4);
    }

    // A rib on a plate that hangs over a notch in the plate's edge, its side moved out: by hand, the rib's height by its length by the distance more. It was refused as
    // filling the notch, by a place on the edge between the plate's top and the notch, where the rib's new part only lies against it; 0.13.1 makes them
    [Theory]
    [InlineData(6.0, 7.0, -9.0, 1.0)]
    [InlineData(6.2, 7.0, -9.0, 1.0)]
    [InlineData(6.0, 5.0, -9.0, 1.0)]
    [InlineData(6.0, 7.5, -9.0, 1.1)]
    [InlineData(6.0, 7.0, -9.0, 3.3)]
    [InlineData(6.0, 7.0, -2.5, 1.0)]
    [InlineData(30.0, 7.0, -2.5, 1.0)]
    public void A_rib_that_hangs_over_a_notch_in_its_plate_grows_over_it(double to, double back, double down, double by)
    {
        Shape plate = Box(-12, -10, -6, 14, 10, 0).Fuse(Box(-3, -10, -1, 2, 10, 8)).Value.Shape;
        Shape part = One(Cut(plate, Box(1, back, down, to, 20, 0)));
        Face side = Assert.Single(On<PlaneSurface>(part), static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 2) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(part) + by * 20 * 8, Volume(made.Value.Shape), 6);
    }

    // The bottom strip of a side that leans 38 degrees, 0.24 high under a groove, is still there after a draft of 3 degrees, all of the side a little
    // further in. Straight from the old side it comes in front of the groove, and offset.face-gone named it
    [Theory]
    [InlineData(-38.0, 2.98, 10.0, -9.76, -6.64, 5.3)]
    [InlineData(-33.5, 7.89, 8.55, -9.82, -8.74, 3.9)]
    [InlineData(-45.0, 15.0, 10.0, -7.0, -4.0, 3.0)]
    [InlineData(-35.0, 10.0, 10.0, -9.0, -6.0, 3.0)]
    [InlineData(-30.0, 10.0, 10.0, -9.0, -7.0, 3.0)]
    public void A_narrow_piece_of_a_leaning_side_that_is_still_there_isnt_said_to_be_gone(double lean, double degrees, double z, double low, double high, double deep)
    {
        double k = Math.Tan(lean * Math.PI / 180), t = Math.Tan(degrees * Math.PI / 180);
        Groove groove = new(low, high, 0, 0, deep);
        Shape part = Grooved(k, h => 30 + k * h, [groove]);
        Face[] side = Side(part, k);
        Assert.Equal(2, side.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, side, degrees, z);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Grooved(k, h => 30 + k * z - t * (h - z), [groove])), Volume(made.Value.Shape), 4);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.FaceGone);
        Assert.All(side, f => Assert.NotEmpty(made.Value.History.Modified(f)));
        Assert.All(side, f => Assert.False(made.Value.History.IsRemoved(f)));
    }

    // A keyway straight in and one beside it that slants towards it, along a bar or a boss: past 2.4 out the two cross. Moved further, or drafted so, the piece between
    // them was made wrong, valid and with nothing said (4,544 for 0.13.1's refusal); short of that it's right
    [Theory]
    [InlineData(false, 8.0, false, false)]
    [InlineData(true, 8.0, false, false)]
    [InlineData(false, 30.0, true, false)]
    [InlineData(false, 2.0, false, true)]
    [InlineData(false, 0.5, false, true)]
    [InlineData(true, 2.0, false, true)]
    [InlineData(true, 0.5, false, true)]
    public void Keyways_that_cross_in_what_a_round_side_adds_are_refused_and_not_filled_wrong(bool onBlock, double by, bool draft, bool right)
    {
        double cos = Math.Cos(25 * Math.PI / 180), sin = Math.Sin(25 * Math.PI / 180);
        Shape slanting = Face.FromWire(Wire.Polygon([.. new (double U, double V)[] { (4, 1), (45, -60.5), (45, -59.5), (4, 2) }.Select(c => new Point3D(c.U * cos - c.V * sin, c.U * sin + c.V * cos, 0))], closed: true).Value).Value
            .Extrude(new Vector3D(0, 0, 60)).Value.Shape;
        Shape Part(double r)
        {
            Shape made = Cylinder(r, 20, Point3D.Origin, Direction3D.UnitZ);
            made = Cut(Cut(made, Box(4, -0.5, 0, 60, 0.5, 60)), slanting);
            return onBlock ? Box(-20, -20, -5, 20, 20, 0).Fuse(made).Value.Shape : made;
        }
        Shape part = One(Part(5));
        Face[] side = On<CylindricalSurface>(part);
        Assert.NotEmpty(side);
        Result<ShapeWithHistory<Shape>> made = draft ? Drafted(part, side, -by, 0) : part.OffsetFaces(side, by);
        if (!right)
        {
            Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
            return;
        }
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(5 + by)), Volume(made.Value.Shape), 5);
    }

    // A ball on a flat foot with a slot that slants down out of it, moved out: a piece of the new skin below the slot hung down past the level of the foot, valid
    // and with nothing said. 0.13.1 refuses it
    [Fact]
    public void A_ball_moved_out_doesnt_hang_down_past_its_flat_foot()
    {
        Shape slot = Face.FromWire(Wire.Polygon([.. new (double X, double Up)[] { (3.9, -1.1), (60, -1.1), (60, 1.1), (3.9, 1.1) }.Select(static c => new Point3D(c.X, -60, -3 + c.Up - 0.94 * (c.X - 5.5)))], closed: true).Value).Value
            .Extrude(new Vector3D(0, 120, 0)).Value.Shape;
        Shape part = One(Cut(Cut(Solid.Sphere(5.5).Value.Shape, Box(-60, -60, -60, 60, 60, -2.54)), slot));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(On<SphericalSurface>(part), 5);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}, down to {made.Value.Shape.Bounds(optimal: true).Value.Minimum.Z}");
    }

    // A pocket cut down through a round boss, its wall across the boss and the boss's side drafted together: the boss's thin piece on the pocket's
    // other side isn't picked and stays upright. It was refused as leaving part of a pocket's side standing; 0.13.1 makes it
    [Fact]
    public void A_pockets_wall_and_the_boss_it_cuts_are_drafted_together()
    {
        double tan = Math.Tan(9.19 * Math.PI / 180);
        Point3D at = new(3.658, -1.168, 0);
        Shape Part(bool now)
        {
            Shape boss = Cylinder(2.983, 2.55, at, Direction3D.UnitZ);
            if (now)
            {
                Shape cone = Solid.Cone(2.983, 2.983 - 2.55 * tan, 2.55, new Frame3D(at, Direction3D.UnitZ)).Value.Shape;
                boss = Cut(boss, Box(0.735, -9, -1, 9, 9, 9)).Fuse(Cut(cone, Box(-9, -9, -1, 0.735, 9, 9))).Value.Shape;
            }
            double low = now ? -2.922 * tan : 0, high = now ? 5 * tan : 0;
            Shape pocket = Face.FromWire(Wire.Polygon([new Point3D(0.735, -3.49, -2.922), new Point3D(0.735, 0.142 + low, -2.922), new Point3D(0.735, 0.142 + high, 5), new Point3D(0.735, -3.49, 5)], closed: true).Value).Value
                .Extrude(new Vector3D(3.632, 0, 0)).Value.Shape;
            return Cut(Box(-7.72, -5.373, -6.048, 7.72, 5.373, 0).Fuse(boss).Value.Shape, pocket);
        }
        Shape part = One(Part(false));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b
            && (Math.Abs(b.Minimum.Y - 0.142) < 1e-6 && b.Maximum.Y < 1 || b.Minimum.Z > -1e-6 && b.Maximum.Z > 1 && b.Minimum.Z < 1 && b.Maximum.X > 6))];
        Assert.Equal(2, picked.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, 9.19, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(true)), Volume(made.Value.Shape), 5);
    }

    // A pocket with one rounded corner, beside a boss it cuts into and over a second pocket, the round corner drafted and its two walls with it. It was refused
    // as filling a hollow that isn't in front of it; 0.13.1 makes it
    [Fact]
    public void A_pockets_rounded_corner_is_drafted_with_its_walls_beside_a_boss()
    {
        Shape tool = Box(-7.5, 0.5, -3, -4.5, 3.5, 20);
        tool = tool.Fillet([Assert.Single(tool.AllEdges().Distinct(), static e => e.AllVertices().All(static v => Math.Abs(v.Point.X + 7.5) < 1e-9 && Math.Abs(v.Point.Y - 0.5) < 1e-9))], 1.5, new FilletOptions()).Value.Shape;
        Shape body = Box(-11, -5.5, -5.5, 11, 5.5, 0).Fuse(Cylinder(2.8, 5.5, new Point3D(-2.5, -0.5, -1), Direction3D.UnitZ)).Value.Shape;
        Shape Part(Shape pocket) => Cut(Cut(body, pocket), Box(-7, 1.5, -2.5, -4, 4.5, 20));
        Shape part = One(Part(tool));
        Face corner = Assert.Single(On<CylindricalSurface>(part), static f => f.TryGetSurface(out Surface? own) && Math.Abs(((CylindricalSurface)own!).Radius - 1.5) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, [corner], -4.92, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double tan = Math.Tan(4.92 * Math.PI / 180);
        Shape round = Solid.Cone(1.5 + 3 * tan, 1.5 - 5 * tan, 8, new Frame3D(new Point3D(-6, 2, -3), Direction3D.UnitZ)).Value.Shape;
        Shape leaning = Cut(Cut(Cut(Box(-9, -1, -3, -4.5, 3.5, 5), Beyond(new Point3D(-7.5, 0, 0), new Vector3D(-1, 0, tan))), Beyond(new Point3D(0, 0.5, 0), new Vector3D(0, -1, tan))), Box(-10, -10, -10, -6, 2, 10))
            .Fuse(Cut(Cut(round, Box(-6, -10, -10, 10, 10, 10)), Box(-20, 2, -10, 10, 10, 10))).Value.Shape;
        Assert.Equal(Volume(Part(leaning)), Volume(made.Value.Shape), 4);
    }

    // A hole down through a block's side and into a post on it, the side drafted out below the post and past the hole's axis: the hole's wall is carried on round to the
    // new side, above and below the post. It was refused for the corner of the post's piece of that wall, which is nearer than the side's own edge; 0.13.1 makes it
    [Fact]
    public void A_holes_wall_is_carried_on_round_below_a_post_the_hole_bites_into()
    {
        double side = Math.Tan(6.36 * Math.PI / 180), front = Math.Tan(5.99 * Math.PI / 180), back = -Math.Tan(26.5 * Math.PI / 180);
        Shape Part(double x, double y0, double y1)
        {
            Shape block = Box(-60, -60, -10, 60, 60, 10);
            foreach ((Point3D at, Vector3D way) in new[] { (new Point3D(20, 0, 10), new Vector3D(1, 0, x)), (new Point3D(0, 15.4, 10), new Vector3D(0, 1, y1)),
                         (new Point3D(0, -13.1, 10), new Vector3D(0, -1, y0)), (new Point3D(-20, 0, 0), new Vector3D(-1, 0, -0.067)) })
            {
                block = Cut(block, Beyond(at, way));
            }
            return Cut(block.Fuse(Box(19, -6.241, -7.533, 24.5, -2.967, -5.655)).Value.Shape, Cylinder(1.7, 40, new Point3D(21, -3.7, -20), Direction3D.UnitZ));
        }
        Shape part = One(Part(0, 0.09, -0.14));
        var picked = new List<(Face, Angle)>();
        foreach (Face face in On<PlaneSurface>(part))
        {
            Point3D[] at = [.. face.AllVertices().Select(static v => v.Point)];
            double? lean = at.All(static p => Math.Abs(p.X - 20) < 1e-6) ? 6.36 : at.All(static p => Math.Abs(p.Y - 14 - 0.14 * p.Z) < 1e-6) ? -26.5 : at.All(static p => Math.Abs(p.Y + 14 - 0.09 * p.Z) < 1e-6) ? 5.99 : null;
            if (lean is { } degrees)
            {
                picked.Add((face, Angle.FromDegrees(degrees)));
            }
        }
        Assert.Equal(4, picked.Count);
        Result<ShapeWithHistory<Shape>> made = part.Draft(picked, Direction3D.UnitZ, new Plane3D(new Point3D(0, 0, 10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(side, front, back)), Volume(made.Value.Shape), 5);
    }

    // The space a moved side goes over is checked between flat, round and conical walls only. A ball's hollow in the side can't be read; near an edge, where a wrong wall could cut
    // the strip between them loose, the result comes with a warning, and away from the edges with none. By hand: the slab, less the ball's part in it
    [Theory]
    [InlineData(3.5, true)]
    [InlineData(20.0, false)]
    public void A_side_beside_a_wall_that_cant_be_read_is_moved_with_a_warning_near_an_edge(double under, bool warned)
    {
        Shape part = One(Cut(Box(-10, -20, -20, 10, 20, under), Solid.Sphere(3, new Frame3D(new Point3D(9, 0, 0), Direction3D.UnitZ)).Value.Shape));
        Face side = Assert.Single(On<PlaneSurface>(part), static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 10) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], 1);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(part) + 40 * (20 + under) - Math.PI * (9 - 7.0 / 3), Volume(made.Value.Shape), 4);
        Assert.Equal(warned, made.Diagnostics.Any(static d => d.Code == OffsetDiagnostics.Unverified));
    }

    // Two keyways that lean, a bar's side drafted: they cross only towards the wide end, and cut a piece loose there that comes to a point half way along. It was
    // left out, 18.7 of 7304, valid and with nothing said; 0.13.1 refuses it. Drafted a little, they don't cross and it's right
    [Theory]
    [InlineData(25.0, false)]
    [InlineData(20.0, false)]
    [InlineData(1.0, true)]
    public void Keyways_that_cross_towards_the_wide_end_of_a_drafted_bar_are_refused(double degrees, bool right)
    {
        double tan = Math.Tan(degrees * Math.PI / 180);
        static Shape Keyway(double turn, double lean)
        {
            (double sin, double cos) = Math.SinCos(turn * Math.PI / 180);
            return Face.FromWire(Wire.Polygon([.. new (double U, double V)[] { (5, -0.8 - lean), (46, -0.8 + 40 * lean), (46, 0.8 + 40 * lean), (5, 0.8 - lean) }.Select(c => new Point3D(c.U * cos - c.V * sin, c.U * sin + c.V * cos, -1))], closed: true).Value).Value
                .Extrude(new Vector3D(0, 0, 60)).Value.Shape;
        }
        Shape Part(Shape bar) => Cut(Cut(bar, Keyway(0, 1.1)), Keyway(25, -0.3));
        Shape part = One(Part(Cylinder(6, 20, Point3D.Origin, Direction3D.UnitZ)));
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<CylindricalSurface>(part), -degrees, 0);
        if (!right)
        {
            Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
            return;
        }
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(Cone(6, 6 + 20 * tan, 0, 20))), Volume(made.Value.Shape), 4);
    }

    // A block's side with a straight slot and one beside it that bends down, between two arcs: moved out past where the bent one comes into the straight one, it goes
    // on below it. It ended in the straight slot, 166.6 of 26029 too much, valid and with nothing said; 0.13.1 refuses it. Moved a little, it's right
    [Theory]
    [InlineData(8.0, false)]
    [InlineData(0.5, true)]
    public void A_slot_that_bends_doesnt_end_in_the_straight_slot_it_comes_to(double by, bool right)
    {
        Shape Round(double r) => Cylinder(r, 60, new Point3D(16, -30, -9), Direction3D.UnitY);
        Shape bent = Cut(Cut(Cut(Round(10), Round(8.4)), Box(-30, -40, -40, 18.5, 40, 40)), Box(0, -40, -40, 60, 40, -9));
        Shape Part(double side) => Cut(Cut(Box(-20, -14, -10, side, 14, 10), Box(17.5, -20, -4.5, 60, 20, -2.9)), bent);
        Shape part = One(Part(20));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Assert.Equal(3, picked.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(picked, by);
        if (!right)
        {
            Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)} for {Volume(Part(20 + by))}");
            return;
        }
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(20 + by)), Volume(made.Value.Shape), 4);
    }

    // A slot in a block, closed at one end and wider below a step, its upper side drafted steeply about half its height: the slot's end is carried on with it. It was
    // refused, since the lower part's side, carried on up, shut off what lies past it; 0.13.1 makes it. By hand: as much is added below as is taken away above
    [Theory]
    [InlineData(20.0)]
    [InlineData(45.79)]
    public void A_stepped_slots_upper_side_drafted_steeply_carries_the_slots_end_on(double degrees)
    {
        Shape part = One(Cut(Cut(Box(-50, -15, -9, 50, 15, 13), Box(-2, -13, 0, 1.5, 40, 9)), Box(-1.5, -13, 8, 1, 40, 40)));
        Face side = Assert.Single(On<PlaneSurface>(part), static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 1) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = Drafted(part, [side], degrees, 11);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(part), Volume(made.Value.Shape), 5);
    }

    // A hole along a block's side breaks it in two, and the side is drafted with the two beside it past where the hole's wall turns back: past there the hole is
    // closed and bounds nothing. It was read as open, all the way to the block's corner, and the draft refused; 0.13.1 makes it
    [Theory]
    [InlineData(-12.0, 8.0, -20.0)]
    [InlineData(-25.0, 25.0, 12.0)]
    [InlineData(7.0, 9.0, -13.0)]
    public void A_hole_along_a_drafted_side_is_closed_where_its_wall_turns_back(double side, double back, double front)
    {
        Shape Part(double x, double y1, double y0)
        {
            Shape block = Box(-20, -60, -10, 60, 60, 10);
            foreach ((Point3D at, Vector3D way) in new[] { (new Point3D(20, 0, 0), new Vector3D(1, 0, x)), (new Point3D(0, 14, 0), new Vector3D(0, 1, y1)), (new Point3D(0, -14, 0), new Vector3D(0, -1, y0)) })
            {
                block = Cut(block, Beyond(at, way));
            }
            return Cut(block, Cylinder(1.2, 120, new Point3D(19.6, -60, 1.2), Direction3D.UnitY));
        }
        Shape part = One(Part(0, 0, 0));
        (Face, Angle)[] picked = [.. On<PlaneSurface>(part).Select(static f => (Face: f, At: f.AllVertices().Select(static v => v.Point).ToArray()))
            .Select(f => (f.Face, Lean: f.At.All(static p => Math.Abs(p.X - 20) < 1e-6) ? side : f.At.All(static p => Math.Abs(p.Y - 14) < 1e-6) ? back : f.At.All(static p => Math.Abs(p.Y + 14) < 1e-6) ? front : 0))
            .Where(static f => f.Lean != 0).Select(static f => (f.Face, Angle.FromDegrees(f.Lean)))];
        Assert.Equal(4, picked.Length);
        Result<ShapeWithHistory<Shape>> made = part.Draft(picked, Direction3D.UnitZ, new Plane3D(Point3D.Origin, Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double Tan(double degrees) => Math.Tan(degrees * Math.PI / 180);
        Assert.Equal(Volume(Part(Tan(side), Tan(back), Tan(front))), Volume(made.Value.Shape), 4);
    }

    // A block's side with one slot between two arcs, drafted out: the slot comes out of the new side well before its arcs turn back, but the side's top is further
    // out than that. The upper arc, read all round or as open past there, took a bite out of the top edge, 91.1 of 24234, valid and with nothing said; 0.13.1 makes it
    [Theory]
    [InlineData(-20.0)]
    [InlineData(-10.0)]
    public void A_bent_slots_wall_doesnt_come_round_again_at_the_top_of_a_drafted_side(double degrees)
    {
        double tan = Math.Tan(-degrees * Math.PI / 180);
        Shape Round(double r) => Cylinder(r, 60, new Point3D(20, -30, 6), Direction3D.UnitY);
        Shape bent = Cut(Cut(Cut(Round(7.75), Round(6.25)), Box(-30, -40, -40, 19, 40, 40)), Box(0, -40, 6, 60, 40, 40));
        Shape Part(double lean) => Cut(Cut(Box(-20, -14, -10, 60, 14, 10), Beyond(new Point3D(20, 0, -10), new Vector3D(1, 0, -lean))), bent);
        Shape part = One(Part(0));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Assert.Equal(2, picked.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, degrees, -10);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(tan)), Volume(made.Value.Shape), 4);
    }

    // A block's side with one slot between two arcs that bend down and out of the block's bottom before the new side: what is left would be two solids. It came out
    // 0.65 below the bottom, 26444.6 for 26475.2, valid and with nothing said; 0.13.1 refuses it
    [Fact]
    public void A_side_with_a_bent_slot_doesnt_come_out_below_the_blocks_bottom()
    {
        // (the slot's middle goes through (20, -9.47) at a slope of -0.37, 6.97 in radius)
        double turn = Math.Atan(0.37);
        Point3D centre = new(20 - 6.97 * Math.Sin(turn), -30, -9.47 - 6.97 * Math.Cos(turn));
        Shape bent = Cut(Cut(Cylinder(6.97 + 0.535, 60, centre, Direction3D.UnitY), Cylinder(6.97 - 0.535, 60, centre, Direction3D.UnitY)), Box(-30, -40, -40, 17.28, 40, 40));
        Shape part = One(Cut(Box(-20, -14, -10, 20, 14, 10), bent));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(picked, 7.67);
        Assert.True(made.IsFailure || made.Value.Shape.Bounds(optimal: true).Value.Minimum.Z > -10.001, made.IsFailure ? "" : $"down to {made.Value.Shape.Bounds(optimal: true).Value.Minimum.Z}");
        Assert.True(made.IsFailure);
    }

    // Two pockets that lie over each other in the side, their walls aslant, so that one's side comes past the other's in what the draft adds: the draft's own way
    // makes it, as in 0.13.1, and which of the two ends the hollow there isn't certain enough to refuse it by. (With a bent slot beside them too, one of 231
    // such parts 0.13.1 makes right.)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_drafted_side_with_two_pockets_over_each_other_is_made_as_before(bool slot)
    {
        const double slope = 0.3, radius = 12.2, wide = 1.27;
        double e = radius / Math.Sqrt(1 + slope * slope);
        Point3D centre = new(20 + slope * e, -60, 3.63 + e);
        Shape bent = Cut(Cylinder(radius + wide / 2, 120, centre, Direction3D.UnitY), Cylinder(radius - wide / 2, 120, centre, Direction3D.UnitY));
        bent = Cut(Cut(Cut(Cut(bent, Box(-90, -90, -90, 20 - 1.39, 90, 90)), Box(-90, -90, -90, 90, 2.76, 90)), Box(-90, 5.47, -90, 90, 90, 90)), Box(-90, -90, centre.Z, 90, 90, 90));
        Shape Pocket(double y, double hy, double z, double hz, double deep, double g, double k)
        {
            Shape box = Box(20 - deep, -90, -90, 70, 90, 90);
            foreach ((Point3D at, Vector3D away) in new[] { (new Point3D(20, y, z + hz), new Vector3D(-k, 0, 1)), (new Point3D(20, y, z - hz), new Vector3D(k, 0, -1)), (new Point3D(20, y + hy, z), new Vector3D(-g, 1, 0)), (new Point3D(20, y - hy, z), new Vector3D(g, -1, 0)) })
            {
                box = Cut(box, Beyond(at, away));
            }
            return box;
        }
        double tan = Math.Tan(13.5 * Math.PI / 180);
        Shape Part(double lean)
        {
            Shape block = Cut(Box(-20, -14, -10, 60, 14, 10), Beyond(new Point3D(20, 0, 0), new Vector3D(1, 0, -lean)));
            return Cut(Cut(slot ? Cut(block, bent) : block, Pocket(-3, 0.72, 5.52, 0.7, 2.68, 0, -0.71)), Pocket(-2.84, 1.3, 5.9, 0.99, 2.39, 0.29, 0));
        }
        Shape part = One(Part(0));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, -13.5, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(tan)), Volume(made.Value.Shape), 4);
    }

    // A boss on a plate with one hole that leans a little, its side drafted. The hole's cylinder, carried on through the boss, comes out on the far side, and the
    // boss was refused for what isn't there; 0.13.1 makes it. The second hole's sizes are round ones, and were right all along
    [Theory]
    [InlineData(9.64, -3.51, 45.47, 11.43, 1.35, 0.25, 0.08, 1.62)]
    [InlineData(10, -3, 45, 11, 1.5, 0.25, 0.1, 1.5)]
    public void A_boss_with_one_leaning_hole_is_drafted(double radius, double degrees, double around, double height, double r, double aside, double up, double deep)
    {
        double turn = around * Math.PI / 180, tan = Math.Tan(-degrees * Math.PI / 180), long1 = Math.Sqrt(1 + aside * aside + up * up);
        Vector3D Round(double x, double y, double z) => new(x * Math.Cos(turn) - y * Math.Sin(turn), x * Math.Sin(turn) + y * Math.Cos(turn), z);
        Vector3D along = Round(1 / long1, aside / long1, up / long1), from = Round(radius - deep, -deep * aside, height - deep * up);
        Shape hole = Cylinder(r, 60, new Point3D(from.X, from.Y, from.Z), new Direction3D(along));
        Shape Part(double lean)
        {
            Shape boss = lean == 0 ? Cylinder(radius, 20, new Point3D(0, 0, 0), Direction3D.UnitZ) : Cone(radius - 10 * lean, radius + 10 * lean, 0, 20);
            return One(Box(-20, -20, -5, 20, 20, 0).Fuse(Cut(boss, hole)).Value.Shape);
        }
        Shape part = Part(0);
        Face[] picked = [.. part.AllFaces().Where(f => f.TryGetSurface(out Surface? own) && own is CylindricalSurface c && Math.Abs(c.Radius - radius) < 1e-9)];
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, degrees, 10);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double one = Volume(Part(tan)), other = Volume(Part(-tan)), got = Volume(made.Value.Shape);
        Assert.True(Math.Min(Math.Abs(got - one), Math.Abs(got - other)) < 1e-4 * 5, $"{got} for {one} or {other}");
    }

    // A block's side with a bent slot in part of it and a hole along it that breaks the slot, drafted out: the slot's circle, carried on, comes back to the new side
    // near the block's bottom, and took that edge off right along the block, 22369.68 for 22395.86, valid and with nothing said; 0.13.1 refuses it
    [Fact]
    public void A_bent_slots_circle_doesnt_take_the_edge_off_the_bottom_of_a_drafted_side()
    {
        const double slope = 0.58, radius = 10.57, wide = 1.73;
        double e = radius / Math.Sqrt(1 + slope * slope), tan = Math.Tan(23.08 * Math.PI / 180);
        Point3D centre = new(20 - slope * e, -60, 4.32 - e);
        Shape bent = Cut(Cylinder(radius + wide / 2, 120, centre, Direction3D.UnitY), Cylinder(radius - wide / 2, 120, centre, Direction3D.UnitY));
        bent = Cut(Cut(Cut(Cut(bent, Box(-90, -90, -90, 20 - 2.92, 90, 90)), Box(-90, -90, -90, 90, -2.46, 90)), Box(-90, 1, -90, 90, 90, 90)), Box(-90, -90, -90, 90, 90, centre.Z));
        Shape hole = Cylinder(1.69, 120, new Point3D(20.65, -60, 6.85), Direction3D.UnitY);
        Shape part = One(Cut(Cut(Box(-20, -14, -10, 20, 14, 10), bent), hole));
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, 23.08, 0);
        if (made.IsSuccess)
        {
            // (the bottom reaches the new side right along)
            Assert.Equal(20 + 10 * tan, made.Value.Shape.Bounds(optimal: true).Value.Maximum.X, 5);
        }
    }

    // A slot down into a hollow, a round bar along the slot's wall, half sunk in it and level with the hollow's ceiling; the wall drafted out behind the bar. A foot of what
    // the wall passes, 0.22 wide, was left under the bar, 0.219 of 42,307, valid and with nothing said; 0.13.1 refuses it
    [Theory]
    [InlineData(-13.97)]
    [InlineData(13.97)]
    public void Nothing_is_left_behind_a_round_bar_along_a_drafted_slot_wall(double degrees)
    {
        double tan = Math.Tan(13.97 * Math.PI / 180);
        Shape Part(double lean)
        {
            Shape slot = Cut(Box(-3.507, -13.564, -0.0, 5, 10.341, 9), Beyond(new Point3D(0.503, 0, 2.05), new Vector3D(1, 0, lean)));
            Shape block = Cut(Cut(Box(-50, -15, -10.593, 50, 15, 5.399), Box(-17.903, -15, -5.593, 13.077, 15, 0)), slot);
            return One(block.Fuse(Cylinder(1.125, 15 - 1.535, new Point3D(-0.049, 1.535, 0.749), Direction3D.UnitY)).Value.Shape);
        }
        Shape part = Part(0);
        Face[] picked = [.. On<PlaneSurface>(part).Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b && Math.Abs(b.Minimum.X - 0.503) < 1e-6 && Math.Abs(b.Maximum.X - 0.503) < 1e-6)];
        Assert.NotEmpty(picked);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, degrees, 2.05);
        if (made.IsSuccess)
        {
            double got = Volume(made.Value.Shape), one = Volume(Part(tan)), other = Volume(Part(-tan));
            Assert.True(Math.Min(Math.Abs(got - one), Math.Abs(got - other)) < 1e-3, $"{got} for {one} or {other}");
        }
    }

    // Three pockets over each other in a side, two of them with a leaning wall, the side moved out: the other ways make it, as in 0.13.1, and it was refused for
    // what a wall that isn't there would have left out
    [Fact]
    public void A_side_with_three_pockets_over_each_other_is_moved_as_before()
    {
        Shape Pocket(double y, double hy, double z, double hz, double deep, double e, double g)
        {
            Shape box = Box(20 - deep, -90, -90, 70, 90, 90);
            foreach ((Point3D at, Vector3D away) in new[] { (new Point3D(20, y, z + hz), new Vector3D(-g, 0, 1)), (new Point3D(20, y, z - hz), new Vector3D(g, 0, -1)), (new Point3D(20, y + hy, z), new Vector3D(-e, 1, 0)), (new Point3D(20, y - hy, z), new Vector3D(e, -1, 0)) })
            {
                box = Cut(box, Beyond(at, away));
            }
            return box;
        }
        Shape Part(double by) => One(Cut(Cut(Cut(Box(-20, -14, -10, 20 + by, 14, 10), Pocket(0.46, 2.18, 2.5, 2.4, 3.44, 0, 0.18)), Pocket(-1.62, 1.58, 4.33, 1.62, 3.56, 0.18, 0)), Pocket(3.22, 1.42, 1.16, 1.08, 2.72, 0, -0.02)));
        Shape part = Part(0);
        Face[] picked = [.. part.AllFaces().Where(static f => ((Shape)f).Bounds(optimal: true).Value.Minimum.X > 20 - 1e-6)];
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(picked, 2.06);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(2.06)), Volume(made.Value.Shape), 4);
    }

    // A slot in two widths with a slanted side at its top, down into a hollow, its lower sides drafted: right in 0.13.1, and refused since review 6 as filling a hollow.
    // The slanted side and the upright one meet at less than 90 degrees, and a place just off the one there is behind the other: it never was empty
    [Fact]
    public void A_slot_with_a_sharp_corner_at_its_top_is_drafted_as_before()
    {
        double tan = Math.Tan(20 * Math.PI / 180);
        Shape Part(double lean)
        {
            Shape low = Cut(Cut(Box(-30, -40, 0, 30, 40, 13), Beyond(new Point3D(0, 0, 13), new Vector3D(1, 0, lean))), Beyond(new Point3D(-4, 0, 13), new Vector3D(-1, 0, lean)));
            Shape high = Cut(Box(-3.2, -40, 13, 9, 40, 17), Beyond(new Point3D(-3.2, 0, 17), new Vector3D(0.81, 0, 0.587)));
            Shape top = Cut(Box(-30, -40, 0, 30, 40, 17), Beyond(new Point3D(-3.2, 0, 17), new Vector3D(0.81, 0, 0.587)));
            return One(Cut(Cut(Cut(Box(-50, -15, -12, 50, 15, 22), Box(-15, -40, -7, 13, 40, 0)), Cut(low, Cut(Box(-60, -60, -60, 60, 60, 60), top))), high));
        }
        Shape part = Part(0);
        Face[] picked = [.. On<PlaneSurface>(part).Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b && b.Maximum.X - b.Minimum.X < 1e-6 && (Math.Abs(b.Minimum.X) < 1e-6 || Math.Abs(b.Minimum.X + 4) < 1e-6))];
        Assert.Equal(2, picked.Length);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, picked, -20, 13);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        double got = Volume(made.Value.Shape), one = Volume(Part(tan)), other = Volume(Part(-tan));
        Assert.True(Math.Min(Math.Abs(got - one), Math.Abs(got - other)) < 1e-3, $"{got} for {one} or {other}");
    }

    // A block's side with a round post on it, drafted out about its top so that its foot goes out past the post's end: the post's end is no bound to it (right in 0.13.1)
    [Fact]
    public void A_side_is_drafted_out_past_the_end_of_a_round_post_on_it()
    {
        double tan = Math.Tan(20 * Math.PI / 180);
        Shape Part(double lean) => One(Cut(Box(-20, -14, -10, 60, 14, 10), Beyond(new Point3D(20, 0, 10), new Vector3D(1, 0, lean))).Fuse(Cylinder(2, 10, new Point3D(12.2, 1.6, 5.3), Direction3D.UnitX)).Value.Shape);
        Shape part = Part(0);
        Face[] picked = [.. On<PlaneSurface>(part).Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b && b.Minimum.X > 20 - 1e-6 && b.Maximum.X < 20 + 1e-6)];
        Assert.Single(picked);
        double[] got = [.. new[] { 20.0, -20.0 }.Select(d => Drafted(part, picked, d, 10)).Where(static m => m.IsSuccess).Select(static m => Volume(m.Value.Shape))];
        Assert.Contains(got, v => Math.Abs(v - Volume(Part(tan))) < 1e-3);
    }

    // A block's side with a leaning three-sided pad on it, drafted about a plane just above the pad's lowest corner: the side goes in below the plane and out
    // above it. Below it the pad's faces are made longer with nothing added, and nothing the move adds can end them there: asked there all the same, they
    // were taken to end at the solid's own skin, and with a round pin with a domed end beside the pad the draft was refused (right on 066ecbb4c).
    // The pad's part by the volume of the solid its planes bound
    [Theory]
    [InlineData(false, 24102.206230)]
    [InlineData(true, 24103.502444)]
    public void A_side_drafted_about_just_above_a_pads_lowest_corner_leaves_the_pad_whole(bool pin, double volume)
    {
        Shape pad = Box(5, -40, -40, 40, 40, 40);
        foreach ((Vector3D way, double at) in new (Vector3D, double)[]
                 {
                     (new(-0.3013079191370143, -0.24688586571063936, 0.9210108073077268), -5.679348938161484),
                     (new(0, -0.7070338839628802, -0.7071796708958513), 9.974680115877462),
                     (new(0.12581378299074414, 0.958276923231033, -0.25666365230087246), -3.1464452519504347),
                     (new(0.9941631609560198, -0.10788702145269997, 0), 21.258304874340325),
                     (new(0.988576237842302, 0, -0.15072167055058927), 20.81663497671386),
                 })
        {
            pad = Cut(pad, Beyond(new Point3D(0, 0, 0) + way * at, way));
        }
        Shape part = Box(-20, -15, -10, 20, 15, 10).Fuse(pad).Value.Shape;
        if (pin)
        {
            Point3D end = new(19.473070110770053, 7.242149167266106, 4.16763972496882);
            Vector3D along = new(0.8667374710214127, -0.04559568333338891, 0.4966761419564737);
            const double r = 1.384726056356321;
            part = part.Fuse(Cylinder(r, 8, end - along * 8, new Direction3D(along))).Value.Shape.Fuse(Solid.Sphere(r, new Frame3D(end, new Direction3D(along))).Value.Shape).Value.Shape;
        }
        part = One(part);
        Face[] side = [.. On<PlaneSurface>(part).Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b && b.Minimum.X > 20 - 1e-6 && b.Maximum.X < 20 + 1e-6)];
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.Draft(side, -Direction3D.UnitZ, Angle.FromRadians(Math.Atan(0.02530246049367725)), new Plane3D(new Point3D(0, 0, -6.45592096795138), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(volume, Volume(made.Value.Shape), 5);
    }

    // A shaft with one five-sided pocket in its side, the side drafted or moved out: a place beside the pocket, past one of its walls, was taken for one in it, as
    // that was asked from the nearest edge, the shaft's end, and not from the pocket's own (right in 0.13.1). Volumes from the areas of slices, added up along the shaft
    [Fact]
    public void A_shaft_with_a_five_sided_pocket_is_drafted_wider() => Pocketed(
        [
            new(0.9102792585726028, -0.37318652525753016, -0.179230267473782), new(0.3384743824758941, 0.3463100979783199, -0.8749310878268122),
            new(-0.7564885892317146, -0.20112493625225605, -0.6223132445800397), new(-0.4598104334404802, 0.7002499393182852, 0.5460992471923175),
            new(0.4666200192943666, 0.07933221028530496, 0.8808928186816903),
        ], [-2.158122837931467, 7.800435021480794, -11.017355430134682, 8.833704379186422, 3.295729922579163], 0, 25124.312644,
        static (part, side) => part.Draft(side, -Direction3D.UnitZ, Angle.FromRadians(-Math.Atan(0.37365936481385875)), new Plane3D(new Point3D(0, 0, 8.256868804458932), Direction3D.UnitZ)), 33732.144180);

    [Fact]
    public void A_tapered_shaft_with_a_five_sided_pocket_is_moved_out() => Pocketed(
        [
            new(0.5577863680356159, -0.570078195011397, 0.6032289940032594), new(0.3773314962551401, -0.8750821061446391, -0.3030713603086237),
            new(0.6395783905359337, -0.5229179235127183, -0.5634681247671529), new(0.9236995458595283, 0.26320431992754023, -0.2783929506118685),
            new(0.877202646432627, 0.24471832516618022, 0.41307197728659295),
        ], [16.575854015362182, 15.832808829754775, 14.438293219914133, 9.061096198803535, 10.234902171169692], 0.019862205334874972, 25131.744224,
        static (part, side) => part.OffsetFaces(side, 2.5418), 31853.609789);

    // The same pocket opening into a ring groove: let through as beside the pocket, the side moved out cut a wedge out of the shaft on the groove's other side, past the
    // pocket's own wall, 30651.907756 for 30654.075903, valid and with nothing said. Refused, as in 0.13.1
    [Fact]
    public void A_shaft_whose_pocket_opens_into_a_ring_groove_isnt_cut_past_the_groove()
    {
        Shape part = One(Cut(Cut(Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ), Walled(
        [
            (new(-0.591717457336068, -0.5750424773322323, -0.5649748666510287), -16.464112232649665),
            (new(-0.8844197153488607, -0.3023636450964779, 0.3554968259017393), -15.56019312326737),
            (new(-0.607033753202009, -0.5629448822317255, 0.5608948939352107), -14.539189613976152),
            (new(0.11610570867408344, -0.9469313421079513, 0.29973404502479084), -8.798084326988771),
            (new(0.18069435710422072, -0.9230070421162281, -0.3397168666912848), -9.818081497482822),
        ])),
            Turned([new(16.49814464175056, 0, 2.72410160691017), new(16.49814464175056, 0, -2.176388000022833), new(24.154606516240968, 0, -2.9861928825520954)])));
        Assert.Equal(23625.2539, Volume(part), 3);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Outer(part), 2.903284012760633);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Contains("fill part of a hollow", made.Error!.Message, StringComparison.Ordinal);
    }

    // Two that are let through and right: a groove beside such a pocket, the side drafted, and a shaft that stands on a slab, moved out. Volumes from the part built anew
    // and from the lengths of rays from the axis, added up
    [Fact]
    public void A_shaft_with_a_groove_beside_its_five_sided_pocket_is_drafted()
    {
        Shape part = One(Cut(Cut(Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ), Walled(
        [
            (new(-0.6799733055799893, 0.7012100247858675, 0.21433806203851263), 2.3198743767401506),
            (new(-0.44964917913415464, -0.23311044515994817, 0.8622500426566019), -7.3201120148737235),
            (new(0.7701180022073312, -0.10937084657763604, 0.6284554722453137), 10.36228328658016),
            (new(0.21153485017916138, -0.8198576270405531, -0.5320587171949287), -8.349741285579821),
            (new(-0.449865685905341, 0.06189025152008811, -0.8909491912627214), -3.751371734007538),
        ])),
            Turned([new(18.21520320662074, 0, 4.7739517356523), new(18.21520320662074, 0, 2.307745776594678), new(24.888457685912087, 0, 5.069040662587701)])));
        Assert.Equal(24662.4781, Volume(part), 3);
        Result<ShapeWithHistory<Shape>> made = part.Draft(Outer(part), Direction3D.UnitZ, Angle.FromRadians(-Math.Atan(-0.739660719210401)), new Plane3D(new Point3D(0, 0, 3.2640739592090604), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(32326.914666, Volume(made.Value.Shape), 3);
    }

    [Fact]
    public void A_shaft_on_a_slab_with_a_five_sided_pocket_is_moved_out()
    {
        Shape part = One(Cut(Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ), Walled(
        [
            (new(0.5636146770520253, -0.5084208403826503, -0.6510351333654282), -16.64364332335175),
            (new(0.4863766206294113, -0.8201179086707484, 0.3014040457303642), -16.19731454422625),
            (new(0.7027036242403828, -0.41461317811432336, 0.5781898728042296), -13.914148810309122),
            (new(0.9051131183788647, 0.27970580155930597, 0.3202107236064304), -8.420012298428096),
            (new(0.848840261503366, 0.35311954615690205, -0.39341682294080993), -10.588215559807571),
        ])).Fuse(Box(-45, -45, -16, 45, 45, -10)).Value.Shape);
        Assert.Equal(73732.4360, Volume(part), 3);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Outer(part), 4.03047679142583);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(84711.690591, Volume(made.Value.Shape), 3);
    }

    // The same with a ball's hollow in a slab, or a ring's, and a rib across it: the rib's side moved in part of the way across, the filling stayed and the slab's top was
    // carried on over it, 32020.516 for 32013.864 with this ball, valid and with nothing said. Refused, as in 0.13.1. Where the side stops short of the hollow, the rib
    // alone is cut
    [Theory]
    [InlineData(false, -0.1314, -3.581, true)]
    [InlineData(true, -0.1314, -3.581, true)]
    [InlineData(false, 4, -3.581, false)]
    [InlineData(true, 4, -3.581, false)]
    public void A_rib_across_a_ball_or_ring_hollow_doesnt_leave_its_filling_behind(bool ring, double side, double by, bool refused)
    {
        var at = new Frame3D(new Point3D(-2.85366, 1.92344, ring ? 0 : 0.19013), Direction3D.UnitZ);
        Shape slab = Cut(Box(-20, -20, -20, 20, 20, 0), ring ? Solid.Torus(1.7, 0.6, at).Value.Shape : Solid.Sphere(1.746444, at).Value.Shape);
        Shape Ribbed(double to) => slab.Fuse(Box(-4.9648, -0.1818, -1.3268, to, 2.9107, 5.6425)).Value.Shape;
        Shape part = One(Ribbed(side));
        Face[] moved = [.. On<PlaneSurface>(part).Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - side) < 1e-6))];
        Assert.NotEmpty(moved);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(moved, by);
        Assert.True(refused == made.IsFailure, made.IsFailure ? made.Error!.Message : $"made {Volume(made.Value.Shape)}, right {Volume(Ribbed(side + by))}");
        if (refused)
        {
            Assert.Contains("leave what fills a hollow", made.Error!.Message, StringComparison.Ordinal);
        }
        else
        {
            Assert.Equal(Volume(Ribbed(side + by)), Volume(made.Value.Shape), 3);
        }
    }

    // The same where the hollow is seen only past the rib's other side (two balls that open into each other, 31928.490 made for 31890.637), where its filling shows as a
    // sliver along the moved side (a drum, 25127.453 for 25126.758), and where it lies wholly under the slab's top, seen from inside the hollow. Refused, as in 0.13.1
    [Theory]
    [InlineData("two balls")]
    [InlineData("drum")]
    [InlineData("under the top")]
    [InlineData("hole under crossing ribs")]
    public void A_rib_over_a_ball_hollow_doesnt_leave_its_filling_where_it_hardly_shows(string kind)
    {
        Shape Ball(double x, double y, double z, double r) => Solid.Sphere(r, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value.Shape;
        Shape slab = Box(-20, -20, -20, 20, 20, 0);
        (Shape on, double side, double by, Func<double, Shape> rib) = kind switch
        {
            "two balls" => (Cut(Cut(slab, Ball(1.327786, -0.226252, -1.482005, 3.111601)), Ball(5.671822, -0.714153, -0.109621, 3.446118)), 5.5074, -4.764628,
                            static to => Box(-0.5301, -5.6412, -2.9736, to, 3.3963, 4.3913)),
            "drum" => (Cut(Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ), Ball(18.654477, -1.746595, 1.326765, 2.769496)), 1.2152, -0.592847,
                       static to => Box(18.3976, -5.9347, 0.7432, 21.0788, to, 5.8697)),
            "hole under crossing ribs" => (Cut(slab, Cylinder(2.633, 40, new Point3D(-1.198, 1.257, -30), Direction3D.UnitZ)).Fuse(Box(-9, -0.63, -4.77, 9, 1.236, 5)).Value.Shape, 2.16, -2.51559,
                                           static to => Box(-2.075, -9, -4.77, to, 9, 4)),
            _ => (Cut(slab, Ball(0, 0, -1.1, 2.2)), 2.9, -0.9, (Func<double, Shape>)(static to => Box(-5, 0.25, -2, to, 5.4, 3))),
        };
        Shape part = One(on.Fuse(rib(side)).Value.Shape);
        Face[] moved = [.. On<PlaneSurface>(part).Where(f => f.AllVertices().All(v => Math.Abs((kind == "drum" ? v.Point.Y : v.Point.X) - side) < 1e-6))];
        Assert.NotEmpty(moved);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(moved, by);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}, right {Volume(on.Fuse(rib(side + by)).Value.Shape)}");
        Assert.Contains("leave what fills a hollow", made.Error!.Message, StringComparison.Ordinal);
    }

    // What else stands in a round tray, a rib across the one moved in or a post it has half in it, isn't what that rib left there
    [Theory]
    [InlineData("rib across")]
    [InlineData("post half in it")]
    public void A_rib_in_a_round_tray_is_moved_in_beside_what_else_stands_there(string kind)
    {
        Shape round = Cylinder(10.4, 40, new Point3D(0, 0, -5.4), Direction3D.UnitZ), tray = Cut(Box(-20, -20, -20, 20, 20, 0), round);
        Shape In(Shape s) => s.Intersect(round).Value.Shape;
        Shape Made(double to) => One(tray.Fuse(In(Box(-4.4, -5, -5.4, to, 6, -3.6))).Value.Shape
            .Fuse(kind == "rib across" ? In(Box(-20, -1.2, -5.4, 20, 3.5, -1.2)) : Cylinder(0.9, 1.8, new Point3D(-0.4, 4, -5.4), Direction3D.UnitZ)).Value.Shape);
        Shape part = Made(0.1);
        Face[] moved = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 0.1) < 1e-6))];
        Assert.NotEmpty(moved);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(moved, -0.9);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Made(-0.8)), Volume(made.Value.Shape), 2);
    }

    // A pocket with four walls that all show under the rib that lies over its one half. The rib's side, past the pocket, moved in over it left 59.74 of the rib in there
    [Fact]
    public void A_rib_over_half_a_flat_sided_pocket_doesnt_leave_its_filling_there()
    {
        (double X, double Y, double Z, double At)[] walls = [(-0.8215360249803704, 0.5490959905795446, -0.15353225325292746, 1.1408739952653182), (-0.39572109328559296, -0.8688146954805968, 0.29760013650167083, -0.0828415754858185),
            (0.7968940191263597, -0.6041191292126389, 0, 3.4309912521944645), (0.5852704958826854, 0.8005016497796633, -0.12905640375151065, 5.072264463412637)];
        Shape pocket = walls.Aggregate(Box(-15, -15, -7.900439260946791, 15, 15, 5), static (left, w) => Cut(left, Beyond(Point3D.Origin + new Vector3D(w.X, w.Y, w.Z) * w.At, new Vector3D(w.X, w.Y, w.Z))));
        Shape on = Cut(Box(-20, -20, -20, 20, 20, 0), pocket);
        Shape part = Ribbed(6.2452);
        Face side = On<PlaneSurface>(part).Single(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - 6.2452) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], -4.237967);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}, right {Volume(Ribbed(6.2452 - 4.237967))}");
        Assert.Contains("leave what fills a hollow", made.Error!.Message, StringComparison.Ordinal);

        Shape Ribbed(double to) => One(on.Fuse(Box(0.0748, -4.1605, -4.5198, to, 6.2099, 2.3089)).Value.Shape);
    }

    // Everyday parts with hollows that open into each other, a face beside them moved out: each hollow goes on from its own mouth only. A hole's cylinder carried on
    // through what it opens into comes out on the part's other side too, where there's no hole. Volumes from the part made with the face there to begin with
    [Theory]
    [InlineData("tube, oil hole", 1, 0.5)]
    [InlineData("tube, oil hole", 2, 5)]
    [InlineData("tube, leaning oil hole", 1, 2)]
    [InlineData("tube, two oil holes", 4, 0.5)]
    [InlineData("tube, oil hole into a groove", 2, 2)]
    [InlineData("shaft, cross hole into an axial one", 2, 2)]
    [InlineData("shaft, keyseat into a groove", 2, 2)]
    [InlineData("block, pocket with a leaning hole", 1, 0.5)]
    [InlineData("block, pocket with a leaning hole", 2, 5)]
    [InlineData("block, pocket with a steep hole", 1, 2)]
    [InlineData("block, two holes in a V", 2, 2)]
    [InlineData("block, crossed slots", 2, 2)]
    public void A_face_beside_hollows_that_open_into_each_other_is_moved_out(string kind, double r, double by)
    {
        Shape Tube(double d) => Cut(Cylinder(20 + d, 40, Point3D.Origin, Direction3D.UnitZ), Cylinder(10, 40, Point3D.Origin, Direction3D.UnitZ));
        Shape Shaft(double d) => Cylinder(20 + d, 40, Point3D.Origin, Direction3D.UnitZ);
        Shape Block(double d) => Box(-60, -20, -30, 40, 20, d);
        Shape Pocketed(double d) => Cut(Block(d), Box(-8, -8, -12, 8, 8, 60));
        Shape Hole(double x, double z, double length, double wayX, double wayY, double wayZ) => Cylinder(r, length, new Point3D(x, 0, z), new Direction3D(wayX, wayY, wayZ));
        Shape Made(double d) => kind switch
        {
            "tube, oil hole" => Cut(Tube(d), Hole(0, 17, 40, 1, 0, 0)),
            "tube, leaning oil hole" => Cut(Tube(d), Hole(0, 20, 60, 1, 0, 0.2)),
            "tube, two oil holes" => Cut(Cut(Tube(d), Hole(0, 12, 40, 1, 0, 0)), Hole(0, 27, 40, 0.3, 1, 0)),
            "tube, oil hole into a groove" => Cut(Cut(Tube(d), Cylinder(13, 4, new Point3D(0, 0, 15), Direction3D.UnitZ)), Hole(0, 17, 40, 1, 0, 0)),
            "shaft, cross hole into an axial one" => Cut(Cut(Shaft(d), Cylinder(5, 25, Point3D.Origin, Direction3D.UnitZ)), Hole(0, 15, 60, 1, 0, 0)),
            "shaft, keyseat into a groove" => Cut(Cut(Shaft(d), Cut(Cylinder(60, 4, new Point3D(0, 0, 25), Direction3D.UnitZ), Cylinder(16, 4, new Point3D(0, 0, 25), Direction3D.UnitZ))), Box(17, -r, -1, 60, r, 27)),
            "block, pocket with a leaning hole" => Cut(Pocketed(d), Hole(0, -6, 30, 1, 0, -0.3)),
            "block, pocket with a steep hole" => Cut(Pocketed(d), Hole(-2, -8, 25, 1, 0, -0.6)),
            "block, two holes in a V" => Cut(Cut(Block(d), Hole(0, -15, 80, 1, 0, 1)), Hole(0, -15, 80, -1, 0, 1)),
            _ => Cut(Cut(Block(d), Box(-r, -21, -6, r, 21, 60)), Box(-61, -r, -9, 41, r, 60)),
        };
        Shape part = One(Made(0));
        Face[] moved = kind.StartsWith("block", StringComparison.Ordinal) ? [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z) < 1e-6))] : Outer(part);
        Assert.NotEmpty(moved);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(moved, by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Made(by)), Volume(made.Value.Shape), 2);
    }

    // What lies behind all of some planes, n . p <= at
    private static Shape Walled((Vector3D Way, double At)[] walls) =>
        walls.Aggregate(Box(-60, -60, -60, 60, 60, 60), static (s, w) => Cut(s, Beyond(new Point3D(0, 0, 0) + w.Way * w.At, w.Way)));

    private static Shape Turned(Point3D[] profile) =>
        Face.FromWire(Wire.Polygon(profile, closed: true).Value).Value.Revolve(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitZ)).Value.Shape;

    private static Face[] Outer(Shape s) => [.. On<CylindricalSurface>(s).Where(static f => f.TryGetSurface(out Surface? own) && Math.Abs(((CylindricalSurface)own).Radius - 20) < 1e-6)];

    private static void Pocketed(Vector3D[] ways, double[] at, double slope, double before, Func<Shape, Face[], Result<ShapeWithHistory<Shape>>> move, double after)
    {
        Shape pocket = Box(-60, -60, -60, 60, 60, 60);
        for (int i = 0; i < ways.Length; i++)
        {
            pocket = Cut(pocket, Beyond(new Point3D(0, 0, 0) + ways[i] * at[i], -ways[i]));
        }
        Shape part = One(Cut(slope == 0 ? Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ) : Cone(20 - 10 * slope, 20 + 10 * slope, -10, 10), pocket));
        Assert.Equal(before, Volume(part), 1e-3);
        Face[] side = slope == 0 ? On<CylindricalSurface>(part) : On<ConicalSurface>(part);
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = move(part, side);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(after, Volume(made.Value.Shape), 3);
    }

    // A drum with a hole that breaks out through its side, and a rib across the break-out that fills the hole for part of its height. The rib's side moved in part of
    // the way across the hole, the filling stayed and the drum's side was carried on across it, a wall the part never had: 52.9 of 7528.1 too much, valid and with
    // nothing said. Refused, as in 0.13.1. Where the side stops short of the hole, the rib alone is cut
    [Theory]
    [InlineData(-3.83, true)]
    [InlineData(-0.4, false)]
    public void A_rib_that_fills_a_broken_out_hole_isnt_left_in_it_behind_a_new_wall(double by, bool refused)
    {
        Shape part = One(Cut(Cylinder(14, 12, new Point3D(0, 0, -6), Direction3D.UnitZ), Cylinder(2.25, 40, new Point3D(10.8, -6.5, -20), Direction3D.UnitZ)).Fuse(Box(0, -9.3, 0.7, 15.25, -3.7, 5.2)).Value.Shape);
        Face[] side = [.. On<PlaneSurface>(part).Where(static f => ((Shape)f).Bounds(optimal: true).Value is var b && b.Maximum.Y < -9.3 + 1e-6)];
        Assert.Single(side);
        double before = Volume(part);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, by);
        if (refused)
        {
            Assert.True(made.IsFailure);
            Assert.Contains("fills a hollow", made.Error!.Message, StringComparison.Ordinal);
            return;
        }
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        // (what goes: the rib from the drum's side out to its end, over the depth moved)
        static double Under(double y) => (y * Math.Sqrt(196 - y * y) + 196 * Math.Asin(y / 14)) / 2;
        double gone = 4.5 * (0.4 * 15.25 - (Under(9.3) - Under(8.9)));
        Assert.Equal(before - gone, Volume(made.Value.Shape), 4);
    }

    // A leaning side with two grooves, the narrow one leaning across the wide one on the way out and closing just past its far wall: the tip past that wall was filled,
    // 0.82 of 19207.87 too much, valid and with nothing said, as the space was asked about at four heights and the tip lay between two of them. Refused, as in 0.13.1
    [Fact]
    public void A_grooves_tip_past_the_groove_it_crosses_isnt_filled()
    {
        static double X(double z) => 30 - 0.302 * z;
        static Shape Groove((double Z, double Slope) low, (double Z, double Slope) high, double deep)
        {
            double floor = Math.Min(X(low.Z), X(high.Z)) - deep;
            Shape groove = Cut(Box(-90, -60, -90, 90, 60, 90), Beyond(new Point3D(floor, 0, 0), new Vector3D(-1, 0, 0)));
            groove = Cut(groove, Beyond(new Point3D(X(low.Z), 0, low.Z), new Vector3D(low.Slope, 0, -1)));
            return Cut(groove, Beyond(new Point3D(X(high.Z), 0, high.Z), new Vector3D(-high.Slope, 0, 1)));
        }
        Shape part = Cut(Box(-25, -8, -10, 60, 8, 10), Beyond(new Point3D(30, 0, 0), new Vector3D(1, 0, 0.302)));
        part = One(Cut(Cut(part, Groove((-2.32, 0.304), (2.675, 0), 4.5)), Groove((3.675, -0.7), (4.675, -0.8), 1.6)));
        Assert.Equal(17068.139, Volume(part), 1e-2);
        Face[] side = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X - X(v.Point.Z)) < 1e-6))];
        Assert.Equal(3, side.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, 8);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - 19207.86732) < 1e-3, made.IsSuccess ? $"{Volume(made.Value.Shape):F5}" : "");
    }

    // A shaft with a five-sided pocket that opens into a ring groove, the shaft's side moved out: the pocket was ended at the groove, and where it comes out past the groove's
    // far wall in what the side adds, that was filled (119.0 of 35,905.4 and 105.3 of 35,879.7 too much); or a wedge past the pocket's own wall was cut out there (0.5 of
    // 41,391.6 too little). Each valid and with nothing said; 0.13.1 refuses all three, and so does this. The volumes are of the solid made anew from the surfaces moved
    [Fact]
    public void A_pocket_that_comes_out_past_a_ring_groove_isnt_filled() => PocketedAndGrooved(
        [
            new(0.20330651651072007, -0.7762056146738869, -0.5968008914981694),
            new(-0.08925862708208891, -0.9494114617106388, 0.3010826694844601),
            new(0.31343805529925983, -0.763999235901645, 0.5639696383954731),
            new(0.9299350418974096, -0.2251377185076297, 0.29074701297939826),
            new(0.883782986641175, -0.2159106610097564, -0.4151026607791555),
        ], [-16.602685368867895, -15.79766146627501, -14.357027327082621, -9.175351965853785, -10.36568008440075],
        (3.8653974662839423, 0.18238345961197444), (6.395961608922091, -0.31418546816063364), 4.807096362024125, 0.1451207110169906, 23032.6312, 4.957034355847647, 35905.409973);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_pocket_in_a_straight_shaft_that_comes_out_past_a_ring_groove_isnt_filled(bool mirrored) => PocketedAndGrooved(
        [
            new(0.35616832370226414, 0.722150458794636, -0.5929948060934562),
            new(0.6893874392708841, 0.6524360404018935, 0.3147573220121049),
            new(0.2900805488571257, 0.7757673324133979, 0.5603912215006133),
            new(-0.5335131244801088, 0.8008453752605041, 0.27204858193222453),
            new(-0.4628088677811742, 0.7940063159325033, -0.3941597673055961),
        ], [-16.190566093738013, -15.93463874327716, -14.85242731021399, -8.562506350076951, -10.333029098051982],
        (2.163905063254715, 0.009181315549268154), (4.397540126180994, -0.49563914793340447), 1.5127506947669902, 0, 24651.9809, 4.369803520650512, 35879.747049, mirrored);

    [Fact]
    public void What_a_shaft_gains_past_a_pockets_wall_beyond_a_ring_groove_isnt_cut_out() => PocketedAndGrooved(
        [
            new(-0.3767541601336696, 0.8997487600009768, 0.2202463886166532),
            new(-0.4002997263594526, -0.10439664678290539, 0.9104182935426072),
            new(0.6704577277087564, -0.43166011925210973, 0.6034533758318577),
            new(-0.18274628631047563, -0.8017828073559414, -0.5689886858876501),
            new(-0.4430193610716044, 0.3201411087016069, -0.8374028398775666),
        ], [2.1929544978699926, -7.545684295956421, 9.836192590051274, -10.003169502806744, -4.016042936870055],
        (-2.679854887155748, -0.16093538476197766), (0.39920221124738564, -0.10036110091039963), 1.1729734261394356, 0, 24697.1116, 6.8270083276680715, 41391.642979);

    // Ordinary parts in which a hollow's walls, carried on, come out somewhere it never gets to: an oil hole from one side of a tube into its bore, out of the tube's far
    // side; a blind hole that leans down out of a pocket's wall, back through the pocket and out of the top. Each is made, as the move alone gives it (never merged otherwise)
    [Theory]
    [InlineData(1, 0, 0.5)]
    [InlineData(2, 0.2, 2)]
    [InlineData(4, 0, 5)]
    public void A_tube_with_an_oil_hole_from_one_side_is_made_thicker(double r, double lean, double by)
    {
        Shape Tube(double outside) => Cut(Cut(Cylinder(outside, 40, Point3D.Origin, Direction3D.UnitZ), Cylinder(10, 40, Point3D.Origin, Direction3D.UnitZ)), Cylinder(r, 60, new Point3D(0, 0, 17), new Direction3D(1, 0, lean)));
        Shape part = Tube(20);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([.. On<CylindricalSurface>(part).Where(static f => f.AllVertices().Any(static v => Math.Abs(v.Point.Z) < 1e-6 && Math.Abs(v.Point.X * v.Point.X + v.Point.Y * v.Point.Y - 400) < 1e-3))], by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Tube(20 + by)), Volume(made.Value.Shape), 3);
    }

    [Theory]
    [InlineData(1, 0.5)]
    [InlineData(1, 5)]
    [InlineData(2, 2)]
    public void A_block_with_a_blind_hole_out_of_a_pockets_wall_is_made_higher(double r, double by)
    {
        Shape Block(double top) => Cut(Cut(Box(-40, -20, -30, 40, 20, top), Box(-8, -8, -12, 8, 8, 60)), Cylinder(r, 30, new Point3D(0, 0, -6), new Direction3D(1, 0, -0.3)));
        Shape part = Block(0);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z) < 1e-6))], by);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Block(by)), Volume(made.Value.Shape), 3);
    }

    // A box-shaped pocket in a round side, leaning along the axis. In a plane across the axis its floor and its two sides are met as two openings, and a place just past
    // the one side was taken to lie in the part ended by the other: a bore made narrower was refused. And a shaft with a groove drafted wider was, by a place on the side
    // of it the pocket isn't on. Right in 0.13.1, both. The volumes are of the parts built anew
    [Fact]
    public void A_bore_with_a_leaning_pocket_is_made_narrower()
    {
        static Shape Part(double bore) => Cut(Cut(Cut(Cylinder(30, 40, new Point3D(0, 0, -20), Direction3D.UnitZ), Cylinder(bore, 40, new Point3D(0, 0, -20), Direction3D.UnitZ)),
            Cylinder(12.11, 3.62, new Point3D(0, 0, 12.75), Direction3D.UnitZ)), Leaning(6.83, 4.52, 17.68, new Point3D(0, 0, 6.7), 2.2, 0.29));
        Shape part = Part(10);
        Face[] bore = [.. On<CylindricalSurface>(part).Where(static f => f.AllVertices().Any(static v => Math.Abs(Math.Sqrt(v.Point.X * v.Point.X + v.Point.Y * v.Point.Y) - 10) < 1e-6 && Math.Abs(Math.Abs(v.Point.Z) - 20) < 1e-6))];
        Assert.Equal(2, bore.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(bore, 3.36);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(106048.274292, Volume(made.Value.Shape), 3);
        Assert.Equal(Volume(Part(10 - 3.36)), Volume(made.Value.Shape), 3);
    }

    [Fact]
    public void A_shaft_with_a_groove_and_a_leaning_pocket_is_drafted_wider()
    {
        Vector3D o = new(Math.Cos(2.71), Math.Sin(2.71), 0);
        Shape groove = Cut(Cylinder(90, 5.68, new Point3D(0, 0, 9.71), Direction3D.UnitZ), Cylinder(17, 5.68, new Point3D(0, 0, 9.71), Direction3D.UnitZ));
        Shape part = Cut(Cut(Cylinder(20, 40, new Point3D(0, 0, -20), Direction3D.UnitZ), groove), Leaning(7.74, 11.35, 90, new Point3D(0, 0, -13.83) + o * 13.12, 2.71, 0.16));
        Face[] side = [.. On<CylindricalSurface>(part).Where(static f => f.AllVertices().Any(static v => Math.Abs(v.Point.X * v.Point.X + v.Point.Y * v.Point.Y - 400) < 1e-3 && Math.Abs(Math.Abs(v.Point.Z) - 20) < 1e-6))];
        Assert.Equal(2, side.Length);
        Result<ShapeWithHistory<Shape>> made = part.Draft(side, Direction3D.UnitZ, Angle.FromRadians(Math.Atan(0.23)), new Plane3D(new Point3D(0, 0, 16.92), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(68708.4249, Volume(made.Value.Shape), 3);
    }

    // A bore with two round flutes that cross just inside the new bore: the cusp between them, 0.035 wide, was left out, 0.036 too little, valid and with nothing said.
    // Refused, as in 0.13.1. Beside all else that lies in neither flute it is small, and only a place over the flutes' mouth finds it
    [Fact]
    public void The_cusp_between_two_flutes_in_a_bore_isnt_left_out()
    {
        static Shape Part(double bore) => Cut(Cut(Cut(Cylinder(30, 40, new Point3D(0, 0, -20), Direction3D.UnitZ), Cylinder(bore, 40, new Point3D(0, 0, -20), Direction3D.UnitZ)),
            Cylinder(1.8, 200, new Point3D(10 * Math.Cos(0.57), 10 * Math.Sin(0.57), -100), Direction3D.UnitZ)), Cylinder(4.32, 200, new Point3D(10 * Math.Cos(0.08), 10 * Math.Sin(0.08), -100), Direction3D.UnitZ));
        Shape part = Part(10);
        Face[] bore = [.. part.AllFaces().Where(static f => f.TryGetSurface(out Surface? s) && (s is TrimmedSurface t ? t.BasisSurface : s) is CylindricalSurface c && Math.Abs(c.Radius - 10) < 1e-6)];
        Assert.Single(bore);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(bore, 1.76);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(10 - 1.76))) < 1e-3, made.IsSuccess ? $"{Volume(made.Value.Shape):F5} for {Volume(Part(10 - 1.76)):F5}" : "");
    }

    // What a moved face goes out over that isn't a hollow it opens into. A narrow tier on a rib drafted wider goes over the rib's shoulder and on past its side: that was
    // taken for the hollow between the rib and the floor, and refused. And a bar's top moved up beside a leaning peg: a place over the peg's new top, not between the bar
    // and the peg, was taken for the bar's to fill. Right in 0.13.1, both
    [Fact]
    public void A_ribs_upper_tier_is_drafted_wider_than_the_rib()
    {
        const double low = 7.5, high = 16.2, slope = 0.676;
        static Shape Part(double wider) => One(Box(-18, -15, -6, 11, 15, 0).Fuse(Box(-3.2, -15, 0, 0.4, 15, low)).Value.Shape
            .Fuse(Slab([(-2.2, low), (-0.6, low), (-0.6 + wider, high), (-2.2 - wider, high)], -15, 15)).Value.Shape);
        Shape part = Part(0);
        Face[] sides = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => v.Point.Z > low - 1e-6 && Math.Abs(Math.Abs(v.Point.X + 1.4) - 0.8) < 1e-6)
            && (f.AllVertices().All(static v => v.Point.X > -1.4) || f.AllVertices().All(static v => v.Point.X < -1.4)))];
        Assert.Equal(2, sides.Length);
        Result<ShapeWithHistory<Shape>> made = part.Draft(sides, Direction3D.UnitZ, Angle.FromRadians(-Math.Atan(slope)), new Plane3D(new Point3D(0, 0, low), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(slope * (high - low))), Volume(made.Value.Shape), 3);
    }

    [Fact]
    public void A_leaning_bar_and_the_leaning_peg_beside_it_are_made_higher()
    {
        static Shape Part(double bar, double peg)
        {
            const double lean = 0.55, x = -3.22, half = 0.81;
            var way = new Vector3D(0.25, 0.29, 1);
            Shape round = Cylinder(0.92, 60, new Point3D(2.99, -0.5, 0) - way * 3, new Direction3D(way));
            return One(Box(-14, -15, -5, 26, 15, 0).Fuse(Slab([(x - half - lean, -1), (x + half - lean, -1), (x + half + lean * bar, bar), (x - half + lean * bar, bar)], -12, 12)).Value.Shape
                .Fuse(round.Intersect(Box(-60, -60, -1, 60, 60, peg)).Value.Shape).Value.Shape);
        }
        Shape part = Part(5.06, 5);
        Face[] tops = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => v.Point.Z > 4.9))];
        Assert.Equal(2, tops.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(tops, 8.05);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(5.06 + 8.05, 5 + 8.05)), Volume(made.Value.Shape), 3);
    }

    // A rib that hangs out over a slope with a notch cut down in it: carried up, the notch goes through the rib, which it was never in
    [Fact]
    public void A_rib_that_hangs_over_a_notched_slope_is_made_wider()
    {
        static Shape Part(double side) => One(Cut(Cut(Box(-14, -20, -12, 16, 30, 0), Beyond(new Point3D(0, 5.18, 0), new Vector3D(0, 1, 1))), Box(0.05, 6.77, -60, 3.58, 60, 60))
            .Fuse(Box(-6.73, -10, 0, side, 10, 7.81)).Value.Shape);
        Shape part = Part(-0.13);
        Face[] picked = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X + 0.13) < 1e-6))];
        Assert.Single(picked);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(picked, 0.55);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(0.42)), Volume(made.Value.Shape), 3);
    }

    // A bar beside one lower than it, which leans: over the lower bar's new top is neither bar's to fill
    [Fact]
    public void Bars_of_unequal_height_are_made_higher()
    {
        static Shape Part(double by) => One(Box(-14, -15, -5, 14, 15, 0).Fuse(Slab([(-7.79, -1), (-4.45, -1), (-4.31 + 0.14 * (6.14 + by), 6.14 + by), (-7.65 + 0.14 * (6.14 + by), 6.14 + by)], -8, 8)).Value.Shape
            .Fuse(Box(-1.8, -8, -1, 1.8, 8, 5.3 + by)).Value.Shape);
        Shape part = Part(0);
        Face[] tops = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => v.Point.Z > 5.2))];
        Assert.Equal(2, tops.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(tops, 2.27);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Part(2.27)), Volume(made.Value.Shape), 3);
    }

    // A tapered shaft with a three-sided pocket, two of whose sides lie more across the shaft than along it: what lies ahead of the pocket along those was taken to be out
    // of it, and the draft refused. Right in 0.13.1, as were 16 more like it. The volumes are of the parts built anew
    [Fact]
    public void A_tapered_shaft_with_a_three_sided_pocket_is_drafted()
    {
        const double slope = 0.04767636991929092;
        Shape pocket = Box(-60, -60, -60, 60, 60, 60);
        foreach ((Vector3D way, double at) in new[]
        {
            (new Vector3D(-0.2945250732753887, 0.2831191394542324, 0.9127423152713047), -8.429867988449725),
            (new Vector3D(-0.6767083406813159, -0.517118801660056, -0.5240743903512245), -8.072657116716092),
            (new Vector3D(-0.11254139038698008, 0.4525914056156572, -0.8845877316652142), -2.9026209467594173),
        })
        {
            pocket = Cut(pocket, Beyond(new Point3D(0, 0, 0) + way * at, way));
        }
        Shape part = Cut(Cone(20 - 10 * slope, 20 + 10 * slope, -10, 10), pocket);
        Assert.Equal(25136.500902, Volume(part), 3);
        Face[] side = On<ConicalSurface>(part);
        Assert.Single(side);
        Result<ShapeWithHistory<Shape>> made = part.Draft(side, Direction3D.UnitZ, Angle.FromRadians(Math.Atan(0.6799611221555829)), new Plane3D(new Point3D(0, 0, 0.21367602525915785), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(26486.168638, Volume(made.Value.Shape), 3);
    }

    // A bore with a leaning pocket and a ring groove across it, made narrower: the edge between two of the pocket's walls ends in the groove and comes out of it again
    // on the far side, where only one of the two has an edge on the bore. 0.217 of what is added there was left out, with nothing said; 0.13.1 refuses it
    [Fact]
    public void A_pockets_corner_that_comes_out_past_a_groove_is_not_left_out()
    {
        Shape pocket = Box(-60, -60, -60, 60, 60, 60);
        foreach ((Vector3D way, double at) in new[]
        {
            (new Vector3D(0.7709795464692025, 0.6368599052587177, 0), 16.074219228781423),
            (new Vector3D(0.5886631834946066, -0.6701119788167851, -0.4521344846881819), 2.8564480190622863),
            (new Vector3D(-0.3359566443882937, 0.284873727280152, -0.8977639403522907), 6.618021778444705),
            (new Vector3D(-0.7005081591838185, 0.26776745856206996, 0.6615050317662808), -0.18830563264947286),
            (new Vector3D(0.5432278663614434, -0.5035575173116618, 0.6718134502726999), 1.546389785482369),
        })
        {
            pocket = Cut(pocket, Beyond(new Point3D(0, 0, 0) + way * at, way));
        }
        Shape Part(double r) => One(Cut(Cut(Cut(Cylinder(38, 20, new Point3D(0, 0, -10), Direction3D.UnitZ), Cylinder(r, 40, new Point3D(0, 0, -20), Direction3D.UnitZ)), pocket),
                                        Cylinder(16.058479902361743, 1.3873653916583237, new Point3D(0, 0, -3.898864115541272), Direction3D.UnitZ)));
        const double by = 4.185233486716279;
        Shape part = Part(14);
        Assert.Equal(77949.524, Volume(part), 2);
        Face[] bore = [.. On<CylindricalSurface>(part).Where(static f => f.TryGetSurface(out Surface? own) && Math.Abs(((CylindricalSurface)own!).Radius - 14) < 1e-9)];
        Assert.Equal(2, bore.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(bore, by);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(14 - by))) < 1e-2, made.IsSuccess ? $"{Volume(made.Value.Shape):F5}" : "");
    }

    // A hole in a slab with two ribs across each other over it and down into it, the one's side moved in: past the other's side the hole shows as a strip 0.042 wide, which
    // was left filled, 0.104 of 31600.733, with nothing said; 0.13.1 refuses it
    [Fact]
    public void A_thin_strip_of_a_hole_past_a_second_rib_is_not_left_filled()
    {
        static Shape Part(double side) => One(Cut(Box(-20, -20, -20, 20, 20, 0), Cylinder(3.332, 40, new Point3D(-3.401, -3.59, -30), Direction3D.UnitZ))
            .Fuse(Box(-5.625, -9, -3.521, side, 9, 4)).Value.Shape.Fuse(Box(-9, -2.537, -3.521, 9, -0.3, 4)).Value.Shape);
        Shape part = Part(-2.199);
        Assert.Equal(31767.1112, Volume(part), 3);
        Face[] side = [.. On<PlaneSurface>(part).Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.X + 2.199) < 1e-6))];
        Assert.NotEmpty(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, -2.12412);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(-4.32312))) < 1e-2, made.IsSuccess ? $"{Volume(made.Value.Shape):F5}" : "");
    }

    // Two ribs across each other in a round bowl, the one's side moved in: before that side only the other's top shows, or a part of it, and its own sides only on the far
    // side. A lump was left on the bowl's floor beside it, level with its top, 3.39 of 30455.85 and 0.265 of 30743.15, with nothing said; 0.13.1 refuses both
    [Theory]
    [InlineData(9.18, -0.12, 4.964, -20, 20, 4.762, -2.901, 0.427, 1.756, -4.306, 30632.8597)]
    [InlineData(8.776, -0.754, 4.631, -5, 6, 3.602, 0.913, 5.843, 3.602, -3.215, 30791.7416)]
    public void Nothing_is_left_beside_a_rib_in_a_bowl_when_the_one_across_it_is_made_narrower(double r, double x0, double x1, double end0, double end1, double height, double y0, double y1, double lower, double by, double before)
    {
        Shape ball = Solid.Sphere(r, new Frame3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        Shape In(Shape s) => s.Intersect(ball).Value.Shape;
        Shape Part(double side) => One(Cut(Box(-20, -20, -20, 20, 20, 0), ball).Fuse(In(Box(x0, end0, -r, side, end1, height - r))).Value.Shape.Fuse(In(Box(-20, y0, -r, 20, y1, lower - r))).Value.Shape);
        Shape part = Part(x1);
        Assert.Equal(before, Volume(part), 3);
        Face[] side = [.. On<PlaneSurface>(part).Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - x1) < 1e-6))];
        Assert.NotEmpty(side);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, by);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(x1 + by))) < 1e-2, made.IsSuccess ? $"{Volume(made.Value.Shape):F5}" : "");
    }

    // An outline in x and z, from one y to another
    private static Shape Slab((double X, double Z)[] outline, double y0, double y1) =>
        Face.FromWire(Wire.Polygon([.. outline.Select(p => new Point3D(p.X, y0, p.Z))], closed: true).Value).Value.Extrude(new Vector3D(0, y1 - y0, 0)).Value.Shape;

    // A box from a place out along an angle round the z axis, rising by lean along it: wide across, long along the axis
    private static Shape Leaning(double wide, double length, double deep, Point3D at, double angle, double lean)
    {
        Vector3D x = new(-Math.Sin(angle), Math.Cos(angle), 0), up = new(new Direction3D(Math.Cos(angle), Math.Sin(angle), lean));
        return Solid.Box(wide, length, deep, new Frame3D(at - x * (wide / 2) - up.Cross(x) * (length / 2), new Direction3D(up), new Direction3D(x))).Value.Shape;
    }

    private static void PocketedAndGrooved(Vector3D[] ways, double[] at, (double Z, double Slope) low, (double Z, double Slope) high, double deep, double slope, double before, double by, double right, bool mirrored = false)
    {
        double Radius(double z) => 20 + slope * z;
        double floor = Math.Min(Radius(low.Z), Radius(high.Z)) - deep, outer = 22;
        static double Wall((double Z, double Slope) wall, double from, double r) => wall.Z + wall.Slope * (r - from);
        Point3D[] ring = [.. new (double R, bool Top)[] { (floor, false), (outer, false), (outer, true), (floor, true) }
            .Select(c => new Point3D(c.R, 0, c.Top ? Wall(high, Radius(high.Z), c.R) : Wall(low, Radius(low.Z), c.R)))];
        Shape groove = Face.FromWire(Wire.Polygon(ring, closed: true).Value).Value.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        if (mirrored)
        {
            ways = [.. ways.Select(static w => new Vector3D(-w.X, w.Y, w.Z))];
        }
        Shape pocket = Box(-60, -60, -60, 60, 60, 60);
        for (int i = 0; i < ways.Length; i++)
        {
            pocket = Cut(pocket, Beyond(new Point3D(0, 0, 0) + ways[i] * at[i], ways[i]));
        }
        Shape shaft = slope == 0 ? Cylinder(20, 20, new Point3D(0, 0, -10), Direction3D.UnitZ) : Cone(Radius(-10), Radius(10), -10, 10);
        Shape part = One(Cut(Cut(shaft, pocket), groove));
        Assert.Equal(before, Volume(part), 1e-3);
        Face[] side = [.. (slope == 0 ? On<CylindricalSurface>(part) : On<ConicalSurface>(part)).Where(f => f.AllVertices().All(v => Math.Abs(Math.Sqrt(v.Point.X * v.Point.X + v.Point.Y * v.Point.Y) - Radius(v.Point.Z)) < 1e-5))];
        Assert.Equal(2, side.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, by);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - right) < 1e-2, made.IsSuccess ? $"{Volume(made.Value.Shape):F5}" : "");
    }
}
