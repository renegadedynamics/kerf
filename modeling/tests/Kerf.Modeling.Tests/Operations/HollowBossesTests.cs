// A hollow with edges lying off the faces they bound, hidden by the edges' own tolerances, came back valid and wrong
// (kernel decision 189901). Each volume here is worked out by hand.
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class HollowBossesTests
{
    // A block 100 x 100 x 50 with two bosses of radius 10 and height 20 on it, their centres the spacing apart, their seams turned
    private static Part Bosses(double spacing, double seam)
    {
        Part Boss(double y) => (Part)(Placement.Translation(20, y, 60) * Placement.Rotation(z: Angle.FromRadians(seam)) * new Cylinder(10, 20));
        return Placement.Translation(0, 0, 25) * new Box(100, 100, 50) + Boss(-spacing / 2) + Boss(spacing / 2);
    }

    // The area over which two circles of radius 10, their centres 2h apart, reach
    private static double Outer(double h) => 200 * Math.PI - (200 * Math.Acos(h / 10) - 2 * h * Math.Sqrt(100 - h * h));

    // The bosses' room across, where each circle moved in is carried on straight past the point its outer one meets the other's
    // (kernel decision 2893). Where the two lines meet before the middle plane, there is a room in each boss, closed by its own lines
    private static double Room(double h, double t)
    {
        double r = 10 - t, turn = Math.Asin(h / 10), line = h * t / 10 / Math.Cos(turn), ridge = r * Math.Cos(turn) - line * Math.Sin(turn);
        return ridge > 0 ? 4 * (r * r * (turn + Math.PI / 2) / 2 + r * line / 2 + h * ridge / 2) : 2 * (r * r * (turn + Math.PI / 2) + r * r / Math.Tan(turn));
    }

    private static double Mitred(double spacing, double t, bool open) =>
        500000 + 20 * Outer(spacing / 2) - (100 - 2 * t) * (100 - 2 * t) * (50 - (open ? 1 : 2) * t) - 20 * Room(spacing / 2, t);

    private static Result<Part> Hollowed(Part part, double t, bool open) =>
        Hollow(part, -t, new ModelOffsetOptions { Openings = [.. part.Faces().Where(f => open && Math.Abs(f.Center().Z) < 1e-9)], Join = JoinKind.Intersection });

    // The bosses' room is about to part in two, or has. One of the eight came back 148136.2457, where 141290.2163 is right
    [Theory]
    [InlineData(4, true, 0)]
    [InlineData(4, false, 0)]
    [InlineData(4.9, true, 0)]
    [InlineData(4.9, false, 0)]
    [InlineData(4, true, 0.6131)]
    [InlineData(4, false, 0.6131)]
    [InlineData(4.9, true, 0.6131)]
    [InlineData(4.9, false, 0.6131)]
    public void Bosses_that_barely_overlap_are_hollowed_right_or_refused(double t, bool open, double seam)
    {
        var made = Hollowed(Bosses(15, seam), t, open);
        if (made.IsSuccess)
        {
            Assert.Equal(Mitred(15, t, open), made.Value.Volume, 1e-3);
        }
        else
        {
            Assert.NotEmpty(made.Error!.Message);
        }
    }

    // The fault itself: said by the edge, and not made whole again by the repair
    [Theory]
    [InlineData(0.01)]
    [InlineData(1)]
    [InlineData(100)]
    public void An_edge_off_the_faces_it_bounds_is_refused_at_any_size(double scale)
    {
        var made = Hollowed(Scale(Bosses(15, 0), scale), 4.9 * scale, open: true);
        if (made.IsSuccess)
        {
            Assert.Equal(Mitred(15, 4.9, true), made.Value.Volume / (scale * scale * scale), 1e-3);
            return;
        }
        Assert.Contains("from a face it bounds", made.Error!.Message, StringComparison.Ordinal);
    }

    // A block 40 x 32 x 24 with a T-slot and a through hole. The engine gives edges at the hole's ends a tolerance of 11.2, but they lie on
    // their faces, and the wall is right: the closed hollow's less what lined the hole, and outwards the round about its ends as well
    [Theory]
    [InlineData(-0.3)]
    [InlineData(0.3)]
    public void A_loose_edge_on_its_faces_is_no_fault(double t)
    {
        var part = Slotted();
        var hole = part.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        double closed = Made(Hollow(part, t)), open = Made(Hollow(part, t, new ModelOffsetOptions { Openings = [hole] }));
        double lining = t < 0 ? Math.PI * (2.8 * 2.8 - 2.5 * 2.5) * 23.4
            : Math.PI * (2.5 * 2.5 - 2.2 * 2.2) * 24 + 2 * 2 * Math.PI * (2.5 - 4 * 0.3 / (3 * Math.PI)) * Math.PI * 0.3 * 0.3 / 4;
        Assert.Equal(lining, closed - open, 1e-3);

        double Made(Result<Part> made)
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            return made.Value.Volume;
        }
    }

    private static Part Slotted()
    {
        static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
            Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);
        return Block(0, 0, 0, 40, 32, 24) - Block(-1, 14, 19, 41, 18, 25) - Block(8, 10.75, 14.5, 30, 21.25, 19)
               - (Part)(Placement.Translation(12.5, 6, 12) * Placement.Rotation(z: Angle.FromDegrees(270)) * new Cylinder(2.5, 26));
    }

    // A closed hollow's room may be as small as it likes: the walls nearly meet, and that is no fault. The last is 1e-6 of the block
    [Theory]
    [InlineData(9.7)]
    [InlineData(9.996)]
    [InlineData(9.99996)]
    public void A_closed_hollow_of_a_plain_block_may_have_a_tiny_room(double t)
    {
        var part = Placement.Translation(29.25, 15.75, 10) * new Box(58.5, 31.5, 20);
        foreach (var join in new[] { JoinKind.Arc, JoinKind.Intersection })
            Assert.Equal((58.5 - 2 * t) * (31.5 - 2 * t) * (20 - 2 * t), RoomOf(part, t, join), 1e-6);
    }

    // The rooms of these two by integrating the section over the height: the block moved in, less a circle about each hole, and less the slot's
    [Fact]
    public void A_closed_hollow_between_two_counterbores_may_have_a_tiny_room()
    {
        static Part Bore(double x, double deep) => (Part)(Placement.Translation(x, 15.75, 10) * new Cylinder(2, 40)) + (Part)(Placement.Translation(x, 15.75, 30 - deep) * new Cylinder(3, 20));
        var part = Placement.Translation(29.25, 15.75, 10) * new Box(58.5, 31.5, 20) - Bore(17.55, 10.5) - Bore(40.95, 4.5);
        Assert.Equal(3.0854148, RoomOf(part, 9.7, JoinKind.Arc), 1e-4);
    }

    [Fact]
    public void A_closed_hollow_beside_a_slot_may_have_a_tiny_room()
    {
        var part = Placement.Translation(18.25, 12, 8.25) * new Box(36.5, 24, 16.5) - Placement.Translation(18.25, 12, 20) * new Box(11, 30, 20)
                   - (Part)(Placement.Translation(18.25, 12, 8) * new Cylinder(3, 40));
        Assert.Equal(0.9497612, RoomOf(part, 6.7, JoinKind.Arc), 1e-4);
    }

    // An imported part, whose closed hollow with mitred joins has the same volume as with round ones, was refused as out of its box
    [OcctStepFact("../brep/OCC380b.rle")]
    public void A_closed_hollow_isnt_held_to_the_box_of_a_wall_with_openings()
    {
        var part = Importers.ImportBrep(OcctStep.File("../brep/OCC380b.rle")).Value.Solids().Single();
        foreach (var join in new[] { JoinKind.Arc, JoinKind.Intersection })
            Assert.Equal(0.3095484, part.Hollow(null, -0.0062, kind: join).Volume, 1e-6);
    }

    private static double RoomOf(Part part, double t, JoinKind join)
    {
        var made = Hollow(part, -t, new ModelOffsetOptions { Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        return part.Volume - made.Value.Volume;
    }

    // Sizes that were right stay right
    [Theory]
    [InlineData(6, 4.9, true)]
    [InlineData(6, 1, false)]
    [InlineData(10, 4.9, true)]
    [InlineData(12, 4.9, false)]
    [InlineData(12, 4.9, true)]
    [InlineData(15, 1, true)]
    [InlineData(15, 3, false)]
    [InlineData(15, 3, true)]
    public void Bosses_that_overlap_more_are_hollowed_with_mitred_joins(double spacing, double t, bool open)
    {
        var part = Bosses(spacing, 0);
        var made = Hollowed(part, t, open);
        Assert.True(made.IsSuccess, made.Error?.Message);
        // Less the part's own measured error, up to 2e-5
        double own = part.Volume - (500000 + 20 * Outer(spacing / 2));
        Assert.Equal(Mitred(spacing, t, open), made.Value.Volume - own, 5e-6);
    }

    // A prism on one closed curve with a sharp corner at its ends has no join there. The failure says so itself, not only in its details, and what to do, which
    // is right for each of these; another join, which fails too, isn't suggested. The volumes are Steiner's: the part convex, its base's area and outline measured
    [Theory]
    [InlineData(false, 0.3)]
    [InlineData(false, 1.5)]
    [InlineData(true, 0.3)]
    public void A_sharp_corner_at_a_seam_is_said_in_the_failure_with_what_to_do(bool hollow, double t)
    {
        var curve = new BSplineCurve3D([new(0, 0, 0), new(8, 8, 0), new(9.6, 18, 0), new(0, 24, 0), new(-9.6, 18, 0), new(-8, 8, 0), new(0, 0, 0)], [0.0, 1, 2, 3, 4], [4, 1, 1, 1, 4], 3);
        Edge Piece(double from, double to) => ShapeFactory.FromCurve(curve, new Interval(from, to)).Value;
        Part Up(params Edge[] edges) => Extrude(ShapeFactory.FromWire(ShapeFactory.FromEdges(edges).Value).Value, 10).Value;
        Result<Part> Made(Part part) => hollow ? Hollow(part, t) : Offset(part, t);
        Part one = Up(Piece(0, 4)), two = Up(Piece(0, 2), Piece(2, 4));
        double area = two.Volume / 10, round = (two.Area - 2 * area) / 10, grown = two.Volume + t * two.Area + t * t * Math.PI / 2 * (round + 2 * 10) + 4 * Math.PI / 3 * t * t * t;

        var right = Made(two);
        Assert.True(right.IsSuccess, right.Error?.Message);
        Assert.Equal(hollow ? grown - two.Volume : grown, right.Value.Volume, 1e-3);

        var made = Made(one);
        if (made.IsSuccess)
        {
            Assert.Equal(hollow ? grown - two.Volume : grown, made.Value.Volume, 1e-3);
            return;
        }
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.Contains("no join was made at the sharp corner", made.Error.Message, StringComparison.Ordinal);
        Assert.EndsWith("draw the curve as two edges that meet at the corner.", made.Error.Message, StringComparison.Ordinal);
    }
}
