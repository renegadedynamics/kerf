// Hollows that came out wrong with nothing said, or were refused, though they could be made (kernel decisions 87901 to 87908).
// Each volume here is worked out by hand, or as the planes of a solid moved in by the thickness, never by an offset.
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class HollowWallTests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);

    private static Part Hollowed(Part part, double thickness, JoinKind join, params Face[] openings)
    {
        var made = Hollow(part, thickness, new ModelOffsetOptions { Openings = [.. openings], Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity >= Severity.Warning);
        return made.Value;
    }

    // The area two circles of radius r inset from ones of radius R, their centres 2h apart, cover where each is carried on
    // straight past the point its outer circle meets the other's (kernel decision 2893)
    private static double Pair(double R, double r, double h)
    {
        double Under(double x) => x / 2 * Math.Sqrt(r * r - x * x) + r * r / 2 * Math.Asin(x / r);
        double k = h / R, x0 = r * k, y0 = r * Math.Sqrt(1 - k * k), y1 = y0 - (h - x0) * k / Math.Sqrt(1 - k * k);
        return Math.PI * r * r + 4 * (Under(x0) + (y0 + y1) / 2 * (h - x0));
    }

    // A block with two bosses of radius 10 whose centres stand 10 apart: the bosses' cylinders share two edges, each with a section
    // of its own (SolidCore's 18284, where the void lost both bosses)
    [Theory]
    [InlineData(1, 0)]
    [InlineData(2, 0)]
    [InlineData(2, 35.13)]
    [InlineData(2, 90)]
    [InlineData(4, 0)]
    public void Overlapping_bosses_are_hollowed_with_mitred_joins(double t, double seam)
    {
        Part Boss(double x) => Placement.Translation(x, 0, 60) * Placement.Rotation(z: Angle.FromDegrees(seam)) * new Cylinder(10, 20);
        var part = Block(-50, -50, 0, 50, 50, 50) + Boss(15) + Boss(25);
        double union = Pair(10, 10, 5), room = Pair(10, 10 - t, 5);
        double want = 100 * 100 * 50 + 20 * union - (100 - 2 * t) * (100 - 2 * t) * (50 - 2 * t) - 20 * room;
        Assert.Equal(want, Hollowed(part, -t, JoinKind.Intersection).Volume, 1e-3);
    }

    // A rod with a flat: the cylinder and the flat share two edges
    [Fact]
    public void A_rod_with_a_flat_is_offset_with_mitred_joins()
    {
        var rod = new Cylinder(10, 20) - Block(5, -20, -20, 20, 20, 20);
        var made = Offset(rod, -2, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double angle = Math.Acos(3 / 8.0);
        Assert.Equal(16 * (Math.PI * 64 - (64 * angle - 3 * Math.Sqrt(55))), made.Value.Volume, 1e-5);
    }

    private static Part Between((Vector3D N, double D)[] planes)
    {
        Part part = new Box(200, 200, 200);
        foreach (var (n, d) in planes)
        {
            var u = n * (1 / n.Magnitude);
            var side = (Math.Abs(u.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(u);
            part -= (Part)(Placement.FromFrame(Frame3D.At(new Point3D(u.X * d, u.Y * d, u.Z * d), new Direction3D(side.X, side.Y, side.Z), new Direction3D(u.X, u.Y, u.Z)))
                           * (Part)new Box(600, 600, 600, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
        }
        return part;
    }

    public static TheoryData<double, double[]> Flat => new()
    {
        { 2.6, [0, -3, 1, 10.5, 0, 0, 1, 16, 0, 0, -1, 0, 0, 1, 0, 10, -2, -2, 1, 10.5, 2, -2, 1, 10.5] },
        { 3, [-1, 3, 1, 12, 0, 0, 1, 27, 0, 0, -1, 0, 4, 5, 2, 12, -3, 2, 1, 12, 0, -1, 0, 12] },
        { 3.3, [1, -2, 0, 12, -2, 0, -1, 10, 1, 1, 1, 13, 2, -3, -3, 11, -2, -2, 3, 13.7] },
    };

    // The inner faces meet in another order than the outer ones, open at the first plane's face (GitHub issue 180: 0.66 thick
    // where 2.6 was asked)
    [Theory]
    [MemberData(nameof(Flat))]
    public void A_flat_sided_solid_open_at_a_side_has_its_wall_all_round(double t, double[] given)
    {
        var planes = Enumerable.Range(0, given.Length / 4).Select(i => (N: new Vector3D(given[4 * i], given[4 * i + 1], given[4 * i + 2]), D: given[4 * i + 3])).ToArray();
        var part = Between(planes);
        var room = Between([.. planes.Select((p, i) => (p.N, i == 0 ? p.D : p.D - t))]);
        var out0 = planes[0].N * (1 / planes[0].N.Magnitude);
        var opening = part.Faces().MinBy(f => f.Vertices().Max(v => Math.Abs(planes[0].D - new Vector3D(v.Center().X, v.Center().Y, v.Center().Z).Dot(out0))))!;
        foreach (var join in new[] { JoinKind.Intersection, JoinKind.Arc })
            Assert.Equal(part.Volume - room.Volume, Hollowed(part, -t, join, opening).Volume, 1e-6);
    }

    // Two boxes joined by a neck thinner than two walls: the room parts in two, and each is kept
    [Fact]
    public void Each_room_a_neck_parts_is_kept()
    {
        var part = Block(0, 0, 0, 20, 20, 20) + Block(20, 8, 8, 40, 12, 12) + Block(40, 0, 0, 60, 20, 20);
        var made = Hollowed(part, -2.5, JoinKind.Intersection);
        Assert.Equal(2 * 8000 + 320 - 2 * 15 * 15 * 15, made.Volume, 1e-6);
        Assert.Equal(3, made.Shells().Count);
    }

    private static Part Dipped()
    {
        Point3D[] top = [new(-20, 10, 0), new(-5, 10, 0), new(0, 5, 0), new(5, 10, 0), new(20, 10, 0)];
        var outline = FindRegions(new IShape[] { new Spline(top), new Polyline([top[^1], new Point3D(20, 0, 0), new Point3D(-20, 0, 0), top[0]]) }).Value;
        return Extrude(outline, 10).Value;
    }

    // A block with a dip in its top: past half the dip's height, 2.5, the room parts in two beneath it
    [Fact]
    public void Each_room_beside_a_dip_is_kept()
    {
        var made = Hollowed(Dipped(), -3, JoinKind.Arc);
        Assert.Equal(3, made.Shells().Count);
        // The part is the same either side of the dip, so its rooms are too
        var rooms = made.Shells().Select(s => s.BoxWithWarnings()).OrderBy(b => b.Minimum.X).ToList();
        Assert.True(rooms.Exists(b => b.Maximum.X < 0) && rooms.Exists(b => b.Minimum.X > 0));
    }

    // At 2.5 the two rooms touch along a line. One was lost, with nothing said: 4281.46, where walls a little thinner and thicker
    // leave some 3634 and 3817
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void Two_rooms_that_touch_are_both_kept_or_refused(JoinKind join)
    {
        var made = Hollow(Dipped(), -2.5, new ModelOffsetOptions { Join = join });
        if (made.IsSuccess)
            Assert.InRange(made.Value.Volume, 3634, 3817);
        else
            Assert.NotEmpty(made.Error!.Message);
    }

    private static Point3D Middle(Edge edge) => edge.BoxWithWarnings().Center;

    // A block 39 x 30 x 19 with its long top edges rounded (one, or both), and a groove along its top turned about its middle: a
    // slot, a vee or a round one, from x0 to x1
    private static Part Grooved(char kind, double y, double w, double turned, double r, bool both, double x0 = -70, double x1 = 110)
    {
        var block = Block(0, 0, 0, 39, 30, 19);
        block = Fillet(block, block.Edges().Where(e => Middle(e) is var m && Math.Abs(m.Z - 19) < 1e-6 && (Math.Abs(m.Y - 30) < 1e-6 || both && Math.Abs(m.Y) < 1e-6)), r).Value;
        double mid = (x0 + x1) / 2, diagonal = w * Math.Sqrt(2);
        Part tool = kind switch
        {
            's' => Block(x0, y - w, 19 - w, x1, y + w, 20),
            'v' => Placement.Translation(mid, y, 19) * Placement.Rotation(x: Angle.FromDegrees(45)) * new Box(x1 - x0, diagonal, diagonal),
            _ => Placement.Translation(mid, y, 19) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(w, x1 - x0),
        };
        return block - Placement.Translation(19.5, y, 0) * Placement.Rotation(z: Angle.FromDegrees(turned)) * Placement.Translation(-19.5, -y, 0) * tool;
    }

    // Walls outwards of a block open at one side of a groove that runs slanted out through a rounded edge. Each was made up to
    // 1.4% out: its rim ran on past its end, its corner was held together across a gap by its tolerance, or it was filled in. The
    // volumes are worked out by hand (the first two) and by a grid of points 0.2 apart measured to the solid. The last is by plane cuts,
    // and by Booleans of the block grown, its groove raised and its open side cut down, which agree to 0.002. It was given out as 5767.339, 0.28% too
    // much: the groove's wall ran 1.7 below its end, through the wall within, with a corner of tolerance 2.9 over the gap
    [Theory]
    [InlineData('s', 15, 2, -25, 5, true, 1, 1.8, JoinKind.Intersection, 9005.7888)]
    [InlineData('v', 15, 2, 25, 5, true, 0, 1.2, JoinKind.Intersection, 5708.1790)]
    [InlineData('g', 25, 2.5, 10, 2, false, 1, 2.4, JoinKind.Arc, 13179.2)]
    [InlineData('v', 15, 2, 65, 2, false, 1, 1.2, JoinKind.Intersection, 5751.117)]
    public void A_wall_beside_a_slanted_groove_is_right_or_refused(char kind, double y, double w, double turned, double r, bool both, int top, double t, JoinKind join, double want)
    {
        var part = Grooved(kind, y, w, turned, r, both);
        var opening = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && f.NormalAt().Z > 0.99 && Math.Abs(f.Center().Z - 19) < 1e-6).OrderBy(f => f.Center().Y).ElementAt(top);
        var made = Hollow(part, t, new ModelOffsetOptions { Openings = [opening], Join = join });
        if (made.IsSuccess)
            Assert.Equal(want, made.Value.Volume, want * 5e-4);
        else
            // Which says where
            Assert.Matches(@" (at|near) \(", made.Error!.Message + string.Concat(made.Diagnostics.Select(d => d.Message)));
    }

    // Two bosses whose centres stand 18 apart, a wall of 1.25: the offset cylinders, of radius 8.75, no longer meet, but carried on
    // straight they do (SolidCore refuses it)
    [Fact]
    public void Bosses_whose_offsets_only_meet_carried_on_are_hollowed()
    {
        var part = Block(-50, -50, 0, 50, 50, 50) + Placement.Translation(-9, 0, 60) * new Cylinder(10, 20) + Placement.Translation(9, 0, 60) * new Cylinder(10, 20);
        Assert.Equal(500000 + 20 * Pair(10, 10, 9) - 97.5 * 97.5 * 47.5 - 20 * Pair(10, 8.75, 9), Hollowed(part, -1.25, JoinKind.Intersection).Volume, 1e-3);
    }

    // A slot opened at its side, its wall thicker than half the block below it: the opening reaches neither of the two rooms, and the
    // one beside it, 431.25 of the 862.50, was filled in
    [Theory]
    [InlineData(17)]
    [InlineData(23)]
    public void A_room_an_opening_does_not_reach_is_kept_or_refused(double side)
    {
        var part = Block(0, 0, 0, 40, 30, 20) - Block(17, -1, 14, 23, 31, 21);
        var opening = part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().X - side) < 1e-6);
        var made = Hollow(part, -7.05, new ModelOffsetOptions { Openings = [opening], Join = JoinKind.Arc });
        if (made.IsSuccess)
            Assert.Equal(22057.4955, made.Value.Volume, 1e-2);
        else
            Assert.Contains(made.Diagnostics, d => d.Message.Contains("filled in", StringComparison.Ordinal) || d.Message.Contains("thick at", StringComparison.Ordinal));
    }

    // A notch cut into a rounded edge: one corner of the room is 0.77 out of place, which is said, but the walls are right, by a grid of
    // points and by hand (the round joins' volume, and what a mitre at the notch's foot leaves)
    [Fact]
    public void A_corner_out_of_place_in_a_right_wall_is_no_reason_to_refuse_it()
    {
        var part = Block(0, 0, 0, 25, 26, 22);
        part = Fillet(part, part.Edges().Where(e => Middle(e) is var m && Math.Abs(m.Z - 22) < 1e-6 && (Math.Abs(m.Y) < 1e-6 || Math.Abs(m.Y - 26) < 1e-6)), 3.5).Value - Block(-1, -1, 19.5, 26, 5, 23);
        var opening = part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 22) < 1e-6);
        double Volume(JoinKind join) => Hollow(part, -2, new ModelOffsetOptions { Openings = [opening], Join = join }).Value.Volume;
        Assert.Equal(Volume(JoinKind.Arc) + (1 - Math.PI / 4) * 4 * 21, Volume(JoinKind.Intersection), 1e-3);
    }

    // A bar along the foot of a block, open at the bar's side: its room is a slit 5 x 1 x 0.5 beside the block's side, nearer the block's
    // far side than the thickness, but only across the outside. With sharp corners the wall is 8985.5; round ones open a little more
    [Fact]
    public void A_bar_beside_a_block_open_at_its_side_is_hollowed()
    {
        var part = Block(0, 0, 0, 16, 29, 22) + Block(-10, 20, -5, 4, 25, 5);
        var opening = part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && f.Vertices().All(v => Math.Abs(v.Center().Y - 25) < 1e-6));
        var made = Hollow(part, -4.5, new ModelOffsetOptions { Openings = [opening], Join = JoinKind.Arc });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(made.Value.Volume, 8985.4, 8985.5);
    }

    // A wall so thick that no room is left is the solid itself, not one that came out inside out
    [Fact]
    public void A_wall_that_fills_the_solid_is_not_inside_out()
    {
        var part = Block(0, 0, 0, 19, 28, 12) + Block(2, 8, 2, 9, 24, 19) + Block(15, 1, 5, 32, 19, 12) - Block(6, 22, 8, 10, 33, 20);
        var made = Hollow(part, -6, new ModelOffsetOptions { Join = JoinKind.Intersection });
        if (made.IsSuccess)
            Assert.Equal(8668, made.Value.Volume, 1e-4);
        else
            Assert.DoesNotContain(made.Diagnostics, d => d.Message.Contains("inside out", StringComparison.Ordinal));
    }

    // A cone and a cylinder side by side on a block, closed, mitred: the room in the cylinder was filled in with nothing said
    [Fact]
    public void The_room_in_a_boss_beside_a_cone_is_kept_or_refused()
    {
        var part = Block(-26, -20, 0, 30, 20, 12) + Placement.Translation(0, 0, 16.25) * new Cone(5, 3.5, 8.5) + Placement.Translation(8.5, 0, 15.25) * new Cylinder(5.5, 10.5);
        var made = Hollow(part, -3.5, new ModelOffsetOptions { Join = JoinKind.Intersection });
        if (made.IsSuccess)
            Assert.False(made.Value.IsInside(new Point3D(8.5, 0, 14)));
    }

    // SolidCraft's issue 1525: rounds, a chamfer and a fillet, all convex, so the room is the exact inward offset, by hand. The rounds meet the
    // opening squarely, so round joins, tried where mitred ones fail, make the same solid
    [Fact]
    public void A_box_whose_rounds_meet_the_opening_squarely_is_hollowed_mitred()
    {
        var part = Block(0, 0, 0, 50, 50, 30);
        part = Fillet(part, part.Edges().Where(e => Math.Abs(Middle(e).Z - 15) < 1e-6), 10).Value;
        part = Chamfer(part, part.Edges().Where(e => Math.Abs(Middle(e).Z) < 1e-6), 5).Value;
        part = Fillet(part, part.Edges().Where(e => Math.Abs(Middle(e).Z - 5) < 1e-6), 4).Value;
        var opening = part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 30) < 1e-6);
        var made = Hollow(part, -2, new ModelOffsetOptions { Openings = [opening], Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(13701.734185, made.Value.Volume, 0.02);
    }
}
