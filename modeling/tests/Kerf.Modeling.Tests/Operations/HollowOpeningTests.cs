// Hollows the kernel's own way of opening a wall doesn't build, made as the solid less its room (kernel decision 89302), and faces
// that are only C0 by their knots (189301). Each volume is worked out by hand.
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class HollowOpeningTests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);

    private static Face Flat(Part part, char axis, double at, int way) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane
        && way * (axis == 'x' ? f.NormalAt().X : axis == 'y' ? f.NormalAt().Y : f.NormalAt().Z) > 0.9
        && Math.Abs((axis == 'x' ? f.Center().X : axis == 'y' ? f.Center().Y : f.Center().Z) - at) < 1e-6);

    private static Part Made(Part part, double t, JoinKind join, params Face[] openings)
    {
        var made = Hollow(part, -t, new ModelOffsetOptions { Openings = [.. openings], Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        return made.Value;
    }

    // A step, open at its riser: the wall under the lower top ends at the riser's plane, and the room comes up to it
    [Theory]
    [InlineData(2, JoinKind.Arc)]
    [InlineData(2, JoinKind.Intersection)]
    [InlineData(4.5, JoinKind.Arc)]
    [InlineData(4.5, JoinKind.Intersection)]
    public void A_step_open_at_its_riser_is_hollowed(double t, JoinKind join)
    {
        var step = Block(0, 0, 0, 40, 30, 10) + Block(0, 0, 10, 20, 30, 30);
        double room = (20 - t) * (30 - 2 * t) * (30 - 2 * t) + (20 - t) * (30 - 2 * t) * (10 - 2 * t);
        Assert.Equal(24000 - room, Made(step, t, join, Flat(step, 'x', 20, 1)).Volume, 1e-6);
    }

    // A step whose tread is narrower than the wall, open at its riser and mitred: the wall of the end below the tread stops at the tread's
    // offset, and the opening is open to there. A slab on the riser reaches past the tread, and must not carry that wall up beneath the opening
    [Theory]
    [InlineData(3, 1)]
    [InlineData(3, 2.5)]
    [InlineData(2, 0.5)]
    public void A_step_with_a_narrow_tread_open_at_its_riser_is_hollowed_or_refused(double t, double tread)
    {
        var step = Block(0, 0, 0, 20 + tread, 30, 10) + Block(0, 0, 10, 20, 30, 30);
        var made = Hollow(step, -t, new ModelOffsetOptions { Openings = [Flat(step, 'x', 20, 1)], Join = JoinKind.Intersection });
        if (made.IsFailure)
        {
            return;
        }
        double room = (30 - 2 * t) * ((20 - t) * 20 + (20 + tread - 2 * t) * (10 - 2 * t));
        Assert.Equal((20 + tread) * 300 + 20 * 30 * 20 - room, made.Value.Volume, 1e-6);
    }

    // A block with a pocket and a bore from its floor down through the block, open at the face the pocket is in: the pocket's lining
    // stands apart from the walls, on the bore's. With round joins the room keeps the thickness from the pocket's edges and corners
    [Theory]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    [InlineData(3, JoinKind.Arc)]
    [InlineData(3, JoinKind.Intersection)]
    public void A_block_open_round_its_pocket_is_hollowed(double t, JoinKind join)
    {
        var block = Block(0, 0, 0, 60, 50, 40) - Block(20, 15, 25, 42, 33, 41) - Placement.Translation(31, 24, 15) * new Cylinder(4, 32);
        const double w = 22, d = 18, p = 15;
        double lining = join == JoinKind.Intersection ? (w + 2 * t) * (d + 2 * t) * (p + t)
            : w * d * p + t * (w * d + 2 * (w + d) * p) + Math.PI / 4 * t * t * (4 * p + 2 * (w + d)) + 2 * Math.PI / 3 * t * t * t;
        lining += Math.PI * (4 + t) * (4 + t) * (25 - 2 * t);
        double room = (60 - 2 * t) * (50 - 2 * t) * (40 - t) - lining;
        Assert.Equal(120000 - w * d * p - Math.PI * 16 * 25 - room, Made(block, t, join, Flat(block, 'z', 40, 1)).Volume, 1e-4);
    }

    // A counterbored block with walls that leave no room: the counterbore's wall and its floor's meet in a mitre beneath its edge that takes in the
    // corners of the block's slab of 0.6. Kerf left 0.058 mm³ hollow there, inside the wall
    [Fact]
    public void A_counterbore_whose_mitre_fills_the_room_leaves_no_hollow()
    {
        var part = Block(-14, -19.25, 0, 14, 19.25, 17) - new Cylinder(4, 80) - Placement.Translation(0, 0, 14) * new Cylinder(6.5, 10);
        var made = Hollow(part, -8.2, new ModelOffsetOptions { Openings = [], Join = JoinKind.Intersection });
        Assert.True(made.IsFailure || Math.Abs(made.Value.Volume - part.Volume) < 1e-6, made.IsFailure ? "" : $"{made.Value.Volume - part.Volume}");
    }

    // Walls so thick that little room is left, rooms counted by another hand: two counterbores side by side, a T-slot open at one side, and two
    // holes that cross. The first two lose a room by the engine's own way, and are refused or right; the last is made
    [Fact]
    public void A_small_room_between_thick_walls_is_there_or_the_hollow_is_refused()
    {
        var bored = Block(0, 0, 0, 39, 39, 20);
        foreach (var (x, deep) in new[] { (11.7, 4.5), (27.3, 5.0) })
            bored = bored - Placement.Translation(x, 19.5, 10) * new Cylinder(3.5, 40) - Placement.Translation(x, 19.5, 30 - deep) * new Cylinder(7, 20);
        AssertRooms(bored, 8, JoinKind.Arc, 39.12, mayRefuse: true);
        var slotted = Block(0, 0, 0, 47.5, 32.5, 24.5) - Block(20.75, -1, 20.5, 26.75, 34, 26) - Block(17, -1, 15, 30.5, 34, 20.5)
            - Placement.Translation(23.75, 16.25, 24.5 / 3) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(2, 200);
        AssertRooms(slotted, 7.6, JoinKind.Arc, 151.69, mayRefuse: true, Flat(slotted, 'x', 17, 1));
        var crossed = Block(0, 0, 0, 42.5, 39.5, 16.5) - Placement.Translation(0, 19.75, 8.25) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(2.5, 200)
            - Placement.Translation(21.25, 20.25, 8.25) * new Cylinder(2.5, 40);
        Assert.Equal(26620.2661, crossed.Volume, 1e-3);
        AssertRooms(crossed, 7.2, JoinKind.Intersection, 334.021, mayRefuse: false);
    }

    private static void AssertRooms(Part part, double t, JoinKind join, double rooms, bool mayRefuse, params Face[] openings)
    {
        var made = Hollow(part, -t, new ModelOffsetOptions { Openings = [.. openings], Join = join });
        Assert.True(mayRefuse || made.IsSuccess, made.Error?.Message);
        if (made.IsSuccess)
            Assert.Equal(part.Volume - rooms, made.Value.Volume, 0.01);
    }

    // A block walled outwards, a half round notch in one side of its top, its rim rounded, and beside it a round pocket: the engine filled the notch,
    // and gave 10749.334. Open at an end, it is the same less that end's slab
    [Theory]
    [InlineData(false, 10720.690)]
    [InlineData(true, 9101.190)]
    public void A_notch_with_a_round_rim_walled_outwards_is_not_filled(bool open, double right)
    {
        Part Sunk(double y) => (Part)(Placement.Translation(10.5, y, 34) * new Cylinder(3, 3));
        var notched = Block(0, 0, 0, 33, 16.5, 35.5) - Sunk(0);
        notched = Fillet(notched, notched.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.Center().Z - 35.5) < 1e-6), 0.5).Value;
        var part = notched - Sunk(7);
        Assert.Equal(19201.991, part.Volume, 0.01);
        var made = Hollow(part, 2, new ModelOffsetOptions { Openings = open ? [Flat(part, 'x', 33, 1)] : [], Join = JoinKind.Intersection });
        Assert.True(made.IsFailure || Math.Abs(made.Value.Volume - right) < 0.01, made.IsFailure ? "" : $"{made.Value.Volume}");
    }

    // A block 60 x 40 x 30, pockets sunk in its top
    private static Part Pocketed(double depth, params (double X0, double X1)[] pockets) =>
        pockets.Aggregate(Block(0, 0, 0, 60, 40, 30), (block, at) => block - Block(at.X0, 12, 30 - depth, at.X1, 28, 31));

    // Its wall is `count` solids, and the warning says so
    private static Part Several(Part part, double t, JoinKind join, int count, params Face[] openings)
    {
        var made = Hollow(part, -t, new ModelOffsetOptions { Openings = [.. openings], Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(count, made.Value.Solids().Count);
        var said = made.Diagnostics.Where(d => d.Code == OffsetDiagnostics.NotConnectedShell).ToList();
        if (count == 1)
            Assert.Empty(said);
        else
        {
            Assert.Equal(Severity.Warning, Assert.Single(said).Severity);
            Assert.True(said[0].TryGetValue("solids", out double solids));
            Assert.Equal(count, solids);
            Assert.Contains($"{count} separate solids", said[0].Message, StringComparison.Ordinal);
        }
        return made.Value;
    }

    // Nothing joins the pocket's lining to the walls: two solids, given with a warning (kernel decision 89307)
    [Theory]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    [InlineData(3, JoinKind.Arc)]
    [InlineData(3, JoinKind.Intersection)]
    public void A_block_open_round_a_blind_pocket_is_its_walls_and_a_cup(double t, JoinKind join)
    {
        const double w = 24, d = 16, p = 16;
        double walls = 72000 - (60 - 2 * t) * (40 - 2 * t) * (30 - t);
        double cup = join == JoinKind.Intersection ? (w + 2 * t) * (d + 2 * t) * (p + t) - w * d * p
            : t * (w * d + 2 * (w + d) * p) + Math.PI / 4 * t * t * (4 * p + 2 * (w + d)) + 2 * Math.PI / 3 * t * t * t;
        if (t == 3 && join == JoinKind.Intersection)
            Assert.Equal((22428, 6396), (walls, cup));
        var block = Pocketed(p, (18, 42));
        var made = Several(block, t, join, 2, Flat(block, 'z', 30, 1));
        double[] volumes = [.. made.Solids().Select(s => s.Volume).Order()];
        Assert.Equal(cup, volumes[0], 1e-4);
        Assert.Equal(walls, volumes[1], 1e-4);
        Assert.Equal(30 - p - t, made.Solids().MinBy(s => s.Volume)!.Faces().Min(f => f.Center().Z), 1e-6);
        // Offset with openings is the same wall
        var offset = Offset(block, -t, new ModelOffsetOptions { Openings = [Flat(block, 'z', 30, 1)], Join = join });
        Assert.Equal(walls + cup, offset.Value.Volume, 1e-4);
        Assert.Contains(offset.Diagnostics, x => x.Code == OffsetDiagnostics.NotConnectedShell && x.Severity == Severity.Warning);
    }

    [Fact]
    public void Two_blind_pockets_are_two_cups_and_a_pocket_through_is_one_solid()
    {
        var two = Pocketed(16, (10, 22), (38, 50));
        Assert.Equal(22428 + 2 * (18 * 22 * 19 - 12 * 16 * 16), Several(two, 3, JoinKind.Intersection, 3, Flat(two, 'z', 30, 1)).Volume, 1e-5);
        var through = Pocketed(31, (18, 42));
        Assert.Equal(28728, Several(through, 3, JoinKind.Intersection, 1, Flat(through, 'z', 30, 1)).Volume, 1e-5);
    }

    // The cup comes down to the floor's inside at 24 deep, and is one with it from there on
    [Theory]
    [InlineData(16)]
    [InlineData(20)]
    [InlineData(23.5)]
    [InlineData(23.99)]
    [InlineData(23.9999)]
    [InlineData(23.999999)]
    [InlineData(24)]
    [InlineData(24.000001)]
    [InlineData(24.01)]
    [InlineData(25.5)]
    [InlineData(27)]
    public void A_cup_that_comes_down_to_the_floor_is_one_with_it_and_never_before(double depth)
    {
        var block = Pocketed(depth, (18, 42));
        double right = depth < 24 ? 22428 + 660 * (depth + 3) - 384 * depth : 40248 - 384 * depth;
        if (Math.Abs(depth - 24) is > 0 and < 1e-4
            && Hollow(block, -3, new ModelOffsetOptions { Openings = [Flat(block, 'z', 30, 1)], Join = JoinKind.Intersection }) is { IsFailure: true } refused)
        {
            Assert.StartsWith("offset.", refused.Error!.Code.Value);
            return;
        }
        Assert.Equal(right, Several(block, 3, JoinKind.Intersection, depth < 24 ? 2 : 1, Flat(block, 'z', 30, 1)).Volume, 1e-5);
    }

    // Each solid's faces are known for what they were, by Offset with openings, which keeps the record (Hollow keeps none of the kernel's)
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void Tags_and_history_are_kept_on_every_solid(JoinKind join)
    {
        var block = Pocketed(16, (18, 42));
        block = block.WithTag("floor", Flat(block, 'z', 14, 1)).WithTag("under", Flat(block, 'z', 0, -1));
        var made = Offset(block, -2, new ModelOffsetOptions { Openings = [Flat(block, 'z', 30, 1)], Join = join }).Value;
        Assert.Equal(2, made.Solids().Count);
        var cup = made.Solids().MinBy(s => s.Volume)!;
        var walls = made.Solids().MaxBy(s => s.Volume)!;
        Assert.Contains(cup.Faces(), f => f.IsSame(made.TaggedFace("floor").Value));
        Assert.Contains(walls.Faces(), f => f.IsSame(made.TaggedFace("under").Value));
    }

    // Two blocks apart, each with a pocket, open at both tops: four solids, and the warning counts them all, once
    [Fact]
    public void The_warning_of_several_solids_counts_those_of_every_solid_of_a_part()
    {
        var two = Pocketed(16, (18, 42)) + (Block(100, 0, 0, 160, 40, 40) - Block(118, 12, 24, 142, 28, 41));
        Assert.Equal(2, two.Solids().Count);
        Face[] tops = [Flat(two, 'z', 30, 1), Flat(two, 'z', 40, 1)];
        // Walls and a cup of each: the cups are alike
        double right = 28824 + (96000 - 54 * 34 * 37) + 6396;
        Assert.Equal(right, Several(two, 3, JoinKind.Intersection, 4, tops).Volume, 1e-4);
        var offset = Offset(two, -3, new ModelOffsetOptions { Openings = [.. tops], Join = JoinKind.Intersection });
        Assert.Equal(right, offset.Value.Volume, 1e-4);
        var said = Assert.Single(offset.Diagnostics, x => x.Code == OffsetDiagnostics.NotConnectedShell);
        Assert.True(said.TryGetValue("solids", out double solids));
        Assert.Equal(4, solids);
        // One of the two in one piece: the other's two and it are three
        var one = Pocketed(16, (18, 42)) + Block(100, 0, 0, 160, 40, 40);
        Assert.Equal(28824 + 96000 - 54 * 34 * 37, Several(one, 3, JoinKind.Intersection, 3, Flat(one, 'z', 30, 1), Flat(one, 'z', 40, 1)).Volume, 1e-4);
    }

    // Outwards no wall of several solids is made: the crest of the ridge is 0.5 beneath the opened rim, and its wall goes on past the rim's plane.
    // It was given cut off there, 39058.74 with mitred joins where 40072.77 is right
    [Theory]
    [InlineData(1, JoinKind.Arc)]
    [InlineData(3, JoinKind.Arc)]
    [InlineData(3, JoinKind.Intersection)]
    public void Outwards_a_wall_of_several_solids_is_refused_and_says_so(double t, JoinKind join)
    {
        var plain = Pocketed(16, (18, 42));
        var ridged = Block(0, 0, 0, 60, 40, 25) + Block(30, 4, 24, 58, 36, 32) - Block(34, 8, 10, 54, 32, 33)
            + Placement.Translation(12, 20, 25) * (Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(6.5, 40));
        foreach (var (part, top) in new[] { (plain, 30.0), (ridged, 32.0) })
        {
            var options = new ModelOffsetOptions { Openings = [Flat(part, 'z', top, 1)], Join = join };
            foreach (var made in new[] { Hollow(part, t, options), Offset(part, t, options) })
            {
                Assert.True(made.IsFailure);
                Assert.Equal(OffsetDiagnostics.NotConnectedShell, made.Error!.Code);
                Assert.Contains("not outwards", made.Error.Message, StringComparison.Ordinal);
            }
        }
    }

    // Open at the tread and at a side that rises past it: the side's slab would hide the wall of what stands above the tread
    [Theory]
    [InlineData(3)]
    [InlineData(2)]
    public void A_step_open_at_its_tread_and_its_side_is_hollowed(double t)
    {
        var step = Block(0, 0, 0, 40, 30, 10) + Block(0, 0, 10, 15, 30, 18);
        double room = ((40 - 2 * t) * (10 - t) + (15 - 2 * t) * (8 - t)) * (30 - t);
        Assert.Equal(15600 - room, Made(step, t, JoinKind.Intersection, Flat(step, 'z', 10, 1), Flat(step, 'y', 0, -1)).Volume, 1e-5);
        var round = Hollow(step, -t, new ModelOffsetOptions { Join = JoinKind.Arc, Openings = [Flat(step, 'z', 10, 1), Flat(step, 'y', 0, -1)] });
        Assert.True(round.IsFailure || Math.Abs(round.Value.Volume - 15600 + room) < 1e-5);
    }

    // Beside a low step the offset of the lower top is carried on beneath the upper one, where the wall is thicker by the step
    [Theory]
    [InlineData(0.01, 2)]
    [InlineData(0.15, 2)]
    public void A_block_with_a_low_step_is_hollowed_with_mitred_joins(double step, double t)
    {
        var block = Block(0, 0, 0, 40, 30, 20) + Block(0, 0, 20, 18, 30, 20 + step);
        double room = (40 - 2 * t) * (30 - 2 * t) * (20 - 2 * t) + (18 - 2 * t) * (30 - 2 * t) * step;
        Assert.Equal(24000 + 18 * 30 * step - room, Made(block, t, JoinKind.Intersection).Volume, 1e-6);
    }

    // A block open at one wall of its pocket: the room comes to the wall between the pocket's floor and the block's top
    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    public void A_block_open_at_a_wall_of_its_pocket_is_hollowed(double t)
    {
        var block = Block(0, 0, 0, 60, 50, 40) - Block(20, 15, 25, 42, 33, 41);
        // Mitred: the block's room less the pocket's lining, which is open to the side at x = 20
        double lining = (22 + t) * (18 + 2 * t) * 15;
        double room = (60 - 2 * t) * (50 - 2 * t) * (40 - 2 * t) - lining;
        Assert.Equal(120000 - 22 * 18 * 15 - room, Made(block, t, JoinKind.Intersection, Flat(block, 'x', 20, 1)).Volume, 1e-6);
    }

    // A block with a pad whose sides lean in, open at the pad's top, mitred: the walls of the leaning sides are carried on to the opening
    [Theory]
    [InlineData(1, 0.25)]
    [InlineData(2, 0.25)]
    [InlineData(2, 0.5)]
    public void A_block_open_at_the_top_of_a_leaning_pad_is_hollowed(double t, double lean)
    {
        const double a = 11, b = 9, high = 8, pad = 9;
        Part top = Loft(new IShape[] { new Rectangle(2 * a, 2 * b), Placement.Translation(0, 0, pad) * new Rectangle(2 * (a - lean * pad), 2 * (b - lean * pad)) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        var block = Block(-20, -18, 0, 22, 20, high) + Placement.Translation(0, 0, high) * top;
        double Size(double z, double less) => 4 * (a - lean * z - less) * (b - lean * z - less);
        double Between(double z0, double z1, double less) => (z1 - z0) / 6 * (Size(z0, less) + 4 * Size((z0 + z1) / 2, less) + Size(z1, less));
        double body = 42 * 38 * high + Between(0, pad, 0), room = (42 - 2 * t) * (38 - 2 * t) * (high - 2 * t) + Between(-t, pad, t * Math.Sqrt(1 + lean * lean));
        Assert.Equal(body, block.Volume, 1e-5);
        Assert.Equal(body - room, Made(block, t, JoinKind.Intersection, Flat(block, 'z', high + pad, 1)).Volume, 1e-5);
    }

    // A block with a bore near its corner, whose wall leaves a small room of its own there: 0.07 in plan. It was filled in
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_small_room_in_the_corner_past_a_bore_is_kept_or_refused(JoinKind join)
    {
        const double t = 2.6, r = 2.5 + t;
        var block = Block(0, 0, 0, 30, 26.5, 18) - Placement.Translation(6.75, 6, 9) * new Cylinder(2.5, 20);
        var made = Hollow(block, -t, new ModelOffsetOptions { Join = join });
        if (made.IsFailure)
        {
            return;
        }
        // The bore's lining, but for what of it is within the outer walls, by strips
        double lining = 0;
        const int n = 200000;
        for (int k = 0; k < n; k++)
        {
            double x = 6.75 - r + 2 * r * (k + 0.5) / n, y = Math.Sqrt(r * r - (x - 6.75) * (x - 6.75));
            lining += x < t ? 0 : 2 * r / n * (6 + y - Math.Max(t, 6 - y));
        }
        double room = ((30 - 2 * t) * (26.5 - 2 * t) - lining) * (18 - 2 * t);
        Assert.Equal(room, block.Volume - made.Value.Volume, 0.02);
    }

    // A plate whose left end is an arc that comes back under the edge of the side opened: the arc's inset never comes to the opening,
    // and with round joins the wall is round about the edge. By hand, as SolidCore's case 24852
    [Theory]
    [InlineData(1.5)]
    [InlineData(0.75)]
    public void A_round_ended_plate_open_past_its_arc_is_hollowed(double t)
    {
        const double c = 2.8125, r = 12.8125, h = 27.5;
        Part plate = (Placement.Translation(22.5, 12.5, h / 2) * new Box(45, 25, h)) + (Placement.Translation(c, 12.5, h / 2) * new Cylinder(r, h) - Block(0, -20, -1, 50, 50, h + 1));
        double body = 45 * 25 + r * r * Math.Acos(c / r) - c * Math.Sqrt(r * r - c * c);
        Assert.Equal(body * h, plate.Volume, 1e-4);
        static double F(double a, double y) => (y * Math.Sqrt(a * a - y * y) + a * a * Math.Asin(y / a)) / 2;
        double inner = r - t, k = 12.5 * t / r;
        double area = (45 - t) * k - F(t, k) + (25 - t - k) * (45 - t - c) + F(inner, 12.5 - t) - F(inner, k - 12.5);
        Assert.Equal(body * h - area * (h - 2 * t), Made(plate, t, JoinKind.Arc, Flat(plate, 'y', 0, -1)).Volume, 1e-4);
    }

    // Faces written as rational splines, whose double knots count them only C0: a rounded box, hollowed as itself
    [Theory]
    [InlineData(1, JoinKind.Arc)]
    [InlineData(1, JoinKind.Intersection)]
    [InlineData(2.5, JoinKind.Arc)]
    public void A_rounded_box_of_rational_splines_is_hollowed_as_itself(double t, JoinKind join)
    {
        var sharp = new Box(40, 30, 20);
        Part box = Fillet(sharp, sharp.Edges().Where(e => Math.Abs(e.Center().Z) < 1e-6), 5).Value;
        Assert.True(box.IsValid);
        double area = 40 * 30 - (4 - Math.PI) * 25, inner = (40 - 2 * t) * (30 - 2 * t) - (4 - Math.PI) * (5 - t) * (5 - t);
        var splines = box.ToSplines(nurbs: true);
        Assert.Equal(area * 20 - inner * (20 - t), Made(splines, t, join, Flat(splines, 'z', 10, 1)).Volume, 1e-3);
    }

    // A lid with two crossing ribs that stop short of its rim, 4.5 outwards and mitred, open at a side. Four slits 5.75 x 1, 5 deep, are left between
    // the walls of the ribs and the rim. By boxes: 45.5 x 31.5 x 17 less the part's 4844 less four times 28.75; by 1.5 million points: 19406.7. It was given as 19521.25,
    // with the slits filled in
    [Fact]
    public void A_lid_with_crossing_ribs_keeps_the_slits_beside_them_or_is_refused()
    {
        var lid = Block(0, 0, 0, 36.5, 27, 3) + (Block(0, 0, -5, 36.5, 27, 0) - Block(2, 2, -6, 34.5, 25, 1)) + Block(4, 12, -5, 32.5, 15, 0) + Block(16.75, 3, -5, 19.75, 24, 0);
        Assert.Equal(4844, lid.Volume, 1e-6);
        var made = Hollow(lid, 4.5, new ModelOffsetOptions { Openings = [Flat(lid, 'y', 0, -1)], Join = JoinKind.Intersection });
        if (made.IsSuccess)
            Assert.Equal(19406.25, made.Value.Volume, 1e-3);
        else
            Assert.StartsWith("offset.", made.Error!.Code.Value);
    }

    // A block with a lug under it, open at the top and at the lug's side. The engine makes the wall with a face turned the wrong way, which a repair turns back; read
    // before that, the wall seemed to lack material and was refused. The room: the block's own, and over the lug the part of it further than the wall
    // from the lug's three kept sides, rounded about their edges, and from its bottom. The wall of the block's bottom ends at the opened side
    [Theory]
    [InlineData(4.75)]
    [InlineData(4.65)]
    [InlineData(4.25)]
    public void A_block_open_at_its_top_and_a_side_of_a_lug_under_it_is_hollowed(double t)
    {
        Part block = Block(0, 0, 0, 24, 43, 12) + Block(4, 5.5, -3, 12.5, 22, 1);
        Assert.Equal(12804.75, block.Volume, 1e-6);
        Face[] open = [Flat(block, 'z', 12, 1), Flat(block, 'x', 12.5, 1)];
        double over = 0;
        const int n = 200000;
        for (int i = 0; i < n; i++)
        {
            // Square root ends: as the sine of an angle
            double angle = Math.Asin((t - 3) / t) + (Math.PI / 2 - Math.Asin((t - 3) / t)) * (i + 0.5) / n, side = t * Math.Cos(angle);
            over += Math.Max(0, 12.5 - Math.Max(4 + side, t)) * Math.Max(0, 16.5 - 2 * side) * side * (Math.PI / 2 - Math.Asin((t - 3) / t)) / n;
        }
        double room = (24 - 2 * t) * (43 - 2 * t) * (12 - t);
        Assert.Equal(12804.75 - room - over, Made(block, t, JoinKind.Arc, open).Volume, 1e-4);
        // Mitred, the room over the lug is a box; the wall there was given whole
        var mitred = Hollow(block, -t, new ModelOffsetOptions { Openings = [.. open], Join = JoinKind.Intersection });
        if (mitred.IsSuccess)
            Assert.Equal(12804.75 - room - (8.5 - t) * (16.5 - 2 * t) * 3, mitred.Value.Volume, 1e-4);
        else
            Assert.StartsWith("offset.", mitred.Error!.Code.Value);
    }

    // A block with two bosses of radius 10 that overlap. A mitred round wall runs on along its tangent (decision 2893), so the two meet nearer the middle than the circles
    // carried on round would. At 15 apart, wall 4.9, they shut before they meet, and the engine's result, joined by a corner's tolerance of 11.9, held 148136.2457
    [Theory]
    [InlineData(10, 2, JoinKind.Intersection, false, 0, 79172.30499051651)]
    [InlineData(10, 2, JoinKind.Arc, false, 0, 79100.16856626428)]
    [InlineData(10, 2, JoinKind.Intersection, true, 0, 60740.30499051652)]
    [InlineData(15, 4.9, JoinKind.Intersection, true, 0, 141290.21626635693)]
    [InlineData(15, 4.9, JoinKind.Intersection, true, 0.6131, 141290.21626635693)]
    public void A_block_with_overlapping_bosses_is_hollowed_right_or_refused(double apart, double t, JoinKind join, bool open, double seam, double volume)
    {
        Part Boss(double y) => Placement.Translation(20, y, 60) * Placement.Rotation(z: Angle.FromRadians(seam)) * new Cylinder(10, 20);
        Part block = Block(-50, -50, 0, 50, 50, 50) + Boss(-apart / 2) + Boss(apart / 2);
        double half = Math.Asin(apart / 20), body = 500000 + 20 * (2 * Math.PI * 100 - 100 * (Math.PI - 2 * half) + 100 * Math.Sin(2 * half));
        var made = Hollow(block, -t, new ModelOffsetOptions { Openings = open ? [Flat(block, 'z', 0, -1)] : [], Join = join });
        if (made.IsSuccess)
            Assert.Equal(volume, made.Value.Volume - (block.Volume - body), 5e-5);
        else
        {
            Assert.Equal(15, apart);
            Assert.True(made.Error!.Code.Value is "kerf.invalid-result" || made.Error.Code.Value.StartsWith("offset.", StringComparison.Ordinal), made.Error.Message);
        }
    }

    // Four parts whose mitred walls an old fault in the engine stops. They are refused as before, and the fault isn't given as the reason
    [Fact]
    public void A_fault_inside_the_engine_is_not_given_as_the_reason()
    {
        Part notched = Block(0, 0, 0, 59.25, 27.25, 25.75) - Block(40, 19, 22, 63, 24, 65.75);
        Part mouthed = Block(0, 0, 0, 40, 50.5, 25.5) - Block(17, 22, 21, 23, 28, 26) - Block(14, 19, 15, 26, 31, 22);
        Part pocketed = Block(0, 0, 0, 40.25, 49.25, 21) - Block(19.25, 20, 9, 27, 39.5, 61);
        Part tunnelled = Block(0, 0, 0, 47, 29, 23) + Block(36.5, 4, 22, 47, 14.25, 32.25) - Block(20, -1, 4, 24.5, 30, 9.5);
        foreach ((Part part, double t, Face[] openings) in new[]
        {
            (notched, 5.25, new[] { Flat(notched, 'y', 24, -1) }),
            (mouthed, 6, [Flat(mouthed, 'z', 15, 1)]),
            (pocketed, 7.5, [Flat(pocketed, 'z', 9, 1), Flat(pocketed, 'x', 19.25, 1)]),
            (tunnelled, 6.25, [Flat(tunnelled, 'x', 20, 1)]),
        })
        {
            var made = Hollow(part, -t, new ModelOffsetOptions { Openings = [.. openings], Join = JoinKind.Intersection });
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.OffsetFailed, made.Error!.Code);
            Assert.DoesNotContain("internal fault", made.Error.Message, StringComparison.Ordinal);
        }
    }

    // Kernel decision 89308: the strip is said first and the refusal keeps its own code, by which no repair of what was made is tried
    [Theory]
    [InlineData(false, 2)]
    [InlineData(true, 6.5)]
    public void A_hollow_refused_for_a_strip_too_keeps_its_own_code(bool bored, double t)
    {
        Part part = bored
            ? Block(-23.25, -23.25, 0, 23.25, 23.25, 23) - Placement.Translation(0, 0, 18.25) * new Cylinder(8, 2.5) - Placement.Translation(0, 0, 21.5) * new Cylinder(4, 5)
            : Block(0, 0, 0, 80, 60, 30) + Block(35, 25, 29, 45, 35, 30.5);
        var made = Hollow(part, -t, new ModelOffsetOptions { Openings = [Flat(part, 'z', bored ? 17 : 30, 1)] });
        Assert.False(made.IsSuccess);
        Assert.Contains("wall is left beneath the opened face", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(bored ? OffsetDiagnostics.FaceLeftOut : OffsetDiagnostics.NotConnectedShell, made.Error.Code);
        Assert.False(made.TryGetInvalid(out _));
    }

    // The wall of a hollow round grows from its centre, so its radius is no limit: refused, it isn't said to be one, and the kernel's own error is among the diagnostics.
    // A round that stands out is still named, with the most that fits
    [Fact]
    public void Only_a_round_that_stands_out_is_given_as_the_limit()
    {
        Part bored = Block(-31, -21.75, 0, 31, 21.75, 24.5) - Placement.Translation(0, 0, 19) * new Cylinder(4, 4) - Placement.Translation(0, 0, 23) * new Cylinder(2.5, 4);
        var made = Hollow(bored, -4.2, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.Equal(ModelingDiagnostics.OffsetFailed, made.Error!.Code);
        Assert.Contains(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Failed);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.TooLarge);

        Assert.Null(Shape3DExtensions.PastACentre(bored.Shape, -4.2));
        Diagnostic? past = Shape3DExtensions.PastACentre(new Cylinder(5, 40).Shape, -6);
        Assert.Equal(OffsetDiagnostics.TooLarge, past?.Code);
        Assert.True(past!.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(5, most, 9);
    }
}
