// Hollows the kernel's own way of opening a wall doesn't build, made as the solid less its room (kernel decision 89302), and faces
// that are only C0 by their knots (89301). Each volume is worked out by hand.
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

    // Without the bore nothing joins the pocket's lining to the walls: two solids, which are refused (decision 2922), saying so
    [Theory]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    [InlineData(3, JoinKind.Intersection)]
    public void A_wall_that_would_fall_into_two_solids_is_refused(double t, JoinKind join)
    {
        var block = Block(0, 0, 0, 60, 50, 40) - Block(20, 15, 25, 42, 33, 41);
        var made = Hollow(block, -t, new ModelOffsetOptions { Openings = [Flat(block, 'z', 40, 1)], Join = join });
        Assert.True(made.IsFailure);
        Assert.Equal(OffsetDiagnostics.NotConnectedShell, made.Error!.Code);
        Assert.Contains("separate solids", made.Error.Message, StringComparison.Ordinal);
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
}
