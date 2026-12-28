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
}
