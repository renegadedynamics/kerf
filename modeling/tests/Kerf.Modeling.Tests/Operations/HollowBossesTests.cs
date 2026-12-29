// A hollow with edges lying off the faces they bound, hidden by the edges' own tolerances, came back valid and wrong
// (kernel decision 89901). Each volume here is worked out by hand.
using Kerf.Offsets;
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
}
