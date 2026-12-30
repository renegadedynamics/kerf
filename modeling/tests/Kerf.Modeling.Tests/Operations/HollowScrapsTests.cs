// Hollows and offsets inwards that kept closed scraps of moved faces beside the room, and were refused or came out wrong with nothing said
// (kernel decision 96152). Each volume is worked out from the part's outline, never by an offset.
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class HollowScrapsTests
{
    private static void Hollowed(Part part, double t, double room, double within, int rooms = 1)
    {
        var made = Hollow(part, -t, new ModelOffsetOptions { Join = JoinKind.Arc });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(part.Volume - room, made.Value.Volume, within);
        Assert.Equal(1 + rooms, made.Value.Shells().Count);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity >= Severity.Warning);
        // What is left of the solid moved inwards is its rooms alone. It had the scraps too, with nothing said
        var left = Offset(part, -t, new ModelOffsetOptions { Join = JoinKind.Arc });
        Assert.True(left.IsSuccess, left.Error?.Message);
        Assert.Equal(room, left.Value.Volume, within);
        Assert.Equal(rooms, left.Value.Solids().Count);
    }

    // A rod with seven slots along it, 2.5 wide and 7.5 from its middle: the room is a prism on seven sides
    [Fact]
    public void A_slotted_rod_hollowed_nearly_to_its_middle_keeps_one_room()
    {
        Part rod = new Cylinder(12, 18.5);
        for (int i = 0; i < 7; i++)
            rod -= Placement.Rotation(z: Angle.FromDegrees(11 + 360.0 * i / 7)) * Placement.Translation(17.5, 0, 0) * new Box(20, 2.5, 30);
        const double t = 7.124;
        Hollowed(rod, t, 7 * (7.5 - t) * (7.5 - t) * Math.Tan(Math.PI / 7) * (18.5 - 2 * t), 1e-6);
    }

    // A plate of three bars run together, turned off square, with two holes. Its rooms were integrated from the distance to its outline
    [Theory]
    [InlineData(6.171, 27453.466815 - 26633.485862728)]
    [InlineData(6.773, 27453.466815 - 27123.575025)]
    [InlineData(7.224, 27453.466815 - 27382.819212)]
    public void A_plate_with_two_holes_keeps_one_room(double t, double room)
    {
        Point3D[] outline = [new(-10.932912879883595, -14.835141251800584, 0), new(-11.33085527894971, -13.35, 0), new(-15.2, -13.35, 0), new(-15.2, -2.639696961967, 0),
            new(-15.502438661763952, -2.33725830020305, 0), new(-15.2, -2.034819638439096, 0), new(-15.2, -1.85, 0), new(-15.015180361560903, -1.85, 0), new(-14.539680733301125, -1.374500371740222, 0),
            new(-16.885750917241573, 7.381152752847987, 0), new(10.932912879883595, 14.835141251800584, 0), new(16.885750917241573, -7.381152752847987, 0), new(14.592724532614247, -7.995567320832135, 0),
            new(15.921999748965664, -12.956489965497742, 0), new(3.364964007207776, -16.32113755183051, 0), new(2.035688790856358, -11.360214907164906, 0), new(0.6, -11.74490655925728, 0), new(0.6, -13.35, 0),
            new(-5.39029027174737, -13.35, 0)];
        Part plate = Extrude(FindRegions(new IShape[] { new Polyline([.. outline, outline[0]]) }).Value, 38.5).Value;
        plate -= Placement.Translation(-0.4, -7.1, 19.25) * new Cylinder(2.5, 60);
        plate -= Placement.Translation(-3.3, -0.1, 19.25) * new Cylinder(3, 60);
        Assert.Equal(27453.466815, plate.Volume, 1e-4);
        Hollowed(plate, t, room, 1e-3);
        // Turned off the axes, as it was found
        Hollowed((Part)(Placement.Rotation(x: Angle.FromDegrees(33), y: Angle.FromDegrees(50), z: Angle.FromDegrees(71)) * plate), t, room, 1e-3);
    }

    // Three plates 8.9 thick that cross two by two, 4 either side of the middle, with walls thicker than half of one: the only room is where they cross. Integrated as above
    [Theory]
    [InlineData(6.023, 68.906568)]
    [InlineData(6.425, 13.741946)]
    public void Three_crossing_plates_keep_the_room_where_they_cross(double t, double room)
    {
        static Part Bar(double angle, double from, double to, double aside) =>
            (Part)(Placement.Rotation(z: Angle.FromDegrees(angle)) * Placement.Translation((from + to) / 2, aside, 18.25) * new Box(to - from, 8.9, 36.5));
        Part plates = Bar(0, -19, 19, 0) + Bar(60, -17, 21, -Math.Sqrt(12)) + Bar(120, -17, 21, Math.Sqrt(12));
        Assert.Equal(27886.66183, plates.Volume, 1e-4);
        Hollowed(plates, t, room, 1e-4);
        Hollowed((Part)(Placement.Translation(12000, -23000, 7000) * plates), t, room, 1e-4);
    }

    // A square bar turned by 45 degrees, with a notch, a rounded corner and a hole: two rooms, either side of the notch, one a ninth of the other. 0.13.1
    // lost the small one with nothing said. Integrated as above
    [Fact]
    public void Both_rooms_beside_a_notch_are_kept_and_the_scraps_are_not()
    {
        Point3D[] outline = [new(10.671223780001299, -3.541622521848309, 0), new(12.55114536606122, -1.661700935788387, 0), new(10.644291116568837, 0.2451533137039945, 0),
            new(7.3504310985675785, -3.0487067042972678, 0), new(4.451293295702733, -0.14956890143242374, 0), new(7.745153313703994, 3.144291116568837, 0), new(-1.6617009357883878, 12.55114536606122, 0),
            new(-12.55114536606122, 1.6617009357883852, 0), new(1.6617009357883878, -12.55114536606122, 0), new(4.241622521848312, -9.971223780001296, 0)];
        double q = 5.25 * Math.Sqrt(0.5);
        Part bar = Extrude(FindRegions(new IShape[] { new Polyline(outline), new ThreePointArc(outline[^1], new Point3D(5.6 + q, -4.9 - q, 0), outline[0]) }).Value, 39.5).Value;
        bar -= Placement.Translation(3.8, 2.2, 19.75) * new Cylinder(2, 60);
        Assert.Equal(11644.5978938, bar.Volume, 1e-6);
        Hollowed(bar, 5.179, 127.612985, 1e-3, rooms: 2);
    }

    // A block open at its top round a blind pocket, so that its wall is two solids, the walls and the pocket's lining; and beside it, past a neck thinner than
    // two walls, a cube only just larger than two walls, with a room of its own. The small room is there, or the hollow is refused
    [Theory]
    [InlineData(1)]
    [InlineData(0.1)]
    [InlineData(0.01)]
    [InlineData(0.001)]
    [InlineData(0.0001)]
    public void A_very_small_room_beside_a_wall_of_two_solids_is_there_or_the_hollow_is_refused(double over)
    {
        const double t = 3;
        double b = 2 * t + over;
        static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
            (Part)(Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0));
        var part = Block(0, 0, 0, 60, 40, 30) - Block(18, 12, 14, 42, 28, 31) + Block(60, 18, 8, 70, 22, 12) + Block(70, 20 - b / 2, 10 - b / 2, 70 + b, 20 + b / 2, 10 + b / 2);
        var top = part.Faces().Single(f => Math.Abs(f.Center().Z - 30) < 1e-6);
        foreach (var open in new[] { true, false })
        {
            var made = Hollow(part, -t, new ModelOffsetOptions { Openings = open ? [top] : [], Join = JoinKind.Intersection });
            if (made.IsFailure)
                continue;
            // The room round the lining, up to the top where that is open, and the small one
            double room = 54 * 34 * (open ? 27 : 24) - 30 * 22 * (open ? 19 : 16) + over * over * over;
            Assert.Equal(part.Volume - room, made.Value.Volume, 1e-7);
            Assert.Equal(6, made.Value.Faces().Count(f => Math.Abs(f.Area - over * over) < over * over / 10));
        }
    }

    // A block with a spline side whose top edge is rounded by less than the wall: a speck of the round's offset was left where it ends
    [Fact]
    public void A_spline_sided_block_with_a_rounded_edge_keeps_one_room()
    {
        Point3D[] top = [new(0, 13.5, 0), new(10.65, 10, 0), new(21.3, 15.5, 0), new(35.5, 13.5, 0)];
        Part block = Extrude(FindRegions(new IShape[] { new Spline(top), new Polyline([top[^1], new Point3D(35.5, 0, 0), new Point3D(0, 0, 0), top[0]]) }).Value, 24).Value;
        block = Fillet(block, block.Edges().Where(e => e.GeometryKind != GeometryKind.Line && Math.Abs(e.Center().Z - 24) < 1e-6), 1.5).Value;
        Assert.Equal(11419.0535, block.Volume, 1e-3);
        Hollowed(block, 2.2, 11419.0535026 - 6028.62885, 1e-3);
    }

    // A block with a low boss and a blind hole on its top, hollowed by more than the boss's radius, so that the round join along the boss's foot is moved
    // past its own middle. The part of the join that passes over itself closed a scrap of 4.23 beside the room of 619.99, within the block's side, where
    // no point is deeper than about 6.21. What this guards: 0.13.1 makes this hollow, in seconds, and it should hold 22,086.1446. 0.13.1's kernel made both
    // solids, with nothing said, and its Hollow was right only because it took the first shell alone; since each shell is kept (kernel decision 87903) this
    // was refused as folded on Windows, and on a Mac hadn't ended after 90 s, until the scraps were dropped (96152). The room is integrated over the plan
    // from the depth its roof is at: under the block's top, the boss's foot (a ring) and the hole's floor and side, whichever is lowest (here always the hole's floor)
    [Fact]
    public void A_block_with_a_boss_and_a_blind_hole_keeps_one_room()
    {
        const double x = 26.95, y = 28.4, z = 29.5, boss = 4.15, hole = 2.1, deep = 7.4, t = 8.6;
        Part block = Placement.Translation(x / 2, y / 2, z / 2) * new Box(x, y, z);
        block += Placement.Translation(20.2, 17.15, z + 1.625) * new Cylinder(boss, 5.25);
        block -= Placement.Translation(13.65, 11.2, z - deep + 20) * new Cylinder(hole, 40);
        double volume = x * y * z + Math.PI * (boss * boss * 4.25 - hole * hole * deep);
        Assert.Equal(volume, block.Volume, 1e-6);
        const int n = 2000;
        double room = 0, dx = (x - 2 * t) / n, dy = (y - 2 * t) / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double px = t + (i + 0.5) * dx, py = t + (j + 0.5) * dy;
                double inBoss = boss - Math.Sqrt((px - 20.2) * (px - 20.2) + (py - 17.15) * (py - 17.15));
                double offHole = Math.Max(0, Math.Sqrt((px - 13.65) * (px - 13.65) + (py - 11.2) * (py - 11.2)) - hole);
                double roof = z - (inBoss > 0 ? Math.Sqrt(t * t - inBoss * inBoss) : t);
                if (offHole < t)
                    roof = Math.Min(roof, z - deep - Math.Sqrt(t * t - offHole * offHole));
                room += Math.Max(0, roof - t) * dx * dy;
            }
        }
        Assert.Equal(22086.1446, volume - room, 1e-3);
        Result<Part> made = Hollow(block, -t, new ModelOffsetOptions { Join = JoinKind.Arc });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume - room, made.Value.Volume, 1e-3);
        Assert.Single(made.Value.Solids());
        Assert.Equal(2, made.Value.Shells().Count);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity >= Severity.Warning && d.Code != Kerf.Measurement.MeasurementDiagnostics.BoxMeasured);
        // 0.13.1 gave the scrap with the room here, 624.219, with nothing said
        Result<Part> left = Offset(block, -t, new ModelOffsetOptions { Join = JoinKind.Arc });
        Assert.True(left.IsSuccess, left.Error?.Message);
        Assert.Equal(room, left.Value.Volume, 1e-3);
        Assert.Single(left.Value.Solids());
    }
}
