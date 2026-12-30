// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Hollows with several rooms (decisions 89303, 89306 and 89307): each room is there, or the hollow is refused, over a range of walls. The volumes are
/// worked out from the sizes, not measured from Kerf.
/// </summary>
public class OffsetRoomsTests
{
    private static OffsetOptions With(JoinKind join) => new() { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = join };

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Solid One(Shape shape) => shape.AllSolids().Single();

    private static Face At(Shape part, double x, double y, double z) =>
        part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true).Center.DistanceTo(new Point3D(x, y, z)) < 1e-3);

    private static double Sum(Func<double, double> of, double from, double to)
    {
        const int n = 20000;
        double sum = 0, step = (to - from) / n;
        for (int i = 0; i < n; i++)
        {
            sum += of(from + (i + 0.5) * step);
        }
        return to > from ? sum * step : 0;
    }

    // A rod of radius 11, 28 long, with a square hole through it that stands on its edge. Mitred, the hole's lining reaches past the ends' walls,
    // so four rooms alike are left, two beside the hole at each end. Swept over the walls in which all four are there, one was lost at many
    [Theory]
    [InlineData(5)]
    [InlineData(7)]
    public void The_four_rooms_about_a_hole_through_a_rod_are_there_or_it_is_refused(double w)
    {
        Shape rod = Solid.Cylinder(11, 28).Value.Shape;
        Shape hole = Solid.Box(60, w, w, new Frame3D(new Point3D(-30, 0, 14 - w * Math.Sqrt(0.5)), new Direction3D(0, -Math.Sqrt(0.5), Math.Sqrt(0.5)), Direction3D.UnitX)).Value.Shape;
        Solid part = One(rod.Cut(hole).Value.Shape);
        for (double t = 4.3; t < 5.65; t += 0.1)
        {
            double r = 11 - t, high = 14 - t, a = (w / 2 + t) * Math.Sqrt(2);
            if (a <= high)
            {
                continue;
            }
            double rooms = 4 * Sum(y => 2 * Math.Sqrt(r * r - y * y) * (high - a + y), a - high, r);
            Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([], -t, With(JoinKind.Intersection));
            if (made.IsSuccess)
            {
                // With no openings it is the rooms, the solid moved inwards
                Assert.Equal(rooms, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-2 + 1e-3 * rooms);
            }
        }
    }

    // A block 40 x 30 x 24 with a hole 10 square through it, open at a wall of the hole: the room comes to that wall's plane, as wide as the walls
    // beside it are moved. Past 5 thick it parts in two, and one of them was filled in where round joins were asked for
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_block_open_at_a_wall_of_a_hole_through_it_has_all_its_rooms_or_is_refused(JoinKind join)
    {
        Solid part = One(Box(0, 0, 0, 40, 30, 24).Cut(Box(15, 10, -1, 25, 20, 25)).Value.Shape);
        int built = 0;
        foreach (double t in new[] { 1.5, 2, 3, 4.5, 5.5, 6, 6.5, 7, 7.4, 8, 9 })
        {
            // The room's width at y, left of the hole's lining and right of the plane opened
            double Wide(double y)
            {
                double past = Math.Max(0, Math.Max(10 - y, y - 20));
                if (past >= t)
                {
                    return 40 - 2 * t;
                }
                double lining = join == JoinKind.Arc ? Math.Sqrt(t * t - past * past) : t;
                return Math.Max(0, 15 - lining - t) + 15 - t;
            }
            double room = (24 - 2 * t) * Sum(Wide, t, 30 - t);
            Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([At(part, 25, 15, 12)], -t, With(join));
            if (made.IsSuccess)
            {
                built++;
                Assert.Equal((1200 - 100) * 24 - room, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3 * room);
            }
        }
        Assert.True(built >= 6, $"{built} of 11 were made");
    }

    // Open round a pocket, the pocket's lining is joined to nothing: two solids, which ThickSolid gives with a warning, and Hollow, which gives one, doesn't
    [Theory]
    [InlineData(1.5)]
    [InlineData(2)]
    [InlineData(3)]
    public void A_wall_in_two_solids_is_given_with_a_warning(double t)
    {
        Solid part = One(Box(0, 0, 0, 60, 50, 40).Cut(Box(20, 15, 25, 42, 33, 41)).Value.Shape);
        Face top = part.AsShape().AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 40) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([top], -t, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.NotConnectedShell);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.True(said.TryGetValue("solids", out double count));
        Assert.Equal(2, count);
        double cup = (22 + 2 * t) * (18 + 2 * t) * (15 + t) - 22 * 18 * 15, box = 120000 - (60 - 2 * t) * (50 - 2 * t) * (40 - t);
        double[] solids = [.. made.Value.Shape.AllSolids().Select(static s => s.AsShape().IntegrateVolumeOrThrow()).Order()];
        Assert.Equal(2, solids.Length);
        Assert.Equal(Math.Min(cup, box), solids[0], 1e-6);
        Assert.Equal(Math.Max(cup, box), solids[1], 1e-6);

        Result<ShapeWithHistory<Solid>> one = part.Hollow([top], -t, With(JoinKind.Intersection));
        Assert.True(one.IsFailure);
        Assert.Contains("ThickSolid gives them all", string.Concat(one.Diagnostics.Select(static d => d.Message)), StringComparison.Ordinal);
    }

    // Eight round bosses on an opened plate are eight caps beside a tray. How far apart they are is told by the faces near one another, not from solid to solid
    [Fact]
    public void A_plate_opened_round_eight_bosses_is_nine_solids()
    {
        Shape plate = Box(0, 0, 0, 200, 100, 20);
        for (int i = 0; i < 8; i++)
        {
            plate = plate.Fuse(Solid.Cylinder(8, 18, new Frame3D(new Point3D(30 + 45 * (i / 2), 25 + 50 * (i % 2), 10), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        }
        Solid part = One(plate);
        Face top = part.AsShape().AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 20) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([top], -3, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.NotConnectedShell);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.True(said.TryGetValue("solids", out double count));
        Assert.Equal(9, count);
        Assert.Equal(9, made.Value.Shape.AllSolids().Count());
        double tray = 200 * 100 * 20 - 194 * 94 * 17, cap = Math.PI * (64 * 8 - 25 * 5);
        Assert.Equal(tray + 8 * cap, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // The cup stands 0.4 clear of a wall. How loosely the corners are recorded says nothing of that: at 0.05 the two were taken to touch, and it was refused
    [Theory]
    [InlineData(1e-7)]
    [InlineData(0.01)]
    [InlineData(0.05)]
    [InlineData(0.2)]
    public void Two_solids_with_a_clear_gap_are_given_however_loosely_the_corners_are_recorded(double loose)
    {
        Shape part = new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().WithTolerance(One(Box(0, 0, 0, 60, 40, 30).Cut(Box(6.4, 12, 14, 42, 28, 31)).Value.Shape).AsShape(), loose);
        Face top = part.AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 30) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([top], -3, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(2, made.Value.Shape.AllSolids().Length);
        double walls = 60 * 40 * 30 - 54 * 34 * 27, cup = (35.6 + 6) * 22 * 19 - 35.6 * 16 * 16;
        Assert.Equal(walls + cup, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A cup, or the walls, gone whole out of the two is one solid, so nothing asks whether each has its faces: that the wall reaches every face kept is asked
    [Theory]
    [InlineData(24, 16, 16, true)]
    [InlineData(24, 16, 16, false)]
    [InlineData(2, 2, 2, true)]
    public void A_wall_that_lost_one_of_its_two_solids_whole_is_told(double x, double y, double deep, bool withoutTheCup)
    {
        Shape pocket = Box(30 - x / 2, 20 - y / 2, 30 - deep, 30 + x / 2, 20 + y / 2, 31), part = One(Box(0, 0, 0, 60, 40, 30).Cut(pocket).Value.Shape).AsShape();
        Face top = part.AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 30) < 1e-6));
        Shape left = withoutTheCup ? Box(0, 0, 0, 60, 40, 30).Cut(Box(3, 3, 3, 57, 37, 31)).Value.Shape
            : Box(27 - x / 2, 17 - y / 2, 27 - deep, 33 + x / 2, 23 + y / 2, 30).Cut(pocket).Value.Shape;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Diagnostic? told = OffsetReach.Check(part, -3, join, One(left).AsShape(), [top], OffsetReach.Kind.Wall, "The wall", CancellationToken.None);
            Assert.Equal(OffsetDiagnostics.FaceLeftOut, told?.Code);
        }
    }

    // Of the same rod, the two values given out before, from 5.4 up, were for half of the rooms (53.506 at 5.4). By a sum over sections, and
    // by a count of 1.5 million points spread evenly: 107.01 and 56.22
    [Theory]
    [InlineData(5.4, 107.02)]
    [InlineData(5.6, 56.18)]
    public void Half_the_rooms_of_a_rod_are_not_given_for_all(double t, double rooms)
    {
        Shape rod = Solid.Cylinder(11, 28).Value.Shape;
        Shape hole = Solid.Box(60, 5, 5, new Frame3D(new Point3D(-30, 0, 14 - 5 * Math.Sqrt(0.5)), new Direction3D(0, -Math.Sqrt(0.5), Math.Sqrt(0.5)), Direction3D.UnitX)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = One(rod.Cut(hole).Value.Shape).AsShape().ThickSolid([], -t, With(JoinKind.Intersection));
        if (made.IsSuccess)
        {
            Assert.Equal(rooms, made.Value.Shape.IntegrateVolumeOrThrow(), 0.05);
        }
    }

    // Round joins, a slot 4 wide opened at one side, and so open: the far side's wall ends at the opening's plane, also where the wall is wider than the
    // slot (decision 89308, the owner's ruling)
    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    public void A_slot_narrower_than_the_wall_is_opened_at_one_side(double t)
    {
        Shape part = Slotted();
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([At(part, 22, 15, 14)], -t, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        // Under the slot the wall is rounded about the floor's edge kept, and ends at the opening's plane at the other
        double under = Sum(h => 40 - 2 * t - 4 - Math.Sqrt(t * t - h * h), 0, Math.Min(t, 8 - t)) + Math.Max(0, 8 - 2 * t) * (40 - 2 * t);
        double rooms = (30 - 2 * t) * (under + (12 - t) * (40 - 2 * t - 4 - t));
        Assert.Equal(22560 - rooms, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    private static Shape Slotted() => One(Box(0, 0, 0, 40, 30, 20).Cut(Box(18, -1, 8, 22, 31, 21)).Value.Shape).AsShape();

    // A round pocket in a block, wider than the hole above it, its floor opened, and its roof nearer the floor than the wall is thick. The roof's wall doesn't
    // come back through the floor. By each part: its sizes; the pocket's radius, floor and roof; the hole's radius; the wall; and the volume, as 0.13.1 has it
    [Theory]
    [InlineData(34, 33.5, 18.5, 6.5, 13, 15, 2.5, 5, 16151.0509)]
    [InlineData(43.5, 42, 26, 7, 16, 22, 3.5, 6.6, 37230.2762)]
    [InlineData(67.5, 60.5, 29, 7, 20, 25, 3.5, 6.4, 76702.9151)]
    [InlineData(53, 46, 24.5, 8, 16, 20.5, 5, 5, 37924.3141)]
    [InlineData(50, 64.5, 27.5, 7.5, 19, 23, 4.5, 4.8, 49751.4588)]
    [InlineData(38, 49, 23, 5.5, 15, 18.5, 3, 3.7, 23650.0235)]
    [InlineData(59, 43.5, 25.5, 5.5, 18.5, 21, 3, 3.2, 28705.2785)]
    public void The_floor_of_a_pocket_wider_than_its_mouth_stays_open(double x, double y, double z, double wide, double floor, double roof, double mouth, double t, double right)
    {
        Shape part = Pocketed(x, y, z, wide, floor, roof, mouth);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([At(part, x / 2, y / 2, floor)], -t, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
        if (t == 5 && x == 34)
        {
            // Worked out by hand: under the floor's plane the box alone, over it the pocket's side has its wall
            double whole = 34 * 33.5 * 18.5 - Math.PI * (6.5 * 6.5 * 2 + 2.5 * 2.5 * 3.5), room = 24 * 23.5 * 8.5 - Math.PI * 11.5 * 11.5 * 0.5;
            Assert.Equal(whole - room, right, 1e-3);
        }
    }

    private static Shape Pocketed(double x, double y, double z, double wide, double floor, double roof, double mouth) =>
        One(Box(0, 0, 0, x, y, z).Cut(Upright(wide, x / 2, y / 2, floor, roof)).Value.Shape.Cut(Upright(mouth, x / 2, y / 2, floor, z + 1)).Value.Shape).AsShape();

    // What the wall of the face across would add if it came back through the opening, planted whole or in part in the right wall of two parts: every one of
    // them is told, by the check of rooms or by that of depths, and so is a wall too thin. Straight behind the opening, 0 (in the round part with what holds it); beside it, 1 to 6
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_wall_that_comes_back_through_an_opening_is_told(bool round)
    {
        Shape part = round ? Pocketed(34, 33.5, 18.5, 6.5, 13, 15, 2.5) : Slotted();
        Face open = round ? At(part, 17, 16.75, 13) : At(part, 22, 15, 14);
        Shape right = part.ThickSolid([open], -5, With(JoinKind.Arc)).Value.Shape;
        Assert.Null(Told(right));

        Shape? about = round ? Solid.Torus(6.5, 5, new Frame3D(new Point3D(17, 16.75, 15), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape : null;
        // Beside the opening, from its plane down or across by so much, and along it from one place to another
        Shape Beside(double from, double to, double y0, double y1) => round
            ? Upright(12, 17, 16.75, 13 - to, 13 - from).Cut(Upright(6.5, 17, 16.75, 0, 18)).Value.Shape.Intersect(about!.Value).Value.Shape.Intersect(Box(0, y0, 0, 34, y1, 18)).Value.Shape
            : Box(22, y0, 5 + from, 26, y1, 5 + to).Intersect(Solid.Cylinder(5, 30, new Frame3D(new Point3D(18, 0, 8), Direction3D.UnitY, Direction3D.UnitX)).Value.Shape).Value.Shape;
        (double y, double end) = round ? (5, 28.5) : (5, 25);
        Shape[] fills =
        [
            round ? Upright(6.5, 17, 16.75, 10, 13).Cut(Upright(2.5, 17, 16.75, 9, 14)).Value.Shape.Fuse(Beside(0, 3, y, end)).Value.Shape : Box(22, 5, 8, 23, 25, 15),
            Beside(0, 3, y, end),
            Beside(0, 2, y, end),
            Beside(0, 2.9, y, end),
            Beside(0, 3, y + 4, end - 6),
            round ? Upright(7.1, 17, 16.75, 10, 13).Cut(Upright(6.5, 17, 16.75, 9, 14)).Value.Shape : Box(22, 5, 5, 22.6, 25, 8),
            round ? Upright(7.1, 17, 16.75, 11, 13).Cut(Upright(6.5, 17, 16.75, 9, 14)).Value.Shape : Box(22, 5, 5, 22.6, 25, 7),
        ];
        for (int i = 0; i < fills.Length; i++)
        {
            Shape planted = right.Fuse(fills[i]).Value.Shape;
            Assert.True(planted.IntegrateVolumeOrThrow() > right.IntegrateVolumeOrThrow() + 1, $"fill {i} adds nothing");
            Assert.True(Told(planted) is not null, $"fill {i} of {fills[i].IntegrateVolumeOrThrow():F3} wasn't told");
        }
        Assert.NotNull(Told(right.Cut(round ? Box(4, 5, 5, 6, 28.5, 12) : Box(34, 5, 5, 36, 25, 15)).Value.Shape));

        Diagnostic? Told(Shape wall) => OffsetRooms.Lost(part, [open], -5, JoinKind.Arc, [], wall, true, "The wall", CancellationToken.None)
            ?? OffsetDepths.Check(part, [open], -5, JoinKind.Arc, wall, "The wall");
    }

    // A kept face that lies above an opened one by less than the wall, on one side or all round: the round end of its wall would go on past the side between
    // them and leave a strip beneath the opening, 1.2 to 59 mm³ more than is right in the first five (decision 89308). It is refused, and says where the strip is
    [Theory]
    [InlineData("step", 2.9, 3)]
    [InlineData("step", 4.8, 5)]
    [InlineData("step", 1.9, 2)]
    [InlineData("boss", 2.2, 3)]
    [InlineData("boss", 4.5, 5)]
    [InlineData("round boss", 2.9, 3)]
    [InlineData("pocket", 2.9, 3)]
    [InlineData("slot", 2.9, 3)]
    [InlineData("step", 2.999, 3)]
    [InlineData("pocket", 2.999, 3)]
    [InlineData("slot", 2.999, 3)]
    [InlineData("collar", 2.2, 3)]
    [InlineData("collar", 2.9, 3)]
    [InlineData("collar", 2.999, 3)]
    [InlineData("spigot", 1.8, 2)]
    [InlineData("cover", 1.8, 2)]
    [InlineData("cover", 1.2, 1.5)]
    [InlineData("key", 1.8, 2)]
    [InlineData("corner", 2.9, 3)]
    [InlineData("step over a hole", 2.9, 3)]
    public void A_strip_of_wall_beneath_an_opening_beside_a_low_step_is_refused(string shape, double rise, double t)
    {
        Shape block = Box(0, 0, 0, 40, shape is "boss" or "round boss" ? 40 : 30, 20);
        Shape part = One((shape switch
        {
            "step" => block.Fuse(Box(0, 0, 19, 18, 30, 20 + rise)),
            "boss" => block.Fuse(Box(14, 14, 19, 26, 26, 20 + rise)),
            "round boss" => block.Fuse(Rod(6, 19, 20 + rise)),
            "pocket" => block.Cut(Box(14, 9, 20 - rise, 26, 21, 30)),
            "slot" => block.Cut(Box(14, -1, 20 - rise, 26, 31, 30)),
            "spigot" => Rod(15, 0, 20).Fuse(Rod(8, 19, 20 + rise)),
            "cover" => Box(0, 0, 0, 80, 50, 20).Fuse(Box(10, 10, 19, 70, 40, 20 + rise)),
            "corner" => block.Fuse(Box(0, 0, 19, 18, 15, 20 + rise)),
            // The hole's wall is beneath the opening too, rightly and nearer the step's foot, and the strip shows only from 0.1 past it
            "step over a hole" => block.Fuse(Box(0, 0, 19, 18, 30, 20 + rise)).Value.Shape.Cut(Box(9.5, -1, 12.5, 15.5, 31, 18.5)),
            "key" => Box(0, 0, 0, 60, 40, 20).Fuse(Box(20, 18, 19, 40, 22, 20 + rise)),
            _ => block.Fuse(Box(-rise, 0, -rise, 40 + rise, 4, 20 + rise)),
        }).Value.Shape).AsShape();
        double level = shape is "pocket" or "slot" ? 20 - rise : 20;
        Face open = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > level - 0.01 && b.Maximum.Z < level + 0.01);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([open], -t, With(JoinKind.Arc));
        Assert.False(made.IsSuccess);
        // That comes before the reasons of the ways tried first, with the place, and at the step's foot what to do
        Assert.StartsWith("The thick solid isn't right: wall is left beneath the opened face at (", made.Error!.Message, StringComparison.Ordinal);
        Assert.EndsWith(shape == "step over a hole" ? "). The wall is too thick to leave it open there."
            : string.Create(CultureInfo.InvariantCulture, $"beside a rise of {rise:G4}, lower than the wall of {t:G4}. A wall thinner than the rise may work."), made.Error.Message, StringComparison.Ordinal);

        // Nor turned in space
        int at = Array.FindIndex([.. part.AllFaces()], f => f.IsSame(open));
        part = part.Moved(Turn);
        Assert.False(part.ThickSolid([part.AllFaces()[at]], -t, With(JoinKind.Arc)).IsSuccess);

        static Shape Rod(double r, double from, double to) => Solid.Cylinder(r, to - from, new Frame3D(new Point3D(20, 20, from), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
    }

    // The face above slants down towards the opening, so its wall comes down further than it is thick, and beneath the opened floor where the side is higher than
    // the wall too, by 0.01 to 361 mm³ here. A keyway's floor is clear from r - sqrt((r - t)² - (w / 2)²) deep on, a slope's from t / cos of its angle (decision 89308)
    [Theory]
    [InlineData("key", 12, 6, 3, 3.3)]
    [InlineData("key", 12, 6, 3, 3.35)]
    [InlineData("key", 12, 6, 3, 3.4)]
    [InlineData("key", 12, 6, 3, 3.5)]
    [InlineData("key", 20, 12, 4, 5)]
    [InlineData("through key", 20, 10, 3, 0.9)]
    [InlineData("through key", 12, 6, 3, 2.1)]
    [InlineData("through key", 12, 6, 3, 3.3)]
    [InlineData("slope", 45, 0, 3, 3)]
    [InlineData("slope", 45, 0, 3, 3.373)]
    [InlineData("slope", 60, 0, 3, 2)]
    [InlineData("slope", 60, 0, 3, 5.7)]
    [InlineData("mitred slope", 60, 0, 3, 5.4)]
    [InlineData("slope", 30, 5, 3, 3.5)]
    [InlineData("slope", 30, 15, 3, 4.5)]
    [InlineData("leaning boss", 0.3, 0, 3, 2.997)]
    public void Wall_that_comes_down_a_slant_beneath_an_opening_is_refused(string shape, double size, double other, double t, double rise)
    {
        (Shape part, double level) = Slanting(shape, size, other, rise);
        OffsetOptions options = With(shape.StartsWith("mitred", StringComparison.Ordinal) ? JoinKind.Intersection : JoinKind.Arc);
        Assert.False(part.ThickSolid([Floor(part, level)], -t, options).IsSuccess);
        // Nor turned in space, nor far from the origin
        int at = Array.FindIndex([.. part.AllFaces()], f => f.IsSame(Floor(part, level)));
        part = part.Moved(Turn);
        Assert.False(part.ThickSolid([part.AllFaces()[at]], -t, options).IsSuccess);
        part = part.Moved(Transform3D.Translation(new Vector3D(1013.7, -987.1, 1009.3)));
        Assert.False(part.ThickSolid([part.AllFaces()[at]], -t, options).IsSuccess);
    }

    // A step whose top has a channel across it that falls from the side at 45 degrees, narrow beside the length of the step: the strip is no longer than the channel is wide.
    // And one whose whole top falls so, over a round hole along it: the hole's own wall is right under the strip, which goes straight down into that and not into the room
    [Theory]
    [InlineData(300, 3, 3.5, 0, false)]
    [InlineData(300, 1, 3.5, 0, false)]
    [InlineData(300, 3, 3.9, 0, false)]
    [InlineData(300, 2, 2.9, 0, false)]
    [InlineData(300, 3, 4.5, 0, true)]
    [InlineData(30, 32, 3.5, 21.726, false)]
    [InlineData(30, 32, 3.5, 22.073, false)]
    [InlineData(30, 32, 3, 22.717, false)]
    [InlineData(30, 32, 4.5, 22.073, true)]
    public void A_strip_is_found_however_short_and_over_the_wall_of_a_hole(double length, double wide, double rise, double hole, bool made)
    {
        Shape above = Box(-40, (length - wide) / 2, 20 + rise, 60, (length + wide) / 2, 80)
            .Moved(Transform3D.Rotation(new Axis3D(new Point3D(18, 0, 20 + rise), new Direction3D(0, -1, 0)), Angle.FromDegrees(45))).Intersect(Box(12, -2, 0, 19, length + 2, 45)).Value.Shape;
        Shape part = Box(0, 0, 0, 40, length, 20).Fuse(Box(0, 0, 0, 18, length, 31)).Value.Shape.Cut(above).Value.Shape;
        if (hole > 0)
        {
            part = part.Cut(Solid.Cylinder(3, length + 10, new Frame3D(new Point3D(hole, -5, 15), Direction3D.UnitY, Direction3D.UnitX)).Value.Shape).Value.Shape;
        }
        part = One(part).AsShape();
        int at = Array.FindIndex([.. part.AllFaces()], f => f.IsSame(Floor(part, 20)));
        foreach (Shape placed in (Shape[])[part, part.Moved(Turn)])
        {
            Assert.Equal(made, placed.ThickSolid([placed.AllFaces()[at]], -3, With(JoinKind.Arc)).IsSuccess);
        }
    }

    // A bar whose two tops fall away from a slot along it, narrower than the two strips together are wide: they met, and the whole of the slot's floor came out shut
    [Theory]
    [InlineData(0.4, 3.5)]
    [InlineData(0.7, 3.5)]
    [InlineData(1.2, 3)]
    public void Strips_that_meet_over_the_whole_opening_are_found(double wide, double rise)
    {
        Shape bar = Box(-30, 0, -20, 30, 30, 20 + rise);
        foreach (int side in (int[])[1, -1])
        {
            bar = bar.Cut(Box(-40, -2, 0, 40, 32, 60).Moved(Transform3D.Rotation(new Axis3D(Point3D.Origin, new Direction3D(0, side, 0)), Angle.FromDegrees(45)))
                .Moved(Transform3D.Translation(new Vector3D(side * wide / 2, 0, 20 + rise)))).Value.Shape;
        }
        Shape part = One(bar.Cut(Box(-wide / 2, -1, 20, wide / 2, 31, 60)).Value.Shape).AsShape();
        Assert.False(part.ThickSolid([Floor(part, 20)], -3, With(JoinKind.Arc)).IsSuccess);
    }

    // From those depths on nothing is left, and the volumes are the part less its room, worked out by hand
    [Theory]
    [InlineData("key", 12, 6, 3, 3.52, 9091.0419)]
    [InlineData("key", 12, 6, 3, 3.6, 9094.4394)]
    [InlineData("key", 12, 6, 3, 4, 9123.3303)]
    [InlineData("key", 20, 12, 4, 5.1876, 23627.7961)]
    [InlineData("slope", 45, 0, 3, 4.272640687, 17944.4368)]
    public void Wall_that_ends_above_an_openings_plane_is_made(string shape, double size, double other, double t, double rise, double volume)
    {
        (Shape part, double level) = Slanting(shape, size, other, rise);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([Floor(part, level)], -t, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A shaft 40 long with a keyway, closed and 20 long or right through it; a step whose top rises to the side by one angle and along it by another, the side's height at the
    // middle given; and a boss that leans out. With the height of the face to open
    private static (Shape Part, double Level) Slanting(string shape, double size, double other, double rise)
    {
        switch (shape)
        {
            case "key" or "through key":
                Shape shaft = Solid.Cylinder(size, 40, new Frame3D(Point3D.Origin, Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
                double end = shape == "key" ? 10 : -1;
                return (One(shaft.Cut(Box(end, -other / 2, size - rise, 40 - end, other / 2, size + 1)).Value.Shape).AsShape(), size - rise);
            case "leaning boss":
                Shape boss = Solid.Cone(6, 6 + size * rise, rise, new Frame3D(new Point3D(20, 20, 20), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
                return (One(Box(0, 0, 0, 40, 40, 20).Fuse(boss).Value.Shape).AsShape(), 20);
            default:
                double across = Math.Tan(size * Math.PI / 180), along = Math.Tan(other * Math.PI / 180);
                Shape above = Box(-200, -200, 0, 200, 200, 200).Moved(Transform3D.Rotation(Direction3D.UnitZ, new Direction3D(-across, -along, 1)))
                    .Moved(Transform3D.Translation(new Vector3D(18, 15, 20 + rise)));
                Shape step = Box(0, 0, -20, 18, 30, 60).Cut(above).Value.Shape;
                return (One(step.Fuse(Box(18, 0, -20, 40, 30, 20)).Value.Shape).AsShape(), 20);
        }
    }

    private static readonly Transform3D Turn = Transform3D.Rotation(new Axis3D(new Point3D(3.7, -11.3, 5.1), new Direction3D(0.31, 0.72, -0.58)), Angle.FromDegrees(37.3));

    private static Face Floor(Shape part, double level) => part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b
        && Math.Abs(b.Minimum.Z - level) < 1e-3 && Math.Abs(b.Maximum.Z - level) < 1e-3);

    // A slot with two undercuts, the side of the upper one opened: the wall of the lip between them and that of the slot's mouth reach a little beneath the
    // opening's plane by a way through the solid, and are right there. The strip's check mustn't take them for one
    [Fact]
    public void A_wall_that_reaches_beneath_an_opening_through_the_solid_is_no_strip()
    {
        Shape part = Box(-22.75, -19.5, 0, 22.75, 19.5, 22);
        foreach ((double half, double from, double to) in new[] { (3.5, 19.5, 23.0), (6.5, 15, 19.5), (4, 12.5, 15), (6, 9.5, 12.5) })
        {
            part = part.Cut(Box(-half, -20, from, half, 20, to)).Value.Shape;
        }
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([At(part, 6.5, 0, 17.25)], -6.8, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(32533.5216, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // As high or as deep as the wall there is no strip, and the pocket's floor is hollowed open: 40 x 30 x 20 less the pocket, less a room 34 x 24 x 14
    [Fact]
    public void A_pocket_as_deep_as_the_wall_is_hollowed_with_its_floor_open()
    {
        Shape part = One(Box(0, 0, 0, 40, 30, 20).Cut(Box(14, 9, 17, 26, 21, 30)).Value.Shape).AsShape();
        Face open = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > 16.99 && b.Maximum.Z < 17.01);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([open], -3, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.ToString());
        Assert.Equal(12144, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A round at the foot of a step, or along both edges of a slot's floor, runs on smoothly from the opened face. Its wall ends square to that face at the
    // round's edge, as an opened face stays open (decision 89313). Rounded about the edge it held a quarter disc of the wall more, 169.646 mm³ here for a step
    [Theory]
    [InlineData(false, 2.9, 0.4, 3, double.NaN)]
    [InlineData(false, 5, 0.4, 3, 12438.2910)]
    [InlineData(false, 5, 3, 3, 12557.1960)]
    [InlineData(false, 10, 1, 3, 13724.0309)]
    [InlineData(false, 10, 5, 3, 13919.3230)]
    [InlineData(false, 10, 2, 2, 9784.4779)]
    [InlineData(true, 10, 1, 3, 46874.9202)]
    [InlineData(true, 10, 3, 2, 32846.8848)]
    public void The_wall_of_a_round_at_the_foot_of_a_step_ends_at_its_edge(bool slot, double rise, double r, double t, double volume)
    {
        Shape part = One((slot ? Box(0, 0, 0, 80, 60, 30).Cut(Box(30, -1, 30 - rise, 50, 61, 40)) : Box(0, 0, 0, 40, 30, 20).Fuse(Box(0, 0, 10, 18, 30, 20 + rise))).Value.Shape).AsShape();
        double level = slot ? 30 - rise : 20;
        Edge[] feet = [.. part.AllEdges().Where(e => e.AsShape().BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.Z - level) < 0.01 && Math.Abs(b.Maximum.Z - level) < 0.01
            && b.Maximum.X - b.Minimum.X < 0.01 && b.Minimum.X is > 17 and < 51 and not (> 39 and < 41))];
        Assert.Equal(slot ? 2 : 1, feet.Length);
        part = One(part.Fillet(feet, r).Value.Shape).AsShape();
        Face open = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > level - 0.01 && b.Maximum.Z < level + 0.01);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([open], -t, With(JoinKind.Arc));
        if (double.IsNaN(volume))
        {
            // Lower than the wall, the round end of the wall under the step's top would leave a strip here too
            Assert.False(made.IsSuccess);
            return;
        }
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.ToString());
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
        // Turned in space the check of strips took a point beneath the round for one beneath the opening, as the box round the opening held it
        int at = Array.FindIndex([.. part.AllFaces()], f => f.IsSame(open));
        part = part.Moved(Turn);
        made = part.ThickSolid([part.AllFaces()[at]], -t, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A rib with both feet rounded, one side opened, mitred, as drawn and turned in space, where a point beneath the round was taken for one behind the opening
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_rib_with_rounded_feet_is_hollowed_with_its_side_open_whichever_way_it_lies(bool turned)
    {
        Shape part = One(Box(0, 0, 0, 56, 30, 20).Fuse(Box(25.9, 0, 10, 30.1, 30, 26)).Value.Shape).AsShape();
        Edge[] feet = [.. part.AllEdges().Where(e => e.AsShape().BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > 19.99 && b.Maximum.Z < 20.01 && b.Minimum.X > 25 && b.Maximum.X < 31 && b.Maximum.X - b.Minimum.X < 0.01)];
        Assert.Equal(2, feet.Length);
        part = One(part.Fillet(feet, 3).Value.Shape).AsShape();
        int at = Array.FindIndex([.. part.AllFaces()], f => f.IsSame(At(part, 30.1, 15, 24.5)));
        part = turned ? part.Moved(Turn) : part;
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([part.AllFaces()[at]], -3, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(17467.7655, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // The same round where the step's side is opened and the face at its foot is kept: the round runs on smoothly from the side too
    [Theory]
    [InlineData(1.05, 15687.6178)]
    [InlineData(3, 15777.9265)]
    public void The_wall_of_a_round_beside_an_opened_riser_ends_at_its_edge(double r, double volume)
    {
        Shape part = One(Box(0, 0, 0, 44, 30, 20).Fuse(Box(0, 0, 10, 19, 30, 29.9)).Value.Shape).AsShape();
        Edge foot = part.AllEdges().Single(e => e.AsShape().BoundsOrThrow(optimal: true) is var b && b.Minimum.X > 18.99 && b.Maximum.X < 19.01 && b.Minimum.Z > 19.99 && b.Maximum.Z < 20.01);
        part = One(part.Fillet([foot], r).Value.Shape).AsShape();
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([At(part, 19, 15, (20 + r + 29.9) / 2)], -3, With(JoinKind.Arc));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A round that falls away from the opened face has its wall straight in from its edge (decision 75003), and is no foot
    [Theory]
    [InlineData(1, 10121.5619)]
    [InlineData(3, 10070.0575)]
    [InlineData(5, 10131.6504)]
    [InlineData(8, 10204.7256)]
    public void A_block_with_a_rounded_top_edge_is_hollowed_with_its_top_open(double r, double volume)
    {
        Shape block = Box(0, 0, 0, 40, 30, 20);
        Edge edge = block.AllEdges().Single(e => e.AsShape().BoundsOrThrow(optimal: true) is var b && b.Minimum.X > 39.99 && b.Minimum.Z > 19.99);
        Shape part = One(block.Fillet([edge], r).Value.Shape).AsShape();
        Face open = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > 19.99);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Result<ShapeWithHistory<Shape>> made = part.ThickSolid([open], -3, With(join));
            Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.ToString());
            Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
        }
    }

    // A block with a pocket whose floor slopes to a drain hole, and the floor and a side opened: the walls of the other sides end at the floor's own plane, run
    // on, which isn't square to them. A sliver beneath a side's foot, a few hundredths thick, then has no wall, and that is right (decision 89306). The engine
    // makes it with one side and the floor named first. With the side named first, or the side across from it, it is refused, and said to be
    [Theory]
    [InlineData(3)]
    [InlineData(4.5)]
    public void The_walls_of_a_pocket_end_at_the_plane_of_its_sloping_floor(double t)
    {
        double slope = Math.Tan(Math.PI / 90), floor = 29 - 31.75 * slope;
        Shape pocket = Box(-31.75, -17, 20, 31.75, 17, 40).Cut(Under(new Point3D(31.75, 0, 29), 2)).Value.Shape;
        Shape part = Box(-45.75, -31, 0, 45.75, 31, 39.5).Cut(pocket).Value.Shape.Cut(Solid.Cylinder(3, 50, new Frame3D(new Point3D(0, 0, -5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        part = One(part).AsShape();
        Face OfPocket(Func<BoundingBox, bool> at) => part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Maximum.X < 32 && b.Minimum.X < -31 && at(b));
        Face bottom = OfPocket(b => b.Maximum.Z < 29.01 && b.Minimum.Z > 20), near = OfPocket(b => b.Maximum.Y < -16.99), far = OfPocket(b => b.Minimum.Y > 16.99);
        double whole = 91.5 * 62 * 39.5 - 63.5 * 34 * (39.5 - floor) - Math.PI * 9 * floor;
        double room = (91.5 - 2 * t) * (62 - 2 * t) * (39.5 - 2 * t) - (63.5 + 2 * t) * (34 + t) * (39.5 - t - floor) - Math.PI * (3 + t) * (3 + t) * (floor - t);
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([bottom, near], -t, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.ToString());
        Assert.Equal(whole - room, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
        foreach (Face[] openings in new Face[][] { [near, bottom], [bottom, far], [far, bottom] })
        {
            Result<ShapeWithHistory<Shape>> refused = part.ThickSolid(openings, -t, With(JoinKind.Intersection));
            Assert.False(refused.IsSuccess);
            Assert.Equal(OffsetDiagnostics.ShellOpen, refused.Error!.Code);
        }
    }

    // The same with a floor that falls from both ends to the middle and no hole, one end of the pocket opened: beyond that end's plane the floor has no wall
    [Fact]
    public void The_wall_beneath_a_pocket_ends_at_the_plane_of_its_opened_end()
    {
        const double t = 4.5;
        double slope = Math.Tan(Math.PI / 36), lowest = 27.5 - 43.5 * slope, down = t / Math.Cos(Math.PI / 36);
        Shape pocket = Box(-43.5, -13.5, 20, 43.5, 13.5, 40).Cut(Under(new Point3D(43.5, 0, 27.5), 5)).Value.Shape.Cut(Under(new Point3D(-43.5, 0, 27.5), -5)).Value.Shape;
        Shape part = Box(-56, -26, 0, 56, 26, 36.5).Cut(pocket).Value.Shape;
        Face end = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.X + 43.5) < 1e-3 && Math.Abs(b.Maximum.X + 43.5) < 1e-3);
        // The heights of the floor, summed from the middle
        double Floor(double x) => lowest * x + slope * x * x / 2;
        double whole = 112 * 52 * 36.5 - 27 * (36.5 * 87 - 2 * Floor(43.5));
        double room = 103 * 43 * 27.5 - 36 * ((32 + down) * 91.5 - Floor(43.5) - Floor(48));
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([end], -t, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.ToString());
        Assert.Equal(whole - room, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // All beneath a plane through a point, that rises by so many degrees along x
    private static Shape Under(Point3D at, double degrees)
    {
        double a = degrees * Math.PI / 180;
        Vector3D x = new(Math.Cos(a), 0, Math.Sin(a)), up = new(-Math.Sin(a), 0, Math.Cos(a));
        return Solid.Box(400, 400, 50, new Frame3D(at - x * 200 - new Vector3D(0, 200, 0) - up * 50, new Direction3D(up.X, up.Y, up.Z), new Direction3D(x.X, x.Y, x.Z))).Value.Shape;
    }

    // A slot or pocket with a lip, its floor opened, 7 beneath the lip. What lies across the opening is several faces: a T-slot's two strips, the four
    // corners of a cross, the ring about a round hole and about a square one. The floor stays open (decision 89308). The volumes are worked out by hand, those of
    // the cross as sums over sections. Four are refused still, as in 0.13.1, though a room remains beneath the floor and there is a right wall: the engine leaves
    // the offsets of faces out, and of the way by slabs nothing comes, or for the cross at 9 a wall 1.33 thick, which is told
    [Theory]
    [InlineData(0, 6, JoinKind.Arc, 38050.3185, true)]
    [InlineData(0, 9, JoinKind.Arc, 45434.4567, true)]
    [InlineData(1, 6, JoinKind.Intersection, 37561.875, true)]
    [InlineData(1, 6, JoinKind.Arc, 37262.5876, false)]
    [InlineData(1, 9, JoinKind.Arc, 44464.94, false)]
    [InlineData(2, 6, JoinKind.Arc, 38302.9778, true)]
    [InlineData(2, 9, JoinKind.Arc, 46015.924, false)]
    [InlineData(3, 6, JoinKind.Arc, 38275.938, true)]
    [InlineData(3, 9, JoinKind.Arc, 45988.8842, false)]
    public void A_floor_beneath_a_lip_stays_open_where_the_lip_is_nearer_than_the_wall(int lip, double t, JoinKind join, double right, bool isMade)
    {
        Shape part = Box(0, 0, 0, 40, 50.5, 25.5);
        part = lip switch
        {
            0 => part.Cut(Box(17.25, -1, 21, 22.75, 52, 26)).Value.Shape.Cut(Box(16.25, -1, 15, 23.75, 52, 22)).Value.Shape
                .Cut(Solid.Cylinder(1, 40, new Frame3D(new Point3D(20, 25.25, -5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape,
            1 => part.Cut(Box(17.25, -1, 21, 22.75, 52, 26)).Value.Shape.Cut(Box(-1, 22.5, 21, 41, 28, 26)).Value.Shape.Cut(Box(12, 17, 15, 28, 33, 22)).Value.Shape,
            2 => part.Cut(Solid.Cylinder(3, 10, new Frame3D(new Point3D(20, 25, 21), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape.Cut(Box(14, 19, 15, 26, 31, 22)).Value.Shape,
            _ => part.Cut(Box(17, 22, 21, 23, 28, 26)).Value.Shape.Cut(Box(14, 19, 15, 26, 31, 22)).Value.Shape,
        };
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([At(part, 20, lip == 0 ? 25.25 : 25, 15)], -t, With(join));
        Assert.True(made.IsSuccess || !isMade, made.Error?.Message);
        if (made.IsSuccess)
        {
            Assert.Empty(made.Diagnostics);
            Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 0.01);
        }
    }

    // A turned shaft, a disc of radius big between two stubs, with a hole through the disc from side to side. Mitred, the hole's lining and the disc's
    // walls leave a room about the stub on either side, and the engine fills them in. How deep they are, and so how much is lost, goes from
    // 0.35 of the wall to 0.0025; on a disc of 80 that is still 278 mm³. The volumes are sums over sections, by another hand than this check's
    [Theory]
    [InlineData(9.5, 8, 2, 98.15886, 3494.01175)]
    [InlineData(9.5, 8, 2.86, 79.06041, 3267.89444)]
    [InlineData(9.5, 8, 2.9, 78.55013, 3254.97375)]
    [InlineData(9.5, 6.633, 2, 80.86883, 3123.71800)]
    [InlineData(9.5, 6.6726, 2, 81.36161, 3134.45296)]
    [InlineData(20, 6.6165, 2, 89.24870, 9284.63625)]
    [InlineData(20, 6.633, 2, 98.03922, 9296.58024)]
    [InlineData(20, 6.6726, 2, 119.13659, 9325.24570)]
    [InlineData(40, 6.633, 2, 194.65986, 33702.81081)]
    [InlineData(40, 6.6726, 2, 331.70220, 33764.81978)]
    [InlineData(80, 6.633, 2, 636.88784, 132278.39960)]
    [InlineData(80, 6.6726, 2, 1304.60413, 132406.88850)]
    public void The_rooms_of_a_drilled_shaft_are_there_or_it_is_refused(double big, double step, double hole, double whole, double closed)
    {
        foreach (double scale in new[] { 1, 0.01, 100 })
        {
            Solid part = Shaft(5 * scale, big * scale, 3.5 * scale, 14 * scale, (14 + step) * scale, (26 + step) * scale, hole * scale, (14 + step / 2) * scale);
            RightOrRefused(part, 3.3 * scale, scale * scale * scale, whole, closed);
        }
    }

    // How loosely a part's faces, edges and corners are recorded to meet says nothing of where they are: the same shaft and disc, with nothing else changed
    [Theory]
    [InlineData(5, 9.5, 3.5, 14, 22, 34, 2, 18, 3.3, 98.15886, 3494.01175)]
    [InlineData(1, 2.4, 0.8, 3, 5, 8, 0.4, 4, 0.4, 13.00828, 36.23517)]
    [InlineData(5, 20, 3.5, 14, 20.699, 32.699, 2, 17.3495, 3.3, 133.20168, 9344.35582)]
    public void A_loose_recorded_tolerance_hides_no_room(double low, double big, double top, double z1, double z2, double z3, double hole, double at, double t, double whole, double closed)
    {
        foreach (double loose in new[] { 1e-4, 1e-3, 0.005, 0.01, 0.05 })
        {
            Shape part = Shaft(low, big, top, z1, z2, z3, hole, at).AsShape();
            part = new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().WithTolerance(part, loose);
            RightOrRefused(One(part), t, 1, whole, closed);
        }
    }

    private static Solid Shaft(double low, double big, double top, double z1, double z2, double z3, double hole, double at)
    {
        static Shape Turned(double r, double from, double to) => Solid.Cylinder(r, to - from, new Frame3D(new Point3D(0, 0, from), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape part = Turned(low, 0, z1).Fuse(Turned(big, z1, z2)).Value.Shape.Fuse(Turned(top, z2, z3)).Value.Shape;
        Shape drill = Solid.Cylinder(hole, 4 * big, new Frame3D(new Point3D(-2 * big, 0, at), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
        return One(part.Cut(drill).Value.Shape);
    }

    private static void RightOrRefused(Solid part, double t, double cubed, double whole, double closed)
    {
        Result<ShapeWithHistory<Shape>> moved = part.AsShape().Offset(-t, With(JoinKind.Intersection)), hollow = part.AsShape().ThickSolid([], -t, With(JoinKind.Intersection));
        IsRight(moved, whole, 1e-3);
        // With nothing open the kernel's thick solid is the room alone
        IsRight(hollow, whole, 1e-3);
        Assert.Equal(closed, part.AsShape().IntegrateVolumeOrThrow() / cubed - whole, 2e-3 + 1e-7 * closed);

        void IsRight(Result<ShapeWithHistory<Shape>> made, double right, double within)
        {
            if (made.IsSuccess)
            {
                double volume = made.Value.Shape.IntegrateVolumeOrThrow() / cubed;
                Assert.True(Math.Abs(volume - right) <= within, $"{volume:F5} for {right:F5}, t {t}: {string.Join("; ", made.Diagnostics.Select(static d => d.Code + " " + d.Message))}");
            }
        }
    }

    // As on the shaft, with a wide flat bar a little thicker than two walls, a hole across it
    [Fact]
    public void A_loose_recorded_tolerance_hides_no_room_in_a_flat_bar()
    {
        Shape bar = Box(-10, -30, 0, 10, 30, 6.06).Cut(Solid.Cylinder(1.8, 40, new Frame3D(new Point3D(-20, 0, 3.03), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape).Value.Shape;
        foreach (double loose in new[] { 1e-7, 1e-3, 0.01, 0.05 })
        {
            RightOrRefused(One(new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().WithTolerance(One(bar).AsShape(), loose)), 3, 1, 37.29605, 7031.12875);
        }
    }

    // What the check costs an ordinary hollow, counted and not timed: next to nothing where no faces but neighbors are within twice the wall
    [Theory]
    [InlineData(1, 1.5, false)]
    [InlineData(6, 1.5, false)]
    [InlineData(1, 2.5, true)]
    [InlineData(6, 2.5, true)]
    public void The_check_of_an_ordinary_hollow_takes_little_work(int pads, double t, bool asked)
    {
        Shape part = Box(0, 0, 0, 80, 40, 12);
        for (int i = 0; i < pads; i++)
        {
            part = part.Fuse(Box(4 + 12 * i, 10, 11, 12 + 12 * i, 30, 20)).Value.Shape;
        }
        Assert.True(One(part).AsShape().ThickSolid([At(part, 40, 20, 0)], -t, With(JoinKind.Arc)).IsSuccess);
        Assert.InRange(OffsetRooms.s_work, asked ? 1_000 : 0, asked ? 20_000 * (1 + pads) : 2_000);
    }

    // A boss over the brim of a pocket in a plate, all of it moved inwards. The rooms of the two are joined by a flat passage, twice the wall high, where the
    // boss stands on the plate: every side of it is a wall run on past its face. It was lost and nothing said (decision 89309). Where the boss's room
    // lies wholly over the pocket's walls there is no passage, and what the engine makes is right: that is still made
    [Theory]
    [InlineData(6, 1, false)]
    [InlineData(6, 0.6, false)]
    [InlineData(4, 1.5, false)]
    [InlineData(9, 2, false)]
    [InlineData(12, 1, false)]
    [InlineData(6, 3, true)]
    [InlineData(6, 4, true)]
    [InlineData(2, 1, true)]
    public void The_passage_beneath_a_boss_over_a_pockets_brim_is_there_or_it_is_refused(double apart, double t, bool isMade)
    {
        Shape plate = Box(-50, -50, 0, 50, 50, 50).Fuse(Boss(0, 0)).Value.Shape;
        Shape part = One(plate.Cut(Upright(10, apart, 0, 30, 50)).Value.Shape).AsShape();
        double side = 100 - 2 * t, boss = Math.PI * (10 - t) * (10 - t), pocket = Math.PI * (10 + t) * (10 + t);
        double right = side * side * (50 - 2 * t) - pocket * 20 + 2 * t * (boss - Common(10 - t, 10 + t, apart)) + (20 - 2 * t) * boss;
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { part.Offset(-t, With(JoinKind.Intersection)), part.ThickSolid([], -t, With(JoinKind.Intersection)) })
        {
            Assert.True(made.IsSuccess || !isMade);
            if (made.IsSuccess)
            {
                Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 0.01);
            }
        }
    }

    // What two circles have in common, their middles that far apart
    private static double Common(double r, double q, double d) => d <= Math.Abs(r - q) ? Math.PI * Math.Min(r, q) * Math.Min(r, q)
        : r * r * Math.Acos((d * d + r * r - q * q) / (2 * d * r)) + q * q * Math.Acos((d * d + q * q - r * r) / (2 * d * q))
            - 0.5 * Math.Sqrt((r + q - d) * (d + r - q) * (d - r + q) * (d + r + q));

    private static Shape Upright(double radius, double x, double y, double z0, double z1) =>
        Solid.Cylinder(radius, z1 - z0, new Frame3D(new Point3D(x, y, z0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Boss(double x, double y) => Upright(10, x, y, 50, 70);

    // Three bosses that run into one another on a plate, moved inwards: the room up each was lost, and given with a warning at most, as the mitre of the neck
    // between two of them was taken to fill the third. The right volumes are sums over sections
    [Theory]
    [InlineData(18, 332075.4975)]
    [InlineData(19.2, 331823.0427)]
    public void The_rooms_up_three_bosses_are_there_or_it_is_refused(double apart, double right)
    {
        Shape part = Box(-50, -50, 0, 50, 50, 50);
        foreach ((double x, double y) in new[] { (-apart / 2, 0.0), (apart / 2, 0.0), (0.0, apart * Math.Sqrt(3) / 2) })
        {
            part = part.Fuse(Boss(x, y)).Value.Shape;
        }
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().Offset(-4.9, With(JoinKind.Intersection));
        if (made.IsSuccess)
        {
            Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 0.05);
        }
    }

    // Where the work runs out the hollow is given with a warning that says so
    [Fact]
    public void A_check_that_runs_out_of_work_says_so()
    {
        Solid part = One(Box(0, 0, 0, 80, 40, 12).Fuse(Box(4, 10, 11, 12, 30, 20)).Value.Shape);
        OffsetRooms.Allowed.Value = 1;
        try
        {
            Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([At(part, 40, 20, 0)], -2.5, With(JoinKind.Arc));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified);
            Assert.Equal(Severity.Warning, said.Severity);
            Assert.Contains("ran out of the work it is allowed", said.Message, StringComparison.Ordinal);
        }
        finally
        {
            OffsetRooms.Allowed.Value = null;
        }
    }
}
