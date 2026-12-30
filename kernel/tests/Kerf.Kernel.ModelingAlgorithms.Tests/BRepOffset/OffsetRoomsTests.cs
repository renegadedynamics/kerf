// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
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

    // Round joins, a slot 4 wide opened at one side. The far side's wall, 5 all about it, would come 1 back behind the opening and shut it, or
    // it wouldn't: two solids, so neither is given (decision 89308). A wall thinner than the slot is wide has no such question
    [Theory]
    [InlineData(3, true)]
    [InlineData(5, false)]
    public void A_slot_narrower_than_the_wall_open_at_one_side_is_refused_and_says_why(double t, bool makes)
    {
        Shape part = Box(0, 0, 0, 40, 30, 20).Cut(Box(18, -1, 8, 22, 31, 21)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([At(part, 22, 15, 14)], -t, With(JoinKind.Arc));
        if (makes)
        {
            // Under the slot the wall is rounded about the floor's edge kept, and ends at the opening's plane at the other
            double under = Sum(h => 40 - 2 * t - 4 - Math.Sqrt(t * t - h * h), 0, Math.Min(t, 8 - t)) + Math.Max(0, 8 - 2 * t) * (40 - 2 * t);
            double rooms = (30 - 2 * t) * (under + (12 - t) * (40 - 2 * t - 4 - t));
            Assert.Equal(22560 - rooms, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
            return;
        }
        Assert.Equal(OffsetDiagnostics.Unverified, made.Error!.Code);
        Assert.Contains("lies 4 across the opening, nearer than the wall's thickness of 5", made.Error.Message, StringComparison.Ordinal);
    }

    // A slot or pocket with a lip, its floor opened, 7 beneath the lip. What lies across the opening is several faces: a T-slot's two strips, the four
    // corners of a cross, the ring about a round hole and about a square one. No one of them alone holds the points behind the opening
    [Theory]
    [InlineData(0, 6)]
    [InlineData(0, 9)]
    [InlineData(1, 6)]
    [InlineData(1, 9)]
    [InlineData(2, 6)]
    [InlineData(2, 9)]
    [InlineData(3, 6)]
    [InlineData(3, 9)]
    public void A_floor_beneath_a_lip_is_not_opened_where_the_lip_is_nearer_than_the_wall(int lip, double t)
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
        Result<ShapeWithHistory<Shape>> made = One(part).AsShape().ThickSolid([At(part, 20, lip == 0 ? 25.25 : 25, 15)], -t, With(JoinKind.Arc));
        if (t > 7)
        {
            Assert.False(made.IsSuccess, $"{(made.IsSuccess ? made.Value.Shape.IntegrateVolumeOrThrow() : 0):F5}");
        }
        else
        {
            Assert.True(made.IsSuccess || made.Error!.Code != OffsetDiagnostics.Unverified, made.Error?.Message);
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
