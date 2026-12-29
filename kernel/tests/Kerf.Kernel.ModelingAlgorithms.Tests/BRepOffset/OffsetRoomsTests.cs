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

    // Where the work runs out the hollow is refused and says why; it isn't given unchecked
    [Fact]
    public void A_check_that_runs_out_of_work_refuses()
    {
        Solid part = One(Box(0, 0, 0, 80, 40, 12).Fuse(Box(4, 10, 11, 12, 30, 20)).Value.Shape);
        OffsetRooms.Allowed.Value = 1;
        try
        {
            Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([At(part, 40, 20, 0)], -2.5, With(JoinKind.Arc));
            Assert.True(made.IsFailure);
            Assert.Equal(OffsetDiagnostics.Unverified, made.Error!.Code);
            Assert.Contains("couldn't be checked for a room filled in", made.Error.Message, StringComparison.Ordinal);
        }
        finally
        {
            OffsetRooms.Allowed.Value = null;
        }
    }
}
