// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// Faces moved through, onto and just short of what is in their way (issue 192, decision 3737), and moved where their area
/// grows and then shrinks (issue 183, decision 3738): each against where they meet and a volume worked out here.
/// </summary>
public class OffsetFacesMeetTests(ITestOutputHelper output)
{
    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + dx, y + dy, z + dz)).Value.Shape;

    private static Shape Upright(double x, double y, double z, double r, double h) =>
        Solid.Cylinder(r, h, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static Shape Ball(double x, double y, double z, double r) => Solid.Sphere(r, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static Shape Cut(Shape a, Shape b) => a.Cut(b).Value.Shape;

    private static Shape Fuse(Shape a, Shape b) => a.Fuse(b).Value.Shape;

    private static Shape Together(params Shape[] shapes)
    {
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Shape shape in shapes)
        {
            builder.Add(compound, shape);
        }
        return compound;
    }

    private static Face On(Shape s, Func<Point3D, bool> on) => s.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => on(v.Point)));

    private static Face Round(Shape s, SurfaceKind kind) => s.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == kind);

    private static bool Is(double a, double b) => Math.Abs(a - b) < 1e-9;

    private Diagnostic Met(Shape shape, Face[] faces, double distance, double? limit = null)
    {
        Result<ShapeWithHistory<Shape>> made = shape.OffsetFaces(faces, distance);
        output.WriteLine(made.IsSuccess ? $"{distance}: made, {made.Value.Shape.IntegrateVolume().Value:R}" : $"{distance}: {made.Error!.Code}: {made.Error.Message}");
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error!.Code);
        if (limit is { } most)
        {
            Assert.Equal(most, Assert.Single(made.Error.Values, v => v.Name == DiagnosticValue.Limit).Value, 1e-6);
        }
        return made.Error;
    }

    private void Made(Shape shape, Face[] faces, double distance, double volume)
    {
        Result<ShapeWithHistory<Shape>> made = shape.OffsetFaces(faces, distance);
        output.WriteLine(made.IsSuccess ? $"{distance}: made, {made.Value.Shape.IntegrateVolume().Value:R} for {volume:R}" : $"{distance}: {made.Error!.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-6 * volume);
    }

    // A plate 60 x 20 x 8 with a slot 20 x 6, 5 deep: its floor at 3 (issue 192: moved 4 it gave 8520, where a hole leaves 8640)
    private static (Shape Slotted, Face Floor) Slotted()
    {
        Shape slotted = Cut(Box(0, 0, 0, 60, 20, 8), Box(20, 7, 3, 20, 6, 20));
        return (slotted, On(slotted, p => Is(p.Z, 3)));
    }

    [Theory]
    [InlineData(-2)]
    [InlineData(-2.99)]
    [InlineData(-2.99999)]
    [InlineData(4)]
    public void A_slots_floor_moves_up_to_the_plates_bottom(double distance)
    {
        (Shape slotted, Face floor) = Slotted();
        Made(slotted, [floor], distance, 9600 - 120 * (5 - distance));
    }

    [Theory]
    [InlineData(-4)]
    [InlineData(-3)]
    public void A_slots_floor_moved_onto_or_through_the_plates_bottom_is_refused(double distance)
    {
        (Shape slotted, Face floor) = Slotted();
        Diagnostic refused = Met(slotted, [floor], distance, 3);
        Assert.True(refused.Shapes[0].IsSame(floor));
        Assert.True(refused.Shapes[1].IsSame(On(slotted, p => Is(p.Z, 0))));
    }

    [Fact]
    public void A_slots_end_moved_through_the_plates_end_is_refused()
    {
        (Shape slotted, _) = Slotted();
        Face end = On(slotted, p => Is(p.X, 40));
        Made(slotted, [end], -19, 9600 - 120 * 5 - 19 * 30);
        Assert.False(slotted.OffsetFaces([end], -21).IsSuccess);
        Assert.False(slotted.OffsetFaces([end], -20).IsSuccess);
    }

    // A round pocket of radius 5, 4 deep in a plate 10 thick, turned to stand on no axis
    [Theory]
    [InlineData(-5.999, true)]
    [InlineData(-6, false)]
    [InlineData(-7, false)]
    public void A_round_pockets_floor_on_a_turned_plate(double distance, bool fits)
    {
        Shape plate = Cut(Box(-20, -15, 0, 40, 30, 10), Upright(0, 0, 6, 5, 10));
        int floor = Array.FindIndex([.. plate.AllFaces()], f => f.AllVertices().All(v => Is(v.Point.Z, 6)));
        Shape turned = plate.Moved(Transform3D.Rotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 2, 0.5)), Angle.FromDegrees(37)));
        if (fits)
        {
            Made(turned, [turned.AllFaces()[floor]], distance, 12000 - Math.PI * 25 * (4 - distance));
        }
        else
        {
            Met(turned, [turned.AllFaces()[floor]], distance, 6);
        }
    }

    // A round dimple of radius 4 in the top of a plate 10 thick: its lowest point is 6 above the bottom, which it touches there alone
    [Theory]
    [InlineData(-5.99, true)]
    [InlineData(-6, false)]
    [InlineData(-6.5, false)]
    public void A_ball_shaped_dimple_grown_to_the_bottom(double distance, bool fits)
    {
        Shape plate = Cut(Box(-20, -15, 0, 40, 30, 10), Ball(0, 0, 10, 4));
        Face dimple = Round(plate, SurfaceKind.Sphere);
        if (fits)
        {
            Made(plate, [dimple], distance, 12000 - 2 * Math.PI * Math.Pow(4 - distance, 3) / 3);
        }
        else
        {
            Met(plate, [dimple], distance);
        }
    }

    // Two pockets 10 apart, of different depths, their facing walls moved towards each other: they meet halfway
    [Theory]
    [InlineData(-4.99, true)]
    [InlineData(-5, false)]
    [InlineData(-6, false)]
    public void Two_pockets_walls_moved_towards_each_other(double distance, bool fits)
    {
        Shape plate = Cut(Cut(Box(0, 0, 0, 40, 20, 10), Box(5, 6, 6, 10, 6, 10)), Box(25, 4, 4, 10, 10, 10));
        Face[] walls = [On(plate, p => Is(p.X, 15)), On(plate, p => Is(p.X, 25))];
        if (fits)
        {
            Made(plate, walls, distance, 8000 - 24 * (10 - distance) - 60 * (10 - distance));
        }
        else
        {
            Assert.False(plate.OffsetFaces(walls, distance).IsSuccess);
        }
    }

    // Two bosses of radius 3, 20 apart, their feet rounded 1: one's wall moves out until the rounds meet on the plate
    [Theory]
    [InlineData(11, true)]
    [InlineData(18, false)]
    public void A_boss_grown_towards_another(double distance, bool fits)
    {
        Shape plate = Fuse(Fuse(Box(0, 0, 0, 80, 60, 5), Upright(30, 30, 5, 3, 6)), Upright(50, 30, 5, 3, 6));
        Edge[] feet = [.. plate.AllEdges().Where(e => e.AllVertices().All(v => Is(v.Point.Z, 5) && v.Point.Y > 1 && v.Point.Y < 59))];
        Shape rounded = plate.Fillet(feet, 1).Value.Shape;
        Face wall = rounded.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Axis.Origin.X, 30));
        if (fits)
        {
            static double Foot(double r) => Math.PI * r * r * 6 + 2 * Math.PI * (1 - Math.PI / 4) * (r + (10 - 3 * Math.PI) / (3 * (4 - Math.PI)));
            Made(rounded, [wall], distance, 24000 + Foot(3 + distance) + Foot(3));
        }
        else
        {
            Assert.False(rounded.OffsetFaces([wall], distance).IsSuccess);
        }
    }

    // The same with the rounds overlapping on the plate, the walls apart: the fillet's join of the two held 0.19 more than the bosses,
    // rounded each by itself, hold together (18378.263 for 18378.077). Held to their union, by a Boolean
    [Theory]
    [InlineData(8.0, 1.2)]
    [InlineData(8.6, 1.2)]
    [InlineData(8.0, 0.5)]
    public void Two_rounds_that_run_into_each_other_are_right_or_refused(double distance, double second)
    {
        Shape Rounded(double x, double r, double round)
        {
            Shape one = Fuse(Box(0, 0, 0, 60, 40, 5), Upright(x, 20, 5, r, 6));
            return one.Fillet([one.AllEdges().Single(e => e.AllVertices().All(v => Is(v.Point.Z, 5) && v.Point.Y > 1 && v.Point.Y < 39))], round).Value.Shape;
        }
        // Walls 2 apart at 8 (20 + 3 + 8, 33 being the other's), the rounds 1.5 and 1.2 or 0.5
        Shape both = Fuse(Rounded(20, 3, 1.5), Rounded(36, 3, second));
        Face wall = both.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Axis.Origin.X, 20));
        Result<ShapeWithHistory<Shape>> made = both.OffsetFaces([wall], distance);
        double union = Fuse(Rounded(20, 3 + distance, 1.5), Rounded(36, 3, second)).IntegrateVolume().Value;
        output.WriteLine(made.IsSuccess ? $"{made.Value.Shape.IntegrateVolume().Value:R} for {union:R}" : made.Error!.Message);
        if (made.IsSuccess && made.Diagnostics.Length == 0)
        {
            Assert.Equal(union, made.Value.Shape.IntegrateVolume().Value, 1e-7 * union);
        }
    }

    // A pin of radius 0.3 and height 0.05 stands 12.6 from the axis of a boss of radius 10 whose foot is rounded 2: its wall out 1.5, the round covers the
    // pin, and the fillet took it away without a word
    [Fact]
    public void A_round_put_back_over_a_pin_is_refused()
    {
        Shape boss = Fuse(Box(0, 0, 0, 60, 40, 10), Upright(30, 20, 10, 10, 10));
        Edge foot = boss.AllEdges().Single(e => e.AllVertices().All(v => Is(v.Point.Z, 10) && Math.Abs(v.Point.Y - 20) < 11 && Math.Abs(v.Point.X - 30) < 11));
        Shape pinned = Fuse(boss.Fillet([foot], 2).Value.Shape, Upright(42.6, 20, 10, 0.3, 0.05));
        Face wall = pinned.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 10));
        Result<ShapeWithHistory<Shape>> made = pinned.OffsetFaces([wall], 1.5);
        output.WriteLine(made.IsSuccess ? $"{made.Value.Shape.AllFaces().Length} faces of {pinned.AllFaces().Length}" : made.Error!.Message);
        Assert.False(made.IsSuccess);
    }

    // One solid of a part moved towards another (issue 192: 14400 for 13600), into it, onto it, and round it touching nothing
    [Theory]
    [InlineData(14, 0)]
    [InlineData(15, 15)]
    [InlineData(20, 15)]
    [InlineData(50, 15)]
    public void One_solid_moved_towards_another(double distance, double limit)
    {
        Shape both = Together(Box(-30, 0, 0, 60, 20, 8), Box(45, 0, 0, 10, 20, 8));
        Face end = On(both, p => Is(p.X, 30));
        if (limit == 0)
        {
            Made(both, [end], distance, 9600 + 1600 + distance * 160);
        }
        else
        {
            Met(both, [end], distance, limit);
        }
    }

    // The limit is to the nearest solid reached, not the first; and none is given where one touched already is gone into on the way
    [Fact]
    public void The_limit_is_to_the_nearest_solid()
    {
        Shape three = Together(Box(0, 0, 0, 10, 20, 8), Box(18, 0, 0, 5, 20, 8), Box(14, 0, 0, 2, 20, 3));
        Met(three, [On(three, p => Is(p.X, 10))], 9, 4);
        Shape touching = Together(Box(0, 0, 0, 10, 20, 8), Box(18, 0, 0, 5, 20, 8), Box(10, 5, 2, 3, 3, 3));
        Diagnostic refused = Met(touching, [touching.AllSolids()[0].AllFaces().Single(f => f.AllVertices().All(v => Is(v.Point.X, 10)))], 9);
        Assert.DoesNotContain(refused.Values, v => v.Name == DiagnosticValue.Limit);
    }

    [Fact]
    public void One_solid_moved_right_round_another_is_refused()
    {
        Shape both = Together(Box(-30, 0, 0, 60, 20, 8), Box(45, 5, 3, 10, 5, 2)), balls = Together(Box(-30, 0, 0, 60, 20, 8), Ball(50, 10, 4, 3));
        Met(both, [On(both, p => Is(p.X, 30))], 40);
        Met(balls, [On(balls, p => Is(p.X, 30))], 40);
        Made(balls, [On(balls, p => Is(p.X, 30))], 16, 9600 + 16 * 160 + 36 * Math.PI);
    }

    // A block standing on a base it isn't fused to: its side moved past the base's end, and its top, are sound; its side moved into
    // the wall beside it, which the base's other block touches already, isn't
    [Fact]
    public void Solids_that_touch_before_may_go_on_touching()
    {
        Shape stacked = Together(Box(0, 0, 0, 20, 10, 4), Box(2, 2, 4, 6, 6, 5), Box(8, 0, 4, 3, 10, 9));
        Made(stacked, [On(stacked, p => Is(p.X, 2))], 5, 800 + 11 * 6 * 5 + 270);
        Made(stacked, [On(stacked, p => Is(p.Z, 9))], 2, 800 + 6 * 6 * 7 + 270);
        Met(stacked, [stacked.AllSolids()[1].AllFaces().Single(f => f.AllVertices().All(v => Is(v.Point.X, 8)))], 1);
        Met(stacked, [stacked.AllSolids()[1].AllFaces().Single(f => f.AllVertices().All(v => Is(v.Point.Z, 4)))], 1);
        // A block and a ball that touch in one point, whose distance can't tell a touch from a gap: no warning, as nothing changed there
        Shape beside = Together(Box(3, 3, 1, 1, 3, 2), Ball(5.5, 3.5, 1.5, 1.5));
        Made(beside, [On(beside, p => Is(p.Z, 1))], 7, 27 + 4.5 * Math.PI);
    }

    // A boss's top moved down onto the plate it stands on: walls of no height, valid and with the right volume, which was refused; now it
    // becomes one with the plate's top (decision 86602)
    [Fact]
    public void A_boss_moved_down_to_nothing_is_gone()
    {
        Shape plate = Fuse(Box(0, 0, 0, 40, 30, 10), Box(10, 10, 10, 6, 6, 5));
        Face top = On(plate, p => Is(p.Z, 15));
        Made(plate, [top], -4.9, 12000 + 3.6);
        Made(plate, [top], -5, 12000);
        Assert.Equal(6, plate.OffsetFaces([top], -5).Value.Shape.AllFaces().Length);
    }

    // Two sides of a plate moved out 3.5 with a pocket and a block on its top: the block was left out of the result, 496.75 for 508.75,
    // within what the areas give
    [Fact]
    public void A_block_on_the_plate_isnt_left_out()
    {
        Shape plate = Fuse(Cut(Box(0, 0, 0, 7, 6, 5), Box(0, 1, 4, 1, 2, 1)), Box(1, 3, 5, 3, 2, 2));
        Result<ShapeWithHistory<Shape>> made = plate.OffsetFaces([On(plate, p => Is(p.X, 7)), On(plate, p => Is(p.Y, 0))], 3.5);
        output.WriteLine(made.IsSuccess ? $"{made.Value.Shape.IntegrateVolume().Value:R}" : made.Error!.Message);
        Assert.True(made.IsFailure || Is(Math.Round(made.Value.Shape.IntegrateVolume().Value, 6), 10.5 * 9.5 * 5 - 2 + 12));
    }

    // A boss of radius 3 beside a hole of radius 4 through the plate, 12 between their axes: its wall out 5 is just tangent to the
    // hole's mouth, a point the solid's surface passes through once, so either answer will do there but a wrong volume; past it
    // they cross
    [Theory]
    [InlineData(4.99)]
    [InlineData(5)]
    [InlineData(5.5)]
    public void A_boss_grown_to_a_holes_mouth(double distance)
    {
        Shape plate = Fuse(Cut(Box(-20, -15, 0, 50, 30, 10), Upright(12, 0, -1, 4, 20)), Upright(0, 0, 10, 3, 5));
        Face wall = plate.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 3));
        if (distance < 5 || distance == 5 && plate.OffsetFaces([wall], distance).IsSuccess)
        {
            Made(plate, [wall], distance, 15000 - 160 * Math.PI + 5 * Math.PI * (3 + distance) * (3 + distance));
        }
        else
        {
            Assert.False(plate.OffsetFaces([wall], distance).IsSuccess);
        }
    }

    // Past a cavity shut inside: the floor of a pocket above it, another cavity's wall, the plate's top. At the end of the way no two
    // faces meet, with the cavity's faces left hanging in the open. Each is refused (OCCT's offset says "the shell's faces aren't
    // connected"); should one be made, MovedFacesMeet must learn to ask where the cavities lie
    [Fact]
    public void Faces_moved_right_past_a_cavity_are_refused()
    {
        Shape plate = Cut(Cut(Box(0, 0, 0, 20, 20, 20), Box(5, 5, 16, 10, 10, 10)), Box(9, 9, 10, 2, 2, 2));
        Assert.False(plate.OffsetFaces([On(plate, p => Is(p.Z, 16))], -8).IsSuccess);
        Shape two = Cut(Cut(Box(0, 0, 0, 30, 20, 20), Box(3, 5, 5, 5, 10, 10)), Box(12, 9, 9, 2, 2, 2));
        Assert.False(two.OffsetFaces([On(two, p => Is(p.X, 8))], -10).IsSuccess);
        Shape hollow = Cut(Box(0, 0, 0, 20, 20, 20), Box(9, 9, 10, 2, 2, 2));
        Assert.False(hollow.OffsetFaces([On(hollow, p => Is(p.Z, 20))], -12).IsSuccess);
    }

    // Into the cavity, and not past it, the pocket's floor opens it (decision 88301)
    [Fact]
    public void A_pocket_s_floor_moved_into_a_cavity_opens_it()
    {
        Shape plate = Cut(Cut(Box(0, 0, 0, 20, 20, 20), Box(5, 5, 16, 10, 10, 10)), Box(9, 9, 10, 2, 2, 2));
        Result<ShapeWithHistory<Shape>> made = plate.OffsetFaces([On(plate, p => Is(p.Z, 16))], -5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(8000 - 900 - 4, made.Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Single(made.Value.Shape.AllShells());
    }

    // What is left between a face moved and the next is kept however thin, its corners no looser than others' (decision 3739)
    [Theory]
    [InlineData(1, 1e-3)]
    [InlineData(1, 1e-5)]
    [InlineData(1, 1e-6)]
    [InlineData(0.01, 1e-3)]
    [InlineData(0.01, 1e-5)]
    [InlineData(100, 1e-3)]
    public void A_top_raised_to_just_under_a_bosses(double size, double step)
    {
        Shape s = Fuse(Box(0, 0, 0, 40 * size, 30 * size, 10 * size), Box(10 * size, 10 * size, 5 * size, 10 * size, 8 * size, 10 * size));
        double top = 15 * size - step;
        Result<ShapeWithHistory<Shape>> made = s.OffsetFaces([On(s, p => Is(p.Z, 10 * size))], top - 10 * size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        double volume = 1200 * size * size * top + 80 * size * size * step;
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-9 * volume);
        Assert.Equal(11, made.Value.Shape.AllFaces().Length);
        Assert.All(made.Value.Shape.AllVertices(), v => Assert.InRange(Kerf.Engine.Topology.Brep.Tool.Tolerance(v), 0, 1e-6));
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-5)]
    public void A_top_raised_to_just_under_a_round_bosses(double step)
    {
        Shape s = Fuse(Box(0, 0, 0, 40, 30, 10), Upright(15, 14, 5, 4, 10));
        Made(s, [On(s, p => Is(p.Z, 10))], 5 - step, 1200 * (15 - step) + 16 * Math.PI * step);
    }

    // Nearer than the faces' tolerances, whether they touch isn't known: said, not refused
    [Fact]
    public void Faces_left_within_their_tolerances_of_each_other_are_warned_of()
    {
        Shape s = Cut(Box(0, 0, 0, 60, 20, 8), Box(20, -1, 3, 20, 22, 6));
        Face floor = On(s, p => Is(p.Z, 3));
        Result<ShapeWithHistory<Shape>> made = s.OffsetFaces([floor], -(3 - 2e-7));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(OffsetDiagnostics.Unverified, Assert.Single(made.Diagnostics).Code);
        Assert.Equal(6400 + 800e-7, made.Value.Shape.IntegrateVolume().Value, 1e-5);
        (Shape slotted, Face bottom) = Slotted();
        made = slotted.OffsetFaces([bottom], -2.99999995);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(OffsetDiagnostics.Unverified, Assert.Single(made.Diagnostics).Code);
        Assert.False(s.OffsetFaces([floor], -3).IsSuccess);

        // The slot's sides, each to 1e-7 of the middle: their corners are near enough to be joined
        Face[] sides = [On(s, p => Is(p.X, 20)), On(s, p => Is(p.X, 40))];
        made = s.OffsetFaces(sides, 10 - 1e-7);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.Unverified);
        Assert.False(s.OffsetFaces(sides, 10).IsSuccess);
    }

    // A pin lower than the boss, right inside it once its wall has moved: the boss alone is left
    [Theory]
    [InlineData(30, 1, 3, 8)]
    [InlineData(30, 1, 3, 12)]
    [InlineData(26, 1, 3, 8)]
    [InlineData(30, 1, 9.9, 7.5)]
    [InlineData(28, 0.05, 5, 8)]
    public void A_boss_grown_right_over_a_pin(double y, double radius, double height, double distance)
    {
        Shape s = Fuse(Fuse(Box(0, 0, 0, 80, 60, 10), Upright(20, 30, 10, 4, 10)), Upright(10, y, 10, radius, height));
        Face wall = s.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 4));
        Made(s, [wall], distance, 48000 + 10 * Math.PI * (4 + distance) * (4 + distance));
    }

    // A pin higher than the boss is taken in, its tip left standing on it (decision 88301; a solid that lost the tip was made on the way)
    [Fact]
    public void A_boss_grown_over_a_higher_pin_leaves_its_tip()
    {
        Shape s = Fuse(Fuse(Box(0, 0, 0, 80, 60, 10), Upright(20, 30, 10, 4, 10)), Upright(10, 30, 10, 1, 12));
        Face wall = s.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 4));
        Result<ShapeWithHistory<Shape>> made = s.OffsetFaces([wall], 8);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(48000 + 1440 * Math.PI + 2 * Math.PI, made.Value.Shape.IntegrateVolume().Value, 1e-4);
    }

    // A hole the boss's foot goes over isn't
    [Fact]
    public void A_boss_grown_over_a_hole_it_cant_take_in_is_refused()
    {
        Shape s = Cut(Fuse(Box(0, 0, 0, 80, 60, 10), Upright(20, 30, 10, 4, 10)), Upright(10, 30, 6, 1, 10));
        Face wall = s.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 4));
        Assert.False(s.OffsetFaces([wall], 8).IsSuccess);
    }

    // A slanted end moved in past a pocket broken out of it: the end's outline moves along as it goes, so that the pocket was passed
    // over whole isn't shown, but the volume is right
    [Theory]
    [InlineData(-4)]
    [InlineData(-6)]
    public void A_slanted_end_moved_past_a_pocket_broken_out_of_it(double distance)
    {
        Shape wedge = Cut(Box(0, 0, 0, 40, 30, 10), Box(-50, -10, -50, 50, 60, 100).Moved(Transform3D.Rotation(Axis3D.YAxis, Angle.FromRadians(Math.Atan(0.3)))));
        Shape s = Cut(wedge, Upright(3, 15, 7, 1.5, 10));
        Face end = s.AllFaces().Single(f => f.AllVertices().Any(v => Is(v.Point.X, 0)) && f.AllVertices().Any(v => Is(v.Point.X, 3)) && f.AllVertices().Length > 4);
        double volume = wedge.IntegrateVolume().Value + distance * 300 * Math.Sqrt(1.09);
        Result<ShapeWithHistory<Shape>> made = s.OffsetFaces([end], distance);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-9 * volume);
    }

    // Two bosses that overlap share two edges, and neither is moved: the top goes past the lower one, alone or with a side. With a section
    // for each edge (decision 87901) between faces that stay where they are, the lower boss came back upside down and the move was refused
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void A_top_moved_past_the_lower_of_two_bosses_that_overlap(bool side, bool pocket)
    {
        const double by = 4.8, high = 13.2;
        Shape s = Box(-15.1, -12.7, -6.2, 30.2, 25.4, 12.4);
        s = pocket ? Cut(s, Box(-3.1, 2, 4.9, 5.4, 4.7, 30)) : s;
        s = Fuse(Fuse(s, Upright(-3.243, -1.284, -5.9, 2.532, high + 5.9)), Upright(-1.884, -3.925, -5.9, 2.602, 7.5 + 5.9));
        Face top = On(s, p => Is(p.Z, 6.2));
        Face[] faces = side ? [top, On(s, p => Is(p.Y, -12.7))] : [top];
        double volume = 30.2 * (side ? 25.4 + by : 25.4) * (12.4 + by) - (pocket ? 5.4 * 4.7 * (6.2 + by - 4.9) : 0) + Math.PI * 2.532 * 2.532 * (high - 6.2 - by);
        Made(s, faces, by, volume);
    }
}
