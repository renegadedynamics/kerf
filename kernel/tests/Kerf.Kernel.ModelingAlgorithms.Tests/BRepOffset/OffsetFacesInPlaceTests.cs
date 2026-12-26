// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// Faces moved where the solid keeps its faces and edges (decision 86601): what the move doesn't reach is the solid's own, not made
/// again (issue 231), and what is beside a moved face runs on along its own surface; and faces moved level with the next, which
/// become one (decision 86602). Each against the part drawn afresh or a volume worked out here.
/// </summary>
public class OffsetFacesInPlaceTests(ITestOutputHelper output)
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Upright(double x, double y, double z0, double z1, double r) => Solid.Cylinder(r, z1 - z0, new Frame3D(new Point3D(x, y, z0), Direction3D.D.Z)).Value.Shape;

    private static Shape Level(double y, double z, double x0, double x1, double r) => Solid.Cylinder(r, x1 - x0, new Frame3D(new Point3D(x0, y, z), Direction3D.D.X)).Value.Shape;

    private static Shape Ball(double x, double y, double z, double r) => Solid.Sphere(r, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static Shape Cut(Shape a, params Shape[] tools) => tools.Aggregate(a, static (p, t) => p.Cut(t).Value.Shape.Simplify().Value.Shape).AllSolids().Single();

    private static Shape Fuse(Shape a, params Shape[] tools) => tools.Aggregate(a, static (p, t) => p.Fuse(t).Value.Shape.Simplify().Value.Shape).AllSolids().Single();

    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;

    private static bool Is(double a, double b) => Math.Abs(a - b) < 1e-9;

    private static Face On(Shape s, Func<Point3D, bool> on) => s.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => on(v.Point)));

    private static Face Wall(Shape s, double r, double x, double y) => s.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder
        && Is(a.Cylinder().Radius, r) && Is(a.Cylinder().Axis.Origin.X, x) && Is(a.Cylinder().Axis.Origin.Y, y));

    private ShapeWithHistory<Shape> Moved(Shape shape, Face[] faces, double distance, double volume)
    {
        Result<ShapeWithHistory<Shape>> made = shape.OffsetFaces(faces, distance);
        output.WriteLine(made.IsSuccess ? $"{distance}: {Volume(made.Value.Shape):R} for {volume:R}" : $"{distance}: {made.Error!.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(volume, Volume(made.Value.Shape), 1e-8 * volume);
        Assert.True(made.Value.Shape.Validate().IsValid);
        return made.Value;
    }

    // Issue 231's plate: a level bore, an upright one that crosses it, their axes some way apart, and a third clear of both
    private static Shape Bores(double apart, double third, double length = 60) =>
        Cut(Box(-30, -20, 0, length - 30, 20, 12), Level(0, 5, -50, 50, 2), Upright(4, apart, -5, 35, 2), Upright(-20, 12, -5, 35, third));

    [Theory]
    [InlineData(3.6)]
    [InlineData(3)]
    [InlineData(2)]
    [InlineData(1)]
    [InlineData(4.5)]
    public void Bores_that_cross_are_left_alone(double apart)
    {
        Shape plate = Bores(apart, 3);
        Face third = Wall(plate, 3, -20, 12);
        Face[] clear = [Wall(plate, 2, 4, apart), plate.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Math.Abs(a.Cylinder().Axis.Direction.X) > 0.5)];
        foreach (double by in new[] { -1.0, 1, 2 })
        {
            ShapeWithHistory<Shape> made = Moved(plate, [third], by, Volume(Bores(apart, 3 - by)));
            Assert.Equal(plate.AllEdges().Length, made.Shape.AllEdges().Length);
            // The upright bore's wall touches the plate's top but not the moved wall: it and the level one are the plate's own
            Assert.All(clear, c => Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(c)));
        }
        // The plate's end, which the level bore opens on
        Face end = On(plate, p => Is(p.X, 30));
        Moved(plate, [end], 1.5, Volume(Bores(apart, 3, 61.5)));
        Moved(plate, [end], -2.5, Volume(Bores(apart, 3, 57.5)));
    }

    // A ball's dimple or dome centered on a plate's top, the top moved: the ball runs on past its equator, where it was carried straight on
    [Theory]
    [InlineData(0.3)]
    [InlineData(2)]
    [InlineData(3.9)]
    [InlineData(-1)]
    public void A_dimple_runs_on_round_its_ball(double by)
    {
        Shape plate = Cut(Box(0, 0, 0, 40, 30, 10), Ball(20, 15, 10, 4));
        // What the ball takes under a level h over its middle: half of it, and π (16 h − h³ / 3)
        Moved(plate, [On(plate, p => Is(p.Z, 10))], by, 1200 * (10 + by) - Math.PI * (128.0 / 3 + 16 * by - by * by * by / 3));
    }

    [Theory]
    [InlineData(-0.3)]
    [InlineData(-2)]
    [InlineData(-3.9)]
    [InlineData(1)]
    public void A_dome_runs_on_round_its_ball(double by)
    {
        Shape plate = Fuse(Box(0, 0, 0, 40, 30, 10), Ball(20, 15, 10, 4));
        Moved(plate, [On(plate, p => Is(p.Z, 10) && (Is(p.X, 0) || Is(p.X, 40) || p.X is > 15 and < 25))], by, 1200 * (10 + by) + Math.PI * (128.0 / 3 - 16 * by + by * by * by / 3));
    }

    public static TheoryData<string> Flush => ["step up", "step down", "corner step", "slot", "pocket", "round pocket", "block down", "round boss down", "side out", "rib out", "notch out", "shoulder"];

    [Theory]
    [MemberData(nameof(Flush))]
    public void A_face_moved_level_with_the_next_becomes_one_with_it(string kind)
    {
        Shape plate = Box(0, 0, 0, 40, 30, 10);
        (Shape Part, Func<Point3D, bool> Face, double By, Shape Want) move = kind switch
        {
            "step up" => (Cut(plate, Box(25, -1, 6, 41, 31, 11)), p => Is(p.Z, 6), 4.0, plate),
            "step down" => (Cut(plate, Box(25, -1, 6, 41, 31, 11)), p => Is(p.Z, 10), -4.0, Box(0, 0, 0, 40, 30, 6)),
            "corner step" => (Cut(plate, Box(25, 15, 6, 41, 31, 11)), p => Is(p.Z, 6), 4.0, plate),
            "slot" => (Cut(plate, Box(10, -1, 6, 20, 31, 11)), p => Is(p.Z, 6), 4.0, plate),
            "pocket" => (Cut(plate, Box(10, 10, 4, 20, 18, 11)), p => Is(p.Z, 4), 6.0, plate),
            "round pocket" => (Cut(plate, Upright(15, 15, 4, 11, 4)), p => Is(p.Z, 4), 6.0, plate),
            "block down" => (Fuse(plate, Box(10, 10, 5, 20, 18, 15)), p => Is(p.Z, 15), -5.0, plate),
            "round boss down" => (Fuse(plate, Upright(15, 15, 4, 15, 5)), p => Is(p.Z, 15), -5.0, plate),
            "side out" => (Fuse(plate, Box(10, 10, 5, 20, 18, 15)), p => Is(p.X, 10), 10.0, Fuse(plate, Box(0, 10, 5, 20, 18, 15))),
            "rib out" => (Fuse(plate, Box(10, 10, 5, 30, 12, 15)), p => Is(p.X, 30), 10.0, Fuse(plate, Box(10, 10, 5, 40, 12, 15))),
            "notch out" => (Cut(plate, Box(-1, 10, 4, 6, 18, 11)), p => Is(p.X, 6), 6.0, plate),
            _ => (Cut(plate, Upright(15, 15, -1, 11, 3), Upright(15, 15, 6, 11, 6)), p => Is(p.Z, 6), 4.0, Cut(plate, Upright(15, 15, -1, 11, 3))),
        };
        Shape want = move.Want;
        Face moved = On(move.Part, move.Face);
        ShapeWithHistory<Shape> made = Moved(move.Part, [moved], move.By, Volume(want));
        // (Simplify doesn't join the two parts of the bore's wall, whose seams differ)
        int left = kind == "shoulder" ? 1 : 0;
        Assert.Equal(want.AllFaces().Length + left, made.Shape.AllFaces().Length);
        Shape image = Assert.Single(made.History.Modified(moved));
        Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(image));
    }

    // A blind pocket whose floor ends at a level bore, widened until its wall comes to the floor again past the bore: the floor is then
    // two faces, and the edge between wall and bore ran on below it, 0.17 of volume out and nothing said
    [Theory]
    [InlineData(1)]
    [InlineData(1.4)]
    [InlineData(1.6)]
    [InlineData(2)]
    [InlineData(2.5)]
    public void A_wall_that_passes_its_floor_is_not_made_wrong(double by)
    {
        Shape Part(double r) => Cut(Box(-30, -20, 0, 30, 20, 12), Level(0, 5, -50, 50, 2), Upright(4, -3, 5, 20, r));
        Shape part = Part(3.5);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([Wall(part, 3.5, 4, -3)], -by);
        output.WriteLine(made.IsSuccess ? $"{Volume(made.Value.Shape):R} for {Volume(Part(3.5 + by)):R}" : made.Error!.Message);
        if (made.IsSuccess)
        {
            Assert.Equal(Volume(Part(3.5 + by)), Volume(made.Value.Shape), 1e-4);
        }
        else
        {
            Assert.Contains("a cylindrical face of radius", made.Error!.Message, StringComparison.Ordinal);
        }
        Assert.Equal(by < 1.5, made.IsSuccess);
    }

    // Parts of which no face could be moved: an edge of the block broken by a boss or a notch (issue 198), a shut cavity (194), a flat side
    // that meets a round one (182). Every flat face by a little either way; each moves alone, so the volume is its area's on the way
    [Theory]
    [InlineData("boss over the edge", 12)]
    [InlineData("boss level with the top", 10)]
    [InlineData("notch in the edge", 10)]
    [InlineData("cavity", 12)]
    [InlineData("round cavity", 6)]
    [InlineData("D", 3)]
    public void Every_flat_face_of_these_moves(string kind, int count)
    {
        Shape block = Box(0, 0, 0, 30, 20, 20);
        Shape part = kind switch
        {
            "boss over the edge" => Fuse(block, Box(15, 5, 10, 35, 15, 25)),
            "boss level with the top" => Fuse(block, Box(15, 5, 10, 35, 15, 20)),
            "notch in the edge" => Cut(block, Box(20, 5, 10, 35, 15, 25)),
            "cavity" => Cut(block, Box(5, 5, 5, 25, 15, 15)),
            "round cavity" => Cut(block, Ball(15, 10, 10, 5)),
            _ => Cut(Upright(0, 0, 0, 12, 10), Box(6, -20, -1, 20, 20, 13)),
        };
        Face[] flat = [.. part.AllFaces().Where(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane)];
        Assert.Equal(count, flat.Length);
        foreach (Face face in flat)
        {
            foreach (double by in new[] { 0.01, 0.5, -0.5 })
            {
                // The D's own flat side grows and shrinks between its round walls: its area on the way, from the chord
                bool chord = kind == "D" && Math.Abs(new FaceSurfaceAdaptor(face).Plane().Axis.Direction.X) > 0.5;
                static double Beyond(double x) => 100 * Math.Acos(x / 10) - x * Math.Sqrt(100 - x * x);
                Moved(part, [face], by, Volume(part) + (chord ? 12 * (Beyond(6) - Beyond(6 + by)) : by * face.IntegrateArea().Value));
            }
        }
    }

    // A slot in a pocket's floor, its own floor raised to the plate's top: past the pocket's, where it would stand as a post
    [Fact]
    public void A_floor_raised_past_the_next_level_is_refused()
    {
        Shape part = Cut(Box(0, 0, 0, 40, 30, 10), Box(10, 10, 8, 30, 20, 11), Box(10, 12, 6, 15, 16, 11));
        Face floor = On(part, p => Is(p.Z, 6));
        Assert.True(part.OffsetFaces([floor], 1.5).IsSuccess);
        Assert.False(part.OffsetFaces([floor], 3).IsSuccess);
        Assert.False(part.OffsetFaces([floor], 4).IsSuccess);
        Moved(part, [floor], 2, 12000 - 400);
    }

    // A blind bore's end moved out to the side the bore opens on: the bore is gone, unless one across it would be left with a rod through it
    [Fact]
    public void A_bore_filled_past_another_across_it_is_refused()
    {
        Shape block = Box(-30, -20, 0, 30, 20, 12), one = Cut(block, Level(0, 5, 0, 50, 2)), two = Cut(one, Upright(15, 1, -5, 35, 3));
        Face End(Shape s) => On(s, p => Is(p.X, 0));
        Moved(one, [End(one)], 30, Volume(block));
        Assert.False(two.OffsetFaces([End(two)], 30).IsSuccess);
        // The one across it the narrower: its wall as it was, the rod in it
        Shape narrow = Cut(one, Upright(15, 0.5, -5, 35, 1.5));
        Assert.False(narrow.OffsetFaces([End(narrow)], 30).IsSuccess);
    }

    private static Shape Ring(double x, double y, double z, double round, double tube) => Solid.Torus(round, tube, new Frame3D(new Point3D(x, y, z), Direction3D.D.Z)).Value.Shape;

    private static Shape Common(Shape a, Shape b) => a.Intersect(b).Value.Shape.Simplify().Value.Shape.AllSolids().Single();

    private static Face Round(Shape s, SurfaceKind kind) => s.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == kind);

    public static TheoryData<string, bool, double> Rounds
    {
        get
        {
            var data = new TheoryData<string, bool, double>();
            foreach (string kind in new[] { "cone", "cone up", "point", "sink", "post", "bore", "ball", "ring" })
            {
                foreach (double by in new[] { 0.5, -0.5 })
                {
                    data.Add(kind, false, by);
                    data.Add(kind, true, by);
                }
            }
            return data;
        }
    }

    // A mirrored part's surfaces have left-handed frames, in which a cone's normal is the other way; and a cone narrows either way along its axis
    [Theory]
    [MemberData(nameof(Rounds))]
    public void A_round_face_of_a_mirrored_part_moves_as_the_part_s_own(string kind, bool mirrored, double by)
    {
        // A wall that slopes 1 in 2 moves √1.25 across for 1 along its normal
        double slope = Math.Sqrt(1.25);
        static Shape Cone(double r0, double r1, double z) => Solid.Cone(r0, r1, z, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape;
        Shape Part(double e) => kind switch
        {
            "cone" => Cone(10 + e * slope, 4 + e * slope, 12),
            "cone up" => Cone(4 + e * slope, 10 + e * slope, 12),
            "point" => Cone(6 + e * slope, 0, 12 + 2 * e * slope),
            "sink" => Cut(Box(-20, -20, 0, 20, 20, 12), Cone(4 - e * slope, 10 - e * slope, 12)),
            "post" => Upright(0, 0, 0, 12, 5 + e),
            "bore" => Cut(Box(-20, -20, 0, 20, 20, 12), Upright(0, 0, -1, 13, 5 - e)),
            "ball" => Common(Ball(0, 0, 0, 8 + e), Box(-20, -20, -3, 20, 20, 5)),
            _ => Cut(Box(-20, -20, 0, 20, 20, 12), Ring(0, 0, 12, 10, 3 - e)),
        };
        SurfaceKind surface = kind switch { "post" or "bore" => SurfaceKind.Cylinder, "ball" => SurfaceKind.Sphere, "ring" => SurfaceKind.Torus, _ => SurfaceKind.Cone };
        Shape part = Part(0);
        if (mirrored)
        {
            part = part.Transformed(Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 2, 3)))).Value.Shape.AllSolids().Single();
        }
        Moved(part, [Round(part, surface)], by, Volume(Part(by)));
    }

    // An O-ring's groove, its tube's middle on the top: the top moved, the groove's sides run on round, where they were carried on straight. The
    // edges at the top still had the curves on both sides of the torus's own seam, of which the wrong one was read
    [Theory]
    [InlineData("plate", 0.3)]
    [InlineData("plate", 1)]
    [InlineData("plate", 1.9)]
    [InlineData("plate", -1)]
    [InlineData("disk", 0.3)]
    [InlineData("disk", 1)]
    [InlineData("disk", -1)]
    public void A_groove_runs_on_round_its_tube(string kind, double by)
    {
        Shape blank = kind == "disk" ? Upright(0, 0, 0, 10, 15) : Box(-15, -15, 0, 15, 15, 10), part = Cut(blank, Ring(0, 0, 10, 7, 2));
        // By Pappus: what the tube's circle has below the top, once round
        double below = 2 * Math.PI + by * Math.Sqrt(4 - by * by) + 4 * Math.Asin(by / 2), area = kind == "disk" ? 225 * Math.PI : 900;
        Moved(part, [.. part.AllFaces().Where(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(static v => Is(v.Point.Z, 10)))], by,
              area * (10 + by) - 14 * Math.PI * below);
        // The groove itself, deeper or shallower
        double tube = 2 - by / 2;
        Moved(part, [Round(part, SurfaceKind.Torus)], by / 2, area * 10 - 7 * Math.PI * Math.PI * tube * tube);
    }

    // A ball cut by a slanting slab, so that its seam and its poles lie anywhere: each has the same volume
    [Theory]
    [InlineData(0, -1)]
    [InlineData(0, 1)]
    [InlineData(10, -1)]
    [InlineData(10, 1)]
    [InlineData(40, -1)]
    [InlineData(40, 1)]
    [InlineData(90, -1)]
    [InlineData(90, 1)]
    public void A_ball_between_slanting_planes_moves(double tilt, double by)
    {
        Shape slab = Box(-50, -50, -2, 50, 50, 8).Moved(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.D.X), Angle.FromDegrees(tilt)));
        Shape part = Common(Ball(0, 0, 0, 17), slab);
        double r = 17 + by;
        Moved(part, [Round(part, SurfaceKind.Sphere)], by, Math.PI * (10 * r * r - (512 + 8) / 3.0));
    }

    // Parts of a review's random moves that came out wrong with nothing said, a round face carried on straight: right now, or refused
    [Theory]
    [InlineData("a bead on a disk", true)]
    [InlineData("a ring cut across", true)]
    [InlineData("a bead in a groove", true)]
    [InlineData("a dimple and the top over it", false)]
    public void A_round_face_carried_on_straight_is_not_given(string kind, bool made)
    {
        Shape Part(double e, double top) => kind switch
        {
            "a bead on a disk" => Fuse(Upright(9.27, 10.06, 0, 7.765, 12.07), Ring(9.27, 10.06, 8.527, 4.664, 2.367 + e)),
            "a ring cut across" => Cut(Common(Ring(17.24, 9.5, 0, 15.512, 5.02), Box(-90, -90, -1.347, 90, 90, 1.549 + top)), Box(26.27, 4.46, 3.03, 32.41, 6.81, 12.47), Box(26.27, 4.46, -3.03, 32.41, 6.81, 12.47)),
            "a bead in a groove" => Fuse(Cut(Box(0, 0, 0, 19.41, 22.2, 18.656), Ring(9.706, 11.098, 18.656, 6.352, 1.617)), Ring(9.706, 11.098, 18.774, 5.51, 1.349 + e)),
            _ => Cut(Box(0, 0, 0, 37.108, 24.449, 9.033 + top), Ball(13.326, 3.376, 8.124, 2.31 - e)),
        };
        (double by, bool rounds, bool tops) = kind switch
        {
            "a bead on a disk" => (-0.0458, true, false),
            "a ring cut across" => (0.2959, false, true),
            "a bead in a groove" => (-0.0248, true, false),
            _ => (0.238, true, true),
        };
        Shape part = Part(0, 0);
        double tube = kind switch { "a bead on a disk" => 2.367, "a bead in a groove" => 1.349, _ => 2.31 }, level = kind == "a ring cut across" ? 1.549 : 9.033;
        Face[] faces = [.. part.AllFaces().Where(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() switch
        {
            SurfaceKind.Torus => rounds && Is(a.Torus().MinorRadius, tube),
            SurfaceKind.Sphere => rounds,
            SurfaceKind.Plane => tops && f.AllVertices().All(v => Is(v.Point.Z, level)),
            _ => false,
        })];
        Assert.NotEmpty(faces);
        double want = Volume(Part(rounds ? by : 0, tops ? by : 0));
        Result<ShapeWithHistory<Shape>> done = part.OffsetFaces(faces, by);
        output.WriteLine(done.IsSuccess ? $"{Volume(done.Value.Shape):R} for {want:R}, {done.Diagnostics.Length} said" : done.Error!.Message);
        Assert.True(done.IsSuccess || !made, done.Error?.Message);
        if (done.IsSuccess)
        {
            Assert.Equal(want, Volume(done.Value.Shape), 1e-8 * want);
        }
    }

    // A wall with a corner in it that no edge ends at, as a Boolean leaves where something only touches: it threw. The bore that runs
    // along this wall can't be moved off it and is refused, saying why; one in a wall otherwise plain goes with it
    [Fact]
    public void A_wall_with_a_corner_of_no_edge_is_moved_or_refused()
    {
        static int Lone(Face f) => f.AsShape().Children.Count(static c => c.Type == ShapeKind.Vertex);
        Shape part = Cut(Fuse(Cut(Box(0, 0, 0, 22, 18, 14), Upright(21, 2, 3, 20, 4)), Ball(8, 5, 13, 5)), Upright(17, 0, 6, 20, 2));
        Face wall = On(part, p => Is(p.Y, 0));
        Assert.Equal(1, Lone(wall));
        Result<ShapeWithHistory<Shape>> refused = part.OffsetFaces([wall], 2);
        Assert.False(refused.IsSuccess);
        Assert.Equal(OffsetDiagnostics.Failed, refused.Error!.Code);
        Assert.Contains("with the faces and edges it has", refused.Error.Message, StringComparison.Ordinal);

        Shape plate = Box(0, 0, 0, 40, 30, 10);
        Face top = On(plate, p => Is(p.Z, 10));
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        Vertex point = default;
        builder.MakeVertex(ref point, new Point3D(12, 7, 10), Tolerances.Linear);
        Shape marked = top.AsShape().EmptyCopied().Oriented(Orientation.Forward);
        foreach (Shape wire in top.AsShape().Oriented(Orientation.Forward).Children)
        {
            builder.Add(marked, wire);
        }
        builder.Add(marked, point.AsShape().Oriented(Orientation.Internal));
        Shape shell = plate.AllShells().Single().AsShape().EmptyCopied().Oriented(Orientation.Forward), solid = plate.AllSolids().Single().AsShape().EmptyCopied().Oriented(Orientation.Forward);
        foreach (Face face in plate.AllFaces())
        {
            builder.Add(shell, face.IsSame(top) ? marked.Oriented(top.Orientation) : face);
        }
        shell.Closed(true);
        builder.Add(solid, shell);
        ShapeWithHistory<Shape> made = Moved(solid, [solid.AllFaces().Single(static f => Lone(f) == 1)], 1.5, 1200 * 11.5);
        Vertex now = made.Shape.AllFaces().Single(static f => Lone(f) == 1).AsShape().Children.Where(static c => c.Type == ShapeKind.Vertex).Select(static c => (Vertex)c).Single();
        Assert.Equal(0, now.Point.DistanceTo(new Point3D(12, 7, 11.5)), 1e-9);
        Assert.True(Assert.Single(made.History.Modified(point)).IsSame(now));
    }

    // A hollow ball whose pole just touches the top: the top has the pole's corner, and no edge of its own at it
    [Theory]
    [InlineData(-2)]
    [InlineData(-0.5)]
    [InlineData(1)]
    public void A_ball_that_touches_a_face_from_within_is_moved_or_refused(double by)
    {
        Shape part = Cut(Box(0, 0, 0, 37, 28, 8), Ball(11, 20, 5, 3));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([Round(part, SurfaceKind.Sphere)], by);
        output.WriteLine(made.IsSuccess ? $"{Volume(made.Value.Shape):R}, {made.Diagnostics.Length} said" : made.Error!.Message);
        if (made.IsSuccess)
        {
            Assert.Equal(Volume(Cut(Box(0, 0, 0, 37, 28, 8), Ball(11, 20, 5, 3 - by))), Volume(made.Value.Shape), 1e-4);
        }
        else
        {
            Assert.StartsWith("offset.", made.Error!.Code.Value, StringComparison.Ordinal);
        }
    }

    // A round body turned about its own upright axis and cut to one side and to a height: its seams are cut through, and two faces of one
    // surface can meet along what is left of one
    private static Shape CutRound(string kind, double turn, double side, double top)
    {
        Shape round = kind switch
        {
            "ring" => Ring(0, 0, 0, 10, 3),
            "ball" => Ball(0, 0, 0, 8),
            "post" => Upright(0, 0, -6, 6, 8),
            _ => Solid.Cone(9, 5, 12, new Frame3D(new Point3D(0, 0, -6), Direction3D.D.Z)).Value.Shape,
        };
        round = round.Transformed(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.D.Z), Angle.FromDegrees(turn))).Value.Shape;
        return round.Intersect(Box(side, -40, -40, 40, 40, top)).Value.Shape.AllSolids()[0];
    }

    [Theory]
    [InlineData("ring", 0, 2, 1)]
    [InlineData("ring", 180, 2, 1)]
    [InlineData("ring", 33, -1, 2.5)]
    [InlineData("ring", 90, -8.5, 1)]
    [InlineData("ball", 0, 2, 1)]
    [InlineData("ball", 180, -3, 2.5)]
    [InlineData("post", 0, 2, 1)]
    [InlineData("post", 180, -3, 2.5)]
    [InlineData("cone", 0, 2, 1)]
    [InlineData("cone", 180, -3, 2.5)]
    public void A_round_body_cut_through_its_seams_moves(string kind, double turn, double side, double top)
    {
        Shape part = CutRound(kind, turn, side, top);
        // The flat faces square to an axis at a height along it, a ring's side being two
        Face[] Across(Vector3D way, double at) =>
        [
            .. part.AllFaces().Where(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Plane && Math.Abs(new Vector3D(a.Plane().CoordinateSystem.ZDirection).Dot(way)) > 1 - 1e-9
                && f.AllVertices().All(v => Is(new Vector3D(new Point3D(0, 0, 0), v.Point).Dot(way), at))),
        ];
        foreach (double by in new[] { -0.4, 0.3 })
        {
            Moved(part, Across(new Vector3D(0, 0, 1), top), by, Volume(CutRound(kind, turn, side, top + by)));
            Moved(part, Across(new Vector3D(1, 0, 0), side), by, Volume(CutRound(kind, turn, side - by, top)));
        }
    }

    // Half a ball on a box, copied as it is scaled, which trims its curves: the top moved down shows more of the ball
    [Theory]
    [InlineData(1, 0.04)]
    [InlineData(25.4, 0.04)]
    [InlineData(25.4, 0.5)]
    [InlineData(0.1, 0.3)]
    public void The_top_under_half_a_ball_moves_on_a_scaled_copy(double scale, double by)
    {
        Shape part = Fuse(Box(0, 0, 0, 28, 24, 14), Ball(13, 6, 14, 2)).Transformed(Transform3D.Scale(new Point3D(1, 2, 3), scale), true).Value.Shape;
        Face top = part.AllFaces().Where(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane).MaxBy(static f => f.AllVertices().Min(static v => v.Point.Z));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([top], -by * scale);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double truth = 28 * 24 * (14 - by) + 2.0 / 3 * Math.PI * 8 + Math.PI * (4 * by - by * by * by / 3);
        Assert.Equal(truth, Volume(made.Value.Shape) / (scale * scale * scale), 1e-7);
    }

    // A slanting bore through a disk: that its wall is clear of the disk's was found by their distance, in 4 to 20 seconds
    [Fact]
    public void A_slanting_bore_in_a_disk_moves()
    {
        static Shape Part(double r) => Cut(Upright(0, 0, 0, 10, 13), Solid.Cylinder(r, 60, new Frame3D(new Point3D(-8, 1, -20), new Direction3D(0.3, 0.05, 1))).Value.Shape);
        Shape part = Part(3);
        Face bore = part.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 3));
        Moved(part, [bore], 0.108, Volume(Part(2.892)));
    }

    // Issue 240: a box with three or four of its top edges rounded, whose underside couldn't be moved
    [Theory]
    [InlineData(3, 1)]
    [InlineData(4, 1)]
    [InlineData(3, 3)]
    [InlineData(4, 3)]
    public void The_underside_of_a_box_rounded_on_top_moves(int edges, double radius)
    {
        Shape box = Box(0, 0, 0, 30, 20, 12);
        Edge[] top = [.. box.AllEdges().Where(e => e.AllVertices().All(static v => Is(v.Point.Z, 12)) && (edges == 4 || !e.AllVertices().All(static v => Is(v.Point.Y, 0))))];
        Assert.Equal(edges, top.Length);
        Shape part = box.Fillet(top.Select(e => new EdgeFillet(e, radius)), FilletOptions.Default).Value.Shape;
        Face under = On(part, p => Is(p.Z, 0));
        (double along, int corners) = edges == 4 ? (100, 4) : (70, 2);
        foreach (double by in new[] { 1, 0.1, -0.1, -1 })
        {
            // What the rounds take off: a square's corner less a quarter circle along each edge, less what two of them share at a corner
            Moved(part, [under], by, 600 * (12 + by) - radius * radius * (1 - Math.PI / 4) * along + corners * Math.Pow(radius, 3) * (5.0 / 3 - Math.PI / 2));
        }
    }

    // The corner that a step cut off a block and moving it level brings back is the step's own, moved
    [Fact]
    public void A_corner_brought_back_is_recorded()
    {
        Shape part = Cut(Box(0, 0, 0, 40, 30, 10), Box(-1, 22, 6, 8, 31, 11));
        Face step = On(part, p => Is(p.Z, 6));
        ShapeWithHistory<Shape> made = Moved(part, [step], 4, 12000);
        Vertex was = step.AllVertices().Single(static v => Is(v.Point.X, 0) && Is(v.Point.Y, 30)), now = made.Shape.AllVertices().Single(static v => Is(v.Point.X, 0) && Is(v.Point.Y, 30) && Is(v.Point.Z, 10));
        Assert.True(Assert.Single(made.History.Modified(was)).IsSame(now));
    }

    [Fact]
    public void Edges_and_corners_are_recorded_as_moved_and_the_rest_as_kept()
    {
        Shape plate = Bores(3, 3);
        Face end = On(plate, p => Is(p.X, 30));
        ShapeWithHistory<Shape> made = Moved(plate, [end], 2, Volume(Bores(3, 3, 62)));
        Shape[] now = [.. made.Shape.AllFaces(), .. made.Shape.AllEdges(), .. made.Shape.AllVertices()];
        foreach (Shape was in new[] { plate.AllFaces().Select(static f => (Shape)f), plate.AllEdges().Select(static e => (Shape)e), plate.AllVertices().Select(static v => (Shape)v) }.SelectMany(static s => s))
        {
            Assert.False(made.History.IsRemoved(was));
            bool touches = was.AllVertices().Any(v => end.AllVertices().Any(o => o.IsSame(v)));
            Shape[] images = [.. made.History.Modified(was).Concat(made.History.Generated(was))];
            if (touches)
            {
                Assert.Contains(now, n => n.IsSame(Assert.Single(images)));
            }
            else
            {
                Assert.Empty(images);
                Assert.Contains(now, n => n.IsSame(was));
            }
        }
    }
}
