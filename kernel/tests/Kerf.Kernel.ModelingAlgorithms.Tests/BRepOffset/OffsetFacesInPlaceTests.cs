// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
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
