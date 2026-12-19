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
/// A wall, or what an offset adds or takes away, holds at least its distance times the area of its planar faces that
/// distance from the input (decision 96401), and a wall made outwards is tried near a planar opening. Before, a thin plate
/// (10 by 10 by 1) hollowed outwards by 1 with its top open, every face within 1 of the opening, passed with a wall of half
/// that (78.90 where the wall is 176.65): its segments were all skipped as near the opening, and nothing bounded its volume
/// from below (OVC's reviewer's lead).
/// </summary>
public class ThinWallBoundTests(ITestOutputHelper output)
{
    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + dx, y + dy, z + dz)).Value.Shape;

    private static Shape Plate() => Box(0, 0, 0, 10, 10, 1);

    private static Face Top(Shape s) =>
        s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane).MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    private static Shape Wall(Shape s, double t, Face[] openings)
    {
        var made = s.ThickSolid(openings, t);
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value.Shape;
    }

    // The lead, as the reviewer put it: the wall made by 0.5 given as one made by 1. The volume's upper bound and the box pass
    // it; the segments from its faces, tried now by the opening's plane rather than its grown box, find its outer faces at
    // 0.5; and the lower bound alone refuses it: 78.90 against 1 × 140 (the bottom's 100 and the four sides' 10 each)
    [Fact]
    public void A_plate_hollowed_outwards_with_a_wall_half_as_thick_is_refused()
    {
        Shape plate = Plate();
        Face top = Top(plate);
        Shape right = Wall(plate, 1, [top]), half = Wall(plate, 0.5, [top]);
        Assert.Equal(176.6519, right.IntegrateVolume().Value, 1e-3);
        Assert.Equal(78.9012, half.IntegrateVolume().Value, 1e-3);
        Assert.Null(OffsetVolumes.Check(plate, 1, JoinKind.Arc, half, "The thick solid", isWall: true));
        Diagnostic? faces = OffsetVolumes.CheckFaces(plate, 1, JoinKind.Arc, half, [top], "The thick solid");
        Assert.NotNull(faces);
        Assert.True(faces!.IsError, faces.Message);
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, faces.Code);
        Diagnostic? least = OffsetVolumes.TooLittleForItsFaces(plate, 1, JoinKind.Arc, half, [top], isWall: true, "The thick solid");
        Assert.NotNull(least);
        Assert.Equal(DiagnosticCode.InvalidResult, least!.Code);
        Assert.Contains("less than its distance, 1, times the area of its planar faces", least.Message);
        Assert.Equal(140, OffsetVolumes.NewPlanarArea(plate, 1, half, [top]), 1e-2);
        // The right wall passes both, with nothing unsaid: every face is tried now
        Assert.Null(OffsetVolumes.CheckFaces(plate, 1, JoinKind.Arc, right, [top], "The thick solid"));
        Assert.Null(OffsetVolumes.TooLittleForItsFaces(plate, 1, JoinKind.Arc, right, [top], isWall: true, "The thick solid"));
    }

    // Inwards too; and a wall a little too thin (0.9 of it): the segments find each, and the volume's bound, which a right
    // wall here passes by its round joins (1.26 of it at 1, 1.11 at -0.3), the thinner, where that is short of the bound
    [Theory]
    [InlineData(1, 0.5, true)]
    [InlineData(1, 0.9, false)]
    [InlineData(-0.3, -0.15, true)]
    [InlineData(-0.3, -0.27, false)]
    public void A_wall_too_thin_is_refused(double asked, double made, bool byVolume)
    {
        Shape plate = Plate();
        Face top = Top(plate);
        Shape thin = Wall(plate, made, [top]);
        Diagnostic? faces = OffsetVolumes.CheckFaces(plate, asked, JoinKind.Arc, thin, [top], "The thick solid");
        output.WriteLine(faces?.Message);
        Assert.True(faces is { IsError: true }, faces?.Message);
        Diagnostic? least = OffsetVolumes.TooLittleForItsFaces(plate, asked, JoinKind.Arc, thin, [top], isWall: true, "The thick solid");
        output.WriteLine(least?.Message ?? "the volume's bound passes it");
        Assert.Equal(byVolume, least is not null);
    }

    // Off the axes the bound holds as square to them: the face's reach along the opening's normal is measured in the
    // opening's frame, not by its box (review 2: by the box every face was left out, and the bound said nothing)
    [Theory]
    [InlineData("rot-plate", 1)]
    [InlineData("rot-plate", -0.3)]
    [InlineData("rot-dovetail45", -0.3)]
    [InlineData("rot-dovetail45", 1)]
    public void A_wall_half_as_thick_off_the_axes_is_refused(string name, double asked)
    {
        Shape s = Make(name);
        Face[] openings = Openings(name, s);
        var right = s.ThickSolid(openings, asked);
        var half = s.ThickSolid(openings, asked / 2);
        Assert.True(right.IsSuccess && half.IsSuccess, (right.Error ?? half.Error)?.Message);
        double rightBound = Math.Abs(asked) * OffsetVolumes.NewPlanarArea(s, Math.Abs(asked), right.Value.Shape, openings);
        double halfBound = Math.Abs(asked) * OffsetVolumes.NewPlanarArea(s, Math.Abs(asked), half.Value.Shape, openings);
        output.WriteLine($"{name} {asked}: right holds {right.Value.Shape.IntegrateVolume().Value:G6} of {rightBound:G6}, half {half.Value.Shape.IntegrateVolume().Value:G6} of {halfBound:G6}");
        Assert.True(rightBound > 0);
        Assert.Null(OffsetVolumes.Check(s, asked, JoinKind.Arc, right.Value.Shape, "It", true, openings));
        Diagnostic? least = OffsetVolumes.Check(s, asked, JoinKind.Arc, half.Value.Shape, "It", true, openings);
        output.WriteLine(least?.Message ?? "the bound passes it");
        Assert.NotNull(least);
        Assert.Contains("its wall is too thin", least!.Message);
        Assert.NotNull(OffsetVolumes.TooLittleForItsFaces(s, asked, JoinKind.Arc, half.Value.Shape, openings, isWall: true, "It"));
    }

    // A whole offset given half its distance: the box of 10 grown by 0.05 given as grown by 0.1 adds 30.4 against 0.1 × 600;
    // shrunk by 0.05 for 0.1, takes away 29.7 against 0.1 × 576.24. Both passed before
    [Theory]
    [InlineData(0.1)]
    [InlineData(-0.1)]
    public void A_whole_offset_moved_half_as_far_is_refused(double distance)
    {
        Shape box = Box(0, 0, 0, 10, 10, 10);
        Shape half = box.Offset(distance / 2).Value.Shape;
        Diagnostic? wrong = OffsetVolumes.Check(box, distance, JoinKind.Arc, half, "The offset");
        Assert.NotNull(wrong);
        Assert.Contains("times the area of its planar faces", wrong!.Message);
    }

    // Mitred joins aren't bounded (two mitred planes' prisms overlap at their edge): the box's mitred offset outwards adds
    // 61.208, more than 0.1 times its planar faces, 62.42, with no refusal
    [Fact]
    public void Mitred_joins_are_not_bounded()
    {
        Shape box = Box(0, 0, 0, 10, 10, 10);
        Shape mitred = box.Offset(0.1, new OffsetOptions { Join = JoinKind.Intersection }).Value.Shape;
        Assert.Null(OffsetVolumes.Check(box, 0.1, JoinKind.Intersection, mitred, "The offset"));
    }

    public static TheoryData<string> Shapes => new()
    {
        "plate", "box", "L", "holes", "slot", "fin", "gap", "filleted", "cylinder", "thincyl", "torus", "cone", "sphere", "far", "tiny", "huge",
        "side-open", "two-open", "step", "step-high", "U", "boss", "dovetail20", "dovetail30", "dovetail45", "dovetail70", "overhang", "wedge", "rot-plate", "rot-dovetail45",
    };

    // The faces left open: the top, but where a case says otherwise
    private static Face[] Openings(string name, Shape s) => name switch
    {
        // The plate's side at x = 10
        "side-open" => [s.AllFaces().Single(f => f.AllVertices().All(v => v.Point.X > 9.99))],
        "two-open" => [Top(s), s.AllFaces().Single(f => f.AllVertices().All(v => v.Point.X > 9.99))],
        // The lower step's top, beside the riser of the higher: a concave edge at the opening
        "step" => [s.AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 2) < 1e-9))],
        // The higher step's top, the lower's top beside it below the opening's plane
        "step-high" => [Top(s)],
        // The lower prong's top, whose plane cuts the higher prong's sides
        "U" => [s.AllFaces().Single(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 4) < 1e-9))],
        // The plate's top round the boss, the boss's walls rising from the opening
        "boss" => [PlanarWhere(s, p => Math.Abs(p.Z - 1) < 1e-9)],
        // A side of a wedge whose edge is 15 degrees
        "wedge" => [PlanarWhere(s, p => Math.Abs(p.Y - 10) < 1e-9)],
        // Turned off the axes: the face that was the top
        "rot-plate" or "rot-dovetail45" => [TurnedTop(name, s)],
        _ => [Top(s)],
    };

    // A shape turned 0.7 radians about (1, 1, 0.3) through (1, 2, 3), square to no axis (review 2)
    private static Shape OffAxes(Shape s) => Turned(s, new Point3D(1, 2, 3), new Direction3D(1, 1, 0.3), 0.7 * 180 / Math.PI);

    private static Shape Unturned(string name) => name == "rot-plate" ? Plate() : Dovetail(45);

    // The face of the turned shape that was the top: faces keep their order when the shape is turned
    private static Face TurnedTop(string name, Shape turned)
    {
        Shape before = Unturned(name);
        Face top = Top(before);
        int k = Array.FindIndex(before.AllFaces().ToArray(), f => f.IsSame(top));
        return turned.AllFaces()[k];
    }

    private static Face PlanarWhere(Shape s, Func<Point3D, bool> on) =>
        s.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => on(v.Point)));

    private static Shape Turned(Shape s, Point3D origin, Direction3D axis, double degrees) =>
        s.Transformed(Transform3D.Rotation(new Axis3D(origin, axis), Angle.FromRadians(degrees * Math.PI / 180))).Value.Shape;

    // A plate 1 thick whose four sides overhang its bottom (10 by 10) at the angle from its top: open at the top, each side's
    // offset runs past the top's edge, and its prism back to the side crosses the opening's plane (lane THW's review)
    private static Shape Dovetail(double degrees)
    {
        double w = 10 + 2 / Math.Tan(degrees * Math.PI / 180);
        Shape plate = Box(0, 0, 0, w, w, 1);
        Shape cutter = Turned(Box(-50, -50, -49, 100, 100, 50), new Point3D(0, 0, 1), Direction3D.UnitY, degrees);
        for (int i = 0; i < 4; i++)
        {
            plate = plate.Cut(Turned(cutter, new Point3D(w / 2, w / 2, 0), Direction3D.UnitZ, 90 * i)).Value.Shape;
        }
        return plate.AllSolids()[0];
    }

    private static Shape Make(string name) => name switch
    {
        "plate" => Plate(),
        "box" => Box(0, 0, 0, 10, 10, 10),
        // A concave edge along the L's inner corner
        "L" => Box(0, 0, 0, 10, 10, 4).Cut(Box(5, 5, -1, 6, 6, 6)).Value.Shape.AllSolids()[0],
        // Holes of radius 0.5, which an offset outwards past 0.5 closes
        "holes" => Enumerable.Range(0, 4).Aggregate(Plate(), (s, i) =>
            s.Cut(Solid.Cylinder(0.5, 3, new Frame3D(new Point3D(2.5 + 5 * (i % 2), 2.5 + 5 * (i / 2), -1), Direction3D.D.Z)).Value.Shape).Value.Shape.AllSolids()[0]),
        // A slot 1 wide, whose sides meet moved inwards past 0.5
        "slot" => Box(0, 0, 0, 10, 10, 5).Cut(Box(4.5, -1, 1, 1, 12, 5)).Value.Shape.AllSolids()[0],
        // A fin 0.6 thick on a base, gone moved inwards past 0.3
        "fin" => Box(0, 0, 0, 10, 10, 2).Fuse(Box(4.7, 0, 2, 0.6, 10, 3)).Value.Shape.AllSolids()[0],
        // Two blocks 0.4 apart on a base, the gap closed moved outwards past 0.2
        "gap" => Box(0, 0, 0, 10, 10, 1).Fuse(Box(0, 0, 1, 4.8, 10, 3)).Value.Shape.Fuse(Box(5.2, 0, 1, 4.8, 10, 3)).Value.Shape.AllSolids()[0],
        "filleted" => Filleted(),
        "cylinder" => Solid.Cylinder(5, 2).Value.Shape,
        // Radius 1, near the distances tried
        "thincyl" => Solid.Cylinder(1, 3).Value.Shape,
        "torus" => Solid.Torus(5, 1).Value.Shape,
        "cone" => Solid.Cone(4, 1, 3).Value.Shape,
        "sphere" => Solid.Sphere(3).Value.Shape,
        // The plate far from the origin
        "far" => Box(1e5, -2e5, 3e5, 10, 10, 1),
        // The plate a thousand times smaller and larger, the distances with it
        "tiny" => Box(0, 0, 0, 0.01, 0.01, 0.001),
        "huge" => Box(0, 0, 0, 1e4, 1e4, 1e3),
        "side-open" or "two-open" => Plate(),
        "step" or "step-high" => Box(0, 0, 0, 10, 10, 2).Fuse(Box(0, 0, 2, 5, 10, 3)).Value.Shape.AllSolids()[0],
        // Two prongs on a base, 3 and 5 high
        "boss" => Box(0, 0, 0, 10, 10, 1).Fuse(Box(3, 3, 1, 4, 4, 2)).Value.Shape.AllSolids()[0],
        "dovetail20" => Dovetail(20),
        "dovetail30" => Dovetail(30),
        "dovetail45" => Dovetail(45),
        "dovetail70" => Dovetail(70),
        // One side overhanging at 30 degrees, the rest upright
        "overhang" => Box(0, 0, 0, 10, 10, 2).Cut(Turned(Box(-50, -50, -48, 100, 100, 50), new Point3D(0, 0, 2), Direction3D.UnitY, 30)).Value.Shape.AllSolids()[0],
        "wedge" => Box(0, 0, 0, 10, 10, 10).Cut(Turned(Box(0, -1, 0, 30, 12, 20), Point3D.Origin, Direction3D.UnitY, -15)).Value.Shape.AllSolids()[0],
        "rot-plate" or "rot-dovetail45" => OffAxes(Unturned(name)),
        "U" => Box(0, 0, 0, 10, 10, 1).Fuse(Box(0, 0, 1, 3, 10, 3)).Value.Shape.Fuse(Box(7, 0, 1, 3, 10, 5)).Value.Shape.AllSolids()[0],
        _ => throw new ArgumentException(name),
    };

    private static Shape Filleted()
    {
        Shape box = Box(0, 0, 0, 10, 10, 4);
        return box.Fillet(box.AllEdges().Where(e => e.AllVertices().Any(v => v.Point.Z < 1)), 1).Value.Shape;
    }

    // Every right result the kernel makes, offsets and walls, both ways, holds at least the bound (a slab exactly, its round
    // joins more): concave edges and corners, holes and gaps closed and fins and slots gone (the offset trimmed where it
    // crosses itself), fillets, cylinders and a torus of radius near the distance, a cone, a sphere, far from the origin
    [Theory]
    [MemberData(nameof(Shapes))]
    public void Right_results_hold_at_least_the_bound(string name)
    {
        Shape s = Make(name);
        double v0 = s.IntegrateVolume().Value, least = double.PositiveInfinity;
        int tried = 0;
        double scale = name switch { "tiny" => 1e-3, "huge" => 1e3, _ => 1 };
        foreach (double unscaled in new[] { 0.1, 0.25, 0.5, 1, 1.5, 2, -0.1, -0.29, -0.45, -0.9 })
        {
            double t = unscaled * scale;
            foreach (bool wall in new[] { false, true })
            {
                if (wall && !s.AllFaces().Any(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane))
                {
                    continue;
                }
                Face[] openings = wall ? Openings(name, s) : [];
                var made = wall ? s.ThickSolid(openings, t) : s.Offset(t);
                if (!made.IsSuccess)
                {
                    output.WriteLine($"{name} t={t} wall={wall}: not made, {made.Error!.Code}");
                    continue;
                }
                Shape r = made.Value.Shape;
                double v = r.IntegrateVolume().Value;
                double held = wall ? v : Math.Abs(v - v0);
                double bound = Math.Abs(t) * OffsetVolumes.NewPlanarArea(s, Math.Abs(t), r, openings);
                output.WriteLine($"{name} t={t} wall={wall}: holds {held:G6}, bound {bound:G6}, ratio {held / bound:G4} [{string.Join(";", made.Diagnostics.Select(d => d.Code))}]");
                Assert.True(!(bound > 0) || held >= bound * 0.999, $"{name} {t} {wall}");
                least = Math.Min(least, bound > 0 ? held / bound : double.PositiveInfinity);
                Assert.Null(OffsetVolumes.Check(s, t, JoinKind.Arc, r, "It", wall));
                Assert.Null(OffsetVolumes.Check(s, t, JoinKind.Arc, r, "It", wall, openings));
                Diagnostic? faces = OffsetVolumes.CheckFaces(s, t, JoinKind.Arc, r, openings, "It");
                Assert.False(faces is { IsError: true }, faces?.Message);
                Assert.Null(OffsetVolumes.TooLittleForItsFaces(s, t, JoinKind.Arc, r, openings, wall, "It"));
                tried++;
            }
        }
        output.WriteLine($"{name}: {tried} made, least ratio {least:G4}");
        Assert.True(tried > 0);
    }

    // Faces none of whose points could be tried for an opening are named in offset.unverified, not passed in silence: a
    // frustum (radii 5 and 3, 1 high) hollowed outwards by 1 with its top open, where every point of its conical side tried,
    // moved along its normal, comes up through the opening's plane, past which the wall is cut off. Its bottom is tried, and
    // the volume's bound holds the wall to 1 times its bottom's offset (78.54)
    [Fact]
    public void Faces_untried_for_an_opening_are_named()
    {
        Shape frustum = Solid.Cone(5, 3, 1).Value.Shape;
        Face top = Top(frustum);
        Face side = frustum.AllFaces().Single(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Cone);
        var made = frustum.ThickSolid([top], 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic? faces = OffsetVolumes.CheckFaces(frustum, 1, JoinKind.Arc, made.Value.Shape, [top], "The thick solid");
        output.WriteLine(faces?.Message ?? "nothing said");
        Assert.NotNull(faces);
        Assert.False(faces!.IsError, faces.Message);
        Assert.Equal(OffsetDiagnostics.Unverified, faces.Code);
        Assert.Contains("a conical face of its input, within reach of an opening, couldn't be tried", faces.Message);
        Assert.True(faces.Shapes.Single().IsSame(side));
        // The kernel's own thick solid carries it
        Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.Unverified);
        Assert.Equal(25 * Math.PI, OffsetVolumes.NewPlanarArea(frustum, 1, made.Value.Shape, [top]), 0.1);
    }
}
