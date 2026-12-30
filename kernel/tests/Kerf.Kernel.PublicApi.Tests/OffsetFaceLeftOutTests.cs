// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// An offset that left a face's offset out and made a valid solid of a plausible size, which every other check passed: now
/// <c>offset.face-left-out</c> (<see cref="OffsetDiagnostics.FaceLeftOut"/>), naming the face, and <see cref="OffsetVolumes.CheckFaces"/>
/// for a result made another way (decision 2901).
/// </summary>
public class OffsetFaceLeftOutTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // A box 40 × 30 × 20 about the origin with a hole of radius 1.5 along x, its axis 4 below the middle
    private static Solid Plate() =>
        Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape
             .Cut(Solid.Cylinder(1.5, 60, new Frame3D(new Point3D(-30, 0, -4), new Direction3D(1, 0, 0))).Value.Shape)
             .Value.Shape.AllSolids()[0];

    // As Kerf.Modeling offsets a solid: every pair of faces intersected, internal edges removed
    private static readonly OffsetOptions AsTheLayer = new() { IntersectAllFaces = true, RemoveInternalEdges = true };

    private static Result<ShapeWithHistory<Shape>> Offset(Shape shape, double distance) => shape.ThickSolid([], distance, AsTheLayer);

    private static Face Hole(Shape shape) => shape.AllFaces().Single(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);

    [Fact]
    public void A_hole_that_swallows_the_part_fails_naming_it()
    {
        // Moved inwards by d the box shrinks to (40 - 2d) × (30 - 2d) × (20 - 2d) and the hole grows to 1.5 + d, so material is
        // left only while the far corners of the box's section, 15 - d across and 14 - d above the axis, lie outside the
        // hole: (15 - d)² + (14 - d)² > (1.5 + d)², up to d ≈ 7.88. Kerf gave the box shrunk with no hole from 8: at 9, a
        // 22 × 12 × 2 box of 528
        Solid plate = Plate();
        Assert.True(Offset(plate, -7.5).IsSuccess);
        foreach (double d in new[] { -7.9, -8, -9 })
        {
            Result<ShapeWithHistory<Shape>> made = Offset(plate, d);
            Assert.False(made.IsSuccess);
            Assert.Equal(OffsetDiagnostics.FaceLeftOut, made.Error!.Code);
            Assert.True(made.Error.Shapes.Single().IsSame(Hole(plate)));
            Assert.Empty(made.Error.Values);
            Assert.StartsWith("The thick solid is wrong: it keeps material ", made.Error.Message, StringComparison.Ordinal);
            // What was made is carried, as for every result found wrong
            Assert.True(made.TryGetInvalid(out ShapeWithHistory<Shape>? wrong));
            Assert.True(wrong.Shape.AllSolids().Length > 0);
        }
    }

    [Fact]
    public void Correct_offsets_pass_the_check()
    {
        // Short of 7.88 the hole cuts the shrunk box: (40 - 2d) × (30 - 2d) × (20 - 2d) less the cylinder of 1.5 + d through it
        Solid plate = Plate();
        foreach (double d in new[] { 1.0, 4, 7 })
        {
            Shape made = Offset(plate, -d).Value.Shape;
            Shape box = Solid.Box(new Point3D(-20 + d, -15 + d, -10 + d), new Point3D(20 - d, 15 - d, 10 - d)).Value.Shape;
            Shape hole = Solid.Cylinder(1.5 + d, 60, new Frame3D(new Point3D(-30, 0, -4), new Direction3D(1, 0, 0))).Value.Shape;
            double expected = box.Cut(hole).Value.Shape.IntegrateVolume(Measured).Value;
            Assert.Equal(expected, made.IntegrateVolume(Measured).Value, 1e-3 * expected);
            Assert.Null(OffsetVolumes.CheckFaces(plate, -d, JoinKind.Arc, made, [], "The offset"));
        }
        // Outwards the hole closes at 1.5, rightly gone
        Assert.True(Offset(plate, 1.4).IsSuccess);
    }

    [Fact]
    public void CheckFaces_names_what_was_left_out_and_obeys_cancellation()
    {
        Solid plate = Plate();
        // The box shrunk by 9 without its hole, as the engine made it: the hole's face is named
        Shape bare = Solid.Box(new Point3D(-11, -6, -1), new Point3D(11, 6, 1)).Value.Shape;
        Diagnostic? wrong = OffsetVolumes.CheckFaces(plate, -9, JoinKind.Arc, bare, [], "The offset");
        Assert.NotNull(wrong);
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, wrong.Code);
        Assert.True(wrong.Shapes.Single().IsSame(Hole(plate)));
        // Outwards, a result that lacks what lies within the distance of a face: the plate itself, grown by nothing
        Diagnostic? short_ = OffsetVolumes.CheckFaces(plate, 2, JoinKind.Arc, plate, [], "The offset");
        Assert.NotNull(short_);
        Assert.Contains("lacks material", short_.Message, StringComparison.Ordinal);
        // A wall must hold what the input holds within its thickness of each face but the openings: a box hollowed by 2 with its
        // top open passes, and the box itself, with no cavity, passes too (it holds all of that); a box hollowed by 1 doesn't
        Solid box = Solid.Box(40, 30, 20).Value.Shape;
        Face top = box.AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        Shape wall2 = box.Hollow([top], -2).Value.Shape;
        Assert.Null(OffsetVolumes.CheckFaces(box, -2, JoinKind.Arc, wall2, [top], "The hollow solid"));
        Shape wall1 = box.Hollow([top], -1).Value.Shape;
        Diagnostic? thin = OffsetVolumes.CheckFaces(box, -2, JoinKind.Arc, wall1, [top], "The hollow solid");
        Assert.NotNull(thin);
        Assert.Equal(5, thin.Shapes.Length);
        Assert.StartsWith("The hollow solid is wrong: its wall lacks material", thin.Message, StringComparison.Ordinal);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => OffsetVolumes.CheckFaces(plate, -9, JoinKind.Arc, bare, [], "The offset", cancelled.Token));
        KernelAssert.Throws<ArgumentNullException>(() => OffsetVolumes.CheckFaces(plate, -9, JoinKind.Arc, bare, null!, "The offset"));
    }

    [Fact]
    public void A_face_that_rightly_goes_isnt_named()
    {
        // A box rounded at 2 on every edge, shrunk by 3: the rounds close up and go, leaving a box 34 × 24 × 14
        Solid box = Solid.Box(40, 30, 20).Value.Shape;
        Shape rounded = box.Fillet(box.AllEdges(), 2).Value.Shape.AllSolids()[0];
        Result<ShapeWithHistory<Shape>> made = Offset(rounded, -3);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(34 * 24 * 14, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
    }

    [Fact]
    public void A_face_thickened_is_checked_too()
    {
        // The plate's top, 40 × 30, thickened either way by 5: a slab of 6000, which holds every segment from the face
        Face top = Plate().AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        foreach (double t in new[] { -5.0, 5 })
        {
            Result<ShapeWithHistory<Solid>> made = top.Thicken(t);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(6000, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        }
    }

    // Two faces 10 × 10 folded along the z axis at an angle: a V's arms 10 long from the origin, along x and at the angle to it,
    // extruded 10 up. Thickened by a positive amount the slab goes into the fold
    private static Shape Fold(double degrees)
    {
        double a = degrees * Math.PI / 180;
        Wire v = Wire.Polygon([new Point3D(10 * Math.Cos(a), 10 * Math.Sin(a), 0), new Point3D(0, 0, 0), new Point3D(10, 0, 0)]).Value;
        return v.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
    }

    [Theory]
    // Each arm's slab is L × t = 10 × t, over the height of 10. Into a fold of angle α the two slabs' offset faces meet t / sin(α/2)
    // out along the bisector, so each slab loses a right triangle of legs t and t·cot(α/2): 2·L·t − t²·cot(α/2), either join.
    // Away from it, a round join adds a sector of radius t and angle π − α, t²(π − α)/2, and a mitred join two such triangles,
    // t²·cot(α/2). So, times 10:
    //   30°, t = 1:  into 20 − 3.7321 = 16.2679 → 162.679; round 20 + 1.3090 → 213.090; mitred 20 + 3.7321 → 237.321
    //   60°, t = 3:  into 60 − 15.5885 → 444.115; round 60 + 9.4248 → 694.248; mitred 60 + 15.5885 → 755.885
    //   90°, t = 3:  into 60 − 9 → 510; round 60 + 7.0686 → 670.686; mitred 60 + 9 → 690
    //   120°, t = 3: into 60 − 5.1962 → 548.038; round 60 + 4.7124 → 647.124; mitred 60 + 5.1962 → 651.962
    // At 30° and 60° the normal from a point a sixth of the way along one arm meets the other arm a·tan α in, short of the
    // thickness, and the other arm is a face of the result: 0.962 and 2.887. The check took that for a face left out
    [InlineData(30, 1)]
    [InlineData(60, 3)]
    [InlineData(90, 3)]
    [InlineData(120, 3)]
    public void A_shell_folded_at_an_angle_thickens_either_way_with_either_join(double degrees, double t)
    {
        Shape fold = Fold(degrees);
        double half = degrees * Math.PI / 360, cot = 1 / Math.Tan(half);
        double into = 10 * (2 * 10 * t - t * t * cot);
        double round = 10 * (2 * 10 * t + t * t * (Math.PI - 2 * half) / 2);
        double mitred = 10 * (2 * 10 * t + t * t * cot);
        foreach (var (join, away) in new[] { (JoinKind.Arc, round), (JoinKind.Intersection, mitred) })
        {
            var options = new OffsetOptions { Join = join };
            foreach (var (thickness, volume) in new[] { (t, into), (-t, away) })
            {
                Result<ShapeWithHistory<Solid>> made = fold.Thicken(thickness, options);
                Assert.True(made.IsSuccess, $"{degrees}° by {thickness} with {join}: {made.Error?.Message}");
                Assert.Empty(made.Diagnostics);
                Assert.Equal(volume, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-6 * volume);
            }
        }
    }

    [Fact]
    public void A_shell_of_several_faces_thickened_either_way()
    {
        // A box 40 × 30 × 20 with its top open, thickened by 2. Inwards it is the box less a box 36 × 26 × 18, 24000 − 16848 =
        // 7152, either join. Outwards with mitres it is a box 44 × 34 × 22 less the box, 32912 − 24000 = 8912; with round joins
        // the five slabs, 2·(1200 + 2·800 + 2·600) = 8000, a quarter cylinder of radius 2 along each of the eight edges that
        // aren't open, π·(140 + 80) = 691.150, and four eighths of a sphere at the bottom corners, 16.755: 8707.906
        Solid box = Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape;
        Face top = box.AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        Shell open = Shell.Create(box.AllFaces().Where(f => !f.IsSame(top)));
        foreach (var (t, join, volume) in new[]
                 {
                     (-2.0, JoinKind.Arc, 7152.0), (-2.0, JoinKind.Intersection, 7152.0),
                     (2.0, JoinKind.Arc, 8000 + Math.PI * 220 + 2 * Math.PI * 8 / 3), (2.0, JoinKind.Intersection, 8912.0),
                 })
        {
            Result<ShapeWithHistory<Solid>> made = open.Thicken(t, new OffsetOptions { Join = join });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(volume, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-6 * volume);
        }
    }

    [Fact]
    public void A_hole_left_out_far_from_the_results_faces_is_found_from_where_its_segments_start()
    {
        // A plate 200 × 200 × 10 with a hole of radius 0.5 through it, shrunk by 3: 194 × 194 × 4 less a hole of 3.5,
        // 150544 − π·3.5²·4 = 150390.06. Given as its result the plate shrunk without the hole, no face of that crosses a segment
        // from the hole (the nearest is 96 away), but the point just behind the hole's face is inside it, where an offset inwards
        // has nothing
        Solid plate = Solid.Box(new Point3D(-100, -100, -5), new Point3D(100, 100, 5)).Value.Shape
                           .Cut(Solid.Cylinder(0.5, 20, new Frame3D(new Point3D(0, 0, -10), new Direction3D(0, 0, 1))).Value.Shape)
                           .Value.Shape.AllSolids()[0];
        Result<ShapeWithHistory<Shape>> right = Offset(plate, -3);
        Assert.True(right.IsSuccess, right.Error?.Message);
        Assert.Equal(150544 - Math.PI * 3.5 * 3.5 * 4, right.Value.Shape.IntegrateVolume(Measured).Value, 1e-2);
        Assert.Null(OffsetVolumes.CheckFaces(plate, -3, JoinKind.Arc, right.Value.Shape, [], "The offset"));
        Shape bare = Solid.Box(new Point3D(-97, -97, -2), new Point3D(97, 97, 2)).Value.Shape;
        Diagnostic? wrong = OffsetVolumes.CheckFaces(plate, -3, JoinKind.Arc, bare, [], "The offset");
        Assert.NotNull(wrong);
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, wrong.Code);
        Assert.True(wrong.Shapes.Single().IsSame(Hole(plate)));
        // The material is right against the face, which isn't a depth to print as 0
        Assert.Equal("The offset is wrong: it keeps material next to a cylindrical face of radius 0.5, nearer than the 3 it was moved "
                     + "inwards, so that face's offset was left out.", wrong.Message);
    }

    // A plate 60 × 40 × 5 with four holes of diameter 3.2, their centres 5 in from two edges
    private static Solid Mounting()
    {
        var holes = new[] { (5.0, 5.0), (55.0, 5.0), (5.0, 35.0), (55.0, 35.0) }
            .Select(c => (Shape)Solid.Cylinder(1.6, 20, new Frame3D(new Point3D(c.Item1, c.Item2, -5), new Direction3D(0, 0, 1))).Value.Shape)
            .ToList();
        return BooleanOperations.Cut([Solid.Box(new Point3D(0, 0, 0), new Point3D(60, 40, 5)).Value.Shape], holes).Value.Shape.AllSolids()[0];
    }

    [Fact]
    public void An_offset_inwards_that_loses_material_it_must_keep_is_made_with_round_joins()
    {
        // Shrunk by 2 the plate is 56 × 36 × 1 = 2016 from (2, 2, 2), and each hole grows to 3.6, 3 from the two edges near it,
        // so it cuts off the corner beyond it: in the plate it takes π·3.6² less two segments past those edges, each
        // 3.6²·acos(3/3.6) − 3·√(3.6² − 3²) = 1.620565, so 37.473911. 2016 − 4·37.473911 = 1866.1044, in five solids. Every edge of
        // the plate is convex, so mitred joins must make the same
        Solid plate = Mounting();
        Result<ShapeWithHistory<Shape>> round = Offset(plate, -2);
        Assert.True(round.IsSuccess, round.Error?.Message);
        Assert.Equal(5, round.Value.Shape.AllSolids().Length);
        Assert.Equal(1866.1044, round.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        // With mitred joins the engine gives a sliver of 0.44 at a corner. That is found, and round joins, which make the same solid
        // here, are used (decision 87904)
        Result<ShapeWithHistory<Shape>> mitred = plate.ThickSolid([], -2, AsTheLayer with { Join = JoinKind.Intersection });
        Assert.True(mitred.IsSuccess, mitred.Error?.Message);
        Assert.Equal(5, mitred.Value.Shape.AllSolids().Length);
        Assert.Equal(1866.1044, mitred.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        // Such a sliver: points 2.08 under the top face are at least that far from every face, and an offset of 2 inwards keeps them
        Shape sliver = Solid.Box(new Point3D(28, 2, 2), new Point3D(29, 3, 3)).Value.Shape;
        Diagnostic? lost = OffsetVolumes.CheckFaces(plate, -2, JoinKind.Intersection, sliver, [], "The offset");
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, lost?.Code);
        Assert.Contains("lacks material 2.08 in from", lost!.Message, StringComparison.Ordinal);
        Assert.EndsWith("so material an offset keeps is missing.", lost.Message, StringComparison.Ordinal);
        // The round result checked as if mitred passes too
        Assert.Null(OffsetVolumes.CheckFaces(plate, -2, JoinKind.Intersection, round.Value.Shape, [], "The offset"));
    }

    [Fact]
    public void A_mitre_inwards_may_take_more_at_a_concave_edge()
    {
        // An L, its arm 40 × 20 × 2 beside a block 20 × 20 × 20: 8800. Shrunk by 0.5 with mitres, the inside corner where the
        // arm meets the block (19 long, between the arm's offset sides) loses a square 0.5 × 0.5 where round joins keep a quarter
        // of a circle less: 19·(0.25 − π/16) = 1.0194 more taken. Neither is wrong; the check of material kept isn't made for
        // mitres at a concave edge, where it doesn't hold
        Solid l = Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 20, 2)).Value.Shape
                       .Fuse(Solid.Box(new Point3D(0, 0, 0), new Point3D(20, 20, 20)).Value.Shape).Value.Shape.AllSolids()[0];
        double round = Offset(l, -0.5).Value.Shape.IntegrateVolume(Measured).Value;
        Result<ShapeWithHistory<Shape>> mitred = l.ThickSolid([], -0.5, AsTheLayer with { Join = JoinKind.Intersection });
        Assert.True(mitred.IsSuccess, mitred.Error?.Message);
        Assert.Equal(round - 19 * (0.25 - Math.PI / 16), mitred.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
    }

    [Fact]
    public void A_wall_made_outwards_is_checked()
    {
        // The box hollowed outwards by 2 with its top open is the open box thickened outwards: 8707.906 (above). The wall made
        // by 1, taken for one of 2, lacks material 1 out from each of its five faces
        Solid box = Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape;
        Face top = box.AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        Result<ShapeWithHistory<Solid>> wall = box.Hollow([top], 2);
        Assert.True(wall.IsSuccess, wall.Error?.Message);
        Assert.Equal(8000 + Math.PI * 220 + 2 * Math.PI * 8 / 3, wall.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        Diagnostic? thin = OffsetVolumes.CheckFaces(box, 2, JoinKind.Arc, box.Hollow([top], 1).Value.Shape, [top], "The hollow solid");
        Assert.NotNull(thin);
        Assert.Equal(5, thin.Shapes.Length);
        Assert.Equal("The hollow solid is wrong: its wall lacks material 1 from 5 of the input's faces, a planar face among them, nearer "
                     + "than its thickness of 2, so their offsets were left out.", thin.Message);
    }

    [Fact]
    public void What_cant_be_checked_says_so()
    {
        // A distance no more than about 120 times the faces' tolerance leaves no segment to try, nor a room to look for (decision 89303); a face has no inside
        Solid box = Solid.Box(40, 30, 20).Value.Shape;
        Diagnostic? tiny = OffsetVolumes.CheckFaces(box, -1e-6, JoinKind.Arc, box, [], "The offset");
        Assert.NotNull(tiny);
        Assert.False(tiny.IsError);
        Assert.Equal(OffsetDiagnostics.Unverified, tiny.Code);
        Assert.Equal("offset.unverified", OffsetDiagnostics.Unverified.Value);
        Assert.Equal("The offset wasn't checked for a face whose offset was left out: the distance of 1E-06 is too small beside the "
                     + "faces' tolerance of 1E-07. The offset couldn't be checked for a small piece left out: 1E-06 is too small a distance "
                     + "for the check to measure.", tiny.Message);
        Face top = box.AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        Diagnostic? face = OffsetVolumes.CheckFaces(top, -1, JoinKind.Arc, box, [], "The offset");
        Assert.Equal(OffsetDiagnostics.Unverified, face!.Code);
        Assert.EndsWith("its input has no solid.", face.Message, StringComparison.Ordinal);
        Diagnostic? none = OffsetVolumes.CheckFaces(box, -1, JoinKind.Arc, top, [], "The offset");
        Assert.Equal(OffsetDiagnostics.Unverified, none!.Code);
        Assert.EndsWith("it has no solid.", none.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Only_the_skin_is_built_and_only_it_can_be_asked_for()
    {
        // OCCT builds only the skin and removes no self-intersections: BRepOffset_MakeOffset::Initialize takes a mode and a
        // flag for them and stores neither, and every offset, thick solid, hollow and thickening goes through it. The options
        // offered both, so a pipe, both sides or a cleaned result could be asked for and the skin given in silence; now they
        // offer neither (the engine's own test, Mode_and_self_intersection_change_nothing, shows they did nothing)
        Assert.Null(typeof(OffsetOptions).GetProperty("Mode"));
        Assert.Null(typeof(OffsetOptions).GetProperty("SelfIntersection"));
        Assert.DoesNotContain(typeof(OffsetOptions).Assembly.GetExportedTypes(), static t => t.Name == "OffsetMode");
        // What is built, the skin, still passes at its volumes worked by hand
        Solid box = Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape;
        Face top = box.AllFaces().MaxBy(f => f.CenterOfArea().Value.Z);
        // Shrunk by 2: 36 × 26 × 16 = 14976
        Result<ShapeWithHistory<Shape>> shrunk = box.ThickSolid([], -2, AsTheLayer);
        Assert.True(shrunk.IsSuccess, shrunk.Error?.Message);
        Assert.Empty(shrunk.Diagnostics);
        Assert.Equal(14976, shrunk.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        // Hollowed by 2 with its top open: 24000 less 36 × 26 × 18 = 7152
        Result<ShapeWithHistory<Solid>> wall = box.Hollow([top], -2, AsTheLayer);
        Assert.True(wall.IsSuccess, wall.Error?.Message);
        Assert.Equal(7152, wall.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        // Two faces folded at 60°, thickened into the fold by 3: 444.115 (above)
        Result<ShapeWithHistory<Solid>> fold = Fold(60).Thicken(3);
        Assert.True(fold.IsSuccess, fold.Error?.Message);
        Assert.Equal(444.115, fold.Value.Shape.IntegrateVolume(Measured).Value, 1e-3);
        // The plate whose hole should swallow it, shrunk by 9, is the bare box, and fails
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, Plate().ThickSolid([], -9, AsTheLayer).Error!.Code);
    }
}
