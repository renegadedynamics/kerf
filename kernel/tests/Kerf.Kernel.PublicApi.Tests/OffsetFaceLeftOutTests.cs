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
/// <c>offset.face-left-out</c> (<see cref="OffsetOperations.FaceLeftOut"/>), naming the face, and <see cref="OffsetVolumes.CheckFaces"/>
/// for a result made another way (decision 7601).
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
    private static readonly OffsetOptions AsTheLayer = new() { Intersection = true, RemoveInternalEdges = true };

    private static Result<Built<Shape>> Offset(Shape shape, double distance) => shape.ThickSolid([], distance, AsTheLayer);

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
            Result<Built<Shape>> made = Offset(plate, d);
            Assert.False(made.IsSuccess);
            Assert.Equal(OffsetOperations.FaceLeftOut, made.Error!.Code);
            Assert.True(made.Error.Shapes.Single().IsSame(Hole(plate)));
            Assert.Empty(made.Error.Values);
            Assert.StartsWith("The thick solid is wrong: it keeps material ", made.Error.Message, StringComparison.Ordinal);
            // What was made is carried, as for every result found wrong
            Assert.True(made.TryGetInvalid(out Built<Shape>? wrong));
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
            double expected = box.Cut(hole).Value.Shape.IntegrateVolume(Measured);
            Assert.Equal(expected, made.IntegrateVolume(Measured), 1e-3 * expected);
            Assert.Null(OffsetVolumes.CheckFaces(plate, -d, made, [], "The offset"));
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
        Diagnostic? wrong = OffsetVolumes.CheckFaces(plate, -9, bare, [], "The offset");
        Assert.NotNull(wrong);
        Assert.Equal(OffsetOperations.FaceLeftOut, wrong.Code);
        Assert.True(wrong.Shapes.Single().IsSame(Hole(plate)));
        // Outwards, a result that lacks what lies within the distance of a face: the plate itself, grown by nothing
        Diagnostic? short_ = OffsetVolumes.CheckFaces(plate, 2, plate, [], "The offset");
        Assert.NotNull(short_);
        Assert.Contains("lacks material", short_.Message, StringComparison.Ordinal);
        // A wall must hold what the input holds within its thickness of each face but the openings: a box hollowed by 2 with its
        // top open passes, and the box itself, with no cavity, passes too (it holds all of that); a box hollowed by 1 doesn't
        Solid box = Solid.Box(40, 30, 20).Value.Shape;
        Face top = box.AllFaces().MaxBy(f => f.CentreOfArea().Z);
        Shape wall2 = box.Hollow([top], -2).Value.Shape;
        Assert.Null(OffsetVolumes.CheckFaces(box, -2, wall2, [top], "The hollow solid"));
        Shape wall1 = box.Hollow([top], -1).Value.Shape;
        Diagnostic? thin = OffsetVolumes.CheckFaces(box, -2, wall1, [top], "The hollow solid");
        Assert.NotNull(thin);
        Assert.Equal(5, thin.Shapes.Length);
        Assert.StartsWith("The hollow solid is wrong: its wall lacks material", thin.Message, StringComparison.Ordinal);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => OffsetVolumes.CheckFaces(plate, -9, bare, [], "The offset", cancelled.Token));
        KernelAssert.Throws<ArgumentNullException>(() => OffsetVolumes.CheckFaces(plate, -9, bare, null!, "The offset"));
    }

    [Fact]
    public void A_face_that_rightly_goes_isnt_named()
    {
        // A box rounded at 2 on every edge, shrunk by 3: the rounds close up and go, leaving a box 34 × 24 × 14
        Solid box = Solid.Box(40, 30, 20).Value.Shape;
        Shape rounded = box.Fillet(box.AllEdges(), 2).Value.Shape.AllSolids()[0];
        Result<Built<Shape>> made = Offset(rounded, -3);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(34 * 24 * 14, made.Value.Shape.IntegrateVolume(Measured), 1e-3);
    }

    [Fact]
    public void A_face_thickened_is_checked_too()
    {
        // The plate's top, 40 × 30, thickened either way by 5: a slab of 6000, which holds every segment from the face
        Face top = Plate().AllFaces().MaxBy(f => f.CentreOfArea().Z);
        foreach (double t in new[] { -5.0, 5 })
        {
            Result<Built<Solid>> made = top.Thicken(t);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(6000, made.Value.Shape.IntegrateVolume(Measured), 1e-3);
        }
    }
}
