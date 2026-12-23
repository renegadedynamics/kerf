// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Offsets of shapes whose placement holds a reflection, which only data makes since decision 82904 (the public
/// <c>Moved</c> and <c>Located</c> put it in the geometry): mirrored first, or refused where that would part a face from its
/// neighbours (decision 2817).
/// </summary>
public class ReflectedPlacementTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly Placement Mirror = new(Transform3D.Mirror(new Frame3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 0))));

    [Fact]
    public void A_solid_whose_placement_reflects_is_offset_as_its_mirror_image()
    {
        Shape box = ((Shape)Solid.Box(10, 10, 10).Value.Shape).MovedAsPlacement(Mirror);
        Assert.True(box.IntegrateVolume().Value < 0);
        Assert.Equal(1728, box.Offset(1, Mitred).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(512, box.Offset(-1, Mitred).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void A_face_placed_by_a_reflection_inside_a_shell_is_refused_naming_it()
    {
        // Applying a face's own reflection to its geometry alone would part it from its neighbours, so such a shell is refused
        Shape reflected = ((Shape)Solid.Cone(10, 0, 20).Value.Shape).MovedAsPlacement(Mirror);
        Shell shell = Shell.Create(reflected.AllFaces());
        var made = shell.Thicken(1, Mitred);
        Assert.False(made.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidInput, made.Error!.Code);
        Assert.Contains("placed by a reflection inside the shape", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains(made.Error.Shapes.Single(), shell.AllFaces().Select(f => (Shape)f), ShapeComparer.Same);
        // One solid placed by a reflection put in a compound twice: mirrored part by part, it would come apart into two copies.
        // Said as that, not as a face placed by a reflection inside a shell
        Shape solid = ((Shape)Solid.Box(10, 10, 10).Value.Shape).MovedAsPlacement(Mirror);
        var twice = ((Shape)Compound.Create([solid, solid])).Offset(1, Mitred);
        Assert.Equal(DiagnosticCode.InvalidInput, twice.Error!.Code);
        Assert.Contains("placed by a reflection is in it more than once", twice.Error.Message, StringComparison.Ordinal);
    }
}
