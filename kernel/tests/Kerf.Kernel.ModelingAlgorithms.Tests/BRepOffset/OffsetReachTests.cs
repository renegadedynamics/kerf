// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Fixes;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The check of an offset for a face left out (<c>OffsetReach</c>, decision 2901) with tolerances a repair leaves: ShapeFix
/// can give edges tolerances far larger than their faces', and the check judged the shortest segment it could try by the
/// largest tolerance of any edge or vertex, so it tried nothing at an ordinary distance, and said nothing.
/// </summary>
public class OffsetReachTests
{
    // A box 40 × 30 × 20 about the origin with a hole of radius 1.5 along x, its axis 4 below the middle
    private static Shape Plate() =>
        Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape
             .Cut(Solid.Cylinder(1.5, 60, new Frame3D(new Point3D(-30, 0, -4), new Direction3D(1, 0, 0))).Value.Shape)
             .Value.Shape.AllSolids()[0];

    // The box shrunk by 9 without its hole, as the engine made it: nothing should be left past 7.88
    private static Shape Bare() => Solid.Box(new Point3D(-11, -6, -1), new Point3D(11, 6, 1)).Value.Shape;

    [Fact]
    public void Edges_with_large_tolerances_dont_stop_the_check()
    {
        // Edges and vertices at 0.1, the faces at their own 1e-7: 120 times 0.1 is 12, more than the 9 asked, so nothing was
        // tried. The points tried are inside the faces, so the faces' tolerances say how near a segment may start
        Shape loose = new ShapeToleranceFixer().WithTolerance(Plate(), 0.1, ShapeKind.Wire);
        Assert.Equal(0.1, loose.AllEdges().Max(e => Kerf.Engine.Topology.Brep.Tool.Tolerance(e)), 12);
        Diagnostic? wrong = OffsetVolumes.CheckFaces(loose, -9, JoinKind.Arc, Bare(), [], "The offset");
        Assert.NotNull(wrong);
        Assert.True(wrong.IsError);
        Assert.Equal(OffsetDiagnostics.FaceLeftOut, wrong.Code);
        Assert.Equal(ShapeKind.Face, wrong.Shapes.Single().Type);
        // A right result still passes: each edge is tried from ten times its own tolerance behind it, or not at all where that
        // leaves no segment
        Shape right = Plate().ThickSolid([], -7.5, new OffsetOptions { IntersectAllFaces = true, RemoveInternalEdges = true }).Value.Shape;
        Assert.Null(OffsetVolumes.CheckFaces(loose, -7.5, JoinKind.Arc, right, [], "The offset"));
    }

    [Fact]
    public void Faces_with_large_tolerances_leave_it_unverified_and_say_so()
    {
        // The faces at 0.1 too: no segment can be tried at 9, and that is a warning, not a silent pass
        Shape loose = new ShapeToleranceFixer().WithTolerance(Plate(), 0.1);
        Diagnostic? unverified = OffsetVolumes.CheckFaces(loose, -9, JoinKind.Arc, Bare(), [], "The offset");
        Assert.NotNull(unverified);
        Assert.False(unverified.IsError);
        Assert.Equal(OffsetDiagnostics.Unverified, unverified.Code);
        Assert.Equal("The offset wasn't checked for a face whose offset was left out: the distance of 9 is too small beside the faces' "
                     + "tolerance of 0.1.", unverified.Message);
    }
}
