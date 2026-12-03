// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// A known fault of the offset surface's evaluation, pinned as it is today so the day it is mended this test says so
/// (decision 12701, occt-issues.md). Where an offset's basis has a line of zero speed, its normal is read from higher
/// derivatives (<c>OffsetSurfaceUtils</c> through <c>CSLib.Normal</c>), whose sign doesn't follow the side: an offset of an
/// extrusion of an offset hyperbola that meets its vertex's centre of curvature (the vertex's radius of curvature is
/// b²/a = 0.5, the curve offset 0.5 towards it) is a smooth sheet at x = 14.7 on both sides of u = 0, but at u = 1e-7 it is
/// evaluated at 14.3, on the other side of its basis, 0.4 off the surface. Nothing warns. The box sweep lists the faces
/// short of that point (<c>ValidFaceBoxSweepTests.KnownShort</c>) with why.
/// </summary>
public class OffsetSurfaceSingularNormalTests
{
    // The sweep's "offset extrusion of offset hyperbola, offset negated": x = 12 + 2 cosh t, z = sinh t, offset -0.5 in its
    // plane, extruded along (0, 0.3, 1), the extrusion offset -0.2
    private static OffsetSurface Surface()
    {
        var hyperbola = new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1);
        var section = new OffsetCurve3D(hyperbola, -0.5, new Direction3D(0, 1, 0));
        return new OffsetSurface(new ExtrusionSurface(section, new Direction3D(0, 0.3, 1)), -0.2);
    }

    [Fact]
    public void Is_smooth_on_both_sides_of_the_line_of_zero_speed()
    {
        OffsetSurface s = Surface();
        foreach (double u in new[] { -1e-4, -1e-7, 0.0, 1e-4 })
        {
            Assert.Equal(14.7, s.Value(u, 0).X, 1e-6);
        }
    }

    [Fact]
    public void Is_evaluated_on_the_other_sheet_just_past_it_today()
    {
        // Wrong today: when this fails, the evaluation is mended. Take this pin off, and the two sweep cases off KnownShort
        Point3D near = Surface().Value(1e-7, 0), across = Surface().Value(-1e-7, 0);
        Assert.Equal(14.3, near.X, 1e-6);
        Assert.True(near.DistanceTo(across) > 0.39, $"The offset at u = 1e-7 is {near.DistanceTo(across)} from u = -1e-7");
    }
}
