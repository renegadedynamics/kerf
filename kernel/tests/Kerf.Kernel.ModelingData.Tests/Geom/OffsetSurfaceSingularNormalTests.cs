// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The offset surface where its basis has a line of zero speed (decision 57002; decision 8's ruling; decision 2977,
/// occt-issues.md): its normal there is read from higher derivatives (<c>OffsetSurfaceUtils</c> through
/// <c>CSLib.Normal</c>), whose sign didn't follow the side. An offset of an extrusion of an offset hyperbola that meets its
/// vertex's centre of curvature (the vertex's radius of curvature is b²/a = 0.5, the curve offset 0.5 towards it) is a
/// smooth sheet at x = 14.7 on both sides of u = 0, but at 0 &lt; u &lt; 1.2e-5 it was evaluated at 14.3, on the other
/// side of its basis, 0.4 off the surface, with no word; its side is now taken by continuity with its neighbours.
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
        foreach (double u in new[] { -1e-4, -1e-6, -1e-7, -1e-10, 0.0, 1e-10, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4 })
        {
            Assert.Equal(14.7, s.Value(u, 0).X, 1e-6);
        }
    }

    [Fact]
    public void Is_evaluated_on_its_own_sheet_just_past_it()
    {
        // Before decision 57002: 14.3 at u = 1e-7, 0.4 from u = -1e-7
        Point3D near = Surface().Value(1e-7, 0), across = Surface().Value(-1e-7, 0);
        Assert.Equal(14.7, near.X, 1e-6);
        Assert.True(near.DistanceTo(across) < 1e-5, $"The offset at u = 1e-7 is {near.DistanceTo(across)} from u = -1e-7");
    }

    [Fact]
    public void Its_derivatives_turn_with_its_normal()
    {
        // The first derivative across u where the normal is read from higher derivatives points as the points run: its
        // y has the sign of the points' (before, the derivatives were those of the normal CSLib's reference derivative
        // gave, the opposite one on both sides)
        OffsetSurface s = Surface();
        foreach (double u in new[] { -1e-6, 1e-7, 1e-6 })
        {
            double h = 1e-8;
            double fd = (s.Value(u + h, 0).Y - s.Value(u - h, 0).Y) / (2 * h);
            Vector3D d1u = s.Derivative(u, 0, 1, 0);
            Assert.True(d1u.Y * fd > 0, $"at u = {u}: D1U.Y {d1u.Y}, the points' {fd}");
        }
    }
}
