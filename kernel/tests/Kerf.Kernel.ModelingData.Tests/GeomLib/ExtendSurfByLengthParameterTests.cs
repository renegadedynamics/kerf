// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// GeomLib.ExtendSurfByLength keeps the surface where it was at the same parameters, whatever route it takes (decision 81001):
/// a face's pcurves stay in the old parameters, and a surface carried on with them moved leaves its edges up to the extension's
/// length from it. The exact conversion of a surface of revolution moved them (its angle reparametrised), and an offset shell's
/// edges grew to 0.83 to cover that, where the real gap was 3.5e-5; a Boolean with the shell then lost its floor.
/// </summary>
public class ExtendSurfByLengthParameterTests
{
    private static readonly Axis3D Up = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    // The bowl's side, in the XZ plane, turned about Z: the Bezier of the case that lost its floor
    private static BezierCurve3D Side() =>
        new([new Point3D(20, 0, 0), new Point3D(35, 0, 10), new Point3D(30, 0, 40), new Point3D(40, 0, 60)]);

    // An arc through (20, 0), (34, 30) and (40, 60), centre (-93, 71), as a trimmed circle
    private static TrimmedCurve3D Arc()
    {
        var centre = new Point3D(-93, 0, 71);
        double radius = centre.DistanceTo(new Point3D(20, 0, 0));
        var circle = new CircleCurve3D(new Frame3D(centre, new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), radius);
        double a = Math.Atan2(-71, 113), b = Math.Atan2(60 - 71, 40 + 93);
        return new TrimmedCurve3D(circle, a, b);
    }

    private static CoordinateSystem Frame => new(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));

    public static TheoryData<string> Kinds => ["revolved Bezier", "revolved arc", "cylinder", "cone", "sphere", "torus", "extruded Bezier",
                                                "offset revolved Bezier", "revolved line"];

    private static TrimmedSurface Surface(string kind) => kind switch
    {
        "revolved Bezier" => new TrimmedSurface(new RevolutionSurface(Side(), Up), 0.5, 4, 0, 1),
        "revolved arc" => Arc() is var arc ? new TrimmedSurface(new RevolutionSurface(arc, Up), 0.5, 4, arc.FirstParameter, arc.LastParameter) : null!,
        "cylinder" => new TrimmedSurface(new CylindricalSurface(Frame, 5), 0.5, 2, 0, 3),
        "cone" => new TrimmedSurface(new ConicalSurface(Frame, Angle.FromDegrees(20), 5), 0.5, 2, 1, 3),
        "sphere" => new TrimmedSurface(new SphericalSurface(Frame, 5), 0.5, 2, -0.5, 0.5),
        "torus" => new TrimmedSurface(new ToroidalSurface(Frame, 10, 3), 0.5, 2, 0.5, 2),
        "extruded Bezier" => new TrimmedSurface(new ExtrusionSurface(Side(), new Direction3D(0, 1, 0)), 0, 1, 0, 5),
        "offset revolved Bezier" => new TrimmedSurface(new OffsetSurface(new RevolutionSurface(Side(), Up), 0.5), 0.5, 4, 0, 1),
        "revolved line" => new TrimmedSurface(new RevolutionSurface(new TrimmedCurve3D(new LineCurve3D(new Point3D(20, 0, 0), new Direction3D(1, 0, 3)), 0, 20), Up), 0.5, 4, 0, 20),
        _ => throw new ArgumentException(kind),
    };

    // Each kind carried on along u and v, before and after: at a grid of the given surface's parameters the result is where it
    // was (to 1e-7, the approximation's tolerance; the exact routes keep it to rounding), nothing is reported, and the bound carried on moved out
    [Theory]
    [MemberData(nameof(Kinds))]
    public void Each_kind_carried_on_keeps_its_parameters(string kind)
    {
        foreach (bool inU in new[] { true, false })
        {
            foreach (bool after in new[] { true, false })
            {
                TrimmedSurface given = Surface(kind);
                BoundedSurface extended = given;
                using InexactFits.Scope fits = InexactFits.Watch();
                global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfByLength(ref extended, 2.0, 1, inU, after);
                double drift = global::Kerf.Engine.Geometry.Library.GeomLib.ParameterDrift(given, extended);
                Assert.True(drift <= Precision.Confusion(), $"{kind}, {(inU ? "u" : "v")} {(after ? "after" : "before")}: moved {drift:G3} at the same parameters");
                Assert.Equal(0, fits.Recorded.Count);
                given.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
                extended.ParameterBounds(out double e1, out double e2, out double f1, out double f2);
                double moved = (inU, after) switch
                {
                    (true, true) => e2 - u2,
                    (true, false) => u1 - e1,
                    (false, true) => f2 - v2,
                    _ => v1 - f1,
                };
                Assert.True(moved > 0, $"{kind}, {(inU ? "u" : "v")} {(after ? "after" : "before")}: the bound didn't move");
            }
        }
    }

    // The case that lost its floor: the bowl's side, turned and offset, carried on 16.12 before its start along the meridian, as
    // the offset carries its inner wall on. The result is the surface of revolution of the meridian carried on, not a B-spline
    [Fact]
    public void A_turned_Bezier_is_carried_on_along_its_meridian_exactly()
    {
        var given = new TrimmedSurface(new RevolutionSurface(Side(), Up), 0, 2 * Math.PI, 0, 1);
        BoundedSurface extended = given;
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfByLength(ref extended, 16.12, 1, false, false);
        TrimmedSurface trimmed = Assert.IsType<TrimmedSurface>(extended);
        Assert.IsType<RevolutionSurface>(trimmed.BasisSurface);
        Assert.True(global::Kerf.Engine.Geometry.Library.GeomLib.ParameterDrift(given, extended) <= 1e-12);
        extended.ParameterBounds(out _, out _, out double v1, out _);
        // About 16.12 along the meridian's tangent from (20, 0, 0)
        Point3D start = given.Value(0, 0), reached = extended.Value(0, v1);
        Assert.InRange(start.DistanceTo(reached), 16.12 * 0.95, 16.12 * 1.05);
    }

    // The old route, the exact conversion, kept the shape but moved the parameters by far more than the tolerance: the invariant
    // tells the two apart
    [Fact]
    public void The_exact_conversion_of_a_turned_surface_moves_its_parameters()
    {
        var given = new TrimmedSurface(new RevolutionSurface(Side(), Up), 0.5, 4, 0, 1);
        BSplineSurface converted = global::Kerf.Engine.Geometry.Conversion.GeomConvert.SurfaceToBSplineSurface(given);
        Assert.True(global::Kerf.Engine.Geometry.Library.GeomLib.ParameterDrift(given, converted) > 1e-2);
    }
}
