// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A sweep through several sections passes through each, and is measured against them after it is built:
/// <c>construction.sweep-misses-section</c> where one is further than the sweep's tolerance (decision 11801; Kerf.Modeling's
/// SweepThroughSectionsTests has the warning given).
/// </summary>
public class SweepThroughSectionsTests
{
    // A cubic Bézier, whose parameter isn't proportional to its length: the path along which OCCT's placement missed
    private static readonly Point3D[] Poles = [new(0, 0, 0), new(0, 0, 15), new(15, 15, 15), new(15, 15, 0)];

    private static (Point3D Point, Direction3D Tangent) At(double t)
    {
        double s = 1 - t;
        double[] b = [s * s * s, 3 * s * s * t, 3 * s * t * t, t * t * t];
        double[] d = [-3 * s * s, 3 * s * s - 6 * s * t, 6 * s * t - 3 * t * t, 3 * t * t];
        double x = 0, y = 0, z = 0, dx = 0, dy = 0, dz = 0;
        for (int i = 0; i < 4; i++)
        {
            x += b[i] * Poles[i].X; y += b[i] * Poles[i].Y; z += b[i] * Poles[i].Z;
            dx += d[i] * Poles[i].X; dy += d[i] * Poles[i].Y; dz += d[i] * Poles[i].Z;
        }
        return (new Point3D(x, y, z), new Direction3D(dx, dy, dz));
    }

    private static Wire Circle(double t)
    {
        var (point, tangent) = At(t);
        return Wire.FromEdges([Edge.Circle(new Circle3D(new Frame3D(point, tangent), 1)).Value]).Value;
    }

    // A square of side 2 square to the path at t
    private static Wire Square(double t)
    {
        var (point, tangent) = At(t);
        var frame = new Frame3D(point, tangent);
        Vector3D u = frame.XDirection.ToVector(), v = frame.YDirection.ToVector();
        return Wire.Polygon([point + u + v, point - u + v, point - u - v, point + u - v], closed: true).Value;
    }

    private static Wire Spine() => Wire.FromEdges([Edge.FromCurve(new BezierCurve3D(Poles)).Value]).Value;

    private static IReadOnlyList<Shape> Sections() => [Circle(0), Square(0.25), Circle(0.5), Square(0.75), Circle(1)];

    [Fact]
    public void A_sweep_through_sections_along_a_curve_says_nothing_of_them()
    {
        // Before decision 11801 the squares were missed, the warning said so; now the sweep passes through them
        Result<Built<Shape>> swept = Sweeps.Sweep(Sections(), Spine());
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == Sweeps.SweepMissesSection);
    }

    [Fact]
    public void A_single_profile_isnt_measured()
    {
        // A single profile is where the sweep starts, so it isn't measured, even at a tolerance it can't reach
        Result<Built<Shape>> swept = Sweeps.Sweep(Circle(0), Spine(), new SweepOptions { Tolerance = 1e-12 });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == Sweeps.SweepMissesSection);
    }
}
