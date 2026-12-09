// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A sweep through several sections passes through each, and is measured against them after it is built:
/// <c>construction.sweep-misses-section</c> where one is further than the sweep's tolerance (decision 2917; Kerf.Modeling's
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
        // Before decision 2917 the squares were missed, the warning said so; now the sweep passes through them
        Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(Sections(), Spine());
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
    }

    [Fact]
    public void A_single_profile_isnt_measured()
    {
        // A single profile is where the sweep starts, so it isn't measured, even at a tolerance it can't reach
        Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(Circle(0), Spine(), new SweepOptions { Tolerance = 1e-12 });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
    }

    private static Wire Ring(Point3D centre, Vector3D tangent, double radius) =>
        Wire.FromEdges([Edge.Circle(new Circle3D(new Frame3D(centre, new Direction3D(tangent.X, tangent.Y, tangent.Z)), radius)).Value]).Value;

    [Fact]
    public void A_cone_swept_along_a_line_is_the_same_whatever_the_lines_parametrisation()
    {
        // Circles of radius 1, 1.5 and 2 at heights 0, 6 and 12 blend into a cone, 28π, if the sweep blends them by length.
        // Along a straight Bézier whose parameter runs unevenly it was 86.8499 (−1.27%) when the sweep blended by the
        // parameter, and 112.0 when, as in OCCT, the sections were also placed at their length (decision 2917)
        Vector3D up = new(0, 0, 1);
        Shape[] rings = [Ring(new Point3D(0, 0, 0), up, 1), Ring(new Point3D(0, 0, 6), up, 1.5), Ring(new Point3D(0, 0, 12), up, 2)];
        Wire line = Wire.FromEdges([Edge.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 12)).Value]).Value;
        Wire uneven = Wire.FromEdges([Edge.FromCurve(new BezierCurve3D([new(0, 0, 0), new(0, 0, 0.5), new(0, 0, 1.5), new(0, 0, 12)])).Value]).Value;
        double exact = 28 * Math.PI;
        var volumes = new List<double>();
        foreach (Wire path in new[] { line, uneven })
        {
            Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(rings, path);
            Assert.True(swept.IsSuccess, swept.Error?.Message);
            Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
            volumes.Add(swept.Value.Shape.IntegrateVolume().Value);
        }
        Assert.All(volumes, v => Assert.True(Math.Abs(v - exact) <= 1e-6 * exact, $"{v} is not the cone's {exact}"));
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(2.0)]
    public void A_sweep_along_a_curve_reweighted_is_the_same_sweep(double lambda)
    {
        // The Bézier with weights 1, λ, λ², λ³ is the same curve run through at another pace: circles and squares at the
        // same points of space made 130.7170 at λ = 1 and 138.896 at λ = 0.5 and 2 when the sweep blended them by the
        // parameter, 6.3% apart with every section met (decision 2917)
        Shape[] sections = [.. Sections()];
        double reference = Sweeps.Sweep(sections, Spine()).Value.Shape.IntegrateVolume().Value;
        var reweighted = Wire.FromEdges([Edge.FromCurve(new BezierCurve3D(Poles, [1, lambda, lambda * lambda, lambda * lambda * lambda])).Value]).Value;
        Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(sections, reweighted);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
        double volume = swept.Value.Shape.IntegrateVolume().Value;
        Assert.True(Math.Abs(volume - reference) <= 1e-5 * reference, $"{volume} against {reference} at weight {lambda}");
    }

    [Theory]
    [InlineData(true, 0.5)]
    [InlineData(true, 2.0)]
    [InlineData(false, 0.5)]
    [InlineData(false, 2.0)]
    public void A_guided_sweep_along_a_curve_reweighted_is_the_same_sweep(bool curvilinear, double lambda)
    {
        // Guided by the same Bézier moved by (4, −4, 0): 130.717 at λ = 1 and 138.896 at λ = 0.5 and 2 when a guide's sweep
        // kept running by the parameter, with nothing said (decision 2917's third round)
        Point3D[] guidePoles = [.. Poles.Select(p => p + new Vector3D(4, -4, 0))];
        var guided = new SweepOptions
        {
            Frame = SweepFrame.Auxiliary,
            AuxiliaryPath = Wire.FromEdges([Edge.FromCurve(new BezierCurve3D(guidePoles)).Value]).Value,
            MatchAuxiliaryPathByLength = curvilinear,
        };
        Shape[] sections = [.. Sections()];
        Result<ShapeWithHistory<Shape>> reference = Sweeps.Sweep(sections, Spine(), guided);
        Assert.True(reference.IsSuccess, reference.Error?.Message);
        var reweighted = Wire.FromEdges([Edge.FromCurve(new BezierCurve3D(Poles, [1, lambda, lambda * lambda, lambda * lambda * lambda])).Value]).Value;
        Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(sections, reweighted, guided);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
        double volume = swept.Value.Shape.IntegrateVolume().Value, expected = reference.Value.Shape.IntegrateVolume().Value;
        Assert.True(Math.Abs(volume - expected) <= 1e-5 * expected, $"{volume} against {expected} at weight {lambda}");
    }
}
