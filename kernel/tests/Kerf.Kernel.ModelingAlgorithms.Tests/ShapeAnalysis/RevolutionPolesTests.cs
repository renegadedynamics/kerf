// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Healing.Analysis;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Where the meridian of a surface of revolution meets the axis (decision 79101), against a dense sampling of its distance
/// from the axis, and the singularities <see cref="SurfaceAnalysis"/> gives for them.
/// </summary>
public class RevolutionPolesTests
{
    private static readonly Axis3D Axis = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    private static Frame3D In(double x, double z, double degrees)
    {
        double angle = degrees * Math.PI / 180;
        return new Frame3D(new Point3D(x, 0, z), new Direction3D(0, -1, 0), new Direction3D(Math.Cos(angle), 0, Math.Sin(angle)));
    }

    // Winding from one side of the axis to the other: seven poles, five crossings
    private static readonly Point3D[] Winding = [new(5, 0, 0), new(-6, 0, 2), new(7, 0, 4), new(-5, 0, 6), new(6, 0, 8), new(-9, 0, 10), new(3, 0, 12)];

    private static NCollection_Array1<T> Of<T>(params T[] values)
    {
        var array = new NCollection_Array1<T>(1, values.Length);
        for (int i = 0; i < values.Length; i++)
        {
            array[i + 1] = values[i];
        }
        return array;
    }

    private static Curve3D Make(string name) => name switch
    {
        "circle" => new CircleCurve3D(In(2, 1, 33), 5),
        "circle on the axis" => new CircleCurve3D(In(0, 1, 33), 5),
        "circle clear of it" => new CircleCurve3D(In(7, 1, 33), 5),
        "ellipse" => new EllipseCurve3D(In(-1.5, 2, 71), 6, 2),
        "parabola" => new ParabolaCurve3D(In(1, 9, -90), 2),
        "parabola lying" => new ParabolaCurve3D(In(-3, 9, 0), 2),
        "hyperbola" => new HyperbolaCurve3D(In(1, 15, -80), 3, 4),
        "line" => new LineCurve3D(new Point3D(4, 0, 1), new Direction3D(-1, 0, 3)),
        "bezier" => new BezierCurve3D(Winding),
        "spline" => new BSplineCurve3D(Of(Winding), Of(0.0, 1, 2, 3, 4), Of(4, 1, 1, 1, 4), 3),
        "rational spline" => new BSplineCurve3D(Of(Winding), Of(1, 4, 0.5, 2, 1, 3, 1), Of(0.0, 1, 2, 3, 4), Of(4, 1, 1, 1, 4), 3),
        "periodic spline" => new BSplineCurve3D(Of(Winding), Of(0.0, 1, 2, 3, 4, 5, 6, 7), Of(1, 1, 1, 1, 1, 1, 1, 1), 3, true),
        _ => new OffsetCurve3D(new EllipseCurve3D(In(-1.5, 2, 71), 6, 2), 0.7, new Direction3D(0, 1, 0)),
    };

    [Theory]
    [InlineData("circle", 2)]
    [InlineData("circle on the axis", 2)]
    [InlineData("circle clear of it", 0)]
    [InlineData("ellipse", 2)]
    [InlineData("parabola", 1)]
    [InlineData("parabola lying", 2)]
    [InlineData("hyperbola", 1)]
    [InlineData("line", 1)]
    [InlineData("bezier", 2)]
    [InlineData("spline", null)]
    [InlineData("rational spline", 2)]
    [InlineData("periodic spline", null)]
    [InlineData("offset ellipse", 2)]
    public void Every_meeting_of_the_meridian_and_the_axis_is_found(string name, int? expected)
    {
        Curve3D curve = Make(name);
        double first = Math.Max(curve.FirstParameter, name == "hyperbola" ? -6 : -200), last = Math.Min(curve.LastParameter, name == "hyperbola" ? 6 : 200);

        // each sign change of x over a fine sampling
        var crossings = new List<double>();
        const int n = 200_000;
        double before = curve.Value(first).X;
        for (int i = 1; i <= n; i++)
        {
            double v = first + (last - first) * i / n, x = curve.Value(v).X;
            if (x > 0 != before > 0)
            {
                crossings.Add(v - (last - first) / n / 2);
            }
            before = x;
        }
        if (expected is { } count)
        {
            Assert.Equal(count, crossings.Count);
        }
        else
        {
            Assert.True(crossings.Count >= 3, $"{crossings.Count} crossings");
        }

        List<double> found = RevolutionPoles.Find(new RevolutionSurface(curve, Axis), curve.FirstParameter, curve.LastParameter);
        double[] poles = [.. found.Where(v => Math.Abs(curve.Value(v).X) < 1e-9).Order()];
        Assert.Equal(crossings.Count, poles.Length);
        Assert.All(crossings.Zip(poles), pair => Assert.Equal(pair.First, pair.Second, (last - first) / n));
    }

    // A circle that turns back just short of the axis: where it is nearest, with its distance as the singularity's size
    [Theory]
    [InlineData(3e-8)]
    [InlineData(1e-4)]
    public void A_meridian_that_turns_back_short_of_the_axis_gives_where_it_is_nearest(double gap)
    {
        var surface = new RevolutionSurface(new CircleCurve3D(In(5 + gap, 0, 40), 5), Axis);
        var analysis = new SurfaceAnalysis(surface);
        Assert.Equal(0, analysis.NbSingularities(gap));
        Assert.Equal(1, analysis.NbSingularities(2.0001 * gap));
        Assert.True(analysis.IsDegenerated(new Point3D(0, 0, 0), 2.0001 * gap));
    }

    // A ring's inside is no pole, however large the precision asked for; nor is a point by the pole at it, but for its own
    [Fact]
    public void A_pole_is_one_only_close_to_the_axis()
    {
        Assert.Empty(RevolutionPoles.Find(new RevolutionSurface(new CircleCurve3D(In(5.01, 0, 40), 5), Axis), 0, 2 * Math.PI));

        var analysis = new SurfaceAnalysis(new RevolutionSurface(new CircleCurve3D(In(3, 1, 0), 5), Axis));
        Assert.True(analysis.IsDegenerated(new Point3D(1e-4, 0, 5), 1e-3));
        Assert.False(analysis.IsDegenerated(new Point3D(1e-3, 0, 5), 1e-2));
    }

    // A whole parabola turned passes every point twice, half a turn apart. Far from its pole a point keeps the foot it had
    [Fact]
    public void A_point_far_from_the_pole_keeps_its_foot()
    {
        var surface = new RevolutionSurface(new ParabolaCurve3D(In(0, 0, 90), 300), Axis);
        for (int i = 0; i < 60; i++)
        {
            double u = 0.1 * i, v = -200 - 40 * i;
            Point3D point = surface.Value(u, v);
            Point2D now = new SurfaceAnalysis(surface).ValueOfUV(point, 1e-7);
            using (NativeHealingAtPoles.Scope())
            {
                Assert.Equal(new SurfaceAnalysis(surface).ValueOfUV(point, 1e-7), now);
            }
        }
    }

    [Fact]
    public void A_circle_through_the_axis_has_a_singularity_at_each_meeting()
    {
        var surface = new RevolutionSurface(new CircleCurve3D(In(3, 1, 0), 5), Axis);
        var analysis = new SurfaceAnalysis(surface);
        Assert.Equal(2, analysis.NbSingularities(1e-7));
        Assert.True(analysis.IsDegenerated(new Point3D(0, 0, 5), 1e-7));
        Assert.True(analysis.IsDegenerated(new Point3D(0, 0, -3), 1e-7));
        Assert.False(analysis.IsDegenerated(new Point3D(8, 0, 1), 1e-7));

        // another analyzer given this one has them too
        var copy = new SurfaceAnalysis(null);
        copy.Init(analysis);
        Assert.Equal(2, copy.NbSingularities(1e-7));

        // and OCCT's rule finds none
        using (NativeHealingAtPoles.Scope())
        {
            Assert.Equal(0, new SurfaceAnalysis(surface).NbSingularities(1e-7));
        }
    }
}
