// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Measurement;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Lane U3's geometry: the tangential deflection's line test (upstream 4dbfdcc448, decision 2962) and the one test of a
/// rational weight, NaN and infinity refused (decision 2963, after 2436).
/// </summary>
public class UpstreamU3Tests
{
    private const double Deflection = 0.01;

    private static TangentialDeflection Polyline(double height, bool is2d)
    {
        double[] knots = [0.0, 0.5, 1.0];
        int[] mults = [2, 1, 2];
        return is2d
            ? new TangentialDeflection(new CurveAdaptor2D(new BSplineCurve2D([new Point2D(0, 0), new Point2D(500, height), new Point2D(1000, 0)], knots, mults, 1)), 0.1, Deflection)
            : new TangentialDeflection(new CurveAdaptor(new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(500, height, 0), new Point3D(1000, 0, 0)], knots, mults, 1)), 0.1, Deflection);
    }

    private static double DistanceToPolyline(TangentialDeflection samples, Point3D point)
    {
        double distance = double.MaxValue;
        for (int i = 2; i <= samples.PointCount; i++)
        {
            Point3D start = samples.Value(i - 1);
            Vector3D segment = new(start, samples.Value(i));
            double squareLength = segment.MagnitudeSquared;
            double t = squareLength == 0.0 ? 0.0 : Math.Clamp(new Vector3D(start, point).Dot(segment) / squareLength, 0.0, 1.0);
            distance = Math.Min(distance, point.DistanceTo(start.Translated(segment * t)));
        }
        return distance;
    }

    /// <summary>
    /// Upstream's <c>ShallowPolylineRespectsLinearDeflection</c>, both copies, with 5x the deflection added: a degree-1
    /// B-spline bent by h at its middle is sampled within the deflection. With 8.0.1's line test (every angle under the
    /// angular deflection) it was one chord, 0.02 and 0.05 from its bend at h 0.02 and 0.05.
    /// </summary>
    [Theory]
    [InlineData(0.0, false)]
    [InlineData(0.005, false)]
    [InlineData(0.01, false)]
    [InlineData(0.02, false)]
    [InlineData(0.05, false)]
    [InlineData(0.0, true)]
    [InlineData(0.005, true)]
    [InlineData(0.01, true)]
    [InlineData(0.02, true)]
    [InlineData(0.05, true)]
    public void A_bent_polyline_is_sampled_within_its_deflection(double height, bool is2d)
    {
        TangentialDeflection samples = Polyline(height, is2d);
        Assert.True(samples.PointCount >= 2);
        Assert.True(samples.Value(1).DistanceTo(new Point3D(0, 0, 0)) <= Precision.Confusion());
        Assert.True(samples.Value(samples.PointCount).DistanceTo(new Point3D(1000, 0, 0)) <= Precision.Confusion());
        Assert.True(DistanceToPolyline(samples, new Point3D(500, height, 0)) <= Deflection + Precision.Confusion());
    }

    /// <summary>
    /// A curve that kept its deflection as one chord is still one chord, its two points the curve's ends: the line test
    /// only turns false where a sample lies farther than the deflection from the chord. A straight polyline, one bent
    /// by the deflection or less, and a straight cubic, 3D and 2D.
    /// </summary>
    [Theory]
    [InlineData(0.0, false)]
    [InlineData(0.005, false)]
    [InlineData(0.01, false)]
    [InlineData(0.0, true)]
    [InlineData(0.005, true)]
    [InlineData(0.01, true)]
    public void A_curve_that_kept_its_deflection_as_one_chord_still_does(double height, bool is2d)
    {
        TangentialDeflection samples = Polyline(height, is2d);
        Assert.Equal(2, samples.PointCount);
        Assert.Equal(0.0, samples.Parameter(1));
        Assert.Equal(1.0, samples.Parameter(2));

        // A straight cubic: its second derivative is zero, so the line test samples it, and it is one chord
        TangentialDeflection cubic = is2d
            ? new TangentialDeflection(new CurveAdaptor2D(new BezierCurve2D([new Point2D(0, 0), new Point2D(100, 0), new Point2D(200, 0), new Point2D(300, 0)])), 0.1, Deflection)
            : new TangentialDeflection(new CurveAdaptor(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(100, 0, 0), new Point3D(200, 0, 0), new Point3D(300, 0, 0)])), 0.1, Deflection);
        Assert.Equal(2, cubic.PointCount);
    }

    public static TheoryData<double> NotWeights => [double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -1.0];

    /// <summary>
    /// A weight that isn't a positive finite number is refused by every public maker and copy of a rational curve or
    /// surface. A NaN was taken for a weight by the Béziers (compared false with the limit, then the weights taken for
    /// equal and dropped: a polynomial curve for the rational one asked), and an infinite weight by all of them.
    /// </summary>
    [Theory]
    [MemberData(nameof(NotWeights))]
    public void A_weight_that_isnt_a_positive_finite_number_is_refused(double weight)
    {
        Point3D[] poles = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0)];
        Point2D[] poles2d = [new(0, 0), new(1, 1), new(2, 0)];
        double[] weights = [1.0, weight, 1.0];
        KernelAssert.Throws<ArgumentException>(() => new BezierCurve3D(poles, weights));
        KernelAssert.Throws<ArgumentException>(() => new BezierCurve2D(poles2d, weights));
        KernelAssert.Throws<ArgumentException>(() => new BSplineCurve3D(poles, [0.0, 1.0], [3, 3], 2, false, weights));
        KernelAssert.Throws<ArgumentException>(() => new BSplineCurve2D(poles2d, [0.0, 1.0], [3, 3], 2, false, weights));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => new BezierCurve3D(poles).WithWeight(1, weight));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => new BezierCurve2D(poles2d).WithWeight(1, weight));

        Point3D[] grid = [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)];
        double[] gridWeights = [1.0, weight, 1.0, 1.0];
        KernelAssert.Throws<ArgumentException>(() => new BezierSurface(new Grid<Point3D>(grid, 2, 2), new Grid<double>(gridWeights, 2, 2)));
        KernelAssert.Throws<ArgumentException>(() => new BSplineSurface(new Grid<Point3D>(grid, 2, 2), [0, 1], [0, 1], [2, 2], [2, 2], 1, 1,
                                                                          weights: new Grid<double>(gridWeights, 2, 2)));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => new BezierSurface(new Grid<Point3D>(grid, 2, 2)).WithWeight(0, 1, weight));

        // The setters behind the copies, which internal callers reach without CopyChecks (review 1: the 2D B-spline's let
        // +infinity through)
        var bspline2d = new BSplineCurve2D(poles2d, [0.0, 1.0], [3, 3], 2, false, [1.0, 2.0, 1.0]);
        EngineAssert.Throws<ConstructionErrorException>(() => bspline2d.SetWeight(2, weight));
        var bspline3d = new BSplineCurve3D(poles, [0.0, 1.0], [3, 3], 2, false, [1.0, 2.0, 1.0]);
        EngineAssert.Throws<ConstructionErrorException>(() => bspline3d.SetWeight(2, weight));
    }

    /// <summary>The weights still allowed: a rational Bézier is rational, and equal weights are dropped as before.</summary>
    [Fact]
    public void Positive_finite_weights_are_kept()
    {
        Point3D[] poles = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0)];
        Assert.True(new BezierCurve3D(poles, [1.0, 2.0, 1.0]).IsRational);
        Assert.True(new BezierCurve3D(poles, [1.0, 1e300, 1.0]).IsRational);
        Assert.False(new BezierCurve3D(poles, [2.0, 2.0, 2.0]).IsRational);
        Assert.True(new BezierCurve2D([new(0, 0), new(1, 1), new(2, 0)], [1.0, 0.5, 1.0]).IsRational);
    }
}
