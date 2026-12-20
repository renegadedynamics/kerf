// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 97001: the tolerance Approx_SameParameter states is never under the true distance between the 3D curve and
/// the curve on the surface at the same parameter, measured independently here (every knot of both curves, 4,000
/// points a span, and 200,000 even points); and SameParameterDeviation finds that distance where even sampling misses it.
/// </summary>
public class SameParameterHonestTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    private static PlaneSurface XY() => new(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));

    // The independent measure: the largest |C(t) - S(c(t))| over every knot of both curves, 4,000 points on each span
    // between them and 200,000 even points
    private static double Dense(Curve3D curve, Curve2D onSurface, Surface surface, double first, double last,
                                IEnumerable<double> knots)
    {
        var ts = new List<double> { first, last };
        ts.AddRange(knots.Where(k => k > first && k < last));
        ts.Sort();
        var all = new List<double>();
        for (int s = 0; s + 1 < ts.Count; s++)
        {
            for (int i = 0; i <= 4000; i++)
            {
                all.Add(ts[s] + (ts[s + 1] - ts[s]) * i / 4000);
            }
        }
        for (int i = 0; i <= 200_000; i++)
        {
            all.Add(first + (last - first) * i / 200_000);
        }
        double worst = 0;
        foreach (double t in all)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, onSurface.FirstParameter, onSurface.LastParameter));
            worst = Math.Max(worst, curve.Value(t).DistanceTo(surface.Value(uv.X, uv.Y)));
        }
        return worst;
    }

    private static IEnumerable<double> Knots(object curve) => curve switch
    {
        BSplineCurve3D c => c.Knots,
        BSplineCurve2D c => c.Knots,
        _ => [],
    };

    // A straight 3D curve whose parameter runs at one speed to the kink and three times as fast after it (a degree 2
    // B-spline with a double knot there: C0 in parameter, G1 in space), against a line on the plane at one speed: the
    // change of parameter between them has a kink between OCCT's 22 even samples
    private static BSplineCurve3D Kinked(double kink)
    {
        double after = 3.0 * (2.0 - kink);
        return new BSplineCurve3D(A(new Point3D(0, 0, 0), new Point3D(kink / 2, 0, 0), new Point3D(kink, 0, 0),
                                    new Point3D(kink + after / 2, 0, 0), new Point3D(kink + after, 0, 0)),
                                  A(0.0, kink, 2.0), A(3, 2, 3), 2);
    }

    [Theory]
    [InlineData(0.97)]
    [InlineData(1.0)]
    [InlineData(1.33)]
    [InlineData(0.013)]
    [InlineData(1.9871)]
    public void A_kink_in_the_change_of_parameter_is_followed_and_stated(double kink)
    {
        BSplineCurve3D curve = Kinked(kink);
        double length = curve.Value(2.0).X;
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(length, 0)), A(0.0, 2.0), A(2, 2), 1);
        PlaneSurface plane = XY();
        var sameParameter = new SameParameter(curve, onPlane, plane, 1e-7);
        Curve2D result = sameParameter.Curve2d() ?? onPlane;
        double dense = Dense(curve, result, plane, 0, 2, Knots(curve).Concat(Knots(result)));
        output.WriteLine($"kink {kink}: stated {sameParameter.TolReached():G6} dense {dense:G6} same {sameParameter.IsSameParameter} done {sameParameter.IsDone}");
        Assert.True(sameParameter.TolReached() >= dense,
                    $"kink at {kink}: stated {sameParameter.TolReached():G6}, the curve on the plane {dense:G6} from the curve");
        // and it follows the kink: fitted by pieces cut there (on the base, one fit 2e-4 to 8e-4 off, stated 1e-7)
        Assert.True(dense < 1e-12, $"kink at {kink}: the curve on the plane {dense:G6} from the curve");
        // and the measure finds what the dense one finds
        double measured = SameParameterDeviation.Of(new CurveAdaptor(curve), new CurveAdaptor2D(result, 0, 2),
                                                    new SurfaceAdaptor(plane), 0, 2);
        Assert.True(measured >= dense * (1 - 1e-6) - 1e-14 && measured <= dense * (1 + 1e-6) + 1e-14, $"kink at {kink}: measured {measured:G9}, dense {dense:G9}");
    }

    // A narrow bump in the curve on the surface between even samples: a pcurve with a tooth 1e-3 wide that OCCT's 45
    // even points and 22 samples step over
    [Fact]
    public void A_tooth_between_even_samples_is_found()
    {
        PlaneSurface plane = XY();
        var curve = new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0));
        // a degree 1 pcurve along x with a tooth of height 0.01 at x = 1.0337, 1e-3 wide
        double c = 1.0337, w = 5e-4;
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(c - w, 0), new Point2D(c, 0.01), new Point2D(c + w, 0), new Point2D(2, 0)),
                                         A(0.0, c - w, c, c + w, 2.0), A(2, 1, 1, 1, 2), 1);
        double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, 0, 2), new CurveAdaptor2D(onPlane, 0, 2), new SurfaceAdaptor(plane), 0, 2, out double at);
        Assert.Equal(0.01, measured, 1e-12);
        Assert.Equal(c, at, 1e-9);
        var sameParameter = new SameParameter(new CurveAdaptor(curve, 0, 2), new CurveAdaptor2D(onPlane, 0, 2), new SurfaceAdaptor(plane), 1e-7);
        Curve2D result = sameParameter.Curve2d() ?? onPlane;
        double dense = Dense(curve, result, plane, 0, 2, Knots(result).Concat(Knots(onPlane)));
        output.WriteLine($"tooth: stated {sameParameter.TolReached():G6} dense {dense:G6}");
        Assert.True(sameParameter.TolReached() >= dense, $"stated {sameParameter.TolReached():G6}, the curve on the plane {dense:G6} from the curve");
    }

    // The near misses: curves that run together are stated as OCCT states them, not raised
    [Fact]
    public void Curves_that_run_together_keep_OCCTs_figure()
    {
        CylindricalSurface cylinder = new(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 3.0);
        CircleCurve3D circle = new(new Frame3D(new Point3D(0, 0, 1.5), new Direction3D(0, 0, 1)), 3.0);
        var sameParameter = new SameParameter(new CurveAdaptor(new TrimmedCurve3D(circle, 0.5, 2.5)),
                                              new CurveAdaptor2D(new LineCurve2D(new Point2D(0, 1.5), new Direction2D(1, 0)), 0.5, 2.5),
                                              new SurfaceAdaptor(cylinder), 1e-7);
        Assert.True(sameParameter.IsSameParameter);
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), sameParameter.TolReached());
    }

    // The surface's knot lines: a pcurve crossing a B-spline surface's C0 knot line between samples, where the 3D curve
    // is the surface's own iso curve except for a step in the 3D curve's offset there
    [Fact]
    public void A_kink_at_a_surface_knot_line_is_found()
    {
        // a ruled B-spline surface z = 0 folded along u = 0.4371 (degree 1 in u, C0 there): z = 0.3 |u - 0.4371|
        double k = 0.4371;
        var poles = new NCollection_Array2<Point3D>(1, 3, 1, 2);
        double[] us = [0, k, 1];
        for (int i = 1; i <= 3; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(us[i - 1], j - 1, 0.3 * Math.Abs(us[i - 1] - k));
            }
        }
        var surface = new BSplineSurface(poles, A(0.0, k, 1), A(0.0, 1), A(2, 1, 2), A(2, 2), 1, 1);
        // the 3D curve: the straight line from the surface's corner to its other, which leaves the fold: the distance at
        // one parameter peaks at the fold, a kink
        var curve = new LineCurve3D(new Point3D(0, 0.5, 0.3 * k), new Direction3D(1, 0, 0.3 * (1 - 2 * k) / 1));
        double last = new Point3D(0, 0.5, 0.3 * k).DistanceTo(new Point3D(1, 0.5, 0.3 * (1 - k)));
        // the pcurve at the curve's parameter: u = t / last
        var scaled = new BSplineCurve2D(A(new Point2D(0, 0.5), new Point2D(1, 0.5)), A(0.0, last), A(2, 2), 1);
        double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, 0, last), new CurveAdaptor2D(scaled, 0, last), new SurfaceAdaptor(surface), 0, last, out double at);
        double dense = Dense(curve, scaled, surface, 0, last, [k * last]);
        Assert.True(measured >= dense * (1 - 1e-9), $"measured {measured:G9}, dense {dense:G9}");
        Assert.Equal(k * last, at, 1e-9);
    }

    // More kinks than a fit by pieces cuts at (64): the 3D curve a straight polyline whose 80 spans alternate speeds 1 and
    // 2.5, against a line on the plane at one speed. The fit can't follow them; what it states must cover it
    [Fact]
    public void Past_the_pieces_a_fit_states_its_distance()
    {
        const int spans = 80;
        var poles = new Point3D[spans + 1];
        var knots = new double[spans + 1];
        var mults = new int[spans + 1];
        double x = 0;
        for (int i = 0; i <= spans; i++)
        {
            knots[i] = 2.0 * i / spans;
            mults[i] = i == 0 || i == spans ? 2 : 1;
            poles[i] = new Point3D(x, 0, 0);
            x += (i % 2 == 0 ? 1.0 : 2.5) * 2.0 / spans;
        }
        var curve = new BSplineCurve3D(poles, knots, mults, 1);
        double length = poles[spans].X;
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(length, 0)), A(0.0, 2.0), A(2, 2), 1);
        PlaneSurface plane = XY();
        var sameParameter = new SameParameter(curve, onPlane, plane, 1e-7);
        Curve2D result = sameParameter.Curve2d() ?? onPlane;
        double dense = Dense(curve, result, plane, 0, 2, Knots(curve).Concat(Knots(result)));
        output.WriteLine($"80 kinks: stated {sameParameter.TolReached():G6} dense {dense:G6} done {sameParameter.IsDone}");
        Assert.True(sameParameter.TolReached() >= dense, $"stated {sameParameter.TolReached():G6}, the curve on the plane {dense:G6} from the curve");
    }

    // The same kink scaled (1e-3, 1e3), far from the origin (1e5), with rational weights 1e-3 to 1e3 on the 3D curve (a
    // line still, its speed no longer constant) and at tolerances 1e-6 and 1e-4: followed, or stated
    [Theory]
    [InlineData(1e-3, 0.0, 1.0, 1e-7)]
    [InlineData(1e3, 0.0, 1.0, 1e-7)]
    [InlineData(1.0, 1e5, 1.0, 1e-7)]
    [InlineData(1.0, 0.0, 1e-3, 1e-6)]
    [InlineData(1.0, 0.0, 1e3, 1e-4)]
    public void A_kink_scaled_shifted_and_weighted_is_followed_or_stated(double scale, double shift, double weight, double tolerance)
    {
        const double kink = 0.97;
        double after = 3.0 * (2.0 - kink), length = kink + after;
        Point3D At(double x) => new(shift + scale * x, shift, shift);
        var curve = new BSplineCurve3D(A(At(0), At(kink / 2), At(kink), At(kink + after / 2), At(length)), A(1.0, weight, 1.0, 1.0 / weight, 1.0),
                                       A(0.0, kink, 2.0), A(3, 2, 3), 2);
        var onPlane = new BSplineCurve2D(A(new Point2D(shift + 0, shift), new Point2D(shift + scale * length, shift)), A(0.0, 2.0), A(2, 2), 1);
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, shift), new Direction3D(0, 0, 1)));
        var sameParameter = new SameParameter(curve, onPlane, plane, tolerance);
        Curve2D result = sameParameter.Curve2d() ?? onPlane;
        double dense = Dense(curve, result, plane, 0, 2, Knots(curve).Concat(Knots(result)));
        output.WriteLine($"scale {scale} shift {shift} weight {weight} tol {tolerance}: stated {sameParameter.TolReached():G6} dense {dense:G6}");
        Assert.True(sameParameter.TolReached() >= dense, $"stated {sameParameter.TolReached():G6}, the curve on the plane {dense:G6} from the curve");
    }
}
