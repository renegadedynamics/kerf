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
    // Lane HMV (decision 99801): a smooth top just before a kink of the distance, the distance falling into the kink and
    // rising out of it to a lower top after: the kink's own sample (or the pair either side of a knot line) is no peak of
    // the samples, so the refinement passed the first top by (on the base, the lower one after, 0.999944, was stated
    // for the top 1). The distance is z(t) over the plane z = 0, quadratic either side of the kink at k: 1 - 4 (t - t0)²,
    // t0 = k - 0.008, before; from there up 0.02 a unit and back down 0.5 a unit² after (its top 0.999944). Mirrored, the
    // same past the kink, the top after it
    private const double KinkAt = 0.525;

    private static double Top(double t) => 1 - 4 * (t - (KinkAt - 0.008)) * (t - (KinkAt - 0.008));

    private static double Folded(double t, bool mirrored)
    {
        if (mirrored)
        {
            t = 1 - t;
        }
        double x = t - KinkAt;
        return x <= 0 ? Top(t) : Top(KinkAt) + 0.02 * x - 0.5 * x * x;
    }

    // The heights of the poles of the two quadratic pieces of Folded, its kink at k (k = KinkAt, or mirrored 1 - KinkAt):
    // each piece's ends and the point its end tangent gives at its middle
    private static double[] FoldedPoles(bool mirrored, out double k)
    {
        k = mirrored ? 1 - KinkAt : KinkAt;
        // each piece's slope at its start: the top's at 0 and the rise's at the kink, or mirrored the rise's at 1 (negated)
        // and the top's at the kink (negated)
        double t0 = KinkAt - 0.008;
        double startFirst = mirrored ? (1 - KinkAt) - 0.02 : 8 * t0;
        double startSecond = mirrored ? 8 * (KinkAt - t0) : 0.02;
        return [Folded(0, mirrored), Folded(0, mirrored) + startFirst * k / 2, Folded(k, mirrored),
                Folded(k, mirrored) + startSecond * (1 - k) / 2, Folded(1, mirrored)];
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_top_beside_a_kink_of_the_curve_is_found(bool mirrored)
    {
        double[] z = FoldedPoles(mirrored, out double k);
        // the 3D curve: x = t, z = Folded(t), C0 at k (a double knot of a quadratic)
        double[] xs = [0, k / 2, k, (k + 1) / 2, 1];
        var curve = new BSplineCurve3D(A(new Point3D(xs[0], 0, z[0]), new Point3D(xs[1], 0, z[1]), new Point3D(xs[2], 0, z[2]),
                                         new Point3D(xs[3], 0, z[3]), new Point3D(xs[4], 0, z[4])),
                                       A(0.0, k, 1.0), A(3, 2, 3), 2);
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(1, 0)), A(0.0, 1.0), A(2, 2), 1);
        PlaneSurface plane = XY();
        double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(onPlane, 0, 1), new SurfaceAdaptor(plane), 0, 1, out double at);
        double dense = Dense(curve, onPlane, plane, 0, 1, [k]);
        output.WriteLine($"mirrored {mirrored}: measured {measured:R} at {at:R}, dense {dense:R}");
        Assert.Equal(1.0, dense, 1e-9);
        Assert.True(measured >= dense * (1 - 1e-12), $"measured {measured:R}, dense {dense:R}");
        Assert.Equal(mirrored ? 1 - (KinkAt - 0.008) : KinkAt - 0.008, at, 1e-6);
    }

    // The same distance across a knot line where the surface isn't C1: a quadratic B-spline surface z = Folded(u), its
    // double knot at k, under a straight 3D curve at the same parameter along it. The pcurve crosses the line between two
    // samples, sampled as a pair either side of it; neither was a peak when the second read higher by rounding
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_top_beside_a_kink_line_of_the_surface_is_found(bool mirrored)
    {
        double[] z = FoldedPoles(mirrored, out double k);
        double[] xs = [0, k / 2, k, (k + 1) / 2, 1];
        var poles = new NCollection_Array2<Point3D>(1, 5, 1, 2);
        for (int i = 1; i <= 5; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(xs[i - 1], j - 1, z[i - 1]);
            }
        }
        var surface = new BSplineSurface(poles, A(0.0, k, 1.0), A(0.0, 1.0), A(3, 2, 3), A(2, 2), 2, 1);
        var curve = new LineCurve3D(new Point3D(0, 0.5, 0), new Direction3D(1, 0, 0));
        var onSurface = new BSplineCurve2D(A(new Point2D(0, 0.5), new Point2D(1, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(onSurface, 0, 1), new SurfaceAdaptor(surface), 0, 1, out double at);
        double dense = Dense(curve, onSurface, surface, 0, 1, [k]);
        output.WriteLine($"mirrored {mirrored}: measured {measured:R} at {at:R}, dense {dense:R}");
        Assert.Equal(1.0, dense, 1e-9);
        Assert.True(measured >= dense * (1 - 1e-12), $"measured {measured:R}, dense {dense:R}");
        Assert.Equal(mirrored ? 1 - (KinkAt - 0.008) : KinkAt - 0.008, at, 1e-6);
    }

    // The measure of a surface of heights along u (straight in v) under a straight line along it, x = t = u - start, and
    // the same distance at the points given
    private static double OfHeights(BSplineSurface surface, double start, double length, double scale, out double at, out SameParameter stated)
    {
        var line = new BSplineCurve3D(A(new Point3D(0, 0.5 * scale, 0), new Point3D(length * scale, 0.5 * scale, 0)), A(0.0, length), A(2, 2), 1);
        var onSurface = new BSplineCurve2D(A(new Point2D(start, 0.5), new Point2D(start + length, 0.5)), A(0.0, length), A(2, 2), 1);
        stated = new SameParameter(line, onSurface, surface, 1e-7);
        return SameParameterDeviation.Of(new CurveAdaptor(line, 0, length), new CurveAdaptor2D(onSurface, 0, length), new SurfaceAdaptor(surface), 0, length, out at);
    }

    private static BSplineSurface Heights(double[] x, double[] z, double[] knots, int[] multiplicities, int degree, double scale = 1, bool periodic = false)
    {
        var poles = new NCollection_Array2<Point3D>(1, z.Length, 1, 2);
        for (int i = 1; i <= z.Length; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(scale * x[i - 1], scale * (j - 1), scale * z[i - 1]);
            }
        }
        return new BSplineSurface(poles, A(knots), A(0.0, 1.0), A(multiplicities), A(2, 2), degree, 1, periodic, false);
    }

    // Lane HMV, round 2 (decision 99801): a tooth 0.01 high between three knot lines where the surface is only C0, the lines
    // closer together than a thousandth of a sample step (1/32 here): the sample a hair past the first line lay past the
    // other two, whose own samples were dropped, and SameParameter stated 1e-7, done
    [Theory]
    [InlineData(1e-3, 1.4e-5)]
    [InlineData(1e-3, 1e-6)]
    [InlineData(1e-3, 1e-8)]
    [InlineData(1.0, 1.4e-5)]
    [InlineData(1.0, 1e-6)]
    [InlineData(1.0, 1e-8)]
    [InlineData(1e3, 1.4e-5)]
    [InlineData(1e3, 1e-6)]
    [InlineData(1e3, 1e-8)]
    public void A_tooth_between_kink_lines_closer_than_a_hair_is_found(double scale, double width)
    {
        double a = 0.337;
        double[] u = [0, a, a + width, a + 2 * width, 1];
        BSplineSurface surface = Heights(u, [0, 0, 0.01, 0, 0], u, [2, 1, 1, 1, 2], 1, scale);
        double tip = new Point3D(scale * u[2], 0.5 * scale, 0).DistanceTo(surface.Value(u[2], 0.5));
        double measured = OfHeights(surface, 0, 1, scale, out double at, out SameParameter stated);
        output.WriteLine($"scale {scale} width {width}: tip {tip:R}, measured {measured:R} at {at:R}, stated {stated.TolReached():R}");
        Assert.Equal(0.01 * scale, tip, 1e-9 * scale);
        Assert.True(measured >= tip * (1 - 1e-6), $"measured {measured:R}, tip {tip:R}");
        Assert.True(stated.TolReached() >= tip, $"stated {stated.TolReached():R}, tip {tip:R}");
        Assert.True(stated.TolReached() <= 1.06 * tip, $"stated {stated.TolReached():R}, tip {tip:R}");
    }

    // Round 2: two kink lines at 0.565 and 0.585, inside one sample step (0.5625 to 0.59375), the distance falling off the
    // first and rising to its top, 0.02215, between them: the samples a hair either side of the lines saw only the fall,
    // and the refinement of the first line's own peak stopped at its hair (0.01890, a lower top, was found). A random surface
    // of the review
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1.0)]
    [InlineData(1e3)]
    public void A_top_between_two_kink_lines_in_one_sample_step_is_found(double scale)
    {
        double[] knots = [0, 0.5649724993924482, 0.585334121061179, 0.6850677030603717, 0.7934187254698103, 1];
        int[] multiplicities = [4, 3, 3, 2, 1, 4];
        double[] flat = [.. knots.Zip(multiplicities).SelectMany(k => Enumerable.Repeat(k.First, k.Second))];
        double[] z = [0, 0.2650132823106895, 0, 0.3094714588064102, 0.2753861058854433, 0.7900146268261665, 0, 0, 0, 0.5024437110416795, 0, 0, 0];
        double[] x = [.. Enumerable.Range(0, z.Length).Select(i => (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3)];
        BSplineSurface surface = Heights(x, [.. z.Select(h => 0.05 * h)], knots, multiplicities, 3, scale);
        double measured = OfHeights(surface, 0, 1, scale, out double at, out SameParameter stated);
        double dense = Enumerable.Range(0, 20_001).Select(i => knots[1] + (knots[2] - knots[1]) * i / 20_000)
                                 .Max(t => new Point3D(scale * t, 0.5 * scale, 0).DistanceTo(surface.Value(t, 0.5)));
        output.WriteLine($"scale {scale}: dense {dense:R}, measured {measured:R} at {at:R}, stated {stated.TolReached():R}");
        Assert.Equal(0.022148 * scale, dense, 1e-6 * scale);
        Assert.True(measured >= dense * (1 - 1e-9), $"measured {measured:R}, dense {dense:R}");
        Assert.True(stated.TolReached() >= dense, $"stated {stated.TolReached():R}, dense {dense:R}");
        Assert.Equal(0.57636, at, 1e-5);
    }

    // Round 2: a cubic surface smooth (C1) at its only line inside, 0.98275, whose last span lies wholly inside one sample
    // step (0.96875 to 1): nothing in it was sampled but its ends, and its top, 0.36679, was stepped over (0.15067, a
    // lower one, was found). Mirrored, the span is the first
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_top_in_a_smooth_span_narrower_than_a_sample_step_is_found(bool mirrored)
    {
        double k = 0.98275;
        double[] x = [0, k / 3, 2 * k / 3, (2 * k + 1) / 3, (k + 2) / 3, 1];
        double[] z = [0.1, -0.2, 0.3, 0.1, 0.7, 0.1];
        if (mirrored)
        {
            k = 1 - k;
            x = [.. x.Reverse().Select(v => 1 - v)];
            z = [.. z.Reverse()];
        }
        double measured = OfHeights(Heights(x, z, [0, k, 1], [4, 2, 4], 3), 0, 1, 1, out double at, out SameParameter stated);
        output.WriteLine($"mirrored {mirrored}: measured {measured:R} at {at:R}, stated {stated.TolReached():R}");
        Assert.Equal(0.3667946285, measured, 1e-9);
        Assert.Equal(mirrored ? 1 - 0.994244 : 0.994244, at, 1e-5);
        Assert.True(stated.TolReached() >= 0.3667946285);
    }

    // Round 2: a surface periodic in u, its poles' heights a tooth 0.01 high, on the seam itself or on a line the curve
    // meets only past the seam: the lines were looked for in the surface's own range, so a curve running over the seam
    // crossed none beyond it (nor the seam), and the tooth was stepped over
    [Theory]
    [InlineData(0.0, 0.5137)]
    [InlineData(0.0, -0.4863)]
    [InlineData(0.0, 2.5137)]
    [InlineData(0.3371, 0.5)]
    [InlineData(0.3371, -0.5)]
    [InlineData(0.3371, 2.5)]
    public void A_tooth_on_or_past_a_periodic_surfaces_seam_is_found(double tooth, double start)
    {
        const double w = 1e-4;
        double[] knots = tooth == 0 ? [0, w, 0.5, 1 - w, 1] : [0, tooth - w, tooth, tooth + w, 1];
        double[] z = tooth == 0 ? [0.01, 0, 0, 0] : [0, 0, 0.01, 0];
        BSplineSurface surface = Heights([0, 0, 0, 0], z, knots, [1, 1, 1, 1, 1], 1, 1, periodic: true);
        Assert.Equal(0.01, surface.Value(tooth, 0.5).Z, 1e-15);
        // a short 3D curve: the distance is the height, but for up to 1e-6 along x
        var line = new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1e-6, 0.5, 0)), A(0.0, 1.0), A(2, 2), 1);
        var onSurface = new BSplineCurve2D(A(new Point2D(start, 0.5), new Point2D(start + 1, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        double measured = SameParameterDeviation.Of(new CurveAdaptor(line, 0, 1), new CurveAdaptor2D(onSurface, 0, 1), new SurfaceAdaptor(surface), 0, 1, out double at);
        double turns = Math.Ceiling(start - tooth);
        output.WriteLine($"tooth {tooth} start {start}: measured {measured:R} at {at:R}");
        Assert.Equal(0.01, measured, 1e-9);
        Assert.Equal(tooth + turns - start, at, 1e-9);
    }

    // Round 2: 31 lines met exactly within one sample step (1/32 to 2/32, a line every 1/1024), the tooth on the last: the
    // search for the step's crossings must not run out of passes before it (a line met exactly may take two, to it and off
    // it). Not a failure seen before, a guard
    [Fact]
    public void A_tooth_on_the_last_of_many_lines_met_exactly_in_one_step_is_found()
    {
        double[] u = [0, .. Enumerable.Range(33, 31).Select(i => i / 1024.0), 1];
        double[] z = new double[u.Length];
        z[^2] = 0.01;
        int[] multiplicities = [2, .. Enumerable.Repeat(1, 31), 2];
        double measured = OfHeights(Heights(u, z, u, multiplicities, 1), 0, 1, 1, out double at, out SameParameter stated);
        output.WriteLine($"measured {measured:R} at {at:R}, stated {stated.TolReached():R}");
        Assert.Equal(0.01, measured, 1e-12);
        Assert.Equal(63 / 1024.0, at, 1e-9);
        Assert.True(stated.TolReached() >= 0.01);
    }

    // Lane HMV, round 3 (decision 99801): the review's random cases. Heights z over [0, 1] on a 3D curve (kind 0), a curve
    // on the plane (1) or a surface (2) of degree p, its inner knots C0 or C1, against a straight line at the same
    // parameter. A surface has two lines, the second 0.5 to 4.5 sample steps (of 1/32) after the first; a curve 2 to 8
    // even spans. The generator is the review's, seed for seed
    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface, double[] Knots) Random(int kind, int p, bool c0, int seed)
    {
        var random = new Random(seed * 31 + kind * 7 + p);
        int spans = kind == 2 ? 3 : random.Next(2, 9);
        double k = 0.1 + 0.6 * random.NextDouble(), width = (0.5 + 4 * random.NextDouble()) / 32;
        double[] knots = kind == 2 ? [0, k, k + width, 1] : [.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? p + 1 : c0 ? p : p - 1)];
        int count = multiplicities.Sum() - p - 1;
        double[] z = [.. Enumerable.Range(0, count).Select(_ => 2 * random.NextDouble() - 1)];
        double[] flat = [.. knots.Zip(multiplicities).SelectMany(q => Enumerable.Repeat(q.First, q.Second))];
        double[] x = [.. Enumerable.Range(0, count).Select(i => Enumerable.Range(1, p).Sum(j => flat[i + j]) / p)];
        Curve3D curve = new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1, 0.5, 0)), A(0.0, 1.0), A(2, 2), 1);
        Curve2D onSurface = new BSplineCurve2D(A(new Point2D(0, 0.5), new Point2D(1, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        Surface surface = new PlaneSurface(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        if (kind == 0)
        {
            curve = new BSplineCurve3D(A([.. z.Select((h, i) => new Point3D(x[i], 0.5, h))]), A(knots), A(multiplicities), p);
        }
        else if (kind == 1)
        {
            onSurface = new BSplineCurve2D(A([.. z.Select((h, i) => new Point2D(x[i], 0.5 + h))]), A(knots), A(multiplicities), p);
        }
        else
        {
            surface = Heights(x, z, knots, multiplicities, p);
        }
        return (new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(onSurface, 0, 1), new SurfaceAdaptor(surface), knots);
    }

    // The independent measure of such a case: 4,000 points on every span and every peak of them refined
    private static double DenseOf((CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface, double[] Knots) of)
    {
        double D(double t)
        {
            Point2D uv = of.OnSurface.Value(t);
            return of.Curve.Value(t).DistanceTo(of.Surface.Value(uv.X, uv.Y));
        }
        double top = 0;
        for (int s = 0; s + 1 < of.Knots.Length; s++)
        {
            const int n = 4000;
            double a = of.Knots[s], w = of.Knots[s + 1] - a;
            double[] d = [.. Enumerable.Range(0, n + 1).Select(i => D(a + w * i / n))];
            top = Math.Max(top, d.Max());
            for (int i = 0; i <= n; i++)
            {
                if ((i > 0 && d[i - 1] > d[i]) || (i < n && d[i + 1] > d[i]))
                {
                    continue;
                }
                double low = a + w * Math.Max(i - 1, 0) / n, high = a + w * Math.Min(i + 1, n) / n;
                for (int step = 0; step < 48; step++)
                {
                    double left = high - 0.6180339887498949 * (high - low), right = low + 0.6180339887498949 * (high - low);
                    double atLeft = D(left), atRight = D(right);
                    top = Math.Max(top, Math.Max(atLeft, atRight));
                    if (atLeft > atRight)
                    {
                        high = right;
                    }
                    else
                    {
                        low = left;
                    }
                }
            }
        }
        return top;
    }

    // Round 3: a span of the surface between two lines 1.1 to 4 sample steps apart. Round 2 sampled the two steps the lines
    // cut by their pieces' own widths and the steps between them not at all, and the new samples beside the lines took the
    // place of the wide bracket the measure had refined across before: seed 17042 of degree 9 read 0.4045 where the measure
    // before the decision read 0.5480 (and SameParameter stated 5% over the lower). Seeds 5946 and 7145 were short in the
    // same gap, by 8.4% and 33%, the same before the decision. Now found, and never under the measure before
    [Theory]
    [InlineData(9, true, 17042)]
    [InlineData(7, true, 13224)]
    [InlineData(6, true, 11571)]
    [InlineData(9, true, 5258)]
    [InlineData(9, false, 9446)]
    [InlineData(6, false, 12030)]
    [InlineData(3, true, 5946)]
    [InlineData(5, true, 7145)]
    public void A_top_in_a_span_of_the_surface_a_few_sample_steps_wide_is_found(int degree, bool c0, int seed)
    {
        var of = Random(2, degree, c0, seed);
        double dense = DenseOf(of);
        double before = SameParameterBaseMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1, out double at);
        var stated = new SameParameter(of.Curve, of.OnSurface, of.Surface, 1e-7);
        output.WriteLine($"degree {degree} C0 {c0} seed {seed}: lines at steps {of.Knots[1] * 32:F3}, {of.Knots[2] * 32:F3}; dense {dense:R}, measured {measured:R} at {at:R}, before {before:R}, stated {stated.TolReached():R}");
        Assert.True(measured >= before, $"measured {measured:R}, the measure before the decision {before:R}");
        Assert.True(measured >= dense * (1 - 1e-9), $"measured {measured:R}, dense {dense:R}");
        Assert.True(stated.TolReached() >= dense, $"stated {stated.TolReached():R}, dense {dense:R}");
    }

    // Round 3: a top just past the hair beside a C0 knot of a curve. Round 2's samples a hair either side of the knot
    // narrowed the bracket the knot's own peak had been refined in, and these read under the measure before the decision
    // (by 7.7e-5, 0.15% and 6.7e-4). The base pass keeps that bracket
    [Theory]
    [InlineData(0, 5, 18568)]
    [InlineData(0, 9, 876)]
    [InlineData(1, 7, 16004)]
    public void A_top_past_the_hair_of_a_curves_kink_is_not_lost(int kind, int degree, int seed)
    {
        var of = Random(kind, degree, true, seed);
        double dense = DenseOf(of);
        double before = SameParameterBaseMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1, out double at);
        output.WriteLine($"kind {kind} degree {degree} seed {seed}: dense {dense:R}, measured {measured:R} at {at:R}, before {before:R}");
        Assert.True(measured >= before, $"measured {measured:R}, the measure before the decision {before:R}");
        Assert.True(measured >= dense * (1 - 1e-9), $"measured {measured:R}, dense {dense:R}");
    }

    // Round 3, the construction itself: the measure keeps the measure before the decision whole (its base pass) and adds
    // to it, so it reads at least that, bit for bit, on anything: here on 5,400 of the review's random cases
    [Fact]
    public void The_measure_is_never_under_the_measure_before_the_decision()
    {
        int under = 0, over = 0;
        string worst = "";
        foreach (int kind in new[] { 0, 1, 2 })
        {
            foreach (int degree in new[] { 2, 3, 5, 7, 9 })
            {
                foreach (bool c0 in new[] { true, false })
                {
                    for (int seed = 17000; seed < 17180; seed++)
                    {
                        var of = Random(kind, degree, c0, seed);
                        double before = SameParameterBaseMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
                        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
                        if (measured < before)
                        {
                            under++;
                            worst = $"kind {kind} degree {degree} C0 {c0} seed {seed}: {measured:R} under {before:R}";
                        }
                        over += measured > before ? 1 : 0;
                    }
                }
            }
        }
        output.WriteLine($"over the measure before: {over} of 5400");
        Assert.True(under == 0, $"{under} under the measure before the decision, e.g. {worst}");
        Assert.True(over > 50, $"only {over} over the measure before the decision: the cases no longer reach the supplement");
    }

    // Decision 99803: a piece that is proved isn't sampled, and nothing else of the measure changes, so it reads at least
    // what the measure that sampled every piece read (kept as SameParameterSampledMeasure), bit for bit, on anything: here
    // on the same 5,400 random cases, and on curves running round a periodic surface
    [Fact]
    public void The_measure_is_never_under_the_measure_that_sampled_every_piece()
    {
        int under = 0;
        string worst = "";
        void Compare(string what, (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) of)
        {
            double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            if (!(measured >= sampled))
            {
                under++;
                worst = $"{what}: {measured:R} under {sampled:R}";
            }
        }
        foreach (int kind in new[] { 0, 1, 2 })
        {
            foreach (int degree in new[] { 2, 3, 5, 7, 9 })
            {
                foreach (bool c0 in new[] { true, false })
                {
                    for (int seed = 17000; seed < 17180; seed++)
                    {
                        var of = Random(kind, degree, c0, seed);
                        Compare($"kind {kind} degree {degree} C0 {c0} seed {seed}", (of.Curve, of.OnSurface, of.Surface));
                    }
                }
            }
        }
        foreach ((int lines, double turns) in new[] { (10, 1.0), (10, 100.0), (10, 3000.0), (1000, 1.0), (1000, 30.0), (7, -41.5), (333, 2.71) })
        {
            Compare($"{lines} lines, {turns} turns", Turns(lines, turns));
        }
        Assert.True(under == 0, $"{under} under the sampled measure, e.g. {worst}");
    }

    // A ruled surface periodic in u with a knot line every 1/lines, heights up to 0.01, and a curve on it running the
    // turns given round it at v = 0.5, against a short 3D line: the distance is the height (but for 1e-6 along x)
    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Turns(int lines, double turns)
    {
        var random = new Random(5);
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        BSplineSurface surface = Heights(new double[lines], [.. Enumerable.Range(0, lines).Select(_ => 0.01 * random.NextDouble())], knots,
                                         [.. knots.Select(_ => 1)], 1, 1, periodic: true);
        var line = new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1e-6, 0.5, 0)), A(0.0, 1.0), A(2, 2), 1);
        var onSurface = new BSplineCurve2D(A(new Point2D(0.1, 0.5), new Point2D(0.1 + turns, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        return (new CurveAdaptor(line, 0, 1), new CurveAdaptor2D(onSurface, 0, 1), new SurfaceAdaptor(surface));
    }

    // Round 3: a curve running thousands of turns round a periodic surface of a thousand spans crosses millions of its
    // lines. Round 2 cut and sampled every piece without a bound: 1,000 lines by 20,000 turns took 92 s and 7 GB (67 ms
    // before the decision, which looked for no line past the seam). The supplement's work is now bounded: the crossings
    // are counted from the grid's samples first, and past the bound the measure refuses at once, with the infinite distance
    // its callers read as not measured: never a figure from thinner samples. Run under a cancel, so a measure that works
    // through them all fails here instead of hanging the tests
    [Theory]
    [InlineData(1000, 20_000.0)]
    [InlineData(1000, 1.0e7)]
    [InlineData(2000, 6.0e5)]
    [InlineData(2000, -536_870.9119)]
    [InlineData(10, 2.0e6)]
    [InlineData(10, 1.0e17)]
    [InlineData(1000, 1.0e300)]
    public void A_curve_on_a_surface_crossing_more_lines_than_are_measured_is_refused_at_once(int lines, double turns)
    {
        var of = Turns(lines, turns);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        using var cancel = new CancellationTokenSource(TimeSpan.FromSeconds(20));
        double measured;
        using (Kerf.Cancellation.Use(cancel.Token))
        {
            measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1, out _, out bool pastBound);
            // and it says why: the bound of its work, not a point that couldn't be evaluated
            Assert.True(pastBound);
        }
        output.WriteLine($"{lines} lines, {turns} turns: {measured:R} in {watch.Elapsed.TotalMilliseconds:F0} ms");
        Assert.True(global::Kerf.Engine.Foundation.Precision.IsInfinite(measured), $"measured {measured:R}");
        Assert.True(watch.Elapsed.TotalSeconds < 10, $"took {watch.Elapsed.TotalSeconds:F1} s");
        // and what is stated of it is not a tolerance to trust
        var stated = new SameParameter(of.Curve, of.OnSurface, of.Surface, 1e-7);
        Assert.True(global::Kerf.Engine.Foundation.Precision.IsInfinite(stated.TolReached()), $"stated {stated.TolReached():R}");
    }

    // The other side: turns the measure does take, every piece sampled. The largest height is 0.01 at most, and each
    // line's own height is met at its crossing, so what is found is the largest pole crossed (all of them, from a turn on)
    [Theory]
    [InlineData(10, 1.0)]
    [InlineData(10, 100.0)]
    [InlineData(10, 10_000.0)]
    [InlineData(1000, 1.0)]
    [InlineData(1000, 100.0)]
    public void A_curve_on_a_surface_running_many_turns_within_the_bound_is_measured(int lines, double turns)
    {
        var of = Turns(lines, turns);
        var random = new Random(5);
        double highest = Enumerable.Range(0, lines).Max(_ => 0.01 * random.NextDouble());
        var watch = System.Diagnostics.Stopwatch.StartNew();
        using var cancel = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        double measured, before;
        using (Kerf.Cancellation.Use(cancel.Token))
        {
            measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1, out _, out bool pastBound);
            Assert.False(pastBound);
            before = SameParameterBaseMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        }
        output.WriteLine($"{lines} lines, {turns} turns: {measured:R} (highest pole {highest:R}, before {before:R}) in {watch.Elapsed.TotalMilliseconds:F0} ms");
        Assert.True(measured >= before, $"measured {measured:R}, before {before:R}");
        Assert.True(measured >= highest * (1 - 1e-6) && measured <= highest + 1.1e-6, $"measured {measured:R}, the highest pole {highest:R}");
    }

    // A cancel stops the measure in the middle of its pieces
    [Fact]
    public void A_cancel_stops_the_measure_among_its_pieces()
    {
        var of = Turns(1000, 100.0);
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        using (Kerf.Cancellation.Use(cancel.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1));
        }
    }
}
