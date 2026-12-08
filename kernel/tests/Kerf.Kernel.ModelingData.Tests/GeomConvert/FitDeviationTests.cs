// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using static Kerf.Geometry.Continuity;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The approximators' deviation is proved, not sampled (decision 2797): a bound no less than the distance anywhere, so
/// a fit is within only where it is, past where a point was found past, and otherwise unconfirmed. The review of
/// 00656e80d's bump, a tenth high and 0.002 wide on a curve 10 long, of 40 simple spans, at degrees whose knots the
/// sampled measure's breaks at C3 missed, and rational and surface bumps.
/// </summary>
public class FitDeviationTests
{
    // A B-spline of the degree along x, 10 long, of 40 spans and five more crowded by x = 5.3, with the pole whose
    // Greville abscissa is nearest 5.3 raised by 0.1: a narrow bump no fit of one span follows
    private static BSplineCurve3D Bumped(int degree, double width = 0.002)
    {
        var knots = Enumerable.Range(0, 41).Select(i => i / 40.0)
            .Concat([0.53 - width, 0.53 - width / 2, 0.53, 0.53 + width / 2, 0.53 + width]).Distinct().Order().ToList();
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == knots.Count - 1 ? degree + 1 : 1)];
        var flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToList();
        int count = flat.Count - degree - 1;
        double[] greville = [.. Enumerable.Range(0, count).Select(i => Enumerable.Range(1, degree).Average(j => flat[i + j]))];
        int raised = Array.IndexOf(greville, greville.MinBy(g => Math.Abs(g - 0.53)));
        Point3D[] poles = [.. greville.Select((g, i) => new Point3D(10 * g, i == raised ? 0.1 : 0, 0))];
        return new BSplineCurve3D(poles, [.. knots], mults, degree);
    }

    // The largest distance at the same parameter over a dense sampling: a lower bound on the true largest
    private static double Dense(Curve3D curve, BSplineCurve3D fit, int samples = 400_000)
    {
        double a = fit.FirstParameter, b = fit.LastParameter, largest = 0;
        for (int k = 0; k <= samples; k++)
        {
            double t = a + (b - a) * k / samples;
            largest = Math.Max(largest, curve.Evaluate(t).DistanceTo(fit.Evaluate(t)));
        }
        return largest;
    }

    [Theory]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(9)]
    public void A_narrow_bump_between_a_fits_knots_is_never_said_within(int degree)
    {
        BSplineCurve3D curve = Bumped(degree);
        var approx = new ApproxCurve(curve, 0.01, C2, 1, 9);
        Assert.True(approx.HasResult);
        double dense = Dense(curve, approx.Curve()!);
        // The review: at degree 4 the measure said 8.8e-5, within, where the fit was 0.097 off; at degree 5, 9.2e-6 for 0.083
        Assert.True(dense > 0.01, $"the bump, {dense}, is past the tolerance");
        Assert.False(approx.IsWithin);
        Assert.True(approx.Deviation >= dense, $"{approx.Deviation} bounds {dense}");
        Assert.True(approx.Deviation <= 1.5 * dense, $"{approx.Deviation} is close to {dense}");
    }

    [Fact]
    public void A_fit_that_is_within_is_proved_so()
    {
        // The same curve without its bump, fitted in many spans: within, and the bound no less than what's found
        BSplineCurve3D curve = Bumped(5, 0.05);
        var approx = new ApproxCurve(curve, 0.01, C2, 40, 9);
        double dense = Dense(curve, approx.Curve()!);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(approx.Deviation >= dense);
        Assert.True(approx.Deviation <= 0.01);
    }

    [Theory]
    [InlineData(100.0, 3)]
    [InlineData(10_000.0, 3)]
    public void A_rational_bump_is_bounded_over_its_weight(double weight, int segments)
    {
        // A rational quintic with simple interior knots and one heavy pole: a spike between the fit's points
        Point3D[] poles = [.. Enumerable.Range(0, 11).Select(i => new Point3D(i, i == 6 ? 1 : 0, 0))];
        double[] weights = [.. Enumerable.Range(0, 11).Select(i => i == 6 ? weight : 1.0)];
        var curve = new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6.0], [6, 1, 1, 1, 1, 1, 6], 5, weights: weights);
        var approx = new ApproxCurve(curve, 0.01, C2, segments, 9);
        double dense = Dense(curve, approx.Curve()!);
        Assert.True(dense > 0.01);
        Assert.False(approx.IsWithin);
        Assert.True(approx.Deviation >= dense, $"{approx.Deviation} bounds {dense}");
    }

    [Fact]
    public void An_arc_of_a_circle_is_proved_by_its_curvature()
    {
        // No B-spline form: its distance at every break of the fit, and the second-order bound from |C''| = R between
        var arc = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(Frame3D.World, 5)), 0, 2);
        var approx = new ApproxCurve(arc, 1e-6, C2, 20, 9);
        double dense = Dense(arc, approx.Curve()!, 100_000);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(approx.Deviation >= dense);
    }

    [Fact]
    public void An_offset_of_a_b_spline_is_proved_by_its_basis()
    {
        // The offset's second derivative bounded from its basis's, its normal's turning from the basis's speed held off zero
        var basis = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(3, 2, 0), new Point3D(6, -1, 0), new Point3D(10, 1, 0)],
                                       [0.0, 1.0], [4, 4], 3);
        var offset = new OffsetCurve3D(basis, 0.5, Direction3D.UnitZ);
        var approx = new ApproxCurve(offset, 1e-5, C2, 30, 9);
        double dense = Dense(offset, approx.Curve()!, 100_000);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(approx.Deviation >= dense);
    }

    [Fact]
    public void A_periodic_b_spline_trimmed_across_its_seam_is_proved()
    {
        // Its pieces repeated a period on, as far as the trimmed range reaches past them
        Point3D[] poles = [.. Enumerable.Range(0, 8).Select(i => new Point3D(5 * Math.Cos(i * Math.PI / 4), 4 * Math.Sin(i * Math.PI / 4), i % 2))];
        var periodic = new BSplineCurve3D(poles, [.. Enumerable.Range(0, 9).Select(i => (double)i)], [.. Enumerable.Repeat(1, 9)], 3, periodic: true);
        var across = new TrimmedCurve3D(periodic, 7.4, 8.6);
        var approx = new ApproxCurve(across, 1e-6, C2, 20, 9);
        double dense = Dense(across, approx.Curve()!, 100_000);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(approx.Deviation >= dense);
    }

    // A curve whose derivatives nothing is known of (its kind "other"): its fit is never within, however near
    private sealed class Unknown(Curve3D curve) : CurveAdaptorBase
    {
        private readonly CurveAdaptor _inner = new(curve);

        public override double FirstParameter() => _inner.FirstParameter();
        public override double LastParameter() => _inner.LastParameter();
        public override CurveKind GetType() => CurveKind.OtherCurve;
        public override Point3D EvalD0(double u) => _inner.Value(u);
        public override Vector3D EvalDN(double u, int n) => _inner.DN(u, n);
    }

    [Fact]
    public void A_fit_of_a_curve_with_no_bound_is_unconfirmed()
    {
        BSplineCurve3D line = new([new Point3D(0, 0, 0), new Point3D(10, 0, 0)], [0.0, 1.0], [2, 2], 1);
        FitProof proof = FitDeviation.Of(new Unknown(line), line, 0.01);
        Assert.Equal(FitVerdict.Unconfirmed, proof.Verdict);
        Assert.False(proof.IsWithin);
        Assert.True(double.IsPositiveInfinity(proof.Upper));
    }

    [Fact]
    public void A_bump_on_a_surface_between_a_fits_knots_is_never_said_within()
    {
        // A plane 10 by 10 of 20 by 20 cubic spans, one pole near (5.3, 5.3) raised 0.1: fitted in one patch
        const int spans = 20, degree = 3, n = spans + degree;
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)];
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1)];
        var poles = new Point3D[n * n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = 10.0 * i / (n - 1), y = 10.0 * j / (n - 1);
                poles[i * n + j] = new Point3D(x, y, i == 12 && j == 12 ? 0.1 : 0);
            }
        }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, n, n), knots, knots, mults, mults, degree, degree);
        var approx = new ApproxSurface(surface, 0.01, C1, C1, 5, 5, 1, 0);
        Assert.True(approx.HasResult);
        BSplineSurface fit = approx.Surface()!;
        double dense = 0;
        for (int i = 0; i <= 600; i++)
        {
            for (int j = 0; j <= 600; j++)
            {
                double u = i / 600.0, v = j / 600.0;
                dense = Math.Max(dense, surface.Evaluate(u, v).DistanceTo(fit.Evaluate(u, v)));
            }
        }
        Assert.True(dense > 0.01, $"{dense}");
        Assert.False(approx.IsWithin);
        Assert.True(approx.Deviation >= dense, $"{approx.Deviation} bounds {dense}");
    }

    // The elementary surfaces, each part of a turn and a whole one, fitted coarsely (degree 2 to 5 in one patch) so the fit
    // is visibly off: the bound by their equations along u and v is never under a dense sampling of the fit's own domain
    public static TheoryData<string, int, bool> Elementary()
    {
        var data = new TheoryData<string, int, bool>();
        foreach (string kind in new[] { "cylinder", "cone", "sphere", "torus" })
        {
            foreach (int degree in new[] { 2, 5 })
            {
                data.Add(kind, degree, true);
                data.Add(kind, degree, false);
            }
        }
        return data;
    }

    private static Surface Surface(string kind) => kind switch
    {
        "cylinder" => new CylindricalSurface(new CoordinateSystem(new Point3D(1, -2, 0), Direction3D.UnitZ, Direction3D.UnitX), 3),
        "cone" => new ConicalSurface(new CoordinateSystem(new Point3D(1, 1, 1), Direction3D.UnitZ, Direction3D.UnitX), Angle.FromRadians(0.4), 2),
        "sphere" => new SphericalSurface(new CoordinateSystem(new Point3D(1, 2, 3), Direction3D.UnitZ, Direction3D.UnitX), 5),
        _ => new ToroidalSurface(new CoordinateSystem(new Point3D(-1, 0, 2), Direction3D.UnitY, Direction3D.UnitX), 5, 1.5),
    };

    [Theory]
    [MemberData(nameof(Elementary))]
    public void An_elementary_surface_is_bounded_by_its_equations(string kind, int degree, bool whole)
    {
        Surface surface = Surface(kind);
        double v0 = kind is "cylinder" or "cone" ? 0.2 : -1.2, v1 = kind is "cylinder" or "cone" ? 2 : 1.2;
        var patch = new TrimmedSurface(surface, 0, whole ? 2 * Math.PI : 1, v0, v1);
        var approx = new ApproxSurface(patch, 1e-3, C1, C1, degree, degree, 1, 0);
        BSplineSurface fit = approx.Surface()!;
        fit.ParameterBounds(out double a0, out double a1, out double b0, out double b1);
        double dense = 0;
        for (int i = 0; i <= 200; i++)
        {
            for (int j = 0; j <= 200; j++)
            {
                double u = a0 + (a1 - a0) * i / 200, v = b0 + (b1 - b0) * j / 200;
                dense = Math.Max(dense, patch.Evaluate(u, v).DistanceTo(fit.Evaluate(u, v)));
            }
        }
        Assert.True(approx.Deviation >= dense, $"{approx.Deviation} bounds {dense}");
    }

    [Theory]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("torus")]
    public void An_elementary_surface_fitted_tightly_is_proved_with_few_halvings(string kind)
    {
        // The review of round six: a sphere or torus at 1e-6 took 20,000 halvings and was unconfirmed; by their equations,
        // a fit of their own degree is proved in a few dozen. Counted, not timed
        double v0 = kind is "cylinder" or "cone" ? 0.2 : -1.2, v1 = kind is "cylinder" or "cone" ? 2 : 1.2;
        var patch = new TrimmedSurface(Surface(kind), 0, 2 * Math.PI, v0, v1);
        var approx = new ApproxSurface(patch, 1e-6, C1, C1, 14, 14, 16, 1);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(FitDeviation.s_halvings < 200, $"{FitDeviation.s_halvings} halvings");
    }

    [Theory]
    [InlineData("circle")]
    [InlineData("ellipse")]
    [InlineData("hyperbola")]
    [InlineData("parabola")]
    public void A_conic_is_bounded_by_its_equation(string kind)
    {
        var frame = new Frame3D(new Point3D(1, 2, 3), new Direction3D(0.3, 0.4, 0.86));
        Curve3D curve = kind switch
        {
            "circle" => new TrimmedCurve3D(new CircleCurve3D(new Circle3D(frame, 4)), 0, 5),
            "ellipse" => new TrimmedCurve3D(new EllipseCurve3D(new Ellipse3D(frame, 5, 2)), 0.3, 4),
            "hyperbola" => new TrimmedCurve3D(new HyperbolaCurve3D(new Hyperbola3D(frame, 5, 2)), -1, 1.5),
            _ => new TrimmedCurve3D(new ParabolaCurve3D(new Parabola3D(frame, 2)), -3, 4),
        };
        foreach (int degree in new[] { 2, 5 })
        {
            var approx = new ApproxCurve(curve, 1e-3, C1, 1, degree);
            double dense = Dense(curve, approx.Curve()!, 100_000);
            Assert.True(approx.Deviation >= dense, $"degree {degree}: {approx.Deviation} bounds {dense}");
        }

        // and a whole circle fitted at 1e-7 in degree 14 (the lofts' sections) in a few halvings, not 250
        var full = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(frame, 4)), 0, 2 * Math.PI);
        var tight = new ApproxCurve(full, 1e-7, C1, 16, 14);
        Assert.True(tight.IsWithin, $"{tight.Deviation}");
        Assert.True(FitDeviation.s_halvings < 50, $"{FitDeviation.s_halvings} halvings");
    }

    [Fact]
    public void A_surface_fit_within_is_proved_so_whatever_AdvApp2Vars_own_figure()
    {
        // The review of f476fc251: a surface bumped 0.1 high and 0.01 wide in v only, fitted to 0.01 in four spans, is
        // 0.00845 off; the proof had it within, at 0.00935, but AdvApp2Var's own figure, 0.021, was taken as the larger,
        // and the fit came back past its tolerance. Only the proved bound is read now
        const double w = 0.01;
        var vk = Enumerable.Range(0, 11).Select(i => i / 10.0).Concat([0.53 - w, 0.53 - w / 2, 0.53, 0.53 + w / 2, 0.53 + w]).Distinct().Order().ToList();
        int vs = vk.Count - 1, nv = vs + 3;
        int[] vm = [.. vk.Select((_, i) => i == 0 || i == vs ? 4 : 1)];
        var flat = vk.SelectMany((k, i) => Enumerable.Repeat(k, vm[i])).ToList();
        var poles = new Point3D[4 * nv];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double g = (flat[j + 1] + flat[j + 2] + flat[j + 3]) / 3;
                poles[i * nv + j] = new Point3D(i * 10.0 / 3, 10 * g, Math.Abs(g - 0.53) < w * 0.6 ? 0.1 : 0);
            }
        }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 4, nv), [0.0, 1.0], [.. vk], [4, 4], vm, 3, 3);
        var approx = new ApproxSurface(surface, 0.01, C1, C1, 9, 9, 4, 1);
        BSplineSurface fit = approx.Surface()!;
        double dense = 0;
        for (int i = 0; i <= 50; i++)
        {
            for (int j = 0; j <= 4000; j++)
            {
                dense = Math.Max(dense, surface.Evaluate(i / 50.0, j / 4000.0).DistanceTo(fit.Evaluate(i / 50.0, j / 4000.0)));
            }
        }
        Assert.InRange(dense, 0.008, 0.01);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
        Assert.True(approx.Deviation >= dense);
    }

    [Fact]
    public void A_cylinder_is_proved_by_its_curvature()
    {
        var cylinder = new CylindricalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 3);
        var patch = new TrimmedSurface(cylinder, 0, 1.5, 0, 2);
        var approx = new ApproxSurface(patch, 1e-5, C1, C1, 9, 9, 10, 0);
        Assert.True(approx.IsWithin, $"{approx.Deviation}");
    }
}
