// NetworkSurface asked tangent or curvature continuous at its boundary (NetworkSurfaceOptions.TangentTo, CurvatureTo;
// decision 93401): the variational fill of the boundary curves through the inner ones. Each network closes a square hole in
// z = a x² + b y² whose neighbor faces are exact Bézier patches of it, its inner curves lying on it, so the tangency and
// curvature are measured here against the closed form, and every curve's distance from the face by the test itself. Also
// the closed curves' seams (93402) and the pole estimate (93403).
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Tests.Objects.PatchCurvatureTests;

namespace Kerf.Modeling.Tests.Objects;

public class NetworkBoundaryTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static double V(Diagnostic diagnostic, string name) => diagnostic.TryGetValue(name, out var value) ? value : double.NaN;

    private static IShape[] Shapes(IEnumerable<Edge> edges) => [.. edges.Select(e => (IShape)e)];

    // The square hole of Holed(4, a, b) (radius 1 about (0.2, -0.1), turned 0.3 rad) and its plan point X(s, t) = c0 + s A + t B
    private static Point2D Corner(int i) => new(0.2 + Math.Cos(0.3 + Math.PI / 2 * i), -0.1 + Math.Sin(0.3 + Math.PI / 2 * i));

    private static Point2D X(double s, double t)
    {
        Point2D c0 = Corner(0), c1 = Corner(1), c3 = Corner(3);
        return new Point2D(c0.X + s * (c1.X - c0.X) + t * (c3.X - c0.X), c0.Y + s * (c1.Y - c0.Y) + t * (c3.Y - c0.Y));
    }

    // The plan line from p to q lifted onto z = a x² + b y², exactly: a Bézier curve of degree 2 whose middle pole's height is
    // the blossom of the ends (a bump h added at its middle, if any)
    private static Edge Lifted(double a, double b, Point2D p, Point2D q, double bump = 0)
    {
        double Form(Point2D x, Point2D y) => a * x.X * y.X + b * x.Y * y.Y;
        var curve = new BSplineCurve3D([P(p.X, p.Y, Form(p, p)), P(0.5 * (p.X + q.X), 0.5 * (p.Y + q.Y), Form(p, q) + 2 * bump), P(q.X, q.Y, Form(q, q))],
                                       [0.0, 1.0], [3, 3], 2);
        return ShapeFactory.FromCurve(curve).Value;
    }

    // The plan line from p to q lifted onto z = a x² + b y² + h (4 s (1 - s))² w, s along it (0 to 1), exactly: a Bézier curve
    // of degree 4, its plan poles at s = k / 4 (the line's own Bernstein form), its heights the Bernstein interpolant of the
    // quartic at the five s = k / 4 (solved here)
    private static Edge Quartic(double a, double b, Point2D p, Point2D q, double hw)
    {
        double Height(double s)
        {
            double x = p.X + s * (q.X - p.X), y = p.Y + s * (q.Y - p.Y), bump = 4 * s * (1 - s);
            return a * x * x + b * y * y + hw * bump * bump;
        }
        var m = new double[5, 6];
        for (int i = 0; i < 5; i++)
        {
            double s = i / 4.0;
            for (int k = 0; k < 5; k++)
                m[i, k] = Binomial(4, k) * Math.Pow(s, k) * Math.Pow(1 - s, 4 - k);
            m[i, 5] = Height(s);
        }
        for (int c = 0; c < 5; c++)
            for (int r = 0; r < 5; r++)
                if (r != c)
                {
                    double f = m[r, c] / m[c, c];
                    for (int k = c; k < 6; k++)
                        m[r, k] -= f * m[c, k];
                }
        var poles = Enumerable.Range(0, 5).Select(k => P(p.X + k / 4.0 * (q.X - p.X), p.Y + k / 4.0 * (q.Y - p.Y), m[k, 5] / m[k, k])).ToArray();
        return ShapeFactory.FromCurve(new BSplineCurve3D(poles, [0.0, 1.0], [5, 5], 4)).Value;

        static double Binomial(int n, int k) => k is 0 or 4 ? 1 : k == 2 ? 6 : 4;
    }

    // The network over the hole: m + 1 sections (t = k / m, the first and last the hole's own edges 0 and 2) and m + 1 rails
    // (s = k / m, the first and last its edges 3 and 1); the inner curves lie on the quadratic raised by h 16 s (1 - s) t (1 - t)
    // over X(s, t), which is of degree two along each, so each is still exactly a Bézier curve of degree 2 (its middle raised
    // by 4 h t (1 - t) for a section at t)
    internal static (List<Face> Faces, List<Edge> Hole, List<Edge> Sections, List<Edge> Rails) Network(int m, double a, double b, double h = 0)
    {
        var (faces, hole) = Holed(4, a, b);
        var sections = new List<Edge> { hole[0] };
        for (int k = 1; k < m; k++)
        {
            double t = (double)k / m;
            sections.Add(Lifted(a, b, X(0, t), X(1, t), 4 * h * t * (1 - t)));
        }
        sections.Add(hole[2]);
        var rails = new List<Edge> { hole[3] };
        for (int k = 1; k < m; k++)
        {
            double s = (double)k / m;
            rails.Add(Lifted(a, b, X(s, 0), X(s, 1), 4 * h * s * (1 - s)));
        }
        rails.Add(hole[1]);
        return (faces, hole, sections, rails);
    }

    // Each curve's points from the face, measured here (n + 1 a curve)
    private static double Off(Face face, IEnumerable<Edge> curves, int n = 50) => curves.Max(edge =>
    {
        var curve = edge.ToCurve();
        return Enumerable.Range(0, n + 1).Max(k => face.DistanceTo(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / n)));
    });

    // The angle between the face's normal and the quadratic's, (-2ax, -2by, 1), along the hole's edges, measured here
    private static double Tangency(Face face, List<Edge> hole, double a, double b)
    {
        var surface = face.ToSurface().Value;
        double worst = 0;
        foreach (var edge in hole)
        {
            var c = edge.ToCurve();
            for (int k = 1; k < 40; k++)
            {
                var p = c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * k / 40);
                var (uv, _) = face.ParametersOf(p);
                var d = surface.Derivatives(uv.X, uv.Y, 1);
                var n = d.DerivativeU.Cross(d.DerivativeV).Normalized();
                var expected = new Vector3D(-2 * a * p.X, -2 * b * p.Y, 1).Normalized();
                worst = Math.Max(worst, Math.Acos(Math.Min(1, Math.Abs(n.Dot(expected)))) * 180 / Math.PI);
            }
        }
        return worst;
    }

    // The face's largest distance from the quadratic over the hole, measured here at its points over an (n - 1)² plan grid
    private static double FromQuadratic(Face face, double a, double b, int n = 20)
    {
        double worst = 0;
        for (int i = 1; i < n; i++)
            for (int j = 1; j < n; j++)
            {
                var x = X((double)i / n, (double)j / n);
                worst = Math.Max(worst, face.DistanceTo(P(x.X, x.Y, a * x.X * x.X + b * x.Y * x.Y)));
            }
        return worst;
    }

    private (Result<NetworkSurface> Made, long Ms) Timed(List<Edge> sections, List<Edge> rails, NetworkSurfaceOptions options)
    {
        var watch = Stopwatch.StartNew();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), options);
        watch.Stop();
        if (!made.IsSuccess)
            output.WriteLine(string.Join(Environment.NewLine, made.Diagnostics));
        return (made, watch.ElapsedMilliseconds);
    }

    private void Say(string name, NetworkSurface n, long ms) => output.WriteLine(FormattableString.Invariant(
        $"{name}: {ms} ms, exact {n.Report.Exact}, deviation {n.Report.Deviation.Value:G3} (T {n.Report.AppliedTolerance.Value:G3}), angle {n.Report.TangentAngle?.Degrees:G3}°, curvature {n.Report.CurvatureError?.Value:G3}, poles {n.Report.PoleCount}"));

    // ---- Holes closed tangent and curvature continuous ----

    [Theory]
    [InlineData(2, false, 0.05, 0.02)]
    [InlineData(3, false, 0.05, 0.02)]
    [InlineData(3, true, 0.05, 0.02)]
    [InlineData(3, true, 0.05, -0.05)]
    public void A_network_closing_a_hole_in_a_quadratic_is_tangent_or_curvature_continuous_to_it(int m, bool curvature, double a, double b)
    {
        // The angle and the curvature against the quadratic's closed form along the hole, here; every curve's distance from
        // the face, here; the report no smaller than either; and the fold proof, run here too
        var (faces, hole, sections, rails) = Network(m, a, b);
        var options = curvature ? new NetworkSurfaceOptions { CurvatureTo = [.. faces] } : new NetworkSurfaceOptions { TangentTo = [.. faces] };
        var (made, ms) = Timed(sections, rails, options);
        Assert.True(made.IsSuccess);
        var network = made.Value;
        var report = network.Report;
        Say($"{m + 1}x{m + 1} in z = {a} x² + {b} y², {(curvature ? "G2" : "G1")}", network, ms);
        var face = network.Faces().Single();
        Assert.True(face.Validate().IsValid);
        Assert.False(report.Exact);
        double tolerance = report.AppliedTolerance.Value;
        Assert.True(tolerance <= 1e-4 && Math.Abs(tolerance - 1e-5 * Size(hole)) <= 1e-3 * tolerance, $"{tolerance}");

        // Every curve within the tolerance, measured here; the report's figure no smaller
        double off = Off(face, sections.Concat(rails));
        output.WriteLine(FormattableString.Invariant($"curves from the face, here: {off:G3}; from the quadratic inside: {FromQuadratic(face, a, b):G3}"));
        Assert.True(off <= tolerance, $"{off}");
        Assert.True(report.Deviation.Value <= tolerance && off <= report.Deviation.Value * 1.01 + 1e-12, $"{off} against the report's {report.Deviation.Value}");
        Assert.All(report.Sections.Concat(report.Rails), c => Assert.True(c.Deviation.Value <= tolerance));
        // The fill's figures densely measured; it has no Gordon cells, so no ripple (decision 97601)
        Assert.Equal(FigureBasis.Measured, report.Deviation.Basis);
        Assert.All(report.Sections.Concat(report.Rails), c => Assert.Equal(FigureBasis.Measured, c.Deviation.Basis));
        Assert.Null(report.Ripple);

        // Tangent: the face's normal against the quadratic's along the hole
        double angle = Tangency(face, hole, a, b);
        output.WriteLine(FormattableString.Invariant($"angle here {angle:G3}°, report {report.TangentAngle?.Degrees:G3}°"));
        Assert.True(angle <= 0.01, $"{angle}");
        Assert.True(report.TangentAngle!.Value.Degrees <= 0.01);
        // The boundary curves carry their angles; the inner none
        Assert.All(new[] { report.Sections[0], report.Sections[^1], report.Rails[0], report.Rails[^1] }, c => Assert.NotNull(c.TangentAngle));
        Assert.All(report.Sections.Skip(1).SkipLast(1).Concat(report.Rails.Skip(1).SkipLast(1)), c => Assert.Null(c.TangentAngle));

        if (curvature)
        {
            double here = Against(face, hole, Enumerable.Range(0, 4), a, b);
            output.WriteLine(FormattableString.Invariant($"curvature here {here:G3}, report {report.CurvatureError?.Value:G3}"));
            Assert.True(here <= 1e-3, $"{here}");
            Assert.True(report.CurvatureError?.Value <= 1e-3);
            Assert.True(here <= 1.5 * report.CurvatureError!.Value.Value + 1e-9);
            Assert.Equal(FigureBasis.Measured, report.CurvatureError!.Value.Basis);
        }
        else
            Assert.Null(report.CurvatureError);

        // The fold proof, here
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(face).Value.Outcome);
    }

    [Fact]
    public void Asked_fitted_within_the_tolerance_the_fitted_surface_places_the_curves_and_the_fill_is_as_tangent()
    {
        // NetworkFit.WithinTolerance with TangentTo (decision 95402): the fitted surface is the fill's reference in place
        // of the exact one; the fill's own measures are unchanged, checked here as for the exact reference
        const double a = 0.05, b = 0.02;
        var (faces, hole, sections, rails) = Network(3, a, b);
        var (made, ms) = Timed(sections, rails, new NetworkSurfaceOptions { TangentTo = [.. faces], Fit = NetworkFit.WithinTolerance });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var report = made.Value.Report;
        Say("4x4 G1, fitted reference", made.Value, ms);
        var face = made.Value.Faces().Single();
        Assert.True(face.Validate().IsValid);
        Assert.False(report.Exact);
        double off = Off(face, sections.Concat(rails));
        Assert.True(off <= report.AppliedTolerance.Value, $"{off}");
        Assert.True(report.Deviation.Value <= report.AppliedTolerance.Value && off <= report.Deviation.Value * 1.01 + 1e-12, $"{off} against the report's {report.Deviation.Value}");
        double angle = Tangency(face, hole, a, b);
        output.WriteLine(FormattableString.Invariant($"angle here {angle:G3}°, report {report.TangentAngle?.Degrees:G3}°"));
        Assert.True(angle <= 0.01, $"{angle}");
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(face).Value.Outcome);
    }

    [Fact]
    public void An_inner_curve_off_the_neighbors_surface_is_held_within_the_tolerance()
    {
        // The inner curves on the quadratic raised by h (16 s (1 - s) t (1 - t))², 0.05 in the middle and flat across the
        // boundary: the surface passes through them, tangent to the neighbors still
        double a = 0.05, b = 0.02, h = 0.05;
        var (faces, hole, sections, rails) = Network(3, a, b);
        for (int k = 1; k < 3; k++)
        {
            double w = k / 3.0, lift = h * Math.Pow(4 * w * (1 - w), 2);
            sections[k] = Quartic(a, b, X(0, w), X(1, w), lift);
            rails[k] = Quartic(a, b, X(w, 0), X(w, 1), lift);
        }
        var (made, ms) = Timed(sections, rails, new NetworkSurfaceOptions { TangentTo = [.. faces] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("raised inner section", made.Value, ms);
        var face = made.Value.Faces().Single();
        double off = Off(face, sections.Concat(rails), 20);
        double from = FromQuadratic(face, a, b, 4);
        output.WriteLine(FormattableString.Invariant($"raised section from the face {off:G3}; face from the quadratic {from:G3}"));
        Assert.True(off <= made.Value.Report.AppliedTolerance.Value, $"{off}");
        Assert.True(from > 0.01, "the surface follows the raised curve, away from the quadratic");
        Assert.True(Tangency(face, hole, a, b) <= 0.01);
    }

    [Fact]
    public void Inner_curves_leaving_the_boundary_too_steeply_for_the_fill_are_refused_with_the_figure()
    {
        // The quadratic raised by h 16 s (1 - s) t (1 - t): the inner curves leave the boundary at up to 8° from the
        // neighbors, a third of the way in; the fill's grids can't turn the surface that sharply within the tolerance, and
        // it is refused, never built off it
        var (faces, _, sections, rails) = Network(3, 0.05, 0.02, h: 0.05);
        var (made, _) = Timed(sections, rails, new NetworkSurfaceOptions { TangentTo = [.. faces] });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NetworkNotContinuous, error.Code);
        Assert.True(V(error, "deviation") > 0 && V(error, "tolerance") > 0, error.Message);
    }

    [Fact]
    public void With_nothing_asked_at_the_boundary_the_network_is_the_exact_gordon_surface_as_before()
    {
        var (_, _, sections, rails) = Network(3, 0.05, 0.02);
        var (made, ms) = Timed(sections, rails, NetworkSurfaceOptions.Default);
        Assert.True(made.IsSuccess);
        Say("plain", made.Value, ms);
        var report = made.Value.Report;
        Assert.True(report.Exact);
        Assert.Null(report.TangentAngle);
        Assert.Null(report.CurvatureError);
        Assert.True(report.Ripple is { } ripple && double.IsFinite(ripple.Value));
        Assert.All(report.Sections.Concat(report.Rails), c => Assert.True(c.TangentAngle is null && c.CurvatureError is null));
        // Exact through the quadratic's curves; the Gordon surface of these parabolas is the quadratic itself
        Assert.True(FromQuadratic(made.Value.Faces().Single(), 0.05, 0.02) <= 1e-9);
    }

    // ---- Refused ----

    [Fact]
    public void A_curvature_tolerance_out_of_reach_is_refused_naming_the_boundary_curve_and_figure()
    {
        var (faces, _, sections, rails) = Network(2, 0.05, 0.02);
        var (made, _) = Timed(sections, rails, new NetworkSurfaceOptions { CurvatureTo = [.. faces], CurvatureTolerance = 1e-9 });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NetworkNotContinuous, error.Code);
        output.WriteLine(error.Message);
        Assert.True(error.TryGetValue("section", out _) || error.TryGetValue("rail", out _), error.Message);
        Assert.True(V(error, "error") > 1e-9, error.Message);
        Assert.True(double.IsFinite(V(error, "x")) && double.IsFinite(V(error, "z")), error.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchNotCurvatureContinuous);
    }

    [Fact]
    public void Faces_bending_differently_at_a_corner_are_refused()
    {
        // Side 1's face bends with an added twist c t s (s - 1) (PatchCurvatureTests' reason 4): no surface tangent to it
        // and curvature continuous to its neighbor can meet both at their corner
        double a = 0.05, b = 0.02;
        var (faces, hole) = Holed(4, a, b, i => i == 1 ? (s, t) => 0.02 * t * s * (s - 1) : null);
        var (_, _, sections, rails) = Network(2, a, b);
        sections[0] = hole[0];
        sections[^1] = hole[2];
        rails[0] = hole[3];
        rails[^1] = hole[1];
        var (made, _) = Timed(sections, rails, new NetworkSurfaceOptions { CurvatureTo = [faces[0], faces[2], faces[3]], TangentTo = [faces[1]] });
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NetworkNotContinuous, made.Diagnostics.First(d => d.IsError).Code);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchCornerOverconstrained);
    }

    [Fact]
    public void A_closed_network_asked_tangent_is_refused()
    {
        var sections = new[] { 0.0, 5, 10 }.Select(z => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value).ToList();
        var rails = Enumerable.Range(0, 4).Select(k => k * Math.PI / 2).Select(t => ShapeFactory.Line(P(5 * Math.Cos(t), 5 * Math.Sin(t), 0), P(5 * Math.Cos(t), 5 * Math.Sin(t), 10)).Value).ToList();
        var disk = ShapeFactory.FromWire(ShapeFactory.FromEdges([sections[0]]).Value).Value;
        var (made, _) = Timed(sections, rails, new NetworkSurfaceOptions { TangentTo = [disk] });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NetworkNotContinuous, error.Code);
        Assert.Contains("closed", error.Message);
    }

    [Fact]
    public void Inner_curves_that_cross_over_are_refused_as_a_fold_before_the_fill()
    {
        // Two inner rails swapping sides cross: the network folds whatever is asked at its boundary
        double a = 0.05, b = 0.02;
        var (faces, _, sections, rails) = Network(3, a, b);
        rails[1] = Lifted(a, b, X(1 / 3.0, 0), X(2 / 3.0, 1));
        rails[2] = Lifted(a, b, X(2 / 3.0, 0), X(1 / 3.0, 1));
        var (made, _) = Timed(sections, rails, new NetworkSurfaceOptions { TangentTo = [.. faces] });
        Assert.False(made.IsSuccess);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkFolds || d.Code == ModelingDiagnostics.NetworkNotGrid);
    }

    [Fact]
    public void A_time_limit_passed_in_the_fill_throws_it()
    {
        // A limit reached is a cancellation of its own (decision 97501), never a refusal: a tick has passed before it starts
        var (faces, _, sections, rails) = Network(3, 0.05, 0.02);
        using (Kerf.Cancellation.Within(TimeSpan.FromTicks(1)))
            Assert.Throws<TimeLimitExceededException>(() => Timed(sections, rails, new NetworkSurfaceOptions { CurvatureTo = [.. faces] }));
    }

    [Fact]
    public void Arguments_wrong_on_their_own_throw()
    {
        var (_, _, sections, rails) = Network(2, 0.05, 0.02);
        Assert.ThrowsAny<ArgumentException>(() => new NetworkSurface(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { TangentTo = default }));
        Assert.ThrowsAny<ArgumentException>(() => new NetworkSurface(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { CurvatureTo = [default] }));
        Assert.ThrowsAny<ArgumentException>(() => new NetworkSurface(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { CurvatureTolerance = 0 }));
        Assert.ThrowsAny<ArgumentException>(() => new NetworkSurface(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { AngularTolerance = Angle.FromDegrees(double.NaN) }));
    }

    // ---- Closed curves' seams (decision 93402) ----

    [Fact]
    public void Closed_sections_whose_seams_do_not_line_up_are_refused_saying_so()
    {
        // Three circles, the middle one starting a quarter turn round from the others, across four lines: its start lies
        // between other rails than theirs
        Edge Circle(double z, double turn) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(Math.Cos(turn), Math.Sin(turn), 0), new Vector3D(0, 0, 1)), 5)).Value;
        var rails = Enumerable.Range(0, 4).Select(k => 0.4 + k * Math.PI / 2).Select(t => ShapeFactory.Line(P(5 * Math.Cos(t), 5 * Math.Sin(t), 0), P(5 * Math.Cos(t), 5 * Math.Sin(t), 10)).Value).ToList();
        var aligned = NetworkSurface.Make(Shapes([Circle(0, 0), Circle(5, 0), Circle(10, 0)]), Shapes(rails));
        Assert.True(aligned.IsSuccess, string.Join("; ", aligned.Diagnostics));
        var made = NetworkSurface.Make(Shapes([Circle(0, 0), Circle(5, Math.PI / 2), Circle(10, 0)]), Shapes(rails));
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        output.WriteLine(error.Message);
        Assert.Equal(ModelingDiagnostics.NetworkSeamsMisaligned, error.Code);
        Assert.Equal(1, V(error, "section"));
        Assert.Equal(0, V(error, "other"));
        Assert.Equal(0, V(error, "x"), 1e-9);
        Assert.Equal(5, V(error, "y"), 1e-9);
        Assert.Contains("don't line up", error.Message);
    }

    // ---- The pole estimate (decision 93403) ----

    // 8 x 8 splines through so many points each, the points wobbling differently on each curve so no two share their
    // knots. Through 29 points they took about 2.5 million poles of degree 9 until the kernel kept polynomial networks at
    // their degree (kernel decision 95901): 242 x 238 of degree 3 now, buildable. Through 80 points, about 646 x 646 of
    // degree 3, some 417,000 poles: past the limit, and the bound before building (about the same) doesn't catch it
    private static (List<Edge> Sections, List<Edge> Rails) IndependentSplines(int points = 80)
    {
        Edge Wobbly(Func<double, Point3D> at, int seed) => new Spline([.. Enumerable.Range(0, points).Select(k =>
        {
            double t = (k + 0.3 * Math.Sin(seed * 1.7 + k * 0.9) * (k > 0 && k < points - 1 ? 1 : 0)) / (points - 1.0);
            return at(t);
        })]).Edges()[0];
        var sections = Enumerable.Range(0, 8).Select(i => Wobbly(t => P(10 * t, 10 * i / 7.0, Math.Sin(t * 3) + i * 0.1), i)).ToList();
        var rails = Enumerable.Range(0, 8).Select(j => Wobbly(t => P(10 * j / 7.0, 10 * t, Math.Sin(j / 7.0 * 3) + t * 0.7), 20 + j)).ToList();
        return (sections, rails);
    }

    [Fact]
    public void A_network_of_independent_splines_too_large_to_build_is_refused()
    {
        // The lower bound before building (at degree 3, under twice the limit) doesn't catch it, so it is refused by the
        // count after building (NBT review: the old estimate's tripled degree refused buildable networks of curves sharing
        // their knots). With no time limit (decision 97502) it is refused as too complex, never made, and it returns well
        // within 20 s. Through 29 points each (the test before kernel
        // decision 95901) the network is no longer too large: see the test after the next
        var (sections, rails) = IndependentSplines();
        var watch = Stopwatch.StartNew();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions());
        watch.Stop();
        output.WriteLine($"{watch.ElapsedMilliseconds} ms: {string.Join("; ", made.Diagnostics)}");
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NetworkTooComplex, error.Code);
        Assert.True(V(error, "poles") > 250_000);
        Assert.True(watch.Elapsed < LoadFactor.Stretched(TimeSpan.FromSeconds(20)), $"took {watch.Elapsed.TotalSeconds:F1} s");
    }

    [Fact]
    public void A_short_time_limit_on_a_network_too_large_to_build_returns_soon_after_it()
    {
        // The same network under Cancellation.Within a tenth of a second (decision 97501): the limit passes inside the
        // kernel's build (decision 93404 made it hear a cancel inside its longest stage), so the call throws the limit
        // reached within a few seconds of it instead of after the whole build (about 0.45 s at degree 3, kernel decision
        // 95901). A machine fast enough to finish first refuses it as too complex, as without a limit
        var (sections, rails) = IndependentSplines();
        var watch = Stopwatch.StartNew();
        Result<NetworkSurface>? made = null;
        using (Kerf.Cancellation.Within(TimeSpan.FromMilliseconds(100)))
        {
            try
            {
                made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions());
            }
            catch (TimeLimitExceededException stopped)
            {
                Assert.Equal(TimeSpan.FromMilliseconds(100), stopped.Limit);
            }
        }
        watch.Stop();
        output.WriteLine($"{watch.ElapsedMilliseconds} ms: {(made is { } m ? string.Join("; ", m.Diagnostics) : "stopped")}");
        if (made is { } finished)
            Assert.Equal(ModelingDiagnostics.NetworkTooComplex, finished.Diagnostics.First(d => d.IsError).Code);
        Assert.True(watch.Elapsed < LoadFactor.Stretched(TimeSpan.FromSeconds(5)), $"took {watch.Elapsed.TotalSeconds:F1} s");
    }

    [Fact]
    public void A_network_of_independent_splines_is_built_at_their_degree_and_its_proof_hears_a_time_limit()
    {
        // Kernel decision 95901: 8 x 8 cubic splines through 29 points each, no two sharing their knots, went rational of
        // degree 9 (1604 x 1576 poles, about 2.5 million, refused; the kernel took 9.9 s to build it); the kernel's Gordon
        // surface is now polynomial of degree 3, 242 x 238 poles, in about 0.6 s. The proof that it neither folds nor crosses itself is the long part (its
        // work limit is reached, about 3 s): its cut into Bezier patches, one knot at a time, took over 2 s without hearing
        // a cancellation, so a time limit passed there was overrun by seconds (decision 95902); it now stops within a knot
        var (sections, rails) = IndependentSplines(29);
        static Curve3D Trimmed(Edge e) => e.TryGetCurve(out var c, out var r) ? new TrimmedCurve3D(c!, r.Minimum, r.Maximum) : throw new InvalidOperationException();
        var watch = Stopwatch.StartNew();
        var gordon = Surfaces.Gordon([.. sections.Select(Trimmed)], [.. rails.Select(Trimmed)], 1e-5);
        output.WriteLine($"kernel Gordon: {watch.ElapsedMilliseconds} ms");
        Assert.True(gordon.IsSuccess, string.Join("; ", gordon.Diagnostics));
        var surface = gordon.Value.Surface;
        output.WriteLine($"{surface.ControlPoints.RowCount} x {surface.ControlPoints.ColumnCount} poles of degree {surface.UDegree} x {surface.VDegree}, rational {surface.IsURational || surface.IsVRational}");
        Assert.False(surface.IsURational || surface.IsVRational);
        Assert.Equal((3, 3), (surface.UDegree, surface.VDegree));
        Assert.Equal((242, 238), (surface.ControlPoints.RowCount, surface.ControlPoints.ColumnCount));
        // As near its curves as they let it be: the splines cross each other only within 5.9e-7 (the contact gap), and a
        // section and a rail, measured here at 6 points each, are as near as that (5.6e-7, the same as at degree 9 before;
        // projecting onto the old surface took a hundred times as long)
        var face = ShapeFactory.FromSurface(surface, checkResult: false).Value;
        Assert.True(gordon.Value.ContactGap < 1e-6, $"{gordon.Value.ContactGap}");
        foreach (var edge in new[] { sections[2], rails[5] })
        {
            var curve = edge.ToCurve();
            double off = 0;
            for (int k = 0; k <= 5; k++)
                off = Math.Max(off, face.DistanceTo(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 5)));
            output.WriteLine($"a curve from the surface: {off:G3}");
            Assert.True(off <= gordon.Value.ContactGap + 1e-12, $"{off}");
        }
        using var limit = new SoonCancelled(TimeSpan.FromMilliseconds(50));
        // A cancelled proof throws (kernel decision 97501), never "not proved", which a host would keep
        Assert.ThrowsAny<OperationCanceledException>(() => Surfaces.Folds(surface, surface.Bounds, limit.Token));
        var since = limit.Since;
        output.WriteLine($"proof cancelled at 50 ms: back {since.TotalMilliseconds:F0} ms after");
        // Before, 2.2 to 2.8 s idle (the cut, unheard); now about 10 ms
        Assert.True(since < LoadFactor.Stretched(TimeSpan.FromSeconds(1)), $"took {since.TotalSeconds:F2} s");
    }

    // A clamped cubic with uniform interior knots, its poles at the Greville abscissae of a function linear along the curve
    private static BSplineCurve3D Uniform(Func<double, Point3D> at, int interior, int degree = 3)
    {
        int n = interior + degree + 1;
        var knots = Enumerable.Range(0, interior + 2).Select(k => (double)k / (interior + 1)).ToArray();
        var mults = Enumerable.Range(0, interior + 2).Select(k => k == 0 || k == interior + 1 ? degree + 1 : 1).ToArray();
        double Flat(int idx) => idx <= degree ? 0 : idx >= n ? 1 : (double)(idx - degree) / (interior + 1);
        var poles = Enumerable.Range(0, n).Select(i => at(Enumerable.Range(1, degree).Sum(j => Flat(i + j)) / degree)).ToArray();
        return new BSplineCurve3D(poles, knots, mults, degree);
    }

    [Theory]
    [InlineData(150)]
    [InlineData(120)]
    public void A_network_of_cubics_sharing_many_knots_builds(int interior)
    {
        // 3 x 3 cubics with the same uniform knots on z = 0.05 x y: the kernel keeps degree 3 (about 23,700 poles at 150),
        // where the old estimate assumed degree 9 and refused it (1.1 million). The surface is z = 0.05 x y, measured here
        var s = Enumerable.Range(0, 3).Select(i => Uniform(t => P(10 * t, 5.0 * i, 0.05 * (10 * t) * (5.0 * i)), interior)).ToList();
        var r = Enumerable.Range(0, 3).Select(j => Uniform(t => P(5.0 * j, 10 * t, 0.05 * (5.0 * j) * (10 * t)), interior)).ToList();
        var made = NetworkSurface.Make(Shapes(s.Select(c => ShapeFactory.FromCurve(c).Value)), Shapes(r.Select(c => ShapeFactory.FromCurve(c).Value)));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.True(made.Value.Report.PoleCount < 250_000);
        var face = made.Value.Faces().Single();
        double off = 0;
        for (int i = 0; i <= 10; i++)
            for (int j = 0; j <= 10; j++)
                off = Math.Max(off, face.DistanceTo(P(i, j, 0.05 * i * j)));
        output.WriteLine($"{made.Value.Report.PoleCount} poles; from z = 0.05 x y {off:G3}");
        Assert.True(off < 1e-6, $"{off}");
    }

    [Fact]
    public void A_two_by_two_network_tangent_to_its_faces_is_the_patch_of_its_loop()
    {
        // No inner curves: the fill holds none (it measured an empty list before, NBT review), so it is the G1 patch
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var made = NetworkSurface.Make([hole[0], hole[2]], [hole[3], hole[1]], new NetworkSurfaceOptions { TangentTo = [.. faces] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var patch = Patch.Make(hole.Select(e => (IShape)e), new PatchOptions { TangentTo = [.. faces] });
        Assert.True(patch.IsSuccess, string.Join("; ", patch.Diagnostics));
        Assert.True(made.Value.Report.TangentAngle is { } angle && angle.Degrees <= 0.01, $"{made.Value.Report.TangentAngle}");
        Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
        // The two surfaces agree inside: points of the patch over the hole's plan grid, from the network's face
        var face = made.Value.Faces().Single();
        var patched = patch.Value.Faces().Single();
        double apart = 0;
        for (int i = 1; i < 8; i++)
            for (int j = 1; j < 8; j++)
            {
                var x = X(i / 8.0, j / 8.0);
                var on = P(x.X, x.Y, 0.05 * x.X * x.X + 0.02 * x.Y * x.Y);
                apart = Math.Max(apart, Math.Abs(face.DistanceTo(on) - patched.DistanceTo(on)));
            }
        output.WriteLine($"apart {apart:G3}; {made.Value.Report.PoleCount} poles");
        Assert.True(apart < 1e-3, $"{apart}");
    }
}
