// Patch's measures (decision 3318, measured on every knot span since lane PTB): a narrow tooth of a few short knot spans on
// a boundary edge or an inner curve the fill passes through, set between the even samples the measures once took, must be
// stated truly (the figure no smaller than the distance measured here, densely across the tooth) or refused; and loops
// with no such feature are still accepted as before. Each figure checked here against an independent dense measure.
using Kerf.Construction;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Tests.Objects.PatchCurvatureTests;

namespace Kerf.Modeling.Tests.Objects;

public class PatchMeasureTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static IShape[] Shapes(IEnumerable<Edge> edges) => [.. edges.Select(e => (IShape)e)];

    // Between the even samples once taken: 128 over a measure's [0, 1], 512 held along an inner curve
    private const double Between = 274.5 / 512;

    /// <summary>
    /// The quadratic Bézier curve (p0, p1, p2) over [0, 1] written exactly as a cubic B-spline whose knots are a quarter's
    /// and seven a width e apart about s0 (its poles the cubic blossom of the quadratic's), then the pole nearest s0 moved by
    /// lift: a tooth about 4 e wide, with lift's direction and roughly two thirds of its size, the curve exact elsewhere.
    /// </summary>
    internal static BSplineCurve3D Toothed(Point3D p0, Point3D p1, Point3D p2, double s0, double e, Vector3D lift)
    {
        double[] knots = [.. new[] { 0.0, 0.25, 0.5, 0.75, 1 }.Where(k => k == 0 || k == 1 || Math.Abs(k - s0) > 4 * e)
                                .Concat(Enumerable.Range(-3, 7).Select(k => s0 + k * e)).Order()];
        double[] full = [0, 0, 0, .. knots, 1, 1, 1];
        Point3D Q(double a, double b)
        {
            double w0 = (1 - a) * (1 - b), w1 = (1 - a) * b + a * (1 - b), w2 = a * b;
            return P(w0 * p0.X + w1 * p1.X + w2 * p2.X, w0 * p0.Y + w1 * p1.Y + w2 * p2.Y, w0 * p0.Z + w1 * p1.Z + w2 * p2.Z);
        }
        var poles = new Point3D[knots.Length + 2];
        for (int i = 0; i < poles.Length; i++)
        {
            double t1 = full[i + 1], t2 = full[i + 2], t3 = full[i + 3];
            Point3D a = Q(t1, t2), b = Q(t1, t3), c = Q(t2, t3);
            poles[i] = P((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
        }
        int lifted = Enumerable.Range(0, poles.Length).MinBy(i => Math.Abs((full[i + 1] + full[i + 2] + full[i + 3]) / 3 - s0));
        poles[lifted] = poles[lifted] + lift;
        int[] multiplicities = [.. knots.Select((_, k) => k == 0 || k == knots.Length - 1 ? 4 : 1)];
        return new BSplineCurve3D(poles, knots, multiplicities, 3);
    }

    // The straight segment from a to b as a toothed cubic (the Bézier's middle pole at the middle)
    internal static BSplineCurve3D ToothedLine(Point3D a, Point3D b, double s0, double e, Vector3D lift) =>
        Toothed(a, P(0.5 * (a.X + b.X), 0.5 * (a.Y + b.Y), 0.5 * (a.Z + b.Z)), b, s0, e, lift);

    // The curve's parameters measured here: 64 a knot span over its range, and 4,001 across the tooth (12 e about s0)
    private static IEnumerable<double> Dense(BSplineCurve3D curve, double s0, double e)
    {
        var knots = curve.Knots.ToArray();
        for (int k = 0; k + 1 < knots.Length; k++)
            for (int g = 0; g < 64; g++)
                yield return knots[k] + (knots[k + 1] - knots[k]) * g / 64;
        yield return knots[^1];
        for (int k = 0; k <= 4000; k++)
            yield return Math.Clamp(s0 - 6 * e + 12 * e * k / 4000, 0, 1);
    }

    // The largest distance from a face of a curve's points at the parameters given. A point is no farther from the face than
    // any other point's distance from it and the way between the two, so one that can't be the farthest isn't asked, the
    // farthest that may be next
    private static double Largest(IEnumerable<double> at, BSplineCurve3D curve, Func<Point3D, double> distance)
    {
        var points = at.Select(curve.Evaluate).ToArray();
        // Choosing the next goes over them all, so many points, near a face quickly asked, are simply all asked
        if (points.Length > 10000)
            return points.Max(distance);
        var most = new double[points.Length];
        Array.Fill(most, double.PositiveInfinity);
        double largest = 0;
        for (int next = 0; most[next] > largest; next = Array.IndexOf(most, most.Max()))
        {
            double here = distance(points[next]);
            largest = Math.Max(largest, here);
            for (int i = 0; i < points.Length; i++)
                most[i] = Math.Min(most[i], here + points[i].DistanceTo(points[next]));
        }
        return largest;
    }

    // ---- Inner curves of a network made tangent at its boundary (the fill through them) ----

    public static TheoryData<double, double, double> InnerTeeth => new()
    {
        // width e, height h, where s0
        { 1e-4, 0.002, Between },
        { 3e-5, 0.0005, 0.9 + 0.5 / 512 },
        // The near side: the same knots with no tooth, and a tooth a fifth of the tolerance (2.7e-5 here): built, stated truly
        { 1e-4, 0, Between },
        { 1e-4, 8e-6, Between },
    };

    [Theory]
    [MemberData(nameof(InnerTeeth))]
    public void A_tooth_on_an_inner_curve_is_stated_truly_or_refused(double e, double h, double s0)
    {
        const double a = 0.05, b = 0.02;
        var (faces, hole, sections, rails) = NetworkBoundaryTests.Network(3, a, b);
        // Section 2 (t = 1/3), toothed up by h
        var plain = sections[1].ToCurve();
        Assert.True(plain.TryGetBSpline(out var bs));
        var curve = Toothed(bs!.ControlPoints[0], bs.ControlPoints[1], bs.ControlPoints[2], s0, e, new Vector3D(0, 0, h));
        sections[1] = ShapeFactory.FromCurve(curve).Value;
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { TangentTo = [.. faces] });
        if (!made.IsSuccess)
        {
            // Refused, as off the toothed curve by about the tooth's height (two thirds of the lift), never built off it
            output.WriteLine("refused: " + string.Join("; ", made.Diagnostics));
            var error = made.Diagnostics.First(d => d.IsError);
            Assert.Equal(ModelingDiagnostics.NetworkInexact, error.Code);
            Assert.True(error.TryGetValue("deviation", out var deviation) && deviation >= 0.25 * h, $"{deviation}");
            Assert.True(h > 2.7e-5, "a tooth within the tolerance is refused");
            return;
        }
        var face = made.Value.Faces().Single();
        double here = Largest(Dense(curve, s0, e), curve, p => face.DistanceTo(p));
        var stated = made.Value.Report.Sections[1].Deviation.Value;
        output.WriteLine(FormattableString.Invariant($"e {e}, h {h}, s0 {s0}: built, stated {stated:G4} (all {made.Value.Report.Deviation.Value:G4}, T {made.Value.Report.AppliedTolerance.Value:G3}), here {here:G4}"));
        Assert.True(here <= stated * (1 + 1e-6) + 1e-12, $"{here} against the stated {stated}");
        Assert.True(stated <= made.Value.Report.AppliedTolerance.Value);
    }

    // ---- A boundary edge with a tooth: a five-sided loop in z = 0 (the variational fill), one side toothed in z ----

    private static List<Edge> Pentagon(Func<Point3D, Point3D, Edge?> side0)
    {
        var corners = Enumerable.Range(0, 5).Select(i => P(Math.Cos(0.3 + 2 * Math.PI * i / 5), Math.Sin(0.3 + 2 * Math.PI * i / 5), 0)).ToList();
        return [.. Enumerable.Range(0, 5).Select(i => i == 0 && side0(corners[0], corners[1]) is { } toothed ? toothed : ShapeFactory.Line(corners[i], corners[(i + 1) % 5]).Value)];
    }

    public static TheoryData<double, double, double> BoundaryTeeth => new()
    {
        { 1e-4, 0.002, 68.5 / 128 },
        { 1e-4, 0.0005, 68.5 / 128 },
        { 3e-5, 0.002, 68.5 / 128 },
        { 1e-4, 0.002, 4.5 / 128 },
        { 1e-4, 0.002, 1 - 1.5 / 128 },
        // The near side: no tooth, and one a fifth of the tolerance (2.6e-5 here)
        { 1e-4, 0, 68.5 / 128 },
        { 1e-4, 8e-6, 68.5 / 128 },
    };

    [Theory]
    [MemberData(nameof(BoundaryTeeth))]
    public void A_tooth_on_a_boundary_edge_is_stated_truly_or_refused(double e, double h, double s0)
    {
        BSplineCurve3D? curve = null;
        var loop = Pentagon((p, q) => ShapeFactory.FromCurve(curve = ToothedLine(p, q, s0, e, new Vector3D(0, 0, h))).Value);
        var made = Patch.Make(Shapes(loop));
        if (!made.IsSuccess)
        {
            output.WriteLine("refused: " + string.Join("; ", made.Diagnostics));
            var error = made.Diagnostics.First(d => d.IsError);
            // Loud, with about the tooth's height (two thirds of the lift): the tip, not the flank the surface's points
            // nearest the edge see (review 2)
            Assert.Equal(ModelingDiagnostics.PatchInexact, error.Code);
            Assert.True(error.TryGetValue("deviation", out var deviation) && deviation >= 0.25 * h, $"{deviation}");
            Assert.True(h > 2.6e-5, "a tooth within the tolerance is refused");
            return;
        }
        var patch = made.Value;
        var face = patch.Faces().Single();
        // The tooth's points from the face's surface (untrimmed: the edge itself is the face's)
        double here = Largest(Dense(curve!, s0, e), curve!, p => face.ParametersOf(p).Gap);
        var stated = patch.Report.Edges[0].Deviation.Value;
        output.WriteLine(FormattableString.Invariant($"e {e}, h {h}, s0 {s0}: {patch.Report.Construction}, stated {stated:G4} (T {patch.Report.AppliedTolerance.Value:G3}), here {here:G4}"));
        Assert.True(here <= stated * (1 + 1e-6) + 1e-12, $"{here} against the stated {stated}");
        Assert.True(stated <= patch.Report.AppliedTolerance.Value);
    }

    // ---- Many spans: the cost, and no false refusal ----

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.002)]
    public void A_boundary_edge_of_two_thousand_spans_is_measured_on_each(double h)
    {
        // A side written as a cubic of 2,000 even spans (exactly straight), one pole beside 0.5341 lifted by h: every span is
        // sampled (about 18,000 points a measure), the straight side built within the tolerance in bounded time, the
        // toothed one refused or stated truly
        BSplineCurve3D? curve = null;
        var loop = Pentagon((p, q) =>
        {
            const int spans = 2000;
            double[] knots = [.. Enumerable.Range(0, spans + 1).Select(k => (double)k / spans)];
            double[] full = [0, 0, 0, .. knots, 1, 1, 1];
            var poles = Enumerable.Range(0, spans + 3).Select(i =>
            {
                double g = (full[i + 1] + full[i + 2] + full[i + 3]) / 3;
                return P(p.X + g * (q.X - p.X), p.Y + g * (q.Y - p.Y), (Math.Abs(g - 0.5341) < 0.6 / spans ? h : 0));
            }).ToArray();
            int[] multiplicities = [.. knots.Select((_, k) => k == 0 || k == spans ? 4 : 1)];
            curve = new BSplineCurve3D(poles, knots, multiplicities, 3);
            return ShapeFactory.FromCurve(curve).Value;
        });
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var made = Patch.Make(Shapes(loop));
        watch.Stop();
        output.WriteLine(FormattableString.Invariant($"h {h}: {watch.ElapsedMilliseconds} ms, {(made.IsSuccess ? $"{made.Value.Report.Construction}, stated {made.Value.Report.Edges[0].Deviation.Value:G4}" : string.Join("; ", made.Diagnostics.Select(d => d.Code)))}"));
        if (h == 0)
        {
            Assert.True(made.IsSuccess);
            Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
            return;
        }
        if (!made.IsSuccess)
        {
            var error = made.Diagnostics.First(d => d.IsError);
            Assert.Equal(ModelingDiagnostics.PatchInexact, error.Code);
            Assert.True(error.TryGetValue("deviation", out var deviation) && error.TryGetValue("tolerance", out var tolerance) && deviation > tolerance, $"{deviation}");
            return;
        }
        var face = made.Value.Faces().Single();
        double here = Enumerable.Range(0, 40001).Max(k => face.ParametersOf(curve!.Evaluate(0.52 + 0.03 * k / 40000)).Gap);
        Assert.True(here <= made.Value.Report.Edges[0].Deviation.Value * (1 + 1e-6) + 1e-12, $"{here} against {made.Value.Report.Edges[0].Deviation.Value}");
    }

    // ---- Review 2: a tolerance the tooth's flank passes, and a rational span whose weights crowd its parameter ----

    // Refused past the tolerance with the error's own figure no less than `least`; or built, the figure stated no less than
    // the curve's largest gap from the face's untrimmed surface, measured here at the parameters given
    private void StatedOrRefused(Result<Patch> made, BSplineCurve3D curve, IEnumerable<double> at, double least, string name)
    {
        if (!made.IsSuccess)
        {
            var error = made.Diagnostics.First(d => d.IsError);
            output.WriteLine(FormattableString.Invariant($"{name}: refused, {error.Code} {(error.TryGetValue("deviation", out var v) ? v : double.NaN):G4}"));
            // Loud either way; refused as inexact, with the figure. (Weights up to 1e9 the fill can't build at all,
            // patch-failed; the polynomial tooth's C0 corners the loop check takes for a crossing, patch-loop-crosses)
            if (error.Code != ModelingDiagnostics.PatchInexact)
                return;
            Assert.True(error.TryGetValue("deviation", out var deviation) && error.TryGetValue("tolerance", out var tolerance) && deviation > tolerance && deviation >= least,
                        $"{deviation} against {least}");
            return;
        }
        var face = made.Value.Faces().Single();
        double here = Largest(at, curve, p => face.ParametersOf(p).Gap);
        double stated = made.Value.Report.Edges[0].Deviation.Value;
        output.WriteLine(FormattableString.Invariant($"{name}: {made.Value.Report.Construction}, stated {stated:G4} (T {made.Value.Report.AppliedTolerance.Value:G3}), here {here:G4}"));
        Assert.True(here <= stated * (1 + 1e-6) + 1e-12, $"{here} against the stated {stated}");
    }

    [Theory]
    [InlineData(1e-3, 0.002)]
    [InlineData(1e-3, 0.0012)]
    [InlineData(1e-3, 0.0005)]
    [InlineData(1e-6, 0.002)]
    [InlineData(1e-6, 2e-7)]
    public void A_tooth_is_stated_by_its_tip_at_any_tolerance(double tolerance, double h)
    {
        // Review 2's first: at 1e-3 the fill passed within the tolerance of the tooth's flanks, and the surface's points
        // measured to the edge's nearest points stated 4.9e-4 where the tooth's tip is 1.33e-3 off
        const double e = 1e-4, s0 = 68.5 / 128;
        BSplineCurve3D? curve = null;
        var loop = Pentagon((p, q) => ShapeFactory.FromCurve(curve = ToothedLine(p, q, s0, e, new Vector3D(0, 0, h))).Value);
        var made = Patch.Make(Shapes(loop), new PatchOptions { Tolerance = tolerance });
        StatedOrRefused(made, curve!, Dense(curve!, s0, e), Math.Min(0.25 * h, tolerance), FormattableString.Invariant($"T {tolerance}, h {h}"));
    }

    // A straight side with one cubic span as a tooth of width w along it, centered at the side's middle, its poles' heights
    // (0, H/3, -H, 0), joined C0 to straight pieces either side; the tooth's weights 1e3 rho^i (a Möbius warp: the same
    // shape, its parameter crowded toward the span's start, the deep hump in the last thousandth of it at rho 1e-2)
    internal static BSplineCurve3D Warped(Point3D a, Point3D b, double w, double h, double rho)
    {
        var d = b - a;
        double length = d.Magnitude;
        var dir = d * (1 / length);
        var up = new Vector3D(0, 0, 1);
        var t0 = a + dir * (0.5 * length - 0.5 * w);
        var t1 = t0 + dir * w;
        double[] z = [0, h / 3, -h, 0];
        var poles = new List<Point3D>();
        for (int i = 0; i < 4; i++)
            poles.Add(a + (t0 - a) * (i / 3.0));
        for (int i = 1; i < 4; i++)
            poles.Add(t0 + dir * (w * i / 3) + up * z[i]);
        for (int i = 1; i < 4; i++)
            poles.Add(t1 + (b - t1) * (i / 3.0));
        double w0 = 1e3, r3 = rho * rho * rho;
        double[] weights = [w0, w0, w0, w0, w0 * rho, w0 * rho * rho, w0 * r3, w0 * r3, w0 * r3, w0 * r3];
        return new BSplineCurve3D([.. poles], [0, 0.45, 0.55, 1], [4, 3, 3, 4], 3, weights: rho == 1 ? [] : weights);
    }

    [Theory]
    [InlineData(4e-5, 2e-4, 1e-2)]
    [InlineData(4e-4, 2e-4, 1e-2)]
    [InlineData(4e-5, 2e-4, 1e-1)]
    [InlineData(4e-5, 2e-4, 1e-3)]
    [InlineData(4e-5, 2e-4, 1e2)]
    [InlineData(4e-5, 2e-4, 1)]
    [InlineData(4e-5, 5e-6, 1e-2)]
    public void A_rational_span_crowding_its_parameter_is_measured_through(double w, double h, double rho)
    {
        // Review 2's second: even points in the tooth's span's parameter all fell before its deep hump (7.6e-5 off), and
        // the plate was built stating 1.2e-5. Measured here at 200,001 points of the span (the hump in its last thousandth
        // takes some 200), and on a span's every 1/1,000,000 near its ends too
        BSplineCurve3D? curve = null;
        var loop = Pentagon((p, q) => ShapeFactory.FromCurve(curve = Warped(p, q, w, h, rho)).Value);
        var made = Patch.Make(Shapes(loop));
        IEnumerable<double> At()
        {
            for (int k = 0; k <= 200000; k++)
                yield return 0.45 + 0.1 * k / 200000;
            for (int k = 0; k <= 2000; k++)
            {
                yield return 0.45 + 1e-4 * k / 2000;
                yield return 0.55 - 1e-4 * k / 2000;
            }
        }
        // The hump's height: the deep one, 0.38 H or so (refused figures no less than a quarter of it)
        StatedOrRefused(made, curve!, At(), h > 1e-4 ? 0.05 * h : 0, FormattableString.Invariant($"w {w}, H {h}, rho {rho}"));
    }

    [Fact]
    public void A_measure_of_many_spans_honors_cancellation()
    {
        // Review 2: a wavy side of 2,000 spans the patch can't follow (each pole 1e-3 up or down), cancelled after 2 s:
        // every loop over its spans checks the caller's cancellation, so it stops soon after
        var loop = Pentagon((p, q) =>
        {
            const int spans = 2000;
            double[] knots = [.. Enumerable.Range(0, spans + 1).Select(k => (double)k / spans)];
            double[] full = [0, 0, 0, .. knots, 1, 1, 1];
            var poles = Enumerable.Range(0, spans + 3).Select(i =>
            {
                double g = (full[i + 1] + full[i + 2] + full[i + 3]) / 3;
                return P(p.X + g * (q.X - p.X), p.Y + g * (q.Y - p.Y), i == 0 || i == spans + 2 ? 0 : (i % 2 == 0 ? 1e-3 : -1e-3));
            }).ToArray();
            int[] multiplicities = [.. knots.Select((_, k) => k == 0 || k == spans ? 4 : 1)];
            return ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, 3)).Value;
        });
        using var cancel = new SoonCancelled(TimeSpan.FromSeconds(2));
        Exception? thrown = null;
        try
        {
            using (Cancellation.Use(cancel.Token))
                Patch.Make(Shapes(loop));
        }
        catch (OperationCanceledException x)
        {
            thrown = x;
        }
        var since = cancel.Since;
        output.WriteLine(FormattableString.Invariant($"stopped {since.TotalSeconds:F1} s after the cancel"));
        Assert.NotNull(thrown);
        Assert.True(since < LoadFactor.Stretched(TimeSpan.FromSeconds(10)), $"{since.TotalSeconds}");
    }

    [Theory]
    [InlineData(false, 0.0)]
    [InlineData(true, 0.0)]
    [InlineData(true, 0.37)]
    public void A_rational_periodic_circle_bounds_a_patch(bool periodic, double turn)
    {
        // The full run's crash: a network tube's opening, a periodic rational B-spline, made non-periodic for its spans is
        // not clamped, which the decomposition then needed. A circle of radius 5 as a rational B-spline, periodic or not,
        // its seam turned: patched, a disk within the tolerance
        // The nine-pole quadratic circle (weights 1 and √2/2 at the square's corners), about (1, 2, 3), its seam turned
        double r = 5, h = Math.Sqrt(0.5);
        var poles = Enumerable.Range(0, 9).Select(k =>
        {
            double angle = turn + k * Math.PI / 4, reach = k % 2 == 0 ? r : r / h;
            return P(1 + reach * Math.Cos(angle), 2 + reach * Math.Sin(angle), 3);
        }).ToArray();
        double[] weights = [.. Enumerable.Range(0, 9).Select(k => k % 2 == 0 ? 1 : h)];
        var b = new BSplineCurve3D(poles, [0, 0.25, 0.5, 0.75, 1], [3, 2, 2, 2, 3], 2, weights: weights);
        var spline = periodic ? b.WithPeriodic() : b;
        var made = Patch.Make([ShapeFactory.FromCurve(spline).Value]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        output.WriteLine(FormattableString.Invariant($"periodic {spline.IsPeriodic}: {made.Value.Report.Construction}, {made.Value.Report.Deviation.Value:G3}, area {made.Value.Faces().Single().Area:G9}"));
        Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
        Assert.Equal(Math.PI * 25, made.Value.Faces().Single().Area, 6);
    }
}
