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
        double here = Dense(curve, s0, e).Max(s => face.DistanceTo(curve.Evaluate(s)));
        var stated = made.Value.Report.Sections[1].Deviation;
        output.WriteLine(FormattableString.Invariant($"e {e}, h {h}, s0 {s0}: built, stated {stated:G4} (all {made.Value.Report.Deviation:G4}, T {made.Value.Report.AppliedTolerance:G3}), here {here:G4}"));
        Assert.True(here <= stated * (1 + 1e-6) + 1e-12, $"{here} against the stated {stated}");
        Assert.True(stated <= made.Value.Report.AppliedTolerance);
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
            // Loud, past the tolerance: the first error may be the plate's, tried after the fill, which bends some way
            // toward the tooth (its own figure, measured as the fill's is)
            Assert.Equal(ModelingDiagnostics.PatchInexact, error.Code);
            Assert.True(error.TryGetValue("deviation", out var deviation) && error.TryGetValue("tolerance", out var tolerance) && deviation > tolerance, $"{deviation}");
            Assert.True(h > 2.6e-5, "a tooth within the tolerance is refused");
            return;
        }
        var patch = made.Value;
        var face = patch.Faces().Single();
        // The tooth's points from the face's surface (untrimmed: the edge itself is the face's)
        double here = Dense(curve!, s0, e).Max(s => face.ParametersOf(curve!.Evaluate(s)).Gap);
        var stated = patch.Report.Edges[0].Deviation;
        output.WriteLine(FormattableString.Invariant($"e {e}, h {h}, s0 {s0}: {patch.Report.Construction}, stated {stated:G4} (T {patch.Report.AppliedTolerance:G3}), here {here:G4}"));
        Assert.True(here <= stated * (1 + 1e-6) + 1e-12, $"{here} against the stated {stated}");
        Assert.True(stated <= patch.Report.AppliedTolerance);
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
        output.WriteLine(FormattableString.Invariant($"h {h}: {watch.ElapsedMilliseconds} ms, {(made.IsSuccess ? $"{made.Value.Report.Construction}, stated {made.Value.Report.Edges[0].Deviation:G4}" : string.Join("; ", made.Diagnostics.Select(d => d.Code)))}"));
        if (h == 0)
        {
            Assert.True(made.IsSuccess);
            Assert.True(made.Value.Report.Deviation <= made.Value.Report.AppliedTolerance);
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
        Assert.True(here <= made.Value.Report.Edges[0].Deviation * (1 + 1e-6) + 1e-12, $"{here} against {made.Value.Report.Edges[0].Deviation}");
    }
}
