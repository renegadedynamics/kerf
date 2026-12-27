// NetworkSurface fitted within its tolerance (NetworkFit.WithinTolerance, decisions 3543 to 3546): the surface small
// and quick, every figure the report gives checked here by the test's own measure, the refusals past the tolerance, and
// the checks of the exact surface (folds, order, the time limit) still applied.
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Healing;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

public class NetworkFitTests(ITestOutputHelper output)
{
    private static readonly NetworkSurfaceOptions Within = new() { Fit = NetworkFit.WithinTolerance };

    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Edge Spline(params Point3D[] points) => new Spline(points).Edges()[0];

    private static Edge Arc(Point3D a, Point3D m, Point3D b) => new ThreePointArc(a, m, b).Edges()[0];

    private static IShape[] Shapes(IEnumerable<Edge> edges) => [.. edges.Select(e => (IShape)e)];

    private static BSplineSurface SurfaceOf(NetworkSurface network)
    {
        Assert.True(network.Faces().Single().TryGetSurface(out var surface));
        return Assert.IsType<BSplineSurface>(surface);
    }

    private static IEnumerable<Point3D> Grid(NetworkSurface network, int n = 21)
    {
        var surface = network.Faces().Single().ToSurface().Value;
        var (u, v) = surface.Bounds;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                yield return surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / n, v.Minimum + (v.Maximum - v.Minimum) * j / n);
    }

    // How far the curves are from the face, measured here: each curve's points to the face, at 401 points a curve and,
    // for a B-spline, at every knot and four points between each two (so a feature of a few short spans is seen; 2,001
    // points a curve took the tests ten minutes and found the same figures)
    private static double Off(NetworkSurface network, IEnumerable<Edge> curves, int n = 400)
    {
        var face = network.Faces().Single();
        double largest = 0;
        foreach (var edge in curves)
        {
            var curve = edge.ToCurve();
            double first = curve.Range.Minimum, last = curve.Range.Maximum;
            var at = Enumerable.Range(0, n + 1).Select(k => first + (last - first) * k / n).ToList();
            if (curve.TryGetBSpline(out var spline) && spline is not null)
            {
                double[] knots = [first, .. spline.Knots.Where(k => k > first && k < last), last];
                for (int k = 0; k + 1 < knots.Length; k++)
                    for (int g = 1; g <= 4; g++)
                        at.Add(knots[k] + (knots[k + 1] - knots[k]) * g / 4);
            }
            foreach (double t in at)
                largest = Math.Max(largest, face.DistanceTo(curve.Evaluate(t)));
        }
        return largest;
    }

    private void Say(string name, NetworkSurface n)
    {
        var s = SurfaceOf(n);
        output.WriteLine(FormattableString.Invariant(
            $"{name}: exact {n.Report.Exact}, deviation {n.Report.Deviation.Value:G3}, tolerance {n.Report.AppliedTolerance.Value:G3}, poles {s.ControlPoints.RowCount} x {s.ControlPoints.ColumnCount} of degree {s.UDegree}, {s.VDegree}, ripple {n.Report.Ripple?.Value:G3}"));
    }

    private static NetworkSurface Built(Result<NetworkSurface> made)
    {
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.True(made.Value.Faces().Single().Validate().IsValid);
        return made.Value;
    }

    // Built fitted: not exact, warned of with the report's figure, within the tolerance, and no further from its curves by
    // the test's own measure than the report says
    private NetworkSurface Fitted(string name, List<Edge> sections, List<Edge> rails, NetworkSurfaceOptions? options = null)
    {
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), options ?? Within);
        var network = Built(made);
        Say(name, network);
        Assert.False(network.Report.Exact);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkApproximate);
        Assert.True(warning.TryGetValue("deviation", out var said) && said == network.Report.Deviation.Value);
        Assert.True(warning.TryGetValue("fit", out var fit) && fit == 1);
        Assert.True(network.Report.Deviation.Value <= network.Report.AppliedTolerance.Value);
        double off = Off(network, sections.Concat(rails));
        output.WriteLine(FormattableString.Invariant($"  measured here: {off:G3}"));
        Assert.True(off <= network.Report.Deviation.Value + 1e-9, $"{off} against the report's {network.Report.Deviation.Value}");
        Assert.All(network.Report.Sections.Concat(network.Report.Rails), c => Assert.True(c.Deviation.Value <= network.Report.Deviation.Value));
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(network.Faces().Single()).Value.Outcome);
        return network;
    }

    private static Diagnostic Refused(Result<NetworkSurface> made, DiagnosticCode code)
    {
        Assert.False(made.IsSuccess);
        return Assert.Single(made.Diagnostics, d => d.Code == code);
    }

    // The hull-like 6 x 6 network of the exact surface's speed test: splines through points of z = 2 sin(x/3) cos(y/4)
    private static Point3D H(double x, double y) => P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));

    private static (List<Edge> Sections, List<Edge> Rails) Hull()
    {
        double[] at = [0, 2, 4, 6, 8, 10];
        return ([.. at.Select(y => Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))]))],
                [.. at.Select(x => Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))]))]);
    }

#if DEBUG
    private const int DebugFactor = 6;
#else
    private const int DebugFactor = 1;
#endif

    [Fact]
    public void A_six_by_six_network_of_splines_fitted_is_small_quick_measured_and_near_the_exact_surface()
    {
        var (sections, rails) = Hull();
        var network = Fitted("6x6 splines, fitted", sections, rails);
        // Near the fitted curves' own poles: the exact surface is 60 x 60 of degree 6 (kernel decision 84101)
        var surface = SurfaceOf(network);
        Assert.Equal((3, 3), (surface.UDegree, surface.VDegree));
        Assert.True(surface.ControlPoints.RowCount <= 35 && surface.ControlPoints.ColumnCount <= 35, $"{surface.ControlPoints.RowCount} x {surface.ControlPoints.ColumnCount}");
        Assert.Equal(surface.ControlPoints.RowCount * surface.ControlPoints.ColumnCount, network.Report.PoleCount);
        // Against the exact surface, between the curves too: each fitted point's distance from the exact face
        var exact = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails))).Faces().Single();
        double apart = Grid(network, 16).Max(p => exact.DistanceTo(p));
        output.WriteLine(FormattableString.Invariant($"  from the exact surface, on a 17 x 17 grid: {apart:G3}"));
        Assert.True(apart <= 0.01, $"{apart}");
        // Speed: the least of five builds
        double ms = double.MaxValue;
        for (int k = 0; k < 5; k++)
        {
            var one = Stopwatch.StartNew();
            Built(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within));
            ms = Math.Min(ms, one.Elapsed.TotalMilliseconds);
        }
        output.WriteLine(FormattableString.Invariant($"  {ms:F1} ms a network at best"));
        // About 50 ms in Release (on a busy machine) against the exact surface's 900 or more: the bound guards the order of magnitude
        Assert.True(ms < 300 * DebugFactor * LoadFactor.Now(), $"{ms} ms at best");
    }

    [Fact]
    public void The_same_curves_give_the_same_surface_every_time()
    {
        var (sections, rails) = Hull();
        var a = SurfaceOf(Built(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within)));
        var b = SurfaceOf(Built(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within)));
        Assert.Equal(a.ControlPoints.Values.ToArray(), b.ControlPoints.Values.ToArray());
        Assert.Equal(a.UKnots, b.UKnots);
        Assert.Equal(a.VKnots, b.VKnots);
    }

    [Theory]
    [InlineData(2, 2)]
    [InlineData(4, 3)]
    [InlineData(6, 6)]
    [InlineData(2, 9)]
    public void A_grid_of_lines_fitted_is_the_bilinear_saddle_on_the_fewest_poles(int n, int m)
    {
        var sections = Enumerable.Range(0, n).Select(i => 10.0 * i / (n - 1)).Select(y => Line(P(0, y, 0), P(10, y, y))).ToList();
        var rails = Enumerable.Range(0, m).Select(j => 10.0 * j / (m - 1)).Select(x => Line(P(x, 0, 0), P(x, 10, x))).ToList();
        var network = Fitted($"saddle {n}x{m}, fitted", sections, rails);
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(p.Z - p.X * p.Y / 10) <= 1e-9, $"{p}: z {p.Z} against {p.X * p.Y / 10}");
        Assert.True(network.Report.Deviation.Value <= 1e-9);
        // Lines fit on the blending functions' own knots: one span up to four curves across, one more for each after
        var surface = SurfaceOf(network);
        Assert.Equal((Math.Max(4, m), Math.Max(4, n)), (surface.ControlPoints.RowCount, surface.ControlPoints.ColumnCount));
    }

    [Fact]
    public void Curves_in_any_order_and_either_way_round_fit_the_same_surface_and_are_numbered_back()
    {
        var (sections, rails) = Hull();
        var plain = Fitted("hull", sections, rails);
        List<Edge> s = [sections[2], sections[5], Spline([.. Enumerable.Range(0, 11).Select(k => H(10 - k, 0))]), sections[3], sections[1], sections[4]];
        List<Edge> r = [Spline([.. Enumerable.Range(0, 11).Select(k => H(10, 10 - k))]), rails[0], rails[3], rails[1], rails[4], rails[2]];
        var mixed = Fitted("hull, shuffled and reversed", s, r);
        var face = plain.Faces().Single();
        double apart = Grid(mixed, 16).Max(p => face.DistanceTo(p));
        output.WriteLine(FormattableString.Invariant($"  shuffled against in order: {apart:G3}"));
        Assert.True(apart <= 2 * plain.Report.AppliedTolerance.Value, $"{apart}");
        var order = mixed.Report.Sections.Select(c => c.Order).ToArray();
        int[] byY = [2, 5, 0, 3, 1, 4];
        Assert.True(order.SequenceEqual(byY) || order.SequenceEqual(byY.Select(k => 5 - k)), string.Join(",", order));
        var railOrder = mixed.Report.Rails.Select(c => c.Order).ToArray();
        int[] byX = [5, 0, 3, 1, 4, 2];
        Assert.True(railOrder.SequenceEqual(byX) || railOrder.SequenceEqual(byX.Select(k => 5 - k)), string.Join(",", railOrder));
        Assert.Contains(mixed.Report.Sections, c => c.Reversed != mixed.Report.Sections[0].Reversed);
    }

    // The hull, each curve a spline through 25 points bunched its own way (toward one end or the other, by its power), so
    // the rails cross the sections at quite different fractions of each
    private static (List<Edge> Sections, List<Edge> Rails) Bunched(double[] powers)
    {
        static double Along(double t, double power) => power >= 1 ? Math.Pow(t, power) : 1 - Math.Pow(1 - t, 1 / power);
        double[] at = [0, 2, 4, 6, 8, 10];
        return ([.. at.Select((y, i) => Spline([.. Enumerable.Range(0, 25).Select(k => H(10 * Along(k / 24.0, powers[i]), y))]))],
                [.. at.Select((x, j) => Spline([.. Enumerable.Range(0, 25).Select(k => H(x, 10 * Along(k / 24.0, powers[5 - j])))]))]);
    }

    [Theory]
    [InlineData(new[] { 1, 1.25, 0.8, 1.4, 0.75, 1.15 })]
    [InlineData(new[] { 1, 1.6, 0.55, 2.2, 0.7, 1.3 })]
    public void Curves_parametrized_unevenly_and_each_its_own_way_are_fitted_through_shared_parameters(double[] powers)
    {
        // The maps that bring the crossings to shared parameters do real work here; bunched hardest, a spline's first
        // spans are a hundredth of its last
        var (sections, rails) = Bunched(powers);
        var network = Fitted($"hull, bunched {powers[3]}", sections, rails);
        // On its curves it is the hull to the splines' own accuracy; between them near it
        double hull = Grid(network, 20).Max(p => Math.Abs(p.Z - 2 * Math.Sin(p.X / 3) * Math.Cos(p.Y / 4)));
        output.WriteLine(FormattableString.Invariant($"  off z = 2 sin(x/3) cos(y/4): {hull:G3}"));
        Assert.True(hull < 0.05, $"{hull}");
    }

    [Fact]
    public void Arcs_are_fitted_like_any_other_curve_without_allowing_the_approximate_path()
    {
        // A quarter cylinder of radius 5: rational arcs and lines. Measured here against the cylinder itself
        var sections = Enumerable.Range(0, 3).Select(i => 5.0 * i)
            .Select(z => Arc(P(5, 0, z), P(5 * Math.Cos(Math.PI / 4), 5 * Math.Sin(Math.PI / 4), z), P(0, 5, z))).ToList();
        var rails = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j / 3)
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var network = Fitted("cylinder 3x4, fitted", sections, rails);
        double radius = Grid(network).Max(p => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5));
        output.WriteLine(FormattableString.Invariant($"  off radius 5: {radius:G3}"));
        Assert.True(radius <= network.Report.AppliedTolerance.Value, $"{radius}");
        Assert.Equal(Math.PI * 5 * 10 / 2, network.Faces().Single().Area, 3);

        // The sphere's great circles, which the exact construction misses by 0.0114 and refuses: fitted, within the tolerance
        const double r = 10;
        double[] at = [-1, -0.5, 0, 0.5, 1];
        Point3D On(double y, double z) { double l = Math.Sqrt(1 + y * y + z * z); return P(r / l, r * y / l, r * z / l); }
        var sphere = Fitted("sphere 5x5, fitted", [.. at.Select(t => Arc(On(-1, t), On(0, t), On(1, t)))], [.. at.Select(s => Arc(On(s, -1), On(s, 0), On(s, 1)))]);
        double off = Grid(sphere, 40).Max(p => Math.Abs(p.DistanceTo(Point3D.Origin) - r));
        output.WriteLine(FormattableString.Invariant($"  off the sphere between the curves: {off:G3}"));
        Assert.True(off < 0.01 * r);
    }

    [Fact]
    public void A_looser_tolerance_takes_fewer_poles_and_one_out_of_reach_is_refused_with_the_figure()
    {
        var (sections, rails) = Hull();
        var tight = Fitted("hull, default", sections, rails);
        var loose = Fitted("hull, 0.02", sections, rails, Within with { Tolerance = 0.02 });
        Assert.Equal(0.02, loose.Report.AppliedTolerance.Value);
        Assert.True(loose.Report.PoleCount < tight.Report.PoleCount, $"{loose.Report.PoleCount} against {tight.Report.PoleCount}");
        Assert.True(loose.Report.Deviation.Value > tight.Report.Deviation.Value);

        // 1e-12: no cubic on 128 spans is that near a spline of other knots; refused, never built, with the curve and figure
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within with { Tolerance = 1e-12 }), ModelingDiagnostics.NetworkInexact);
        output.WriteLine(error.Message);
        Assert.True(error.TryGetValue("fit", out var fit) && fit == 1);
        Assert.True(error.TryGetValue("deviation", out var deviation) && deviation > 0.25e-12);
        Assert.True(error.TryGetValue("tolerance", out var tolerance) && tolerance == 1e-12);
        Assert.True(error.TryGetValue("section", out var section) && section is >= 0 and < 6);
        // The figure checked here: the point given is on the section named, and the fit there is off by the figure at most
        // (the fitted curve isn't to hand, so only that the point is the curve's)
        Assert.True(error.TryGetValue("x", out var x));
        Assert.True(error.TryGetValue("y", out var y));
        Assert.True(error.TryGetValue("z", out var z));
        Assert.True(sections[(int)section].DistanceTo(P(x, y, z)) <= 1e-9);
    }

    // Issue 171's network: a car's body, eight sections of seven points over the roof from sill to sill, seven rails
    private static (List<Edge> Sections, List<Edge> Rails) Car(int count = 8)
    {
        double[][] stations = [[0, 28, 11, 29, 16, 20, 20.5, 21.5], [28, 36.5, 8, 38, 19, 27, 27.5, 26.5], [60, 37, 7, 38.5, 21, 28, 30.5, 31.5], [86, 37, 7, 38.5, 22, 25, 39, 42],
            [110, 37.5, 7, 39, 23, 24, 43, 46.5], [140, 38, 8, 40, 24, 26, 38, 41], [165, 37, 10, 39, 24, 28, 32.5, 34], [180, 34, 13, 36, 23, 27, 30, 31]];
        Point3D G(int i, int j)
        {
            var s = stations[i];
            double y = j < 3 ? -1 : 1;
            return (j < 3 ? j : 6 - j) switch { 0 => P(s[0], y * s[1], s[2]), 1 => P(s[0], y * s[3], s[4]), 2 => P(s[0], y * s[5], s[6]), _ => P(s[0], 0, s[7]) };
        }
        return ([.. Enumerable.Range(0, count).Select(i => Spline([.. Enumerable.Range(0, 7).Select(j => G(i, j))]))],
                [.. Enumerable.Range(0, 7).Select(j => Spline([.. Enumerable.Range(0, count).Select(i => G(i, j))]))]);
    }

    [Theory]
    [InlineData(null)]
    [InlineData(0.05)]
    [InlineData(0.005)]
    [InlineData(0.0005)]
    public void A_fit_is_refined_only_where_a_curve_needs_it_and_says_so_where_it_is_larger_than_the_exact_surface(double? tolerance)
    {
        // Every span was halved at once until the worst fitted: 10,873 poles at the default tolerance, where the surface
        // built exactly has 546 (decision 84104)
        var (sections, rails) = Car();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), Within with { Tolerance = tolerance });
        var network = Built(made);
        Say($"car, {tolerance}", network);
        Assert.True(network.Report.Deviation.Value <= network.Report.AppliedTolerance.Value);
        // Its figure is no less than the test's own measure of it
        double off = Off(network, sections.Concat(rails), 40);
        Assert.True(off <= network.Report.Deviation.Value + 1e-9, $"{off} against the report's {network.Report.Deviation.Value}");
        // The exact surface at its curves' own degree; smoothed between them, as it is here, it takes up to four times that
        var smooth = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        int exact = 546;
        Assert.InRange(smooth.Report.PoleCount, exact + 1, 4 * exact);
        var warning = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkApproximate);
        output.WriteLine(warning.Message);
        Assert.True(network.Report.PoleCount <= tolerance switch { 0.05 => 600, 0.005 => 2000, 0.0005 => 6000, _ => 2900 }, $"{network.Report.PoleCount}");
        bool isLarger = network.Report.PoleCount > exact;
        Assert.Equal(isLarger, warning.TryGetValue("exact", out double said) && said == exact);
        Assert.Equal(isLarger, warning.TryGetValue("poles", out double poles) && poles == network.Report.PoleCount);
        Assert.Equal(isLarger, warning.Message.Contains($"more than the {exact}"));
    }

    [Fact]
    public void A_fit_never_takes_more_poles_than_every_span_halved_alike_took()
    {
        // The front half of the same car, for which splitting at the curves' own knots does worse along the rails (14 spans
        // where 8 even ones fit): 1,054 poles by them alone, 737 before 0.14 by halving every span for both families, 682 now
        var (sections, rails) = Car(4);
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within));
        Say("nose", network);
        Assert.True(network.Report.PoleCount <= 700, $"{network.Report.PoleCount}");
        Assert.True(Off(network, sections.Concat(rails), 40) <= network.Report.Deviation.Value + 1e-9);
    }

    [Fact]
    public void A_tube_is_not_fitted_but_built_exactly_and_says_so()
    {
        var sections = new[] { 0.0, 4, 10 }.Select(z => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value).ToList();
        var rails = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j)
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), Within);
        var network = Built(made);
        Assert.True(network.Report.Exact);
        Assert.Empty(made.Diagnostics);
        Assert.True(network.Report.SectionsClosed);
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5) <= 1e-9, $"{p}");
    }

    [Fact]
    public void Sections_running_on_past_the_outermost_rails_are_covered_to_their_ends()
    {
        // Rails at x = 2, 5 and 8 across sections from x = 0 to 10: the surface runs the sections' whole length
        var sections = new[] { 0.0, 5, 10 }.Select(y => Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))])).ToList();
        var rails = new[] { 2.0, 5, 8 }.Select(x => Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))])).ToList();
        var network = Fitted("overhang", sections, rails);
        var xs = Grid(network).Select(p => p.X).ToList();
        Assert.True(xs.Min() <= 1e-6 && xs.Max() >= 10 - 1e-6, $"{xs.Min()} to {xs.Max()}");
    }

    // A cubic B-spline along y from x = 0 to 10 in z = 0 with six spans of length e about x0, its poles at their Greville
    // points (so it is the straight line) but one beside x0 lifted by h: a tooth a few e wide (the review's F1)
    private static Edge Toothed(double y, double x0, double e, double h) => ShapeFactory.FromCurve(ToothedCurve(y, x0, e, h)).Value;

    private static BSplineCurve3D ToothedCurve(double y, double x0, double e, double h, double weight = 1)
    {
        double[] knots = [.. new[] { 0.0, 2, 8, 10 }.Concat(Enumerable.Range(-3, 7).Select(k => x0 + k * e)).Order()];
        double[] full = [0, 0, 0, .. knots, 10, 10, 10];
        var poles = Enumerable.Range(0, knots.Length + 2).Select(a => P((full[a + 1] + full[a + 2] + full[a + 3]) / 3, y, 0)).ToArray();
        int lifted = Enumerable.Range(0, poles.Length).MinBy(a => Math.Abs(poles[a].X - x0));
        poles[lifted] = P(poles[lifted].X, y, h);
        int[] multiplicities = [.. knots.Select((_, k) => k == 0 || k == knots.Length - 1 ? 4 : 1)];
        // Rational where asked: the poles beside the tooth weighted, which sharpens or blunts it
        double[] weights = weight == 1 ? [] : [.. poles.Select((_, a) => Math.Abs(a - lifted) <= 1 ? weight : 1.0)];
        return new BSplineCurve3D(poles, knots, multiplicities, 3, weights: weights);
    }

    // How far the curve is from the face about the tooth, measured here: 4,001 points across 12 e
    private static double ToothOff(NetworkSurface network, Curve3D curve, double x0, double e)
    {
        var face = network.Faces().Single();
        // The curve's parameter is x to within the offset, so the stretch is found by x
        return Enumerable.Range(0, 4001).Max(k => face.DistanceTo(curve.Evaluate(x0 - 6 * e + 12 * e * k / 4000)));
    }

    public static TheoryData<string> Wrapped => ["offset 0.001", "offset 1", "trimmed", "offset of trimmed", "trimmed offset of trimmed", "rational 1e3", "rational 1e-3", "offset of rational", "near the end", "rail"];

    [Theory]
    [MemberData(nameof(Wrapped))]
    public void A_tooth_on_a_curve_that_is_not_a_plain_spline_is_measured_too(string kind)
    {
        // Review 2, F3: an offset curve of the toothed spline was sampled evenly and built with 5e-15 stated, 0.0067 off.
        // Every kind of curve that wraps a spline is measured on the spline's spans. Fitted at a tolerance that admits the
        // tooth, the figure stated is no less than the distance measured here about the tooth; at the default it is refused
        const double e = 0.0005;
        double x0 = kind == "near the end" ? 9.99 : 4.5317;
        var up = new Direction3D(0, 0, 1);
        Curve3D curve = kind switch
        {
            "offset 0.001" => new OffsetCurve3D(ToothedCurve(3.001, x0, e, 0.01), 0.001, up),
            "offset 1" => new OffsetCurve3D(ToothedCurve(4, x0, e, 0.01), 1, up),
            "trimmed" => new TrimmedCurve3D(ToothedCurve(3, x0, e, 0.01), 0, 10),
            "offset of trimmed" => new OffsetCurve3D(new TrimmedCurve3D(ToothedCurve(3.001, x0, e, 0.01), 0, 10), 0.001, up),
            "trimmed offset of trimmed" => new TrimmedCurve3D(new OffsetCurve3D(new TrimmedCurve3D(ToothedCurve(3.001, x0, e, 0.01), 0, 10), 0.001, up), 0, 10),
            "rational 1e3" => ToothedCurve(3, x0, e, 0.01, 1e3),
            "rational 1e-3" => ToothedCurve(3, x0, e, 0.01, 1e-3),
            "offset of rational" => new OffsetCurve3D(ToothedCurve(3.001, x0, e, 0.01, 30), 0.001, up),
            _ => ToothedCurve(3, x0, e, 0.01),
        };
        var toothed = ShapeFactory.FromCurve(curve).Value;
        // Where the curve given lies (an offset in the plane z = 0 moves it in y): its ends
        Point3D start = curve.Evaluate(0), end = curve.Evaluate(10);
        output.WriteLine(FormattableString.Invariant($"{kind}: from {start} to {end}"));
        List<Edge> sections = [Line(P(0, 0, 0), P(10, 0, 0)), toothed, Line(P(0, 6, 0), P(10, 6, 0)), Line(P(0, 10, 0), P(10, 10, 0))];
        var rails = new[] { 0.0, 3, 6, 10 }.Select(x => Line(P(x, 0, 0), P(x, 10, 0))).ToList();
        // As a rail in place of a section: the same network with its families given the other way round
        var (first, second) = kind == "rail" ? (rails, sections) : (sections, rails);
        var loose = NetworkSurface.Make(Shapes(first), Shapes(second), Within with { Tolerance = 0.05 });
        var network = Built(loose);
        double here = ToothOff(network, curve, x0, e);
        output.WriteLine(FormattableString.Invariant($"  at 0.05: stated {network.Report.Deviation.Value:G4}, about the tooth here {here:G4}"));
        Assert.True(here > 1e-4, $"the tooth isn't one: {here}");
        Assert.True(here <= network.Report.Deviation.Value * (1 + 1e-6) + 1e-12, $"{here} against the report's {network.Report.Deviation.Value}");
        var error = Refused(NetworkSurface.Make(Shapes(first), Shapes(second), Within), ModelingDiagnostics.NetworkInexact);
        Assert.True(error.TryGetValue("deviation", out var deviation) && deviation >= 0.5 * here, $"{deviation} against {here}");
        // Exactly: built through the tooth, or refused; never built off it
        var exact = NetworkSurface.Make(Shapes(first), Shapes(second));
        output.WriteLine($"  exact: {(exact.IsSuccess ? FormattableString.Invariant($"built, stated {exact.Value.Report.Deviation.Value:G3}, here {ToothOff(exact.Value, curve, x0, e):G3}") : string.Join("; ", exact.Diagnostics.Select(d => d.Code)))}");
        if (exact.IsSuccess)
            Assert.True(ToothOff(exact.Value, curve, x0, e) <= exact.Value.Report.Deviation.Value + 1e-9);
    }

    [Fact]
    public void Smooth_curves_that_wrap_others_still_fit_without_false_refusals()
    {
        // The near side of the F3 fix: offset and trimmed curves and arcs with no narrow feature fit as before
        var up = new Direction3D(0, 0, 1);
        static Edge Of(Curve3D c) => ShapeFactory.FromCurve(c).Value;
        Curve3D Wave(double y)
        {
            Assert.True(Spline([.. Enumerable.Range(0, 11).Select(k => P(k, y + 0.3 * Math.Sin(k / 2.0), 0))]).ToCurve().TryGetBSpline(out var b));
            return b!;
        }
        List<Edge> sections = [Of(Wave(0)), Of(new OffsetCurve3D(Wave(3), 0.2, up)), Of(new TrimmedCurve3D(new OffsetCurve3D(Wave(6), -0.1, up), 0, Wave(6).LastParameter)), Of(Wave(9))];
        // Rails through the sections' ends and middles, as splines
        var rails = new[] { 0.0, 0.5, 1 }.Select(f => Spline([.. sections.Select(s => s.ToCurve()).Select(c => c.Evaluate(c.Range.Minimum + f * (c.Range.Maximum - c.Range.Minimum)))])).ToList();
        Fitted("wrapped smooth curves", sections, rails);
    }

    [Theory]
    [InlineData(null)]
    [InlineData(0.05)]
    public void A_narrow_tooth_on_a_curve_given_is_measured_never_stepped_over(double? tolerance)
    {
        // Review F1: the tooth is 0.003 wide in a curve of 10 and 0.004 high (a pole lifted by 0.01), between the points
        // an even sampling takes. It was built with a deviation of 5e-15 stated and the face 67 times the tolerance from
        // the curve. Now every span of the curve given is measured: at the default tolerance it can't be fitted on 128
        // spans and is refused with the tooth's figure; where a tolerance given lets it through, the figure stated is no
        // less than the tooth's height measured here
        const double x0 = 4.5317;
        var toothed = Toothed(3, x0, 0.0005, 0.01);
        var curve = toothed.ToCurve();
        double height = Enumerable.Range(0, 2001).Max(k => Math.Abs(curve.Evaluate(x0 - 0.002 + 0.004 * k / 2000).Z));
        output.WriteLine(FormattableString.Invariant($"tooth: {height:G3} high"));
        Assert.True(height > 1e-3);
        List<Edge> sections = [Line(P(0, 0, 0), P(10, 0, 0)), toothed, Line(P(0, 6, 0), P(10, 6, 0)), Line(P(0, 10, 0), P(10, 10, 0))];
        var rails = new[] { 0.0, 3, 6, 10 }.Select(x => Line(P(x, 0, 0), P(x, 10, 0))).ToList();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), Within with { Tolerance = tolerance });
        if (tolerance is null)
        {
            var error = Refused(made, ModelingDiagnostics.NetworkInexact);
            output.WriteLine(error.Message);
            Assert.True(error.TryGetValue("section", out var section) && section == 1);
            Assert.True(error.TryGetValue("deviation", out var deviation) && deviation >= 0.5 * height, $"{deviation}");
            Assert.True(error.TryGetValue("x", out var x) && Math.Abs(x - x0) < 0.01, $"{x}");
            return;
        }
        var network = Built(made);
        Say("toothed, 0.05", network);
        double off = Off(network, sections);
        output.WriteLine(FormattableString.Invariant($"  measured here: {off:G3}"));
        Assert.True(off <= network.Report.Deviation.Value + 1e-9, $"{off} against the report's {network.Report.Deviation.Value}");
        Assert.True(network.Report.Sections[1].Deviation.Value >= 0.5 * height, $"{network.Report.Sections[1].Deviation.Value}");

        // The exact surface through it holds the tooth: its measure, on the same samples, is unchanged at rounding
        var exact = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Assert.True(exact.Report.Exact && exact.Report.Deviation.Value <= 1e-9 && Off(exact, sections) <= 1e-9, $"{exact.Report.Deviation.Value}");
    }

    // The spirals of NetworkSurfaceTests: two sections, each a spline round a spiral for a turn and a sixth (or to `to`),
    // and straight rails between them; f = 0.05 puts the second turn through the first a twentieth of the way across
    private static (List<Edge> Sections, List<Edge> Rails) Spirals(double to, double[] at, int lengthened = -1, double on = 0)
    {
        const double f = 0.05, ka = 2 * f, kb = 2 * (1 - f);
        Point3D A(double t) => P((10 + ka * t) * Math.Cos(t), (10 + ka * t) * Math.Sin(t), 0);
        Point3D B(double t) => P((30 - kb * t) * Math.Cos(t), (30 - kb * t) * Math.Sin(t), 10);
        Edge Rail(double t, double past)
        {
            var d = (B(t) - A(t)).Normalized();
            return Line(A(t), B(t) + past * d);
        }
        int n = (int)Math.Round(60 * to / (2 * Math.PI + 1));
        return ([Spline([.. Enumerable.Range(0, n + 1).Select(k => A(to * k / n))]), Spline([.. Enumerable.Range(0, n + 1).Select(k => B(to * k / n))])],
                [.. at.Select((t, j) => Rail(t, j == lengthened ? on : 0))]);
    }

    [Fact]
    public void A_sheet_crossing_itself_is_refused_fitted_as_the_exact_one_is_where_it_crosses()
    {
        // The second turn crosses the first near z = 10 f = 0.5, where no two curves meet: the proof finds it on the
        // fitted surface as on the exact one
        double end = 2 * Math.PI + 1;
        var (sections, rails) = Spirals(end, [0, 2.0, 3.5, 5.0, end]);
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails), Within), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        Assert.Contains("passes through itself", error.Message);
        Assert.True(error.TryGetValue("z", out var z) && Math.Abs(z - 0.5) < 0.1, $"{z}");

        // The same spirals short of the second turn (to t = 5) don't cross and fit
        var (ts, tr) = Spirals(5, [0, 2.0, 3.5, 5.0]);
        var first = Fitted("spirals, first turn", ts, tr);
        Assert.Equal([0, 1], first.Report.Sections.Select(c => c.Order).Order());

        // Review F2: one rail running on 2e-5 past the outer section, the others ending on it. Every rail's crossing is
        // within the tolerance of its end, so the surface ends on the section and the rail's 2e-5 is measured with the
        // rest (it was a sliver past the section, refused as a fold)
        var (ls, lr) = Spirals(5, [0, 2.0, 3.5, 5.0], lengthened: 1, on: 2e-5);
        var longer = Fitted("spirals, a rail 2e-5 long", ls, lr);
        Assert.True(longer.Report.Rails[1].Deviation.Value >= 1.9e-5, $"{longer.Report.Rails[1].Deviation.Value}");
        Assert.True(Built(NetworkSurface.Make(Shapes(ls), Shapes(lr))).Report.Exact);

        // One rail running on a whole millimeter past it, the others not: no one place for the fitted surface to end, so
        // it isn't fitted; built exactly or refused as the exact surface is, never a sliver
        var (ms, mr) = Spirals(5, [0, 2.0, 3.5, 5.0], lengthened: 1, on: 1);
        var mixed = NetworkSurface.Make(Shapes(ms), Shapes(mr), Within);
        var plain = NetworkSurface.Make(Shapes(ms), Shapes(mr));
        output.WriteLine($"a rail 1 mm long: fitted asked {mixed.IsSuccess}, exact {plain.IsSuccess}: {string.Join("; ", mixed.Diagnostics.Select(d => d.Code))}");
        Assert.Equal(plain.IsSuccess, mixed.IsSuccess);
        Assert.Equal(plain.Diagnostics.Select(d => d.Code), mixed.Diagnostics.Select(d => d.Code));
        if (mixed.IsSuccess)
            Assert.True(mixed.Value.Report.Exact);

        // And rails that cross each other are refused before anything is fitted
        var crossed = new List<Edge> { Line(P(0, 0, 0), P(0, 10, 0)), Line(P(3, 0, 0), P(7, 10, 0)), Line(P(7, 0, 0), P(3, 10, 0)), Line(P(10, 0, 0), P(10, 10, 0)) };
        var across = new List<Edge> { Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, 10, 0), P(10, 10, 0)) };
        Refused(NetworkSurface.Make(Shapes(across), Shapes(crossed), Within), ModelingDiagnostics.NetworkFolds);
    }

    [Fact]
    public void A_time_limit_passed_throws_it_and_a_fit_unknown_is_an_argument_error()
    {
        var (sections, rails) = Hull();
        using (Kerf.Cancellation.Within(TimeSpan.FromTicks(1)))
            Assert.Throws<TimeLimitExceededException>(() => NetworkSurface.Make(Shapes(sections), Shapes(rails), Within));
        Assert.ThrowsAny<ArgumentException>(() => NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Fit = (NetworkFit)7 }));
    }
}
