// NetworkSurface fitted within its tolerance (NetworkFit.WithinTolerance, decisions 95401 to 95404): the surface small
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

    // How far the curves are from the face, measured here: each curve's points to the face, at n + 1 points a curve
    private static double Off(NetworkSurface network, IEnumerable<Edge> curves, int n = 200)
    {
        var face = network.Faces().Single();
        double largest = 0;
        foreach (var edge in curves)
        {
            var curve = edge.ToCurve();
            for (int k = 0; k <= n; k++)
                largest = Math.Max(largest, face.DistanceTo(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / n)));
        }
        return largest;
    }

    private void Say(string name, NetworkSurface n)
    {
        var s = SurfaceOf(n);
        output.WriteLine(FormattableString.Invariant(
            $"{name}: exact {n.Report.Exact}, deviation {n.Report.Deviation:G3}, tolerance {n.Report.AppliedTolerance:G3}, poles {s.ControlPoints.RowCount} x {s.ControlPoints.ColumnCount} of degree {s.UDegree}, {s.VDegree}, ripple {n.Report.Ripple:G3}"));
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
        Assert.True(warning.TryGetValue("deviation", out var said) && said == network.Report.Deviation);
        Assert.True(warning.TryGetValue("fit", out var fit) && fit == 1);
        Assert.True(network.Report.Deviation <= network.Report.AppliedTolerance);
        double off = Off(network, sections.Concat(rails));
        output.WriteLine(FormattableString.Invariant($"  measured here: {off:G3}"));
        Assert.True(off <= network.Report.Deviation + 1e-9, $"{off} against the report's {network.Report.Deviation}");
        Assert.All(network.Report.Sections.Concat(network.Report.Rails), c => Assert.True(c.Deviation <= network.Report.Deviation));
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
        // Near the fitted curves' own poles: the exact surface is 270 x 270 of degree 9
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
        Assert.True(ms < 300 * DebugFactor, $"{ms} ms at best");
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
        Assert.True(network.Report.Deviation <= 1e-9);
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
        Assert.True(apart <= 2 * plain.Report.AppliedTolerance, $"{apart}");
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
        Assert.True(radius <= network.Report.AppliedTolerance, $"{radius}");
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
        Assert.Equal(0.02, loose.Report.AppliedTolerance);
        Assert.True(loose.Report.PoleCount < tight.Report.PoleCount, $"{loose.Report.PoleCount} against {tight.Report.PoleCount}");
        Assert.True(loose.Report.Deviation > tight.Report.Deviation);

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

    [Fact]
    public void A_sheet_crossing_itself_is_refused_fitted_too()
    {
        // NetworkSurfaceTests' spirals whose second turn crosses the first a twentieth of the way in from section 1, where
        // no two curves meet: refused as a fold fitted too (by the 8 x 8 check here, before the proof that refuses the
        // exact surface at the crossing)
        double end = 2 * Math.PI + 1, f = 0.05, ka = 2 * f, kb = 2 * (1 - f);
        Point3D A(double t) => P((10 + ka * t) * Math.Cos(t), (10 + ka * t) * Math.Sin(t), 0);
        Point3D B(double t) => P((30 - kb * t) * Math.Cos(t), (30 - kb * t) * Math.Sin(t), 10);
        var sa = Spline([.. Enumerable.Range(0, 61).Select(k => A(end * k / 60))]);
        var sb = Spline([.. Enumerable.Range(0, 61).Select(k => B(end * k / 60))]);
        var rails = new[] { 0, 2.0, 3.5, 5.0, end }.Select(t => Line(A(t), B(t)));
        var error = Refused(NetworkSurface.Make(Shapes([sa, sb]), Shapes(rails), Within), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        // The same spirals short of the second turn (to t = 5) don't cross and fit: the refusal is the crossing's
        var ta = Spline([.. Enumerable.Range(0, 41).Select(k => A(5.0 * k / 40))]);
        var tb = Spline([.. Enumerable.Range(0, 41).Select(k => B(5.0 * k / 40))]);
        var first = Fitted("spirals, first turn", [ta, tb], [.. new[] { 0, 2.0, 3.5, 5.0 }.Select(t => Line(A(t), B(t)))]);
        Assert.Equal([0, 1], first.Report.Sections.Select(c => c.Order).Order());

        // And rails that cross each other are refused before anything is fitted
        var crossed = new List<Edge> { Line(P(0, 0, 0), P(0, 10, 0)), Line(P(3, 0, 0), P(7, 10, 0)), Line(P(7, 0, 0), P(3, 10, 0)), Line(P(10, 0, 0), P(10, 10, 0)) };
        var across = new List<Edge> { Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, 10, 0), P(10, 10, 0)) };
        Refused(NetworkSurface.Make(Shapes(across), Shapes(crossed), Within), ModelingDiagnostics.NetworkFolds);
    }

    [Fact]
    public void A_time_limit_passed_is_refused_as_timed_out_and_a_fit_unknown_is_an_argument_error()
    {
        var (sections, rails) = Hull();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), Within with { Timeout = TimeSpan.FromTicks(1) });
        Refused(made, ModelingDiagnostics.NetworkTimedOut);
        Assert.ThrowsAny<ArgumentException>(() => NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Fit = (NetworkFit)7 }));
    }
}
