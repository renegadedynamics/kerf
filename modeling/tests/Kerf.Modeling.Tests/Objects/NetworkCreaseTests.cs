// Creases of a network surface built exactly (decisions 84101 to 84103; issues 151 and 152): the warning that says so,
// the refusals that say why, and the smooth law that takes them out by default. The surface made before 0.14, creased, is
// asked for through the kernel's internal switch (GordonSmoothing.Asked).
using Kerf.Construction;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Healing;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using static Kerf.Modeling.Operations;
using NetworkSurface = Kerf.Modeling.NetworkSurface;

public class NetworkCreaseTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // Issue 151's network, the guide's: six splines each way over a gentle hull
    private static (List<IShape> Sections, List<IShape> Rails) Hull()
    {
        static Point3D H(double x, double y) => P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
        double[] at = [0, 2, 4, 6, 8, 10];
        return ([.. at.Select(y => new Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))]))],
                [.. at.Select(x => new Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))]))]);
    }

    // Issue 152's: a car's nose, four stations of seven points. At `own` 0 every point is its rail's middle one plus its
    // section's first, so every curve crosses the others at the same fractions; at 1 each station has its own shape
    private static Point3D Nose(int i, int j, double own = 1)
    {
        double[][] stations = [[0, 28, 11, 29, 16, 20, 20.5, 21.5], [28, 36.5, 8, 38, 19, 27, 27.5, 26.5], [60, 37, 7, 38.5, 21, 28, 30.5, 31.5], [86, 37, 7, 38.5, 22, 25, 39, 42]];
        Point3D G(int a, int b)
        {
            var s = stations[a];
            double y = b < 3 ? -1 : 1;
            return (b < 3 ? b : 6 - b) switch { 0 => P(s[0], y * s[1], s[2]), 1 => P(s[0], y * s[3], s[4]), 2 => P(s[0], y * s[5], s[6]), _ => P(s[0], 0, s[7]) };
        }
        var sum = G(i, 3) + (G(0, j) - G(0, 3));
        return sum + own * (G(i, j) - sum);
    }

    private static (List<IShape> Sections, List<IShape> Rails) Nose(double own) =>
        ([.. Enumerable.Range(0, 4).Select(i => new Spline(Enumerable.Range(0, 7).Select(j => Nose(i, j, own))))],
         [.. Enumerable.Range(0, 7).Select(j => new Spline(Enumerable.Range(0, 4).Select(i => Nose(i, j, own))))]);

    private static BSplineSurface SurfaceOf(NetworkSurface network)
    {
        Assert.True(network.Faces().Single().TryGetSurface(out var surface));
        return Assert.IsType<BSplineSurface>(surface);
    }

    // The largest turn of the normal across any inner knot line, by differences: a measure of the tests' own
    private static double Turn(BSplineSurface s)
    {
        double most = 0;
        var (u, v) = s.Bounds;
        foreach (bool inU in (bool[])[true, false])
            foreach (double knot in (inU ? s.UKnots : s.VKnots).Skip(1).SkipLast(1))
                for (int g = 1; g < 200; g++)
                {
                    double at = inU ? v.Minimum + v.Length * g / 200 : u.Minimum + u.Length * g / 200;
                    Vector3D N(double t)
                    {
                        var d = inU ? s.Derivatives(t, at, 1) : s.Derivatives(at, t, 1);
                        return d.DerivativeU.Cross(d.DerivativeV);
                    }
                    Vector3D a = N(knot - 1e-8), b = N(knot + 1e-8);
                    most = Math.Max(most, Math.Atan2(a.Cross(b).Magnitude, a.Dot(b)) * 180 / Math.PI);
                }
        return most;
    }

    private static T By<T>(GordonLaw? law, Func<T> make)
    {
        var before = GordonSmoothing.Asked.Value;
        GordonSmoothing.Asked.Value = law;
        try
        {
            return make();
        }
        finally
        {
            GordonSmoothing.Asked.Value = before;
        }
    }

    // ---- The warning ----

    [Theory]
    [InlineData("hull", 0.112)]
    [InlineData("nose", 1.12)]
    public void A_crease_is_warned_of_with_its_angle_its_place_and_the_way_round(string which, double about)
    {
        var (sections, rails) = which == "hull" ? Hull() : Nose(1);
        var made = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        output.WriteLine(warning.Message);
        Assert.True(made.IsSuccess);
        Assert.True(warning.TryGetValue("angle", out double angle));
        Assert.Equal(about, angle, about * 0.02);
        double here = Turn(SurfaceOf(made.Value));
        Assert.True(here <= angle + 2e-5 && here >= 0.98 * angle, $"{here} by differences, {angle} said");
        Assert.True(warning.TryGetValue("x", out double x));
        Assert.True(warning.TryGetValue("y", out double y));
        Assert.True(warning.TryGetValue("z", out double z));
        bool isRail = warning.TryGetValue("rail", out double curve);
        Assert.True(isRail || warning.TryGetValue("section", out curve));
        // The place is on the surface and on the curve named
        Assert.True((isRail ? rails : sections)[(int)curve].Edges()[0].DistanceTo(P(x, y, z)) < 1e-6);
        Assert.Contains("NetworkFit.WithinTolerance", warning.Message);

        // By default there is none; and the way round it gives is one
        Assert.DoesNotContain(NetworkSurface.Make(sections, rails).Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        var fitted = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.WithinTolerance });
        Assert.DoesNotContain(fitted.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        Assert.True(Thicken(fitted.Value.Faces()[0], 0.3).IsSuccess);
    }

    [Fact]
    public void Smooth_networks_and_corners_the_curves_have_themselves_are_not_warned_of()
    {
        static IShape Line(Point3D a, Point3D b) => new Line(a, b);
        static IShape Bent(params Point3D[] p) => (Curve)Kerf.Construction.ShapeFactory.FromCurve(new BSplineCurve3D(p, [0, 0.3, 1], [2, 1, 2], 1)).Value;
        static Point3D Sum(double x, double y) => P(x, y, 14 + 1.5 * Math.Cos(x / 5) - 0.02 * (y - 12) * (y - 12));
        double[] at = [0, 5, 10];
        var arcs = at.Select(z => (IShape)new ThreePointArc(P(5, 0, z), P(5 * Math.Sqrt(0.5), 5 * Math.Sqrt(0.5), z), P(0, 5, z))).ToList();
        var up = new[] { 0.0, 45, 90 }.Select(a => a * Math.PI / 180).Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var networks = new Dictionary<string, (List<IShape>, List<IShape>)>
        {
            ["saddle"] = ([.. at.Select(y => Line(P(0, y, 0), P(10, y, y)))], [.. at.Select(x => Line(P(x, 0, 0), P(x, 10, x)))]),
            ["cylinder"] = (arcs, up),
            ["sum of two curves"] = ([.. new[] { 0.0, 6, 12, 18, 24, 30 }.Select(x => new Spline([.. Enumerable.Range(0, 9).Select(k => Sum(x, 3 * k))]))],
                                     [.. new[] { 0.0, 6, 12, 18, 24 }.Select(y => new Spline([.. Enumerable.Range(0, 11).Select(k => Sum(3 * k, y))]))]),
            ["nose, no station of its own shape"] = Nose(0),
            ["nose, a hundredth of its shapes"] = Nose(0.01),
            ["roof, bent in its curves"] = ([.. at.Select(y => Bent(P(0, y, 0), P(3, y, 4), P(10, y, 0)))],
                                            [.. new[] { (0.0, 0.0), (3, 4), (10, 0) }.Select(q => Line(P(q.Item1, 0, q.Item2), P(q.Item1, 10, q.Item2)))]),
            ["one section bent, the rest straight"] = ([Line(P(0, 0, 0), P(10, 0, 0)), Bent(P(0, 5, 0), P(3, 5, 1), P(10, 5, 0)), Line(P(0, 10, 0), P(10, 10, 0))],
                                                       [Line(P(0, 0, 0), P(0, 10, 0)), new Spline([P(3, 0, 0), P(3, 5, 1), P(3, 10, 0)]), Line(P(10, 0, 0), P(10, 10, 0))]),
            // Arcs of 150 degrees and more are made in pieces, and circles too, without a crease where the curves across are alike
            ["half cylinder"] = ([.. at.Select(z => Arc((a, b) => P(5 * Math.Cos(a), 5 * Math.Sin(a), b), 0, 180, z, false))],
                                 [.. new[] { 0.0, 90, 180 }.Select(a => a * Math.PI / 180).Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10)))]),
            ["sphere, 170 by 120 degrees"] = Arcs(Sphere, 170, 60, 5, 4),
            ["tube of circles, narrowing and widening"] = ([.. new[] { 5.0, 7, 4, 6 }.Select((r, i) => (IShape)Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, 4 * i), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value)],
                                                          [.. Enumerable.Range(0, 5).Select(k => k * Math.PI / 2).Select(a => new Spline(new[] { 5.0, 7, 4, 6 }.Select((r, i) => P(r * Math.Cos(a), r * Math.Sin(a), 4 * i))))]),
        };
        foreach (var (name, (sections, rails)) in networks)
        {
            var made = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
            Assert.True(made.IsSuccess, $"{name}: {made.Error}");
            output.WriteLine($"{name}: turn {Turn(SurfaceOf(made.Value)):G3}°");
            Assert.True(made.Diagnostics.All(d => d.Code != ModelingDiagnostics.NetworkCreased), name);
        }
    }

    private static Point3D Sphere(double f, double t) => P(10 * Math.Cos(t) * Math.Cos(f), 10 * Math.Cos(t) * Math.Sin(f), 10 * Math.Sin(t));

    private static Point3D Torus(double f, double t) => P((10 + 3 * Math.Cos(t)) * Math.Cos(f), (10 + 3 * Math.Cos(t)) * Math.Sin(f), 3 * Math.Sin(t));

    // The arc of a surface of angles between two of one, at one of the other (degrees; or a length)
    private static IShape Arc(Func<double, double, Point3D> on, double from, double to, double other, bool second)
    {
        Point3D At(double degrees) => second ? on(other, degrees * Math.PI / 180) : on(degrees * Math.PI / 180, other);
        return new ThreePointArc(At(from), At(0.5 * (from + to)), At(to));
    }

    // A patch of it: 0 to `round` degrees round, `up` below to `up` above
    private static (List<IShape> Sections, List<IShape> Rails) Arcs(Func<double, double, Point3D> on, double round, double up, int sections, int rails) =>
        ([.. Enumerable.Range(0, sections).Select(k => Arc(on, -up, up, round * k / (sections - 1) * Math.PI / 180, true))],
         [.. Enumerable.Range(0, rails).Select(k => Arc(on, 0, round, (2 * up * k / (rails - 1) - up) * Math.PI / 180, false))]);

    [Theory]
    [InlineData(5, 6)]   // no curve at the joins
    [InlineData(5, 5)]   // a curve along each join
    public void A_crease_where_arcs_are_made_in_pieces_says_that_and_not_to_respace_the_curves(int across, int along)
    {
        // Half a torus's outside through half circles: the kernel makes each in two pieces, whose weights turn where they
        // join. The crossings are spaced alike on every curve, so spacing them is no way round
        var (sections, rails) = Arcs(Torus, 180, 90, across, along);
        var made = NetworkSurface.Make(sections, rails);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double turn = Turn(SurfaceOf(made.Value));
        var warned = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.NetworkCreased).ToList();
        output.WriteLine($"{across} x {along}: turn {turn:G3}° {string.Join(" ", warned.Select(d => d.Message))}");
        Assert.Equal(turn >= 0.003, warned.Count == 1);
        Assert.True(turn > 1);
        Assert.Equal(4, ReasonOf(made));
        Assert.Contains("made of pieces that join there", warned[0].Message);
        Assert.DoesNotContain("pace the crossings", warned[0].Message);
        Assert.DoesNotContain("spaced alike", warned[0].Message);
        // The way round it gives is one
        var fitted = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.WithinTolerance }).Value;
        Assert.True(Turn(SurfaceOf(fitted)) < 1e-4);
        Assert.True(Thicken(fitted.Faces()[0], 0.2).IsSuccess);
    }

    [Fact]
    public void Thickening_a_creased_face_says_that_the_crease_is_why()
    {
        var (sections, rails) = Hull();
        var refused = Thicken(By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails)).Value.Faces()[0], 0.5);
        Assert.True(refused.IsFailure);
        Assert.Equal(ModelingDiagnostics.ThickenFailed, refused.Error!.Code);
        output.WriteLine(refused.Error.Message);
        Assert.Contains("crease", refused.Error.Message);
        Assert.Contains("NetworkFit.WithinTolerance", refused.Error.Message);
    }

    // ---- The smooth surface against the creased one it replaces ----

    // Crossings moved along both ways by up to 15% of the spacing on a sphere of radius 10, 100 degrees each way
    private static Point3D[,] OnSphere(int n, int seed)
    {
        var random = new Random(seed);
        var at = new Point3D[n, n];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double a = 0.3 / (n - 1) * (random.NextDouble() - 0.5), b = 0.3 / (n - 1) * (random.NextDouble() - 0.5);
                double u = (double)i / (n - 1) + (i == 0 || i == n - 1 ? 0 : a), v = (double)j / (n - 1) + (j == 0 || j == n - 1 ? 0 : b);
                double x = (u - 0.5) * 100 * Math.PI / 180, y = (v - 0.5) * 100 * Math.PI / 180;
                at[i, j] = P(10 * Math.Cos(y) * Math.Cos(x), 10 * Math.Cos(y) * Math.Sin(x), 10 * Math.Sin(y));
            }
        return at;
    }

    // Sixteen crossings on a car's body, moved so
    private static readonly Point3D[,] OnBody =
    {
        { P(0, -28.000000000000004, 11.000000000000002), P(59.23196104526582, -37.01427776315921, 7.0054835729260025), P(118.40567203798949, -37.68784338211453, 7.162573853921782), P(180, -34, 13) },
        { P(0, -17.14719484925039, 20.968313451748212), P(59.49164583782004, -15.845356613567295, 32.314508808206156), P(113.43366241746455, -11.437193997303194, 46.13134133274763), P(180.00000000000014, -22.222557684848983, 31.310772253563712) },
        { P(0, 14.873386158596661, 21.236130392860975), P(64.99731580369472, 24.48220548686779, 32.898763757471656), P(111.68625862111944, 9.740306097046847, 46.32493596849183), P(179.99999999999986, 20.11248851485467, 31.609683681991395) },
        { P(0, 28.000000000000007, 11.000000000000004), P(55.34068667588918, 37.09575969251735, 7.044152878101043), P(116.67958540652609, 37.6508940247917, 7.11967563493822), P(180.00000000000003, 34.00000000000001, 13.000000000000002) },
    };

    private static (List<IShape> Sections, List<IShape> Rails) Through(Point3D[,] at) =>
        ([.. Enumerable.Range(0, at.GetLength(1)).Select(j => new Spline(Enumerable.Range(0, at.GetLength(0)).Select(i => at[i, j])))],
         [.. Enumerable.Range(0, at.GetLength(0)).Select(i => new Spline(Enumerable.Range(0, at.GetLength(1)).Select(j => at[i, j])))]);

    [Theory]
    [InlineData("sphere")]
    [InlineData("body")]
    public void A_network_whose_smooth_surface_would_fold_is_built_creased_as_before(string which)
    {
        // Each was built before there was a smooth form, and refused for folding by it: its crossings are so unevenly spaced
        // that one curve's law nearly stops
        var (sections, rails) = Through(which == "sphere" ? OnSphere(6, 9) : OnBody);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        Assert.True(before.IsSuccess);
        var made = NetworkSurface.Make(sections, rails);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(2, ReasonOf(made));
        Assert.Contains("bend much more sharply", made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).Message);
        Assert.Equal(SurfaceOf(before.Value).ControlPoints.Values, SurfaceOf(made.Value).ControlPoints.Values);
        // Nor is a fit advised as the way round: it is refused here for folding too
        Assert.DoesNotContain("Fit it", made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).Message);
        Assert.False(NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.WithinTolerance }).IsSuccess);
    }

    private static Curve3D OfOne(IShape spline)
    {
        Assert.True(spline.Edges()[0].ToCurve().TryGetBSpline(out var curve));
        return curve!;
    }

    // The reason a network's one crease warning gives; the kernel's own warning isn't handed on beside it
    private static double ReasonOf(Result<NetworkSurface> made)
    {
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased || d.Code == ConstructionDiagnostics.GordonCreased);
        Assert.Equal(ModelingDiagnostics.NetworkCreased, warning.Code);
        Assert.True(warning.TryGetValue("reason", out double reason));
        return reason;
    }

    [Fact]
    public void One_warning_says_why_a_crease_was_left_with_the_kernels_reason()
    {
        static Point3D H(double x, double y) => P(x, y, 3 * Math.Sin(x / 5) * Math.Cos(y / 7) + 0.02 * x * y / 5);
        var many = new Point3D[14, 14];
        for (int i = 0; i < 14; i++)
            for (int j = 0; j < 14; j++)
                many[i, j] = H(30.0 * i / 13, 30.0 * j / 13);
        foreach (var (reason, (sections, rails)) in new[] { (1.0, Through(many)), (2.0, Through(OnBody)) })
        {
            Assert.Equal(reason, ReasonOf(NetworkSurface.Make(sections, rails)));
            var kernel = Surfaces.Gordon([.. sections.Select(OfOne)], [.. rails.Select(OfOne)], 1e-5);
            var said = Assert.Single(kernel.Diagnostics, d => d.Code == ConstructionDiagnostics.GordonCreased);
            Assert.True(said.TryGetValue("reason", out double its) && its == reason);
        }

        // Closed: three loops of eight points, the middle one wider and off the others' axis, joined by four splines
        static Point3D Round(int i, int k) =>
            P((5 + i % 2) * Math.Cos(k * Math.PI / 4) + 0.4 * (i % 2), (5 + i % 2) * Math.Sin(k * Math.PI / 4), i == 1 ? 5 : 4 * i);
        var closed = NetworkSurface.Make([.. Enumerable.Range(0, 3).Select(i => (IShape)new Spline(Enumerable.Range(0, 9).Select(k => Round(i, k % 8))))],
                                         [.. Enumerable.Range(0, 4).Select(j => (IShape)new Spline(Enumerable.Range(0, 3).Select(i => Round(i, 2 * j))))]);
        Assert.True(closed.IsSuccess, closed.Error?.Message);
        Assert.Equal(6, ReasonOf(closed));
        Assert.Contains("A closed network isn't smoothed", closed.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).Message);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e-9)]
    [InlineData(1e-6)]
    [InlineData(1e-3)]
    [InlineData(0.03)]
    [InlineData(0.1)]
    public void A_flat_or_nearly_flat_network_is_never_judged_by_its_rounding(double height)
    {
        var random = new Random(3);
        var at = new Point3D[5, 5];
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 5; j++)
            {
                double x = 2.5 * i + (i is 0 or 4 ? 0 : 0.4 * (random.NextDouble() - 0.5)), y = 2.5 * j + (j is 0 or 4 ? 0 : 0.4 * (random.NextDouble() - 0.5));
                at[i, j] = P(x, y, height * Math.Sin(x / 3) * Math.Cos(y / 4));
            }
        var (sections, rails) = Through(at);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        var made = NetworkSurface.Make(sections, rails);
        Assert.True(before.IsSuccess && made.IsSuccess, made.Error?.Message);
        double[] cells = [0, 0.25, 0.5, 0.75, 1];
        var fairness = GordonFairness.Of(SurfaceOf(made.Value), SurfaceOf(before.Value), cells, cells);
        output.WriteLine($"{SurfaceOf(made.Value).UDegree}: {fairness}");
        Assert.True(fairness.IsFair);
        if (height <= 1e-3)
            Assert.Equal((1.0, 1.0, 1.0), (fairness.Sharper, fairness.Energy, fairness.Nearby));
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
    }

    // Uneven crossings, 4 x 4 on 10 x 10, a wave of a height
    private static (List<IShape> Sections, List<IShape> Rails) Uneven(int seed, double by, double height)
    {
        var at = Moved(4, 4, seed, by);
        var p = new Point3D[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                p[i, j] = P(10 * at[i, j].U, 10 * at[i, j].V, height * Math.Sin(5 * at[i, j].U) * Math.Cos(4 * at[i, j].V));
        return Through(p);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(13)]
    [InlineData(8)]
    public void A_nearly_flat_network_is_smoothed_though_it_bends_several_times_a_bend_that_is_next_to_none(int seed)
    {
        // Five thousandths of a millimetre high on 10 mm, and creased by 0.03 to 0.05 degrees. Smooth, it bends 2.3 to 3.9
        // times as sharply near some place, at a radius of over twenty times its size: too slight to turn it away for
        var (sections, rails) = Uneven(seed, 0.15, 0.005);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        Assert.InRange(Turn(SurfaceOf(before.Value)), 0.02, 0.06);
        var made = NetworkSurface.Make(sections, rails);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        Assert.Equal(6, SurfaceOf(made.Value).UDegree);
        var kernel = Surfaces.Gordon([.. sections.Select(OfOne)], [.. rails.Select(OfOne)], 1e-5).Value;
        GordonFairness Judged(double slight) => GordonFairness.Of(SurfaceOf(made.Value), SurfaceOf(before.Value), kernel.GuideParameters, kernel.ProfileParameters, slight);
        output.WriteLine($"{Judged(GordonFairness.SlightBend)}, without the floor {Judged(1e-12)}");
        Assert.False(Judged(1e-12).IsFair);
    }

    [Theory]
    [InlineData(18, 0.22)]
    [InlineData(25, 0.22)]
    [InlineData(27, 0.15)]
    public void A_bend_beside_a_crossing_is_seen_between_the_middle_of_a_span_and_its_ends(int seed, double by)
    {
        // At three points a span each way these read as bending 1.60 to 1.78 times as sharply near the worst place, and would
        // be kept smooth; it is 2.06 to 2.52 times, seen at nine
        var (sections, rails) = Uneven(seed, by, 1);
        Assert.Equal(2, ReasonOf(NetworkSurface.Make(sections, rails)));
    }

    // ---- The smooth law ----

    [Fact]
    public void The_smooth_surface_is_proved_once_and_a_surface_not_the_same_is_proved_again()
    {
        var (sections, rails) = Nose(1);
        int start = FaceFoldProof.s_proofs;
        var network = NetworkSurface.Make(sections, rails).Value;
        var surface = SurfaceOf(network);
        // The proof made before the smooth surface took the creased one's place is the one its sheet needs (decision 95452)
        Assert.Equal(1, FaceFoldProof.s_proofs - start);
        var kept = Surfaces.Folds(surface, surface.Bounds);
        Assert.Equal(1, FaceFoldProof.s_proofs - start);
        // Another object, though equal, or another range of the same one, is proved afresh; and it says the same
        var copy = new BSplineSurface(surface.ControlPoints, [.. surface.UKnots], [.. surface.VKnots], [.. surface.UMultiplicities], [.. surface.VMultiplicities], surface.UDegree, surface.VDegree);
        var again = Surfaces.Folds(copy, copy.Bounds);
        Assert.Equal(2, FaceFoldProof.s_proofs - start);
        Assert.Equal(again.Value, kept.Value);
        Assert.Equal(again.Diagnostics.Select(d => d.Code), kept.Diagnostics.Select(d => d.Code));
        var (u, v) = surface.Bounds;
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(surface, (u with { Maximum = Math.BitDecrement(u.Maximum) }, v)).Value.Outcome);
        Assert.Equal(3, FaceFoldProof.s_proofs - start);
        // A cancel is heard though nothing is left to prove
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => Surfaces.Folds(surface, surface.Bounds, cancelled.Token));
    }

    [Fact]
    public void A_proof_is_kept_of_a_frozen_surface_only_and_a_cancel_ends_it()
    {
        var (sections, rails) = Nose(1);
        var surface = SurfaceOf(NetworkSurface.Make(sections, rails).Value);
        BSplineSurface Copy() => new(surface.ControlPoints, [.. surface.UKnots], [.. surface.VKnots], [.. surface.UMultiplicities], [.. surface.VMultiplicities], surface.UDegree, surface.VDegree);

        // A kept proof is given for the object, so the object mustn't change once it is asked about
        BSplineSurface proved = Copy();
        Assert.False(proved.IsFrozen);
        Assert.True(Surfaces.IsProvedAndKept(proved));
        Assert.True(proved.IsFrozen);

        // A cancel comes out; it isn't taken for a surface that couldn't be proved, and leaves nothing kept
        BSplineSurface stopped = Copy();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => Surfaces.IsProvedAndKept(stopped));
        }
        int start = FaceFoldProof.s_proofs;
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(stopped, stopped.Bounds).Value.Outcome);
        Assert.Equal(1, FaceFoldProof.s_proofs - start);
    }

    [Theory]
    [InlineData("hull", false, 3600)]
    [InlineData("hull", true, null)]
    [InlineData("nose", false, 680)]
    [InlineData("nose", true, null)]
    public void By_the_smooth_law_the_surface_meets_every_curve_without_a_crease_and_thickens(string which, bool cubic, int? poles)
    {
        var (sections, rails) = which == "hull" ? Hull() : Nose(1);
        var made = By(cubic ? GordonLaw.Cubic : null, () => NetworkSurface.Make(sections, rails));
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        var network = made.Value;
        var surface = SurfaceOf(network);
        Assert.Equal(cubic ? (9, 9) : (6, 6), (surface.UDegree, surface.VDegree));
        if (poles is { } count)
            Assert.Equal(count, network.Report.PoleCount);
        Assert.True(network.Report.Exact && network.Report.Deviation.Value < 1e-11, $"{network.Report.Deviation}");
        var face = network.Faces().Single();
        foreach (var curve in sections.Concat(rails).Select(c => c.Edges()[0]))
            for (int k = 0; k <= 50; k++)
                Assert.True(face.DistanceTo(curve.PositionAt(k / 50.0)) < 1e-9);
        double turn = Turn(surface);
        Assert.True(turn < 1e-4, $"{turn}");
        foreach (double by in new[] { 0.3, -0.3 })
        {
            var thick = Thicken(face, by);
            Assert.True(thick.IsSuccess && thick.Value.IsValid, thick.Error?.Message);
            // Between two parallel surfaces: the area times the distance, but for the bend (a second-order term here)
            Assert.Equal(face.Area * 0.3, thick.Value.Volume, face.Area * 0.3 * 0.03);
        }
    }

    [Fact]
    public void A_tight_rim_of_the_smooth_surface_takes_the_fillet_its_shape_allows()
    {
        // Issue 152: the front rim bends to a radius of about 3.3 beside a shoulder; its fillet was held to 2.66 by the crease
        var (sections, rails) = Nose(1);
        Part Body()
        {
            var skin = NetworkSurface.Make(sections, rails).Value.Faces()[0];
            var rims = skin.Edges().ToList();
            Edge front = rims.MinBy(e => e.PositionAt(0.5).X), back = rims.MaxBy(e => e.PositionAt(0.5).X),
                 left = rims.MinBy(e => e.PositionAt(0.5).Y), right = rims.MaxBy(e => e.PositionAt(0.5).Y);
            Line a = new(Nose(0, 0), Nose(0, 6)), b = new(Nose(3, 0), Nose(3, 6));
            return Enclose([skin, new Patch([front, a]), new Patch([back, b]), new Patch([left, right, a, b])]).Value;
        }
        static List<Edge> Front(Part p) => [.. p.Edges().Where(e => Math.Abs(e.PositionAt(0.5).X) < 1e-6 && e.GeometryKind != GeometryKind.Line)];
        var creased = By(GordonLaw.Linear, Body);
        var smooth = Body();
        double held = creased.FilletRadiusBound(Front(creased))!.Value.Value, bound = smooth.FilletRadiusBound(Front(smooth))!.Value.Value;
        output.WriteLine(FormattableString.Invariant($"bound {held:F4} creased, {bound:F4} smooth"));
        Assert.True(held < 2.7);
        Assert.InRange(bound, 4.6, 4.8);
        Assert.True(Fillet(creased, Front(creased), 4.5).IsFailure);
        var rounded = Fillet(smooth, Front(smooth), 4.5);
        Assert.True(rounded.IsSuccess && rounded.Value.IsValid, rounded.Error?.Message);
        Assert.True(rounded.Value.Volume < smooth.Volume);
        Assert.True(Hollow(smooth, -0.5).Value.IsValid);
    }

    [Fact]
    public void The_smooth_law_leaves_alone_what_has_no_crease_or_would_grow_too_large()
    {
        static Point3D H(double x, double y) => P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
        double[] at = [0, 10.0 / 3, 20.0 / 3, 10];
        // Each curve through points of its own besides the crossings, so no two curves' knots line up
        List<double> Own(int i) => [.. at.Concat(Enumerable.Range(0, 3).SelectMany(k => Enumerable.Range(1, 1 + (i + k) % 3).Select(g => at[k] + (at[k + 1] - at[k]) * g / (2 + (i + k) % 3)))).Order()];
        (List<IShape>, List<IShape>) unlike = ([.. at.Select((y, i) => new Spline([.. Own(i).Select(x => H(x, y))]))], [.. at.Select((x, i) => new Spline([.. Own(i + 1).Select(y => H(x, y))]))]);
        foreach (var (sections, rails) in new[] { Nose(0), Nose(0.01), unlike })
        {
            var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
            var made = NetworkSurface.Make(sections, rails);
            BSplineSurface today = SurfaceOf(before.Value), asked = SurfaceOf(made.Value);
            // Which was made is said: the warning is there where, and only where, a crease was left
            Assert.Equal(Turn(asked) >= 0.003, made.Diagnostics.Any(d => d.Code == ModelingDiagnostics.NetworkCreased));
            Assert.Equal(today.ControlPoints.Values.ToArray(), asked.ControlPoints.Values.ToArray());
            Assert.Equal(today.UKnots, asked.UKnots);
            Assert.Equal(today.VKnots, asked.VKnots);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_fill_whose_inner_curves_run_at_speeds_of_their_own_is_placed_by_the_smooth_surface(bool curvature)
    {
        // The exact surface places a network's inner curves for the variational fill (TangentTo, CurvatureTo). Creased, it
        // bent them there and the fill was refused as not continuous; the curves are the hole's own quadratic's throughout
        var (faces, hole, sections, rails) = NetworkBoundaryTests.Network(2, 0.05, -0.05);
        sections[1] = Run(sections[1], 0.2);
        rails[1] = Run(rails[1], 0.2);
        var options = curvature ? new NetworkSurfaceOptions { CurvatureTo = [.. faces] } : new NetworkSurfaceOptions { TangentTo = [.. faces] };
        Result<NetworkSurface> Make() => NetworkSurface.Make([.. sections.Select(e => (IShape)e)], [.. rails.Select(e => (IShape)e)], options);
        Assert.Equal(ModelingDiagnostics.NetworkNotContinuous, By(GordonLaw.Linear, Make).Error?.Code);
        var made = Make();
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 0.01);
        var face = made.Value.Faces().Single();
        foreach (var edge in sections.Concat(rails))
            for (int k = 0; k <= 20; k++)
                Assert.True(face.DistanceTo(edge.PositionAt(k / 20.0)) <= made.Value.Report.AppliedTolerance.Value);
        // The curves given are the quadratic's own still, at any speed
        foreach (var p in sections[1].Edges().Concat(rails[1].Edges()).SelectMany(e => Enumerable.Range(0, 5).Select(k => e.PositionAt(k / 4.0))))
            Assert.Equal(0.05 * (p.X * p.X - p.Y * p.Y), p.Z, 1e-12);

        // A curve of degree 2 at another speed, 1 + c (1 - 2t) of its own: the same curve, of degree 4, by its points at five t
        static Edge Run(Edge edge, double c)
        {
            var curve = edge.ToCurve();
            Point3D[] q = [.. Enumerable.Range(0, 5).Select(k => k / 4.0).Select(t => curve.Evaluate(t + c * t * (1 - t)))];
            Point3D Sum(params (double By, Point3D P)[] terms) => P(terms.Sum(w => w.By * w.P.X), terms.Sum(w => w.By * w.P.Y), terms.Sum(w => w.By * w.P.Z));
            Point3D[] poles =
            [
                q[0],
                Sum((-13 / 12.0, q[0]), (4, q[1]), (-3, q[2]), (4 / 3.0, q[3]), (-0.25, q[4])),
                Sum((13 / 18.0, q[0]), (-32 / 9.0, q[1]), (20 / 3.0, q[2]), (-32 / 9.0, q[3]), (13 / 18.0, q[4])),
                Sum((-0.25, q[0]), (4 / 3.0, q[1]), (-3, q[2]), (4, q[3]), (-13 / 12.0, q[4])),
                q[4],
            ];
            return Kerf.Construction.ShapeFactory.FromCurve(new BSplineCurve3D(poles, [0.0, 1.0], [5, 5], 4)).Value;
        }
    }

    [Theory]
    [InlineData(5, true)]
    [InlineData(14, false)]
    public void Where_every_knot_is_a_crossing_many_curves_take_the_smooth_surface_past_four_times_the_poles(int n, bool smooth)
    {
        // Every inner crossing is a knot of the laws, and the blending adds knots of its own between them, so a direction's
        // poles come to more than twice the creased surface's as the curves grow in number
        static Point3D H(double x, double y) => P(x, y, 3 * Math.Sin(x / 5) * Math.Cos(y / 7) + 0.02 * x * y / 5);
        double[] at = [.. Enumerable.Range(0, n).Select(k => 30.0 * k / (n - 1))];
        List<IShape> sections = [.. at.Select(y => new Spline([.. at.Select(x => H(x, y))]))], rails = [.. at.Select(x => new Spline([.. at.Select(y => H(x, y))]))];
        int before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails)).Value.Report.PoleCount;
        var made = NetworkSurface.Make(sections, rails);
        output.WriteLine($"{before} poles, {made.Value.Report.PoleCount} by default");
        Assert.Equal(smooth, made.Diagnostics.All(d => d.Code != ModelingDiagnostics.NetworkCreased));
        Assert.Equal(smooth, made.Value.Report.PoleCount > before);
        Assert.True(made.Value.Report.PoleCount <= 4 * before);
    }

    [Theory]
    [InlineData(3)]
    [InlineData(100)]
    [InlineData(1000)]
    public void Every_law_rises_however_unevenly_the_crossings_are_spaced(double spread)
    {
        var random = new Random(7);
        for (int trial = 0; trial < 2000; trial++)
        {
            int pieces = random.Next(2, 9);
            double[] Spaced()
            {
                var gaps = Enumerable.Range(0, pieces).Select(_ => Math.Exp((random.NextDouble() - 0.5) * Math.Log(spread))).ToArray();
                double sum = 0, all = gaps.Sum();
                return [0, .. gaps.SkipLast(1).Select(g => sum += g / all), 1];
            }
            double[] shared = Spaced(), own = Spaced();
            foreach (var law in new[] { GordonSmoothing.Law.Quadratic(shared, own), GordonSmoothing.Law.Cubic(shared, own) })
            {
                Assert.True(law.LeastSlopeOfAll() > 0);
                for (int k = 0; k <= pieces; k++)
                    Assert.Equal(own[k], law.Value(shared[k]), 1e-15);
                double before = -1;
                for (int g = 0; g <= 200; g++)
                {
                    double next = law.Value(g / 200.0);
                    Assert.True(next > before);
                    before = next;
                }
                Assert.Equal(0.37, law.Value(law.Inverse(0.37)), 1e-12);
            }
        }
    }

    // ---- Judged everywhere, and nothing left unsaid (from the lane's review) ----

    // The crossings (i along the sections, j along the rails) moved each by up to `by` of the spacing, both ways
    private static (double U, double V)[,] Moved(int n, int m, int seed, double by)
    {
        var random = new Random(seed * 7919 + n * 131 + m);
        double R() => 2 * random.NextDouble() - 1;
        for (int k = 0; k < 2 * (n + m); k++)
            R();    // the review's probe drew these for its other styles
        var at = new (double, double)[n, m];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < m; j++)
            {
                double u = (double)i / (n - 1), v = (double)j / (m - 1), a = by / (n - 1) * R(), b = by / (m - 1) * R();
                at[i, j] = (i == 0 || i == n - 1 ? u : u + a, j == 0 || j == m - 1 ? v : v + b);
            }
        return at;
    }

    // A gentle panel of 100 x 60, its front edge rolled over a lip of a radius, or none
    private static (List<IShape> Sections, List<IShape> Rails) Panel(int n, int m, int seed, double by, double lip)
    {
        var at = Moved(n, m, seed, by);
        int front = lip > 0 ? 2 : 0;
        var p = new Point3D[n + front, m];
        for (int j = 0; j < m; j++)
        {
            for (int i = 0; i < n; i++)
                p[i + front, j] = P(100 * at[i, j].U, 60 * at[i, j].V, 3 * Math.Sin(2 * at[i, j].U) * Math.Cos(2 * at[i, j].V));
            if (front == 0)
                continue;
            var e = p[2, j];
            double k = Math.Sqrt(0.5);
            p[1, j] = P(e.X - lip * k, e.Y, e.Z - lip * (1 - k));
            p[0, j] = P(e.X - lip, e.Y, e.Z - lip);
        }
        return Through(p);
    }

    // The sharpest bend at x of 2 and more (off the lip) and off the creases, at nine points each way of every span
    private static double Sharpest(NetworkSurface network, double fromX)
    {
        var s = SurfaceOf(network);
        double most = 0;
        for (int i = 0; i + 1 < s.UKnots.Count; i++)
            for (int j = 0; j + 1 < s.VKnots.Count; j++)
                for (int g = 0; g < 81; g++)
                {
                    double u = s.UKnots[i] + (s.UKnots[i + 1] - s.UKnots[i]) * (g % 9 + 0.5) / 9, v = s.VKnots[j] + (s.VKnots[j + 1] - s.VKnots[j]) * (g / 9 + 0.5) / 9;
                    if (s.Evaluate(u, v).X < fromX)
                        continue;
                    var d = s.Derivatives(u, v, 2);
                    var n = d.DerivativeU.Cross(d.DerivativeV).Normalized();
                    double e = d.DerivativeU.Dot(d.DerivativeU), f = d.DerivativeU.Dot(d.DerivativeV), h = d.DerivativeV.Dot(d.DerivativeV);
                    double l = d.DerivativeUU.Dot(n), m = d.DerivativeUV.Dot(n), q = d.DerivativeVV.Dot(n), over = e * h - f * f;
                    double mean = (e * q - 2 * f * m + h * l) / (2 * over), gauss = (l * q - m * m) / over;
                    most = Math.Max(most, Math.Abs(mean) + Math.Sqrt(Math.Max(0, mean * mean - gauss)));
                }
        return most;
    }

    [Theory]
    [InlineData(4, 6, 135, 0.22, 0)]
    [InlineData(4, 6, 135, 0.22, 0.5)]
    [InlineData(4, 6, 135, 0.22, 3)]
    [InlineData(4, 6, 112, 0.22, 0.5)]
    [InlineData(4, 6, 104, 0.22, 0.5)]
    [InlineData(5, 5, 119, 0.22, 0.5)]
    [InlineData(4, 4, 134, 0.3, 0.5)]
    public void A_sharp_feature_does_not_hide_a_ripple_elsewhere(int n, int m, int seed, double by, double lip)
    {
        // Smoothed, each bends 8 to 48 times as sharply away from its lip, beside which that was no larger than the lip's own
        var (sections, rails) = Panel(n, m, seed, by, lip);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        var made = NetworkSurface.Make(sections, rails);
        double was = Sharpest(before.Value, 2), now = Sharpest(made.Value, 2);
        output.WriteLine($"away from the lip: {was:G3} per mm creased, {now:G3} as made");
        Assert.True(now <= 2.2 * was);
        Assert.Equal(2, ReasonOf(made));
        Assert.Equal(SurfaceOf(before.Value).ControlPoints.Values, SurfaceOf(made.Value).ControlPoints.Values);
    }

    [Theory]
    [InlineData(4, 4, 122, 0.15, 0.5)]
    [InlineData(5, 5, 111, 0.15, 3)]
    public void A_panel_with_a_lip_that_is_smoothed_well_everywhere_is_kept_smooth(int n, int m, int seed, double by, double lip)
    {
        var (sections, rails) = Panel(n, m, seed, by, lip);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        Assert.True(before.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).TryGetValue("angle", out double angle) && angle > 0.2);
        var made = NetworkSurface.Make(sections, rails);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        Assert.True(Turn(SurfaceOf(made.Value)) < 1e-3);    // by differences, and the lip bends to 2 per mm
        double was = Sharpest(before.Value, 2), now = Sharpest(made.Value, 2);
        output.WriteLine($"away from the lip: {was:G3} per mm creased, {now:G3} as made");
        Assert.True(now <= 2 * was);
    }

    // A polyline through the points, each corner at its length along
    private static IShape Bent(IEnumerable<Point3D> through)
    {
        Point3D[] q = [.. through];
        var knots = new double[q.Length];
        for (int i = 1; i < q.Length; i++)
            knots[i] = knots[i - 1] + q[i].DistanceTo(q[i - 1]);
        return ShapeFactory.FromCurve(new BSplineCurve3D(q, knots, [2, .. Enumerable.Repeat(1, q.Length - 2), 2], 1)).Value;
    }

    // A wave of 10 x 10 through 4 x 4 uneven crossings
    private static Point3D[,] Wave(double by)
    {
        var at = Moved(4, 4, 2, by);
        var p = new Point3D[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                p[i, j] = P(10 * at[i, j].U, 10 * at[i, j].V, Math.Sin(5 * at[i, j].U) * Math.Cos(4 * at[i, j].V));
        return p;
    }

    [Fact]
    public void A_crease_away_from_a_curve_with_corners_is_warned_of_and_what_smoothing_cannot_mend_is_left_alone()
    {
        // A polyline each way: every line has a corner, so none could be smooth, and the splines away from it are creased too
        var p = Wave(0.3);
        var (sections, rails) = Through(p);
        sections[1] = Bent(Enumerable.Range(0, 4).Select(i => p[i, 1]));
        rails[1] = Bent(Enumerable.Range(0, 4).Select(j => p[1, j]));
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        var made = NetworkSurface.Make(sections, rails);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var s = SurfaceOf(made.Value);
        Assert.Equal(SurfaceOf(before.Value).ControlPoints.Values, s.ControlPoints.Values);
        double most = 0;
        foreach (bool inU in (bool[])[true, false])
            foreach (double knot in (inU ? s.UKnots : s.VKnots).Skip(1).SkipLast(1))
                foreach (double t in (double[])[0.7, 0.8, 0.9])
                {
                    Vector3D N(double k)
                    {
                        var d = inU ? s.Derivatives(k, t, 1) : s.Derivatives(t, k, 1);
                        return d.DerivativeU.Cross(d.DerivativeV);
                    }
                    Vector3D a = N(knot - 1e-8), b = N(knot + 1e-8);
                    most = Math.Max(most, Math.Atan2(a.Cross(b).Magnitude, a.Dot(b)) * 180 / Math.PI);
                }
        Assert.True(most > 1, $"{most}: the case has lost its crease");
        Assert.Equal(5, ReasonOf(made));
        var warning = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased);
        output.WriteLine(warning.Message);
        Assert.True(warning.TryGetValue("angle", out double angle) && angle >= most - 1e-4);
        Assert.Contains("turns a corner", warning.Message);
    }

    [Fact]
    public void Polylines_alone_are_left_as_they_were_and_one_among_splines_still_lets_the_other_lines_be_smooth()
    {
        var p = Wave(0.06);
        List<IShape> Lines(bool sections) => [.. Enumerable.Range(0, 4).Select(j => Bent(Enumerable.Range(0, 4).Select(i => sections ? p[i, j] : p[j, i])))];
        // Every crease is at corners of the curves' own: nothing to gain, and nothing to say
        BSplineSurface today = SurfaceOf(By(GordonLaw.Linear, () => NetworkSurface.Make(Lines(true), Lines(false))).Value);
        var made = NetworkSurface.Make(Lines(true), Lines(false));
        Assert.Equal(today.ControlPoints.Values, SurfaceOf(made.Value).ControlPoints.Values);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);

        // One polyline among the sections corners on the lines along the rails; those along the sections come out smooth
        var (sections, rails) = Through(p);
        sections[1] = Bent(Enumerable.Range(0, 4).Select(i => p[i, 1]));
        today = SurfaceOf(By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails)).Value);
        made = NetworkSurface.Make(sections, rails);
        var surface = SurfaceOf(made.Value);
        Assert.True(surface.ControlPoints.Values.Length > today.ControlPoints.Values.Length);
        Assert.All(Enumerable.Range(1, surface.VKnots.Count - 2), k => Assert.True(surface.VMultiplicities[k] < surface.VDegree));
        Assert.Equal(5, ReasonOf(made));    // the corner's crease runs on between the splines beyond the curves next to it
        Assert.False(Thicken(made.Value.Faces()[0], 0.05).IsSuccess);
    }

    [Fact]
    public void What_the_warning_advises_for_a_corner_is_a_way_round()
    {
        // Sections with corners at the inner rails: the curves ended there, and a surface built each side
        var p = Wave(0.3);
        var (sections, rails) = Through(p);
        for (int j = 0; j < 4; j++)
            sections[j] = Bent(Enumerable.Range(0, 4).Select(i => p[i, j]));
        var made = NetworkSurface.Make(sections, rails);
        Assert.Equal(5, ReasonOf(made));
        var message = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).Message;
        output.WriteLine(message);
        Assert.Contains("End the curves at the corner and build a surface each side", message);
        Assert.DoesNotContain("Round the corner", message);
        Assert.False(Thicken(made.Value.Faces()[0], 0.05).IsSuccess);
        for (int i = 0; i < 3; i++)
        {
            var part = NetworkSurface.Make([.. Enumerable.Range(0, 4).Select(j => (IShape)new Line(p[i, j], p[i + 1, j]))], [rails[i], rails[i + 1]]);
            Assert.True(Thicken(part.Value.Faces()[0], 0.05).IsSuccess);
        }
    }

    [Theory]
    [InlineData(0.00036, false)]
    [InlineData(0.0003985, true)]    // a crease of 0.00316 degrees, whose peak the first samples read as under 0.003
    public void A_crease_is_smoothed_from_the_limit_the_guide_gives(double by, bool isPast)
    {
        var moved = Moved(4, 4, 7, 1);
        var p = new Point3D[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                double u = i / 3.0, v = j / 3.0;
                (u, v) = (u + by * (moved[i, j].U - u), v + by * (moved[i, j].V - v));
                p[i, j] = P(10 * u, 10 * v, 8 * (u - 0.5) * (v - 0.5));
            }
        var (sections, rails) = Through(p);
        double turn = Turn(SurfaceOf(By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails)).Value));
        output.WriteLine($"{turn:G5} degrees");
        Assert.Equal(isPast, turn > 0.003);
        Assert.InRange(turn, 0.0027, 0.0032);
        var made = NetworkSurface.Make(sections, rails);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
        Assert.Equal(isPast ? 6 : 3, SurfaceOf(made.Value).UDegree);
        Assert.Equal(isPast, Thicken(made.Value.Faces()[0], 0.3).IsSuccess);
    }

    // A curve through the points in cubic pieces, smooth where they join but for a corner of so many degrees at one
    private static IShape Cornered(Point3D[] p, int joint, double degrees)
    {
        int last = p.Length - 1;
        Vector3D Along(int i) => (p[Math.Min(i + 1, last)] - p[Math.Max(i - 1, 0)]).Normalized();
        var t = Along(joint);
        var up = t.Cross(new Vector3D(0, 0, 1)).Cross(t).Normalized();
        double turn = degrees * Math.PI / 180;
        List<Point3D> poles = [p[0]];
        List<double> knots = [0];
        for (int i = 0; i < last; i++)
        {
            double h = p[i].DistanceTo(p[i + 1]);
            var from = i == joint ? t * Math.Cos(turn) + up * Math.Sin(turn) : Along(i);
            poles.AddRange([p[i] + from * (h / 3), p[i + 1] - Along(i + 1) * (h / 3), p[i + 1]]);
            knots.Add(knots[^1] + h);
        }
        return ShapeFactory.FromCurve(new BSplineCurve3D([.. poles], [.. knots], [4, .. Enumerable.Repeat(3, last - 1), 4], 3)).Value;
    }

    [Theory]
    [InlineData(3, 1, 1, 0.128)]
    [InlineData(3, 2, 1, 0.254)]
    [InlineData(4, 1, 0, 3.93)]
    public void A_slight_corner_on_one_curve_hides_no_larger_crease(int rails, double off, int cornered, double about)
    {
        // Three sections, one with a corner of 0.0031 degrees at a rail: between them the surface turns there by up to a
        // thousand times that. The corner excused all of it, or all as far as the next curve
        var p = new Point3D[rails, 3];
        for (int i = 0; i < rails; i++)
            for (int j = 0; j < 3; j++)
            {
                double x = 10.0 * i / (rails - 1) + (j == 1 && i > 0 && i < rails - 1 ? off : 0), y = 5 * j;
                p[i, j] = P(x, y, 1.5 * Math.Sin(x / 3) * (1 + 0.08 * (y - 5) * (y - 5)));
            }
        var (sections, across) = Through(p);
        Point3D[] line = [.. Enumerable.Range(0, rails).Select(i => p[i, cornered])];
        sections[cornered] = Cornered(line, rails / 2, 0.0031);
        var made = NetworkSurface.Make(sections, across);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double turn = Turn(SurfaceOf(made.Value));
        Assert.Equal(about, turn, 0.03 * about);
        Assert.Equal(5, ReasonOf(made));
        var warning = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased);
        output.WriteLine(warning.Message);
        // The figure said is the largest turn there is
        Assert.True(warning.TryGetValue("angle", out double angle));
        Assert.InRange(angle, turn - 2e-5, 1.01 * turn);
        // The corner's own turn is still the curve's, and nothing is said of it: the same corner where nothing else bends
        var straight = Enumerable.Range(0, 3).Select(j => new Line(P(0, 5 * j, 0), P(10, 5 * j, 0))).ToList<IShape>();
        straight[1] = Cornered([P(0, 5, 0), P(5, 5, 0), P(10, 5, 0)], 1, 0.0031);
        var own = NetworkSurface.Make(straight, [.. new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, 0)))]);
        Assert.InRange(Turn(SurfaceOf(own.Value)), 0.003, 0.0035);
        Assert.DoesNotContain(own.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkCreased);
    }

    [Fact]
    public void A_smooth_surface_that_fails_a_check_gives_way_to_the_creased_one_that_passes_it()
    {
        // The smooth surface of this network folds. Kept in spite of that, by the tests' switch, it fails the check for
        // folds in its turn, which the creased one passes: that is built then, with the warning, and to the bit as before
        var (sections, rails) = Through(OnSphere(6, 9));
        GordonSmoothing.AskedAnyway.Value = true;
        Result<NetworkSurface> made;
        try
        {
            made = NetworkSurface.Make(sections, rails);
        }
        finally
        {
            GordonSmoothing.AskedAnyway.Value = false;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(3, ReasonOf(made));
        Assert.Contains("failed a check", made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.NetworkCreased).Message);
        var before = By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails));
        Assert.Equal(SurfaceOf(before.Value).ControlPoints.Values, SurfaceOf(made.Value).ControlPoints.Values);
        Assert.Equal(before.Value.Report.Deviation, made.Value.Report.Deviation);
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(1.1, true)]
    [InlineData(2, true)]
    [InlineData(0.8, false)]    // refused before, too, as falsely
    public void A_narrow_strip_with_slanted_crossings_is_measured_right_and_built(double width, bool isSmooth)
    {
        // 200 mm long: the smooth surface was said to be 0.24 mm from a rail it meets to 3e-13, and refused, because the
        // search for the nearest point of the rail started, and stayed, on the wrong side of a tight bend
        double[,] u = { { 0, 0, 0, 0 }, { 0.32112, 0.342485, 0.31312, 0.35546 }, { 0.654455, 0.67582, 0.646455, 0.688795 }, { 1, 1, 1, 1 } };
        double[,] v = { { 0, 0.3325, 0.6658, 1 }, { 0, 0.3532, 0.6865, 1 }, { 0, 0.3299, 0.6632, 1 }, { 0, 0.3574, 0.6907, 1 } };
        var p = new Point3D[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                p[i, j] = P(200 * u[i, j], width * v[i, j], 4 * Math.Sin(3 * u[i, j]) + 0.1 * width * v[i, j] * v[i, j]);
        var (sections, rails) = Through(p);
        Assert.True(By(GordonLaw.Linear, () => NetworkSurface.Make(sections, rails)).IsSuccess);
        var made = NetworkSurface.Make(sections, rails);
        Assert.True(made.IsSuccess, made.Error?.Message);
        output.WriteLine($"{made.Value.Report.PoleCount} poles, {made.Value.Report.Deviation.Value:G3} mm from its curves");
        Assert.Equal(isSmooth, made.Diagnostics.All(d => d.Code != ModelingDiagnostics.NetworkCreased));
        Assert.True(made.Value.Report.Deviation.Value < 1e-9);
    }

    [Theory]
    [InlineData("smooth")]
    [InlineData("creased")]
    [InlineData("rational")]
    public void The_measures_own_evaluation_is_the_kernels(string which)
    {
        // The measures sum only the poles that count, and keep the sums along a line (decision 84109): the same surface, at
        // its knots and ends too, whichever way the points come
        var (sections, rails) = which == "rational" ? Arcs(Torus, 180, 90, 5, 6) : Nose(1);
        var surface = SurfaceOf(By(which == "creased" ? GordonLaw.Linear : null, () => NetworkSurface.Make(sections, rails)).Value);
        Assert.Equal(which == "rational", surface.IsURational || surface.IsVRational);
        var sheet = new NetworkSheet(surface);
        double[] Along(IReadOnlyList<double> knots) => [.. knots, .. Enumerable.Range(0, 40).Select(k => knots[0] + (knots[^1] - knots[0]) * (k + 0.37) / 40)];
        double[] us = Along(surface.UKnots), vs = Along(surface.VKnots);
        double scale = surface.ControlPoints.Values.ToArray().Max(p => p.DistanceTo(Point3D.Origin));
        double most = 0, mostSlope = 0;
        void Compare(double u, double v)
        {
            var d = surface.Derivatives(u, v, 1);
            most = Math.Max(most, sheet.Evaluate(u, v).DistanceTo(surface.Evaluate(u, v)));
            var (point, slopeU, slopeV) = sheet.First(u, v);
            most = Math.Max(most, point.DistanceTo(d.Point));
            mostSlope = Math.Max(mostSlope, Math.Max((slopeU - d.DerivativeU).Magnitude / (scale + d.DerivativeU.Magnitude), (slopeV - d.DerivativeV).Magnitude / (scale + d.DerivativeV.Magnitude)));
        }
        foreach (double u in us)
            foreach (double v in vs)
                Compare(u, v);
        foreach (double v in vs)
            foreach (double u in us)
                Compare(u, v);
        output.WriteLine($"{most:G3} mm on {scale:G3}, slopes {mostSlope:G3}");
        Assert.True(most <= 1e-13 * scale && mostSlope <= 1e-12);
    }

    [Fact]
    public void The_kernel_warns_of_a_crease_where_arcs_join()
    {
        static Curve3D Trimmed(IShape arc)
        {
            Assert.True(arc.Edges()[0].TryGetCurve(out var curve, out var range));
            return new TrimmedCurve3D(curve!, range.Minimum, range.Maximum);
        }
        var (sections, rails) = Arcs(Torus, 180, 90, 5, 6);
        var made = Surfaces.Gordon([.. sections.Select(Trimmed)], [.. rails.Select(Trimmed)], 1e-5);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ConstructionDiagnostics.GordonCreased);
        output.WriteLine(warning.Message);
        Assert.True(warning.TryGetValue("reason", out double reason) && reason == 4);
        Assert.True(warning.TryGetValue("angle", out double angle));
        Assert.Equal(11.1, angle, 0.1);
    }
}
