// NetworkSurface (decisions 3529 to 3537): networks whose exact surface is known, checked against it by the test itself;
// grids of 2 x 2 to 6 x 6; the refusals by code with their values; adversarial near-misses; a capped tube sewn into a
// solid; and the speed of a 6 x 6 network.
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Healing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class NetworkSurfaceTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Edge Spline(params Point3D[] points) => new Spline(points).Edges()[0];

    private static Edge Arc(Point3D a, Point3D m, Point3D b) => new ThreePointArc(a, m, b).Edges()[0];

    private static IShape[] Shapes(IEnumerable<Edge> edges) => [.. edges.Select(e => (IShape)e)];

    private static FaceSurface SurfaceOf(NetworkSurface network) => network.Faces().Single().ToSurface().Value;

    // The face's surface sampled on an n x n grid of its parameters
    private static IEnumerable<Point3D> Grid(NetworkSurface network, int n = 21)
    {
        var surface = SurfaceOf(network);
        var (u, v) = surface.Bounds;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                yield return surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / n, v.Minimum + (v.Maximum - v.Minimum) * j / n);
    }

    // How far the curves are from the face, measured here: each curve's points to the face
    private static double Off(NetworkSurface network, IEnumerable<Edge> curves)
    {
        var face = network.Faces().Single();
        double largest = 0;
        foreach (var edge in curves)
        {
            var curve = edge.ToCurve();
            for (int k = 0; k <= 50; k++)
                largest = Math.Max(largest, face.DistanceTo(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 50)));
        }
        return largest;
    }

    private void Say(string name, NetworkSurface n) => output.WriteLine(FormattableString.Invariant(
        $"{name}: exact {n.Report.Exact}, deviation {n.Report.Deviation.Value:G3}, tolerance {n.Report.AppliedTolerance.Value:G3}, gap {n.Report.CornerGap:G3}, poles {n.Report.PoleCount}, ripple {n.Report.Ripple?.Value:G3}"));

    private static NetworkSurface Built(Result<NetworkSurface> made)
    {
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.True(made.Value.Faces().Single().Validate().IsValid);
        return made.Value;
    }

    // ---- Exact surfaces ----

    // z = x y / 10 over [0, 10]²: its lines along x and along y are straight, so a grid of lines gives it exactly
    private static (List<Edge> Sections, List<Edge> Rails) Saddle(int n, int m)
    {
        var sections = Enumerable.Range(0, n).Select(i => 10.0 * i / (n - 1)).Select(y => Line(P(0, y, 0), P(10, y, y))).ToList();
        var rails = Enumerable.Range(0, m).Select(j => 10.0 * j / (m - 1)).Select(x => Line(P(x, 0, 0), P(x, 10, x))).ToList();
        return (sections, rails);
    }

    [Theory]
    [InlineData(2, 2)]
    [InlineData(3, 3)]
    [InlineData(2, 5)]
    [InlineData(4, 3)]
    [InlineData(6, 6)]
    public void A_grid_of_lines_gives_the_bilinear_saddle(int n, int m)
    {
        var (sections, rails) = Saddle(n, m);
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Say($"saddle {n}x{m}", network);
        Assert.Empty(NetworkSurface.Make(Shapes(sections), Shapes(rails)).Diagnostics);
        Assert.True(network.Report.Exact);
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(p.Z - p.X * p.Y / 10) <= 1e-9, $"{p}: z {p.Z} against {p.X * p.Y / 10}");
        Assert.True(network.Report.Deviation.Value <= 1e-9);
        Assert.True(Off(network, sections.Concat(rails)) <= 1e-9);
        Assert.True(network.Faces().Single().Area > 100);
        Assert.Equal(n, network.Report.Sections.Length);
        Assert.Equal(m, network.Report.Rails.Length);
        Assert.False(network.Report.SectionsClosed);
        // One pole a crossing: polynomial at the interpolation's degree (kernel decision 3526). Before, the 6 x 6 grid was
        // rational of degree 9 (576 poles), 4 x 3 70 and 2 x 5 68, its unit weights interpolated to 1 within rounding
        Assert.Equal(n * m, network.Report.PoleCount);
    }

    [Fact]
    public void Curves_in_any_order_and_either_way_round_are_numbered_back()
    {
        var (sections, rails) = Saddle(4, 3);
        // Given out of order, some reversed
        List<Edge> s = [sections[2], Line(P(10, 0, 0), P(0, 0, 0)), sections[3], sections[1]];
        List<Edge> r = [Line(P(10, 10, 10), P(10, 0, 0)), rails[0], rails[1]];
        var network = Built(NetworkSurface.Make(Shapes(s), Shapes(r)));
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(p.Z - p.X * p.Y / 10) <= 1e-9);
        // The order across the surface runs one way or the other: y 0, 3.33, 6.67, 10 for the sections, x 0, 5, 10 for the rails
        var sectionOrder = network.Report.Sections.Select(c => c.Order).ToArray();
        int[] byY = [2, 0, 3, 1];
        Assert.True(sectionOrder.SequenceEqual(byY) || sectionOrder.SequenceEqual(byY.Select(k => 3 - k)), string.Join(",", sectionOrder));
        var railOrder = network.Report.Rails.Select(c => c.Order).ToArray();
        int[] byX = [2, 0, 1];
        Assert.True(railOrder.SequenceEqual(byX) || railOrder.SequenceEqual(byX.Select(k => 2 - k)), string.Join(",", railOrder));
        Assert.Equal([0, 1, 2, 3], network.Report.Sections.Select(c => c.Given));
        // The reversed ones run against the others
        var sr = network.Report.Sections;
        Assert.NotEqual(sr[1].Reversed, sr[0].Reversed);
        Assert.Equal(sr[0].Reversed, sr[2].Reversed);
        Assert.NotEqual(network.Report.Rails[0].Reversed, network.Report.Rails[1].Reversed);
    }

    [Theory]
    [InlineData(2, 2)]
    [InlineData(3, 4)]
    [InlineData(5, 5)]
    public void Arcs_and_lines_give_the_cylinder(int n, int m)
    {
        // Quarter arcs of radius 5 about z at heights 0..10, and lines up the cylinder at angles 0..90°
        var sections = Enumerable.Range(0, n).Select(i => 10.0 * i / (n - 1))
            .Select(z => Arc(P(5, 0, z), P(5 * Math.Cos(Math.PI / 4), 5 * Math.Sin(Math.PI / 4), z), P(0, 5, z))).ToList();
        var rails = Enumerable.Range(0, m).Select(j => Math.PI / 2 * j / (m - 1))
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Say($"cylinder {n}x{m}", network);
        Assert.True(network.Report.Exact);
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5) <= 1e-9, $"{p}");
        Assert.True(Off(network, sections.Concat(rails)) <= 1e-9);
        // A quarter of the cylinder's side: 2π·5·10/4
        Assert.Equal(Math.PI * 5 * 10 / 2, network.Faces().Single().Area, 6);
    }

    // The cube-sphere's face x = 1, radius 10: on the cube face, z = t lines and y = s lines; each lies in a plane through
    // the center, so on the sphere it is a great circle's arc
    private static (List<Edge> Sections, List<Edge> Rails) GreatCircles(double r)
    {
        double[] at = [-1, -0.5, 0, 0.5, 1];
        Point3D On(double y, double z) { double l = Math.Sqrt(1 + y * y + z * z); return P(r / l, r * y / l, r * z / l); }
        return ([.. at.Select(t => Arc(On(-1, t), On(0, t), On(1, t)))], [.. at.Select(s => Arc(On(s, -1), On(s, 0), On(s, 1)))]);
    }

    [Fact]
    public void Great_circle_arcs_build_exactly_through_both_families()
    {
        // Arcs of different spans are rational with weights that disagree where they cross: the kernel's exact
        // construction missed the sections by 0.0114 and the network was refused (decision 3529). Now the kernel lifts
        // one family's weights to agree with the other's (kernel decision 3520), and the surface holds both
        const double r = 10;
        var (sections, rails) = GreatCircles(r);
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        var network = Built(made);
        Say("sphere 5x5, exact", network);
        Assert.True(network.Report.Exact);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkApproximate);
        Assert.True(network.Report.Deviation.Value <= 1e-9 * r, $"{network.Report.Deviation.Value}");
        double off = Off(network, sections.Concat(rails));
        output.WriteLine(FormattableString.Invariant($"measured here: {off:G3}"));
        Assert.True(off <= 1e-9 * r, $"{off}");

        // The kernel's own iso lines at the curves lie on the sphere as the curves do (they were 0.0114 off it)
        Curve3D C(Edge e) { e.TryGetCurve(out var c, out var range); return new TrimmedCurve3D(c!, range.Minimum, range.Maximum); }
        var exact = Surfaces.Gordon(sections.Select(C).ToList(), rails.Select(C).ToList(), 1e-4).Value;
        Assert.False(exact.IsApproximate);
        Assert.True(exact.Deviation.Value <= 1e-9 * r, $"{exact.Deviation.Value}");
        var (ub, vb) = exact.Surface.Bounds;
        double offSphere = exact.ProfileParameters.Concat(exact.GuideParameters).Select((_, k) => k).Max(k =>
            Enumerable.Range(0, 401).Max(i =>
            {
                double w = (double)i / 400;
                var p = k < exact.ProfileParameters.Length ? exact.Surface.Evaluate(ub.Minimum + w * (ub.Maximum - ub.Minimum), exact.ProfileParameters[k])
                                                           : exact.Surface.Evaluate(exact.GuideParameters[k - exact.ProfileParameters.Length], vb.Minimum + w * (vb.Maximum - vb.Minimum));
                return Math.Abs(p.DistanceTo(Point3D.Origin) - r);
            }));
        output.WriteLine(FormattableString.Invariant($"the kernel's isos are {offSphere:G4} off the sphere"));
        Assert.True(offSphere <= 1e-9 * r, $"{offSphere}");

        // Between the curves it isn't the sphere (no interpolation of curves could be), but near it: measured, not assumed
        double sphere = Grid(network, 40).Max(p => Math.Abs(p.DistanceTo(Point3D.Origin) - r));
        output.WriteLine(FormattableString.Invariant($"off the sphere: {sphere:G3} ({sphere / r:P3} of the radius)"));
        Assert.True(sphere < 0.01 * r);
        Assert.True(network.Report.Ripple?.Value < NetworkBuilder.RippleLimit);
        // Both ways on every span of the curves and the surface, every peak refined; the ripple on every span of every
        // cell: measured (decision 3516)
        Assert.Equal(FigureBasis.Measured, network.Report.Deviation.Basis);
        Assert.All(network.Report.Sections.Concat(network.Report.Rails), c => Assert.Equal(FigureBasis.Measured, c.Deviation.Basis));
        Assert.Equal(FigureBasis.Measured, network.Report.Ripple!.Value.Basis);
    }

    [Fact]
    public void Polynomial_sections_and_rational_rails_build_exactly()
    {
        // Lane NDG's review case in modelling terms: straight-ish polynomial sections (splines through points) crossed by
        // rational rails (arcs of different spans); the kernel missed the sections by about 2% of the size
        double[] ys = [0, 3, 7, 10];
        var rails = ys.Select((y, j) => Arc(P(0, y, 0), P(5, y, 1.5 + 0.4 * j), P(10, y, 0))).ToList();
        var sections = new[] { 0.0, 2.5, 5, 7.5, 10 }.Select(x =>
        {
            // each section through its rail crossings (the arcs at that x), and one more point between
            var pts = ys.Select((y, j) => OnArc(rails[j], x)).ToList();
            pts.Insert(2, new Point3D(x, 5, 0.5 * (pts[1].Z + pts[2].Z) + 0.3));
            return Spline([.. pts]);
        }).ToList();
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        var network = Built(made);
        Say("polynomial sections, rational rails", network);
        Assert.True(network.Report.Exact);
        Assert.True(network.Report.Deviation.Value <= 1e-9 * 10, $"{network.Report.Deviation.Value}");
        Assert.True(Off(network, sections.Concat(rails)) <= 1e-9 * 10);
    }

    // The point of an arc in the plane y = const at x
    private static Point3D OnArc(Edge arc, double x)
    {
        arc.TryGetCurve(out var c, out var range);
        double lo = range.Minimum, hi = range.Maximum;
        bool rising = c!.Evaluate(hi).X > c.Evaluate(lo).X;
        for (int i = 0; i < 200; i++)
        {
            double mid = 0.5 * (lo + hi);
            if ((c.Evaluate(mid).X < x) == rising) lo = mid; else hi = mid;
        }
        return c.Evaluate(0.5 * (lo + hi));
    }

    [Fact]
    public void Closed_sections_give_a_tube_that_caps_into_the_cylinder_solid()
    {
        var sections = new[] { 0.0, 4, 10 }.Select(z => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value).ToList();
        var rails = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j)
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Say("tube", network);
        Assert.True(network.Report.SectionsClosed);
        Assert.False(network.Report.RailsClosed);
        foreach (var p in Grid(network))
            Assert.True(Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5) <= 1e-9, $"{p}");
        Assert.Equal(2 * Math.PI * 5 * 10, network.Faces().Single().Area, 6);
        // Capped by two disks and sewn: the cylinder, π r² h
        var bottom = Patch.Make([sections[0]]).Value;
        var top = Patch.Make([sections[2]]).Value;
        var solid = Enclose([network, bottom, top]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        Assert.True(solid.Value.IsValid);
        Assert.Equal(Math.PI * 25 * 10, solid.Value.Volume, 6);
    }

    // Three circles of radius 5 about z, at heights 0, 5 and 10: closed rails
    private static List<Edge> RingRails() =>
        [.. new[] { 0.0, 5, 10 }.Select(z => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value)];

    [Fact]
    public void Closed_rails_with_the_first_section_repeated_build_the_cylinder()
    {
        // The circles start at angle 0, where sections 1 and 5 lie: the same line twice, the surface's seam (decision 3541).
        // Without the repeat the kernel's exact construction fails, so this is the only exact form for closed rails
        var rails = RingRails();
        var sections = Enumerable.Range(0, 5).Select(j => Math.PI / 2 * j)
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Say("cylinder, closed rails", network);
        Assert.True(network.Report.Exact);
        Assert.True(network.Report.RailsClosed);
        foreach (var p in Grid(network, 40))
            Assert.True(Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5) <= 1e-9, $"{p}");
        Assert.True(Off(network, sections.Concat(rails)) <= 1e-9);
        // The whole side, once round: 2π·5·10
        Assert.Equal(2 * Math.PI * 5 * 10, network.Faces().Single().Area, 6);
    }

    [Fact]
    public void Two_sections_running_together_over_part_of_their_length_are_still_refused_with_closed_rails()
    {
        // Section 5 runs up section 1 (the seam's line, x = 5, y = 0) to z = 5, then leaves it for angle 0.3 at the top:
        // not the same curve, so not a seam
        var rails = RingRails();
        var sections = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j)
            .Select(a => Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var bent = new BSplineCurve3D([P(5, 0, 0), P(5, 0, 5), P(5 * Math.Cos(0.3), 5 * Math.Sin(0.3), 10)], [0.0, 1, 2], [2, 1, 2], 1);
        sections.Add(ShapeFactory.FromCurve(bent).Value);
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails)), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        Assert.True(error.TryGetValue("section", out var s) && s == 0 && error.TryGetValue("other", out var o) && o == 4);
        Assert.Contains("run together", error.Message);
        Assert.True(At(error).DistanceTo(P(5, 0, 0)) <= 1);
    }

    [Fact]
    public void A_torus_with_its_seams_repeated_passes_the_checks_and_the_kernel_says_it_can_not()
    {
        // Minor circles (sections) and major circles (rails), the first of each repeated at the other family's seam: the
        // seam rule lets both repeats through, and the kernel's exact construction then fails ordering the network, which
        // is said as the kernel's failure, not a fold
        Edge Minor(double phi) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(10 * Math.Cos(phi), 10 * Math.Sin(phi), 0),
            new Vector3D(Math.Cos(phi), Math.Sin(phi), 0), new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0)), 3)).Value;
        Edge Major(double theta) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, 3 * Math.Sin(theta)), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)),
            10 + 3 * Math.Cos(theta))).Value;
        var angles = Enumerable.Range(0, 5).Select(j => Math.PI / 2 * j).ToList();
        foreach (var allow in new[] { false, true })
        {
            var made = NetworkSurface.Make(Shapes(angles.Select(Minor)), Shapes(angles.Select(Major)), new NetworkSurfaceOptions { Fit = allow ? NetworkFit.ExactElseApproximate : NetworkFit.Exact });
            output.WriteLine(string.Join("; ", made.Diagnostics));
            Refused(made, ModelingDiagnostics.NetworkFailed);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkFolds);
        }
    }

    [Fact]
    public void A_crossing_at_a_curves_very_end_builds()
    {
        // The middle rail starts and ends on the sections' insides; the outer ones at their ends
        var (sections, rails) = Saddle(3, 3);
        var network = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Assert.Equal(0, network.Report.CornerGap, 12);
    }

    // ---- Refusals and warnings ----

    // A diagnostic's point
    private static Point3D At(Diagnostic d)
    {
        Assert.True(d.TryGetValue("x", out var x));
        Assert.True(d.TryGetValue("y", out var y));
        Assert.True(d.TryGetValue("z", out var z));
        return P(x, y, z);
    }

    private static Diagnostic Refused(Result<NetworkSurface> made, DiagnosticCode code)
    {
        Assert.False(made.IsSuccess);
        return Assert.Single(made.Diagnostics, d => d.Code == code);
    }

    [Fact]
    public void A_section_crossing_a_rail_three_times_is_refused()
    {
        // In z = 0: lines y = 0 and y = 10 and an S across, its x running 0, 7, 3, 10; rails x = 0, 5, 10
        List<Edge> sections = [Line(P(0, 0, 0), P(10, 0, 0)), Spline(P(0, 5, 0), P(7, 5.5, 0), P(3, 6, 0), P(10, 6.5, 0)), Line(P(0, 10, 0), P(10, 10, 0))];
        List<Edge> rails = [Line(P(0, 0, 0), P(0, 10, 0)), Line(P(5, 0, 0), P(5, 10, 0)), Line(P(10, 0, 0), P(10, 10, 0))];
        // The outer rails meet the S at its ends only if it starts and ends on them
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        var error = Refused(made, ModelingDiagnostics.NetworkNotGrid);
        Assert.True(error.TryGetValue("section", out var s) && s == 1);
        Assert.True(error.TryGetValue("rail", out var r) && r == 1);
        Assert.True(error.TryGetValue("count", out var c) && c == 3);
        Assert.True(error.TryGetValue("x", out var x) && Math.Abs(x - 5) < 1e-9);
        output.WriteLine(error.Message);
    }

    [Theory]
    [InlineData(0.8e-5, true)]
    [InlineData(1.2e-5, false)]
    [InlineData(1e-3, false)]
    public void A_rail_lifted_off_its_sections_builds_within_a_tenth_of_the_tolerance_and_is_refused_past_it(double lift, bool builds)
    {
        var (sections, rails) = Saddle(3, 3);
        rails[1] = Line(P(5, 0, lift), P(5, 10, 5 + lift));
        // 1e-4 given: the default is 1e-5 of the size now (decision 3703), and the meeting is a tenth of the tolerance
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Tolerance = 1e-4 });
        if (builds)
        {
            var network = Built(made);
            Assert.True(network.Report.AppliedTolerance == new AppliedTolerance(1e-4, ToleranceTerm.Given));
            Assert.Equal(lift, network.Report.CornerGap, 1e-12); // the largest of the three gaps, at y = 0
            Assert.True(network.Report.Deviation.Value <= 1e-4);
            Assert.True(Off(network, sections.Concat(rails)) <= network.Report.Deviation.Value + 1e-9);
            return;
        }
        // The lifted rail's gap to each section. At y = 5 and 10 the two are skew lines whose common normal's feet lie
        // inside both: directions (1, 0, y/10) and (0, 1, 1/2), the normal (-y/10, -1/2, 1), so lift / √1.5 and lift / 1.5.
        // At y = 0 the foot would lie before the rail's start, so the gap is at the start, straight above the line: the lift
        double[] expected = [lift, lift / Math.Sqrt(1.5), lift / 1.5];
        Assert.False(made.IsSuccess);
        var misses = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.NetworkCurvesMiss).ToList();
        Assert.Equal(expected.Count(g => g > 1e-5), misses.Count);
        Assert.All(misses, d => Assert.True(d.TryGetValue("rail", out var r) && r == 1));
        Assert.All(misses, d => Assert.True(d.TryGetValue("section", out var s) && d.TryGetValue("gap", out var g) && Math.Abs(g - expected[(int)s]) <= 1e-9 * lift + 1e-15, d.Message));
    }

    [Fact]
    public void A_tolerance_given_is_used_as_given_and_only_the_default_is_held_to_the_size()
    {
        // The saddle with its middle rail lifted 0.005: its gaps to the sections are 0.005, 0.005 / √1.5 and 0.005 / 1.5
        // (worked out above), so the largest is the lift
        const double lift = 0.005;
        var (sections, rails) = Saddle(3, 3);
        rails[1] = Line(P(5, 0, lift), P(5, 10, 5 + lift));
        // By default, 1e-4 (the network's size, 10√3, times 1e-5 is more): refused, the gap past 1e-5
        var refused = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        Assert.False(refused.IsSuccess);
        Assert.Equal(3, refused.Diagnostics.Count(d => d.Code == ModelingDiagnostics.NetworkCurvesMiss));
        // Given 0.1, it is applied as given (it was held to 1.73e-4 before): the gap is within a tenth of it, so it builds
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Tolerance = 0.1 });
        var network = Built(made);
        Say("lifted 0.005, tolerance 0.1", network);
        Assert.Equal(0.1, network.Report.AppliedTolerance.Value);
        Assert.Equal(lift, network.Report.CornerGap, 1e-12);
        Assert.True(network.Report.Deviation.Value <= 0.1);
        Assert.True(Off(network, sections.Concat(rails)) <= network.Report.Deviation.Value + 1e-9);
        // Given smaller than the default, also as given
        var (exactSections, exactRails) = Saddle(3, 3);
        var tight = Built(NetworkSurface.Make(Shapes(exactSections), Shapes(exactRails), new NetworkSurfaceOptions { Tolerance = 1e-7 }));
        Assert.Equal(1e-7, tight.Report.AppliedTolerance.Value);
        // By default on a network 1 mm across, 1e-5 times its size: its box is the unit cube, √3 across
        List<Edge> small = [Line(P(0, 0, 0), P(1, 0, 0)), Line(P(0, 1, 0), P(1, 1, 1))];
        List<Edge> smallRails = [Line(P(0, 0, 0), P(0, 1, 0)), Line(P(1, 0, 0), P(1, 1, 1))];
        var unit = Built(NetworkSurface.Make(Shapes(small), Shapes(smallRails)));
        Assert.Equal(1e-5 * Math.Sqrt(3), unit.Report.AppliedTolerance.Value, 1e-15);
    }

    [Fact]
    public void Rails_crossing_each_other_between_the_sections_are_refused()
    {
        // In z = 0: sections y = 0, 5, 10; two rails swap sides between them (x 2 -> 8 -> 2 and 8 -> 2 -> 8), each crossing
        // each section once: the surface would fold over itself
        List<Edge> sections = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, 5, 0), P(10, 5, 0)), Line(P(0, 10, 0), P(10, 10, 0))];
        List<Edge> rails = [Spline(P(2, 0, 0), P(8, 5, 0), P(2, 10, 0)), Spline(P(8, 0, 0), P(2, 5, 0), P(8, 10, 0))];
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        Assert.False(made.IsSuccess);
        output.WriteLine(string.Join("\n", made.Diagnostics));
        // Exactly, the kernel can't order such a network; the approximation it would fit folds, which is the refusal
        Refused(made, ModelingDiagnostics.NetworkFolds);
        var allowed = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Fit = NetworkFit.ExactElseApproximate });
        var fold = Refused(allowed, ModelingDiagnostics.NetworkFolds);
        Assert.True(fold.TryGetValue("y", out var y) && y > 0 && y < 10);
        output.WriteLine(fold.Message);
    }

    // Review 1, finding 1: in y = 0, sections along x at z = 0 and z = 10, run opposite ways, and rails joining their
    // starts and their ends: the rails cross at (0, 0, 5), each x = ∓5 ± 10t, z = 10t, at t = 1/2. The surface is a
    // bow-tie, whose row halfway up is that one point
    private static (List<Edge> Sections, List<Edge> Rails) BowTie() =>
        ([Line(P(-5, 0, 0), P(5, 0, 0)), Line(P(5, 0, 10), P(-5, 0, 10))], [Line(P(-5, 0, 0), P(5, 0, 10)), Line(P(5, 0, 0), P(-5, 0, 10))]);

    [Fact]
    public void Rails_crossing_in_a_bow_tie_are_refused_where_they_cross()
    {
        var (sections, rails) = BowTie();
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails)), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        Assert.True(error.TryGetValue("rail", out var a) && a == 0);
        Assert.True(error.TryGetValue("other", out var b) && b == 1);
        Assert.True(At(error).DistanceTo(P(0, 0, 5)) <= 1e-9, $"{At(error)}");
    }

    [Fact]
    public void A_pinch_inside_the_surface_is_a_fold_not_a_pole()
    {
        // The kernel's own surface through the bow-tie, given to the fold check directly: its normal vanishes along the
        // whole row v = 1/2 (the u derivative is 0 there: (1 - v)(-5 + 10u) + v(5 - 10u) = 0 for every u), inside the
        // surface, which is a pinch, not a pole
        var (sections, rails) = BowTie();
        Curve3D C(Edge e) { e.TryGetCurve(out var c, out var range); return new TrimmedCurve3D(c!, range.Minimum, range.Maximum); }
        var gordon = Surfaces.Gordon(sections.Select(C).ToList(), rails.Select(C).ToList(), 1e-5).Value;
        var caught = Assert.Throws<ModelingException>(() => NetworkBuilder.CheckFolds(gordon.Surface, [.. gordon.GuideParameters], [0, 1],
                                                                                      [.. gordon.ProfileParameters], [0, 1]));
        var error = Assert.Single(caught.Diagnostics);
        Assert.Equal(ModelingDiagnostics.NetworkFolds, error.Code);
        output.WriteLine(error.Message);
        var at = At(error);
        Assert.True(Math.Abs(at.Z - 5) <= 1e-9 && Math.Abs(at.X) <= 1e-9, $"{at}");
    }

    // Review 1, finding 2: two spirals, A at z = 0 widening from radius 10 and B at z = 10 narrowing from 20, and straight
    // rails from A(t) to B(t). Past a whole turn the sheet comes round to the angle it started at, where it passes through
    // its first turn: the rails at t = 0.5 and 0.5 + 2π lie in one half-plane and cross there
    private static Point3D SpiralA(double t) => P((10 + t) * Math.Cos(t), (10 + t) * Math.Sin(t), 0);

    private static Point3D SpiralB(double t) => P((20 - t) * Math.Cos(t), (20 - t) * Math.Sin(t), 10);

    private static (List<Edge> Sections, List<Edge> Rails) Spirals(double[] at)
    {
        double end = 2 * Math.PI + 1;
        var sa = Spline([.. Enumerable.Range(0, 61).Select(k => SpiralA(end * k / 60))]);
        var sb = Spline([.. Enumerable.Range(0, 61).Select(k => SpiralB(end * k / 60))]);
        return ([sa, sb], [.. at.Select(t => Line(SpiralA(t), SpiralB(t)))]);
    }

    [Fact]
    public void A_sheet_passing_through_itself_with_crossing_rails_is_refused_where_they_cross()
    {
        double end = 2 * Math.PI + 1;
        var (sections, rails) = Spirals([0, 0.5, 2.0, 3.5, 5.0, 0.5 + 2 * Math.PI, end]);
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails)), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        Assert.True(error.TryGetValue("rail", out var a) && a == 1);
        Assert.True(error.TryGetValue("other", out var b) && b == 5);
        // In the half-plane at angle 0.5 the rails' radii run 10.5 + 0.9 z and (10 + t1) + (10 - 2 t1) z / 10, t1 = 0.5 + 2π
        double t1 = 0.5 + 2 * Math.PI;
        double zx = (10 + t1 - 10.5) / (0.9 - (10 - 2 * t1) / 10), rx = 10.5 + 0.9 * zx;
        var expected = P(rx * Math.Cos(0.5), rx * Math.Sin(0.5), zx);
        Assert.True(At(error).DistanceTo(expected) <= 1e-9, $"{At(error)} against {expected}");
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.02)]
    public void A_sheet_crossing_itself_beside_a_boundary_section_is_refused(double f)
    {
        // Review 2, finding 2: the spirals' second turn crosses the first only a little way in from section 1 (a fraction
        // f of the way across), which the sampled fold checks missed; the proof finds the crossing (decision 3624)
        double end = 2 * Math.PI + 1, ka = 2 * f, kb = 2 * (1 - f);
        Point3D A(double t) => P((10 + ka * t) * Math.Cos(t), (10 + ka * t) * Math.Sin(t), 0);
        Point3D B(double t) => P((30 - kb * t) * Math.Cos(t), (30 - kb * t) * Math.Sin(t), 10);
        var sa = Spline([.. Enumerable.Range(0, 61).Select(k => A(end * k / 60))]);
        var sb = Spline([.. Enumerable.Range(0, 61).Select(k => B(end * k / 60))]);
        var rails = new[] { 0, 2.0, 3.5, 5.0, end }.Select(t => Line(A(t), B(t)));
        var error = Refused(NetworkSurface.Make(Shapes([sa, sb]), Shapes(rails)), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        Assert.Contains("passes through itself", error.Message);
        // Where the second turn crosses the first: in the half-plane at angle θ (0 ≤ θ ≤ 1) the rulings at θ and θ + 2π
        // run r = (10 + ka θ) + ((30 - kb θ) - (10 + ka θ)) z / 10 and the same at θ + 2π; equal where
        // z = 10 ka 2π / ((ka + kb) 2π) = 10 ka / (ka + kb) = 10 f, so close to section 1 (z = 0)
        var at = At(error);
        double angle = Math.Atan2(at.Y, at.X);
        Assert.True(Math.Abs(at.Z - 10 * f) < 0.1 && angle is > -0.01 and < 1.01, $"{at}: angle {angle}, z against {10 * f}");
    }

    // Two circles about z (radius 5 at z = 0, 3 at z = 5) and four arcs from them on to a nose at (0, 0, 8)
    private static (List<Edge> Sections, List<Edge> Rails) Nose() =>
        ([.. new[] { (0.0, 5.0), (5.0, 3.0) }.Select(c => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, c.Item1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), c.Item2)).Value)],
         [.. Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j).Select(a => Arc(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(3 * Math.Cos(a), 3 * Math.Sin(a), 5), P(0, 0, 8)))]);

    // A flat leaf: two arcs and a line from (0, 0, 0) to (10, 0, 0), meeting at both ends, and three lines across
    private static (List<Edge> Sections, List<Edge> Rails) Leaf()
    {
        // The arcs through (5, ±3): circles about (5, ∓8/3) of radius 17/3
        static double Y(double x) => -8.0 / 3 + Math.Sqrt(17.0 / 3 * 17.0 / 3 - (x - 5) * (x - 5));
        return ([.. new[] { 2.5, 5, 7.5 }.Select(x => Line(P(x, -Y(x), 0), P(x, Y(x), 0)))],
                [Arc(P(0, 0, 0), P(5, -3, 0), P(10, 0, 0)), Line(P(0, 0, 0), P(10, 0, 0)), Arc(P(0, 0, 0), P(5, 3, 0), P(10, 0, 0))]);
    }

    public static TheoryData<string, bool> Tips => new() { { "nose", false }, { "nose", true }, { "leaf", false }, { "leaf", true }, { "leaf swapped", false } };

    [Theory]
    [MemberData(nameof(Tips))]
    public void Curves_meeting_at_a_tip_are_refused_as_the_kernel_failing_there_not_as_a_fold(string which, bool allow)
    {
        // The kernel's exact construction fails, and the fit folds at the tip: said as a failure at the tip, naming the
        // curves that meet there (review 2, finding 3; decision 3542)
        var (sections, rails) = which == "nose" ? Nose() : Leaf();
        if (which == "leaf swapped")
            (sections, rails) = (rails, sections);
        Point3D[] tips = which == "nose" ? [P(0, 0, 8)] : [P(0, 0, 0), P(10, 0, 0)];
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Fit = allow ? NetworkFit.ExactElseApproximate : NetworkFit.Exact });
        var error = Refused(made, ModelingDiagnostics.NetworkFailed);
        output.WriteLine(error.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkFolds);
        Assert.True(error.TryGetValue("tip", out var tip) && tip == 1);
        Assert.Contains(tips, t => t.DistanceTo(At(error)) <= 1e-3);
        Assert.Contains("tip", error.Message);
        string family = which == "leaf swapped" ? "Sections" : "Rails";
        Assert.Contains(which == "nose" ? $"{family} 1, 2, 3 and 4 meet" : $"{family} 1, 2 and 3 meet", error.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == ConstructionDiagnostics.GordonFailed);
    }

    [Fact]
    public void A_sheet_passing_through_itself_between_its_curves_is_refused()
    {
        // The spirals without the rails at 0.5 and 0.5 + 2π: no two curves meet, yet past a whole turn the sheet still
        // comes round through its first (in the half-plane at angle 0.5 its first turn runs from radius 10.5 to 19.5 and
        // its second from 16.8 to 13.2, crossing at z = 5.04)
        double end = 2 * Math.PI + 1;
        var (sections, rails) = Spirals([0, 2.0, 3.5, 5.0, end]);
        var error = Refused(NetworkSurface.Make(Shapes(sections), Shapes(rails)), ModelingDiagnostics.NetworkFolds);
        output.WriteLine(error.Message);
        // On that crossing curve, to the chords' sag between the check's samples (the surface between the rails is near,
        // not exactly, the rulings)
        var at = At(error);
        double r = Math.Sqrt(at.X * at.X + at.Y * at.Y), angle = Math.Atan2(at.Y, at.X);
        Assert.True(Math.Abs(r - 15) < 0.1 && Math.Abs(at.Z - 5) < 0.1 && angle is > -0.01 and < 1.01, $"{at}: radius {r}, angle {angle}");
    }

    [Fact]
    public void The_kernel_fold_check_finds_the_sheets_crossing_and_says_what_it_proves_on_the_bow_tie()
    {
        Curve3D C(Edge e) { e.TryGetCurve(out var c, out var range); return new TrimmedCurve3D(c!, range.Minimum, range.Maximum); }
        Face FaceOf(List<Edge> sections, List<Edge> rails) =>
            ShapeFactory.FromSurface(Surfaces.Gordon(sections.Select(C).ToList(), rails.Select(C).ToList(), 1e-4).Value.Surface, checkResult: false).Value;
        var (ss, sr) = Spirals([0, 2.0, 3.5, 5.0, 2 * Math.PI + 1]);
        var spiral = Surfaces.Folds(FaceOf(ss, sr)).Value;
        output.WriteLine($"spiral: {spiral}");
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, spiral.Outcome);
        Assert.True(spiral.At is { } at && Math.Abs(at.Z - 5) < 0.1, $"{spiral.At}");
        var (bs, br) = BowTie();
        var bow = Surfaces.Folds(FaceOf(bs, br)).Value;
        output.WriteLine($"bow-tie: {bow}");
        // The flat bow-tie, which the sampled check missed: its normal vanishes along the row v = 1/2 inside it and turns
        // back across it; the proof says so at the pinch's middle, (0, 0, 5)
        Assert.Equal(SurfaceFoldOutcome.Folds, bow.Outcome);
        Assert.True(bow.At is { } b && b.DistanceTo(P(0, 0, 5)) <= 1e-9, $"{bow.At}");
        // The saddle, which neither folds nor crosses
        var (ls, lr) = Saddle(3, 3);
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(FaceOf(ls, lr)).Value.Outcome);
    }

    [Fact]
    public void A_surface_the_proof_can_not_settle_is_refused_not_built()
    {
        // A crease where a derivative stalls (degree 2 through (0, 0), (5, 0), (5, 0), (5, 5), extruded 10 in z): the
        // proof says NotProved ("a crease"), and the network is refused for it, never built unproved (decision 3539)
        var poles = new Grid<Point3D>(new Point3D[] {P(0, 0, 0), P(0, 0, 10), P(5, 0, 0), P(5, 0, 10), P(5, 0, 0), P(5, 0, 10), P(5, 5, 0), P(5, 5, 10) }, 4, 2);
        var crease = new BSplineSurface(poles, [0, 0.5, 1], [0, 1], [3, 1, 3], [2, 2], 2, 1);
        Assert.Equal(SurfaceFoldOutcome.NotProved, Surfaces.Folds(crease, null).Value.Outcome);
        var caught = Assert.Throws<ModelingException>(() => NetworkBuilder.ProveUnfolded(crease, [], CancellationToken.None));
        var error = Assert.Single(caught.Diagnostics, d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NetworkNotProved, error.Code);
        output.WriteLine(error.Message);
        Assert.Contains("crease", error.Message);
        Assert.Contains("isn't built unproved", error.Message);
    }

    [Fact]
    public void A_wavy_middle_rail_warns_of_ripples_and_builds()
    {
        // Sections y = 0 and 10 along x; rails x = 0, 5, 10, the middle one bulging 16 up at y = 5: across x the surface is
        // a curve through 0, 16, 0, far from each cell's Coons patch (linear across it)
        List<Edge> sections = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, 10, 0), P(10, 10, 0))];
        List<Edge> rails = [Line(P(0, 0, 0), P(0, 10, 0)), Spline(P(5, 0, 0), P(5, 5, 16), P(5, 10, 0)), Line(P(10, 0, 0), P(10, 10, 0))];
        var made = NetworkSurface.Make(Shapes(sections), Shapes(rails));
        var network = Built(made);
        Say("wavy", network);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.NetworkRipples);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.True(warning.TryGetValue("ripple", out var ripple) && ripple > 0.25 && ripple == network.Report.Ripple?.Value);
        output.WriteLine(warning.Message);
    }

    [Fact]
    public void A_time_limit_passed_throws_it()
    {
        // The exact 6 x 6 spline network takes about 0.15 s; a limit of a tick set with Cancellation.Within has passed before
        // it starts (a timer's thread may come late under load; this can't), and its first check sees the cancellation:
        // the limit reached is thrown (decision 3694)
        static Point3D H(double x, double y) => P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
        double[] at = [0, 2, 4, 6, 8, 10];
        var sections = at.Select(y => Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))])).ToList();
        var rails = at.Select(x => Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))])).ToList();
        using (Kerf.Cancellation.Within(TimeSpan.FromTicks(1)))
        {
            var stopped = Assert.Throws<TimeLimitExceededException>(() => NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions()));
            Assert.Equal(TimeSpan.FromTicks(1), stopped.Limit);
            output.WriteLine(stopped.Message);
        }
    }

    [Fact]
    public void Too_few_curves_or_a_chain_of_edges_are_argument_errors()
    {
        var (sections, rails) = Saddle(2, 2);
        Assert.ThrowsAny<ArgumentException>(() => NetworkSurface.Make(Shapes(sections.Take(1)), Shapes(rails)));
        var chain = ShapeFactory.FromEdges([Line(P(0, 0, 0), P(5, 0, 0)), Line(P(5, 0, 0), P(10, 0, 0))]).Value;
        Assert.ThrowsAny<ArgumentException>(() => NetworkSurface.Make([chain, sections[1]], Shapes(rails)));
        Assert.ThrowsAny<ArgumentException>(() => NetworkSurface.Make(Shapes(sections), Shapes(rails), new NetworkSurfaceOptions { Tolerance = 0 }));
    }

    // ---- Speed ----


    [Fact]
    public void A_six_by_six_network_of_splines_built_exactly_takes_well_under_a_second()
    {
        // A hull-like 6 x 6 network: splines through points of z = sin(x/3) cos(y/4) * 2
        static Point3D H(double x, double y) => P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
        double[] at = [0, 2, 4, 6, 8, 10];
        var sections = at.Select(y => Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))])).ToList();
        var rails = at.Select(x => Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))])).ToList();
        var first = Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
        Say("6x6 splines", first);
        const int runs = 3;
        double ms = double.MaxValue;
        for (int k = 0; k < runs; k++)
        {
            var one = Stopwatch.StartNew();
            Built(NetworkSurface.Make(Shapes(sections), Shapes(rails)));
            ms = Math.Min(ms, one.Elapsed.TotalMilliseconds);
        }
        output.WriteLine(FormattableString.Invariant($"6x6: {ms:F1} ms a network at best"));
        var watch = Stopwatch.StartNew();
        for (int k = 0; k < runs; k++)
            Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(first.Faces().Single()).Value.Outcome);
        output.WriteLine(FormattableString.Invariant($"of which the kernel's fold and crossing proof: {watch.Elapsed.TotalMilliseconds / runs:F1} ms"));
        foreach (var p in Grid(first))
            Assert.True(Math.Abs(p.Z - 2 * Math.Sin(p.X / 3) * Math.Cos(p.Y / 4)) < 0.05, $"{p}");
        // Smooth, at twice the splines' degree (kernel decision 84101): 52 x 52 poles of degree 6. Before 0.14, creased by
        // 0.112 degrees, at the splines' degree (3526): 48 x 48 poles of degree 3. Before that, rational of degree 9,
        // 270 x 270 (72,900), 1.12 to 1.29 s a network and 0.32 s of it the fold proof, against 0.14 to 0.16 s and 0.03 to
        // 0.045 s for that of degree 3 (Release, least of three, measured one after the other on the same machine)
        Assert.Equal(2704, first.Report.PoleCount);
        // What this guards: the order of magnitude of the exact build, about 0.15 s a network unloaded in Release and some
        // nine times that in Debug (its unoptimized kernel). The time is the least of three builds, the one a busy machine
        // slowed least; the bound is 1.5 s in Release and 9 s in Debug, so a build ten times slower fails in either
        Assert.True(ms < 1500 * DebugFactor * LoadFactor.Now(), $"{ms} ms at best");
    }

#if DEBUG
    private const int DebugFactor = 6;
#else
    private const int DebugFactor = 1;
#endif
}
