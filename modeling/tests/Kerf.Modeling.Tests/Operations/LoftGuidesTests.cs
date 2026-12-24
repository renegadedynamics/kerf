// The loft's tag sets, rails, automatic corner matching and two points closing to one (decisions 3280 to
// 3287): rails followed exactly (every rail test measures the loft's distance from each rail and its pole count), the
// owner's circle-to-circle case circles all the way at today's poles across, and every refusal by its code.
using System.Globalization;
using System.Numerics;
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftGuidesTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D Level(double z, double x = 0) => Frame3D.At(P(x, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));

    private static Wire Circle(double r, double z, double x = 0) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Level(z, x), r)).Value]).Value;

    // A circle as four quarter arcs: the same circle with more vertices (and so knots) than one edge has
    private static Wire Quarters(double r, double z) => ShapeFactory.FromEdges([.. Enumerable.Range(0, 4).Select(q =>
        ShapeFactory.Arc(new Circle3D(Level(z), r), Kerf.Geometry.Angle.FromDegrees(90 * q), Kerf.Geometry.Angle.FromDegrees(90 * q + 90)).Value)]).Value;

    private static Wire Ellipse(double a, double b, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(z), a, b))).Value]).Value;

    private static Wire Polygon(double z, params (double X, double Y)[] c) => ShapeFactory.Polygon([.. c.Select(p => P(p.X, p.Y, z))], closed: true).Value;

    private static Wire Square(double z) => Polygon(z, (10, 10), (-10, 10), (-10, -10), (10, -10));

    private static Wire Triangle(double z) => Polygon(z, (12, 0), (-6, 10.392304845413264), (-6, -10.392304845413264));

    private static readonly double[] Four = [0, Math.PI / 2, Math.PI, 3 * Math.PI / 2];

    private static readonly LoftInterpolation[] Rules = [LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot];

    // A rail through points at heights z0 to z1 at angle theta, radius rho(z), turned by twist(z)
    private static Curve Rail(double theta, Func<double, double> rho, double z0 = 0, double z1 = 40, int points = 17, Func<double, double>? twist = null, double scale = 1) =>
        new Spline([.. Enumerable.Range(0, points).Select(j =>
        {
            var z = z0 + (z1 - z0) * j / (points - 1);
            var a = theta + (twist?.Invoke(z) ?? 0);
            var r = rho(z);
            return P(scale * r * Math.Cos(a), scale * r * Math.Sin(a), scale * z);
        })]);

    private static double Bowed(double z, double bow = 4) => 10 + bow * Math.Sin(Math.PI * z / 40);

    // The rail's distance from the z axis where it reaches height z (by bisection on its one edge)
    private static double RadiusOnRail(Curve rail, double z)
    {
        var edge = rail.Edges()[0];
        double lo = 0, hi = 1;
        for (int i = 0; i < 200; i++)
        {
            var m = (lo + hi) / 2;
            if (edge.PositionAt(m).Z < z)
                lo = m;
            else
                hi = m;
        }
        var p = edge.PositionAt((lo + hi) / 2);
        return Math.Sqrt(p.X * p.X + p.Y * p.Y);
    }

    private static ModelLoftOptions Rails(LoftInterpolation rule, params Curve[] rails) => new() { Interpolation = rule, Rails = [.. rails.Select(r => new LoftRail(r))] };

    private static LoftedPart Built(IEnumerable<IShape> sections, ModelLoftOptions options)
    {
        var made = Loft(sections, options);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(((Shape)made.Value.Part.Solids().Single()).IsValid);
        return made.Value;
    }

    private static Diagnostic Refused(IEnumerable<IShape> sections, ModelLoftOptions options)
    {
        var made = Loft(sections, options);
        Assert.False(made.IsSuccess);
        return made.Error!;
    }

    private static double Value(Diagnostic d, string name) => d.Values.Single(x => x.Name == name).Value;

    // Every rail test: the loft follows each rail within 1e-9 of its size (the report measures it), and says its poles
    private static LoftedPart Followed(IEnumerable<IShape> sections, ModelLoftOptions options, double size = 40)
    {
        var made = Built(sections, options);
        Assert.Equal(options.Rails.Length, made.Report.Rails.Length);
        // A fitted rail is followed within its fit's 5e-8 mm (and its deviation measured against the rail as drawn)
        Assert.All(made.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, r.Fitted ? 1e-7 : 1e-9 * size));
        Assert.True(made.Report.PoleCount > 0);
        return made;
    }

    // The loft's lateral faces' points at v (each face's surface over its whole u range), of the faces whose v holds it
    private static List<Point3D> Across(LoftedPart made, double v, int each = 64)
    {
        var points = new List<Point3D>();
        foreach (var face in made.Part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b && b.VKnotSequence[0] <= v && v <= b.VKnotSequence[^1])
            {
                var (u0, u1) = (b.UKnotSequence[0], b.UKnotSequence[^1]);
                for (int i = 0; i <= each; i++)
                    points.Add(b.Evaluate(u0 + (u1 - u0) * i / each, v));
            }
        return points;
    }

    // The largest departure from a circle about the z axis through (cx, cy), and from one height
    private static (double Radius, double Height) OffCircle(List<Point3D> points, double radius, double cx = 0, double cy = 0)
    {
        double r = 0, h = 0;
        foreach (var p in points)
        {
            r = Math.Max(r, Math.Abs(Math.Sqrt((p.X - cx) * (p.X - cx) + (p.Y - cy) * (p.Y - cy)) - radius));
            h = Math.Max(h, Math.Abs(p.Z - points[0].Z));
        }
        return (r, h);
    }

    // ---- The owner's case: circle to circle, four rails consistent with a surface of revolution ----

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Circles_with_four_rails_alike_are_circles_all_the_way_at_today_s_poles_across(LoftInterpolation rule)
    {
        IShape[] sections = [Circle(10, 0), Circle(10, 40)];
        // Without rails, made split (LoftSplit): its faces are the columns the rails' faces keep (a rail is a connector,
        // so the railed loop isn't joined, decision 3511)
        var plain = LoftSplit.Made(() => Built(sections, new ModelLoftOptions { Interpolation = rule }));
        var made = Followed(sections, Rails(rule, [.. Four.Select(t => Rail(t, z => Bowed(z)))]));
        // Across, the poles are today's: each face as many poles across as without rails; along, the rail's own (17
        // points through which the spline runs, so 19 poles)
        var across = plain.Report.PoleCount / (plain.Report.LateralFaceCount * 2);
        Assert.Equal(made.Report.LateralFaceCount * across * 19, made.Report.PoleCount);
        Assert.Equal(plain.Report.LargestDegree.U, made.Report.LargestDegree.U);
        // Every curve across is a circle, of the rails' radius at its height
        for (int i = 0; i <= 20; i++)
        {
            var v = i / 20.0;
            var points = Across(made, v);
            var z = points[0].Z;
            var rail = made.Report.Rails[0];
            var (r, h) = OffCircle(points, Math.Sqrt(points[0].X * points[0].X + points[0].Y * points[0].Y));
            Assert.InRange(r, 0, 1e-12 * 40);
            Assert.InRange(h, 0, 1e-12 * 40);
        }
        Assert.All(made.Report.Rails, r => Assert.Equal(0, r.ParameterSpread.Value, 1e-12));
        Assert.All(made.Report.Rails, r => Assert.InRange(r.Strain.Value, 0.5, 1.5));
        // Its rails are its sections' only guides, so nothing it does strays past them: no overshoot warned
        Assert.DoesNotContain(Loft(sections, Rails(rule, [.. Four.Select(t => Rail(t, z => Bowed(z)))])).Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
    }

    [Theory]
    [InlineData(5, 7)]
    [InlineData(17, 19)]
    public void The_poles_along_the_loft_are_the_rail_s_own(int points, int poles)
    {
        IShape[] sections = [Circle(10, 0), Circle(10, 40)];
        // Without rails, made split (LoftSplit), as above
        var plain = LoftSplit.Made(() => Built(sections, new ModelLoftOptions()));
        var made = Followed(sections, Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z), points: points))]));
        var across = plain.Report.PoleCount / (plain.Report.LateralFaceCount * 2);
        Assert.Equal(made.Report.LateralFaceCount * across * poles, made.Report.PoleCount);
    }

    [Fact]
    public void Three_sections_and_a_twist_stay_circles()
    {
        // Under every rule, with and without a twist, on 2, 3 and 5 sections unevenly spaced (review 1, M2: NoOvershoot's
        // own slopes don't turn with the sections, so similarity is decided on the sections themselves)
        double[][] spacings = [[0, 40], [0, 13, 40], [0, 7, 20, 31, 40]];
        foreach (var rule in Rules)
            foreach (var zs in spacings)
                foreach (var twist in new[] { 0.0, Math.PI / 6 })
                {
                    var rails = Four.Select(t => Rail(t, z => Bowed(z), twist: z => twist * z / 40)).ToArray();
                    // Each section the circle through the rails at its height (the rails are splines through 17 points)
                    var sections = zs.Select(z => (IShape)Circle(RadiusOnRail(rails[0], z), z)).ToArray();
                    var made = Followed(sections, Rails(rule, rails));
                    for (int i = 0; i <= 10; i++)
                    {
                        var points = Across(made, i / 10.0);
                        Assert.InRange(OffCircle(points, Math.Sqrt(points[0].X * points[0].X + points[0].Y * points[0].Y)).Radius, 0, 1e-9);
                    }
                }
    }

    [Fact]
    public void Rails_running_past_the_ends_are_trimmed_there()
    {
        var made = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z), -5, 45, 21))]));
        Assert.All(made.Report.Rails, r => Assert.True(r.TrimmedStart && r.TrimmedEnd));
        Assert.All(made.Report.Rails, r => Assert.Equal(10, r.Crossings[0].DistanceTo(P(0, 0, 0)), 1e-9));
    }

    [Fact]
    public void A_circle_given_as_four_arcs_lofts_the_same()
    {
        var rails = Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z)))]);
        var one = Followed([Circle(10, 0), Circle(10, 40)], rails);
        var four = Followed([Quarters(10, 0), Quarters(10, 40)], rails);
        Assert.Equal(one.Part.Solids().Single().Volume, four.Part.Solids().Single().Volume, 1e-7);
        foreach (var v in new[] { 0.25, 0.5, 0.75 })
            foreach (var p in Across(four, v))
                Assert.InRange(one.Part.Solids().Single().DistanceTo(p), 0, 1e-9);
    }

    // ---- Rails that disagree, a lone rail, dissimilar sections ----

    [Fact]
    public void Between_two_rails_that_agree_the_loft_keeps_their_radius_whatever_a_third_does()
    {
        // Rail 0 bowed 6, the others 4: half way up, the loft half way between rails 1 and 2 lies at their radius, 14
        var made = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, [.. Four.Select((t, i) => Rail(t, z => Bowed(z, i == 0 ? 6 : 4)))]));
        var solid = made.Part.Solids().Single();
        var mid = global::Kerf.Modeling.Operations.Section(((IShape)made.Part).AsShape(), Frame3D.At(P(0, 0, 20), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value;
        var at135 = mid.Edges().SelectMany(e => Enumerable.Range(0, 400).Select(i => e.PositionAt(i / 399.0))).MinBy(p => Math.Abs(Math.Atan2(p.Y, p.X) - 3 * Math.PI / 4));
        Assert.Equal(14, Math.Sqrt(at135.X * at135.X + at135.Y * at135.Y), 1e-5);
        // The rails drawn alike but bowed differently reach a height at different places along their own parameters:
        // said and warned
        Assert.Contains(made.Report.Rails, r => r.ParameterSpread.Value > 0.1);
        // Rail 0's spread not below a dense measure (decision 3516): its height against rail 1's at the same fraction of
        // their parameters (both cross the sections at their ends), at 4001 places
        var (a, b) = (Rail(Four[0], z => Bowed(z, 6)).Edges()[0], Rail(Four[1], z => Bowed(z, 4)).Edges()[0]);
        double Apart(double f) => Math.Abs(a.PositionAt(f, PositionMode.Parameter).Z - b.PositionAt(f, PositionMode.Parameter).Z);
        var dense = Enumerable.Range(0, 4001).Select(i => i / 4000.0).Max(Apart);
        Console.WriteLine($"spread: stated {made.Report.Rails[0].ParameterSpread}, dense {dense:G6}");
        Assert.True(made.Report.Rails[0].ParameterSpread.Value >= dense * (1 - 1e-6), $"{made.Report.Rails[0].ParameterSpread}");
    }

    [Fact]
    public void A_lone_rail_reaches_half_way_round()
    {
        var made = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, Rail(0, z => Bowed(z))));
        var mid = global::Kerf.Modeling.Operations.Section(((IShape)made.Part).AsShape(), Frame3D.At(P(0, 0, 20), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value;
        var points = mid.Edges().SelectMany(e => Enumerable.Range(0, 400).Select(i => e.PositionAt(i / 399.0))).ToList();
        double RadiusAt(double angle) { var p = points.MinBy(q => Math.Abs(Math.Atan2(q.Y, q.X) - angle)); return Math.Sqrt(p.X * p.X + p.Y * p.Y); }
        Assert.Equal(14, RadiusAt(0), 1e-3);
        Assert.Equal(10, RadiusAt(Math.PI - 1e-3), 1e-2);
        Assert.InRange(made.Report.Rails[0].Strain.Value, 0.5, 1.5);
        // The strain, a ratio of two figures on a fixed grid, an estimate (decision 3483); the rest measured on every span,
        // every peak refined (decision 3516)
        var rail = made.Report.Rails[0];
        Assert.Equal(FigureBasis.Estimate, rail.Strain.Basis);
        Assert.All(new[] { rail.Deviation, rail.ParameterSpread, rail.CurvatureJump }, f => Assert.Equal(FigureBasis.Measured, f.Basis));
        // Not below a dense measure (decision 3516): the loft's edge along the rail, at 4001 places each refined by golden
        // section about the largest, each place's distance from the rail
        Assert.True(rail.Deviation.Value >= DenseRailDeviation(made, Rail(0, z => Bowed(z))), $"{rail.Deviation}");
    }

    // The largest distance from the rail of the loft's edge along it (the edge whose middle lies on the rail): 4001 even
    // places along the edge and every local largest refined by golden section
    private static double DenseRailDeviation(LoftedPart made, Curve rail)
    {
        var railShape = (Shape)rail.Edges()[0];
        var edge = made.Part.Edges().MinBy(e => railShape.DistanceTo(e.PositionAt(0.5)))!;
        double Off(double f) => railShape.DistanceTo(edge.PositionAt(f, PositionMode.Parameter));
        const int n = 4000;
        var y = Enumerable.Range(0, n + 1).Select(i => Off((double)i / n)).ToArray();
        double best = y.Max();
        // The largest first, so that a lower one is passed over sooner
        foreach (int i in Enumerable.Range(1, n - 1).Where(i => y[i] >= y[i - 1] && y[i] >= y[i + 1]).OrderByDescending(i => y[i]))
        {
            // Between its neighbors a peak rises above its sample by an eighth of the drop to them, were it a parabola; one
            // that couldn't reach the largest found with a rise of twice the whole drop isn't searched
            if (y[i] + 2 * (y[i] - Math.Min(y[i - 1], y[i + 1])) < best)
                continue;
            double lo = (i - 1.0) / n, hi = (i + 1.0) / n;
            for (int k = 0; k < 60; k++)
            {
                double c = hi - 0.618 * (hi - lo), d = lo + 0.618 * (hi - lo);
                var (fc, fd) = (Off(c), Off(d));
                best = Math.Max(best, Math.Max(fc, fd));
                if (fc >= fd)
                    hi = d;
                else
                    lo = c;
            }
        }
        Console.WriteLine($"rail: the dense measure {best:G6}");
        return best;
    }

    [Fact]
    public void Dissimilar_sections_follow_their_rails_exactly()
    {
        var rails = Four.Select((t, i) => Rail(t, z => { var r0 = i % 2 == 0 ? 12.0 : 8.0; var f = z / 40; return ((1 - f) * r0 + f * 10) * (1 + 0.4 * Math.Sin(Math.PI * f)); })).ToArray();
        foreach (var rule in Rules)
            Followed([Ellipse(12, 8, 0), Circle(10, 40)], Rails(rule, rails));
    }

    [Fact]
    public void Tiny_and_huge_lofts_follow_their_rails_alike()
    {
        foreach (var scale in new[] { 1e-3, 1e3 })
        {
            var made = Followed([Circle(10 * scale, 0), Circle(10 * scale, 40 * scale)],
                                Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z), scale: scale))]), 40 * scale);
            var points = Across(made, 0.5);
            Assert.InRange(OffCircle(points, 14 * scale).Radius, 0, 1e-11 * scale);
        }
    }

    [Fact]
    public void Lofts_with_rails_built_together_build_the_same_poles()
    {
        var hashes = new string[8];
        Parallel.For(0, 8, i => hashes[i] = ControlledLoftTests.PolesHash(Followed([Circle(10, 0), Circle(10, 40)],
            Rails(LoftInterpolation.Smooth, [.. Four.Select((t, k) => Rail(t, z => Bowed(z, k == 0 ? 6 : 4)))])).Part.Solids().Single()));
        Assert.All(hashes, h => Assert.Equal(hashes[0], h));
    }

    // ---- Five sections spaced unlike the rails' crossings: a Möbius map per span, slope-continuous at the sections ----

    [Fact]
    public void Rails_spaced_unlike_the_sections_are_followed_exactly_and_the_curvature_break_is_said()
    {
        double[] zs = [0, 10, 20, 30, 40];
        double[] rs = [10, 12, 14, 12, 10];
        double Radius(double z) { double s = 0; for (int i = 0; i < 5; i++) { double l = 1; for (int j = 0; j < 5; j++) if (j != i) l *= (z - zs[j]) / (zs[i] - zs[j]); s += l * rs[i]; } return s; }
        var rails = Four.Select((t, k) => Rail(t, z => Radius(z) + (k == 0 ? 4 : 2) * Math.Abs(Math.Sin(Math.PI * 4 * z / 40)))).ToArray();
        var made = Loft([.. zs.Select((z, i) => (Shape)Circle(rs[i], z))], Rails(LoftInterpolation.Smooth, rails));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.All(made.Value.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, 1e-9 * 40));
        // Said always, and warned under Smooth past rounding
        Assert.All(made.Value.Report.Rails, r => Assert.True(r.CurvatureJump.Value >= 0));
        if (made.Value.Report.Rails.Any(r => r.CurvatureJump.Value > 1e-7))
            Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftRailCurvatureBreak);
    }

    [Fact]
    public void Rails_by_height_even_rails_drawn_with_different_spacing_at_a_cost_in_poles()
    {
        var rails = Four.Select((t, i) => Rail(t, z => Bowed(z, i == 0 ? 6 : 4))).ToArray();
        var asDrawn = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, rails));
        var byHeight = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, rails) with { RailsByHeight = true });
        Assert.All(byHeight.Report.Rails, r => Assert.True(r.Fitted));
        Assert.All(byHeight.Report.Rails, r => Assert.InRange(r.ParameterSpread.Value, 0, 1e-6));
        Assert.True(byHeight.Report.PoleCount > asDrawn.Report.PoleCount);
    }

    [Theory]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Rails_by_height_are_fitted_as_smooth_as_the_loft_is_at_its_sections(LoftInterpolation rule)
    {
        // Review 4, SHOULD 3: bowed rails twisted 30°, sections at 0, 9, 26 and 40 (and at 0, 7, 20, 31 and 40), by height.
        // The loft's height along it turns at each section (Straight's; NoOvershoot's slope runs on, its curvature
        // doesn't), which a cubic fit smooth across the section met only by halving its spans there, to 4e-7, slivers the
        // fold proof couldn't part: Straight was refused. Fitted as smooth as the loft is there, it builds, in fewer poles
        foreach (var heights in new[] { new double[] { 0, 9, 26, 40 }, [0, 7, 20, 31, 40] })
        {
            var rails = Four.Select(t => Rail(t, z => Bowed(z), twist: z => Math.PI / 6 * z / 40)).ToArray();
            var made = Followed([.. heights.Select(z => (IShape)Circle(RadiusOnRail(rails[0], z), z))], Rails(rule, rails) with { RailsByHeight = true });
            Assert.All(made.Report.Rails, r => Assert.True(r.Fitted));
            Assert.InRange(made.Report.PoleCount, 1, 5000);
        }
    }

    [Fact]
    public void Rails_on_different_parameters_warn_once_with_the_cost_and_the_remedy()
    {
        // Review 2, S6: ellipse to circle, the rails splines whose parameters differ along the loft; one warning for the loft
        // with its poles, about how many rails on one parameter would give, and the remedy that works
        var rails = Four.Select((t, i) => Rail(t, z => { var r0 = i % 2 == 0 ? 12.0 : 8.0; var f = z / 40; return ((1 - f) * r0 + f * 10) * (1 + 0.4 * Math.Sin(Math.PI * f)); })).ToArray();
        var made = Loft([Ellipse(12, 8, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, rails));
        Assert.True(made.IsSuccess, made.Error?.Message);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftRailParametersDiffer);
        Assert.Equal(made.Value.Report.PoleCount, Value(warning, "poles"));
        Assert.InRange(Value(warning, "lighter"), 1, Value(warning, "poles") - 1);
        Assert.Contains("one parameter", warning.Message);
        Assert.DoesNotContain("RailsByHeight", warning.Message);
    }

    // ---- Open sections, holes, point ends ----

    [Fact]
    public void Open_sections_holes_and_point_ends_take_rails()
    {
        // An open half circle with rails at its ends and middle: a surface
        var arc = (double z) => ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Level(z), 10), Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(180)).Value]).Value;
        var sheet = SurfaceLoft([arc(0), arc(40)], Rails(LoftInterpolation.Smooth, [.. new[] { 0, Math.PI / 2, Math.PI }.Select(t => Rail(t, z => Bowed(z)))]));
        Assert.True(sheet.IsSuccess, sheet.Error?.Message);
        Assert.All(sheet.Value.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, 1e-9 * 40));
        // A face with a hole: the outer follows its rails, the hole is carried through as without them
        var holed = (double z) => ShapeFactory.FromWires(Circle(10, z), [Circle(4, z)], fix: true).Value;
        Followed([holed(0), holed(40)], Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z)))]));
        // Circles to a point, the rails ending there
        var tip = ShapeFactory.VertexAt(P(0, 0, 40));
        Followed([Circle(10, 0), Circle(10, 20), tip], Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => z <= 20 ? 10 + Math.Sin(Math.PI * z / 20) : 10 * Math.Sqrt(Math.Max(0, 1 - (z - 20) / 20))))]));
    }

    // ---- Review 1: a rail in a section's plane doesn't hang; leaning ends; the overshoot allowance; fitted rails ----

    [Fact]
    public void A_rail_lying_in_a_section_s_plane_is_refused_at_once()
    {
        Curve[] rails =
        [
            new Spline([P(10, 0, 0), P(12, 0, 0), P(14, 0, 0)]),
            new Spline([P(20, 0, 0), P(22, 0, 0), P(24, 0, 0)]),
            new Curve((Shape)ShapeFactory.Polygon([P(10, 0, 0), P(14, 0, 0), P(14, 0, 40), P(10, 0, 40)], closed: false).Value),
        ];
        foreach (var rail in rails)
        {
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var made = Loft([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, rail));
            Assert.False(made.IsSuccess);
            Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.LoftRailUnsettled, ModelingDiagnostics.LoftRailOffSection, ModelingDiagnostics.LoftRailNotSmooth });
            Assert.InRange(watch.Elapsed.TotalSeconds, 0, 5);
        }
    }

    [Fact]
    public void Rails_set_the_speed_of_a_leaning_end()
    {
        // Circles r10 whose centres run along f(z), the top one at x 6; four rails, translates of one another, each leaving
        // the first section along (0.3, 0, 1) as the end asks: the loft leaves it at the rails' velocity, exactly
        var lean = new Vector3D(0.3, 0, 1);
        double F(double z) => 0.3 * z - 6 * (z / 40) * (z / 40);
        Curve RailAt(double t) => new Spline([.. Enumerable.Range(0, 9).Select(j =>
        {
            var z = 40.0 * j / 8;
            var p = P(10 * Math.Cos(t) + F(z), 10 * Math.Sin(t), z);
            return j == 0 ? new SplinePoint(p) { Tangents = [new SplineTangent.Along(lean)] } : new SplinePoint(p);
        })]);
        var made = Followed([Circle(10, 0), Circle(10, 40, F(40))], new ModelLoftOptions { Rails = [.. Four.Select(t => new LoftRail(RailAt(t)))], Start = new SectionCondition.Along(lean) });
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-5);
        // Rails leaving at different speeds can't hold it, and say so
        Curve Bulging(double t) => new Spline([
            new SplinePoint(P(10 * Math.Cos(t), 10 * Math.Sin(t), 0)) { Tangents = [new SplineTangent.Along(lean)] },
            new SplinePoint(P(3 + 12 * Math.Cos(t), 12 * Math.Sin(t), 20)),
            new SplinePoint(P(6 + 10 * Math.Cos(t), 10 * Math.Sin(t), 40))]);
        var refused = Refused([Circle(10, 0), Circle(10, 40, 6)], new ModelLoftOptions { Rails = [.. Four.Select(t => new LoftRail(Bulging(t)))], Start = new SectionCondition.Along(lean) });
        // (their parts across the section agree, all nothing, but they leave at different speeds, so between them the surface
        // as made misses the condition, by 0.47°: said as that, with the remedy; review 3)
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, refused.Code);
        Assert.Contains("at different speeds", refused.Message);
        // (and names RailsByHeight, the simplest remedy, which builds it just below; review 4)
        Assert.Contains("RailsByHeight", refused.Message);
        // The largest over the least of the four rails' natural tangent lengths, worked out apart from their points (1.21321)
        // (1.250 to 1.260 while those lengths were OCCT's, which change with the turn: decision 3652)
        Assert.InRange(Value(refused, "speeds"), 1.213, 1.214);
        // By height, the rails leave at one speed for one step up the loft, each along its own tangent (review 3: the fit
        // kept their crossings and their end tangents), so it builds and holds the condition
        var byHeight = Followed([Circle(10, 0), Circle(10, 40, 6)], new ModelLoftOptions { Rails = [.. Four.Select(t => new LoftRail(Bulging(t)))], Start = new SectionCondition.Along(lean), RailsByHeight = true });
        Assert.InRange(byHeight.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-5);
    }

    [Fact]
    public void Rails_scaling_the_sections_aren_t_warned_as_overshoot()
    {
        // Ellipse to circle, the rails scaling the loft by up to 1.4 (review 1, S2: the allowance is the rails' scaling)
        var rails = Four.Select((t, i) => Rail(t, z => { var r0 = i % 2 == 0 ? 12.0 : 8.0; var f = z / 40; return ((1 - f) * r0 + f * 10) * (1 + 0.4 * Math.Sin(Math.PI * f)); })).ToArray();
        foreach (var rule in Rules)
        {
            var made = Loft([Ellipse(12, 8, 0), Circle(10, 40)], Rails(rule, rails));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        }
    }

    [Fact]
    public void A_fitted_rail_s_deviation_is_measured_against_the_rail_as_drawn()
    {
        var rails = Four.Select((t, i) => Rail(t, z => Bowed(z, i == 0 ? 6 : 4))).ToArray();
        var made = Followed([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, rails) with { RailsByHeight = true });
        // Within the fit's tolerance of the drawn rail, and not the fit's own rounding
        Assert.All(made.Report.Rails, r => Assert.InRange(r.Deviation.Value, 1e-12, 1e-7));
    }

    [Fact]
    public void Corners_are_matched_round_the_sections_however_they_are_turned()
    {
        // A square to a triangle turned 60°: its corners within 15° of three of the square's, so no join turns past 45°
        foreach (var turn in new[] { 0.0, 40, 50, 60 })
        {
            var a = turn * Math.PI / 180;
            var triangle = Polygon(20, [.. Enumerable.Range(0, 3).Select(i => (12 * Math.Cos(a + 2 * Math.PI * i / 3), 12 * Math.Sin(a + 2 * Math.PI * i / 3)))]);
            var made = Built([Square(0), triangle], new ModelLoftOptions());
            foreach (var c in made.Report.Connectors.Where(c => !c.IsSeam))
            {
                var angle = Math.Abs(Math.Atan2(c.To.Y, c.To.X) - Math.Atan2(c.From.Y, c.From.X)) * 180 / Math.PI;
                Assert.InRange(Math.Min(angle, 360 - angle), 0, 45 + 1e-6);
            }
        }
    }

    [Fact]
    public void Corners_are_matched_by_angle_about_the_loft_wherever_each_section_s_seam_is()
    {
        // Review 2, S5: a square to a triangle turned by 0 to 110°, each triangle drawn from each of its corners in turn (so its
        // seam is anywhere): matched by angle about the loft, no join turns past 45° and the twist stays within 15°. Matched
        // by fractions from each seam, the triangle turned 30° drawn from its top corner joined across 75°, twisted 45°
        static Point3D On(double r, double degrees, double z) => P(r * Math.Cos(degrees * Math.PI / 180), r * Math.Sin(degrees * Math.PI / 180), z);
        var square = ShapeFactory.Polygon([.. new[] { 45.0, 135, 225, 315 }.Select(a => On(16 / Math.Sqrt(2), a, 0))], closed: true).Value;
        static double Turn(LoftReport.Connector c)
        {
            var angle = Math.IEEERemainder(Math.Atan2(c.To.Y, c.To.X) - Math.Atan2(c.From.Y, c.From.X), 2 * Math.PI) * 180 / Math.PI;
            return Math.Abs(angle);
        }
        for (int turn = 0; turn < 120; turn += 10)
            for (int start = 0; start < 3; start++)
            {
                var triangle = ShapeFactory.Polygon([.. Enumerable.Range(0, 3).Select(i => On(10, 90 + turn + 120 * ((i + start) % 3), 20))], closed: true).Value;
                var made = Built([square, triangle], new ModelLoftOptions());
                Assert.All(made.Report.Connectors, c => Assert.InRange(Turn(c), 0, 45 + 1e-6));
                Assert.InRange(Math.Abs(made.Report.Twists.Single().Degrees), 0, 15 + 1e-6);
            }
        // A pentagon to a square, both symmetric about the x axis: no twist, and no join past 27° (by fractions: 63° and 36°)
        var pentagon = ShapeFactory.Polygon([.. Enumerable.Range(0, 5).Select(i => On(10, 72 * i + 18, 0))], closed: true).Value;
        var square20 = ShapeFactory.Polygon([.. new[] { 45.0, 135, 225, 315 }.Select(a => On(16 / Math.Sqrt(2), a, 20))], closed: true).Value;
        var both = Built([pentagon, square20], new ModelLoftOptions());
        Assert.All(both.Report.Connectors, c => Assert.InRange(Turn(c), 0, 27 + 1e-6));
        Assert.InRange(Math.Abs(both.Report.Twists.Single().Degrees), 0, 0.01);
    }

    // Review 3: the pairing mustn't hang on how the whole loft is turned; review 4: nor on how it is mirrored or drawn. An
    // L, a T and a square to a square, a square and a dodecagon to a triangle, and a 2:1 rectangle and a dodecagon to a
    // hexagon, each turned whole by 0, 90, 180 and 270°, mirrored, both loops reversed, and each section drawn from each of
    // its vertices: one volume in every variant. The L's corner nearest the square's fourth is its reflex one, which a
    // convex corner doesn't join (review 4, SHOULD 1), and its two convex neighbors tie as mirror images: the same volume
    // as before 0.12 either way, twisted 11.25°. The rectangle's corners each lie halfway between two of the hexagon's, a
    // tie three ways (twist 15°, −15° and 0°, two ways of 0°), and the dodecagon's tie two ways with the triangle's and
    // the hexagon's (review 4, SHOULD 2): each settled by the least twist, then the least spread of all the connectors
    [Theory]
    [InlineData("L", 7000.0)]
    [InlineData("T", 6088.395061728395)]
    [InlineData("triangle", 3750.0423396407314)]
    [InlineData("dodecagon to triangle", 4560.098687991814)]
    [InlineData("rectangle to hexagon", 6661.964894633164)]
    [InlineData("dodecagon to hexagon", 5577.629445112841)]
    public void Corner_matching_is_the_same_however_the_loft_is_turned_mirrored_or_drawn(string shape, double volume)
    {
        static (double X, double Y)[] Regular(int n, double r, double degrees) =>
            [.. Enumerable.Range(0, n).Select(i => (r * Math.Cos((degrees + 360.0 * i / n) * Math.PI / 180), r * Math.Sin((degrees + 360.0 * i / n) * Math.PI / 180)))];
        (double X, double Y)[] first = shape switch
        {
            "L" => [(10, 10), (0, 10), (0, 0), (-10, 0), (-10, -10), (10, -10)],
            "T" => [(10, 10), (-10, 10), (-10, 4), (-3, 4), (-3, -10), (3, -10), (3, 4), (10, 4)],
            "rectangle to hexagon" => [(14, 7), (-14, 7), (-14, -7), (14, -7)],
            "dodecagon to triangle" or "dodecagon to hexagon" => Regular(12, 10, 15),
            _ => [(8, 8), (-8, 8), (-8, -8), (8, -8)],
        };
        (double X, double Y)[] second = shape switch
        {
            "triangle" => [(0, 10), (-10 * Math.Sqrt(3) / 2, -5), (10 * Math.Sqrt(3) / 2, -5)],
            "dodecagon to triangle" => Regular(3, 11, 90),
            "rectangle to hexagon" or "dodecagon to hexagon" => Regular(6, 10, 0),
            _ => [(10, 10), (-10, 10), (-10, -10), (10, -10)],
        };
        static (double X, double Y) Turned((double X, double Y) q, double degrees)
        {
            var a = degrees * Math.PI / 180;
            return (q.X * Math.Cos(a) - q.Y * Math.Sin(a), q.X * Math.Sin(a) + q.Y * Math.Cos(a));
        }
        static (double X, double Y)[] From((double X, double Y)[] q, int k) => [.. q.Skip(k).Concat(q.Take(k))];
        var variants = new List<((double X, double Y)[] A, (double X, double Y)[] B)>();
        foreach (var turn in new[] { 0.0, 90, 180, 270 })
            variants.Add(([.. first.Select(q => Turned(q, turn))], [.. second.Select(q => Turned(q, turn))]));
        variants.Add(([.. first.Select(q => (-q.X, q.Y)).Reverse()], [.. second.Select(q => (-q.X, q.Y)).Reverse()]));
        variants.Add(([.. first.Reverse()], [.. second.Reverse()]));
        for (int k = 1; k < first.Length; k++)
            variants.Add((From(first, k), second));
        for (int k = 1; k < second.Length; k++)
            variants.Add((first, From(second, k)));
        var volumes = variants.Select(x => Built([Polygon(0, x.A), Polygon(20, x.B)], new ModelLoftOptions()).Part.Solids().Single().Volume).ToList();
        Assert.All(volumes, x => Assert.Equal(volume, x, 1e-6));
    }

    [Fact]
    public void A_reflex_corner_joins_a_reflex_corner_or_none_and_no_join_moves_past_0_15_of_a_turn_in_place()
    {
        // Review 4, SHOULD 1. A reflex corner (turning back a quarter) joins the reflex one, though a convex one is nearer
        Assert.Equal([1], Kerf.Modeling.ControlledLoft.MatchCorners([(0.5, -Math.PI / 2)], [(0.45, Math.PI / 2), (0.9, -Math.PI / 2)]));
        // A T to a square: the T's foot to the square's bottom corners, untwisted (the volume of those joins as made by
        // hand); not, as before, its reflex corner to a corner of the square, turned 65°
        var t = Built([Polygon(0, (10, 10), (-10, 10), (-10, 4), (-3, 4), (-3, -10), (3, -10), (3, 4), (10, 4)), Square(20)], new ModelLoftOptions());
        Assert.Equal(6088.395061728395, t.Part.Solids().Single().Volume, 1e-6);
        Assert.InRange(Math.Abs(t.Report.Twists.Single().Degrees), 0, 1e-6);
        // A long L and a Z to a triangle: no join moves past 0.15 of a turn in place (their connectors turned 68° and 154°
        // about the sections' centroids): a join that far is left out, its corner landing within the other's edge
        static (double X, double Y) Centroid((double X, double Y)[] q)
        {
            double a = 0, x = 0, y = 0;
            for (int i = 0; i < q.Length; i++)
            {
                var ((x0, y0), (x1, y1)) = (q[i], q[(i + 1) % q.Length]);
                var c = x0 * y1 - x1 * y0;
                (a, x, y) = (a + c, x + (x0 + x1) * c, y + (y0 + y1) * c);
            }
            return (x / (3 * a), y / (3 * a));
        }
        (double X, double Y)[] triangle = [(0, 11), (-11 * Math.Sqrt(3) / 2, -5.5), (11 * Math.Sqrt(3) / 2, -5.5)];
        foreach (var shape in new (double X, double Y)[][]
        {
            [(12, 3), (-12, 3), (-12, -9), (-6, -9), (-6, -3), (12, -3)],
            [(10, 10), (-10, 10), (-10, 3), (2, 3), (-10, -10), (10, -10), (10, -3), (-2, -3)],
        })
        {
            var made = Built([Polygon(0, shape), Polygon(20, triangle)], new ModelLoftOptions());
            var (from, to) = (Centroid(shape), Centroid(triangle));
            Assert.All(made.Report.Connectors, c => Assert.InRange(
                Math.Abs(Math.IEEERemainder(Math.Atan2(c.To.Y - to.Y, c.To.X - to.X) - Math.Atan2(c.From.Y - from.Y, c.From.X - from.X), 2 * Math.PI)) * 180 / Math.PI, 0, 54));
        }
    }

    [Fact]
    public void Corner_ties_go_to_the_least_twist_then_the_least_spread()
    {
        // Review 4, SHOULD 2, ties of lofts that aren't mirror images settled by the shapes alone. A 2:1 rectangle to a
        // hexagon: of the three twists, 0°, and of its two ways, the one symmetric about both axes (the hexagon's corners
        // left over land at the middles of the rectangle's short sides)
        static Point3D On(double r, double degrees, double z) => P(r * Math.Cos(degrees * Math.PI / 180), r * Math.Sin(degrees * Math.PI / 180), z);
        var hexagon = ShapeFactory.Polygon([.. Enumerable.Range(0, 6).Select(i => On(10, 60 * i, 20))], closed: true).Value;
        var rectangle = Built([Polygon(0, (14, 7), (-14, 7), (-14, -7), (14, -7)), hexagon], new ModelLoftOptions());
        Assert.InRange(Math.Abs(rectangle.Report.Twists.Single().Degrees), 0, 0.01);
        Assert.Contains(rectangle.Report.Connectors, c => c.From.DistanceTo(P(14, 7, 0)) < 1e-9 && c.To.DistanceTo(On(10, 60, 20)) < 1e-9);
        Assert.Contains(rectangle.Report.Connectors, c => c.From.DistanceTo(P(-14, -7, 0)) < 1e-9 && c.To.DistanceTo(On(10, 240, 20)) < 1e-9);
        // A dodecagon to a triangle: 5°, not 15°; to a hexagon, and a plus to a square: untwisted
        var dodecagon = ShapeFactory.Polygon([.. Enumerable.Range(0, 12).Select(i => On(10, 30 * i + 15, 0))], closed: true).Value;
        var triangle = ShapeFactory.Polygon([.. Enumerable.Range(0, 3).Select(i => On(11, 120 * i + 90, 20))], closed: true).Value;
        Assert.Equal(5, Math.Abs(Built([dodecagon, triangle], new ModelLoftOptions()).Report.Twists.Single().Degrees), 0.01);
        Assert.InRange(Math.Abs(Built([dodecagon, hexagon], new ModelLoftOptions()).Report.Twists.Single().Degrees), 0, 0.01);
        var plus = Polygon(0, (3, 10), (-3, 10), (-3, 3), (-10, 3), (-10, -3), (-3, -3), (-3, -10), (3, -10), (3, -3), (10, -3), (10, 3), (3, 3));
        Assert.InRange(Math.Abs(Built([plus, Square(20)], new ModelLoftOptions()).Report.Twists.Single().Degrees), 0, 0.01);
    }

    // ---- Refusals ----

    [Fact]
    public void A_rail_that_misses_or_crosses_a_section_twice_is_refused_naming_it()
    {
        var off = Refused([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, Rail(0, z => Bowed(z) + 0.01 * (1 - z / 40))));
        Assert.Equal(ModelingDiagnostics.LoftRailOffSection, off.Code);
        Assert.Equal(0, Value(off, "section"));
        Assert.Equal(0.01, Value(off, "distance"), 1e-6);
        // A rail lying in the first section's plane, 10 to 14 mm off the circle: the distance is the nearest it comes
        // (review 2: not from the section's piece midpoints, which said 30 mm)
        var away = Refused([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, new Spline([P(20, 0, 0), P(22, 0, 0), P(24, 0, 0)])));
        Assert.Equal(ModelingDiagnostics.LoftRailOffSection, away.Code);
        Assert.Equal(10, Value(away, "distance"), 1e-6);
        // A rail on the cylinder that climbs past the middle section, comes back down through it and climbs again
        // A rail in the squares' side x = 10 that climbs past the middle section, comes back down through it and climbs again
        var wavy = new Spline([P(10, -5, 0), P(10, -3, 25), P(10, 0, 15), P(10, 3, 40)]);
        var twice = Refused([Square(0), Square(20), Square(40)], Rails(LoftInterpolation.Smooth, wavy));
        Assert.Equal(ModelingDiagnostics.LoftRailCrossesTwice, twice.Code);
        Assert.Equal(1, Value(twice, "section"));
        // A rail through a hole is refused as such: rails run on outer wires only, in this release
        var holed = (double z) => ShapeFactory.FromWires(Circle(10, z), [Circle(4, z)], fix: true).Value;
        var hole = Refused([holed(0), holed(40)], Rails(LoftInterpolation.Smooth, Rail(0, z => 4)));
        Assert.Equal(ModelingDiagnostics.LoftRailOffSection, hole.Code);
        Assert.Equal(0, Value(hole, "hole"));
        Assert.Contains("outer wires only", hole.Message);
    }

    [Fact]
    public void Rails_that_cross_are_refused()
    {
        // Rails 0 and 1 swap their places round the section between the first and the last
        var a = Rail(0, z => 10, twist: z => Math.PI / 2 * z / 40 * 1.5);
        var b = Rail(Math.PI / 2, z => 10, twist: z => -Math.PI / 4 * z / 40);
        var crossed = Refused([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, a, b));
        Assert.Equal(ModelingDiagnostics.LoftRailsCross, crossed.Code);
    }

    [Fact]
    public void A_rail_against_its_end_s_condition_is_refused()
    {
        // The section's normal is z; the rail leaves the first section leaning outward
        var options = Rails(LoftInterpolation.Smooth, [.. Four.Select(t => Rail(t, z => Bowed(z)))]) with { Start = new SectionCondition.Perpendicular() };
        var refused = Refused([Circle(10, 0), Circle(10, 40)], options);
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, refused.Code);
    }

    [Fact]
    public void Rails_moving_the_section_alike_across_hold_their_end_s_condition()
    {
        // Review 2, S1: rails leaving square to the section at different speeds (bows 3/2/2/2) move it across alike (not at
        // all), so a Perpendicular end holds; and rails flaring off a cone's face alike (one growth about the centre) hold its
        // Tangent end, as the loft without rails does
        Curve Square(double t, double bow) => new Spline([
            new SplinePoint(P(10 * Math.Cos(t), 10 * Math.Sin(t), 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, 1))] },
            new SplinePoint(P((10 + bow) * Math.Cos(t), (10 + bow) * Math.Sin(t), 20)),
            new SplinePoint(P(10 * Math.Cos(t), 10 * Math.Sin(t), 40))]);
        var square = Followed([Circle(10, 0), Circle(10, 40)], new ModelLoftOptions { Rails = [.. Four.Select((t, i) => new LoftRail(Square(t, i == 0 ? 3 : 2)))], Start = new SectionCondition.Perpendicular() });
        Assert.InRange(square.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-6);
        var draft = Math.Tan(Math.PI / 12);
        var cone = (Shape)new Cone(10, 10 + 20 * draft, 20);
        var face = cone.Faces().MaxBy(f => f.Area)!;
        var top = cone.Faces().SelectMany(f => f.Vertices()).Max(v => v.Point.Z);
        var r0 = 10 + 20 * draft;
        Curve Flare(double t) => new Spline([
            new SplinePoint(P(r0 * Math.Cos(t), r0 * Math.Sin(t), top)) { Tangents = [new SplineTangent.Along(new Vector3D(draft * Math.Cos(t), draft * Math.Sin(t), 1))] },
            new SplinePoint(P((r0 + 4) * Math.Cos(t), (r0 + 4) * Math.Sin(t), top + 20)),
            new SplinePoint(P(r0 * Math.Cos(t), r0 * Math.Sin(t), top + 40))]);
        var flared = Followed([Circle(r0, top), Circle(r0, top + 40)], new ModelLoftOptions { Rails = [.. Four.Select(t => new LoftRail(Flare(t)))], Start = new SectionCondition.Tangent([face]) });
        Assert.InRange(flared.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-5);
    }

    [Fact]
    public void A_ring_takes_no_rails()
    {
        var ring = Enumerable.Range(0, 3).Select(i => (Shape)Circle(5, 0, 30 * i)).ToList();
        KerfAssert.Throws<ArgumentException>(() => new ModelLoftOptions { Rails = [null!] });
        var refused = Loft(ring, new ModelLoftOptions { Closed = true, Rails = [new LoftRail(Rail(0, z => 10))] });
        Assert.False(refused.IsSuccess);
    }

    [Fact]
    public void A_rail_forcing_a_ridge_warns_of_its_strain()
    {
        // Two rails 10° apart, one bowed 4, the other not: the loft bends sharply between them
        var made = Loft([Circle(10, 0), Circle(10, 40)], Rails(LoftInterpolation.Smooth, Rail(0, z => Bowed(z)), Rail(Math.PI / 18, z => 10)));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Value.Report.Rails, r => r.Strain.Value > 5);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftRailStrained);
    }

    // ---- Tag sets ----

    private static Curve Tagged(Wire w, params (string Tag, Point3D At)[] tags)
    {
        var curve = new Curve((Shape)w);
        foreach (var (tag, at) in tags)
            curve = curve.WithTag(tag, curve.Vertices().MinBy(v => v.Point.DistanceTo(at)));
        return curve;
    }

    private static readonly ModelLoftOptions FourTags = new() { Tags = ["A", "B", "C", "D"] };

    [Fact]
    public void Tag_sets_join_their_points_and_say_so()
    {
        foreach (var rule in Rules)
        {
            var made = Built([
                Tagged(Square(0), ("A", P(10, 10, 0)), ("B", P(-10, 10, 0)), ("C", P(-10, -10, 0)), ("D", P(10, -10, 0))),
                Tagged(Square(20), ("A", P(-10, 10, 20)), ("B", P(-10, -10, 20)), ("C", P(10, -10, 20)), ("D", P(10, 10, 20)))],
                FourTags with { Interpolation = rule });
            // A quarter turn, each tag's corners joined
            Assert.Equal(["A", "B", "C", "D"], made.Report.Connectors.Where(c => c.Tag is not null).Select(c => c.Tag).Order());
            var a = made.Report.Connectors.Single(c => c.Tag == "A");
            Assert.Equal(0, a.From.DistanceTo(P(10, 10, 0)), 1e-9);
            Assert.Equal(0, a.To.DistanceTo(P(-10, 10, 20)), 1e-9);
        }
    }

    [Fact]
    public void A_tag_missing_out_of_order_or_on_another_loop_is_refused_naming_it()
    {
        var missing = Refused([Tagged(Square(0), ("A", P(10, 10, 0))), Tagged(Square(20))], new ModelLoftOptions { Tags = ["A"] });
        Assert.Equal(ModelingDiagnostics.TagNotFound, missing.Code);
        Assert.Equal(1, Value(missing, "section"));
        Assert.Equal("A", missing.Ids.Single());

        var order = Refused([
            Tagged(Square(0), ("A", P(10, 10, 0)), ("B", P(-10, 10, 0)), ("C", P(-10, -10, 0)), ("D", P(10, -10, 0))),
            Tagged(Square(20), ("B", P(10, 10, 20)), ("A", P(-10, 10, 20)), ("C", P(-10, -10, 20)), ("D", P(10, -10, 20)))], FourTags);
        Assert.Equal(ModelingDiagnostics.LoftConnectorsCross, order.Code);

        // A tag on a hole of one face and on the outer wire of the next
        var holed = ShapeFactory.FromWires(Circle(20, 0), [Circle(5, 0)], fix: true).Value;
        var first = new Sketch([holed]).WithTag("H", new Sketch([holed]).Vertices().MinBy(v => v.Point.DistanceTo(P(5, 0, 0))));
        var holed2 = ShapeFactory.FromWires(Circle(20, 20), [Circle(5, 20)], fix: true).Value;
        var second = new Sketch([holed2]).WithTag("H", new Sketch([holed2]).Vertices().MinBy(v => v.Point.DistanceTo(P(20, 0, 20))));
        var loops = Refused([first, second], new ModelLoftOptions { Tags = ["H"] });
        Assert.Equal(ModelingDiagnostics.LoftTagLoopsDiffer, loops.Code);
    }

    [Fact]
    public void Tags_pair_points_at_a_fraction_on_open_sections_and_points_on_holes()
    {
        // Two open arcs, each with a point tagged at a fraction of its edge (no vertex there): the loft joins them, and the
        // arc's curve isn't split (its faces are)
        Curve Arc(double r, double z, double fraction)
        {
            var wire = ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Level(z), r), Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(180)).Value]).Value;
            var curve = new Curve((Shape)wire);
            return curve.WithTag("M", curve.Edges()[0], fraction);
        }
        var sheet = SurfaceLoft([Arc(10, 0, 0.25), Arc(6, 20, 0.75)], new ModelLoftOptions { Tags = ["M"] });
        Assert.True(sheet.IsSuccess, sheet.Error?.Message);
        var m = sheet.Value.Report.Connectors.Single(c => c.Tag == "M");
        Assert.Equal(0, m.From.DistanceTo(P(10 * Math.Cos(Math.PI / 4), 10 * Math.Sin(Math.PI / 4), 0)), 1e-6);
        Assert.Equal(0, m.To.DistanceTo(P(6 * Math.Cos(3 * Math.PI / 4), 6 * Math.Sin(3 * Math.PI / 4), 20)), 1e-6);
        Assert.Equal(2, sheet.Value.Report.LateralFaceCount);

        // Faces with a square hole: a tag on a corner of each hole joins the holes there, turning the hole a quarter
        Sketch Holed(double z, (double X, double Y) tagged)
        {
            var face = ShapeFactory.FromWires(Circle(20, z), [Polygon(z, (4, 4), (-4, 4), (-4, -4), (4, -4))], fix: true).Value;
            var sketch = new Sketch([face]);
            return sketch.WithTag("H", sketch.Vertices().MinBy(v => v.Point.DistanceTo(P(tagged.X, tagged.Y, z))));
        }
        var tube = Built([Holed(0, (4, 4)), Holed(20, (-4, 4))], new ModelLoftOptions { Tags = ["H"] });
        var h = tube.Report.Holes.Single().Connectors.Single(c => c.Tag == "H");
        Assert.Equal(0, h.From.DistanceTo(P(4, 4, 0)), 1e-9);
        Assert.Equal(0, h.To.DistanceTo(P(-4, 4, 20)), 1e-9);
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Two_tags_on_one_vertex_close_the_faces_between_them_to_it(LoftInterpolation rule)
    {
        // The square's corners (10, 10) and (10, -10) both join the triangle's vertex (12, 0), at the top and at the
        // bottom: the ruled body's volume by the prismatoid rule (its middle section the average of the paired points)
        var square = Tagged(Square(0), ("A", P(10, 10, 0)), ("B", P(-10, 10, 0)), ("C", P(-10, -10, 0)), ("D", P(10, -10, 0)));
        var triangle = Tagged(Triangle(20), ("A", P(12, 0, 20)), ("B", P(-6, 10.392, 20)), ("C", P(-6, -10.392, 20)), ("D", P(12, 0, 20)));
        var middle = (20.392304845413264 + 10) / 2 * 19;
        var expected = 20.0 / 6 * (400 + 4 * middle + 0.5 * 18 * 20.784609690826528);
        var top = Built([square, triangle], FourTags with { Interpolation = rule });
        Assert.Equal(expected, top.Part.Solids().Single().Volume, 1e-6);
        var bottom = Built([Tagged(Triangle(0), ("A", P(12, 0, 0)), ("B", P(-6, 10.392, 0)), ("C", P(-6, -10.392, 0)), ("D", P(12, 0, 0))),
                            Tagged(Square(20), ("A", P(10, 10, 20)), ("B", P(-10, 10, 20)), ("C", P(-10, -10, 20)), ("D", P(10, -10, 20)))], FourTags with { Interpolation = rule });
        Assert.Equal(expected, bottom.Part.Solids().Single().Volume, 1e-6);
    }

    [Fact]
    public void Two_tags_on_one_vertex_of_a_middle_section_close_the_faces_to_it()
    {
        // Square, triangle, quadrilateral: the outer sections' corners A and D both join the triangle's vertex (12, 0), so the
        // face between them closes to that point at the middle section and opens again. Straight builds a valid solid with
        // one vertex there that the faces' edges share, each half ruled, its volume the prismatoid rule's
        var made = Built(SquareTriangleQuad(), FourTags with { Interpolation = LoftInterpolation.Straight });
        var solid = made.Part.Solids().Single();
        Assert.True(((Shape)solid).IsValid);
        Assert.Single(made.Part.Vertices(), x => x.Point.DistanceTo(P(12, 0, 10)) < 1e-7);
        double Shoelace(params (double X, double Y)[] p) => 0.5 * Math.Abs(p.Select((x, i) => x.X * p[(i + 1) % p.Length].Y - p[(i + 1) % p.Length].X * x.Y).Sum());
        (double X, double Y) Mid((double X, double Y) x, (double X, double Y) y) => ((x.X + y.X) / 2, (x.Y + y.Y) / 2);
        (double X, double Y)[] tri = [(12, 0), (-6, 10.392304845413264), (-6, -10.392304845413264), (12, 0)];
        double Half((double X, double Y)[] quad) =>
            10.0 / 6 * (Shoelace(quad) + 4 * Shoelace([.. quad.Select((q, i) => Mid(q, tri[i]))]) + Shoelace(tri[..3]));
        Assert.Equal(Half([(10, 10), (-10, 10), (-10, -10), (10, -10)]) + Half([(16, 12), (-12, 12), (-12, -12), (14, -12)]), solid.Volume, 1e-6);
    }

    private static Curve[] SquareTriangleQuad()
    {
        Curve Four(double z, (double X, double Y) a, (double X, double Y) b, (double X, double Y) c, (double X, double Y) d) =>
            Tagged(Polygon(z, a, b, c, d), ("A", P(a.X, a.Y, z)), ("B", P(b.X, b.Y, z)), ("C", P(c.X, c.Y, z)), ("D", P(d.X, d.Y, z)));
        var triangle = Tagged(Triangle(10), ("A", P(12, 0, 10)), ("B", P(-6, 10.392, 10)), ("C", P(-6, -10.392, 10)), ("D", P(12, 0, 10)));
        return [Four(0, (10, 10), (-10, 10), (-10, -10), (10, -10)), triangle, Four(20, (16, 12), (-12, 12), (-12, -12), (14, -12))];
    }

    [Fact]
    public void A_smooth_loft_through_a_middle_point_that_crosses_itself_there_is_refused()
    {
        // Smooth, the face's two edges pass the point with different slopes, so on one side of it they swap over: the face
        // turns inside out in a sliver about 0.02 mm across, and the faces beside it cross there (review 2). Refused, as it
        // crosses; under the old rule (the closed column passed over as a sliver) it built silently
        var refused = Refused(SquareTriangleQuad(), FourTags);
        Assert.Contains(refused.Code, new[] { ConstructionDiagnostics.LoftFolds, ModelingDiagnostics.LoftNotProved });
        Assert.Equal(12, Value(refused, "x"), 1e-3);
        Assert.Equal(10, Value(refused, "z"), 1e-3);
    }

    [Fact]
    public void A_rail_on_a_loft_closing_to_a_middle_point_is_followed()
    {
        // The square, triangle and quadrilateral closing to the triangle's vertex, Straight, with a rail across the far sides
        var rail = new Spline([P(-10, 0, 0), P(-6, 0, 10), P(-12, 0, 20)]);
        var made = Followed(SquareTriangleQuad(), FourTags with { Interpolation = LoftInterpolation.Straight, Rails = [new LoftRail(rail)] });
        Assert.True(((Shape)made.Part.Solids().Single()).IsValid);
        Assert.Single(made.Part.Vertices(), x => x.Point.DistanceTo(P(12, 0, 10)) < 1e-7);
    }

    [Fact]
    public void A_rail_through_a_middle_point_is_refused_naming_the_rail()
    {
        // Review 2: a square, triangle and square, A and D closing to the triangle's vertex (12, 0, 10), a rail through it.
        // Refused, and the message is about the rail, not the seam
        Curve Sq(double z) => Tagged(Square(z), ("A", P(10, 10, z)), ("B", P(-10, 10, z)), ("C", P(-10, -10, z)), ("D", P(10, -10, z)));
        var triangle = Tagged(Triangle(10), ("A", P(12, 0, 10)), ("B", P(-6, 10.392, 10)), ("C", P(-6, -10.392, 10)), ("D", P(12, 0, 10)));
        var rail = new Spline([P(10, 0, 0), P(12, 0, 10), P(10, 0, 20)]);
        var refused = Refused([Sq(0), triangle, Sq(20)], FourTags with { Interpolation = LoftInterpolation.Straight, Rails = [new LoftRail(rail)] });
        Assert.True(refused.Message.StartsWith("Rail 1 runs through the point", StringComparison.Ordinal), refused.Code + ": " + refused.Message);
        Assert.Equal(ModelingDiagnostics.LoftConnectorsCross, refused.Code);
        Assert.Equal(0, Value(refused, "rail"));
    }

    // Review 2's crossing cases (its probe's random middle collapses, seeds 7 and 11): each built a solid that crossed
    // itself between the faces either side of the closed column, valid and unwarned; each must now be refused
    [Theory]
    [InlineData(LoftInterpolation.Straight, "10.693,10.498 -0.196,14.163 -7.870,-15.809", 5.121, "9.751,-14.665 8.596,10.404 -10.877,16.119 -7.785,-4.064")]
    [InlineData(LoftInterpolation.Straight, "9.031,12.580 -8.074,6.359 -5.315,-13.916", 8.903, "8.727,-4.116 13.219,14.787 -14.490,13.323 -10.416,-7.078")]
    [InlineData(LoftInterpolation.Straight, "3.923,9.452 -8.604,9.062 -11.713,-2.083", 6.295, "10.366,-8.296 9.226,5.239 -6.914,6.817 -12.678,-7.536")]
    [InlineData(LoftInterpolation.Smooth, "9.800,-10.179 -0.380,5.659 1.797,-16.077", 4.208, "7.741,-5.342 7.476,10.301 -9.677,5.287 -7.338,-18.311")]
    [InlineData(LoftInterpolation.NoOvershoot, "16.890,6.080 -10.181,3.909 1.986,-9.148", 12.981, "14.763,-2.707 3.943,13.566 -16.355,1.548 -6.620,-13.682")]
    [InlineData(LoftInterpolation.NoOvershoot, "8.593,5.149 3.682,9.012 -4.029,-8.932", 5.716, "13.789,-0.128 5.899,13.020 -11.172,3.619 -0.294,-10.648")]
    [InlineData(LoftInterpolation.Smooth, "11.836,4.765 -6.606,12.745 -3.894,-9.841", 13.312, "12.258,-6.279 5.679,8.368 -16.088,7.371 -3.714,-12.625")]
    public void A_middle_point_whose_neighbors_cross_is_refused(LoftInterpolation rule, string triangle, double z, string quad)
    {
        (double X, double Y)[] Points(string text) => [.. text.Split(' ').Select(t => t.Split(',')).Select(a => (double.Parse(a[0], CultureInfo.InvariantCulture), double.Parse(a[1], CultureInfo.InvariantCulture)))];
        Curve Four(double at, (double X, double Y)[] c) =>
            Tagged(Polygon(at, c), ("A", P(c[0].X, c[0].Y, at)), ("B", P(c[1].X, c[1].Y, at)), ("C", P(c[2].X, c[2].Y, at)), ("D", P(c[3].X, c[3].Y, at)));
        var t = Points(triangle);
        var middle = Tagged(Polygon(z, t), ("A", P(t[0].X, t[0].Y, z)), ("B", P(t[1].X, t[1].Y, z)), ("C", P(t[2].X, t[2].Y, z)), ("D", P(t[0].X, t[0].Y, z)));
        var refused = Refused([Four(0, [(10, 10), (-10, 10), (-10, -10), (10, -10)]), middle, Four(20, Points(quad))], FourTags with { Interpolation = rule });
        Assert.Contains(refused.Code, new[] { ConstructionDiagnostics.LoftFolds, ModelingDiagnostics.LoftNotProved });
    }

    [Fact]
    public void A_middle_point_whose_face_leaves_it_flat_is_refused()
    {
        // The face closing to a middle point leaves it, to first order, along S_v at each point across it. Where those all
        // lie along one line (square, triangle, the same square: mirrored about the triangle, under Smooth) or in one plane
        // (NoOvershoot, its slope across the loft nothing at the point, where the section lies beyond both its neighbors)
        // the fold proof can't show the face free of a pinch there, and it is refused, loudly; Straight rules it and builds
        Curve Four(double z, (double X, double Y) a, (double X, double Y) b, (double X, double Y) c, (double X, double Y) d) =>
            Tagged(Polygon(z, a, b, c, d), ("A", P(a.X, a.Y, z)), ("B", P(b.X, b.Y, z)), ("C", P(c.X, c.Y, z)), ("D", P(d.X, d.Y, z)));
        var triangle = Tagged(Triangle(10), ("A", P(12, 0, 10)), ("B", P(-6, 10.392, 10)), ("C", P(-6, -10.392, 10)), ("D", P(12, 0, 10)));
        var square = Four(0, (10, 10), (-10, 10), (-10, -10), (10, -10));
        var mirrored = Refused([square, triangle, Four(20, (10, 10), (-10, 10), (-10, -10), (10, -10))], FourTags);
        Assert.Equal(ModelingDiagnostics.LoftNotProved, mirrored.Code);
        Assert.True(Built([square, triangle, Four(20, (10, 10), (-10, 10), (-10, -10), (10, -10))], FourTags with { Interpolation = LoftInterpolation.Straight }).Part.IsValid);
        var flat = Refused([square, triangle, Four(20, (16, 12), (-12, 12), (-12, -12), (14, -12))], FourTags with { Interpolation = LoftInterpolation.NoOvershoot });
        // Not proved, not said to fold (review 3: built anyway, it is valid, its normals pointing out everywhere)
        Assert.Equal(ModelingDiagnostics.LoftNotProved, flat.Code);
        Assert.Equal(12, Value(flat, "x"), 1e-6);
        Assert.Equal(10, Value(flat, "z"), 1e-6);
    }

    // ---- Automatic corner matching (decision 3284) ----

    [Fact]
    public void Unequal_corner_counts_join_corners_to_corners()
    {
        // A triangle to a square: the triangle's corners each joined to a corner of the square (three joins, with the
        // seams), the square's fourth corner landing within an edge of the triangle
        var made = Built([Triangle(0), Square(20)], new ModelLoftOptions());
        var joins = made.Report.Connectors.Where(c => c.IsChosen && !c.IsSeam).ToList();
        Point3D[] triangle = [P(12, 0, 0), P(-6, 10.392304845413264, 0), P(-6, -10.392304845413264, 0)];
        Point3D[] square = [P(10, 10, 20), P(-10, 10, 20), P(-10, -10, 20), P(10, -10, 20)];
        // Each corner of the triangle that isn't at its seam is joined to a distinct corner of the square
        var corners = triangle.Where(t => made.Report.Seams[0].DistanceTo(t) > 1e-6).ToList();
        Assert.Equal(corners.Count, joins.Count);
        Assert.All(joins, c => Assert.Contains(corners, t => t.DistanceTo(c.From) < 1e-6));
        Assert.All(joins, c => Assert.Contains(square, q => q.DistanceTo(c.To) < 1e-6));
        Assert.Equal(joins.Count, joins.Select(c => c.To).Distinct().Count());
    }

    [Fact]
    public void Corner_matching_keeps_order_and_prefers_near_corners()
    {
        // Fewer corners each to a distinct one of the more, in order, the nearer in place and turn
        Assert.Equal([0, 2], Kerf.Modeling.ControlledLoft.MatchCorners([(0.25, Math.PI / 2), (0.75, Math.PI / 2)], [(0.2, Math.PI / 2), (0.5, Math.PI / 2), (0.8, Math.PI / 2)]));
        Assert.Equal([1], Kerf.Modeling.ControlledLoft.MatchCorners([(0.5, 1.0)], [(0.1, 1.0), (0.45, 1.0), (0.9, 1.0)]));
    }

    // ---- Corner pairing (decision 3310) ----

    // An L (five convex corners and a reflex one) and a hexagon: as many corners, so the loft zipped them in order from
    // the seams (before decision 3310), the L's reflex corner to a convex one; matched, the reflex corner joins none (and
    // lands, by arc length between its neighbors' joins, where the zip put it)
    private static readonly (double X, double Y)[] Ell = [(-8, -10), (12, -10), (12, -2), (0, -2), (0, 10), (-8, 10)];

    private static (double X, double Y)[] Hexagon(double turn) =>
        [.. Enumerable.Range(0, 6).Select(i => (12 * Math.Cos((60 * i + turn) * Math.PI / 180), 12 * Math.Sin((60 * i + turn) * Math.PI / 180)))];

    // The outline drawn from its start-th vertex, mirrored (x to -x, the order reversed so it runs the same way round) and
    // turned about z
    private static (double X, double Y)[] Drawn((double X, double Y)[] c, int start, bool mirrored = false, double turn = 0)
    {
        var round = Enumerable.Range(0, c.Length).Select(i => c[(i + start) % c.Length]);
        if (mirrored)
            round = round.Select(p => (-p.X, p.Y)).Reverse();
        var (cos, sin) = (Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180));
        return [.. round.Select(p => (p.X * cos - p.Y * sin, p.X * sin + p.Y * cos))];
    }

    [Fact]
    public void Matched_corners_make_one_loft_however_the_outlines_are_drawn_turned_or_mirrored()
    {
        var options = new ModelLoftOptions();
        LoftedPart Made(int startA, int startB, bool mirrored = false, double turn = 0) =>
            Built([Polygon(0, Drawn(Ell, startA, mirrored, turn)), Polygon(20, Drawn(Hexagon(10), startB, mirrored, turn))], options);
        var reference = Made(0, 0);
        var volume = reference.Part.Solids().Single().Volume;
        // The reflex corner joins none: one fewer chosen connector than corners
        Assert.Equal(5, reference.Report.Connectors.Count(c => c.Section == 0));
        foreach (var (a, b, mirrored, turn) in new[] { (1, 0, false, 0.0), (3, 4, false, 0.0), (5, 2, false, 0.0), (0, 0, true, 0.0), (2, 5, true, 0.0), (0, 0, false, 37.0), (4, 1, true, 123.0) })
        {
            var made = Made(a, b, mirrored, turn);
            Assert.Equal(volume, made.Part.Solids().Single().Volume, volume * 1e-9);
            Assert.Equal(Math.Abs(reference.Report.Twists.Single().Degrees), Math.Abs(made.Report.Twists.Single().Degrees), 1e-6);
        }
    }

    [Fact]
    public void Matched_corners_are_the_same_at_every_scale_where_a_sections_vertices_are_in_line()
    {
        // A D (a diameter and an arc) has its two vertices in line with its centroid, so which way it runs, and so which
        // corners are reflex, is read from points along its edges, not from its vertices (review of 3310, M1: by its
        // vertices it was rounding, and the D to a D turned 150° lost a join at the 1e-3 scale, 15% of its volume)
        static Wire Dee(double z, double turn, double scale)
        {
            Point3D At(double x, double y) => new(scale * (x * Math.Cos(turn * Math.PI / 180) - y * Math.Sin(turn * Math.PI / 180)),
                scale * (x * Math.Sin(turn * Math.PI / 180) + y * Math.Cos(turn * Math.PI / 180)), scale * z);
            return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(At(-10, 0), At(10, 0)).Value, new ThreePointArc(At(10, 0), At(0, 10), At(-10, 0)).Edge]).Value;
        }
        var volumes = new[] { 1e-3, 1, 1e4 }.Select(scale =>
        {
            var made = Built([Dee(0, 0, scale), Dee(10, 150, scale)], new ModelLoftOptions());
            Assert.Equal(2, made.Report.Connectors.Count(c => c.Section == 0));
            return made.Part.Solids().Single().Volume / (scale * scale * scale);
        }).ToList();
        Assert.All(volumes, v => Assert.Equal(volumes[1], v, volumes[1] * 1e-9));
    }

    [Fact]
    public void Drawing_order_joins_vertex_to_vertex_from_where_each_outline_is_drawn()
    {
        var options = new ModelLoftOptions { CornerPairing = CornerPairing.DrawingOrder };
        LoftedPart Made(int startB) => Built([Polygon(0, Drawn(Ell, 0)), Polygon(20, Drawn(Hexagon(10), startB))], options);
        // Every vertex joined to the one as far round: six joins, the seams' included, so the loft follows the drawing. The
        // hexagon drawn from its fifth vertex (250°) starts near the L's start (231°); drawn from its first (10°), the loft
        // twists two fifths of a turn and runs into itself, refused, not built otherwise
        var made = Made(4);
        Assert.Equal(6, made.Report.Connectors.Count(c => c.Section == 0));
        var twisted = Loft([Polygon(0, Drawn(Ell, 0)), Polygon(20, Drawn(Hexagon(10), 0))], options);
        Assert.False(twisted.IsSuccess);
        // A 20 by 10 rectangle to itself turned 60°: as drawn, each corner to its own, a rigid twist, its middle section the
        // rectangle scaled by cos 30°, so 20/6 (200 + 4 · 150 + 200); matched, each corner to the nearest in place, two
        // moving 6.9° and two 66.9° the other way (decision 3310), the same as the mirror image turned 120°
        (double X, double Y)[] rectangle = [(10, 5), (-10, 5), (-10, -5), (10, -5)];
        var rigid = Built([Polygon(0, rectangle), Polygon(20, Drawn(rectangle, 0, turn: 60))], options);
        Assert.Equal(20.0 / 6 * (200 + 4 * 150 + 200), rigid.Part.Solids().Single().Volume, 1e-9);
        var matched = Built([Polygon(0, rectangle), Polygon(20, Drawn(rectangle, 0, turn: 60))], new ModelLoftOptions());
        Assert.Equal(4, matched.Report.Connectors.Count(c => c.Section == 0));
        Assert.Equal(Built([Polygon(0, rectangle), Polygon(20, Drawn(rectangle, 0, turn: 120))], new ModelLoftOptions()).Part.Solids().Single().Volume, matched.Part.Solids().Single().Volume, 1e-9);
        Assert.NotEqual(rigid.Part.Solids().Single().Volume, matched.Part.Solids().Single().Volume, 1);
        // Each section's seam at its drawn start
        Assert.Equal(0, made.Report.Connectors.Single(c => c.Section == 0 && c.IsSeam).From.DistanceTo(P(-8, -10, 0)), 1e-9);
        // Unequal counts: the seams alone, arc length between them
        var square = Built([Polygon(0, Drawn(Ell, 0)), Polygon(20, (-10, -10), (10, -10), (10, 10), (-10, 10))], options);
        Assert.Single(square.Report.Connectors, c => c.Section == 0);
        // An undefined value is refused at once
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { CornerPairing = (CornerPairing)7 });
    }

    // ---- Lofts without tags or rails: the same poles as before, but those corner matching changes ----

    // The base build's hashes (integration/offline at 9a5ec8486), by the catalogue in LoftCatalogue.cs; recorded by the probe
    // kerf-tools/work/loftguides-proto/catalogue
    private static readonly Dictionary<string, string> Base = new()
    {
        ["two circles Smooth"] = "2BC24D7ACF50222C/7A95C653ED7A6A3B",
        ["vase Smooth"] = "2D0EF5C519927548/8D3BD88C5751EC1D",
        ["circle square circle Smooth"] = "6D57B48E5C3420CA/8D3BD88C5751EC1D",
        ["ellipses turned Smooth"] = "430334620BF6EDCC/31990191C86EB2DD",
        ["squares turned Smooth"] = "9E51FF5CC7F03CC2/2CEE9A765F245A91",
        ["blob to circle Smooth"] = "3F9EF3EBE712BBD2/993B126601528219",
        ["triangle to square Smooth"] = "DA143CBF90A5C7C4",
        ["square to pentagon Smooth"] = "86F776FD760FE6FC",
        ["hexagon to square Smooth"] = "F39175A8DBB135C8",
        ["triangle square pentagon Smooth"] = "DF06B3EF16C54F72",
        ["square to circle Smooth"] = "1B98D1D29232E51D/F270E4468EBE2266",
        ["rectangle to rectangle Smooth"] = "13B0540F3D01BE0E/E7E1221D1BC0DD07",
        ["holes Smooth"] = "F1348DA978B32534/A3589F1324BBC2FB",
        ["tip Smooth"] = "EFCB36F778ABA739/06BBEDFB62B6AD4E",
        ["open arcs Smooth"] = "66978138D70FE0F0",
        ["two circles Straight"] = "E3B0C44298FC1C14/04F6E9D768F0CBEF", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 2BC24D7ACF50222C
        ["vase Straight"] = "E3B0C44298FC1C14/8BF3FD7C41D687CA", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 8DBB10449FA2D687
        ["circle square circle Straight"] = "85BCFD91F3181BA8/8D3BD88C5751EC1D",
        ["ellipses turned Straight"] = "2ADAF0A12B9F66C0/31990191C86EB2DD",
        ["squares turned Straight"] = "45B0E4CF3AB69679/2CEE9A765F245A91",
        ["blob to circle Straight"] = "3F9EF3EBE712BBD2/993B126601528219",
        ["triangle to square Straight"] = "DA143CBF90A5C7C4",
        ["square to pentagon Straight"] = "86F776FD760FE6FC",
        ["hexagon to square Straight"] = "F39175A8DBB135C8",
        ["triangle square pentagon Straight"] = "D71945E3BFE80F4D",
        ["square to circle Straight"] = "1B98D1D29232E51D/F270E4468EBE2266",
        ["rectangle to rectangle Straight"] = "E3B0C44298FC1C14/484A292CEA9CC491", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 13B0540F3D01BE0E
        ["holes Straight"] = "759D2CC8B4C39A9F/8D2DE13812EDDC2E", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was F1348DA978B32534
        ["tip Straight"] = "F69F47089D45644E/06BBEDFB62B6AD4E",
        ["open arcs Straight"] = "E3B0C44298FC1C14/E08201B89B2283B5", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 66978138D70FE0F0
        ["two circles NoOvershoot"] = "E3B0C44298FC1C14/04F6E9D768F0CBEF", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 2BC24D7ACF50222C
        ["vase NoOvershoot"] = "447194269483079A/8D3BD88C5751EC1D",
        ["circle square circle NoOvershoot"] = "CFF14F46ED64CB9D/8D3BD88C5751EC1D",
        ["ellipses turned NoOvershoot"] = "A4115BF48CB005D2/31990191C86EB2DD",
        ["squares turned NoOvershoot"] = "800EF0CB47780C3C/2CEE9A765F245A91",
        ["blob to circle NoOvershoot"] = "3F9EF3EBE712BBD2/993B126601528219",
        ["triangle to square NoOvershoot"] = "DA143CBF90A5C7C4",
        ["square to pentagon NoOvershoot"] = "86F776FD760FE6FC",
        ["hexagon to square NoOvershoot"] = "F39175A8DBB135C8",
        ["triangle square pentagon NoOvershoot"] = "52E2C9B5B00ABBC5",
        ["square to circle NoOvershoot"] = "1B98D1D29232E51D/F270E4468EBE2266",
        ["rectangle to rectangle NoOvershoot"] = "E3B0C44298FC1C14/484A292CEA9CC491", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 13B0540F3D01BE0E
        ["holes NoOvershoot"] = "759D2CC8B4C39A9F/8D2DE13812EDDC2E", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was F1348DA978B32534
        ["tip NoOvershoot"] = "29E2EE1C38DB8883/06BBEDFB62B6AD4E",
        ["open arcs NoOvershoot"] = "E3B0C44298FC1C14/E08201B89B2283B5", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 66978138D70FE0F0
        ["vase square ends"] = "F061A3DBD97A874B/8D3BD88C5751EC1D",
        ["along start"] = "B47DA8E9EDB98157/41D02C07610B2EBD",
        ["nose"] = "EAEF2E8FDA3F3422/06BBEDFB62B6AD4E",
        ["ring of circles"] = "EE6F0C1EAE3D4510",
        ["by parameter"] = "DFAA96E58CC8B8DA/FF1AF53E7BFF9DEE",
        // Fitted within 1e-8 mm, not composed exactly (decision 3308; it was 254A7F7607EB469C)
        ["arc length throughout"] = "1DF68C3932B954B0/BFE0CB35EAE6ECD3",
        ["connector"] = "814EB82BF973C671/E7E1221D1BC0DD07",
        ["seams"] = "8CD43AABCFAC8BB4/518341C803EDE364",
        ["tangent to a cylinder Smooth"] = "397D06D951B3763B/FB53B224100177A0",
        ["tangent to a box, square end Smooth"] = "B787249322F651FB/F9B4DE229C4E6FAA",
        ["tangent to a loft's side Smooth"] = "BED0154505D78BAD/5B49D36A495C2358", // decision 3264: only the spans that fail or come near refined
        ["square ends with holes Smooth"] = "85573170C6C9A390/5F2B8B7B7315574B",
        ["tangent with holes Smooth"] = "C8E328B512680BC2/C91EA77E06C3A6C6",
        ["square open arcs Smooth"] = "D09DC67914D145B7",
        ["tangent to a cylinder NoOvershoot"] = "7008F736E029ECE6/FB53B224100177A0",
        ["tangent to a box, square end NoOvershoot"] = "7644BC507CBF47FC/F9B4DE229C4E6FAA",
        ["tangent to a loft's side NoOvershoot"] = "199420A468C3B1D3/5B49D36A495C2358", // decision 3264: only the spans that fail or come near refined
        ["square ends with holes NoOvershoot"] = "2F1FDF57990D8DC8/5F2B8B7B7315574B",
        ["tangent with holes NoOvershoot"] = "00D3F0D22279C4DB/C91EA77E06C3A6C6",
        ["square open arcs NoOvershoot"] = "255AFDFE9FC14373",
    };

    [Fact]
    public void Lofts_without_tags_or_rails_build_the_same_poles_but_where_corner_counts_differ()
    {
        var record = Environment.GetEnvironmentVariable("KERF_LOFTGUIDES_RECORD");
        var made = LoftCatalogue.All().Select(c => (c.Name, c.CornersDiffer, Hash: LoftCatalogue.Outcome(c, out var faces), Faces: faces)).ToList();
        if (record is not null)
        {
            File.WriteAllLines(record, made.Select(m => $"        [\"{m.Name}\"] = \"{m.Hash}\","));
            return;
        }
        foreach (var (name, differ, hash, faces) in made)
        {
            if (differ)
                Assert.NotEqual(Base[name], hash);
            else
                LoftValues.AssertHash(Base[name], hash);
            LoftValues.AssertValues("catalogue|" + name, faces);
        }
    }
}
