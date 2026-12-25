// The loft's rules (decisions 3296 to 3303): Smooth, Straight and NoOvershoot across the sections' variants,
// measured by the referee (LoftReferee.cs) and by a dense grid of their own; the end conditions Perpendicular, Along and
// Tangent at each end and weight; the overshoot proof, measure and warning; the crease proof; and the new codes.
using Kerf.Construction;
using Kerf.Modeling.Tests.Referee;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftRulesTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D At(Point3D origin, Vector3D xDir, Vector3D zDir) => Frame3D.At(origin, xDir, zDir);

    private static Vector3D V(Direction3D d) => new(d.X, d.Y, d.Z);

    private static Frame3D Level(double z, double x = 0, double turn = 0) =>
        At(P(x, 0, z), new Vector3D(Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180), 0), new Vector3D(0, 0, 1));

    private static Wire Circle(double r, Frame3D frame) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(frame, r)).Value]).Value;

    private static Wire Circle(double r, double z, double x = 0) => Circle(r, Level(z, x));

    private static Wire Ellipse(double a, double b, Frame3D frame) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(frame, a, b))).Value]).Value;

    private static Wire Polygon(Frame3D frame, params (double X, double Y)[] corners) =>
        ShapeFactory.Polygon([.. corners.Select(c => frame.FromLocalCoordinates(new Point3D(c.X, c.Y, 0)))], closed: true).Value;

    private static Wire Regular(int sides, double r, double z) =>
        Polygon(Level(z), [.. Enumerable.Range(0, sides).Select(i => (r * Math.Cos(2 * Math.PI * i / sides + 0.3), r * Math.Sin(2 * Math.PI * i / sides + 0.3)))]);

    private static Wire Rectangle(double w, double h, Frame3D frame) => Polygon(frame, (w / 2, h / 2), (-w / 2, h / 2), (-w / 2, -h / 2), (w / 2, -h / 2));

    private static Wire Blob(double z, double s = 1, bool asRecorded = false)
    {
        Point3D[] points = [P(10 * s, 0, z), P(3 * s, 6 * s, z), P(-8 * s, 7 * s, z), P(-6 * s, -2 * s, z), P(2 * s, -9 * s, z)];
        return ShapeFactory.FromEdgesInAnyOrder([asRecorded ? KernelSpline.Closed(points).Edges()[0] : new Spline(points, periodic: true).Edge]).Value;
    }

    private static List<Wire> Vase(double scale = 1) => [Circle(10 * scale, 0), Circle(20 * scale, 10 * scale), Circle(20 * scale, 20 * scale), Circle(10 * scale, 30 * scale)];

    private static Result<LoftedPart> Loft(IEnumerable<Wire> sections, ModelLoftOptions options) => Kerf.Modeling.Operations.Loft(sections.Select(w => (Shape)w), options);

    private static LoftedPart Built(IEnumerable<Wire> sections, ModelLoftOptions options)
    {
        var result = Loft(sections, options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        return result.Value;
    }

    private static ModelLoftOptions Rule(LoftInterpolation rule) => new() { Interpolation = rule };

    private static Diagnostic? Overshot(Result<LoftedPart> result) => result.Diagnostics.SingleOrDefault(d => d.Code == ModelingDiagnostics.LoftOvershoot);

    private static double Value(Diagnostic d, string name) => d.Values.Single(x => x.Name == name).Value;

    // ---- The variants, each rule ----

    // Each case's sections, whether a ring, and whether NoOvershoot proves it (scaled, stretched or moved along the loft,
    // the same kind of curve, unturned). The spline sections are Spline's, or, as recorded, the kernel's, which Spline was when the lofts of them were recorded
    internal static (List<Wire> Sections, bool Closed, bool Proved) Variant(string name, bool asRecorded = false) => name switch
    {
        "two circles" => ([Circle(10, 0), Circle(20, 10)], false, true),
        "three circles" => ([Circle(10, 0), Circle(20, 10), Circle(12, 30)], false, true),
        "twelve circles" => ([.. Enumerable.Range(0, 12).Select(i => Circle(20 + 10 * Math.Sin(i * 0.9), i * i * 0.5 + 3 * i))], false, true),
        "vase, uneven spacing" => ([Circle(10, 0), Circle(20, 2), Circle(20, 20), Circle(10, 30)], false, true),
        "triangle, square, pentagon" => ([Regular(3, 12, 0), Regular(4, 12, 15), Regular(5, 12, 30)], false, false),
        "circle to square" => ([Circle(10, 0), Rectangle(16, 16, Level(15)), Circle(8, 30)], false, false),
        "ellipses swapping aspect" => ([Ellipse(16, 6, Level(0)), Ellipse(12, 8, Level(10)), Ellipse(16.5, 8.5, Level(25))], false, false),
        // Scaled about a point off its centre, so moving sideways as it grows: not proved
        "spline blob" => ([Blob(0, 1, asRecorded), Blob(12, 1.4, asRecorded), Blob(30, 0.8, asRecorded)], false, false),
        "twisted ellipses" => ([Ellipse(16, 6, Level(0)), Ellipse(16, 6, Level(10, 0, 2)), Ellipse(16, 6, Level(20, 0, 4))], false, false),
        "ring of six circles" => ([.. Enumerable.Range(0, 6).Select(i =>
        {
            var t = i * Math.PI / 3;
            return Circle(8, At(P(40 * Math.Cos(t), 40 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0)));
        })], true, false),
        "thread of circles" => ([.. Enumerable.Range(0, 8).Select(i =>
        {
            // On a helix of radius 20 and pitch 30, each square to it
            var t = i * Math.PI / 4;
            var tangent = new Vector3D(-20 * Math.Sin(t), 20 * Math.Cos(t), 30 / (2 * Math.PI));
            return Circle(4, At(P(20 * Math.Cos(t), 20 * Math.Sin(t), 30 * t / (2 * Math.PI)), new Vector3D(0, 0, 1).Cross(tangent), tangent));
        })], false, false),
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [InlineData("two circles")]
    [InlineData("three circles")]
    [InlineData("twelve circles")]
    [InlineData("vase, uneven spacing")]
    [InlineData("triangle, square, pentagon")]
    [InlineData("circle to square")]
    [InlineData("ellipses swapping aspect")]
    [InlineData("spline blob")]
    [InlineData("twisted ellipses")]
    [InlineData("ring of six circles")]
    [InlineData("thread of circles")]
    public void Each_rule_builds_each_variant_through_its_sections_and_the_referee_agrees(string name)
    {
        var (sections, closed, proved) = Variant(name);
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot })
        {
            var options = new ModelLoftOptions { Interpolation = rule, Closed = closed };
            var result = Loft(sections, options);
            if (closed && rule == LoftInterpolation.NoOvershoot)
            {
                Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, result.Error?.Code);
                continue;
            }
            Assert.True(result.IsSuccess, $"{rule}: {result.Error?.Message}");
            var made = result.Value;
            var solid = made.Part.Solids().Single();
            Assert.True(solid.IsValid, rule.ToString());
            Assert.Equal(rule, made.Report.Interpolation);
            // A banded rule has a band of faces for each span
            var spans = closed ? sections.Count : sections.Count - 1;
            var bands = rule == LoftInterpolation.Smooth ? (closed ? 2 : 1) : (sections.Count == 2 ? 1 : spans);
            Assert.Equal(made.Report.LateralFaceCount * bands + (closed ? 0 : 2), solid.Faces().Count());
            var figures = LoftMeasure.Measure(solid, sections, closed, new Dictionary<int, EndCondition>(), []);
            Assert.True(figures.Valid, rule.ToString());
            Assert.Null(figures.SelfIntersection);
            Assert.InRange(figures.SectionDeviation.Max(), 0, 1e-7);
            var overshoot = made.Report.Overshoot;
            if (rule == LoftInterpolation.Straight)
                Assert.True(overshoot.Proved && overshoot.Largest.Value <= 1e-12, $"{name}: Straight {overshoot}");
            if (rule == LoftInterpolation.NoOvershoot)
            {
                Assert.Equal(proved, overshoot.Proved);
                if (proved)
                    Assert.Null(Overshot(result));
            }
            // The warning, where there is one, says the report's figure
            if (Overshot(result) is { } warning)
                Assert.Equal(overshoot.Largest.Value, Value(warning, "largest"));
        }
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Tiny_or_huge_a_loft_strays_alike_and_builds_alike_in_parallel(LoftInterpolation rule)
    {
        List<Wire> Sections(double s) => [Circle(10 * s, 0, 0), Circle(20 * s, 10 * s, 5 * s), Circle(20 * s, 20 * s, -3 * s), Circle(10 * s, 30 * s, 2 * s)];
        var one = Built(Sections(1), Rule(rule));
        foreach (var scale in new[] { 1e-3, 1e3 })
        {
            var scaled = Built(Sections(scale), Rule(rule));
            Assert.Equal(one.Report.Overshoot.Largest.Value, scaled.Report.Overshoot.Largest.Value, 1e-6 * Math.Max(1e-6, one.Report.Overshoot.Largest.Value));
            Assert.Equal(one.Report.Overshoot.Proved, scaled.Report.Overshoot.Proved);
            Assert.Equal(one.Part.Solids().Single().Volume * scale * scale * scale, scaled.Part.Solids().Single().Volume, 1e-8 * Math.Pow(scale, 3) * one.Part.Solids().Single().Volume);
        }
        // Built side by side, the same poles as one at a time
        var alone = ControlledLoftTests.PolesHash(one.Part.Solids().Single());
        var hashes = new string[8];
        Parallel.For(0, hashes.Length, i => hashes[i] = ControlledLoftTests.PolesHash(Built(Sections(1), Rule(rule)).Part.Solids().Single()));
        Assert.All(hashes, h => Assert.Equal(alone, h));
    }

    [Fact]
    public void Smooth_builds_the_same_poles_as_before_and_Straight_of_two_sections_is_Smooths()
    {
        // Two sections: ruled, whichever the rule (as today's)
        var smooth = Built([Circle(10, 0), Rectangle(16, 16, Level(20))], new ModelLoftOptions());
        foreach (var rule in new[] { LoftInterpolation.Straight, LoftInterpolation.NoOvershoot })
            Assert.Equal(ControlledLoftTests.PolesHash(smooth.Part.Solids().Single()), ControlledLoftTests.PolesHash(Built([Circle(10, 0), Rectangle(16, 16, Level(20))], Rule(rule)).Part.Solids().Single()));
        Assert.True(smooth.Report.Overshoot.Proved);
        // Proved none: 0, raised by its rounding allowance (decision 3515)
        Assert.InRange(smooth.Report.Overshoot.Largest.Value, 0, 1e-12);
    }

    // ---- NoOvershoot's frame and guarantee ----

    [Fact]
    public void NoOvershoot_is_the_same_loft_moved_and_turned_with_its_sections()
    {
        // Rectangles changing aspect: the loft's frame is its own (first section to last, towards the first seam), not
        // the world's, so moving and turning the sections moves and turns the loft (the world frame differed by 0.11 mm)
        (double W, double H, double Z)[] sizes = [(20, 10, 0), (15, 14, 10), (12, 20, 20), (10, 30, 30)];
        var turn = At(P(7, -3, 2), new Vector3D(Math.Cos(0.5), Math.Sin(0.5), 0), new Vector3D(0, -Math.Sin(0.3), Math.Cos(0.3)));
        var here = Built(sizes.Select(s => Rectangle(s.W, s.H, Level(s.Z))), Rule(LoftInterpolation.NoOvershoot));
        var there = Built(sizes.Select(s => Rectangle(s.W, s.H, At(turn.FromLocalCoordinates(P(0, 0, s.Z)), V(turn.XDirection), V(turn.ZDirection)))), Rule(LoftInterpolation.NoOvershoot));
        Assert.Equal(here.Part.Solids().Single().Volume, there.Part.Solids().Single().Volume, 1e-9 * here.Part.Solids().Single().Volume);
        Assert.Equal(here.Report.Overshoot.Largest.Value, there.Report.Overshoot.Largest.Value, 1e-9);
        // Each face's points, moved, are the other's
        var (a, b) = (here.Part.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList(), there.Part.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList());
        Assert.Equal(a.Count, b.Count);
        for (int i = 0; i < a.Count; i++)
        {
            var (sa, sb) = (a[i].ToSurface().Value, b[i].ToSurface().Value);
            var (u, v) = a[i].UVBounds().Value;
            for (int m = 0; m <= 4; m++)
                for (int n = 0; n <= 4; n++)
                {
                    var (x, y) = (u.Minimum + u.Length * m / 4, v.Minimum + v.Length * n / 4);
                    Assert.Equal(0, turn.FromLocalCoordinates(sa.Evaluate(x, y)).DistanceTo(sb.Evaluate(x, y)), 1e-9);
                }
        }
    }

    [Fact]
    public void A_square_end_keeps_NoOvershoot_within_its_sections_up_to_the_weight_it_says()
    {
        // The vase square at its start: at weight 1 proved; past 2.12 (3·δ/(L·d)) it strays, and the warning says 2.12
        var weight1 = Loft(Vase(), new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Perpendicular() });
        Assert.True(weight1.Value.Report.Overshoot.Proved);
        Assert.Null(Overshot(weight1));
        var at = Loft(Vase(), new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Perpendicular(2.12) });
        Assert.True(at.Value.Report.Overshoot.Proved);
        var five = Loft(Vase(), new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Perpendicular(5) });
        var warning = Overshot(five)!;
        Assert.Equal(2.12, Value(warning, "largest-start-weight-without-overshoot"));
        Assert.DoesNotContain(warning.Values, x => x.Name == "largest-end-weight-without-overshoot");
        Assert.Equal(0.1295, five.Value.Report.Overshoot.Largest.Value, 1e-3);
        Assert.Equal(1e-6, Value(warning, "threshold"));
        // Measured as asked: the square end's speed 1 is the loft's mean speed, a third of the span as its handle
        Assert.InRange(five.Value.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-9);
    }

    // ---- The overshoot: proved, measured, warned ----

    [Fact]
    public void Smooths_silent_bulge_now_warns()
    {
        // Circles r 10, 10.5 and 10 at z 0, 0.5 and 30, square at the start, weight 0.1: before 0.12.0 a valid solid
        // ±148 mm wide reaching z 129, without a word (a silent result made loud)
        var result = Loft([Circle(10, 0), Circle(10.5, 0.5), Circle(10, 30)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(0.1) });
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        Assert.True(solid.IsValid);
        var box = Kerf.Measurement.MeasureOperations.Bounds(solid, optimal: true).Value;
        Assert.InRange(box.Maximum.X, 148, 149);
        Assert.InRange(box.Maximum.Z, 129, 130);
        var warning = Overshot(result);
        Assert.NotNull(warning);
        Assert.Equal(0.05, Value(warning!, "threshold"));
        Assert.Equal(1, Value(warning!, "span"));
        Assert.InRange(Value(warning!, "largest"), 13, 13.3);
        Assert.Equal(result.Value.Report.Overshoot.Largest.Value, Value(warning!, "largest"));
        Assert.False(result.Value.Report.Overshoot.Proved);
        Assert.Contains("NoOvershoot keeps between them", warning!.Message, StringComparison.Ordinal);
    }

    // A circle of radius r round a bend of radius R about the z axis, in the plane through the axis at the angle given
    private static Wire Round(double r, double angle, double R = 40)
    {
        var (c, s) = (Math.Cos(angle), Math.Sin(angle));
        return Circle(r, At(P(R * c, R * s, 0), new Vector3D(c, s, 0), new Vector3D(-s, c, 0)));
    }

    private static List<Wire> Bent(string name) => name switch
    {
        "ring of 3, r 5, 6, 5" => [Round(5, 0), Round(6, 2 * Math.PI / 3), Round(5, 4 * Math.PI / 3)],
        "ring of 4, r 5, 7, 5, 7" => [.. Enumerable.Range(0, 4).Select(i => Round(5 + i % 2 * 2, i * Math.PI / 2))],
        "ring of 8" => [.. Enumerable.Range(0, 8).Select(i => Round(5, i * Math.PI / 4))],
        "ring of 24" => [.. Enumerable.Range(0, 24).Select(i => Round(5, i * Math.PI / 12))],
        "elbow 0, 45, 90" => [Round(5, 0), Round(5, Math.PI / 4), Round(5, Math.PI / 2)],
        "elbow of 5 over 90" => [.. Enumerable.Range(0, 5).Select(i => Round(5, i * Math.PI / 8))],
        "elbow of 9 over 90" => [.. Enumerable.Range(0, 9).Select(i => Round(5, i * Math.PI / 16))],
        "elbow 0, 15, 30" => [Round(5, 0), Round(5, Math.PI / 12), Round(5, Math.PI / 6)],
        _ => throw new ArgumentException(name),
    };

    [Theory]
    // Bent lofts (the reviews' referee cases): the bend isn't counted as straying. Like sections that follow the bend
    // measure 0; the ring of 3 and 4, whose sizes change, measure their sizes' bulge alone, under 5e-2. The elbows of 5
    // and 9, whose surfaces swing out of the tube a little (Smooth 0.6% and 0.04% of r, NoOvershoot 3.5% and 1.0%),
    // measure that departure and no more: Smooth stays quiet under 5e-2, NoOvershoot warns past its 1e-6
    [InlineData("ring of 3, r 5, 6, 5", 0.045)]
    [InlineData("ring of 4, r 5, 7, 5, 7", 1e-9)]
    [InlineData("ring of 8", 1e-9)]
    [InlineData("ring of 24", 1e-9)]
    [InlineData("elbow 0, 45, 90", 1e-9)]
    [InlineData("elbow of 5 over 90", 0.04)]
    [InlineData("elbow of 9 over 90", 0.01)]
    [InlineData("elbow 0, 15, 30", 1e-9)]
    public void A_bend_is_not_overshoot(string name, double most)
    {
        var sections = Bent(name);
        var closed = name.StartsWith("ring", StringComparison.Ordinal);
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            if (closed && rule == LoftInterpolation.NoOvershoot)
                continue;
            var result = Loft(sections, new ModelLoftOptions { Interpolation = rule, Closed = closed });
            Assert.True(result.IsSuccess, $"{rule}: {result.Error?.Message}");
            Assert.True(result.Value.Part.Solids().Single().IsValid);
            Assert.InRange(result.Value.Report.Overshoot.Largest.Value, 0, most);
            // Quiet under Smooth's 5e-2; NoOvershoot, whose threshold is 1e-6, warns of the elbows' departure
            Assert.Equal(rule == LoftInterpolation.NoOvershoot && result.Value.Report.Overshoot.Largest.Value > 1e-6, Overshot(result) is not null);
            // The elbows are r 5 round R 40: what is measured is how far the surface leaves the tube outward
            if (!closed)
                Assert.InRange(result.Value.Report.Overshoot.Largest.Value - Outward(result.Value), -2e-4, 2e-4);
        }
    }

    [Fact]
    public void A_bend_measures_nothing_however_it_is_moved_or_scaled()
    {
        // The elbow turned about (1, 2, 3) by 0.7 rad, moved, and scaled by 1e-3 and 1e3
        var axis = new Vector3D(1, 2, 3).Normalized();
        Vector3D Turn(Vector3D x) => x * Math.Cos(0.7) + axis.Cross(x) * Math.Sin(0.7) + axis * (axis.Dot(x) * (1 - Math.Cos(0.7)));
        foreach (var scale in new[] { 1e-3, 1.0, 1e3 })
        {
            var sections = new[] { 0.0, Math.PI / 4, Math.PI / 2 }.Select(angle =>
            {
                var (c, sn) = (Math.Cos(angle), Math.Sin(angle));
                var centre = P(7, -3, 11) + Turn(new Vector3D(40 * c, 40 * sn, 0)) * scale;
                return Circle(5 * scale, At(centre, Turn(new Vector3D(c, sn, 0)), Turn(new Vector3D(-sn, c, 0))));
            }).ToList();
            foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
            {
                var result = Loft(sections, Rule(rule));
                Assert.True(result.IsSuccess, $"{scale} {rule}: {result.Error?.Message}");
                Assert.InRange(result.Value.Report.Overshoot.Largest.Value, 0, 1e-9);
                Assert.Null(Overshot(result));
            }
        }
    }

    // Circles r 5 square to an arc of radius 40 about the z axis, at the angles given (degrees), their seams up
    private static List<Wire> Arc(params double[] degrees) => [.. degrees.Select(d =>
    {
        var t = d * Math.PI / 180;
        return Circle(5, At(P(40 * Math.Cos(t), 40 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0)));
    })];

    // The furthest the loft's lateral faces reach from the bend's axis (z), past the sections' tube at 45, as a share of r
    private static double Outward(LoftedPart made)
    {
        double most = 0;
        foreach (var face in made.Part.Faces().Where(f => !f.TryGetPlane(out _)))
            for (int i = 0; i <= 120; i++)
                for (int j = 0; j <= 120; j++)
                {
                    var q = face.PositionAt(i / 120.0, j / 120.0);
                    most = Math.Max(most, Math.Sqrt(q.X * q.X + q.Y * q.Y) - 45);
                }
        return most / 5;
    }

    [Theory]
    // A loft round a bend that swings out past its sections' tube is measured, by the region its sections sweep along the
    // bend (set by the sections alone), and warns: Smooth past 5e-2, NoOvershoot past 1e-6; Straight never strays
    [InlineData("0, 60, 120, 180", LoftInterpolation.Smooth, 0.26)]
    [InlineData("0, 60, 120, 180", LoftInterpolation.NoOvershoot, 0.286)]
    [InlineData("0, 60, 120, 180", LoftInterpolation.Straight, 0)]
    [InlineData("0, 20, 90", LoftInterpolation.Smooth, 0)]
    [InlineData("0, 20, 90", LoftInterpolation.NoOvershoot, 0.16)]
    [InlineData("0, 20, 90", LoftInterpolation.Straight, 0)]
    [InlineData("0, 45, 90", LoftInterpolation.Smooth, 0)]
    [InlineData("0, 45, 90", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("0, 45, 90", LoftInterpolation.Straight, 0)]
    public void A_loft_that_swings_out_round_a_bend_is_measured_and_warns(string angles, LoftInterpolation rule, double outward)
    {
        var made = Built(Arc([.. angles.Split(", ").Select(double.Parse)]), Rule(rule));
        var reach = Outward(made);
        Assert.Equal(outward, reach, 0.01);
        var measured = made.Part.Warnings.SingleOrDefault(w => w.Code == ModelingDiagnostics.LoftOvershoot);
        if (outward == 0)
        {
            Assert.Null(measured);
            Assert.InRange(made.Report.Overshoot.Largest.Value, 0, 1e-9);
            return;
        }
        Assert.NotNull(measured);
        Assert.InRange(made.Report.Overshoot.Largest.Value, 0.95 * reach, 1.05 * reach);
        // The message doesn't send a Smooth loft to NoOvershoot, which round a bend strays as far or further
        Assert.Contains("round a bend only Straight is sure to keep within them", measured!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_NoOvershoot_bend_with_heavy_square_ends_warns_without_promising_a_weight()
    {
        // Square at both ends at weight 2, the elbow at 0°, 45° and 90° swings out by 23% of r (at weight 1 it doesn't):
        // the warning gives no weight that would keep it within, as 3298's limit is no promise round a bend
        var result = Loft(Arc(0, 45, 90), new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Perpendicular(2), End = new SectionCondition.Perpendicular(2) });
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.InRange(Outward(result.Value), 0.22, 0.24);
        var warning = Overshot(result)!;
        Assert.InRange(Value(warning, "largest"), 0.22, 0.30);
        Assert.DoesNotContain(warning.Values, x => x.Name.EndsWith("-weight-without-overshoot", StringComparison.Ordinal));
        var light = Loft(Arc(0, 45, 90), new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Perpendicular(1), End = new SectionCondition.Perpendicular(1) });
        Assert.Null(Overshot(light));
    }

    [Theory]
    // A span turning half round, either side of where 0.12.0's first measure stopped following the bend (1e-3 short of
    // half a turn) and at and past it: the measure follows the bend smoothly, 6.7e-4 at every angle (the faces reach
    // 7e-5 of r past the tube outward), quiet. Before, from 179.95° on, the span was measured straight and read 4.46, warned
    [InlineData("0, 1, 180.9, 181.9")]
    [InlineData("0, 1, 180.93, 181.93")]
    [InlineData("0, 1, 180.95, 181.95")]
    [InlineData("0, 1, 180.97, 181.97")]
    [InlineData("0, 1, 180.99, 181.99")]
    [InlineData("0, 1, 181, 182")]
    [InlineData("0, 1, 181.03, 182.03")]
    public void A_span_turning_half_round_follows_the_bend(string angles)
    {
        var result = Loft(Arc([.. angles.Split(", ").Select(double.Parse)]), new ModelLoftOptions());
        Assert.True(result.IsSuccess, result.Error?.Message);
        var reach = Outward(result.Value);
        Assert.InRange(reach, 0, 1e-3);
        Assert.InRange(result.Value.Report.Overshoot.Largest.Value, Math.Max(0, reach - 2e-4), 1e-3);
        Assert.Null(Overshot(result));
    }

    [Fact]
    public void A_quarter_bend_of_two_sections_square_at_both_ends_is_quiet()
    {
        // The plainest elbow: two circles a quarter turn apart, leaving and arriving square; it keeps within its tube
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var result = Loft(Arc(0, 90), new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.InRange(Outward(result.Value), -1, 1e-9);
            Assert.Null(Overshot(result));
            Assert.InRange(result.Value.Report.Overshoot.Largest.Value, 0, 1e-9);
        }
    }

    [Fact]
    public void A_Smooth_helix_that_swings_out_warns()
    {
        // Circles r 5 square to a helix of radius 40 and pitch 30, seven over a turn: Smooth leaves their tube by 24% of r
        var pitch = 30 / (2 * Math.PI);
        List<Wire> sections = [.. Enumerable.Range(0, 7).Select(i =>
        {
            var t = i * Math.PI / 3;
            var tangent = new Vector3D(-40 * Math.Sin(t), 40 * Math.Cos(t), pitch).Normalized();
            return Circle(5, At(P(40 * Math.Cos(t), 40 * Math.Sin(t), pitch * t), new Vector3D(-Math.Cos(t), -Math.Sin(t), 0), tangent));
        })];
        var result = Loft(sections, new ModelLoftOptions());
        Assert.InRange(Value(Overshot(result)!, "largest"), 0.22, 0.26);
    }

    [Fact]
    public void A_bulge_round_a_bend_still_warns()
    {
        // A ring whose sizes change unevenly round it bulges between its sections as an uneven vase does
        List<Wire> ring = [Round(5, 0), Round(8, 0.3), Round(5, 2), Round(6, 3.5), Round(5, 5)];
        var result = Loft(ring, new ModelLoftOptions { Closed = true });
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.InRange(Value(Overshot(result)!, "largest"), 0.3, 0.5);
        // The same spacing with one size swings out of the tube by 2.1% of r, which is what it measures, quietly
        var even = Loft([Round(5, 0), Round(5, 0.3), Round(5, 2), Round(5, 3.5), Round(5, 5)], new ModelLoftOptions { Closed = true });
        Assert.InRange(even.Value.Report.Overshoot.Largest.Value, 0.015, 0.025);
        Assert.InRange(even.Value.Report.Overshoot.Largest.Value - Outward(even.Value), -2e-4, 2e-4);
        Assert.Null(Overshot(even));
    }

    [Theory]
    // A Smooth vase with square ends bulges past 5e-2 at any weight, which 0.11 built without a word (a result made
    // loud); NoOvershoot keeps between its sections, proved
    [InlineData(1.0, true, 0.0700)]
    [InlineData(0.01, true, 0.0700)]
    [InlineData(0.01, false, 0.0579)]
    public void A_Smooth_vase_with_square_ends_warns_at_any_weight(double weight, bool both, double largest)
    {
        var square = new SectionCondition.Perpendicular(weight);
        var options = new ModelLoftOptions { Start = square, End = both ? square : new SectionCondition.Free() };
        var result = Loft(Vase(), options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.Equal(largest, Value(Overshot(result)!, "largest"), 5e-4);
        var kept = Loft(Vase(), options with { Interpolation = LoftInterpolation.NoOvershoot });
        Assert.Null(Overshot(kept));
        Assert.True(kept.Value.Report.Overshoot.Proved);
    }

    [Fact]
    public void An_undefined_interpolation_is_refused_at_once()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { Interpolation = (LoftInterpolation)7 });
    }

    [Fact]
    public void The_classic_vase_stays_quiet_under_Smooth_and_says_its_bulge()
    {
        var result = Loft(Vase(), new ModelLoftOptions());
        Assert.Null(Overshot(result));
        Assert.Equal(0.0366, result.Value.Report.Overshoot.Largest.Value, 1e-3);
        Assert.Equal(1, result.Value.Report.Overshoot.Span);
        Assert.False(result.Value.Report.Overshoot.Proved);
    }

    [Theory]
    // Decision 3595: a Proved overshoot bounds the dense grid of the faces themselves, every time; where the grid finds
    // the loft past its sections by more than the figure (a thousandth more, or any), the figure isn't Proved. Where it is
    // Proved, the grid finds nothing past a millionth of the figure's own size above it (the measure's rounding)
    [InlineData("vase", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("vase", LoftInterpolation.Straight, 0)]
    [InlineData("vase", LoftInterpolation.Smooth, 0)]
    [InlineData("bulge", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("bulge", LoftInterpolation.Smooth, 0)]
    [InlineData("moving while growing", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("twisted ellipses", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("circle to square", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("circle to square", LoftInterpolation.Straight, 0)]
    [InlineData("three circles", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("triangle, square, pentagon", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("vase", LoftInterpolation.NoOvershoot, 5)]
    public void A_proved_overshoot_bounds_a_dense_grid_and_a_loft_past_its_sections_is_never_proved(string name, LoftInterpolation rule, double weight)
    {
        List<Wire> sections = name switch
        {
            "vase" => Vase(),
            "bulge" => [Circle(10, 0), Circle(10.5, 0.5), Circle(10, 30)],
            "moving while growing" => [Circle(10, 0, 0), Circle(20, 10, 5), Circle(20, 20, -3), Circle(10, 30, 2)],
            _ => Variant(name).Sections,
        };
        var options = new ModelLoftOptions { Interpolation = rule, Start = weight > 0 ? new SectionCondition.Perpendicular(weight) : new SectionCondition.Free() };
        var made = Built(sections, options);
        var dense = DenseOvershoot(made, sections);
        var figure = made.Report.Overshoot.Largest;
        output.WriteLine($"{name}, {rule}: {figure.Basis} {figure.Value:G3}, dense grid {dense:G3}");
        if (figure.Basis == FigureBasis.Proved)
        {
            Assert.True(made.Report.Overshoot.Proved);
            Assert.True(dense <= figure.Value + 1e-12, $"proved {figure.Value:G3}, the grid finds {dense:G3}");
        }
        else if (dense > 1e-9)
            Assert.NotEqual(FigureBasis.Proved, figure.Basis);
        Assert.Equal(made.Report.Overshoot.Proved, figure.Basis == FigureBasis.Proved);
    }

    [Theory]
    // sections, rule, start weight (0 free): the measure within 5% of a dense grid of the faces themselves
    [InlineData("vase", LoftInterpolation.Smooth, 0)]
    [InlineData("bulge", LoftInterpolation.Smooth, 0.1)]
    [InlineData("vase", LoftInterpolation.NoOvershoot, 5)]
    [InlineData("moving while growing", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("moving while growing", LoftInterpolation.Smooth, 0)]
    [InlineData("twisted ellipses", LoftInterpolation.NoOvershoot, 0)]
    [InlineData("twisted ellipses", LoftInterpolation.Smooth, 0)]
    [InlineData("circle to square", LoftInterpolation.NoOvershoot, 0)]
    public void The_overshoot_measured_is_a_dense_grids(string name, LoftInterpolation rule, double weight)
    {
        List<Wire> sections = name switch
        {
            "vase" => Vase(),
            "bulge" => [Circle(10, 0), Circle(10.5, 0.5), Circle(10, 30)],
            "moving while growing" => [Circle(10, 0, 0), Circle(20, 10, 5), Circle(20, 20, -3), Circle(10, 30, 2)],
            _ => Variant(name).Sections,
        };
        var options = new ModelLoftOptions { Interpolation = rule, Start = weight > 0 ? new SectionCondition.Perpendicular(weight) : new SectionCondition.Free() };
        var made = Built(sections, options);
        var dense = DenseOvershoot(made, sections);
        var measured = made.Report.Overshoot.Largest.Value;
        Assert.True(dense > 1e-6, $"{dense}");
        Assert.InRange(measured, 0.95 * dense, 1.05 * dense);
        // Measured on every span with every peak refined (decision 3516): never below the dense grid, which is the same
        // figure taken knowing nothing of the loft's cells
        Assert.Equal(FigureBasis.Measured, made.Report.Overshoot.Largest.Basis);
        Assert.True(measured >= dense * (1 - 1e-9), $"measured {measured:G17} below the dense grid's {dense:G17}");
    }

    // The sections' centres (by arc length) and normals, the size of the largest (its furthest point from its centre)
    private static (Point3D Centre, Vector3D Normal, double Size)[] Planes(List<Wire> sections) => [.. sections.Select(w =>
    {
        var points = Enumerable.Range(0, 1600).Select(i => w.PositionAt(i / 1600.0, PositionMode.Parameter)).ToList();
        var c = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        var n = new Vector3D(0, 0, 0);
        for (int i = 0; i < points.Count; i++)
            n += (points[i] - c).Cross(points[(i + 1) % points.Count] - c);
        return (c, n.Normalized(), points.Max(p => p.DistanceTo(c)));
    })];

    // The loft's overshoot by a dense grid of its lateral faces, knowing nothing of how it was made: in each face, where
    // it passes through each section (found along its middle), and between each two, each point against the two at its u
    // in the loft's frame (first centre to last, towards the first seam) and about the line through the two centres
    private static double DenseOvershoot(LoftedPart made, List<Wire> sections)
    {
        var planes = Planes(sections);
        var o = planes[0].Centre;
        var e3 = (planes[^1].Centre - o).Normalized();
        var toward = made.Report.Seams[0] - o;
        var e1 = (toward - e3 * toward.Dot(e3)).Normalized();
        var e2 = e3.Cross(e1);
        (double, double, double) Frame(Point3D p) => ((p - o).Dot(e1), (p - o).Dot(e2), (p - o).Dot(e3));
        double largest = 0;
        foreach (var face in made.Part.Faces())
        {
            var surface = face.ToSurface().Value;
            if (surface.TryGetPlane(out _))
                continue;
            var (ub, vb) = face.UVBounds().Value;
            // Where the face passes through each section, along its middle: of its crossings of the section's plane, the
            // one on the section (a loft may cross a plane again further off)
            var through = new List<(int Section, double V)>();
            var middle = ub.Minimum + ub.Length / 2;
            for (int s = 0; s < planes.Length; s++)
            {
                double Signed(double v) => (surface.Evaluate(middle, v) - planes[s].Centre).Dot(planes[s].Normal);
                var (best, nearest) = (double.NaN, double.PositiveInfinity);
                void Keep(double v)
                {
                    var d = ((Shape)sections[s]).DistanceTo(surface.Evaluate(middle, v));
                    if (d < nearest)
                        (best, nearest) = (v, d);
                }
                for (int i = 0; i <= 2000; i++)
                {
                    var v0 = vb.Minimum + vb.Length * i / 2000;
                    var f0 = Signed(v0);
                    if (Math.Abs(f0) < 1e-9)
                    {
                        Keep(v0);
                        continue;
                    }
                    if (i == 2000)
                        break;
                    var v1 = vb.Minimum + vb.Length * (i + 1) / 2000;
                    if (f0 * Signed(v1) < 0 && Math.Abs(Signed(v1)) >= 1e-9)
                    {
                        for (int k = 0; k < 60; k++)
                        {
                            var m = (v0 + v1) / 2;
                            if (Signed(m) * f0 > 0)
                                (v0, f0) = (m, Signed(m));
                            else
                                v1 = m;
                        }
                        Keep((v0 + v1) / 2);
                    }
                }
                if (nearest < 1e-6 * planes[s].Size)
                    through.Add((s, best));
            }
            through = [.. through.OrderBy(x => x.V)];
            for (int i = 0; i + 1 < through.Count; i++)
            {
                var (sa, va) = through[i];
                var (sb, vb2) = through[i + 1];
                if (sb != sa + 1)
                    continue;
                var axis = (planes[sb].Centre - planes[sa].Centre).Normalized();
                double Radius(Point3D p)
                {
                    var d = p - planes[sa].Centre;
                    return (d - axis * d.Dot(axis)).Magnitude;
                }
                for (int m = 0; m <= 2000; m++)
                {
                    var u = ub.Minimum + ub.Length * m / 2000;
                    var (a, b) = (surface.Evaluate(u, va), surface.Evaluate(u, vb2));
                    var (fa, fb) = (Frame(a), Frame(b));
                    var (ra, rb) = (Radius(a), Radius(b));
                    for (int n = 1; n < 200; n++)
                    {
                        var p = surface.Evaluate(u, va + (vb2 - va) * n / 200);
                        var f = Frame(p);
                        static double Past(double x, double lo, double hi) => Math.Max(0, Math.Max(x - Math.Max(lo, hi), Math.Min(lo, hi) - x));
                        var excess = Math.Max(Math.Max(Past(f.Item1, fa.Item1, fb.Item1), Past(f.Item2, fa.Item2, fb.Item2)), Math.Max(Past(f.Item3, fa.Item3, fb.Item3), Radius(p) - Math.Max(ra, rb)));
                        largest = Math.Max(largest, excess);
                    }
                }
            }
        }
        return largest / planes.Max(x => x.Size);
    }

    // ---- End conditions ----

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Each_end_condition_at_each_end_and_weight_is_met_as_measured(LoftInterpolation rule)
    {
        var sections = new List<Wire> { Circle(10, 0), Ellipse(18, 14, Level(15)), Circle(12, 30) };
        var conditions = new (string Name, Func<double, SectionCondition> Make)[]
        {
            ("perpendicular", w => new SectionCondition.Perpendicular(w)),
            ("along", w => new SectionCondition.Along(new Vector3D(0.3, -0.2, 1), w)),
        };
        foreach (var (name, make) in conditions)
            foreach (var weight in new[] { 0.1, 1, 5 })
                foreach (var start in new[] { true, false })
                {
                    var options = new ModelLoftOptions { Interpolation = rule, Start = start ? make(weight) : new SectionCondition.Free(), End = start ? new SectionCondition.Free() : make(weight) };
                    var result = Loft(sections, options);
                    if (!result.IsSuccess)
                    {
                        // Refused only as folding, with the largest weight that builds
                        Assert.True(result.Error!.Code == ConstructionDiagnostics.LoftFolds || result.Error.Code == ModelingDiagnostics.LoftNotProved, result.Error.Message);
                        Assert.Contains(result.Error.Values, x => x.Name == (start ? "largest-start-weight" : "largest-end-weight"));
                        continue;
                    }
                    var end = start ? result.Value.Report.Start! : result.Value.Report.End!;
                    Assert.Same(start ? options.Start : options.End, end.Requested);
                    Assert.InRange(end.AngleFromRequested!.Value.Radians, 0, 1e-9);
                    Assert.True(result.Value.Part.Solids().Single().IsValid);
                }
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void A_weight_past_the_largest_that_builds_is_refused_with_it_and_it_builds(LoftInterpolation rule)
    {
        List<Wire> cylinder = [Circle(10, 0), Circle(10, 10), Circle(10, 20)];
        var refused = Loft(cylinder, new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(12) });
        Assert.False(refused.IsSuccess);
        var largest = Value(refused.Error!, "largest-start-weight");
        Assert.InRange(largest, 0.5, 12);
        Assert.True(Loft(cylinder, new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(largest) }).IsSuccess);
        Assert.False(Loft(cylinder, new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(largest * 1.05) }).IsSuccess);
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void Tangent_to_a_cylinder_and_to_a_spline_face_within_its_tolerance(LoftInterpolation rule)
    {
        var cylinder = Primitives.Cylinder(10, 20).Value.Shape;
        var side = cylinder.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out _)).ToList();
        foreach (var weight in new[] { 0.1, 1, 5 })
        {
            var made = Built([Circle(10, 20), Circle(8, 30), Circle(6, 40)], new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(side, weight) });
            Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-9);
        }
        // A B-spline face: a loft's side; every face of the part given, the caps passed over
        var first = Built([Ellipse(12, 5, Level(0)), Circle(8, 20)], new ModelLoftOptions()).Part;
        var next = Built([Circle(8, 20), Circle(6, 30), Circle(5, 40)], new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(first.Faces()) });
        Assert.InRange(next.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
    }

    [Fact]
    public void A_square_end_on_a_section_turned_square_to_the_next_is_refused()
    {
        // The next section lies in the first's plane's way: the loft's way there lies in it, so it can't be told round
        var result = Loft([Rectangle(16, 16, Level(0)), Rectangle(16, 16, At(P(0, 20, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0)))],
                          new ModelLoftOptions { Start = new SectionCondition.Perpendicular() });
        Assert.False(result.IsSuccess);
        Assert.Contains(result.Error!.Code, new[] { ModelingDiagnostics.LoftSectionEdgeOn, ConstructionDiagnostics.LoftFolds, ModelingDiagnostics.LoftNotProved });
    }

    // ---- The codes ----

    [Fact]
    public void Options_that_conflict_are_refused_before_anything_is_built()
    {
        List<Wire> ring = Variant("ring of six circles").Sections;
        foreach (var (sections, options) in new (List<Wire>, ModelLoftOptions)[]
        {
            (ring, new ModelLoftOptions { Closed = true, Start = new SectionCondition.Perpendicular() }),
            (ring, new ModelLoftOptions { Closed = true, End = new SectionCondition.Along(new Vector3D(0, 0, 1)) }),
            (ring, new ModelLoftOptions { Closed = true, Interpolation = LoftInterpolation.NoOvershoot }),
            (Vase(), new ModelLoftOptions { Interpolation = LoftInterpolation.Straight, End = new SectionCondition.Perpendicular() }),
        })
        {
            var result = Loft(sections, options);
            Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, result.Error?.Code);
        }
        Assert.Contains("Smooth or NoOvershoot", Loft(Vase(), new ModelLoftOptions { Interpolation = LoftInterpolation.Straight, Start = new SectionCondition.Perpendicular() }).Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_direction_not_along_the_loft_is_refused()
    {
        foreach (var (direction, cosine) in new[] { (new Vector3D(1, 0, 0), 0.0), (new Vector3D(0, 0, -1), -1.0), (new Vector3D(1, 0, 0.0005), 0.0005) })
        {
            var result = Loft(Vase(), new ModelLoftOptions { Start = new SectionCondition.Along(direction) });
            Assert.Equal(ModelingDiagnostics.LoftDirectionNotAlong, result.Error?.Code);
            Assert.Equal(cosine, Value(result.Error!, "cosine"), 1e-9);
            Assert.Equal(0, Value(result.Error!, "section"));
        }
        // At the end, the loft's way is still forwards: (0, 0, 1) arrives along it
        Assert.True(Loft(Vase(), new ModelLoftOptions { End = new SectionCondition.Along(new Vector3D(0, 0, 1)) }).IsSuccess);
        KerfAssert.Throws<ArgumentException>(() => new SectionCondition.Along(new Vector3D(0, 0, 0)));
        KerfAssert.Throws<ArgumentException>(() => new SectionCondition.Along(new Vector3D(double.NaN, 0, 1)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Along(new Vector3D(0, 0, 1), 0));
    }

    [Fact]
    public void A_NoOvershoot_loft_that_would_stop_dead_is_refused_as_that()
    {
        var result = Loft([Circle(10, 0), Circle(10, 10), Circle(10, 5)], Rule(LoftInterpolation.NoOvershoot));
        Assert.Equal(ModelingDiagnostics.LoftMonotoneStops, result.Error?.Code);
        Assert.Equal(1, Value(result.Error!, "section"));
    }

    // ---- The crease proof ----

    [Fact]
    public void A_Straight_loft_that_folds_back_at_a_section_is_refused()
    {
        var result = Loft([Circle(10, 0), Circle(10, 10), Circle(10, 5)], Rule(LoftInterpolation.Straight));
        Assert.Equal(ConstructionDiagnostics.LoftFolds, result.Error?.Code);
        Assert.InRange(Value(result.Error!, "z"), 5, 10);
    }

    [Theory]
    // The second span turns 60° and dips below the section between them: its faces cross the span before's away from the
    // crease (at z about 8.4, r 10); not dipping, they don't
    [InlineData(8, false)]
    [InlineData(14, true)]
    public void A_Straight_loft_whose_faces_cross_away_from_a_crease_is_refused(double z, bool builds)
    {
        var t = 60 * Math.PI / 180;
        var turned = new Vector3D(Math.Cos(t), Math.Sin(t), 0);
        Wire Turned(double r, double at) => Circle(r, At(P(0, 0, at), turned, new Vector3D(0, 0, 1)));
        SectionPoint Near(Point3D p) => new SectionPoint.Near(p);
        var options = new ModelLoftOptions
        {
            Interpolation = LoftInterpolation.Straight,
            Seams = [Near(P(10, 0, 0)), Near(P(10, 0, 10)), Near(P(11 * Math.Cos(t), 11 * Math.Sin(t), z)), Near(P(11 * Math.Cos(t), 11 * Math.Sin(t), 20))],
        };
        List<Wire> sections = [Circle(10, 0), Circle(10, 10), Turned(11, z), Turned(11, 20)];
        var result = Loft(sections, options);
        if (builds)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.Null(LoftMeasure.Measure(result.Value.Part.Solids().Single(), sections, false, new Dictionary<int, EndCondition>(), []).SelfIntersection);
            return;
        }
        Assert.Equal(ConstructionDiagnostics.LoftFolds, result.Error?.Code);
        Assert.Contains("runs into itself", result.Error!.Message, StringComparison.Ordinal);
        Assert.InRange(Value(result.Error, "z"), 8, 10);
    }
}
