// The loft held square to a centerline (decisions 3232 to 3237): a constant section's volume its area times
// the centerline's length (Pappus) on lines, arcs, line-arc chains, helices and splines, exact where they are lines and
// arcs; every iso-section measured square to the centerline; sections that change, holes, point ends, end conditions,
// scales; every refusal by its code; and lofts without a centerline the same poles to the bit as before.
using System.Diagnostics;
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCenterlineTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // A quarter arc of radius 30 in the XZ plane, rising from the origin and turning towards +x
    private static Curve Arc(double scale = 1) => new Curve([ShapeFactory.Arc(
        new Circle3D(Frame3D.At(P(30 * scale, 0, 0), new Vector3D(-1, 0, 0), new Vector3D(0, -1, 0)), 30 * scale),
        Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(90)).Value]);

    private static IShape1D PathOf(string name, double scale = 1) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 50 * scale)),
        "arc" => Arc(scale),
        // A duct: lines and arcs, tangent where they meet
        "runs" => new FilletPolyline([P(0, 0), P(30, 0), P(30, 30, 10), P(0, 30, 20), P(0, 0, 30)], 5),
        "helix" => new Helix(12, 20, 8),
        "spline" => new Spline(P(0, 0, 0), P(20, 20, 10), P(40, -20, 20), P(60, 20, 0), P(80, 0, 40)),
        _ => throw new ArgumentException(name),
    };

    private static Face Section(IShape1D path, double at, Sketch shape) => (path.PlacementAt(at) * shape).Faces()[0];

    private static Result<LoftedPart> Loft(IShape1D path, IEnumerable<Shape> sections, ModelLoftOptions? options = null) =>
        Kerf.Modeling.Operations.Loft(sections, (options ?? new ModelLoftOptions()) with { Centerline = (Curve)path });

    private static double Length(IShape1D path) => path.AsShape().Edges().Sum(e => e.Length);

    public static TheoryData<string, int> Constant()
    {
        var data = new TheoryData<string, int>();
        foreach (var path in new[] { "line", "arc", "runs", "helix", "spline" })
            foreach (var count in new[] { 2, 3, 5 })
                data.Add(path, count);
        return data;
    }

    // A point's foot on the path, from 4001 samples: where (p − C(t))·T(t) changes sign nearest the point, then by secant
    private static double Foot(IShape1D path, (Point3D C, Vector3D T)[] samples, Point3D p)
    {
        double G(double t) => (p - path.PositionAt(t)).Dot(path.TangentAt(t).Normalized());
        var n = samples.Length - 1;
        var best = -1;
        for (int i = 0; i < n; i++)
        {
            var (g0, g1) = ((p - samples[i].C).Dot(samples[i].T), (p - samples[i + 1].C).Dot(samples[i + 1].T));
            if (g0 * g1 <= 0 && (best < 0 || samples[i].C.DistanceTo(p) < samples[best].C.DistanceTo(p)))
                best = i;
        }
        double a = (double)best / n, b = (best + 1.0) / n, ga = G(a), gb = G(b);
        for (int k = 0; k < 30 && Math.Abs(b - a) > 1e-15 && ga != gb; k++)
        {
            var c = b - gb * (b - a) / (gb - ga);
            (a, ga, b, gb) = (b, gb, c, G(c));
            if (Math.Abs(gb) < 1e-13)
                break;
        }
        return b;
    }

    // Each iso-section's points (on every lateral face, at v) have one foot on the centerline: they lie in its plane there
    private static double LargestOffPlane(LoftedPart made, IShape1D path)
    {
        var largest = 0.0;
        var samples = Enumerable.Range(0, 4001).Select(i => (path.PositionAt(i / 4000.0), path.TangentAt(i / 4000.0).Normalized())).ToArray();
        foreach (var face in made.Part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                for (int j = 0; j <= 2; j++)
                {
                    var v = v0 + (v1 - v0) * (j + 0.5) / 3;
                    var at = Foot(path, samples, b.Evaluate(u0, v));
                    var (c, t) = (path.PositionAt(at), path.TangentAt(at).Normalized());
                    for (int i = 0; i <= 16; i++)
                        largest = Math.Max(largest, Math.Abs((b.Evaluate(u0 + (u1 - u0) * i / 16, v) - c).Dot(t)));
                }
            }
        return largest;
    }

    [Theory]
    [MemberData(nameof(Constant))]
    public void A_constant_section_holds_its_area_times_the_centerline_s_length(string name, int count)
    {
        var path = PathOf(name);
        var sections = Enumerable.Range(0, count).Select(i => (Shape)Section(path, (double)i / (count - 1), new Circle(2))).ToList();
        var made = Loft(path, sections);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var part = made.Value.Part;
        Assert.True(part.IsValid);
        var expected = Math.PI * 4 * Length(path);
        var exact = name is "line" or "arc" or "runs";
        Assert.True(Math.Abs(part.Volume - expected) <= 1e-6 * expected, $"{name} {count}: {part.Volume} against {expected}");
        var report = made.Value.Report.Centerline!;
        Assert.Equal(!exact, report.Fitted);
        Assert.Equal(count, report.Crossings.Length);
        Assert.True(report.Deviation.Value <= (exact ? 1e-10 : 1e-7), $"deviation {report.Deviation.Value}");
        Assert.True(report.LargestTilt.Radians <= (exact ? 1e-12 : 1e-7), $"tilt {report.LargestTilt.Radians}");
        Assert.True(report.TightestRatio < 1);
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-6, $"off plane {LargestOffPlane(made.Value, path)}");
    }

    [Theory]
    [InlineData("line", LoftInterpolation.NoOvershoot)]
    [InlineData("arc", LoftInterpolation.Smooth)]
    [InlineData("arc", LoftInterpolation.Straight)]
    [InlineData("arc", LoftInterpolation.NoOvershoot)]
    [InlineData("runs", LoftInterpolation.Smooth)]
    [InlineData("runs", LoftInterpolation.NoOvershoot)]
    [InlineData("helix", LoftInterpolation.Smooth)]
    [InlineData("helix", LoftInterpolation.NoOvershoot)]
    [InlineData("spline", LoftInterpolation.Smooth)]
    public void Changing_sections_with_holes_stay_square_to_the_centerline(string name, LoftInterpolation rule)
    {
        var path = PathOf(name);
        Sketch Shape(int i) => i switch
        {
            0 => new Circle(3) - new Circle(1.5),
            1 => new Rectangle(5, 3) - new Circle(1),
            2 => new Circle(2.5) - new Rectangle(1.5, 1),
            3 => new Rectangle(4, 4) - new Circle(1.2),
            _ => new Circle(3) - new Circle(2),
        };
        // The spline bends to a radius of 2.5, so its sections are half the size
        var scale = name == "spline" ? 0.5 : 1;
        var sections = Enumerable.Range(0, 5).Select(i => (Shape)Section(path, i / 4.0, Shape(i).Scaled(scale))).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Interpolation = rule });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-6, $"off plane {LargestOffPlane(made.Value, path)}");
        // NoOvershoot keeps each homogeneous coordinate between the sections, which for these rational sections strays a
        // little in space, as it does without a centerline (0.66% for the same sections stacked on a line): measured on the
        // local loft, so about the same along any centerline (1.05% on a line, by its length's spacing), and warned of
        // (review 1, N4: the warning, not a bound, so a larger stray isn't hidden)
        if (rule == LoftInterpolation.NoOvershoot)
        {
            Assert.True(made.Value.Report.Overshoot.Largest.Value > 0, $"overshoot {made.Value.Report.Overshoot.Largest.Value}");
            Assert.Equal(FigureBasis.Measured, made.Value.Report.Overshoot.Largest.Basis);
            Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        }
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Scales_hold_the_same_loft(double scale)
    {
        var path = PathOf("arc", scale);
        var sections = new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2 * scale))).ToList();
        var made = Loft(path, sections);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var expected = Math.PI * 4 * scale * scale * Length(path);
        Assert.True(Math.Abs(made.Value.Part.Volume - expected) <= 1e-6 * expected, $"{made.Value.Part.Volume} against {expected}");
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-9 * Math.Max(1, scale * 30));
    }

    [Theory]
    [InlineData("arc")]
    [InlineData("helix")]
    public void Ends_square_and_along_are_met_at_the_centerline_s_pace(string name)
    {
        var path = PathOf(name);
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Rectangle(4, 2))).ToList();
        var square = Loft(path, sections, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Assert.True(square.IsSuccess, square.Error?.Message);
        Assert.True(square.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
        Assert.True(square.Value.Report.End!.AngleFromRequested!.Value.Radians <= 1e-7);
        Assert.True(LargestOffPlane(square.Value, path) <= 1e-6);
        // Along a direction tilted from the tangent: met, and the sections stay square in between
        var t = path.TangentAt(0).Normalized();
        var across = t.Cross(Math.Abs(t.Y) < 0.9 ? new Vector3D(0, 1, 0) : new Vector3D(1, 0, 0)).Normalized();
        var tilted = (t + 0.05 * across).Normalized();
        var along = Loft(path, sections, new ModelLoftOptions { Start = new SectionCondition.Along(tilted) });
        Assert.True(along.IsSuccess, along.Error?.Message);
        Assert.True(along.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
        Assert.True(LargestOffPlane(along.Value, path) <= 1e-6);
    }

    [Fact]
    public void A_tangent_end_follows_its_faces_at_the_centerline_s_pace()
    {
        // A cone narrowing down to the arc's start, which runs down from it: its lower circle the loft's first section, the
        // cone beyond it (before review 10 it lay below, under the loft, which decision 3275 passes over)
        var path = PathOf("arc");
        var cone = Primitives.Cone(2.5, 2, 5, Frame3D.At(P(0, 0, 5), new Vector3D(1, 0, 0), new Vector3D(0, 0, -1))).Value.Shape;
        var face = cone.Faces().First(f => f.ToSurface().Value.TryGetCone(out _));
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Start = new SectionCondition.Tangent([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.True(made.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-6);
    }

    [Fact]
    public void A_point_end_closes_on_the_centerline()
    {
        var path = PathOf("arc");
        var made = Loft(path, [Section(path, 0, new Circle(3)), Section(path, 0.5, new Circle(2)), ShapeFactory.VertexAt(path.PositionAt(1))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.False(made.Value.Report.Centerline!.Fitted);
    }

    [Fact]
    public void Sections_given_against_the_centerline_s_way_loft_along_it()
    {
        var path = PathOf("runs");
        var sections = new[] { 1.0, 0.5, 0.0 }.Select(f => (Shape)Section(path, f, new Circle(2))).ToList();
        var made = Loft(path, sections);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Math.PI * 4 * Length(path), made.Value.Part.Volume, 1e-6 * Math.PI * 4 * Length(path));
    }

    // Review 1, M1: neighbors facing opposite ways (a U-bend, half a loop) measure their twist in the centerline's frames
    [Fact]
    public void A_U_bend_and_half_a_loop_build()
    {
        var hairpin = new FilletPolyline([P(0, 0), P(20, 0), P(20, 10), P(0, 10)], 5);
        var loop = new FilletPolyline([P(0, 0), P(40, 0), P(40, 40), P(0, 40)], 6, close: true);
        foreach (var (path, at) in new[] { ((IShape1D)hairpin, new[] { 0.0, 1.0 }), (loop, new[] { 0.25, 0.75 }) })
        {
            var made = Loft(path, at.Select(f => (Shape)Section(path, f, new Circle(1.5))));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Part.IsValid);
            Assert.Equal(0, made.Value.Report.Twists.Single().Degrees, 1e-6);
        }
    }

    // Review 1, M2 and S3: a closed centerline is followed its way from the first section, through its start, and a section
    // at its start is there once; three sections that lie the other way round it are followed against it
    [Theory]
    [InlineData("loop", new[] { 0.9, 0.1 }, 0.2)]
    [InlineData("loop", new[] { 0.1, 0.9 }, 0.8)]
    [InlineData("loop", new[] { 0.8, 0.95, 0.1 }, 0.3)]
    [InlineData("loop", new[] { 0.9, 0.0, 0.1 }, 0.2)]
    [InlineData("loop", new[] { 0.1, 0.0, 0.9 }, 0.2)]
    [InlineData("loop", new[] { 0.0, 0.5 }, 0.5)]
    [InlineData("loop", new[] { 0.5, 1.0 }, 0.5)]
    [InlineData("loop", new[] { 0.0, 0.3, 0.55 }, 0.55)]
    [InlineData("circle", new[] { 0.9, 0.1 }, 0.2)]
    [InlineData("circle", new[] { 0.0, 0.5 }, 0.5)]
    [InlineData("circle", new[] { 0.5, 1.0 }, 0.5)]
    public void A_closed_centerline_is_followed_from_the_first_section(string name, double[] at, double share)
    {
        IShape1D path = name == "loop"
            ? new FilletPolyline([P(0, 0), P(40, 0), P(40, 40), P(0, 40)], 6, close: true)
            : new Curve([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 20)).Value]);
        var made = Loft(path, at.Select(f => (Shape)Section(path, f, new Circle(1.5))));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var expected = Math.PI * 2.25 * Length(path) * share;
        Assert.True(Math.Abs(made.Value.Part.Volume - expected) <= 1e-6 * expected, $"{made.Value.Part.Volume} against {expected}");
    }

    // Review 1, S1: only reach towards a bend's center folds, and the bound is the section's own reach, not its poles'
    [Theory]
    [InlineData(27.99, 2.0, 0.0, true)]     // a circle reaching 29.99 into the bend of radius 30
    [InlineData(-28.5, 2.0, 0.0, true)]     // reaching away from it
    [InlineData(-18.0, 21.0, 3.0, true)]    // a flange 42 by 6, from 3 towards the center to 39 away
    [InlineData(28.03, 2.0, 0.0, false)]    // reaching 30.03: past it
    public void Only_reach_towards_a_bend_s_center_folds(double offset, double half, double height, bool builds)
    {
        var path = PathOf("arc");
        var place = path.PlacementAt(0);
        var toCenter = (P(30, 0, 0) - path.PositionAt(0)).Normalized();
        var sign = Math.Sign((place.Frame.FromLocalCoordinates(P(1, 0, 0)) - path.PositionAt(0)).Dot(toCenter));
        Sketch Shape() => Placement.Translation(offset * sign, 0, 0) * (height == 0 ? (Sketch)new Circle(half) : new Rectangle(2 * half, height));
        var made = Loft(path, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, Shape())));
        if (!builds)
        {
            Assert.Equal(ModelingDiagnostics.LoftCenterlineTooTight, made.Error!.Code);
            Assert.Contains("would fold", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var area = height == 0 ? Math.PI * half * half : 2 * half * height;
        var expected = area * Math.PI / 2 * (30 - offset);
        Assert.True(Math.Abs(made.Value.Part.Volume - expected) <= 1e-9 * expected, $"{made.Value.Part.Volume} against {expected}");
    }

    // Review 1, S2 and S4: a spring a fifth of a percent clear of its next coil builds, as the sweep does; a helix with
    // square ends and a section at its middle (at a knot of the helix) builds
    [Fact]
    public void A_close_spring_and_a_helix_square_at_both_ends_build()
    {
        var spring = new Helix(4.02, 8.04, 8);
        var made = Loft(spring, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(spring, f, new Circle(2))));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Math.PI * 4 * Length(spring), made.Value.Part.Volume, 1e-6 * Math.PI * 4 * Length(spring));
        var touching = new Helix(4.01, 8.02, 8);
        Assert.False(Loft(touching, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(touching, f, new Circle(2)))).IsSuccess);
        foreach (var turns in new[] { 20.0 / 12, 5 })
        {
            var helix = new Helix(12, 12 * turns, 8);
            var square = Loft(helix, new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)Section(helix, f, new Circle(2))),
                new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
            Assert.True(square.IsSuccess, square.Error?.Message);
        }
    }

    // Review 2, S1′ and N12: a quarter arc of radius 50 as one degree-5 B-spline of 100 spans, a pole pushed out 0.25 to
    // make a bump between the samples the bend once took (pole 58): its flanks bend outward at 0.184, so a circle of
    // radius 1 offset 4 outward reaches 0.922 of their radius (built, the report saying so), and offset 8, 1.66 (refused
    // as too tight, found, not by the fold proof later)
    [Theory]
    [InlineData(4.0, true)]
    [InlineData(8.0, false)]
    public void A_bump_between_samples_is_bounded_by_the_torsion(double offset, bool builds)
    {
        const int Spans = 100;
        var poles = new Point3D[Spans + 5];
        for (int i = 0; i < poles.Length; i++)
        {
            var (a, r) = (Math.PI / 2 * i / (poles.Length - 1), 50 + (i == 58 ? 0.25 : 0));
            poles[i] = P(r * Math.Cos(a), r * Math.Sin(a));
        }
        var knots = Enumerable.Range(0, Spans + 1).Select(i => (double)i / Spans).ToArray();
        var multiplicities = Enumerable.Range(0, Spans + 1).Select(i => i == 0 || i == Spans ? 6 : 1).ToArray();
        IShape1D path = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, 5)).Value]);
        var sections = new[] { 0.0, 1.0 }.Select(f =>
        {
            var place = path.PlacementAt(f);
            var outward = (path.PositionAt(f) - P(0, 0)).Normalized();
            var (x, y) = ((place.Frame.FromLocalCoordinates(P(1, 0)) - path.PositionAt(f)).Dot(outward), (place.Frame.FromLocalCoordinates(P(0, 1)) - path.PositionAt(f)).Dot(outward));
            return (Shape)Section(path, f, Placement.Translation(offset * x, offset * y, 0) * new Circle(1));
        });
        var made = Loft(path, sections);
        if (!builds)
        {
            Assert.Equal(ModelingDiagnostics.LoftCenterlineTooTight, made.Error!.Code);
            Assert.Contains("would fold", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(0.922, made.Value.Report.Centerline!.TightestRatio, 0.02);
    }

    // A long clamped B-spline of high degree (decisions 3288 to 3291): its arc length's inversion stepped off the curve
    // at its start, and the frame law then never returned (an infinite loop in CorrectedFrenet's bisection) or the fit
    // chased the curve extrapolated and was refused straying 1e6 to 1e12 mm. Each now answers within seconds: built, and
    // checked on its own (every point of its side a radius from the centerline, in the plane square to it there), or
    // refused by its fit's work limit with a bound about this loft, a small fraction of its 1 mm radius. The poles are
    // x = 0.25 i, z = a sin(f i), uniform knots; the cases are those that hung or were refused so on b733a0022
    [Theory]
    [InlineData(150, 25, 0.05, 1.25)]
    [InlineData(200, 25, 0.05, 1.25)]
    [InlineData(400, 25, 0.05, 1.25)]
    [InlineData(800, 25, 0.05, 1.25)]
    [InlineData(200, 15, 0.0, 0.0)]
    [InlineData(200, 15, 0.5, 0.3)]
    [InlineData(400, 11, 0.5, 0.3)]
    public async Task A_long_high_degree_centerline_is_lofted_or_refused_promptly_with_a_true_bound(int count, int degree, double amplitude, double frequency)
    {
        var poles = Enumerable.Range(0, count).Select(i => P(0.25 * i, 0, amplitude * Math.Sin(frequency * i))).ToArray();
        var spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var multiplicities = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        IShape1D path = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, degree)).Value]);
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(1))).ToList();
        // (a TimeoutException where it doesn't answer. The loft takes no cancellation, and .NET can't abort a thread, so on a
        // regression the loft's thread spins on in the test host after the failure, a core for the rest of the run: accepted,
        // as a hang here is a bug to fix at once)
        var made = await Task.Run(() => Loft(path, sections)).WaitAsync(TimeSpan.FromSeconds(60));
        if (!made.IsSuccess)
        {
            var error = made.Error!;
            Assert.True(error.Code == ModelingDiagnostics.LoftInexact, error.Message);
            Assert.True(error.TryGetValue("largest", out var largest) && error.TryGetValue("tolerance", out var tolerance) && largest > tolerance, error.Message);
            Assert.True(largest < 1e-4, $"{count} poles of degree {degree}: bound {largest} mm");
            return;
        }
        var part = made.Value.Part;
        Assert.True(part.IsValid);
        // (the distance to the centerline the kernel's own: nothing of the loft's arc length or frames)
        // (DistanceTo rebuilds the centerline's bounds a call: a 1000-pole centerline's every face took over 400 s, so don't
        // scale these cases up with this check)
        var centerline = path.AsShape();
        var offRadius = 0.0;
        var checkedFaces = 0;
        // Its side: a B-spline face, or along a straight centerline a cylinder (decision 94602), over its face's bounds
        foreach (var face in part.Faces())
            if (face.TryGetSurface(out var surface) && surface is not PlaneSurface)
            {
                checkedFaces++;
                var (u, v) = face.UVBounds().Value;
                for (int j = 0; j <= 8; j++)
                    for (int i = 0; i <= 8; i++)
                        offRadius = Math.Max(offRadius, Math.Abs(centerline.DistanceTo(surface.Evaluate(u.Minimum + u.Length * i / 8, v.Minimum + v.Length * j / 8)) - 1));
            }
        Assert.True(checkedFaces > 0, $"{count} poles of degree {degree}: no side face to check");
        Assert.True(offRadius <= 1e-6, $"{count} poles of degree {degree}: a point of its side {offRadius} mm off its radius");
    }

    // Review 1 of decisions 3288 and 3289 (S1): a clamped degree-3 spline of 100 poles with its knots crowded at the start
    // (k⁸ on 97 spans: the first span 1.3e-16 wide holds a quarter of a mm). Its table's first cell ran across three spans
    // (knots within 1e-12 of the start were dropped) and the inversion, its test of convergence absolute, gave t = 0 for
    // every coordinate there: λ went back (t = 0 at 0.0265 mm, after larger t) and its round trip missed by 4.5e-3 of the
    // length. Now the table is cut at every knot and the test is relative to the cell too: t rises with the coordinate and
    // its coordinate comes back within 1e-9 of the length
    private static BSplineCurve3D Crowded(int count, int degree)
    {
        var poles = Enumerable.Range(0, count).Select(i => P(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        var spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => Math.Pow((double)i / spans, 8)).ToArray();
        var multiplicities = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        return new BSplineCurve3D(poles, knots, multiplicities, degree);
    }

    [Theory]
    [InlineData(100, 3)]
    [InlineData(300, 9)]
    public void A_centerline_with_crowded_knots_inverts_its_arc_length_monotonically(int count, int degree)
    {
        var wire = Wire.FromEdges([ShapeFactory.FromCurve(Crowded(count, degree)).Value]).Value;
        var loft = typeof(Kerf.Modeling.Operations).Assembly.GetType("Kerf.Modeling.ControlledLoft")!;
        var section = loft.GetMethod("ReadWire", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static)!
            .Invoke(null, [wire, (Shape)wire, -1, -1, true, true])!;
        var piece = ((System.Collections.IList)section.GetType().GetProperty("Pieces")!.GetValue(section)!)[0]!;
        var (tAt, coordinateOf) = (piece.GetType().GetMethod("TAt")!, piece.GetType().GetMethod("CoordinateOf")!);
        var length = (double)piece.GetType().GetProperty("ArcLength")!.GetValue(piece)!;
        double last = 0;
        for (int i = 1; i < 2000; i++)
        {
            var c = length * i / 2000;
            var t = (double)tAt.Invoke(piece, [c, LoftPairing.ArcLength])!;
            Assert.True(t >= last, $"t falls back at {c}");
            var back = (double)coordinateOf.Invoke(piece, [t, LoftPairing.ArcLength])!;
            Assert.True(Math.Abs(back - c) <= 1e-9 * length, $"round trip at {c}: {back - c}");
            last = t;
        }
    }

    // The same, lofted: a circle of radius 0.005 at its ends, under the curve's least radius of curvature (0.0099 mm, near
    // x = 0.25, where the crowded spans turn sharply; a radius of 1 is refused, rightly, as it may fold). Built, its side
    // a radius from the centerline by the kernel's own distance (it was refused "straying 0.267 mm", a figure from the
    // wrong λ), or refused with an honest figure: inexact by a bound under 1e-4 mm, or the inversion's own failure
    [Fact]
    public async Task A_loft_along_crowded_knots_builds_true_to_its_radius()
    {
        // (It builds since decision 3293, in about 3 s; review 2 of 3294, N2: a regression to a refusal must fail here)
        IShape1D path = new Curve([ShapeFactory.FromCurve(Crowded(100, 3)).Value]);
        const double Radius = 0.005;
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(Radius))).ToList();
        var made = await Task.Run(() => Loft(path, sections)).WaitAsync(TimeSpan.FromSeconds(60));
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        var part = made.Value.Part;
        Assert.True(part.IsValid);
        var centerline = path.AsShape();
        var (offRadius, checkedFaces) = (0.0, 0);
        foreach (var face in part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                checkedFaces++;
                var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                for (int j = 0; j <= 4; j++)
                    for (int i = 0; i <= 4; i++)
                        offRadius = Math.Max(offRadius, Math.Abs(centerline.DistanceTo(b.Evaluate(u0 + (u1 - u0) * i / 4, v0 + (v1 - v0) * j / 4)) - Radius));
            }
        Assert.True(checkedFaces > 0, "no B-spline face to check");
        Assert.True(offRadius <= 1e-7, $"a point of its side {offRadius} mm off its radius");
    }

    // Review 3, S8: a planar curve has no torsion, so reach away from its center of curvature can't fold: on an ellipse
    // 30 by 15 (its least radius of curvature 7.5) and on a rational quarter circle of radius 10 (as STEP carries arcs),
    // sections offset outward past that radius build; inward past it is found. Sections are placed by hand, square to the
    // curve at its ends, the offset outward (to the right of its way, each curve running anticlockwise)
    [Theory]
    [InlineData("ellipse", 9.0, true)]
    [InlineData("ellipse", 15.0, true)]
    [InlineData("ellipse", -8.1, false)]
    [InlineData("nurbs", 9.5, true)]
    [InlineData("nurbs", 15.0, true)]
    [InlineData("nurbs", -8.1, false)]
    public void Outward_reach_on_planar_curves_builds(string name, double offset, bool builds)
    {
        foreach (var scale in new[] { 1e-3, 1, 1e4 })
        {
            Curve path;
            (Point3D At, Vector3D Tangent)[] ends;
            double radius;
            if (name == "ellipse")
            {
                path = new Curve([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 30 * scale, 15 * scale))).Value]);
                ends = [.. new[] { 0.02, 1.2 }.Select(t => (P(30 * scale * Math.Cos(t), 15 * scale * Math.Sin(t)), new Vector3D(-30 * Math.Sin(t), 15 * Math.Cos(t), 0)))];
                radius = 1;
            }
            else
            {
                var w = Math.Sqrt(0.5);
                var nurbs = new BSplineCurve3D([P(10 * scale, 0), P(10 * scale, 10 * scale), P(0, 10 * scale)], [0.0, 1.0], [3, 3], 2, false, [1, w, 1]);
                path = new Curve([ShapeFactory.FromCurve(nurbs).Value]);
                ends = [(P(10 * scale, 0), new Vector3D(0, 1, 0)), (P(0, 10 * scale), new Vector3D(-1, 0, 0))];
                radius = 2;
            }
            var sections = ends.Select(e =>
            {
                var t = e.Tangent.Normalized();
                var place = Placement.FromFrame(Frame3D.At(e.At, new Vector3D(t.Y, -t.X, 0), t));
                return (Shape)(place * (Placement.Translation(offset * scale, 0, 0) * new Circle(radius * scale))).Faces()[0];
            }).ToList();
            var made = Kerf.Modeling.Operations.Loft(sections, new ModelLoftOptions { Centerline = path });
            if (!builds)
            {
                Assert.Equal(ModelingDiagnostics.LoftCenterlineTooTight, made.Error!.Code);
                Assert.Contains("would fold", made.Error.Message);
                continue;
            }
            Assert.True(made.IsSuccess, $"{scale}: {made.Error?.Message}");
            Assert.True(made.Value.Part.IsValid);
        }
    }

    // Review 3's work-limit case, the second: a long, wound degree-25 B-spline (200 poles, about nine and a half turns of
    // radius 6 at a pitch of 42 mm), one band, once refused by the fit's work limit as a fit still closing in (on
    // integration aa9183011 and on the derivatives branch: "strays 1.61e6 mm ... with 523 poles"). That was no fit
    // closing in: a stray of 1e6 mm is the long-centerline arc-length inversion stepping off the curve, mended by the loft
    // hang lane (decisions 3288 to 3295); with that lane's four files taken back to the branch's it is refused so again,
    // and with only the derivatives lane's kernel files taken back it builds the same loft (volume equal to 7e-12). So a
    // false refusal, removed, and the loft is right: checked independently of the loft and the kernel's evaluation, by
    // de Boor on the poles and their differences. Its tightest bend (13.37 mm) is wider than the 1 mm radius and its
    // turns 42 mm apart, so the tube doesn't overlap itself and Pappus holds: the volume is π r² times the length. The
    // length by 5-point Gauss-Legendre on 8 pieces a span agrees with 4 a span to 1.6e-8, so its own error is far below
    // the check's. The fit's tolerance (4e-7 mm) on the 1 mm radius moves the section's area by at most 8e-7 of it, so
    // 1e-6 is the bound (seen: 6.2e-9). Each end a unit disk centered on the centerline's end and square to it (seen
    // 4e-12 off, 1e-13 tilted). It builds in about 2.4 s. A fit that is still closing in at the limit: the next test
    [Fact]
    public void A_wound_degree_25_B_spline_once_refused_by_its_work_limit_now_lofts_and_holds_its_area_times_its_length()
    {
        const int Degree = 25, Count = 200;
        var poles = Enumerable.Range(0, Count).Select(i => P(2.0 * i, 6 * Math.Sin(i * 0.3), 6 * Math.Cos(i * 0.3))).ToArray();
        var spans = Count - Degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var multiplicities = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? Degree + 1 : 1).ToArray();
        IShape1D wound = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, Degree)).Value]);

        // The centerline on its own, by de Boor on its poles and their differences (nothing of the kernel's evaluation)
        double[] flat = [.. Enumerable.Repeat(0.0, Degree + 1), .. knots[1..^1], .. Enumerable.Repeat(1.0, Degree + 1)];
        static Vector3D[] Differenced(Vector3D[] q, double[] u, int p) =>
            [.. Enumerable.Range(0, q.Length - 1).Select(i => (q[i + 1] - q[i]) * (p / (u[i + p + 1] - u[i + 1])))];
        static Vector3D DeBoor(Vector3D[] q, double[] u, int p, double t)
        {
            var k = Math.Clamp(Array.FindLastIndex(u, x => x <= t), p, q.Length - 1);
            var d = Enumerable.Range(0, p + 1).Select(j => q[j + k - p]).ToArray();
            for (int r = 1; r <= p; r++)
                for (int j = p; j >= r; j--)
                {
                    var i = j + k - p;
                    var a = (t - u[i]) / (u[i + p + 1 - r] - u[i]);
                    d[j] = d[j - 1] * (1 - a) + d[j] * a;
                }
            return d[p];
        }
        var q0 = poles.Select(p => p.ToVector()).ToArray();
        var q1 = Differenced(q0, flat, Degree);
        var u1 = flat[1..^1];
        var q2 = Differenced(q1, u1, Degree - 1);
        var u2 = u1[1..^1];
        // Its tightest bend, on 20 samples a span: the tube of radius 1 can't overlap itself where every bend is wider
        var tightest = double.MaxValue;
        for (int i = 0; i <= 20 * spans; i++)
        {
            var t = (double)i / (20 * spans);
            var (d1, d2) = (DeBoor(q1, u1, Degree - 1, t), DeBoor(q2, u2, Degree - 2, t));
            tightest = Math.Min(tightest, Math.Pow(d1.Magnitude, 3) / d1.Cross(d2).Magnitude);
        }
        // Its length: 5-point Gauss-Legendre on 8 pieces a span
        double[] nodes = [0, -0.5384693101056831, 0.5384693101056831, -0.9061798459386640, 0.9061798459386640];
        double[] gauss = [0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891, 0.2369268850561891];
        double LengthBy(int pieces)
        {
            var sum = 0.0;
            for (int k = 0; k < pieces; k++)
                for (int j = 0; j < nodes.Length; j++)
                    sum += gauss[j] * DeBoor(q1, u1, Degree - 1, (k + 0.5 + 0.5 * nodes[j]) / pieces).Magnitude * 0.5 / pieces;
            return sum;
        }
        var length = LengthBy(8 * spans);

        var watch = Stopwatch.StartNew();
        var made = Loft(wound, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(wound, f, new Circle(1))));
        var seconds = watch.Elapsed.TotalSeconds;
        Console.WriteLine($"wound: {seconds:F2} s, tightest bend {tightest:G6}, length {length:R} (by 4 a span {LengthBy(4 * spans):R}), {made.Error?.Message}");
        Assert.True(tightest > 1, $"tightest bend {tightest}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(seconds < 30, $"{seconds} s");
        var part = made.Value.Part;
        var report = made.Value.Report;
        Console.WriteLine($"volume {part.Volume:R} against {Math.PI * length:R} ({(part.Volume - Math.PI * length) / (Math.PI * length):G3}), valid {part.IsValid}, fitted {report.Centerline!.Fitted}, deviation {report.Centerline.Deviation.Value:G3}, poles {report.PoleCount}, tightest {report.Centerline.TightestRadius:G6}");
        Assert.True(part.IsValid);
        Assert.True(report.Centerline.Fitted);
        Assert.True(report.Centerline.Deviation.Value <= 4e-7, $"deviation {report.Centerline.Deviation.Value}");
        // A bound at degree + 3 points a span, every peak refined: measured (decision 98702)
        Assert.Equal(FigureBasis.Measured, report.Centerline.Deviation.Basis);
        // Not below a dense measure: the loft as defined is the unit tube about the centerline, so a point of the loft as
        // made lies off it by no more than its distance from the point as defined; on a 200 x 16 grid of the lateral face
        var axis = ((IShape)wound).AsShape();
        var offTube = 0.0;
        foreach (var face in part.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)))
        {
            var surface = face.ToSurface().Value;
            var (ub, vb) = face.UVBounds().Value;
            for (int i = 0; i <= 16; i++)
                for (int j = 0; j <= 200; j++)
                    offTube = Math.Max(offTube, Math.Abs(axis.DistanceTo(surface.Evaluate(ub.Minimum + ub.Length * i / 16, vb.Minimum + vb.Length * j / 200)) - 1));
        }
        Console.WriteLine($"off the tube {offTube:G3}, stated {report.Centerline.Deviation}");
        Assert.True(report.Centerline.Deviation.Value >= offTube, $"{report.Centerline.Deviation} below {offTube:G17}");
        var expected = Math.PI * length;
        Assert.True(Math.Abs(part.Volume - expected) <= 1e-6 * expected, $"{part.Volume} against {expected}");
        // The ends: each a unit disk centered on the centerline's end, square to it there
        foreach (var t in new[] { 0.0, 1.0 })
        {
            var (c, d) = (DeBoor(q0, flat, Degree, t), DeBoor(q1, u1, Degree - 1, t).Normalized());
            var end = part.Faces().Where(f => !(f.TryGetSurface(out var s) && s is BSplineSurface)).OrderBy(f => (f.Center(CenterOf.Mass)!.Value.ToVector() - c).Magnitude).First();
            var off = (end.Center(CenterOf.Mass)!.Value.ToVector() - c).Magnitude;
            var tilt = end.NormalAt().Cross(d).Magnitude;
            Console.WriteLine($"end {t}: center off {off:G3}, tilt {tilt:G3}, area {end.Area:R}");
            Assert.True(off <= 1e-9 && tilt <= 1e-9 && Math.Abs(end.Area - Math.PI) <= 1e-9, $"end {t}: center off {off}, tilt {tilt}, area {end.Area}");
        }
    }

    // The fit's work limit, reached by a fit still closing in: the 400-pole degree-25 case of
    // A_long_high_degree_centerline_is_lofted_or_refused_promptly_with_a_true_bound (which takes either outcome), pinned
    // here as refused. At the limit it strays 1.04e-7 mm against 9.98e-8 with 1057 poles, in about 2 s: within a hair of
    // the tolerance, so a genuine fit closing in, not a wrong target (the 1e6 mm strays the case above once gave). (So is
    // its 800-pole case: 3.4e-6 against 2e-7.) Should the fit get cheaper and this build, check the loft as above and find
    // another case, rather than drop the limit's cover
    [Fact]
    public void A_fit_still_closing_in_at_its_work_limit_is_refused_with_a_true_bound()
    {
        const int Count = 400, Degree = 25;
        var poles = Enumerable.Range(0, Count).Select(i => P(0.25 * i, 0, 0.05 * Math.Sin(1.25 * i))).ToArray();
        var spans = Count - Degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var multiplicities = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? Degree + 1 : 1).ToArray();
        IShape1D path = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, Degree)).Value]);
        // The fit's work limit is counted (deterministic); its cost is guarded in time, stretched by the load now (LoadFactor)
        TimeSpan bound = LoadFactor.Stretched(TimeSpan.FromSeconds(30));
        var watch = Stopwatch.StartNew();
        var made = Loft(path, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(1))));
        Console.WriteLine($"400 poles of degree 25: {watch.Elapsed.TotalSeconds:F2} s, {made.Error?.Message}");
        Assert.False(made.IsSuccess);
        var error = made.Error!;
        Assert.Equal(ModelingDiagnostics.LoftInexact, error.Code);
        Assert.Contains("more work than the fit is allowed", error.Message);
        Assert.True(error.TryGetValue("largest", out var largest) && error.TryGetValue("tolerance", out var tolerance) && largest > tolerance, error.Message);
        Assert.True(largest < 1e-4, $"bound {largest} mm");
        Assert.True(watch.Elapsed < bound, $"{watch.Elapsed.TotalSeconds} s against {bound.TotalSeconds:F1} s");
    }

    // High-degree derivatives lane, round 3 (decision 3164): review 3's degree-25 Bézier quarter arc with a bump, which
    // the test above once took for a fit that won't settle. It settles: OCCT's Bohm evaluated its derivatives about 1e-7
    // off at degree 25, above the fit's tolerance (5e-8 mm here), so no fit could meet them; evaluated right, it lofts in
    // under a second. And it is right: a circle carried square along it holds π r² times the arc's length (Pappus), the
    // length taken here independently of the kernel, by Gauss-Legendre on the Bézier's derivative by de Casteljau.
    // What it proves is that the centerline now lofts and the loft is consistent with it; its 1e-6 tolerance could not
    // see derivative errors of the old size (about 1e-7), so it is no test of the derivatives' accuracy: the exact
    // tests (Kerf.Kernel.ModelingData.Tests, HighDegreeDerivativesTests) are
    [Fact]
    public void The_degree_25_Bezier_centerline_once_refused_now_lofts_and_holds_its_area_times_its_length()
    {
        const int Degree = 25;
        var poles = new Point3D[Degree + 1];
        for (int i = 0; i <= Degree; i++)
        {
            var (a, r) = (Math.PI / 2 * i / Degree, 50 + (i == 14 ? 0.5 : 0));
            poles[i] = P(r * Math.Cos(a), r * Math.Sin(a));
        }
        var path = new Curve([ShapeFactory.FromCurve(new BezierCurve3D(poles)).Value]);
        // The fit's work limit is counted (deterministic); its cost is guarded in time, stretched by the load now (LoadFactor)
        TimeSpan bound = LoadFactor.Stretched(TimeSpan.FromSeconds(30));
        var watch = Stopwatch.StartNew();
        var made = Loft(path, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(1))));
        Console.WriteLine($"degree-25 Bézier: {watch.Elapsed.TotalSeconds:F2} s");
        Assert.True(made.IsSuccess, made.Error?.Message);
        var part = made.Value.Part;
        Assert.True(part.IsValid);
        var report = made.Value.Report.Centerline!;
        Assert.True(report.Fitted);
        Assert.True(report.Deviation.Value <= 1e-7, $"deviation {report.Deviation.Value}");

        // The length: the derivative 25 Σ (P[i+1] − P[i]) B(24, i) by de Casteljau, 5-point Gauss-Legendre on 400 pieces
        double Speed(double t)
        {
            var d = new Vector3D[Degree];
            for (int i = 0; i < Degree; i++)
                d[i] = (poles[i + 1] - poles[i]) * Degree;
            for (int level = 1; level < Degree; level++)
                for (int i = 0; i < Degree - level; i++)
                    d[i] = d[i] * (1 - t) + d[i + 1] * t;
            return d[0].Magnitude;
        }
        double[] nodes = [0, -0.5384693101056831, 0.5384693101056831, -0.9061798459386640, 0.9061798459386640];
        double[] gauss = [0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891, 0.2369268850561891];
        var length = 0.0;
        const int Pieces = 400;
        for (int k = 0; k < Pieces; k++)
            for (int j = 0; j < nodes.Length; j++)
                length += gauss[j] * Speed((k + 0.5 + 0.5 * nodes[j]) / Pieces) * 0.5 / Pieces;
        var expected = Math.PI * length;
        Assert.True(Math.Abs(part.Volume - expected) <= 1e-6 * expected, $"{part.Volume} against {expected}");
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-6, $"off plane {LargestOffPlane(made.Value, path)}");
    }

    // Review 3b, S9: the work limit is each band's own, and weighs the centerline's derivatives as they cost, so long or
    // high-degree centerlines whose fits settle build as they did before it: a helix of 20 turns (its 32 bands' fits once
    // ran out of one budget for the whole), and a wavy degree-14 B-spline of 50 poles, one band (once refused at a fifth of
    // its fit, the cost of its evaluations taken as (p + 1)³)
    [Fact]
    public void Long_and_high_degree_centerlines_whose_fits_settle_are_within_the_work_limit()
    {
        var helix = new Helix(12, 240, 8);
        var coiled = Loft(helix, new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)Section(helix, f, new Circle(2))));
        Assert.True(coiled.IsSuccess, coiled.Error?.Message);
        Assert.True(coiled.Value.Report.Centerline!.Fitted);

        const int Degree = 14, Count = 50;
        var poles = Enumerable.Range(0, Count).Select(i => P(2.0 * i, 6 * Math.Sin(i * 0.4), 6 * Math.Cos(i * 0.3))).ToArray();
        var spans = Count - Degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var multiplicities = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? Degree + 1 : 1).ToArray();
        IShape1D wave = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, multiplicities, Degree)).Value]);
        var waved = Loft(wave, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(wave, f, new Circle(1))));
        Assert.True(waved.IsSuccess, waved.Error?.Message);
        Assert.True(waved.Value.Report.Centerline!.Fitted);
        Assert.True(waved.Value.Part.IsValid);
    }

    // Review 2, N11: at 1e4, a section a micrometer either side of a line-arc join (1e-10 of the centerline, so within the
    // snap to the band's end of review 1's S4, or just past it) builds the same loft as one on the join. The sections are
    // placed on the path at scale 1 and moved out: a wire's PlacementAt at 1e4 throws (its projection's tolerance is 1e-7
    // mm, a follow-up outside this lane)
    [Fact]
    public void A_section_a_micrometer_from_a_join_at_1e4_builds_the_same_loft()
    {
        const double Scale = 1e4;
        var unit = new FilletPolyline([P(0, 0), P(30, 0), P(30, 30)], 5);
        var path = new FilletPolyline([P(0, 0), P(30 * Scale, 0), P(30 * Scale, 30 * Scale)], 5 * Scale);
        var length = Length(unit);
        Face Placed(double f, Sketch shape)
        {
            var p = unit.PositionAt(f);
            return (Placement.Translation(p.X * (Scale - 1), p.Y * (Scale - 1), p.Z * (Scale - 1)) * (unit.PlacementAt(f) * shape.Scaled(Scale))).Faces()[0];
        }
        double? first = null;
        foreach (var off in new[] { 0.0, 1e-6, -1e-6, 1e-3 })
        {
            var at = (25 + off / Scale) / length;
            var made = Loft(path, new[] { 0.0, at, 1.0 }.Select((f, i) => (Shape)Placed(f, i == 1 ? new Rectangle(3, 2) : new Circle(1.5))));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Part.IsValid);
            Assert.True(LargestOffPlane(made.Value, path) <= 1e-9 * 30 * Scale, $"off plane {LargestOffPlane(made.Value, path)}");
            first ??= made.Value.Part.Volume;
            Assert.True(Math.Abs(made.Value.Part.Volume - first.Value) <= 1e-7 * first.Value, $"{off}: {made.Value.Part.Volume} against {first}");
        }
    }

    // Decision 3238: L5's tapered end along a centerline leaves at its angle, at the centerline's pace, the sections
    // square to the centerline still
    [Theory]
    [InlineData("line", 2.0)]
    [InlineData("arc", 10.0)]
    [InlineData("arc", 2.0)]
    [InlineData("helix", 2.0)]
    public void A_tapered_end_leaves_at_its_angle_along_the_centerline(string name, double degrees)
    {
        var path = PathOf(name);
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1, Kerf.Geometry.Angle.FromDegrees(degrees)) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.True(made.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-6, $"{made.Value.Report.Start!.AngleFromRequested!.Value.Radians}");
        Assert.True(LargestOffPlane(made.Value, path) <= 1e-6, $"off plane {LargestOffPlane(made.Value, path)}");
        // Along a line the centerline's pace is the loft's own along it, so the lean adds 1/cos to the speed: the same
        // solid as a plain loft weighted by that
        if (name == "line")
        {
            var weight = 1 / Math.Cos(degrees * Math.PI / 180);
            var plain = Kerf.Modeling.Operations.Loft(sections, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(weight, Kerf.Geometry.Angle.FromDegrees(degrees)) });
            Assert.True(plain.IsSuccess, plain.Error?.Message);
            Assert.Equal(plain.Value.Part.Volume, made.Value.Part.Volume, 1e-9 * plain.Value.Part.Volume);
        }
    }

    [Fact]
    public void Refusals_say_why()
    {
        var path = PathOf("arc");
        var two = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))).ToList();
        DiagnosticCode Code(Result<LoftedPart> r) => r.Error!.Code;
        // End weights (rails are taken since decision 3239: LoftCenterlineRailsTests)
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Code(Loft(path, two, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(2) })));
        // A Curvature end (decision 3238), named with the centerline
        var cone = Primitives.Cone(2.5, 2, 5, Frame3D.At(P(0, 0, -5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        var curved = Loft(path, two, new ModelLoftOptions { Start = new SectionCondition.Curvature([cone.Faces()[0]]) });
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Code(curved));
        Assert.Contains("Curvature", curved.Error!.Message);
        Assert.Contains("Centerline", curved.Error.Message);
        // A section tilted off square is taken since decision 3241 (LoftCenterlineTiltTests), its tilt reported
        var tilted = (Shape)(path.PlacementAt(0.5) * (Placement.Rotation(x: Kerf.Geometry.Angle.FromRadians(1e-4)) * new Circle(2))).Faces()[0];
        var notSquare = Loft(path, [two[0], tilted, two[1]]);
        Assert.True(notSquare.IsSuccess, notSquare.Error?.Message);
        Assert.Equal(1e-4, notSquare.Value.Report.Centerline!.Tilts[1].Radians, 1e-12);
        // A section whose plane the centerline never reaches
        var line = new Line(P(0, 0, 0), P(10, 0, 0));
        var away = (Shape)(Placement.Translation(0, 0, 100) * new Circle(2)).Faces()[0];
        Assert.Equal(ModelingDiagnostics.LoftCenterlineMisses, Code(Loft(line, [Section(line, 0, new Circle(2)), away])));
        // Too tight: a section reaching past the arc's center
        var wide = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Rectangle(70, 4))).ToList();
        Assert.Equal(ModelingDiagnostics.LoftCenterlineTooTight, Code(Loft(path, wide)));
        // Coils that meet: a helix whose pitch is less than the section
        var coil = new Helix(3, 9, 8);
        var fat = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(coil, f, new Circle(2))).ToList();
        var coiled = Loft(coil, fat);
        Assert.False(coiled.IsSuccess);
        Assert.Contains(Code(coiled), new[] { ConstructionDiagnostics.LoftFolds, ModelingDiagnostics.LoftNotProved });
        // A centerline in two pieces that don't meet
        var apart = new Curve([new Line(P(0, 0, 0), P(0, 0, 10)).Edges()[0], new Line(P(5, 0, 20), P(5, 0, 30)).Edges()[0]]);
        Assert.Equal(ConstructionDiagnostics.WireNotConnected, Code(Loft(apart, [Section(new Line(P(0, 0, 0), P(0, 0, 10)), 0, new Circle(1)), Section(new Line(P(5, 0, 20), P(5, 0, 30)), 1, new Circle(1))])));
        // Two sections at one place, and three that lie along a loop in no order either way round it
        var loop = new FilletPolyline([P(0, 0), P(40, 0), P(40, 40), P(0, 40)], 6, close: true);
        Assert.Equal(ModelingDiagnostics.LoftCenterlineAmbiguous, Code(Loft(path, [two[0], Section(path, 0.5, new Circle(2)), Section(path, 0.5, new Circle(1)), two[1]])));
        var unordered = Loft(loop, new[] { 0.1, 0.5, 0.3, 0.7 }.Select(f => (Shape)Section(loop, f, new Circle(1))));
        Assert.Equal(ModelingDiagnostics.LoftCenterlineAmbiguous, Code(unordered));
        Assert.Contains("either way round", unordered.Error!.Message);
        // Round a loop and back to the first section: a ring, refused with the ring
        var round = Loft(loop, new[] { 0.0, 0.3, 0.55, 1.0 }.Select(f => (Shape)Section(loop, f, new Circle(1))));
        Assert.Equal(ModelingDiagnostics.LoftCenterlineAmbiguous, Code(round));
        Assert.Contains("a ring", round.Error!.Message);
    }

    [Fact]
    public void Lofts_without_a_centerline_build_the_same_poles_as_before_it()
    {
        // (Off Windows the last bits may differ, so there the values are compared: by LoftGuidesTests, which builds them too)
        var differ = LoftCatalogue.All().Select(c => (c.Name, Outcome: LoftCatalogue.Outcome(c)))
            .Where(c => !Base.TryGetValue(c.Name, out var was) || !LoftValues.SameHash(was, c.Outcome)).Select(c => $"{c.Name} = {c.Outcome}").ToList();
        Assert.True(differ.Count == 0, string.Join("; ", differ));
    }

    // Measured, not asserted: poles and time against the sweep through the same sections
    [Fact]
    public void Cost_against_a_sweep_is_reported()
    {
        foreach (var name in new[] { "arc", "runs", "helix", "spline" })
        {
            var path = PathOf(name);
            var faces = new[] { 0.0, 0.5, 1.0 }.Select(f => Section(path, f, new Circle(2))).ToList();
            var watch = Stopwatch.StartNew();
            var made = Loft(path, faces.Select(x => (Shape)x));
            var loft = watch.Elapsed.TotalMilliseconds;
            Assert.True(made.IsSuccess, made.Error?.Message);
            watch.Restart();
            var swept = Sweep(faces, path, new ModelSweepOptions { Multisection = true });
            var sweep = watch.Elapsed.TotalMilliseconds;
            Console.WriteLine($"{name}: loft {loft:F1} ms {made.Value.Report.PoleCount} poles, degree {made.Value.Report.LargestDegree}; sweep {sweep:F1} ms {(swept.IsSuccess ? swept.Value.Shape.Faces().Sum(f => f.TryGetSurface(out var s) && s is BSplineSurface b ? b.UControlPointCount * b.VControlPointCount : 0) : -1)} poles");
        }
    }

    // Every catalogue loft's outcome at fc76d0a88, before the centerline; at the merge of integration dbd42db66, the hexagon
    // to a square under each rule as L2 changed it (decision 3247, the other way of a tie: integration's own output,
    // LoftGuidesTests keeping the old value as one it must differ from), and the rows L5 added, as LoftGuidesTests' table
    // at dbd42db66 has them
    private static readonly Dictionary<string, string> Base = new()
    {
        ["two circles Smooth"] = "2BC24D7ACF50222C/7A95C653ED7A6A3B",
        ["vase Smooth"] = "2D0EF5C519927548/8D3BD88C5751EC1D",
        ["circle square circle Smooth"] = "6D57B48E5C3420CA/8D3BD88C5751EC1D",
        ["ellipses turned Smooth"] = "430334620BF6EDCC/31990191C86EB2DD",
        ["squares turned Smooth"] = "9E51FF5CC7F03CC2/2CEE9A765F245A91",
        ["blob to circle Smooth"] = "3F9EF3EBE712BBD2/993B126601528219",
        ["triangle to square Smooth"] = "9A982D4CC7F3BBBC/518341C803EDE364",
        ["square to pentagon Smooth"] = "D5DB151CCF229551/ED8D4ABD53108C1B",
        ["hexagon to square Smooth"] = "15D3A424B282713E/B8566B22CC5E79E5",
        ["triangle square pentagon Smooth"] = "B1927A29D3DA83EB/5CB04E87492F25FC",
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
        ["triangle to square Straight"] = "9A982D4CC7F3BBBC/518341C803EDE364",
        ["square to pentagon Straight"] = "D5DB151CCF229551/ED8D4ABD53108C1B",
        ["hexagon to square Straight"] = "15D3A424B282713E/B8566B22CC5E79E5",
        ["triangle square pentagon Straight"] = "36FD641525356E61/5CB04E87492F25FC",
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
        ["triangle to square NoOvershoot"] = "9A982D4CC7F3BBBC/518341C803EDE364",
        ["square to pentagon NoOvershoot"] = "D5DB151CCF229551/ED8D4ABD53108C1B",
        ["hexagon to square NoOvershoot"] = "15D3A424B282713E/B8566B22CC5E79E5",
        ["triangle square pentagon NoOvershoot"] = "20A1D2F3E0EA9426/5CB04E87492F25FC",
        ["square to circle NoOvershoot"] = "1B98D1D29232E51D/F270E4468EBE2266",
        ["rectangle to rectangle NoOvershoot"] = "E3B0C44298FC1C14/484A292CEA9CC491", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 13B0540F3D01BE0E
        ["holes NoOvershoot"] = "759D2CC8B4C39A9F/8D2DE13812EDDC2E", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was F1348DA978B32534
        ["tip NoOvershoot"] = "29E2EE1C38DB8883/06BBEDFB62B6AD4E",
        ["open arcs NoOvershoot"] = "E3B0C44298FC1C14/E08201B89B2283B5", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 66978138D70FE0F0
        ["tangent to a cylinder Smooth"] = "397D06D951B3763B/FB53B224100177A0",
        ["tangent to a box, square end Smooth"] = "B787249322F651FB/F9B4DE229C4E6FAA",
        ["tangent to a loft's side Smooth"] = "BED0154505D78BAD/5B49D36A495C2358", // decision 3264 (L5 round 2): only the spans that fail or come near refined
        ["square ends with holes Smooth"] = "85573170C6C9A390/5F2B8B7B7315574B",
        ["tangent with holes Smooth"] = "C8E328B512680BC2/C91EA77E06C3A6C6",
        ["square open arcs Smooth"] = "D09DC67914D145B7",
        ["tangent to a cylinder NoOvershoot"] = "7008F736E029ECE6/FB53B224100177A0",
        ["tangent to a box, square end NoOvershoot"] = "7644BC507CBF47FC/F9B4DE229C4E6FAA",
        ["tangent to a loft's side NoOvershoot"] = "199420A468C3B1D3/5B49D36A495C2358", // decision 3264 (L5 round 2): only the spans that fail or come near refined
        ["square ends with holes NoOvershoot"] = "2F1FDF57990D8DC8/5F2B8B7B7315574B",
        ["tangent with holes NoOvershoot"] = "00D3F0D22279C4DB/C91EA77E06C3A6C6",
        ["square open arcs NoOvershoot"] = "255AFDFE9FC14373",
        ["vase square ends"] = "F061A3DBD97A874B/8D3BD88C5751EC1D",
        ["along start"] = "B47DA8E9EDB98157/41D02C07610B2EBD",
        ["nose"] = "EAEF2E8FDA3F3422/06BBEDFB62B6AD4E",
        ["ring of circles"] = "EE6F0C1EAE3D4510",
        ["by parameter"] = "DFAA96E58CC8B8DA/FF1AF53E7BFF9DEE",
        // Fitted within 1e-8 mm, not composed exactly (decision 3308; it was 254A7F7607EB469C)
        ["arc length throughout"] = "1DF68C3932B954B0/BFE0CB35EAE6ECD3",
        ["connector"] = "814EB82BF973C671/E7E1221D1BC0DD07",
        ["seams"] = "8CD43AABCFAC8BB4/518341C803EDE364",
    };
}
