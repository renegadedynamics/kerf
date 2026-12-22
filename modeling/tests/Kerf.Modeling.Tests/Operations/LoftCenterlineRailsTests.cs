// Rails along a centerline (decisions 3239 and 3240): each built loft measured independently of its report: the rails
// as drawn lie on the part (its edges along each, against the rail), every iso-section is square to the centerline (each
// iso-curve's points share one foot on it), the part is valid; on lines, arcs, helices, splines and a closed centerline,
// with 1, 2 and 4 rails, 2, 3 and 5 sections, holes, Tangent and square ends, at scales 1e-3, 1 and 1e4 and 1e5 away;
// and rails that run back along the centerline, nearly or past it, and that reach near a bend's center.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCenterlineRailsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Curve Arc(double scale = 1) => new Curve([ShapeFactory.Arc(
        new Circle3D(Frame3D.At(P(30 * scale, 0, 0), new Vector3D(-1, 0, 0), new Vector3D(0, -1, 0)), 30 * scale),
        Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(90)).Value]);

    private static IShape1D PathOf(string name, double scale = 1) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 50 * scale)),
        "arc" => Arc(scale),
        "helix" => new Helix(12, 20, 8),
        "spline" => new Spline(P(0, 0, 0), P(20, 20, 10), P(40, -20, 20), P(60, 20, 0), P(80, 0, 40)),
        "loop" => new FilletPolyline([P(0, 0), P(40, 0), P(40, 40), P(0, 40)], 6, close: true),
        _ => throw new ArgumentException(name),
    };

    // The section's radius along the loft, from f0 to f1 of the path
    private static double Radius(double t, double scale) => scale * (2 + 0.5 * Math.Sin(Math.PI * t));

    // A point at local (x, y) of the path's frame at f
    private static Point3D At(IShape1D path, double f, double x, double y) => path.PlacementAt(f).Frame.FromLocalCoordinates(P(x, y));

    // A rail through the sections' circles at angle a (radians), a spline through points at the radius at 37 places and
    // at every section (so it crosses each section on its circle). Not at tenths: there two such rails' maps would agree
    // exactly, which is where the swung surface's degree across is tried (ApplyRails), and a degree too low would be
    // found only by its check after, refused
    private static Curve RailOf(IShape1D path, double f0, double f1, double[] sections, double a, double scale)
    {
        var fs = Enumerable.Range(0, 37).Select(i => (double)i / 36).Concat(sections).Distinct().Order().ToList();
        return new Spline(fs.Select(t =>
        {
            var r = Radius(t, scale);
            return At(path, f0 + (f1 - f0) * t, r * Math.Cos(a), r * Math.Sin(a));
        }));
    }

    private static Result<LoftedPart> Loft(IShape1D path, IEnumerable<Shape> sections, ModelLoftOptions options) =>
        Kerf.Modeling.Operations.Loft(sections, options with { Centerline = (Curve)path });

    // A point's foot on the path, from 4001 samples, then by secant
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
        for (int k = 0; k < 40 && Math.Abs(b - a) > 1e-15 && ga != gb; k++)
        {
            var c = b - gb * (b - a) / (gb - ga);
            (a, ga, b, gb) = (b, gb, c, G(c));
            if (gb == 0)
                break;
        }
        return b;
    }

    // Every iso-curve of every lateral face at five places along, at 17 points across: the largest distance of its points
    // from the plane square to the path through its first point
    internal static double LargestOffPlane(Part part, IShape1D path)
    {
        var largest = 0.0;
        var samples = Enumerable.Range(0, 4001).Select(i => (path.PositionAt(i / 4000.0), path.TangentAt(i / 4000.0).Normalized())).ToArray();
        foreach (var face in part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                for (int j = 0; j <= 4; j++)
                {
                    var v = v0 + (v1 - v0) * (j + 0.5) / 5;
                    var at = Foot(path, samples, b.Evaluate(u0, v));
                    var (c, t) = (path.PositionAt(at), path.TangentAt(at).Normalized());
                    for (int i = 0; i <= 16; i++)
                        largest = Math.Max(largest, Math.Abs((b.Evaluate(u0 + (u1 - u0) * i / 16, v) - c).Dot(t)));
                }
            }
        return largest;
    }

    // The rails as drawn on the part: the part's edges that follow each rail, at 101 points each, against the rail, and
    // their lengths against the rail's (so they cover it). The solid's own distance is far too slow on faces of many spans
    internal static double RailsOff(Part part, IEnumerable<Curve> rails)
    {
        var edges = part.Solids().Single().Edges().ToList();
        var largest = 0.0;
        foreach (var rail in rails)
        {
            var length = rail.Edges().Sum(e => e.Length);
            var near = 1e-4 * length;
            var on = edges.Where(e => rail.DistanceTo(e.PositionAt(0.5)) <= near && rail.DistanceTo(e.PositionAt(0.25)) <= near).ToList();
            foreach (var edge in on)
                for (int i = 0; i <= 100; i++)
                    largest = Math.Max(largest, rail.DistanceTo(edge.PositionAt(i / 100.0)));
            largest = Math.Max(largest, Math.Abs(on.Sum(e => e.Length) - length));
        }
        return largest;
    }

    private static void Measured(Result<LoftedPart> made, IShape1D path, IReadOnlyList<Curve> rails, double size, string what)
    {
        Assert.True(made.IsSuccess, $"{what}: {made.Error?.Message}");
        var part = made.Value.Part;
        Assert.True(part.IsValid, what);
        var tol = Math.Max(1e-7, 1e-9 * size);
        var off = RailsOff(part, rails);
        Assert.True(off <= tol, $"{what}: rails off the part by {off}");
        var tilt = LargestOffPlane(part, path);
        Assert.True(tilt <= Math.Max(1e-6, 1e-9 * size), $"{what}: off plane {tilt}");
        Assert.Equal(rails.Count, made.Value.Report.Rails.Length);
        Assert.All(made.Value.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, tol));
        Console.WriteLine($"{what}: rails off {off:G3}, off plane {tilt:G3}, {made.Value.Report.PoleCount} poles, degree {made.Value.Report.LargestDegree}, fitted {made.Value.Report.Centerline!.Fitted}/{string.Join(",", made.Value.Report.Rails.Select(r => r.Fitted))}");
    }

    public static TheoryData<string, int, int> Cases()
    {
        var data = new TheoryData<string, int, int>();
        foreach (var path in new[] { "line", "arc", "helix", "spline" })
            foreach (var (sections, rails) in new[] { (2, 1), (3, 2), (5, 4), (3, 1), (2, 4) })
                data.Add(path, sections, rails);
        return data;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Rails_are_followed_and_sections_stay_square(string name, int count, int railCount)
    {
        var path = PathOf(name);
        var scale = name == "spline" ? 0.5 : 1;
        var fs = Enumerable.Range(0, count).Select(i => (double)i / (count - 1)).ToArray();
        var sections = fs.Select(f => (Shape)Section(path, f, new Circle(Radius(f, scale)))).ToList();
        var rails = Enumerable.Range(0, railCount).Select(r => RailOf(path, 0, 1, fs, 2 * Math.PI * r / railCount + 0.3, scale)).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Rails = [.. rails.Select(x => new LoftRail(x))] });
        Measured(made, path, rails, 80, $"{name} {count} sections {railCount} rails");
    }

    private static Face Section(IShape1D path, double at, Sketch shape) => (path.PlacementAt(at) * shape).Faces()[0];

    // Lines and coaxial arcs are lines in the centerline's frames: followed exactly
    [Theory]
    [InlineData("line", 1e-3)]
    [InlineData("line", 1.0)]
    [InlineData("line", 1e4)]
    [InlineData("arc", 1e-3)]
    [InlineData("arc", 1.0)]
    [InlineData("arc", 1e4)]
    public void Straight_and_coaxial_rails_are_exact_at_every_scale(string name, double scale)
    {
        var path = PathOf(name, scale);
        var sections = new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2 * scale))).ToList();
        // On the line, straight rails along it; on the arc, arcs about its center through each circle's sides
        var rails = name == "line"
            ? new[] { 0.0, Math.PI / 2 }.Select(a => (Curve)new Line(P(2 * scale * Math.Cos(a), 2 * scale * Math.Sin(a), 0), P(2 * scale * Math.Cos(a), 2 * scale * Math.Sin(a), 50 * scale))).ToList()
            : new[] { 28.0, 32.0 }.Select(r => new Curve([ShapeFactory.Arc(new Circle3D(Frame3D.At(P(30 * scale, 0, 0), new Vector3D(-1, 0, 0), new Vector3D(0, -1, 0)), r * scale),
                Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(90)).Value])).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Rails = [.. rails.Select(x => new LoftRail(x))] });
        Measured(made, path, rails, 60 * scale, $"{name} at {scale}");
        Assert.All(made.Value.Report.Rails, r => Assert.False(r.Fitted));
        var expected = Math.PI * 4 * scale * scale * (name == "line" ? 50 : 15 * Math.PI) * scale;
        Assert.True(Math.Abs(made.Value.Part.Volume - expected) <= 1e-7 * expected, $"{made.Value.Part.Volume} against {expected}");
    }

    // Fitted rails at small and large scales, and far from the origin: at 100,001 mm Windows refused the loft, at 100,000 and
    // 110,000 Linux, for a rail 2.5e-8 mm off read as up to 5.9e-6 by the measure's own rounding (decision 99704)
    [Theory]
    [InlineData(1e-3, 0.0)]
    [InlineData(1e4, 0.0)]
    [InlineData(1.0, 1e4)]
    [InlineData(1.0, 1e5)]
    [InlineData(1.0, 100001.0)]
    [InlineData(1.0, 1.1e5)]
    public void Fitted_rails_hold_at_scale_and_far_away(double scale, double offset)
    {
        var unit = PathOf("arc", scale);
        var fs = new[] { 0.0, 0.5, 1.0 };
        var move = Placement.Translation(offset, 0, 0);
        var path = move * (Curve)unit;
        var sections = fs.Select(f => (Shape)(move * Section(unit, f, new Circle(Radius(f, scale))))).ToList();
        var rails = new[] { 0.3, 2.5 }.Select(a => move * RailOf(unit, 0, 1, fs, a, scale)).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Rails = [.. rails.Select(x => new LoftRail(x))] });
        Measured(made, path, rails, 60 * scale + offset, $"arc at {scale}, {offset} away");
        if (scale == 1)
            Assert.All(made.Value.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, 2.6e-8));
    }

    // Review 1, M1: a rail that is a line but for one pole moved off it, a bump narrower than the even samples that once
    // took it for a line: its poles aren't on one, so it is fitted, on its own spans, and followed (its edge on the part
    // lies on it, and is as long)
    [Theory]
    [InlineData(0.03, 0.5, 301)]
    [InlineData(0.03, 0.05, 301)]
    [InlineData(0.47, 0.5, 601)]
    public void A_bump_on_a_straight_rail_is_followed(double at, double amount, int count)
    {
        var path = PathOf("line");
        const int degree = 5;
        var distinct = count - degree + 1;
        var knots = Enumerable.Range(0, distinct).Select(i => (double)i / (distinct - 1)).ToArray();
        var times = Enumerable.Range(0, distinct).Select(i => i == 0 || i == distinct - 1 ? degree + 1 : 1).ToArray();
        var full = knots.SelectMany((k, i) => Enumerable.Repeat(k, times[i])).ToArray();
        var greville = Enumerable.Range(0, count).Select(i => Enumerable.Range(i + 1, degree).Average(j => full[j])).ToArray();
        var moved = Enumerable.Range(1, count - 2).MinBy(i => Math.Abs(greville[i] - at));
        var poles = Enumerable.Range(0, count).Select(i => P(2 + (i == moved ? amount : 0), 0, 50 * greville[i])).ToArray();
        var rail = new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, times, degree)).Value]);
        var made = Loft(path, [Section(path, 0, new Circle(2)), Section(path, 1, new Circle(2))], new ModelLoftOptions { Rails = [new LoftRail(rail)] });
        Measured(made, path, [rail], 60, $"bump of {amount} at {at}, {count} poles");
        Assert.True(made.Value.Report.Rails[0].Fitted);
    }

    // Review 1, M3: a rail through many points is fitted smoothly across its own knots (a pole a span along a line, not
    // six), so builds in seconds; past the poles a loft along a centerline takes it is refused at once, saying what to
    // simplify, before (a rail of more spans) or after (a helix's rail, three poles a span) its crossings are proved
    [Fact]
    public void Rails_through_many_points_build_or_are_refused_quickly()
    {
        Curve Through(IShape1D path, int n, double angle = 0.3) => new Spline(Enumerable.Range(0, n + 1).Select(i =>
        {
            var t = (double)i / n;
            var a = angle + 0.2 * Math.Sin(6 * Math.PI * t);
            return At(path, t, 2 * Math.Cos(a), 2 * Math.Sin(a));
        }));
        Result<LoftedPart> LoftAlong(IShape1D path, Curve rail) =>
            Loft(path, [Section(path, 0, new Circle(2)), Section(path, 1, new Circle(2))], new ModelLoftOptions { Rails = [new LoftRail(rail)] });
        var line = PathOf("line");
        var rail = Through(line, 400);
        var made = LoftAlong(line, rail);
        Measured(made, line, [rail], 60, "400 points");
        Assert.InRange(made.Value.Report.PoleCount, 1, 30_000);
        foreach (var (path, n) in new[] { (line, 3000), (PathOf("helix"), 2000) })
        {
            // The work limit is counted; the cost is guarded in time, stretched by the load now (LoadFactor)
            TimeSpan bound = LoadFactor.Stretched(TimeSpan.FromSeconds(30));
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var refused = LoftAlong(path, Through(path, n));
            Assert.Equal(ModelingDiagnostics.LoftInexact, refused.Error!.Code);
            Assert.Contains("fewer points or knots", refused.Error.Message);
            Assert.True(watch.Elapsed < bound, $"{n} points: refused after {watch.Elapsed.TotalSeconds} s against {bound.TotalSeconds:F1} s");
        }
        // Review 2, S2: the limit is all the rails' together, so the refusal says their total and the limit, and names the
        // rail that took them past it (not the share the others left it as its limit)
        var helix = PathOf("helix");
        var two = Loft(helix, [Section(helix, 0, new Circle(2)), Section(helix, 1, new Circle(2))],
                       new ModelLoftOptions { Rails = [new LoftRail(Through(helix, 600)), new LoftRail(Through(helix, 600, 0.3 + Math.PI))] });
        Assert.Equal(ModelingDiagnostics.LoftInexact, two.Error!.Code);
        Assert.Contains("The loft's rails would take", two.Error.Message);
        Assert.Contains("past the 2500 a loft along a centerline takes for all its rails (rail 2 took them past it)", two.Error.Message);
    }

    // Review 2, S1: two rails on a coil, each a spline through points at every eightieth of the loft, so through nodes at the
    // seventeen places along where their maps were compared (ApplyRails): they agreed there and differed between by up to
    // 3.9e-4, so each column was swung by one rail's map alone, missed the other rail, and the faces parted at its edge,
    // refused as construction.curves-apart. Now compared on every span of both rails too, they blend, and build
    [Theory]
    [InlineData(Math.PI)]
    [InlineData(1.0)]
    public void Two_rails_agreeing_only_at_their_nodes_on_a_coil_build(double apart)
    {
        var path = new Helix(12, 24, 8);
        double[] fs = [0, 1];
        Curve Through(double a) => new Spline(Enumerable.Range(0, 81).Select(i =>
        {
            var t = i / 80.0;
            var r = Radius(t, 1);
            return At(path, t, r * Math.Cos(a), r * Math.Sin(a));
        }));
        List<Curve> rails = [Through(0.3), Through(0.3 + apart)];
        var made = Loft(path, fs.Select(f => (Shape)Section(path, f, new Circle(Radius(f, 1)))), new ModelLoftOptions { Rails = [.. rails.Select(x => new LoftRail(x))] });
        Measured(made, path, rails, 30, $"two rails {apart} apart on two turns");
    }

    [Fact]
    public void Holes_ends_and_a_closed_centerline_take_rails()
    {
        // Holes: the rail on the outer wire
        var path = PathOf("arc");
        var fs = new[] { 0.0, 0.5, 1.0 };
        var rail = RailOf(path, 0, 1, fs, 0.7, 1);
        var holed = Loft(path, fs.Select(f => (Shape)Section(path, f, new Circle(Radius(f, 1)) - new Circle(1))), new ModelLoftOptions { Rails = [new LoftRail(rail)] });
        Measured(holed, path, [rail], 60, "holes");
        // Square ends on the arc, with coaxial rails, which leave square
        var arcs = new[] { 28.0, 32.0 }.Select(r => new Curve([ShapeFactory.Arc(new Circle3D(Frame3D.At(P(30, 0, 0), new Vector3D(-1, 0, 0), new Vector3D(0, -1, 0)), r),
            Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(90)).Value])).ToList();
        var two = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))).ToList();
        var square = Loft(path, two, new ModelLoftOptions { Rails = [.. arcs.Select(x => new LoftRail(x))], Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Measured(square, path, arcs, 60, "square ends");
        Assert.True(square.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
        // Tangent to a cylinder ending at the arc's start, above it (the arc runs down from it; decision 3275)
        var cylinder = Primitives.Cylinder(2, 5, Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        var side = cylinder.Faces().First(f => f.ToSurface().Value.TryGetCylinder(out _));
        var tangent = Loft(path, two, new ModelLoftOptions { Rails = [.. arcs.Select(x => new LoftRail(x))], Start = new SectionCondition.Tangent([side]) });
        Measured(tangent, path, arcs, 60, "tangent end");
        // A rail that leaves off square at a square end is refused, loudly
        var leaning = Loft(path, [.. fs.Select(f => (Shape)Section(path, f, new Circle(Radius(f, 1))))], new ModelLoftOptions { Rails = [new LoftRail(rail)], Start = new SectionCondition.Perpendicular() });
        Assert.False(leaning.IsSuccess);
        Assert.Contains(leaning.Error!.Code, new[] { ModelingDiagnostics.LoftRailAgainstEnd, ModelingDiagnostics.LoftInexact });
        // A closed centerline, lofted from 0.2 to 0.7 of it
        var loop = PathOf("loop");
        var at = new[] { 0.2, 0.45, 0.7 };
        var looped = RailOf(loop, 0.2, 0.7, [0, 0.5, 1], 1.0, 1);
        var closed = Loft(loop, at.Select((f, i) => (Shape)Section(loop, f, new Circle(Radius(i / 2.0, 1)))), new ModelLoftOptions { Rails = [new LoftRail(looped)] });
        Measured(closed, loop, [looped], 80, "closed centerline");
    }

    // A rail that runs back along the line, past (refused) or nearly (proved, and built)
    [Theory]
    [InlineData(7.5, true)]
    [InlineData(7.9, true)]
    [InlineData(8.2, false)]
    public void A_rail_running_back_along_the_centerline_is_refused(double bulge, bool builds)
    {
        var path = PathOf("line");
        var rail = new Spline(Enumerable.Range(0, 81).Select(i =>
        {
            var f = i / 80.0;
            return P(2 * Math.Cos(0.4 * f), 2 * Math.Sin(0.4 * f), 50 * f + bulge * Math.Pow(Math.Sin(2 * Math.PI * f), 2));
        }));
        var made = Loft(path, new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))), new ModelLoftOptions { Rails = [new LoftRail(rail)] });
        if (builds)
            Measured(made, path, [rail], 60, $"bulge {bulge}");
        else
        {
            Assert.Equal(ModelingDiagnostics.LoftRailCrossesTwice, made.Error!.Code);
            Assert.Contains("centerline", made.Error.Message);
        }
    }

    // Reaching near a bend's center with a rail: found past it, built short of it
    [Theory]
    [InlineData(27.9, true)]
    [InlineData(28.03, false)]
    public void Rails_reaching_near_a_bend_s_center(double offset, bool builds)
    {
        var path = PathOf("arc");
        var place = path.PlacementAt(0);
        var toCenter = (P(30, 0, 0) - path.PositionAt(0)).Normalized();
        var sign = Math.Sign((place.Frame.FromLocalCoordinates(P(1, 0, 0)) - path.PositionAt(0)).Dot(toCenter));
        var sections = new[] { 0.0, 1.0 }.Select(f => (Shape)Section(path, f, Placement.Translation(offset * sign, 0, 0) * new Circle(2))).ToList();
        // A coaxial arc through each circle's outer side, and one in the arc's plane through its inner side
        var rails = new[] { 30 - offset + 2 }.Select(r => new Curve([ShapeFactory.Arc(new Circle3D(Frame3D.At(P(30, 0, 0), new Vector3D(-1, 0, 0), new Vector3D(0, -1, 0)), r),
            Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(90)).Value])).ToList();
        var made = Loft(path, sections, new ModelLoftOptions { Rails = [.. rails.Select(x => new LoftRail(x))] });
        if (builds)
            Measured(made, path, rails, 60, $"offset {offset}");
        else
            Assert.Equal(ModelingDiagnostics.LoftCenterlineTooTight, made.Error!.Code);
    }

    [Fact]
    public void Lofts_along_a_centerline_without_rails_are_unchanged()
    {
        // Round 1's poles: three circles along each centerline (Cost_against_a_sweep_is_reported's lofts)
        foreach (var (name, poles) in new[] { ("arc", 70), ("helix", 1176) })
        {
            var path = PathOf(name);
            // Made split (LoftSplit): round 1's poles were counted face by face, as before the joins of decision 94601
            var made = LoftSplit.Made(() => Loft(path, new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)Section(path, f, new Circle(2))), new ModelLoftOptions()));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(poles, made.Value.Report.PoleCount);
        }
    }
}
