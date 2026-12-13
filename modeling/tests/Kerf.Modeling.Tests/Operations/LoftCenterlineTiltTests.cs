// Sections tilted to a centerline (decisions 89812 to 89814): each built loft measured independently of its report: every
// iso-section planar, its plane through the centerline, square to it on the spans between square sections and tilted no
// more than reported beside a tilted one; each section's tilt as reported; the volume Pappus's within 1e-3 (sections whose shadows
// square to the centerline are one circle); the part valid. A 45° mitre at scales 1e-3, 1 and 1e4 and 1e5 away; lines,
// arcs, helices and splines; 2, 3 and 5 sections; holes; square, tapered and Along ends at a tilted section; tilts near
// running back along the centerline; an ambiguous crossing; rails with a tilted section.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCenterlineTiltTests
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
        _ => throw new ArgumentException(name),
    };

    private static double Length(IShape1D path) => path.AsShape().Edges().Sum(e => e.Length);

    // A section at f tilted by the angle about its frame's x axis, its shadow on the plane square to the path a circle of
    // radius r (an ellipse r by r / cos θ); with a hole of half the radius where asked
    private static Face Tilted(IShape1D path, double f, double degrees, double r, bool hole = false)
    {
        var c = Math.Cos(degrees * Math.PI / 180);
        Sketch shape = new Ellipse(r, r / c);
        if (hole)
            shape -= new Ellipse(r / 2, r / 2 / c);
        return (path.PlacementAt(f) * (Placement.Rotation(x: Kerf.Geometry.Angle.FromDegrees(degrees)) * shape)).Faces()[0];
    }

    private static Result<LoftedPart> Loft(IShape1D path, IEnumerable<Shape> sections, ModelLoftOptions? options = null) =>
        Kerf.Modeling.Operations.Loft(sections, (options ?? new ModelLoftOptions()) with { Centerline = (Curve)path });

    // The path's parameter whose point lies in a plane, nearest a point: from 2001 samples, then by secant
    private static double Crossing(IShape1D path, Point3D[] samples, Point3D origin, Vector3D normal, Point3D near)
    {
        double G(double t) => (path.PositionAt(t) - origin).Dot(normal);
        var best = -1;
        var n = samples.Length - 1;
        for (int i = 0; i < n; i++)
            if ((samples[i] - origin).Dot(normal) * (samples[i + 1] - origin).Dot(normal) <= 0 && (best < 0 || samples[i].DistanceTo(near) < samples[best].DistanceTo(near)))
                best = i;
        if (best < 0)
            return double.NaN;
        double a = (double)best / n, b = (best + 1.0) / n, ga = G(a), gb = G(b);
        for (int k = 0; k < 60 && Math.Abs(b - a) > 1e-15 && ga != gb; k++)
        {
            var c = b - gb * (b - a) / (gb - ga);
            (a, ga, b, gb) = (b, gb, c, G(c));
            if (gb == 0)
                break;
        }
        return b;
    }

    // Each iso-curve of each lateral face, at seven places along and 33 points across: its plane (Newell's), how far its
    // points are off it, where the path crosses it, and its tilt from square there
    private static List<(double At, double Flat, double Tilt)> IsoPlanes(Part part, IShape1D path)
    {
        var result = new List<(double, double, double)>();
        var samples = Enumerable.Range(0, 2001).Select(i => path.PositionAt(i / 2000.0)).ToArray();
        foreach (var face in part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                for (int j = 0; j < 7; j++)
                {
                    var v = v0 + (v1 - v0) * (j + 0.5) / 7;
                    var points = Enumerable.Range(0, 33).Select(i => b.Evaluate(u0 + (u1 - u0) * i / 32, v)).ToList();
                    var center = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
                    var normal = new Vector3D(0, 0, 0);
                    for (int i = 0; i + 1 < points.Count; i++)
                        normal += (points[i] - center).Cross(points[i + 1] - center);
                    if (!(normal.Magnitude > 1e-300))
                        continue;
                    // A face across part of a section has an open iso-curve: its plane from its chord and its bow
                    normal = normal.Normalized();
                    var flat = points.Max(p => Math.Abs((p - center).Dot(normal)));
                    var t = Crossing(path, samples, center, normal, center);
                    if (double.IsNaN(t))
                        continue;
                    var tangent = path.TangentAt(t).Normalized();
                    result.Add((t, flat, Math.Acos(Math.Min(1, Math.Abs(normal.Dot(tangent))))));
                }
            }
        return result;
    }

    // A whole section's iso-plane is better found from all its faces at once: the loft's own measure of each iso-curve's
    // points from the plane square to the path through its foot (as LoftCenterlineTests' LargestOffPlane), for square spans
    private static double OffSquare(Part part, IShape1D path, Func<double, bool> square)
    {
        var largest = 0.0;
        var samples = Enumerable.Range(0, 2001).Select(i => (P: path.PositionAt(i / 2000.0), T: path.TangentAt(i / 2000.0).Normalized())).ToArray();
        foreach (var face in part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                for (int j = 0; j < 7; j++)
                {
                    var v = v0 + (v1 - v0) * (j + 0.5) / 7;
                    var first = b.Evaluate(u0, v);
                    // The plane square to the path through the first point (none where the point is past the path's ends)
                    var t = 0.0;
                    {
                        double G(double x) => (first - path.PositionAt(x)).Dot(path.TangentAt(x).Normalized());
                        double S(int i) => (first - samples[i].P).Dot(samples[i].T);
                        var brackets = Enumerable.Range(0, 2000).Where(i => S(i) * S(i + 1) <= 0).ToList();
                        if (brackets.Count == 0)
                            continue;
                        var best = brackets.MinBy(i => samples[i].P.DistanceTo(first));
                        double a = best / 2000.0, c = (best + 1) / 2000.0, ga = G(a), gc = G(c);
                        for (int k = 0; k < 60 && Math.Abs(c - a) > 1e-15 && ga != gc; k++)
                        {
                            var d = c - gc * (c - a) / (gc - ga);
                            (a, ga, c, gc) = (c, gc, d, G(d));
                            if (gc == 0)
                                break;
                        }
                        t = c;
                    }
                    if (!square(t))
                        continue;
                    var (o, n) = (path.PositionAt(t), path.TangentAt(t).Normalized());
                    for (int i = 0; i <= 16; i++)
                        largest = Math.Max(largest, Math.Abs((b.Evaluate(u0 + (u1 - u0) * i / 16, v) - o).Dot(n)));
                }
            }
        return largest;
    }

    private static void Measured(Result<LoftedPart> made, IShape1D path, double[] at, double[] degrees, double r, double size, string what, bool pappus = true,
                                 double pappusTolerance = 1e-3)
    {
        Assert.True(made.IsSuccess, $"{what}: {made.Error?.Message}");
        var part = made.Value.Part;
        Assert.True(part.IsValid, what);
        var report = made.Value.Report.Centerline!;
        // Each section's tilt as reported
        for (int s = 0; s < at.Length; s++)
            Assert.True(Math.Abs(report.Tilts[s].Degrees - Math.Abs(degrees[s])) <= 1e-7, $"{what}: section {s + 1} tilt {report.Tilts[s].Degrees} against {degrees[s]}");
        var tol = Math.Max(1e-6, 1e-9 * size);
        // Every iso-curve planar, and no more tilted than reported
        var planes = IsoPlanes(part, path);
        var flat = planes.Max(x => x.Flat);
        Assert.True(flat <= tol, $"{what}: an iso-curve {flat} off its plane");
        var most = planes.Max(x => x.Tilt);
        Assert.True(most <= report.LargestBlendTilt.Radians + 1e-6, $"{what}: an iso-curve tilted {most} past the reported {report.LargestBlendTilt.Radians}");
        // Square on the spans between two square sections
        bool Square(double t)
        {
            for (int s = 0; s + 1 < at.Length; s++)
                if (t >= at[s] && t <= at[s + 1])
                    return (s == 0 || degrees[s] == 0) && degrees[s] == 0 && degrees[s + 1] == 0
                        && Enumerable.Range(0, at.Length).All(k => degrees[k] == 0 || (k + 1 < at.Length && at[k + 1] <= at[s]) || (k > 0 && at[k - 1] >= at[s + 1]));
            return false;
        }
        var off = OffSquare(part, path, Square);
        Assert.True(off <= tol, $"{what}: {off} off square where square");
        Assert.True(report.LargestTilt.Radians <= 1e-7, $"{what}: LargestTilt {report.LargestTilt.Radians}");
        if (pappus)
        {
            var expected = Math.PI * r * r * Length(path);
            // Within 1e-3 only, by arc length: an ellipse's and a circle's points at one fraction of their lengths aren't at
            // one angle, so where a tilted section meets a square one the iso-curves' shadows bow inside the circle
            // (measured: 2.000 to 1.998 on the line's 45° mitre of radius 2; 1e-5 to 3e-4 of the volume), the pairing's and
            // not the tilt's; paired by parameter they are at one angle, and Pappus holds to rounding (review 1, S4)
            Assert.True(Math.Abs(part.Volume - expected) <= pappusTolerance * expected, $"{what}: volume {part.Volume} against {expected}");
        }
        Console.WriteLine($"{what}: flat {flat:G3}, tilted at most {most * 180 / Math.PI:G4}° (reported {report.LargestBlendTilt.Degrees:G4}°), square off {off:G3}, {made.Value.Report.PoleCount} poles, degree {made.Value.Report.LargestDegree}");
    }

    [Theory]
    [InlineData("line", 1e-3)]
    [InlineData("line", 1.0)]
    [InlineData("line", 1e4)]
    [InlineData("arc", 1e-3)]
    [InlineData("arc", 1.0)]
    [InlineData("arc", 1e4)]
    public void A_45_degree_mitre_builds_at_every_scale(string name, double scale)
    {
        var path = PathOf(name, scale);
        var made = Loft(path, [Tilted(path, 0, 0, 2 * scale), Tilted(path, 1, 45, 2 * scale)]);
        Measured(made, path, [0, 1], [0, 45], 2 * scale, 60 * scale, $"{name} mitre at {scale}");
    }

    // Paired by parameter, the ellipse's and the circle's points at one parameter are at one angle about the centerline, so
    // the shadows are the circle exactly and the volume is Pappus's to rounding (review 1, S4)
    [Theory]
    [InlineData("line", 0.0)]
    [InlineData("line", 45.0)]
    [InlineData("arc", 30.0)]
    public void Paired_by_parameter_a_mitre_holds_Pappus_closely(string name, double degrees)
    {
        var path = PathOf(name);
        var made = Loft(path, [Tilted(path, 0, 0, 2), Tilted(path, 1, degrees, 2)], new ModelLoftOptions { Pairing = LoftPairing.Parameter });
        Measured(made, path, [0, 1], [0, degrees], 2, 60, $"{name} {degrees}° by parameter", pappusTolerance: 1e-9);
    }

    [Fact]
    public void A_mitre_far_from_the_origin_builds()
    {
        var unit = PathOf("arc");
        var move = Placement.Translation(1e5, 0, 0);
        var path = move * (Curve)unit;
        var made = Loft(path, [move * Tilted(unit, 0, 30, 2), move * Tilted(unit, 1, 45, 2)]);
        Measured(made, path, [0, 1], [30, 45], 2, 1e5, "arc mitre 1e5 away");
    }

    public static TheoryData<string, double[], double[]> Cases() => new()
    {
        { "line", [0, 0.5, 1], [0, 30, 0] },
        { "arc", [0, 0.5, 1], [20, 0, -40] },
        { "helix", [0, 0.25, 0.5, 0.75, 1], [0, 0, 35, 0, 0] },
        { "helix", [0, 1], [45, 30] },
        { "spline", [0, 0.25, 0.5, 0.75, 1], [0, 0, 25, 0, 0] },
        { "spline", [0, 0.5, 1], [30, 0, 0] },
    };

    [Theory]
    [MemberData(nameof(Cases))]
    public void Tilted_sections_are_blended_out_and_square_elsewhere(string name, double[] at, double[] degrees)
    {
        var path = PathOf(name);
        var r = name == "spline" ? 1.0 : 2.0;
        var made = Loft(path, at.Select((f, i) => (Shape)Tilted(path, f, degrees[i], r)));
        Measured(made, path, at, degrees, r, 80, $"{name} {string.Join("/", degrees)}");
        // With holes too
        var holed = Loft(path, at.Select((f, i) => (Shape)Tilted(path, f, degrees[i], r, true)));
        Assert.True(holed.IsSuccess, holed.Error?.Message);
        Assert.True(holed.Value.Part.IsValid);
        var expected = Math.PI * 0.75 * r * r * Length(path);
        Assert.True(Math.Abs(holed.Value.Part.Volume - expected) <= 1e-3 * expected, $"holes: {holed.Value.Part.Volume} against {expected}");
    }

    // Decision 89814: Perpendicular at a tilted section is square to the section, at the centerline's pace; a taper leans
    // off it; Along is met as asked
    [Theory]
    [InlineData("line")]
    [InlineData("arc")]
    [InlineData("helix")]
    public void Ends_at_a_tilted_section_leave_square_to_it(string name)
    {
        var path = PathOf(name);
        Shape[] two = [Tilted(path, 0, 30, 2), Tilted(path, 1, 20, 2)];
        var square = Loft(path, two, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Measured(square, path, [0, 1], [30, 20], 2, 60, $"{name} square ends", pappus: false);
        Assert.True(square.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
        Assert.True(square.Value.Report.End!.AngleFromRequested!.Value.Radians <= 1e-7);
        // Independently: the lateral faces leave the first section along its normal
        var frame = path.PlacementAt(0).Frame;
        var normal = (frame.FromLocalCoordinates(P(0, -Math.Sin(Math.PI / 6), Math.Cos(Math.PI / 6))) - frame.FromLocalCoordinates(P(0, 0, 0))).Normalized();
        var worst = 0.0;
        foreach (var face in square.Value.Part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b && b.VKnotSequence[0] == 0)
                for (int i = 0; i <= 8; i++)
                {
                    var u = b.UKnotSequence[0] + (b.UKnotSequence[^1] - b.UKnotSequence[0]) * i / 8;
                    var d = b.Evaluate(u, 1e-7) - b.Evaluate(u, 0);
                    worst = Math.Max(worst, Math.Acos(Math.Min(1, Math.Abs(d.Normalized().Dot(normal)))));
                }
        Assert.True(worst <= 1e-5, $"{name}: leaves {worst} rad off the section's normal");
        var tapered = Loft(path, two, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1, Kerf.Geometry.Angle.FromDegrees(3)) });
        Assert.True(tapered.IsSuccess, tapered.Error?.Message);
        Assert.True(tapered.Value.Part.IsValid);
        Assert.True(tapered.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-6);
        var t = path.TangentAt(0).Normalized();
        var along = Loft(path, two, new ModelLoftOptions { Start = new SectionCondition.Along((t + 0.2 * normal).Normalized()) });
        Assert.True(along.IsSuccess, along.Error?.Message);
        Assert.True(along.Value.Report.Start!.AngleFromRequested!.Value.Radians <= 1e-7);
    }

    // Decision 89813: a big section tilted on a short line runs back along it past about 59° (its pace 50 less 1.5 tan θ
    // times its reach of 20): just short of it builds, past it is found
    [Theory]
    [InlineData(55.0, true)]
    [InlineData(58.5, true)]
    [InlineData(60.0, false)]
    [InlineData(75.0, false)]
    public void A_tilt_that_runs_back_along_the_centerline_is_refused(double degrees, bool builds)
    {
        var path = PathOf("line");
        var made = Loft(path, [Tilted(path, 0, 0, 20), Tilted(path, 1, degrees, 20)]);
        if (builds)
            Measured(made, path, [0, 1], [0, degrees], 20, 60, $"tilt {degrees}");
        else
        {
            Assert.Equal(ModelingDiagnostics.LoftSectionNotSquare, made.Error!.Code);
            Assert.Equal(1, made.Error.Values.Single(x => x.Name == "section").Value);
            Assert.Contains("runs back", made.Error.Message);
        }
    }

    // Review 1, M2: a square section whose center is set off in its plane towards the centerline's next turn, so a tilted
    // crossing of its plane lies nearer its center than its own square one, stays at its square crossing, as in round 1
    // (the same part: volume 1419.8225 there)
    [Theory]
    [InlineData(0.7, 1419.8225)]
    [InlineData(0.8, 1410.7346)]
    public void An_eccentric_square_section_stays_at_its_square_crossing(double share, double volume)
    {
        var helix = new Helix(12, 30, 30);
        const double at = 0.3;
        var (own, tangent) = (helix.PositionAt(at), helix.TangentAt(at).Normalized());
        // The plane's other crossings, from samples; the nearest past the section's own
        var others = new List<Point3D>();
        for (int i = 0; i < 40000; i++)
        {
            var (a, b) = (helix.PositionAt(i / 40000.0), helix.PositionAt((i + 1) / 40000.0));
            var (ga, gb) = ((a - own).Dot(tangent), (b - own).Dot(tangent));
            if (ga * gb < 0)
                others.Add(a + (b - a) * (ga / (ga - gb)));
        }
        var other = others.Where(x => x.DistanceTo(own) > 1).MinBy(x => x.DistanceTo(own));
        var w = (other - own) * share;
        Face Circle(double f) => (helix.PlacementAt(f) * new Circle(1)).Faces()[0];
        var made = Loft(helix, [Circle(0), Placement.Translation(w.X, w.Y, w.Z) * Circle(at), Circle(1)]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var report = made.Value.Report.Centerline!;
        Assert.True(report.Crossings[1].DistanceTo(own) <= 1e-6, $"placed at {report.Crossings[1]}, not {own}");
        Assert.All(report.Tilts, x => Assert.True(x.Radians <= 1e-7, $"tilt {x.Radians}"));
        Assert.True(Math.Abs(made.Value.Part.Volume - volume) <= 1e-3, $"volume {made.Value.Part.Volume} against {volume}");
    }

    [Fact]
    public void Refusals_for_tilted_sections_say_why()
    {
        // A plane that crosses a closed centerline twice, the second within twice the first's distance from its center
        var loop = new FilletPolyline([P(0, 0), P(40, 0), P(40, 40), P(0, 40)], 6, close: true);
        var tilt = Kerf.Geometry.Angle.FromDegrees(5).Radians;
        var plane = Frame3D.At(P(20, 15, 0), new Vector3D(0, 0, 1), new Vector3D(Math.Cos(tilt), Math.Sin(tilt), 0));
        var ambiguous = Loft(loop, [(Placement.FromFrame(plane) * new Circle(2)).Faces()[0], (loop.PlacementAt(0.6) * new Circle(2)).Faces()[0]]);
        Assert.Equal(ModelingDiagnostics.LoftCenterlineAmbiguous, ambiguous.Error!.Code);
        Assert.Contains("tilted", ambiguous.Error.Message);
        // Rails with a tilted section (decision 89814), naming both
        var path = PathOf("line");
        var railed = Loft(path, [Tilted(path, 0, 0, 2), Tilted(path, 1, 20, 2)], new ModelLoftOptions { Rails = [new LoftRail(new Line(P(2, 0, 0), P(2, 0, 50)))] });
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, railed.Error!.Code);
        Assert.Contains("Rails", railed.Error.Message);
        Assert.Contains("Section 2", railed.Error.Message);
    }
}
