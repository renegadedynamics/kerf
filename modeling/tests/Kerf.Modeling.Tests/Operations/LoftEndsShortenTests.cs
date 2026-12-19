// A Curvature end's tangent shortened where its default length carries the loft far past its sections (decision 3206):
// the balloon onto a rational face of weight w, whose curvature across the loft's edge is 0.08/w² (a radius of 12.5 nm at
// w = 1e-3). At the default length the loft rose to z = 418,096 for sections 10 mm across, warned only; now the end is
// shortened until the loft keeps within 5e-2 of its size, with the same curvature, checked here against the face's
// closed form, independently of the loft's own measure.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftEndsShortenTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Wire Line(Point3D a, Point3D b) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(a, b).Value]).Value;

    // z = y²/25 at w = 1: poles (·, 0, 0), (·, 5, 0), (·, 10, 4) in v, weights 1, w, 1; curvature 0.08/w² across y = 0
    // (turned half a turn about the line x = 5, y = -4, z = 1.28 where sign is -1: the face at the far section)
    private static Face Rational(double w, int sign = 1)
    {
        var (y0, z0) = sign > 0 ? (0.0, 0.0) : (-8.0, 2.56);
        var poles = new Point3D[6];
        for (int i = 0; i < 2; i++)
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (P(10 * i, y0, z0), P(10 * i, y0 + 5 * sign, z0), P(10 * i, y0 + 10 * sign, z0 + 4 * sign));
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 2, 3), [0, 1], [0, 1], [2, 2], [3, 3], 1, 2,
            weights: new Grid<double>(new double[] { 1, w, 1, 1, w, 1 }, 2, 3));
        return ShapeFactory.FromSurface(surface, null, null, null, true).Value;
    }

    // The same profile standing (leaving the rim downward, bending out) turned about z, the rim the circle of radius 8 at
    // z = 0 (an exact NURBS: a rational circle across); the loft leaving it upward flares out as it bends
    private static Face Turned(double w)
    {
        var s = Math.Sqrt(0.5);
        (double X, double Y, double W)[] round = [(1, 0, 1), (1, 1, s), (0, 1, 1), (-1, 1, s), (-1, 0, 1), (-1, -1, s), (0, -1, 1), (1, -1, s), (1, 0, 1)];
        (double R, double Z, double W)[] profile = [(8, 0, 1), (8, -5, w), (12, -10, 1)];
        var poles = new Point3D[27];
        var weights = new double[27];
        for (int i = 0; i < 9; i++)
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = P(profile[j].R * round[i].X, profile[j].R * round[i].Y, profile[j].Z);
                weights[i * 3 + j] = round[i].W * profile[j].W;
            }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 9, 3), [0, 0.25, 0.5, 0.75, 1], [0, 1], [3, 2, 2, 2, 3], [3, 3], 2, 2,
            weights: new Grid<double>(weights, 9, 3));
        return ShapeFactory.FromSurface(surface, null, null, null, true).Value;
    }

    private static Wire Circle(double r, double z) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value]).Value;

    /// <summary>
    /// The normal curvature of a face at p in direction d (in its tangent plane), from its own derivatives, unsigned.
    /// </summary>
    private static double NormalCurvature(Face face, Point3D p, Vector3D d, double scale = 1)
    {
        var (uv, gap) = face.ParametersOf(p, 1e-10 * scale);
        Assert.True(gap < 1e-6 * scale, $"{p} is {gap} from the face");
        var surface = face.ToSurface().Value;
        var x = surface.Derivatives(uv.X, uv.Y, 2);
        var nd = surface.Normal(uv.X, uv.Y);
        var n = new Vector3D(nd.X, nd.Y, nd.Z);
        var (a, b, c) = (x.DerivativeU.Dot(x.DerivativeU), x.DerivativeU.Dot(x.DerivativeV), x.DerivativeV.Dot(x.DerivativeV));
        var det = a * c - b * b;
        d = (d - n * d.Dot(n)).Normalized();
        var (rx, ry) = (x.DerivativeU.Dot(d), x.DerivativeV.Dot(d));
        var (du, dv) = ((c * rx - b * ry) / det, (a * ry - b * rx) / det);
        return Math.Abs(du * du * x.DerivativeUU.Dot(n) + 2 * du * dv * x.DerivativeUV.Dot(n) + dv * dv * x.DerivativeVV.Dot(n));
    }

    // The loft's curvature across its edge at p, against the face's closed form 0.08/w², relative
    private static double Strays(Shape loft, Point3D p, Vector3D across, double w, double scale = 1)
    {
        var face = loft.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).Single(f => f.ParametersOf(p, 1e-10 * scale).Item2 < 1e-6 * scale);
        var wanted = 0.08 / (w * w * scale);
        return Math.Abs(NormalCurvature(face, p, across, scale) - wanted) / wanted;
    }

    private static void Shortened(LoftReport.EndReport end, double[] bounds, BoundingBox box, double room = 0.35)
    {
        Assert.True(end.Proved);
        Assert.InRange(end.CurvatureFromRequestedBound!.Value.Value, 0, 1e-6);
        Assert.Null(((SectionCondition.Curvature)end.Requested).Weight);
        // Shortened where the default length strays (at w = 0.5 with both ends it doesn't, so the default stands)
        Assert.InRange(end.Weight!.Value, 1e-5, 1);
        // Near the inputs: within 5e-2 of the sections' size (about 6.5) of the box they span
        Assert.InRange(box.Minimum.X, bounds[0] - room, bounds[0] + 1e-6);
        Assert.InRange(box.Minimum.Y, bounds[1] - room, bounds[1] + 1e-6);
        Assert.InRange(box.Minimum.Z, bounds[2] - room, bounds[2] + 1e-6);
        Assert.InRange(box.Maximum.X, bounds[3] - 1e-6, bounds[3] + room);
        Assert.InRange(box.Maximum.Y, bounds[4] - 1e-6, bounds[4] + room);
        Assert.InRange(box.Maximum.Z, bounds[5] - 1e-6, bounds[5] + room);
    }

    /// <summary>
    /// Option C (decision 3206): a loft whose default build strays past its own size is shortened, and its kept try was
    /// confirmed by the in-path independent measure (else refused); under its size it is integration's loft to the bit,
    /// default weight, warned of. Either way the tests' own closed-form measure (Strays) is asserted by the caller.
    /// </summary>
    private static void Followed(IReadOnlyList<Diagnostic> diagnostics, LoftReport report, LoftReport.EndReport end, double[] bounds, BoundingBox box, double room = 0.35)
    {
        if (end.Weight == 1)
        {
            // Not a balloon by the trigger's measure: within the loft's size, the larger of its largest section's size and
            // the span's length (S2 of review 1: both ends at w = 0.1 stray 1.61 of the section's size, 0.96 of the span's)
            Assert.InRange(report.Overshoot.Largest.Value, 0, Math.Max(1, report.Overshoot.Lengths.Max()));
            Assert.DoesNotContain(diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
            return;
        }
        Assert.DoesNotContain(diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        // Said, not only reported (N4 of review 1): the end, the weight used, and what the default strayed
        var said = Assert.Single(diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened && d.TryGetValue("section", out var section) && section == (end == report.Start ? 0 : 1));
        Assert.True(said.TryGetValue("weight", out var weight) && weight == end.Weight!.Value);
        Assert.True(said.TryGetValue("default-largest-of-loft", out var was) && was > 1);
        // N4 of review 2: the shortened share is named apart from loft-overshoot's "largest" (a share of the section's size)
        Assert.True(said.TryGetValue("largest-of-loft", out var now) && now >= 0 && now < was);
        Assert.False(said.TryGetValue("largest", out _));
        Assert.InRange(report.Overshoot.Largest.Value, 0, 5e-2);
        Shortened(end, bounds, box, room);
    }

    public static TheoryData<double> Weights => [1, 0.5, 0.2, 0.1, 0.01, 1e-3];

    [Theory]
    [MemberData(nameof(Weights))]
    public void A_curvature_start_on_a_sharp_face_is_shortened_not_ballooned(double w)
    {
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(w)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(((Shape)made.Value.Surface).IsValid);
        Followed(made.Diagnostics, made.Value.Report, made.Value.Report.Start!, [0, -8, 0, 10, 0, 2.56], made.Value.Surface.Bounds().Value);
        foreach (var x in new[] { 0.25, 1, 2.5, 5, 7.5, 9, 9.75 })
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), w), 0, 1e-6);
    }

    [Theory]
    [MemberData(nameof(Weights))]
    public void A_curvature_end_on_a_sharp_face_is_shortened_not_ballooned(double w)
    {
        var made = SurfaceLoft([Line(P(0, -8, 2.56), P(10, -8, 2.56)), Line(P(0, 0, 0), P(10, 0, 0))],
            new ModelLoftOptions { End = new SectionCondition.Curvature([Rational(w)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Followed(made.Diagnostics, made.Value.Report, made.Value.Report.End!, [0, -8, 0, 10, 0, 2.56], made.Value.Surface.Bounds().Value);
        foreach (var x in new[] { 0.25, 1, 2.5, 5, 7.5, 9, 9.75 })
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), w), 0, 1e-6);
    }

    [Theory]
    [MemberData(nameof(Weights))]
    public void Both_ends_on_sharp_faces_are_shortened(double w)
    {
        // The start's face, and the same face turned half a turn onto the far section
        var start = Rational(w);
        var end = Rational(w, -1);
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([start]), End = new SectionCondition.Curvature([end]) });
        if (w <= 0.01)
        {
            // Sharper, both ends' default lengths fold the loft, refused by the fold proof before its overshoot is measured
            // (as before shortening; decision 3206 shortens only a loft built and warned of), naming weights that build
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.LoftNotProved, made.Error!.Code);
            Assert.Contains("end weights carry it too far", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        var box = made.Value.Surface.Bounds().Value;
        Followed(made.Diagnostics, made.Value.Report, made.Value.Report.Start!, [0, -8, 0, 10, 0, 2.56], box);
        Followed(made.Diagnostics, made.Value.Report, made.Value.Report.End!, [0, -8, 0, 10, 0, 2.56], box);
        foreach (var x in new[] { 0.25, 1, 2.5, 5, 7.5, 9, 9.75 })
        {
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), w), 0, 1e-6);
            Assert.InRange(Strays(made.Value.Surface, P(x, -8, 2.56), new Vector3D(0, 1, 0), w), 0, 1e-6);
        }
    }

    [Theory]
    [MemberData(nameof(Weights))]
    public void A_solid_loft_from_a_sharp_turned_face_is_shortened(double w)
    {
        var made = Loft([Circle(8, 0), Circle(10, 8)], new ModelLoftOptions { Start = new SectionCondition.Curvature([Turned(w)]) });
        if (w <= 0.01)
        {
            // Sharper, the default length folds the solid: refused by the fold proof before its overshoot is measured, as
            // before (decision 3206 shortens only a loft built and warned of), naming a weight that builds
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.LoftNotProved, made.Error!.Code);
            Assert.Contains("end weights carry it too far", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Followed(made.Diagnostics, made.Value.Report, made.Value.Report.Start!, [-10, -10, 0, 10, 10, 8], made.Value.Part.Bounds().Value, 0.55);
        foreach (var phi in new[] { 0.3, 2, 4 })
        {
            var (c, s) = (Math.Cos(phi), Math.Sin(phi));
            Assert.InRange(Strays(made.Value.Part, P(8 * c, 8 * s, 0), new Vector3D(0, 0, 1), w), 0, 1e-6);
        }
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(0.999)]
    public void An_explicit_weight_is_never_shortened(double weight)
    {
        // The weight asked, 1 included (S3 of review 1), is the caller's choice (decision 3206): its bend stands, warned
        // of as before
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(1e-3)], weight) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(weight, made.Value.Report.Start!.Weight);
        Assert.True(made.Value.Report.Overshoot.Largest.Value > 1e3);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
    }

    [Fact]
    public void A_tangent_end_keeps_its_double_weight_and_its_build()
    {
        // B1 of review 2: Tangent's weight stays a double (only Curvature's may be null and shortened), so no null weight
        // can reach the build; its default is 1, and a Tangent start, surface or solid, builds as an explicit 1 does, to
        // the bit (as on integration, where the default was that same 1), with no shortening
        Assert.Equal(typeof(double), typeof(SectionCondition.Tangent).GetProperty(nameof(SectionCondition.Tangent.Weight))!.PropertyType);
        Assert.Equal(1, new SectionCondition.Tangent([Rational(0.5)]).Weight);
        static void Same(FaceSurface a, FaceSurface b)
        {
            for (int i = 0; i <= 10; i++)
                for (int j = 0; j <= 10; j++)
                    Assert.Equal(a.Derivatives(i / 10.0, j / 10.0, 1), b.Derivatives(i / 10.0, j / 10.0, 1));
        }
        static FaceSurface Lateral(Shape shape) => shape.Faces().First(f => !f.ToSurface().Value.TryGetPlane(out _)).ToSurface().Value;
        Shape Strip(SectionCondition.Tangent start)
        {
            var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))], new ModelLoftOptions { Start = start });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(1, made.Value.Report.Start!.Weight);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
            return made.Value.Surface;
        }
        Shape Solid(SectionCondition.Tangent start)
        {
            var made = Loft([Circle(8, 0), Circle(10, 8)], new ModelLoftOptions { Start = start });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(1, made.Value.Report.Start!.Weight);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
            return made.Value.Part;
        }
        Same(Lateral(Strip(new SectionCondition.Tangent([Rational(0.5)]))), Lateral(Strip(new SectionCondition.Tangent([Rational(0.5)]) { Weight = 1 })));
        var (free, one) = (Solid(new SectionCondition.Tangent([Turned(0.5)])), Solid(new SectionCondition.Tangent([Turned(0.5)]) { Weight = 1 }));
        Same(Lateral(free), Lateral(one));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(0.5)]
    public void Under_the_loft_s_size_the_default_weight_is_the_build_of_weight_one(double w)
    {
        // Bit for bit: no weight given builds as an explicit 1 where it isn't a balloon (N6 of review 1), the start's
        // overshoot integration's (0.125 at w = 1)
        Shape Made(double? weight)
        {
            var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
                new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(w)], weight) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(1, made.Value.Report.Start!.Weight);
            if (w == 1)
                Assert.Equal(0.125, made.Value.Report.Overshoot.Largest.Value, 3e-3);
            return made.Value.Surface;
        }
        var (free, one) = (Made(null), Made(1));
        var (a, b) = (free.Faces().Single(f => !f.ToSurface().Value.TryGetPlane(out _)).ToSurface().Value, one.Faces().Single(f => !f.ToSurface().Value.TryGetPlane(out _)).ToSurface().Value);
        for (int i = 0; i <= 10; i++)
            for (int j = 0; j <= 10; j++)
                Assert.Equal(a.Derivatives(i / 10.0, j / 10.0, 2), b.Derivatives(i / 10.0, j / 10.0, 2));
    }

    [Fact]
    public void A_start_whose_balloon_goes_is_kept_where_another_span_strays()
    {
        // S1 of review 1, A: a third section the loft strays past (0.068 with no end condition); the start's balloon is
        // judged in its own span, so the shortened loft is kept, and the straying elsewhere is warned of, naming that span
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56)), Line(P(0, -12, 6), P(10, -12, 6))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(0.1)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.Start!.Weight < 1);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened && d.TryGetValue("section", out var section) && section == 0);
        Assert.InRange(made.Value.Report.Overshoot.Largest.Value, 0, 1);
        foreach (var x in new[] { 0.5, 1, 3, 5, 7, 9, 9.5 })
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), 0.1), 0, 1e-6);
    }

    [Theory]
    [InlineData(1.5)]
    [InlineData(2.0)]
    public void A_start_whose_balloon_goes_is_kept_where_the_explicit_end_strays(double endWeight)
    {
        // S1 of review 1, B: the end's explicit weight strays on its own (0.142 at 1.5); the start shortened is kept, and
        // the end's straying warned of as before, not refused
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(0.1)]), End = new SectionCondition.Curvature([Rational(1, -1)], endWeight) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.Start!.Weight < 1);
        Assert.Equal(endWeight, made.Value.Report.End!.Weight);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        foreach (var x in new[] { 0.5, 1, 3, 5, 7, 9, 9.5 })
        {
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), 0.1), 0, 1e-6);
            Assert.InRange(Strays(made.Value.Surface, P(x, -8, 2.56), new Vector3D(0, 1, 0), 1), 0, 1e-6);
        }
    }

    [Theory]
    [InlineData(10.0)]
    [InlineData(20.0)]
    public void A_slender_strip_on_a_mild_face_is_not_reshaped(double far)
    {
        // S2 of review 1, F2: a strip 1 wide and 10 or 20 long; past its section's size (1.18 of it at 10) but not past
        // its own length, so the default stands, warned of as before
        var made = SurfaceLoft([Line(P(0, 0, 0), P(1, 0, 0)), Line(P(0, -far, 0), P(1, -far, 0))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(1)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(1, made.Value.Report.Start!.Weight);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftEndShortened);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
    }

    [Theory]
    // Far from the origin and small (the section 1e-2 across at 1e4 and 1e5 out): a shortened try is measured on the
    // surface built, independently of its proof, before it is returned (decision 3206), on the end edge itself. Each is
    // shortened, passes that measure, and is G2 by the closed form
    [InlineData(0.1, 1e-3, 1e4)]
    [InlineData(0.01, 1e-3, 1e4)]
    [InlineData(0.1, 1e-3, 1e5)]
    [InlineData(0.01, 1e-3, 1e5)]
    [InlineData(0.01, 1, 1e5)]
    public void A_shortened_end_far_from_the_origin_is_G2(double w, double scale, double offset)
    {
        Point3D Q(double x, double y, double z) => P(offset + scale * x, scale * y, scale * z);
        var poles = new Point3D[6];
        for (int i = 0; i < 2; i++)
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (Q(10 * i, 0, 0), Q(10 * i, 5, 0), Q(10 * i, 10, 4));
        var face = ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 2, 3), [0, 1], [0, 1], [2, 2], [3, 3], 1, 2,
            weights: new Grid<double>(new double[] { 1, w, 1, 1, w, 1 }, 2, 3)), null, null, null, true).Value;
        var made = SurfaceLoft([Line(Q(0, 0, 0), Q(10, 0, 0)), Line(Q(0, -8, 2.56), Q(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.Start!.Weight < 1);
        Assert.InRange(made.Value.Report.Overshoot.Largest.Value, 0, 5e-2);
        // The closed form, in a frame moved to the section (exact differences), its curvature 0.08/(w² scale)
        var by = new Vector3D(-offset, 0, 0);
        foreach (var x in new[] { 0.25, 1, 2.5, 5, 7.5, 9, 9.75 })
            Assert.InRange(Strays(((Shape)made.Value.Surface).Translated(by, true), P(scale * x, 0, 0), new Vector3D(0, 1, 0), w, scale), 0, 1e-6);
    }

    [Fact]
    public void A_tiny_sharp_face_far_out_is_refused_not_thrown()
    {
        // Review 1's crash, on integration too: a rational face of weight 1e-2, 1e-2 across, 1e5 from the origin; the
        // default build let "vector has zero norm" escape from the tangent field (bar 2: no exception from a Result)
        Point3D Q(double x, double y, double z) => P(1e5 + 1e-3 * x, 1e5 + 1e-3 * y, 1e5 + 1e-3 * z);
        var poles = new Point3D[6];
        for (int i = 0; i < 2; i++)
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (Q(10 * i, 0, 0), Q(10 * i, 5, 0), Q(10 * i, 10, 4));
        var face = ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 2, 3), [0, 1], [0, 1], [2, 2], [3, 3], 1, 2,
            weights: new Grid<double>(new double[] { 1, 0.01, 1, 1, 0.01, 1 }, 2, 3)), null, null, null, true).Value;
        var made = SurfaceLoft([Line(Q(0, 0, 0), Q(10, 0, 0)), Line(Q(0, -8, 2.56), Q(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        // Its row's derivatives turn parallel where the twist is measured: now unmeasured there, refined, and refused with
        // a cause (the end can't be shown to follow its faces), a Result's failure, never an exception
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
        Assert.Contains("Section 1", made.Error.Message);
    }
}
