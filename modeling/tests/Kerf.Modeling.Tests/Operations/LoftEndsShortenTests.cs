// A Curvature end's tangent shortened where its default length carries the loft far past its sections (decision 90361):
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
    private static double NormalCurvature(Face face, Point3D p, Vector3D d)
    {
        var (uv, gap) = face.ParametersOf(p);
        Assert.True(gap < 1e-6, $"{p} is {gap} from the face");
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
    private static double Strays(Shape loft, Point3D p, Vector3D across, double w)
    {
        var face = loft.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).Single(f => f.ParametersOf(p).Item2 < 1e-6);
        var wanted = 0.08 / (w * w);
        return Math.Abs(NormalCurvature(face, p, across) - wanted) / wanted;
    }

    private static void Shortened(LoftReport.EndReport end, double[] bounds, BoundingBox box, double room = 0.35)
    {
        Assert.True(end.Proved);
        Assert.InRange(end.CurvatureFromRequestedBound!.Value, 0, 1e-6);
        Assert.Equal(1, ((SectionCondition.Curvature)end.Requested).Weight);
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

    public static TheoryData<double> Weights => [1, 0.5, 0.2, 0.1, 0.01, 1e-3];

    [Theory]
    [MemberData(nameof(Weights))]
    public void A_curvature_start_on_a_sharp_face_is_shortened_not_ballooned(double w)
    {
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(w)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(((Shape)made.Value.Surface).IsValid);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        Assert.InRange(made.Value.Report.Overshoot.Largest, 0, 5e-2);
        Shortened(made.Value.Report.Start!, [0, -8, 0, 10, 0, 2.56], made.Value.Surface.Bounds().Value);
        foreach (var x in new[] { 1.0, 5, 9 })
            Assert.InRange(Strays(made.Value.Surface, P(x, 0, 0), new Vector3D(0, 1, 0), w), 0, 1e-6);
    }

    [Theory]
    [MemberData(nameof(Weights))]
    public void A_curvature_end_on_a_sharp_face_is_shortened_not_ballooned(double w)
    {
        var made = SurfaceLoft([Line(P(0, -8, 2.56), P(10, -8, 2.56)), Line(P(0, 0, 0), P(10, 0, 0))],
            new ModelLoftOptions { End = new SectionCondition.Curvature([Rational(w)]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        Shortened(made.Value.Report.End!, [0, -8, 0, 10, 0, 2.56], made.Value.Surface.Bounds().Value);
        foreach (var x in new[] { 1.0, 5, 9 })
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
            // (as before shortening; decision 90361 shortens only a loft built and warned of), naming weights that build
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.LoftNotProved, made.Error!.Code);
            Assert.Contains("end weights carry it too far", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        var box = made.Value.Surface.Bounds().Value;
        Shortened(made.Value.Report.Start!, [0, -8, 0, 10, 0, 2.56], box);
        Shortened(made.Value.Report.End!, [0, -8, 0, 10, 0, 2.56], box);
        foreach (var x in new[] { 1.0, 5, 9 })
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
            // before (decision 90361 shortens only a loft built and warned of), naming a weight that builds
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.LoftNotProved, made.Error!.Code);
            Assert.Contains("end weights carry it too far", made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        Shortened(made.Value.Report.Start!, [-10, -10, 0, 10, 10, 8], made.Value.Part.Bounds().Value, 0.55);
        foreach (var phi in new[] { 0.3, 2, 4 })
        {
            var (c, s) = (Math.Cos(phi), Math.Sin(phi));
            Assert.InRange(Strays(made.Value.Part, P(8 * c, 8 * s, 0), new Vector3D(0, 0, 1), w), 0, 1e-6);
        }
    }

    [Fact]
    public void An_explicit_weight_is_never_shortened()
    {
        // The weight asked is the caller's choice (decision 90361): its bend stands, warned of as before
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([Rational(1e-3)], 0.999) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(0.999, made.Value.Report.Start!.Weight);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
    }
}
