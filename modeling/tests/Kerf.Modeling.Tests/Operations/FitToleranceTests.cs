// The fit tolerances of fillets and sweeps (decisions 93201-93203, placeholders): fitted to 1e-5 by default, from OCCT's
// 1e-4; each fitted face states at least the distance it is from the true surface; ModelFilletOptions.Tolerance and
// ModelSweepOptions.Tolerance honoured as given, a tolerance below what a round can reach refused loudly, and a bad value
// refused. Each surface is measured against its closed form (a canal surface: the envelope of the rolling ball, or of the
// tube's circle along the helix), apart from the code that built it.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class FitToleranceTests
{
    private static readonly Vector3D Xv = new(1, 0, 0), Zv = new(0, 0, 1);

    private static Part Cylinder(Point3D center, Vector3D direction, double length, double radius) =>
        new(Extrude(Frame3D.At(center, zDirection: direction) * new Sketch(new Circle(radius)), length).Value);

    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static bool Every(Edge e, Func<Point3D, bool> f) => Enumerable.Range(0, 5).All(i => f(e.PositionAt(i / 4.0)));

    // A post of radius 6 standing on a bar of radius 10, its joint rounded at 2: the round is the envelope of a ball of
    // radius 2 whose centre is 12 from the bar's axis (X) and 8 from the post's (Z)
    private static Part Tee() => Cylinder(new Point3D(-30, 0, 0), Xv, 60, 10) + Cylinder(new Point3D(0, 0, 0), Zv, 25, 6);

    private static List<Edge> TeeJoint(Part tee) =>
        tee.Edges().Where(e => Every(e, p => Near(Math.Sqrt(p.X * p.X + p.Y * p.Y), 6) && p.Z > 1 && p.Z < 20)).ToList();

    private static Canal TeeRound() =>
        new(t => (8 * Math.Cos(t), 8 * Math.Sin(t), Math.Sqrt(144 - 64 * Math.Sin(t) * Math.Sin(t))), 0, 2 * Math.PI, 2);

    // A post of radius 6 leaning 30 degrees in X through a plate 10 thick, its joint with the plate's top rounded at 2: the
    // ball's centre is 8 from the post's axis at a height of 7
    private static Part Oblique() =>
        new Part(new Box(60, 40, 10)) + Cylinder(new Point3D(0, 0, 0), new Vector3D(0.5, 0, Math.Sqrt(3) / 2), 22, 6);

    private static List<Edge> ObliqueJoint(Part part) =>
        part.Edges().Where(e => Every(e, p => Near(p.Z, 5) && Math.Abs(p.X) < 25 && Math.Abs(p.Y) < 15)).ToList();

    private static Canal ObliqueRound()
    {
        double s30 = 0.5, c30 = Math.Sqrt(3) / 2;
        return new(f =>
        {
            double s = (7 + 8 * Math.Cos(f) * s30) / c30;
            return (s * s30 + 8 * Math.Cos(f) * c30, 8 * Math.Sin(f), s * c30 - 8 * Math.Cos(f) * s30);
        }, 0, 2 * Math.PI, 2);
    }

    // A circle of radius 1.5 swept along two turns of a helix of radius 10 and pitch 8: a tube whose surface is the envelope
    // of balls of radius 1.5 along the helix
    private static Result<Swept<Part>> HelixTube(ModelSweepOptions? options = null)
    {
        var tangent = new Vector3D(0, 2 * Math.PI * 10, 8);
        var profile = Frame3D.At(new Point3D(10, 0, 0), zDirection: tangent) * new Sketch(new Circle(1.5));
        return Sweep(profile, new Helix(8, 16, 10), options);
    }

    private static Canal HelixSurface() =>
        new(t => (10 * Math.Cos(t), 10 * Math.Sin(t), 8 * t / (2 * Math.PI)), -0.2, 4 * Math.PI + 0.2, 1.5, 2880);

    private static readonly double HelixTubeVolume = Math.PI * 1.5 * 1.5 * 2 * Math.Sqrt(Math.Pow(2 * Math.PI * 10, 2) + 64);

    /// <summary>
    /// A canal surface: the envelope of balls of radius <c>R</c> about the spine <c>c(t)</c>, t in [T0, T1]. Near the
    /// surface a point's distance from it is | min over t of |p - c(t)| - R |, found by a scan and a golden-section search.
    /// </summary>
    private sealed record Canal(Func<double, (double X, double Y, double Z)> Spine, double T0, double T1, double R, int Scan = 720)
    {
        public double Distance(Point3D p)
        {
            double D2(double t)
            {
                var (cx, cy, cz) = Spine(t);
                return (p.X - cx) * (p.X - cx) + (p.Y - cy) * (p.Y - cy) + (p.Z - cz) * (p.Z - cz);
            }
            double h = (T1 - T0) / Scan, best = T0, least = double.MaxValue;
            for (int i = 0; i <= Scan; i++)
            {
                double t = T0 + i * h, d = D2(t);
                if (d < least)
                {
                    least = d;
                    best = t;
                }
            }
            double lo = Math.Max(T0, best - h), hi = Math.Min(T1, best + h);
            const double g = 0.6180339887498949;
            double c = hi - g * (hi - lo), e = lo + g * (hi - lo), fc = D2(c), fe = D2(e);
            for (int k = 0; k < 120 && hi - lo > 1e-14 * (1 + Math.Abs(best)); k++)
            {
                if (fc < fe)
                {
                    hi = e; e = c; fe = fc; c = hi - g * (hi - lo); fc = D2(c);
                }
                else
                {
                    lo = c; c = e; fc = fe; e = lo + g * (hi - lo); fe = D2(e);
                }
            }
            return Math.Abs(Math.Sqrt(Math.Min(Math.Min(fc, fe), least)) - R);
        }
    }

    // The faces fitted as B-splines that lie on the canal surface (the others are exact, or another surface)
    private static List<Face> On(Part part, Canal truth) =>
        part.Faces().Where(f => f.GeometryKind == GeometryKind.BSpline
            && Enumerable.Range(0, 5).All(i => Enumerable.Range(0, 5).All(j => truth.Distance(f.PositionAt(0.1 + 0.2 * i, 0.1 + 0.2 * j)) < 1e-3)))
            .ToList();

    // The largest distance of the face's points inside it from the true surface: a 41 × 41 grid, then two finer grids about
    // the worst point
    private static double Deviation(Face face, Canal truth)
    {
        (double D, double U, double V) Worst(double u0, double u1, double v0, double v1, int n)
        {
            (double D, double U, double V) worst = (0, 0.5, 0.5);
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    double u = Math.Clamp(u0 + (u1 - u0) * i / (n - 1), 0, 1), v = Math.Clamp(v0 + (v1 - v0) * j / (n - 1), 0, 1);
                    var p = face.PositionAt(u, v);
                    double d = truth.Distance(p);
                    if (d > worst.D && face.IsInside(p, 1e-5))
                        worst = (d, u, v);
                }
            }
            return worst;
        }
        const int N = 41;
        var (d, u, v) = Worst(0, 1, 0, 1, N);
        double step = 1.0 / (N - 1);
        for (int k = 0; k < 2; k++)
        {
            var finer = Worst(u - step, u + step, v - step, v + step, 11);
            if (finer.D > d)
                (d, u, v) = finer;
            step /= 5;
        }
        return d;
    }

    // The largest deviation of the fitted faces on the surface, asserting that each face states at least its own
    private static double Honest(Part part, Canal truth)
    {
        var faces = On(part, truth);
        Assert.NotEmpty(faces);
        double worst = 0;
        foreach (var face in faces)
        {
            double off = Deviation(face, truth);
            Assert.True(face.Tolerance >= off, $"A face {off:G3} from the true surface states {face.Tolerance:G3}");
            worst = Math.Max(worst, off);
        }
        return worst;
    }

    private static Part TeeFillet(double? tolerance)
    {
        var tee = Tee();
        var made = Fillet(tee, TeeJoint(tee), 2, tolerance is { } t ? new ModelFilletOptions { Tolerance = t } : null);
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value;
    }

    private static Part ObliqueFillet(double? tolerance)
    {
        var part = Oblique();
        var made = Fillet(part, ObliqueJoint(part), 2, tolerance is { } t ? new ModelFilletOptions { Tolerance = t } : null);
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value;
    }

    [Fact]
    public void A_tee_round_is_fitted_to_1e_5_by_default_and_as_asked_and_states_its_deviation()
    {
        // Measured on the branch: 1.0e-5 from the true round at OCCT's 1e-4, 1.5e-6 at the default 1e-5, 1.1e-6 at 1e-6
        double coarse = Honest(TeeFillet(1e-4), TeeRound());
        double byDefault = Honest(TeeFillet(null), TeeRound());
        double fine = Honest(TeeFillet(1e-6), TeeRound());
        Assert.InRange(coarse, 5e-6, 1e-4);
        Assert.InRange(byDefault, 0, 3e-6);
        Assert.True(byDefault < coarse / 3, $"{byDefault:G3} at the default, {coarse:G3} at 1e-4");
        Assert.True(fine <= byDefault, $"{fine:G3} at 1e-6, {byDefault:G3} at the default");
    }

    [Fact]
    public void An_oblique_round_is_fitted_as_asked_and_states_its_deviation()
    {
        // Measured on the branch: 3.8e-6 at 1e-4, 9.7e-7 at the default, 8.6e-9 at 1e-7
        double coarse = Honest(ObliqueFillet(1e-4), ObliqueRound());
        double byDefault = Honest(ObliqueFillet(null), ObliqueRound());
        double fine = Honest(ObliqueFillet(1e-7), ObliqueRound());
        Assert.InRange(byDefault, 0, 2e-6);
        Assert.True(byDefault < coarse / 2, $"{byDefault:G3} at the default, {coarse:G3} at 1e-4");
        Assert.InRange(fine, 0, 1e-7);
    }

    [Fact]
    public void The_fillet_shorthand_takes_the_options()
    {
        var tee = Tee();
        var options = new ModelFilletOptions { Tolerance = 1e-4 };
        Part shorthand = tee.Fillet(TeeJoint(tee), 2, options);
        Part operation = Fillet(tee, TeeJoint(tee), 2, options).Value;
        Assert.Equal(operation.Volume, shorthand.Volume, 9);
        Assert.InRange(Honest(shorthand, TeeRound()), 5e-6, 1e-4);
    }

    [Fact]
    public void A_round_fitted_tighter_than_it_can_be_is_refused_loudly()
    {
        // The tee's round stops improving at about 1e-6, where the sections it is fitted to are solved: at 1e-7 the walk
        // fails, said as the fillet's failure, not a round that claims 1e-7
        var tee = Tee();
        var made = Fillet(tee, TeeJoint(tee), 2, new ModelFilletOptions { Tolerance = 1e-7 });
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, made.Error!.Code);
    }

    [Fact]
    public void A_helix_tube_is_fitted_to_1e_5_by_default_and_as_asked_and_states_its_deviation()
    {
        // Measured on the branch: 2.2e-5 from the true tube at 1e-4, where its faces stated 1e-7 before decision 93202;
        // 9.1e-7 at the default, 1.05e-9 at 1e-8
        var coarse = HelixTube(new ModelSweepOptions { Tolerance = 1e-4 });
        var byDefault = HelixTube();
        var fine = HelixTube(new ModelSweepOptions { Tolerance = 1e-8 });
        Assert.True(coarse.IsSuccess && byDefault.IsSuccess && fine.IsSuccess);
        double c = Honest(coarse.Value.Shape, HelixSurface()), d = Honest(byDefault.Value.Shape, HelixSurface()),
            f = Honest(fine.Value.Shape, HelixSurface());
        Assert.InRange(c, 5e-6, 1e-4);
        Assert.InRange(d, 0, 3e-6);
        Assert.InRange(f, 0, 1e-8);
        // Its volume as close as its surface: 3.1e-7 of itself at 1e-4, 1.8e-9 at the default
        double V(Result<Swept<Part>> s) => Math.Abs(s.Value.Shape.Volume - HelixTubeVolume) / HelixTubeVolume;
        Assert.InRange(V(byDefault), 0, 2e-8);
        Assert.True(V(byDefault) < V(coarse));
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(0.0)]
    [InlineData(-1e-5)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    public void A_tolerance_that_is_not_finite_and_positive_is_refused(double tolerance)
    {
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelFilletOptions { Tolerance = tolerance });
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelSweepOptions { Tolerance = tolerance });
    }

    [Fact]
    public void The_tolerances_default_to_null()
    {
        Assert.Null(ModelFilletOptions.Default.Tolerance);
        Assert.Null(ModelSweepOptions.Default.Tolerance);
        Assert.Null(new ModelFilletOptions { Tolerance = null }.Tolerance);
    }
}
