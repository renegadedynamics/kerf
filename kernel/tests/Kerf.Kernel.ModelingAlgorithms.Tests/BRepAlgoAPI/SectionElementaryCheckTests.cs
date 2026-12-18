// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Sections of elementary faces the review of lane TTR found silently wrong, each right (by its closed form) or loud, on both
/// of <c>SectionCurves</c>'s routes; the elementary completeness check that makes them loud (decision 93303); and Booleans on
/// the same pairs, right or loud.
/// </summary>
public class SectionElementaryCheckTests
{
    private static readonly Vector3D Z = new(0, 0, 1), X = new(1, 0, 0), Y = new(0, 1, 0);

    private static CoordinateSystem Frame(Point3D origin, Vector3D z, Vector3D x) =>
        new(origin, new Direction3D(z.X, z.Y, z.Z), new Direction3D(x.X, x.Y, x.Z));

    private static Face Patch(Surface surface, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static Face Sphere(Point3D centre, double radius, Vector3D z, Vector3D x) =>
        Patch(new SphericalSurface(Frame(centre, z, x), radius), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);

    private static Face Cylinder(Point3D origin, Vector3D z, double radius) =>
        Patch(new CylindricalSurface(Frame(origin, z, Perpendicular(z)), radius), 0, 2 * Math.PI, -2, 2);

    private static Vector3D Perpendicular(Vector3D z) => z.Cross(Math.Abs(z.X) < 0.9 ? X : Y);

    private static IEnumerable<(string Route, Result<SectionCurves> Made)> BothRoutes(Face a, Face b)
    {
        yield return ("api", BooleanOperations.SectionCurves(a, b));
        yield return ("section", SectionCurvesRoute.ViaSection(a, b, BooleanOptions.Default, default));
    }

    // The review's repro: a cone with axis z through (0.5, 0, -1) whose surface passes 1e-4 from a ball's pole (0, 0, 1). It
    // gave a success with no curves and two points on both routes (the cone's p-curve on the sphere can't follow u turning
    // there, as decision 93302 found for a cylinder)
    [Fact]
    public void Sphere_and_cone_passing_near_the_pole_meet_in_curves_or_refuse()
    {
        (Face sphere, Face cone, _) = SphereAndCone(1e-4);
        foreach (var (route, made) in BothRoutes(sphere, cone))
        {
            Assert.False(made.IsSuccess && made.Value.Curves.IsEmpty, $"{route}: a success with no curves");
        }
    }

    // The same, from 1e-3 to -1e-4 off the pole, against the length found in closed form (for each u on the cone, the ball
    // is a quadratic in v). Before: right only at 1e-2 off; 2e-3 to 46% long, or no curves, elsewhere. Now right but at
    // 1e-5 and -1e-5 off, which are refused (the pole's 3D approximation leaves a piece out; decision 93303 finds it)
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(0)]
    [InlineData(-1e-5)]
    [InlineData(-1e-4)]
    [InlineData(-1e-3)]
    public void Sphere_and_cone_near_the_pole_meet_in_curves_of_the_closed_forms_length_or_refuse(double off)
    {
        (Face sphere, Face cone, double truth) = SphereAndCone(off);
        foreach (var (route, made) in BothRoutes(sphere, cone))
        {
            if (!made.IsSuccess)
            {
                Assert.NotNull(made.Error);
                Assert.True(Math.Abs(off) == 1e-5, $"{route}: refused at {off}: {made.Error.Message}");
                continue;
            }
            Assert.Equal(truth, made.Value.Curves.Sum(Length), 1e-5 * truth);
        }
    }

    private static (Face Sphere, Face Cone, double Truth) SphereAndCone(double off)
    {
        double a = Math.Atan((0.5 - off) / 4), sa = Math.Sin(a), ca = Math.Cos(a), r0 = 2 * Math.Tan(a);
        Face cone = Patch(new ConicalSurface(Frame(new Point3D(0.5, 0, -1), Z, X), Angle.FromRadians(a), r0), 0, 2 * Math.PI, -1.5, 3);
        Face sphere = Sphere(Point3D.Origin, 1, Z, Y);
        // |P(u, v)|^2 = 1 with P = (0.5 + (r0 + v sa) cos u, (r0 + v sa) sin u, -1 + v ca): v^2 + B v + C = 0
        double truth = 0;
        var previous = new Point3D?[2];
        const int n = 2000000;
        for (int i = 0; i <= n; i++)
        {
            double u = 2 * Math.PI * i / n, cu = Math.Cos(u), su = Math.Sin(u);
            double b = sa * cu + 2 * r0 * sa - 2 * ca, c = 0.25 + r0 * cu + r0 * r0, disc = b * b - 4 * c;
            for (int k = 0; k < 2; k++)
            {
                Point3D? p = null;
                if (disc >= 0)
                {
                    double v = (-b + (k == 0 ? 1 : -1) * Math.Sqrt(disc)) / 2;
                    if (v >= -1.5 && v <= 3)
                    {
                        p = new Point3D(0.5 + (r0 + v * sa) * cu, (r0 + v * sa) * su, -1 + v * ca);
                    }
                }
                if (p is Point3D q && previous[k] is Point3D r)
                {
                    truth += q.DistanceTo(r);
                }
                previous[k] = p;
            }
        }
        return (sphere, cone, truth);
    }

    // The review's repro: a ball r = 0.5 sunk g into a cylinder r = 1 meets it in a loop a hair wide. Before, from 1e-11
    // to 1e-7 the loop came back up to 35% long or short, a success (near tangent, any curve between the faces is within
    // tolerance of both); now refused as off the intersection. 1e-12 deep gives one point (the loop within tolerance of
    // it), 1e-6 the right loop
    [Theory]
    [InlineData(-1e-12)]
    [InlineData(-1e-10)]
    [InlineData(-1e-8)]
    [InlineData(-1e-7)]
    [InlineData(-1e-6)]
    public void A_sphere_sunk_a_hair_into_a_cylinder_meets_it_in_its_loop(double g)
    {
        double c = 1.5 + g;
        Face cyl = Patch(new CylindricalSurface(Frame(Point3D.Origin, Z, X), 1), 0, 2 * Math.PI, -2, 2);
        Face sph = Sphere(new Point3D(c, 0, 0.1), 0.5, Z, X);
        double th0 = Math.Acos((0.75 + c * c) / (2 * c)), truth = 0;
        for (int s = -1; s <= 1; s += 2)
        {
            Point3D? prev = null;
            for (int i = 0; i <= 200000; i++)
            {
                double t = -th0 + 2 * th0 * (1 - Math.Cos(Math.PI * i / 200000)) / 2, q = 2 * c * Math.Cos(t) - 0.75 - c * c;
                var p = new Point3D(Math.Cos(t), Math.Sin(t), 0.1 + s * Math.Sqrt(Math.Max(0, q)));
                if (prev is Point3D r)
                {
                    truth += p.DistanceTo(r);
                }
                prev = p;
            }
        }
        foreach (var (route, made) in BothRoutes(cyl, sph))
        {
            if (g == -1e-6)
            {
                Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            }
            if (!made.IsSuccess)
            {
                Assert.Equal(BooleanDiagnostics.SectionCurveOff, made.Error!.Code);
                continue;
            }
            if (made.Value.Curves.IsEmpty)
            {
                // A loop within the tolerance of its point
                Assert.True(truth < 1e-5, $"{route}: no curve for a loop {truth} long");
                Assert.Single(made.Value.Touches);
                continue;
            }
            Assert.Equal(truth, made.Value.Curves.Sum(Length), 1e-3 * truth);
        }
    }

    // Two cylinders whose axes are skew (r = 1 along z, r = 0.5 along (0, 1, 1) through (d, 0, 0)), crossing, near
    // touching and touching: the touch is one point; nothing the check refuses
    [Theory]
    [InlineData(0.3)]
    [InlineData(1.4)]
    [InlineData(1.499999)]
    [InlineData(1.5)]
    public void Skew_cylinders_meet_in_curves_on_both_or_touch_at_a_point(double d)
    {
        Face a = Cylinder(Point3D.Origin, Z, 1), b = Cylinder(new Point3D(d, 0, 0), new Vector3D(0, 1, 1), 0.5);
        foreach (var (route, made) in BothRoutes(a, b))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            if (d == 1.5)
            {
                Assert.Empty(made.Value.Curves);
                Assert.True(Assert.Single(made.Value.Touches).Point.DistanceTo(new Point3D(1, 0, 0)) < 1e-6);
                continue;
            }
            Assert.NotEmpty(made.Value.Curves);
            foreach (SectionCurve c in made.Value.Curves)
            {
                for (int k = 0; k <= 200; k++)
                {
                    Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 200);
                    double onA = Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 1);
                    Vector3D w = new(new Point3D(d, 0, 0), p), axis = new Vector3D(0, 1, 1) / Math.Sqrt(2);
                    double onB = Math.Abs((w - axis * w.Dot(axis)).Magnitude - 0.5);
                    Assert.True(Math.Max(onA, onB) <= c.Tolerance, $"{route}: {Math.Max(onA, onB)} off");
                }
            }
        }
    }

    // The check on sections made up: a sphere and a cylinder that meet in Viviani-like curves, given no curves (missed),
    // or only a point where they cross (missed), are refused
    [Fact]
    public void The_check_refuses_a_section_without_its_curves()
    {
        Face sphere = Sphere(Point3D.Origin, 1, Z, Y);
        Face cylinder = Cylinder(new Point3D(0.3, 0, 0), Z, 0.5);
        Assert.Equal(BooleanDiagnostics.SectionContactMissed, SectionCurvesRoute.CheckElementary(sphere, cylinder, [], [])?.Code);
        // A point where they cross: on the cylinder (x = 0.8, y = 0) and the sphere (z = 0.6)
        var crossing = new SectionTouch(new Point3D(0.8, 0, 0.6), default, default);
        Diagnostic? found = SectionCurvesRoute.CheckElementary(sphere, cylinder, [], [crossing]);
        Assert.Equal(BooleanDiagnostics.SectionContactMissed, found?.Code);
        Assert.Contains("cross", found!.Message);
        Assert.Null(SectionCurvesRoute.CheckElementary(sphere, cylinder, BooleanOperations.SectionCurves(sphere, cylinder).Value.Curves, []));
    }

    // Review round 2: a cone face that runs past its apex (axis z, semi-angle pi/4, radius 1 at z = 0, apex at z = -1). The
    // check's cone equation was zero on one nappe only, and the apex read as a crossing; all of these were refused (base
    // gave the right answer). Each is now the closed form's section, on both routes: a plane x = 0.5 meets the cone in
    // hyperbolas y^2 + 1/4 = (1 + z)^2, a cylinder r 0.5 about (0.3, 0) in curves at 1 + z = +-rho(theta)
    private static readonly ConicalSurface Cone45 = new(Frame(Point3D.Origin, Z, X), Angle.FromRadians(Math.PI / 4), 1);

    // z on the double cone face (v -4..3) and on its lower nappe (v -4..-2)
    private static readonly double ZLow = -4 * Math.Sqrt(0.5), ZHigh = 3 * Math.Sqrt(0.5), ZLowerTop = -2 * Math.Sqrt(0.5);

    [Fact]
    public void A_cone_face_past_its_apex_is_not_refused()
    {
        Face both = Patch(Cone45, 0, 2 * Math.PI, -4, 3), lower = Patch(Cone45, 0, 2 * Math.PI, -4, -2);
        Face plane = Patch(new PlaneSurface(Frame(new Point3D(0.5, 0, 0), X, Y)), -6, 6, -6, 6);
        Face apexPlane = Patch(new PlaneSurface(Frame(new Point3D(0, 0, -1), Z, X)), -3, 3, -3, 3);
        foreach (var (a, b) in new[] { (both, plane), (lower, plane), (both, apexPlane) })
        {
            foreach (var (route, made) in BothRoutes(a, b))
            {
                Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            }
        }
        // The hyperbolas' branches, z = -1 +- sqrt(y^2 + 1/4), within the cone face's z
        Point3D Branch(double t, int s) => new(0.5, t, -1 + s * Math.Sqrt(t * t + 0.25));
        double yUpper = Math.Sqrt((1 + ZHigh) * (1 + ZHigh) - 0.25), yLower = Math.Sqrt((1 + ZLow) * (1 + ZLow) - 0.25);
        double upper = Truth(t => Branch(t, 1), -yUpper, yUpper, _ => true), lowerBranch = Truth(t => Branch(t, -1), -yLower, yLower, _ => true);
        OnConeAndOfLength(both, plane, p => Math.Abs(p.X - 0.5), upper + lowerBranch);
        OnConeAndOfLength(lower, plane, p => Math.Abs(p.X - 0.5), lowerBranch);
        // The plane z = -1 touches the cone at its apex only
        foreach (var (route, made) in BothRoutes(both, apexPlane))
        {
            Assert.Empty(made.Value.Curves);
            Assert.All(made.Value.Touches, t => Assert.True(t.Point.DistanceTo(new Point3D(0, 0, -1)) < 1e-6, route));
        }
    }

    [Fact]
    public void A_cone_face_past_its_apex_meets_a_cylinder_and_a_plane_through_the_apex()
    {
        Face both = Patch(Cone45, 0, 2 * Math.PI, -4, 3), lower = Patch(Cone45, 0, 2 * Math.PI, -4, -2);
        Face cylinder = Patch(new CylindricalSurface(Frame(new Point3D(0.3, 0, 0), Z, X), 0.5), 0, 2 * Math.PI, -3.5, 2);
        Func<Point3D, double> offCylinder = p => Math.Abs(Math.Sqrt((p.X - 0.3) * (p.X - 0.3) + p.Y * p.Y) - 0.5);
        Point3D Curve(double t, int s)
        {
            double x = 0.3 + 0.5 * Math.Cos(t), y = 0.5 * Math.Sin(t);
            return new Point3D(x, y, -1 + s * Math.Sqrt(x * x + y * y));
        }
        double upper = Truth(t => Curve(t, 1), 0, 2 * Math.PI, _ => true), lowerCurve = Truth(t => Curve(t, -1), 0, 2 * Math.PI, _ => true);
        OnConeAndOfLength(both, cylinder, offCylinder, upper + lowerCurve);
        OnConeAndOfLength(lower, cylinder, offCylinder, Truth(t => Curve(t, -1), 0, 2 * Math.PI, p => p.Z <= ZLowerTop));
        // A plane through the apex, normal (1, 0, 1), tangent to the cone along its generator x = -(1 + z), y = 0: a line
        // on both nappes, on both surfaces
        Face tangent = Patch(new PlaneSurface(Frame(new Point3D(0, 0, -1), new Vector3D(1, 0, 1), Y)), -6, 6, -6, 6);
        foreach (var (route, made) in BothRoutes(both, tangent))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            foreach (SectionCurve c in made.Value.Curves)
            {
                for (int k = 0; k <= 100; k++)
                {
                    Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 100);
                    Assert.True(Math.Abs(p.X + p.Z + 1) / Math.Sqrt(2) < 1e-6 && OffCone(p) < 1e-6, $"{route}: {p} off the section");
                }
            }
        }
    }

    // How far p is from the cone (both nappes), in the meridian half-plane
    private static double OffCone(Point3D p) => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - Math.Abs(1 + p.Z)) * Math.Sqrt(0.5);

    private static void OnConeAndOfLength(Face cone, Face other, Func<Point3D, double> offOther, double truth)
    {
        foreach (var (route, made) in BothRoutes(cone, other))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            foreach (SectionCurve c in made.Value.Curves)
            {
                for (int k = 0; k <= 100; k++)
                {
                    Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 100);
                    Assert.True(OffCone(p) < 1e-6 && offOther(p) < 1e-6, $"{route}: {p} off the section");
                }
            }
            Assert.Equal(truth, made.Value.Curves.Sum(Length), 1e-5 * truth);
        }
    }

    // The length of the curve f from t0 to t1, over the chords both of whose ends keep (a chord or two short where it
    // stops, 1e-6 at most here)
    private static double Truth(Func<double, Point3D> f, double t0, double t1, Func<Point3D, bool> keep)
    {
        const int n = 2000000;
        double length = 0;
        Point3D previous = f(t0);
        for (int i = 1; i <= n; i++)
        {
            Point3D p = f(t0 + (t1 - t0) * i / n);
            if (keep(p) && keep(previous))
            {
                length += p.DistanceTo(previous);
            }
            previous = p;
        }
        return length;
    }

    // Booleans of a ball r = 1 and a cone solid whose surface passes near its pole (the axis z through (0.5, 0, 0), radius
    // (2 + (z + 1)) tan a): right, against the volume integrated in closed form (the area common to two discs at each
    // height), or refused. Before, only 0 off was right; the rest were refused
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(-1e-5)]
    [InlineData(-1e-4)]
    public void Booleans_of_a_ball_and_a_cone_near_its_pole_are_right_or_refused(double off)
    {
        double a = Math.Atan((0.5 - off) / 4), ta = Math.Tan(a);
        Shape ball = Primitives.Sphere(1).Value.Shape.AsShape();
        Shape cone = Primitives.Cone(0.5 * ta, 5 * ta, 4.5, new Frame3D(new Point3D(0.5, 0, -2.5), Direction3D.UnitZ)).Value.Shape.AsShape();
        double common = 0;
        const int n = 400000;
        for (int i = 0; i < n; i++)
        {
            double t = Math.PI * (i + 0.5) / n, z = -Math.Cos(t);
            common += Lens(Math.Sqrt(Math.Max(0, 1 - z * z)), (2 + (z + 1)) * ta, 0.5) * Math.PI / n * Math.Sin(t);
        }
        double ballVolume = 4.0 / 3 * Math.PI, coneVolume = Math.PI * 4.5 / 3 * ta * ta * (0.25 + 2.5 + 25);
        RightOrLoud(BooleanOperations.Intersect([ball], [cone]), common);
        RightOrLoud(BooleanOperations.Cut([ball], [cone]), ballVolume - common);
        RightOrLoud(BooleanOperations.Fuse([ball], [cone]), ballVolume + coneVolume - common);
    }

    // The area common to two discs, radii r1 and r2, centres d apart
    private static double Lens(double r1, double r2, double d)
    {
        if (r1 <= 0 || r2 <= 0 || d >= r1 + r2)
        {
            return 0;
        }
        if (d <= Math.Abs(r1 - r2))
        {
            return Math.PI * Math.Min(r1, r2) * Math.Min(r1, r2);
        }
        double a1 = Math.Acos(Math.Clamp((d * d + r1 * r1 - r2 * r2) / (2 * d * r1), -1, 1));
        double a2 = Math.Acos(Math.Clamp((d * d + r2 * r2 - r1 * r1) / (2 * d * r2), -1, 1));
        return r1 * r1 * (a1 - Math.Sin(2 * a1) / 2) + r2 * r2 * (a2 - Math.Sin(2 * a2) / 2);
    }

    private static void RightOrLoud(Result<ShapeWithHistory<Shape>> made, double volume)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            Assert.NotNull(made.Error);
            return;
        }
        Assert.Equal(volume, built.Shape.IntegrateVolume().Value, 1e-7 * Math.Max(1, volume));
    }

    private static double Length(SectionCurve c)
    {
        double l = 0;
        Point3D previous = c.Curve.Evaluate(c.Range.Minimum);
        for (int k = 1; k <= 4000; k++)
        {
            Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 4000);
            l += p.DistanceTo(previous);
            previous = p;
        }
        return l;
    }
}
