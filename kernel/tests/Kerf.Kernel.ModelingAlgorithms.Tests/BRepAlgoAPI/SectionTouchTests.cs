// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Elementary faces that only touch (decision 93301) and Booleans on the pairs whose sections were silently wrong
/// (decisions 93301, 93302): each judged by its closed form, on both of <c>SectionCurves</c>'s routes; a Boolean must be
/// right or loud.
/// </summary>
public class SectionTouchTests
{
    private static CoordinateSystem Frame(Point3D origin, Vector3D z, Vector3D x) =>
        new(origin, new Direction3D(z.X, z.Y, z.Z), new Direction3D(x.X, x.Y, x.Z));

    private static Face Patch(Surface surface, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static Face Sphere(Point3D centre, double radius, Vector3D z, Vector3D x) =>
        Patch(new SphericalSurface(Frame(centre, z, x), radius), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);

    private static IEnumerable<(string Route, Result<SectionCurves> Made)> BothRoutes(Face a, Face b)
    {
        yield return ("api", BooleanOperations.SectionCurves(a, b));
        yield return ("section", SectionCurvesRoute.ViaSection(a, b, BooleanOptions.Default, default));
    }

    // A sphere r = 0.5 resting on the outside of a cylinder r = 1 (axis z) at one point: the point is the section. Before
    // decision 93301 none of these five placements gave it (IntQuadQuad dropped the discriminant's double root, or
    // rounding made it a loop a hair wide that the section dropped)
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_sphere_resting_on_a_cylinder_touches_it_at_one_point(int placement)
    {
        var random = new Random(11);
        double angle = 0, z = 0;
        for (int k = 0; k <= placement; k++)
        {
            angle = random.NextDouble() * 2 * Math.PI;
            z = random.NextDouble() - 0.5;
        }
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -2, 2);
        Face sphere = Sphere(new Point3D(1.5 * Math.Cos(angle), 1.5 * Math.Sin(angle), z), 0.5, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0));
        var touch = new Point3D(Math.Cos(angle), Math.Sin(angle), z);

        foreach ((string route, Result<SectionCurves> made) in BothRoutes(cylinder, sphere))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            Assert.Empty(made.Value.Curves);
            SectionTouch point = Assert.Single(made.Value.Touches);
            Assert.True(point.Point.DistanceTo(touch) < 1e-6, $"{route}: {point.Point} isn't {touch}");
        }
    }

    // Two spheres (r = 1 and 0.5) touching externally, their frames turned every way: the one point where they touch
    [Theory]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(9)]
    [InlineData(10)]
    public void Spheres_touching_outside_each_other_touch_at_one_point_however_turned(int seed)
    {
        var random = new Random(seed);
        for (int k = 0; k < 6; k++)
        {
            var direction = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            direction /= direction.Magnitude;
            var z = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            Vector3D x = z.Cross(new Vector3D(0.3, 0.1, 0.9));
            Face a = Sphere(Point3D.Origin, 1, z, x);
            Face b = Sphere(Point3D.Origin + direction * 1.5, 0.5, x, z);
            Point3D touch = Point3D.Origin + direction;

            foreach ((string route, Result<SectionCurves> made) in BothRoutes(a, b))
            {
                Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
                Assert.Empty(made.Value.Curves);
                SectionTouch point = Assert.Single(made.Value.Touches);
                Assert.True(point.Point.DistanceTo(touch) < 1e-6, $"{route}: {point.Point} isn't {touch}");
            }
        }
    }

    // A sphere r = 1 inside a cylinder r = 1 on its axis touches it along its equator: one circle 2 pi long
    [Fact]
    public void A_sphere_in_a_cylinder_touches_it_along_a_circle()
    {
        Face sphere = Sphere(new Point3D(0, 0, 0.3), 1, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0));
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -2, 2);

        foreach ((string route, Result<SectionCurves> made) in BothRoutes(sphere, cylinder))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            Assert.Equal(2 * Math.PI, made.Value.Curves.Sum(Length), 1e-5);
            Assert.All(made.Value.Curves, c => Assert.Equal(0.3, c.Curve.Evaluate(c.Range.Minimum).Z, 6));
        }
    }

    // A cylinder r = 1 lying on a plane touches it along the line under its axis, 4 long
    [Fact]
    public void A_cylinder_lying_on_a_plane_touches_it_along_a_line()
    {
        Face plane = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -3, 3, -3, 3);
        Face cylinder = Patch(new CylindricalSurface(Frame(new Point3D(0.2, 0, 1), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -2, 2);

        foreach ((string route, Result<SectionCurves> made) in BothRoutes(plane, cylinder))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            Assert.Equal(4, made.Value.Curves.Sum(Length), 1e-6);
            Assert.All(made.Value.Curves, c =>
            {
                Point3D p = c.Curve.Evaluate(c.Range.Minimum);
                Assert.True(Math.Abs(p.X - 0.2) < 1e-7 && Math.Abs(p.Z) < 1e-7, $"{p} isn't under the axis");
            });
        }
    }

    // Curves that keep away from the sphere's polar axis keep their p-curves and the asked 1e-7 (decision 93302 measures
    // the reach on the curve itself, in the smaller radius, and puts the 1e-5 back after the line it's for). Before, the
    // reach was the cylinder axis's distance from the pole against the radius, in sphere radii, and the 1e-5 stayed for
    // the pair's later lines: a horizontal cylinder r = 0.5 at height 0.475 or 0.49 in a sphere r = 1 (the curve 0.2 from
    // the pole) and a cylinder r = 1 at 3.5 off the axis of a sphere r = 100 came out at 1.7e-5 to 1.9e-5 and 9.9e-6
    // A cylinder r = 1 whose axis is 1.001 off a sphere r = 100's passes 1e-3 from its polar axis: within the reach, its
    // curve is approximated in 3D only and states a looser (honest) tolerance. Before decision 93302 it was one curve
    // of half the length, a success
    [Theory]
    [InlineData(1, 0.5, 0.475, 1e-6)]
    [InlineData(1, 0.5, 0.49, 1e-6)]
    [InlineData(100, 1, 3.5, 1e-6)]
    [InlineData(100, 1, 1.001, 1e-2)]
    public void Curves_that_keep_away_from_a_spheres_pole_keep_their_precision(double radius, double cylinderRadius, double offset, double most)
    {
        bool big = radius > 1;
        Face sphere = Sphere(Point3D.Origin, radius, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0));
        Face cylinder = big
            ? Patch(new CylindricalSurface(Frame(new Point3D(offset, 0, 0), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), cylinderRadius), 0, 2 * Math.PI, 90, 101)
            : Patch(new CylindricalSurface(Frame(new Point3D(0, 0, offset), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0)), cylinderRadius), 0, 2 * Math.PI, -2, 2);
        // the cylinder's angle t gives the point on it; the sphere gives the remaining coordinate (both signs for the
        // horizontal cylinder, the upper one only for the big sphere's face)
        double truth = 0;
        foreach (int sign in big ? new[] { 1 } : new[] { -1, 1 })
        {
            Point3D? previous = null;
            for (int i = 0; i <= 200000; i++)
            {
                double t = 2 * Math.PI * i / 200000, a = cylinderRadius * Math.Cos(t), b = cylinderRadius * Math.Sin(t);
                Point3D p = big
                    ? new Point3D(offset + a, b, Math.Sqrt(radius * radius - (offset + a) * (offset + a) - b * b))
                    : new Point3D(sign * Math.Sqrt(radius * radius - b * b - (offset + a) * (offset + a)), b, offset + a);
                if (previous is Point3D q)
                {
                    truth += p.DistanceTo(q);
                }
                previous = p;
            }
        }
        double Off(Point3D p) => Math.Max(Math.Abs(p.DistanceTo(Point3D.Origin) - radius), big
            ? Math.Abs(Math.Sqrt((p.X - offset) * (p.X - offset) + p.Y * p.Y) - cylinderRadius)
            : Math.Abs(Math.Sqrt(p.Y * p.Y + (p.Z - offset) * (p.Z - offset)) - cylinderRadius));

        foreach ((string route, Result<SectionCurves> made) in BothRoutes(sphere, cylinder))
        {
            Assert.True(made.IsSuccess, $"{route}: {made.Error?.Message}");
            Assert.Equal(truth, made.Value.Curves.Sum(Length), 1e-6 * truth);
            foreach (SectionCurve c in made.Value.Curves)
            {
                Assert.True(c.Tolerance <= most, $"{route}: tolerance {c.Tolerance}");
                for (int k = 0; k <= 500; k++)
                {
                    double off = Off(c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 500));
                    Assert.True(off <= c.Tolerance, $"{route}: {off} off, more than the tolerance {c.Tolerance}");
                }
            }
        }
    }

    // Booleans of a ball r = 1 and a cylinder r = 0.5 whose axis is d off: right (the closed form's volume, to 1e-7; the
    // branch gives 1e-8) or refused, never a wrong success; and a ball resting on a cylinder: nothing in common, the cut
    // and fuse whole. Before decision 93302, 0.5005 gave a cut of 5e-7 (true 2.98395) and a fuse of 3.14159 (true
    // 6.12555) as successes; 0.499, 0.4995, 0.5001 and 0.501 were refused and are right now
    [Theory]
    [InlineData(0.49)]
    [InlineData(0.499)]
    [InlineData(0.4995)]
    [InlineData(0.4999)]
    [InlineData(0.49999)]
    [InlineData(0.50001)]
    [InlineData(0.5001)]
    [InlineData(0.5005)]
    [InlineData(0.501)]
    public void Booleans_of_a_ball_and_a_cylinder_near_viviani_are_right_or_refused(double d)
    {
        Shape ball = Primitives.Sphere(1).Value.Shape.AsShape();
        Shape cylinder = Primitives.Cylinder(0.5, 4, new Frame3D(new Point3D(d, 0, -2), Direction3D.UnitZ)).Value.Shape.AsShape();
        double common = Common(d), ballVolume = 4.0 / 3 * Math.PI, cylinderVolume = Math.PI * 0.25 * 4;

        RightOrLoud(BooleanOperations.Intersect([ball], [cylinder]), common);
        RightOrLoud(BooleanOperations.Cut([ball], [cylinder]), ballVolume - common);
        RightOrLoud(BooleanOperations.Fuse([ball], [cylinder]), ballVolume + cylinderVolume - common);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(2)]
    [InlineData(4)]
    public void Booleans_of_a_ball_resting_on_a_cylinder_are_right_or_refused(int placement)
    {
        var random = new Random(11);
        double angle = 0, z = 0;
        for (int k = 0; k <= placement; k++)
        {
            angle = random.NextDouble() * 2 * Math.PI;
            z = random.NextDouble() - 0.5;
        }
        Shape cylinder = Primitives.Cylinder(1, 4, new Frame3D(new Point3D(0, 0, -2), Direction3D.UnitZ)).Value.Shape.AsShape();
        Shape ball = Primitives.Sphere(0.5, new Frame3D(new Point3D(1.5 * Math.Cos(angle), 1.5 * Math.Sin(angle), z), Direction3D.UnitZ)).Value.Shape.AsShape();

        RightOrLoud(BooleanOperations.Intersect([cylinder], [ball]), 0);
        RightOrLoud(BooleanOperations.Cut([cylinder], [ball]), 4 * Math.PI);
        RightOrLoud(BooleanOperations.Fuse([cylinder], [ball]), 4 * Math.PI + 4.0 / 3 * Math.PI * 0.125);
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

    // The volume of the ball r = 1 inside the cylinder r = 0.5 whose axis is d off its centre. In polar coordinates
    // about the ball's centre, the circle of radius rho lies inside the cylinder over the angle
    // 2 acos((rho^2 + d^2 - 1/4) / (2 rho d)), and the ball is 2 sqrt(1 - rho^2) tall there; with rho = sin(theta),
    // V = integral over [0, pi/2] of 4 sin(theta) cos^2(theta) acos(...) d theta. The integrand kinks where the circle
    // meets the cylinder first and last (rho = |d - 1/2| and d + 1/2); the trapezium rule between those, on points
    // crowded to their ends, is good to about 2e-10 (at d = 1e-9 it gives the coaxial ball's 4/3 pi (1 - 0.75^1.5) to 4e-11)
    private static double Common(double d)
    {
        static double Integrand(double theta, double d)
        {
            double rho = Math.Sin(theta);
            if (rho <= 0)
            {
                return 0;
            }
            double c = (rho * rho + d * d - 0.25) / (2 * rho * d);
            double span = c >= 1 ? 0 : c <= -1 ? Math.PI : Math.Acos(c);
            return 4 * rho * Math.Cos(theta) * Math.Cos(theta) * span;
        }
        var cuts = new List<double> { 0, Math.PI / 2 };
        foreach (double rho in new[] { Math.Abs(d - 0.5), d + 0.5 })
        {
            if (rho > 0 && rho < 1)
            {
                cuts.Add(Math.Asin(rho));
            }
        }
        cuts.Sort();
        double sum = 0;
        for (int k = 0; k + 1 < cuts.Count; k++)
        {
            const int n = 100000;
            double a = cuts[k], b = cuts[k + 1], previousT = a, previousF = Integrand(a, d);
            for (int i = 1; i <= n; i++)
            {
                double t = a + (b - a) * (1 - Math.Cos(Math.PI * i / n)) / 2, f = Integrand(t, d);
                sum += 0.5 * (f + previousF) * (t - previousT);
                previousT = t;
                previousF = f;
            }
        }
        return sum;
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
