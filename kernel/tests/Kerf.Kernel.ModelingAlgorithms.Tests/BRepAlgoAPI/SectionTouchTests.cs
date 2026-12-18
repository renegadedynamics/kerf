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

    // Booleans of a ball r = 1 and a cylinder r = 0.5 whose axis is d off: right (the closed form's volume) or refused,
    // never a wrong success; and a ball resting on a cylinder: nothing in common, the cut and fuse whole
    [Theory]
    [InlineData(0.499)]
    [InlineData(0.4999)]
    [InlineData(0.49999)]
    [InlineData(0.50001)]
    [InlineData(0.5001)]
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
        Assert.Equal(volume, built.Shape.IntegrateVolume().Value, 1e-4 * Math.Max(1, volume));
    }

    // The volume of the ball r = 1 inside the cylinder r = 0.5 whose axis is d off its centre: over the disc, in polar
    // coordinates about the disc's centre, of 2 sqrt(1 - x^2 - y^2) where it's real (midpoint rule; 1e-6 near enough)
    private static double Common(double d)
    {
        const int n = 1500;
        double sum = 0;
        for (int i = 0; i < n; i++)
        {
            double r = 0.5 * (i + 0.5) / n;
            for (int j = 0; j < n; j++)
            {
                double t = 2 * Math.PI * (j + 0.5) / n, x = d + r * Math.Cos(t), y = r * Math.Sin(t), q = 1 - x * x - y * y;
                if (q > 0)
                {
                    sum += 2 * Math.Sqrt(q) * r;
                }
            }
        }
        return sum * (0.5 / n) * (2 * Math.PI / n);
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
