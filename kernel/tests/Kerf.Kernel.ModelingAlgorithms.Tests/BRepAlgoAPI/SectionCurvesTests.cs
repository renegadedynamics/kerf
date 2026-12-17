// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// <c>BooleanOperations.SectionCurves</c> (decision 92501): two faces' curves and points, with their curves on both faces.
/// Analytic pairs are judged against their closed forms, independently of the intersector: every point of every curve on
/// both surfaces' equations, each curve's curves on the faces landing on it, and the closed form's points all reached.
/// </summary>
public class SectionCurvesTests
{
    private const double Tight = 1e-7;

    private static Face Patch(Surface surface, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static CoordinateSystem Frame(Point3D origin, Vector3D z, Vector3D x) =>
        new(origin, new Direction3D(z.X, z.Y, z.Z), new Direction3D(x.X, x.Y, x.Z));

    private static Face PlaneFace(Point3D origin, Vector3D normal, Vector3D x, double half = 10) =>
        Patch(new PlaneSurface(Frame(origin, normal, x)), -half, half, -half, half);

    // Every curve on both surfaces (the implicit equations given, each a distance) and on its curves on the faces, and every
    // point of the closed form within reach of the curves
    private static void AssertSection(SectionCurves found, Face first, Face second, Func<Point3D, double>[] onBoth,
                                      IEnumerable<Point3D> truth)
    {
        Surface a = first.TryGetSurface(out Surface? s1) ? s1! : throw new InvalidOperationException();
        Surface b = second.TryGetSurface(out Surface? s2) ? s2! : throw new InvalidOperationException();
        foreach (SectionCurve curve in found.Curves)
        {
            const int n = 2000;
            double tolerance = Math.Max(Tight, curve.Tolerance);
            for (int k = 0; k <= n; k++)
            {
                double t = curve.Range.Minimum + curve.Range.Length * k / n;
                Point3D p = curve.Curve.Evaluate(t);
                foreach (Func<Point3D, double> equation in onBoth)
                {
                    Assert.True(Math.Abs(equation(p)) < tolerance, $"{p} is {equation(p):G3} off a surface");
                }
                Point2D u = curve.OnFirst.Evaluate(t), v = curve.OnSecond.Evaluate(t);
                Assert.True(a.Evaluate(u.X, u.Y).DistanceTo(p) <= curve.Tolerance, $"the curve on the first face is {a.Evaluate(u.X, u.Y).DistanceTo(p):G3} off at {t}, its tolerance {curve.Tolerance:G3}");
                Assert.True(b.Evaluate(v.X, v.Y).DistanceTo(p) <= curve.Tolerance, $"the curve on the second face is {b.Evaluate(v.X, v.Y).DistanceTo(p):G3} off at {t}, its tolerance {curve.Tolerance:G3}");
            }
        }
        foreach (Point3D q in truth)
        {
            double nearest = found.Curves.Select(c => Nearest(c, q)).DefaultIfEmpty(double.PositiveInfinity).Min();
            Assert.True(nearest < 1e-6, $"the closed form's {q} is {nearest:G3} from the curves");
        }
    }

    // The distance from a point to a curve: the nearest of 2000 samples, refined by ternary search between its neighbours
    private static double Nearest(SectionCurve curve, Point3D q)
    {
        const int n = 2000;
        double step = curve.Range.Length / n;
        int best = 0;
        double bestDistance = double.PositiveInfinity;
        for (int k = 0; k <= n; k++)
        {
            double d = curve.Curve.Evaluate(curve.Range.Minimum + step * k).DistanceTo(q);
            if (d < bestDistance)
            {
                (best, bestDistance) = (k, d);
            }
        }
        double lo = curve.Range.Minimum + step * Math.Max(0, best - 1), hi = curve.Range.Minimum + step * Math.Min(n, best + 1);
        for (int i = 0; i < 100; i++)
        {
            double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
            if (curve.Curve.Evaluate(m1).DistanceTo(q) < curve.Curve.Evaluate(m2).DistanceTo(q))
            {
                hi = m2;
            }
            else
            {
                lo = m1;
            }
        }
        return Math.Min(bestDistance, curve.Curve.Evaluate(0.5 * (lo + hi)).DistanceTo(q));
    }

    private static Curve3D Basis(SectionCurve curve) => curve.Curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve.Curve;

    private static SectionCurves Direct(Face first, Face second)
    {
        Result<SectionCurves> made = BooleanOperations.SectionCurves(first, second);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(SectionCurvesRoute.s_lastFallback);
        return made.Value;
    }

    // A pair whose curve on a face is a B-spline (an ellipse on a cylinder, a conic on a cone): the section's way, as the
    // direct way returns lines and conics on the faces only (decision 92501)
    private static SectionCurves Approximated(Face first, Face second)
    {
        Result<SectionCurves> made = BooleanOperations.SectionCurves(first, second);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal("a curve is approximated", SectionCurvesRoute.s_lastFallback);
        return made.Value;
    }

    [Fact]
    public void A_plane_and_a_cylinder_meet_in_their_ellipse()
    {
        double r = 2, theta = Math.PI / 6;
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), r), 0, 2 * Math.PI, -10, 10);
        var normal = new Vector3D(0, -Math.Sin(theta), Math.Cos(theta));
        Face plane = PlaneFace(Point3D.Origin, normal, new Vector3D(1, 0, 0));

        SectionCurves found = Approximated(plane, cylinder);

        AssertSection(found, plane, cylinder,
            [p => Math.Sqrt(p.X * p.X + p.Y * p.Y) - r, p => normal.Dot(new Vector3D(p.X, p.Y, p.Z))],
            Enumerable.Range(0, 64).Select(k => 2 * Math.PI * k / 64).Select(t => new Point3D(r * Math.Cos(t), r * Math.Sin(t), r * Math.Sin(t) * Math.Tan(theta))));
        // In closed form: an ellipse of radii r and r / cos(theta)
        EllipseCurve3D ellipse = Assert.IsType<EllipseCurve3D>(Basis(Assert.Single(found.Curves)));
        Assert.Equal(r / Math.Cos(theta), ellipse.MajorRadius, 12);
        Assert.Equal(r, ellipse.MinorRadius, 12);
        Assert.Empty(found.Touches);
    }

    [Fact]
    public void Two_cylinders_crossing_square_meet_in_steinmetz_ellipses()
    {
        Face along = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -2, 2);
        Face across = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(1, 0, 0), new Vector3D(0, 1, 0)), 1), 0, 2 * Math.PI, -2, 2);

        // The ellipses cross at (0, ±1, 0), where the intersector's arcs end inside both faces and the section joins and splits
        // them: the section's way is asked
        Result<SectionCurves> made = BooleanOperations.SectionCurves(along, across);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.NotNull(SectionCurvesRoute.s_lastFallback);
        SectionCurves found = made.Value;

        // x² + y² = 1 and y² + z² = 1: the ellipses x = ±z
        AssertSection(found, along, across,
            [p => Math.Sqrt(p.X * p.X + p.Y * p.Y) - 1, p => Math.Sqrt(p.Y * p.Y + p.Z * p.Z) - 1],
            Enumerable.Range(0, 64).Select(k => 2 * Math.PI * k / 64)
                .SelectMany(t => new[] { new Point3D(Math.Cos(t), Math.Sin(t), Math.Cos(t)), new Point3D(Math.Cos(t), Math.Sin(t), -Math.Cos(t)) }));
    }

    [Fact]
    public void A_sphere_and_a_plane_meet_in_a_circle()
    {
        Face sphere = Patch(new SphericalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 3), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        Face plane = PlaneFace(new Point3D(0, 0, 1), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0));
        double rho = Math.Sqrt(8);

        SectionCurves found = Direct(sphere, plane);

        AssertSection(found, sphere, plane, [p => new Vector3D(p.X, p.Y, p.Z).Magnitude - 3, p => p.Z - 1],
            Enumerable.Range(0, 64).Select(k => 2 * Math.PI * k / 64).Select(t => new Point3D(rho * Math.Cos(t), rho * Math.Sin(t), 1)));
        CircleCurve3D circle = Assert.IsType<CircleCurve3D>(Basis(Assert.Single(found.Curves)));
        Assert.Equal(rho, circle.Radius, 12);
    }

    // A cone of half-angle 30 degrees, apex at the origin, opening up z: x² + y² = (z tan 30°)², cut by planes into its conics
    public static TheoryData<string, double[], double[]> Conics => new()
    {
        { "circle", [0, 0, 2], [0, 0, 1] },
        { "ellipse", [0, 0, 2], [0.3, 0, 1] },
        // parallel to the generator in the plane y = 0 leaning to +x: its normal (cos 30°, 0, -sin 30°)
        { "parabola", [0, 0, 1], [Math.Cos(Math.PI / 6), 0, -Math.Sin(Math.PI / 6)] },
        { "hyperbola", [0.5, 0, 0], [1, 0, 0] },
    };

    [Theory]
    [MemberData(nameof(Conics))]
    public void A_cone_and_a_plane_meet_in_their_conic(string kind, double[] at, double[] normal)
    {
        double alpha = Math.PI / 6;
        Face cone = Patch(new ConicalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), Angle.FromRadians(alpha), 0),
                          0, 2 * Math.PI, 0.1, 6);
        var n = new Vector3D(normal[0], normal[1], normal[2]);
        var origin = new Point3D(at[0], at[1], at[2]);
        Vector3D x = Math.Abs(n.Z) > 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x = x - n * (x.Dot(n) / n.Dot(n));
        Face plane = PlaneFace(origin, n, x);

        SectionCurves found = kind == "circle" ? Direct(cone, plane) : Approximated(cone, plane);

        Assert.NotEmpty(found.Curves);
        double nn = n.Magnitude;
        AssertSection(found, cone, plane,
            [p => (Math.Sqrt(p.X * p.X + p.Y * p.Y) - p.Z * Math.Tan(alpha)) * Math.Cos(alpha), p => n.Dot(new Vector3D(origin, p)) / nn],
            kind switch
            {
                "circle" => Enumerable.Range(0, 32).Select(k => 2 * Math.PI * k / 32)
                    .Select(t => new Point3D(2 * Math.Tan(alpha) * Math.Cos(t), 2 * Math.Tan(alpha) * Math.Sin(t), 2)),
                // x = 0.5: z = sqrt(0.25 + y²) / tan 30°, within the cone's z of 6 cos 30°
                "hyperbola" => Enumerable.Range(-20, 41).Select(k => k * 0.12)
                    .Select(y => new Point3D(0.5, y, Math.Sqrt(0.25 + y * y) / Math.Tan(alpha)))
                    .Where(p => p.Z < 6 * Math.Cos(alpha) - 1e-3),
                _ => [],
            });
        Type expected = kind switch
        {
            "circle" => typeof(CircleCurve3D),
            "ellipse" => typeof(EllipseCurve3D),
            "parabola" => typeof(ParabolaCurve3D),
            _ => typeof(HyperbolaCurve3D),
        };
        Assert.All(found.Curves, c => Assert.IsType(expected, Basis(c)));
    }

    [Fact]
    public void A_sphere_resting_on_a_plane_touches_it_at_one_point()
    {
        Face sphere = Patch(new SphericalSurface(Frame(new Point3D(0, 0, 1), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        Face plane = PlaneFace(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), 3);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(plane, sphere);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Value.Curves);
        SectionTouch touch = Assert.Single(made.Value.Touches);
        Assert.True(touch.Point.DistanceTo(Point3D.Origin) < Tight, $"{touch.Point}");
        Assert.True(plane.TryGetSurface(out Surface? p));
        Assert.True(sphere.TryGetSurface(out Surface? s));
        string said = $"on the plane {touch.OnFirst}, on the sphere {touch.OnSecond}, the way {SectionCurvesRoute.s_lastFallback ?? "direct"}";
        Assert.True(p!.Evaluate(touch.OnFirst.X, touch.OnFirst.Y).DistanceTo(touch.Point) < Tight, said);
        Assert.True(s!.Evaluate(touch.OnSecond.X, touch.OnSecond.Y).DistanceTo(touch.Point) < Tight, said);
    }

    // A sphere of radius 1 sunk h into a plane meets it in a circle of radius sqrt(2h - h²) about its pole: down to 1e-7 the
    // direct intersection has it, where the section's vertices and edges of 1e-7 lose it (the SSI corpus's
    // c7_tiny_loop_sphere_*, which the section misses)
    [Theory]
    [InlineData(5e-9)]
    [InlineData(5e-11)]
    [InlineData(5e-13)]
    [InlineData(5e-15)]
    public void A_tiny_loop_where_a_sphere_dips_into_a_plane_is_found(double h)
    {
        Face plane = PlaneFace(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), 1);
        var center = new Point3D(0, 0, 1 - h);
        Face sphere = Patch(new SphericalSurface(Frame(center, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        double rho = Math.Sqrt(2 * h - h * h);

        SectionCurves found = Direct(plane, sphere);

        AssertSection(found, plane, sphere, [p => p.Z, p => p.DistanceTo(center) - 1],
            Enumerable.Range(0, 16).Select(k => 2 * Math.PI * k / 16).Select(t => new Point3D(rho * Math.Cos(t), rho * Math.Sin(t), 0)));
        SectionCurve loop = Assert.Single(found.Curves);
        Assert.True(loop.Curve.Evaluate(loop.Range.Minimum).DistanceTo(loop.Curve.Evaluate(loop.Range.Maximum)) < 1e-3 * rho, "the loop is closed");
    }

    // A face trimmed inside its parameter box goes the section's way: the same curves as the section's
    [Fact]
    public void A_trimmed_face_gets_the_sections_curves()
    {
        Shape tool = Solid.Cylinder(1, 10).Value.Shape.AsShape().Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, -5))));
        Shape box = Solid.Box(4, 4, 4).Value.Shape.AsShape().Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(-2, -2, -2))));
        Face holed = box.Cut(tool).Value.Shape.AllFaces()
            .First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface && f.AllWires().Count() > 1);
        Face sphere = Patch(new SphericalSurface(Frame(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 3), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(holed, sphere);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal("a face is trimmed", SectionCurvesRoute.s_lastFallback);
        Shape section = BooleanOperations.Section([holed.AsShape()], [sphere.AsShape()]).Value.Shape;
        Assert.Equal(section.AllEdges().Count(), made.Value.Curves.Length);
        Assert.Equal(section.AllEdges().Sum(e => e.ToCurve().Length), made.Value.Curves.Sum(c => Edge.FromCurve(c.Curve, c.Range).Value.ToCurve().Length), 9);
    }

    // Coincident faces: the intersector says only that they coincide, and the section's way gives the common boundary
    [Fact]
    public void Coincident_planes_get_the_sections_boundary()
    {
        Face a = PlaneFace(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), 1);
        Face b = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), 0, 2, 0, 2);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(a, b);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.NotNull(SectionCurvesRoute.s_lastFallback);
        Assert.NotEmpty(made.Value.Curves);
        Assert.All(made.Value.Curves, c => Assert.True(Math.Abs(c.Curve.Evaluate(c.Range.Middle).Z) < Tight));
    }

    [Fact]
    public void Faces_far_apart_have_nothing_in_common()
    {
        Face a = PlaneFace(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), 1);
        Face b = PlaneFace(new Point3D(0, 0, 5), new Vector3D(0, 1, 1), new Vector3D(1, 0, 0), 1);

        SectionCurves found = Direct(a, b);

        Assert.Empty(found.Curves);
        Assert.Empty(found.Touches);
    }

    [Fact]
    public void An_empty_face_is_misuse()
    {
        Face plane = PlaneFace(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), 1);
        Assert.ThrowsAny<ArgumentException>(() => BooleanOperations.SectionCurves(default, plane));
        Assert.ThrowsAny<ArgumentException>(() => BooleanOperations.SectionCurves(plane, default));
    }
}
