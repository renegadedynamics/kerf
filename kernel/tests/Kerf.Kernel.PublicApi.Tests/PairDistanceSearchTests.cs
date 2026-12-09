// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The distance between two faces, or an edge and a face, where OCCT samples their extrema (decisions 2719 to 2723): a
/// small sphere by the narrow basin of a rational curve revolved about the axis it touches, which OCCT's face–face extrema
/// gave 2e-4 too far, and a sphere crossing it, still no distance away.
/// </summary>
public class PairDistanceSearchTests
{
    private static readonly Point3D[] Poles = [new(0, 0, 0), new(4, 0, 0.2), new(0.3, 0, 3), new(5, 0, 5), new(0, 0, 6)];

    private static BSplineCurve3D Profile() => new(Poles, [0, 0.5, 1], [4, 1, 4], 3, false, [1, 20, 1, 20, 1]);

    // The profile and the axis, turned a whole turn about Z: a solid, and its face of revolution
    private static (Solid Solid, Face Face) Revolved()
    {
        Edge spline = Edge.FromCurve(Profile()).Value;
        Edge axis = ShapeFactory.Line(new Point3D(0, 0, 6), new Point3D(0, 0, 0)).Value;
        Face section = ShapeFactory.FromWire(ShapeFactory.FromEdges([spline, axis]).Value).Value;
        var solid = (Solid)section.Revolve(Axis3D.ZAxis).Value.Shape;
        Face face = Assert.Single(solid.AllFaces(), f => f.TryGetSurface(out Surface? s) && (s is RevolutionSurface || s is TrimmedSurface { BasisSurface: RevolutionSurface }));
        return (solid, face);
    }

    // The least distance from a point to the face, in its meridian plane: a fine scan of the profile, refined
    private static double Meridian(Point3D p)
    {
        BSplineCurve3D curve = Profile();
        double rho = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        double F(double t)
        {
            Point3D q = curve.Evaluate(t);
            return Math.Sqrt((rho - q.X) * (rho - q.X) + (p.Z - q.Z) * (p.Z - q.Z));
        }

        const int n = 100000;
        double[] values = [.. Enumerable.Range(0, n + 1).Select(i => F((double)i / n))];
        double best = values.Min();
        for (int i = 1; i < n; i++)
        {
            if (values[i - 1] < values[i] || values[i + 1] < values[i])
            {
                continue;
            }

            double lo = (i - 1) / (double)n, hi = (i + 1) / (double)n, g = (Math.Sqrt(5) - 1) / 2;
            for (int k = 0; k < 80; k++)
            {
                double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
                if (F(x1) < F(x2))
                {
                    hi = x2;
                }
                else
                {
                    lo = x1;
                }
            }

            best = Math.Min(best, F(0.5 * (lo + hi)));
        }

        return best;
    }

    // A sphere of radius r whose surface is gap off the face at (u, v), outward
    private static (Shape Sphere, Point3D Centre) Ball(Solid solid, Face face, double u, double v, double r, double gap)
    {
        face.TryGetSurface(out Surface? surface);
        SurfaceDerivatives d = surface!.Derivatives(u, v, 1);
        Vector3D n = d.DerivativeU.Cross(d.DerivativeV);
        n /= n.Magnitude;
        if (solid.Classify(d.Point.Translated(n * 0.002)).Value == Containment.In)
        {
            n = -n;
        }

        Point3D centre = d.Point.Translated(n * (gap + r));
        Solid ball = Primitives.Sphere(r, new Frame3D(centre, new Direction3D(0, 0, 1))).Value.Shape;
        return (Assert.Single(ball.AllFaces()), centre);
    }

    [Theory]
    // The review's placements, which OCCT gave 0.050202, 0.050223 and 0.050657 for 0.05
    [InlineData(1.75531, 0.971587)]
    [InlineData(5.60399, 0.962342)]
    [InlineData(4.62267, 0.906121)]
    public void A_small_sphere_by_a_rational_revolution_is_its_gap_away(double u, double v)
    {
        var (solid, face) = Revolved();
        var (sphere, centre) = Ball(solid, face, u, v, 0.01, 0.05);
        double expected = Meridian(centre) - 0.01;
        foreach (Shape target in new Shape[] { face, solid })
        {
            Result<DistanceResult> result = target.Distance(sphere);
            Assert.Empty(result.Diagnostics);
            Assert.True(Math.Abs(result.Value.Value - expected) < 1e-7, $"{result.Value.Value} isn't {expected}");
            DistanceSolution s = result.Value.Solutions[0];
            Assert.Equal(result.Value.Value, s.PointOnA.DistanceTo(s.PointOnB), 9);
        }
    }

    [Fact]
    public void A_sphere_into_the_revolution_is_no_distance_away()
    {
        var (solid, face) = Revolved();
        var (sphere, _) = Ball(solid, face, 1.75531, 0.971587, 0.01, -0.005);
        Assert.True(face.Distance(sphere).Value.Value < 1e-9);
    }

    [Fact]
    public void Two_planes_are_left_to_their_closed_form()
    {
        Solid a = Primitives.Box(10, 10, 10).Value.Shape;
        Solid b = Primitives.Box(10, 10, 10, new Frame3D(new Point3D(0, 0, 12), new Direction3D(0, 0, 1))).Value.Shape;
        Result<DistanceResult> result = a.Distance(b);
        Assert.Empty(result.Diagnostics);
        Assert.Equal(2, result.Value.Value, 12);
    }

    // Decisions 2727 and 2795: the result says what it is proved to; two boxes' planes are OCCT's closed forms, proved to
    // the deflection (1e-7), where the allowance was a thousandth of the distance whatever settled it
    [Theory]
    [InlineData(12, 2)]
    [InlineData(10.00001, 1e-5)]
    public void The_allowance_of_a_distance_in_closed_form_is_the_deflection(double z, double distance)
    {
        Solid a = Primitives.Box(10, 10, 10).Value.Shape;
        Solid b = Primitives.Box(10, 10, 10, new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1))).Value.Shape;
        DistanceResult result = a.Distance(b).Value;
        Assert.Equal(distance, result.Value, 9);
        // Twice the classifier's margin, as two solids were classified against each other (the boxes' 1e-7)
        Assert.Equal(2e-7, result.Uncertainty, 15);
    }
}
