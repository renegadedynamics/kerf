// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A point's distance to a face whose extrema OCCT samples (decisions 2735 and 2736): a rational curve revolved about an
/// axis it touches, and off it, where Extrema_GenExtPS's grid stepped over the nearest basin and the distance came out
/// silently far too large; and a face whose surface can't be searched, whose distance says it isn't proved the least.
/// </summary>
public class FaceDistanceSearchTests
{
    // The reviewer's profile: a cubic B-spline in the XZ plane with weights 1, w, 1, w, 1, from the axis back to it
    private static BSplineCurve3D Profile(double w, double shift = 0)
    {
        Point3D[] poles = [new(0, 0, 0), new(4, 0, 0.2), new(0.3, 0, 3), new(5, 0, 5), new(0, 0, 6)];
        if (shift != 0)
        {
            poles = [.. poles.Select(p => new Point3D(p.X + shift, p.Y, p.Z))];
        }

        return new BSplineCurve3D(poles, [0, 0.5, 1], [4, 1, 4], 3, false, [1, w, 1, w, 1]);
    }

    // The profile turned a whole turn about Z: the face of revolution alone
    private static Face Revolved(BSplineCurve3D profile)
    {
        Shape turned = Edge.FromCurve(profile).Value.Revolve(Axis3D.ZAxis).Value.Shape;
        return Assert.Single(turned.AllFaces());
    }

    // The distance from a point to the whole turn of a curve in the XZ plane at x >= 0: in the point's own meridian plane,
    // the least distance from (rho, z) to the curve, by a fine scan and golden sections about each least sample
    private static double Meridian(Curve3D curve, Point3D p)
    {
        double rho = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        double F(double t)
        {
            Point3D q = curve.Evaluate(t);
            return Math.Sqrt((rho - q.X) * (rho - q.X) + (p.Z - q.Z) * (p.Z - q.Z));
        }

        const int n = 20000;
        var values = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            values[i] = F((double)i / n);
        }

        double best = values.Min();
        for (int i = 0; i <= n; i++)
        {
            if ((i > 0 && values[i - 1] < values[i]) || (i < n && values[i + 1] < values[i]))
            {
                continue;
            }

            double lo = Math.Max(0, i - 1) / (double)n, hi = Math.Min(n, i + 1) / (double)n, g = (Math.Sqrt(5) - 1) / 2;
            double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = F(x1), f2 = F(x2);
            for (int k = 0; k < 80; k++)
            {
                if (f1 < f2)
                {
                    (hi, x2, f2) = (x2, x1, f1);
                    x1 = hi - g * (hi - lo);
                    f1 = F(x1);
                }
                else
                {
                    (lo, x1, f1) = (x1, x2, f2);
                    x2 = lo + g * (hi - lo);
                    f2 = F(x2);
                }
            }

            best = Math.Min(best, Math.Min(f1, f2));
        }

        return best;
    }

    private static void AssertNearest(Face face, Curve3D profile, Point3D point)
    {
        Result<DistanceResult> result = face.Distance(Vertex.VertexAt(point));
        DistanceResult distance = result.Value;
        double expected = Meridian(profile, point);
        Assert.Empty(result.Diagnostics);
        Assert.True(Math.Abs(distance.Value - expected) < 1e-7, $"{distance.Value} isn't {expected}");
        // The closest points are real: the one on the face is that far from the point
        Assert.Equal(distance.Value, distance.Solutions[0].PointOnA.DistanceTo(point), 9);
    }

    [Fact]
    public void A_rational_revolution_touching_its_axis_gives_the_basin_its_extrema_stepped_over()
    {
        // The reviewer's point: OCCT's extrema gave 2.1429, from a basin 0.00046 away
        BSplineCurve3D profile = Profile(20);
        Face face = Revolved(profile);
        var point = new Point3D(-1.45837, -1.53059, 5.5763);
        AssertNearest(face, profile, point);
        Assert.True(face.Distance(Vertex.VertexAt(point)).Value.Value < 0.001);
    }

    [Theory]
    // The sweep's worst cases: OCCT's extrema gave 2.38 for 0.045, 1.98 for 0.097 and 0.96 for 0.256 (decision 2735)
    [InlineData(20, 1.5, -1.8323378165799706, 3.3614831350944487, 5.48771757754767)]
    [InlineData(100, 0, -1.4630460150604871, 2.68400535151992, 5.48771757754767)]
    [InlineData(100, 1.5, -4.700313398151088, 2.8175018768069013, 4.942404083222008)]
    // Ordinary points, which were right, are right
    [InlineData(1, 0, 3, 1, 2)]
    [InlineData(20, 0, 0, 0, 9)]
    [InlineData(20, 1.5, 0, 0, 3)]
    public void A_rational_revolution_gives_its_nearest_point(double w, double shift, double x, double y, double z)
    {
        BSplineCurve3D profile = Profile(w, shift);
        AssertNearest(Revolved(profile), profile, new Point3D(x, y, z));
    }

    [Fact]
    public void A_revolution_of_a_curve_out_of_its_axis_plane_gives_its_nearest_point()
    {
        // The review's repro: the profile's inner poles moved 0.2 off the axis's plane, so the face is searched over its
        // parameters, where the curve's poles' box held only the curve and was taken for the surface: 1.52176, no warning
        Point3D[] poles = [new(0, 0, 0), new(4, 0.2, 0.2), new(0.3, 0.2, 3), new(5, 0.2, 5), new(0, 0, 6)];
        var profile = new BSplineCurve3D(poles, [0, 0.5, 1], [4, 1, 4], 3, false, [1, 20, 1, 20, 1]);
        Face face = Revolved(profile);
        var point = new Point3D(-1.45837, -1.53059, 5.5763);
        Result<DistanceResult> result = face.Distance(Vertex.VertexAt(point));
        // The turn of a curve out of the plane: each of its points is a circle about Z at its own height and radius
        double rho = Math.Sqrt(point.X * point.X + point.Y * point.Y), best = double.PositiveInfinity;
        for (int i = 0; i <= 200000; i++)
        {
            Point3D q = profile.Evaluate(i / 200000.0);
            double r = Math.Sqrt(q.X * q.X + q.Y * q.Y);
            best = Math.Min(best, Math.Sqrt((rho - r) * (rho - r) + (point.Z - q.Z) * (point.Z - q.Z)));
        }

        Assert.True(result.Value.Value <= best + 1e-9, $"{result.Value.Value} is further than {best}");
        Assert.True(result.Value.Value < 0.001);
        Assert.Equal(result.Value.Value, result.Value.Solutions[0].PointOnA.DistanceTo(point), 9);
    }

    [Fact]
    public void A_face_whose_surface_cant_be_searched_says_its_distance_isnt_proved()
    {
        // An offset of a plane: OCCT samples its extrema, and its basis has no poles to bound a search by
        // The plane tilted, so its box is wider than it and below the face's distance, the bound left: a square along the
        // axes is proved by its box (decision 2727). The point is 5 off the offset plane over the face's middle, so the
        // figure checked is the face's, inside it
        var normal = new Direction3D(0, 0.6, 0.8);
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), normal, new Direction3D(1, 0, 0)));
        Face face = ShapeFactory.FromSurface(new OffsetSurface(plane, 2), (new Interval(0, 10), new Interval(0, 10)), boundary: null).Value;
        // The middle (u = v = 5) is 2n + 5x + 5(n × x) = (5, 5.2, -1.4); 5 along n from it
        Result<DistanceResult> result = face.Distance(Vertex.VertexAt(new Point3D(5, 8.2, 2.6)));
        Assert.True(result.IsSuccess);
        double expected = 5;
        Assert.Equal(expected, result.Value.Value, 6);
        Assert.Equal(ClosestFeatureKind.Face, result.Value.Solutions[0].FeatureKindA);
        Diagnostic warning = Assert.Single(result.Diagnostics);
        Assert.Equal(MeasurementDiagnostics.DistanceUnproven, warning.Code);
        Assert.False(warning.IsError);
        Assert.True(warning.TryGetValue("found", out double found) && Math.Abs(found - result.Value.Value) < 1e-9);
        Assert.True(warning.TryGetValue("lower", out double lower) && lower >= 0 && lower < expected - result.Value.Uncertainty);
    }

    [Fact]
    public void Analytic_faces_need_no_search_and_say_nothing()
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        Result<DistanceResult> result = box.Distance(Vertex.VertexAt(new Point3D(5, 5, 13)));
        Assert.Empty(result.Diagnostics);
        Assert.Equal(3, result.Value.Value, 12);
    }
}
