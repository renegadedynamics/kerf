// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: how far a face's mesh is from its surface, measured on the triangles themselves, whatever algorithm made them
/// (this branch's decision). OCCT's control measures the surface's distance from each triangle's plane at the triangle's
/// middle in parameters, which isn't the mesh's distance from the surface: a B-spline extrusion meshed at 0.001 was 0.0107
/// from its surface, and the control's own figure, 0.0133, was never reported. A plane, a cylinder and a sphere are bounded
/// in closed form; a cone is too, away from its apex; any other surface, a torus included, is measured at seven points of
/// each triangle.
/// </summary>
/// <remarks>
/// <para>
/// <b>The closed forms.</b> A triangle with its corners on a plane lies in it. A cylinder, a sphere and a cone (one nappe)
/// bound convex solids, and a point's signed distance from the surface, f (positive inside), is concave: R − ρ for a
/// cylinder, ρ the distance from its axis; R − |p − c| for a sphere; (R + z tan α − ρ) cos α for a cone, z along its axis
/// (for a cone this is the distance from the generator on the point's side, the surface's distance wherever the foot of the
/// perpendicular is on the nappe, which is checked). A concave function lies under its tangent plane, so over the triangle
/// f is at most f(m) + max g·(pᵢ − m) for any point m of it, g the gradient there, and at least its least at a corner; m is
/// taken as the furthest inside of the seven samples below, near the largest, where the bound is nearly the largest itself.
/// The larger of the two in size bounds the triangle's distance from the surface: a bound, not a sample.
/// </para>
/// <para>
/// <b>The samples.</b> Elsewhere the middle, the midpoints of the three medians (where a skewed triangle is furthest from a
/// surface, decision 2102) and the midpoints of the sides are each compared with the surface at the same share of the
/// corners' parameters. That point is on the surface, so the distance to it is at least the point's distance from the
/// surface; where it's over the limit, Newton's method looks for the foot of the perpendicular, every point it tries on
/// the surface too, and the nearest is kept. So each sample is never under its distance: a deviation can only be overstated.
/// Between the samples a triangle isn't measured.
/// </para>
/// </remarks>
internal static class MeshDeviation
{
    // Each sample's weights on the triangle's three corners: the middle, the medians' midpoints, the sides' midpoints
    private static readonly (double A, double B, double C)[] Samples =
    [
        (1.0 / 3, 1.0 / 3, 1.0 / 3),
        (0.5, 0.25, 0.25), (0.25, 0.5, 0.25), (0.25, 0.25, 0.5),
        (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5),
    ];

    /// <summary>
    /// The furthest the triangulation's triangles are from the surface, by the bound or the samples above, in the surface's
    /// own coordinates (the nodes' before they're stored in the face). Measured only as far as needed past
    /// <paramref name="limit"/>: a sampled triangle within it isn't projected.
    /// </summary>
    public static double Of(FaceSurfaceAdaptor surface, Triangulation triangulation, double limit)
    {
        if (triangulation.TriangleCount == 0 || !triangulation.HasUVNodes)
        {
            return 0.0;
        }

        SurfaceKind kind = surface.GetType();
        Bound bound = kind switch
        {
            SurfaceKind.Plane => Bound.Plane(surface.Plane()),
            SurfaceKind.Cylinder => Bound.Cylinder(surface.Cylinder()),
            SurfaceKind.Sphere => Bound.Sphere(surface.Sphere()),
            SurfaceKind.Cone => Bound.Cone(surface.Cone()),
            _ => default,
        };

        double worst = 0.0;
        Span<Point3D> corners = stackalloc Point3D[3];
        Span<Point2D> parameters = stackalloc Point2D[3];
        for (int t = 1; t <= triangulation.TriangleCount; t++)
        {
            triangulation.Triangle(t).Get(out int n1, out int n2, out int n3);
            corners[0] = triangulation.Node(n1);
            corners[1] = triangulation.Node(n2);
            corners[2] = triangulation.Node(n3);
            if (bound.Kind != BoundKind.None && bound.Of(corners) is double exact)
            {
                worst = Math.Max(worst, exact);
                continue;
            }

            parameters[0] = triangulation.UVNode(n1);
            parameters[1] = triangulation.UVNode(n2);
            parameters[2] = triangulation.UVNode(n3);
            worst = Math.Max(worst, Sampled(surface, corners, parameters, limit));
        }

        return worst;
    }

    // The furthest of the triangle's seven samples from the surface: each the distance to the surface's point at the same share of
    // the corners' parameters, and, where that's over the limit, the nearest point Newton's method reached
    private static double Sampled(FaceSurfaceAdaptor surface, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, double limit)
    {
        double worst = 0.0;
        foreach ((double a, double b, double c) in Samples)
        {
            var point = new Point3D(a * corners[0].X + b * corners[1].X + c * corners[2].X,
                                    a * corners[0].Y + b * corners[1].Y + c * corners[2].Y,
                                    a * corners[0].Z + b * corners[1].Z + c * corners[2].Z);
            double u = a * parameters[0].X + b * parameters[1].X + c * parameters[2].X;
            double v = a * parameters[0].Y + b * parameters[1].Y + c * parameters[2].Y;
            double distance = point.DistanceTo(surface.Value(u, v));
            if (distance > limit && distance > worst)
            {
                distance = Projected(surface, point, u, v, distance);
            }

            worst = Math.Max(worst, distance);
        }

        return worst;
    }

    // The distance from the point to the nearest surface point that Newton's method (Gauss-Newton on the squared distance)
    // reaches from (u, v), each step's point on the surface, so the result is never less than the point's distance
    private static double Projected(FaceSurfaceAdaptor surface, in Point3D point, double u, double v, double distance)
    {
        double best = distance;
        for (int step = 0; step < 8; step++)
        {
            surface.D1(u, v, out Point3D at, out Vector3D du, out Vector3D dv);
            var r = new Vector3D(point, at);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv);
            double ru = du.Dot(r), rv = dv.Dot(r);
            double det = a * c - b * b;
            if (!(Math.Abs(det) > 1e-300))
            {
                break;
            }

            double stepU = (b * rv - c * ru) / det, stepV = (b * ru - a * rv) / det;
            u += stepU;
            v += stepV;
            double next = point.DistanceTo(surface.Value(u, v));
            if (!(next < best))
            {
                break;
            }

            best = next;
            if (Math.Abs(stepU) * Math.Sqrt(a) + Math.Abs(stepV) * Math.Sqrt(c) < 1e-9 * Math.Max(1.0, best))
            {
                break;
            }
        }

        return best;
    }

    private enum BoundKind
    {
        None,
        Plane,
        Cylinder,
        Sphere,
        Cone,
    }

    // A surface whose distance from a triangle is bounded in closed form
    private readonly record struct Bound(BoundKind Kind, Point3D Origin, Direction3D Axis, double Radius, double Sin, double Cos)
    {
        public static Bound Plane(in Plane3D plane) => new(BoundKind.Plane, plane.Location, plane.Axis.Direction, 0, 0, 1);

        public static Bound Cylinder(in Cylinder3D cylinder) => new(BoundKind.Cylinder, cylinder.Location, cylinder.Axis.Direction, cylinder.Radius, 0, 1);

        public static Bound Sphere(in Sphere3D sphere) => new(BoundKind.Sphere, sphere.Location, default, sphere.Radius, 0, 1);

        public static Bound Cone(in Cone3D cone) =>
            new(BoundKind.Cone, cone.Location, cone.Axis.Direction, cone.RefRadius, Math.Sin(cone.SemiAngle), Math.Cos(cone.SemiAngle));

        // The bound on the triangle's distance from the surface, or null where the closed form doesn't hold (a cone's
        // triangle reaching past its apex, or one about its axis)
        public double? Of(ReadOnlySpan<Point3D> corners)
        {
            if (Kind == BoundKind.Plane)
            {
                double most = 0.0;
                foreach (Point3D p in corners)
                {
                    most = Math.Max(most, Math.Abs(Height(p)));
                }

                return most;
            }

            // The tangent plane is taken at the sample furthest inside, which is near where f is largest, so the bound is
            // nearly the largest itself: at the middle alone it overstates a long thin triangle's by up to 1.8 times
            Point3D touch = default;
            double atTouch = double.NegativeInfinity;
            Vector3D gradient = default;
            foreach ((double a, double b, double c) in Samples)
            {
                var point = new Point3D(a * corners[0].X + b * corners[1].X + c * corners[2].X,
                                        a * corners[0].Y + b * corners[1].Y + c * corners[2].Y,
                                        a * corners[0].Z + b * corners[1].Z + c * corners[2].Z);
                if (Signed(point, out Vector3D g) is not double f)
                {
                    return null;
                }

                if (f > atTouch)
                {
                    (touch, atTouch, gradient) = (point, f, g);
                }
            }

            double over = double.NegativeInfinity, least = double.PositiveInfinity;
            foreach (Point3D p in corners)
            {
                if (Signed(p, out _) is not double f)
                {
                    return null;
                }

                least = Math.Min(least, f);
                over = Math.Max(over, gradient.Dot(new Vector3D(touch, p)));
            }

            return Math.Max(Math.Max(0.0, atTouch + over), Math.Max(0.0, -least));
        }

        private double Height(in Point3D p) =>
            (p.X - Origin.X) * Axis.X + (p.Y - Origin.Y) * Axis.Y + (p.Z - Origin.Z) * Axis.Z;

        // The point's signed distance from the surface, positive inside, and its gradient; null where it isn't defined
        private double? Signed(in Point3D p, out Vector3D gradient)
        {
            gradient = default;
            if (Kind == BoundKind.Sphere)
            {
                var out1 = new Vector3D(Origin, p);
                double r = out1.Magnitude;
                if (!(r > 1e-12 * Math.Max(1.0, Radius)))
                {
                    return null;
                }

                gradient = out1 / -r;
                return Radius - r;
            }

            double z = Height(p);
            var radial = new Vector3D(p.X - Origin.X - z * Axis.X, p.Y - Origin.Y - z * Axis.Y, p.Z - Origin.Z - z * Axis.Z);
            double rho = radial.Magnitude;
            if (!(rho > 1e-12 * Math.Max(1.0, Radius)))
            {
                return null;
            }

            var outwards = radial / rho;
            if (Kind == BoundKind.Cylinder)
            {
                gradient = -outwards;
                return Radius - rho;
            }

            // A cone: the point's distance from its generator, which is no less than the surface's while the foot of the
            // perpendicular is on this nappe, short of the apex. The foot is t = (ρ − R) sin α + z cos α along the generator
            // from the reference circle, the apex at −R / sin α, so it's on the nappe where t sin α + R > 0 (either sign of
            // α), which is ρ sin² α + cos α (z sin α + R cos α); with ρ ≥ 0, z sin α + R cos α > 0 at the corners, which is
            // linear, keeps every point of the triangle so
            if (!(z * Sin + Radius * Cos > 0))
            {
                return null;
            }

            gradient = new Vector3D(Sin * Axis.X - Cos * outwards.X, Sin * Axis.Y - Cos * outwards.Y, Sin * Axis.Z - Cos * outwards.Z);
            return (Radius - rho) * Cos + z * Sin;
        }
    }
}
