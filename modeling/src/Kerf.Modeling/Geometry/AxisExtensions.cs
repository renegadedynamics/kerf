namespace Kerf.Modeling;

/// <summary>
/// The modeling layer's conveniences on the kernel's <see cref="Axis3D"/> (unit R2, decision 3053: the layer's <c>Axis</c>
/// merged into it). The kernel's own tests (<c>IsParallel</c>, <c>IsCoaxial</c>, …) take their tolerances explicitly:
/// <see cref="Constants.AngularTolerance"/> is the 1e-5° the layer took when none was given.
/// </summary>
/// <remarks><c>==</c> on axes is exact; <see cref="IsNear"/> is a tolerance test, origins within a distance and directions
/// within an angle (decision 3098), not an equality: it can't key a set.</remarks>
public static class AxisExtensions
{
    extension(Axis3D)
    {
        /// <summary>An axis through <paramref name="origin"/> along <paramref name="direction"/>, normalized.</summary>
        /// <exception cref="ArgumentException">The direction has zero length.</exception>
        public static Axis3D Through(Point3D origin, Vector3D direction)
        {
            Direction3D unit;
            try
            {
                // As gp_Dir(*direction.normalized()): normalized, then normalized again by gp_Dir
                unit = direction.Normalized().ToDirection();
            }
            catch (Exception ex) when (Failures.IsFailure(ex) || ex is InvalidOperationException)
            {
                throw new LayerArgumentException("Invalid Axis parameters", nameof(direction), ex);
            }
            return new Axis3D(origin, unit);
        }

        /// <summary>An axis from <paramref name="origin"/> towards <paramref name="endPoint"/>.</summary>
        /// <exception cref="ArgumentException">The two points are the same.</exception>
        public static Axis3D FromPoints(Point3D origin, Point3D endPoint) => Axis3D.Through(origin, endPoint - origin);

        /// <summary>The axis along an edge's curve where it starts (ignoring the edge's orientation), as build123d's
        /// <c>Axis(edge)</c>.</summary>
        /// <exception cref="ArgumentException">The edge has no curve in space.</exception>
        public static Axis3D Of(Edge edge)
        {
            if (!edge.TryGetCurve(out var curve, out _))
                throw new LayerArgumentException("The edge has no curve in space (it is degenerate, a point), so it gives no axis.");
            var start = curve.Derivatives(edge.Range.Minimum, 1);
            return Axis3D.Through(start.Point, start.FirstDerivative);
        }
    }

    extension(Axis3D axis)
    {
        /// <summary>This axis with a new direction (normalized), at the same origin.</summary>
        /// <exception cref="Exception">The direction has zero length (the kernel's construction error).</exception>
        public Axis3D WithDirection(Vector3D direction) => axis.WithDirection(direction.ToDirection());

        /// <summary>This axis moved by a placement, which can change both its origin and its direction.</summary>
        public Axis3D Located(Placement placement) => axis.Transformed(placement.Transform);

        /// <summary>
        /// True if the axes never meet: parallel and further apart than <paramref name="linearTolerance"/>, or not parallel
        /// and not in one plane (the offset between them leaves the plane their directions span by more than
        /// <paramref name="linearTolerance"/>). Distinct parallel axes count as skew here, as they did in the modeling
        /// layer's <c>Axis.IsSkew</c> and do in build123d's; <c>Intersect</c> relies on it.
        /// </summary>
        /// <param name="other">The other axis.</param>
        /// <param name="angularTolerance">How far from parallel the directions may be and still be parallel.</param>
        /// <param name="linearTolerance">The distance within which the axes meet.</param>
        public bool IsSkew(Axis3D other, Angle angularTolerance, double linearTolerance)
        {
            if (axis.IsParallel(other, angularTolerance))
            {
                // Parallel axes are skew only if distinct
                var parallelOffset = (axis.Origin - other.Origin).Cross(axis.Direction);
                return parallelOffset.Magnitude > linearTolerance;
            }

            // In one plane when the offset between them lies in the plane their directions span
            var coplanarity = (axis.Origin - other.Origin).Dot(axis.Direction.ToVector().Cross(other.Direction));
            return Math.Abs(coplanarity) > linearTolerance;
        }

        /// <summary>Where a shape meets this axis (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        internal ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(axis);

        /// <summary>
        /// The intersection with another axis: this axis if they are coaxial, the point where they cross, or null if they
        /// are skew or parallel (to 1e-5° and 1e-5).
        /// </summary>
        public IGeometry? Intersect(Axis3D other)
        {
            if (axis.IsCoaxial(other, Constants.AngularTolerance, 1e-5))
                return axis;
            if (axis.IsSkew(other, Constants.AngularTolerance, 1e-5))
                return null;

            // Solve p1 + t1 d1 = p2 + t2 d2 + t3 (d1 x d2) for t1. The columns d1, -d2 and d1 x d2 are independent (the
            // axes aren't parallel), so the system is square and full rank and Cramer's rule gives the same answer as
            // build123d's least-squares solve
            var d1 = axis.Direction;
            var c1 = -other.Direction;
            var c2 = d1.ToVector().Cross(other.Direction);
            var rhs = other.Origin - axis.Origin;
            var c1xc2 = c1.ToVector().Cross(c2);
            double t1 = rhs.Dot(c1xc2) / d1.Dot(c1xc2);
            return axis.Origin + d1 * t1;
        }

        /// <summary>The intersection with a frame's plane: this axis if it lies in the plane, the crossing point, or null.</summary>
        public IGeometry? Intersect(Frame3D frame) => frame.Intersect(axis);

        /// <summary>The point if it lies on this axis, else null.</summary>
        public Point3D? Intersect(Point3D point)
        {
            var toPoint = point - axis.Origin;
            var projected = axis.Origin + axis.Direction * toPoint.Dot(axis.Direction);
            return point.IsNear(projected) ? point : null;
        }

        /// <summary>
        /// The intersection with a placement: the placement if its origin lies on this axis with its Z along it, its
        /// origin if it lies on the axis otherwise, or null.
        /// </summary>
        public IGeometry? Intersect(Placement placement)
        {
            var z = placement.Frame.ZDirection;
            if (axis.Intersect(placement.Origin) is null)
                return null;
            return z.IsNear(axis.Direction) ? placement : placement.Origin;
        }

        /// <summary>
        /// True if the origins are at most <paramref name="linearTolerance"/> apart (null, the default, for
        /// <c>Point3D.IsNear</c>'s reach: 1e-5, or 1e-9 of the largest coordinate past 10 m, decision 97807) and the directions turn by at most <paramref name="angularTolerance"/> (null, the default, for
        /// <see cref="Constants.NearAngularTolerance"/>, 1e-5 radians), as <c>Point3D.IsNear</c> and
        /// <c>Direction3D.IsNear</c>: the same axis, nearly, origin and sense included (<c>==</c> is exact; the kernel's
        /// <c>IsCoaxial</c> compares the lines). A tolerance test, not an equality: don't key a set by it.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative, or NaN.</exception>
        public bool IsNear(Axis3D other, double? linearTolerance = null, Angle? angularTolerance = null) =>
            axis.Origin.IsNear(other.Origin, linearTolerance ?? PointExtensions.NearReach(PointExtensions.Extent(axis.Origin, other.Origin))) & axis.Direction.IsNear(other.Direction, angularTolerance ?? Constants.NearAngularTolerance);
    }
}
