using System.Diagnostics;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// The modeling layer's conveniences on the kernel's <see cref="Frame3D"/>, the right-handed frame a 2D sketch, a section or
/// a mirror is placed on (unit R2, decision 3053: the layer's <c>Plane</c> merged into it).
/// </summary>
/// <remarks>
/// <list type="table">
/// <listheader><term>Preset</term><description>X, Y and Z directions</description></listheader>
/// <item><term>XY</term><description>+x, +y, +z</description></item>
/// <item><term>YZ</term><description>+y, +z, +x</description></item>
/// <item><term>ZX</term><description>+z, +x, +y</description></item>
/// <item><term>XZ</term><description>+x, +z, -y</description></item>
/// <item><term>YX</term><description>+y, +x, -z</description></item>
/// <item><term>ZY</term><description>+z, +y, -x</description></item>
/// <item><term>Back</term><description>-x, +z, +y</description></item>
/// <item><term>Left</term><description>-y, +z, -x</description></item>
/// <item><term>Bottom</term><description>+x, -y, -z</description></item>
/// <item><term>Isometric</term><description>+x+y, -x+y+2z, +x-y+z (normalized)</description></item>
/// </list>
/// <c>==</c> on frames is exact; <see cref="IsNear"/> is a tolerance test, origins within a distance and X and Z directions
/// within an angle (decision 3098), not an equality: it can't key a set.
/// </remarks>
public static class FrameExtensions
{
    // The query rule's reach for a frame and a point compared with it: the distance between them is the size (decision 97807)
    private static double ContainsReach(Point3D origin, Point3D point) =>
        ToleranceSizes.Query(origin.DistanceTo(point), PointExtensions.Extent(origin, point));

    extension(Frame3D)
    {
        /// <summary>
        /// A frame at <paramref name="origin"/> with normal <paramref name="zDirection"/> (default +Z) and X direction
        /// <paramref name="xDirection"/>, projected to be normal to Z. Without an X direction, the kernel's rule picks one.
        /// </summary>
        /// <exception cref="ArgumentException">A direction has zero length.</exception>
        /// <exception cref="Exception">The X direction is parallel to the normal (the kernel's construction error).</exception>
        public static Frame3D At(Point3D origin, Vector3D? xDirection = null, Vector3D? zDirection = null)
            => Build(origin, xDirection is { } x ? NormalizedArgument(x) : null, zDirection is { } z ? NormalizedArgument(z) : new Vector3D(0, 0, 1));

        /// <summary>
        /// The frame of a planar face: at its center of mass, normal to it where it is nearest the origin, with X along the
        /// surface's own X direction (or <paramref name="xDirection"/>).
        /// </summary>
        /// <exception cref="ArgumentException">The face isn't planar.</exception>
        public static Frame3D Of(Face face, Vector3D? xDirection = null)
        {
            var (x, z) = FaceDirections(face, xDirection);
            return Build(TopoUtil.FaceCenter(face), x, z);
        }

        /// <summary>
        /// The frame of a kernel plane: its origin, normal and X direction. A left-handed plane (Y opposite to Z × X) keeps its
        /// normal and X direction, and its Y is Z × X: a frame is always right-handed.
        /// </summary>
        public static Frame3D Of(Plane3D plane)
        {
            var system = plane.CoordinateSystem;
            if (system.IsRightHanded)
                return system.Frame;
            Trace.TraceWarning("Trying to set a left-handed plane");
            return new Frame3D(plane.Origin, plane.Axis.Direction, plane.XAxis.Direction);
        }

        /// <summary>A frame at the axis's origin, normal to it, with an optional X direction.</summary>
        public static Frame3D Of(Axis3D axis, Vector3D? xDirection = null) => Build(axis.Origin, xDirection, axis.Direction);

        /// <summary>
        /// A frame at <paramref name="origin"/> from its X and Y directions. The normal is X × Y, and Y is adjusted to be
        /// normal to X.
        /// </summary>
        /// <exception cref="ArgumentException">A direction has zero length, or the two are parallel.</exception>
        public static Frame3D FromXAndYDirections(Point3D origin, Vector3D xDirection, Vector3D yDirection)
        {
            if (xDirection.Magnitude == 0.0)
                throw new LayerArgumentException("The X direction can't be null.", nameof(xDirection));
            if (yDirection.Magnitude == 0.0)
                throw new LayerArgumentException("The Y direction can't be null.", nameof(yDirection));
            var x = xDirection.Normalized();
            var yInput = yDirection.Normalized();
            var zFromXy = x.Cross(yInput);
            if (zFromXy.Magnitude == 0.0)
                throw new LayerArgumentException("The X and Y directions can't be parallel.", nameof(yDirection));
            var z = zFromXy.Normalized();
            var y = z.Cross(x).Normalized();
            x = y.Cross(z).Normalized();
            return Make(origin, z, x);
        }

        /// <summary>The frame through three points: origin at the first, X towards the second, the third in its plane.</summary>
        public static Frame3D ThroughPoints(Point3D first, Point3D second, Point3D third)
        {
            var xDirection = second - first;
            return Create(first, xDirection, xDirection.Cross(third - first));
        }
    }

    extension(Frame3D frame)
    {
        /// <summary>The frame moved by <paramref name="amount"/> along its Z direction.</summary>
        public Frame3D Offset(double amount) => Create(frame.Origin + frame.ZDirection * amount, frame.XDirection, frame.ZDirection);

        /// <summary>The frame with its Z direction reversed (X unchanged, so Y reverses too).</summary>
        public Frame3D Reversed() => Frame3D.At(frame.Origin, frame.XDirection, -frame.ZDirection);

        /// <summary>This frame with a new X direction, projected to be normal to Z.</summary>
        public Frame3D WithXDirection(Vector3D xDirection) => frame.WithXDirection(xDirection.ToDirection());

        /// <summary>This frame with a new Y direction, projected to be normal to Z.</summary>
        public Frame3D WithYDirection(Vector3D yDirection) => frame.WithYDirection(yDirection.ToDirection());

        /// <summary>This frame with its origin moved within its plane to a point; the directions are unchanged.</summary>
        /// <exception cref="ArgumentException">The point isn't in the plane.</exception>
        public Frame3D ShiftOrigin(Point3D point)
        {
            if (!frame.Contains(point))
                throw new LayerArgumentException($"{point.Describe()} is not located within plane", nameof(point));
            return Create(point, frame.XDirection, frame.ZDirection);
        }

        /// <summary>This frame with its origin moved to a vertex in its plane.</summary>
        /// <exception cref="ArgumentException">The vertex isn't in the plane.</exception>
        public Frame3D ShiftOrigin(Vertex vertex)
        {
            var point = vertex.Point;
            if (!frame.Contains(point))
                throw new LayerArgumentException($"The vertex at {Formatting.Point(point)} isn't in the plane, so the plane's origin can't be moved to it.", nameof(vertex));
            return Create(point, frame.XDirection, frame.ZDirection);
        }

        /// <summary>This frame with its origin moved to where an axis crosses its plane; the directions are unchanged.</summary>
        /// <exception cref="ArgumentException">The axis doesn't cross the plane at a single point.</exception>
        public Frame3D ShiftOrigin(Axis3D axis)
        {
            if (frame.Intersect(axis) is not Point3D point)
                throw new LayerArgumentException($"{axis} doesn't intersect the plane", nameof(axis));
            return Create(point, frame.XDirection, frame.ZDirection);
        }

        /// <summary>This frame with its origin moved by local (x, y) coordinates; the directions are unchanged.</summary>
        public Frame3D ShiftOriginBy(double x, double y)
            => Create(frame.FromLocalCoordinates(new Point3D(x, y, 0)), frame.XDirection, frame.ZDirection);

        /// <summary>
        /// This frame turned about its own X, Y and Z directions (not the world's) by Euler angles applied in
        /// <paramref name="sequence"/> (by default intrinsic X, then Y, then Z). The origin doesn't move.
        /// </summary>
        public Frame3D Rotated(Angle x, Angle y, Angle z, EulerSequence sequence = EulerSequence.IntrinsicXYZ)
            => (Placement.FromFrame(frame) * Placement.Rotation(x, y, z, sequence)).Frame;

        /// <summary>This frame moved by a relative placement.</summary>
        public Frame3D Moved(Placement placement) => (Placement.FromFrame(frame) * placement).Frame;

        /// <summary>This frame moved by another frame's placement.</summary>
        public Frame3D Moved(Frame3D other) => frame.Moved(Placement.FromFrame(other));

        /// <summary>The matrix taking global coordinates to this frame's local ones.</summary>
        public GeneralTransform3D ForwardTransform
            => new(new Transform3D().WithChangeOfCoordinates(new CoordinateSystem(), new CoordinateSystem(frame)));

        /// <summary>The matrix taking this frame's local coordinates to global ones.</summary>
        public GeneralTransform3D ReverseTransform
            => new(new Transform3D().WithChangeOfCoordinates(new CoordinateSystem(frame), new CoordinateSystem()));

        /// <summary>A global point in this frame's local coordinates.</summary>
        public Point3D ToLocalCoordinates(Point3D point) => point.Transformed(frame.ForwardTransform);

        /// <summary>A point in this frame's local coordinates in global ones.</summary>
        public Point3D FromLocalCoordinates(Point3D point) => point.Transformed(frame.ReverseTransform);

        /// <summary>A bounding box's corners in this frame's local coordinates, each as it lands.</summary>
        public BoxCorners ToLocalCoordinates(BoundingBox box) => TransformBox(box, frame.ForwardTransform);

        /// <summary>A bounding box's corners, in this frame's local coordinates, in global ones, each as it lands.</summary>
        public BoxCorners FromLocalCoordinates(BoundingBox box) => TransformBox(box, frame.ReverseTransform);

        /// <summary>A copy of the shape repositioned relative to this frame: its global coordinates become local ones.</summary>
        public T ToLocalCoordinates<T>(T shape) where T : IShape
            => TopoUtil.Rewrap(shape, ShapeTransforms.TransformedBy(shape.AsShape(), frame.ForwardTransform), frame.ForwardTransform.ToTransform());

        /// <summary>A copy of the shape repositioned from this frame's local coordinates to global ones.</summary>
        public T FromLocalCoordinates<T>(T shape) where T : IShape
            => TopoUtil.Rewrap(shape, ShapeTransforms.TransformedBy(shape.AsShape(), frame.ReverseTransform), frame.ReverseTransform.ToTransform());

        /// <summary>The placement taking this frame to another.</summary>
        public Placement PlacementTo(Frame3D other)
            => Placement.FromTransform(new Transform3D().WithChangeOfCoordinates(new CoordinateSystem(frame), new CoordinateSystem(other)));

        /// <summary>True if the point lies in the frame's plane, within <paramref name="tolerance"/>; null, the default, for the
        /// query rule's for the frame's origin and the point (<see cref="ModelingTolerances.Query"/>, decision 97807: 1e-6 under 1 m).</summary>
        public bool Contains(Point3D point, double? tolerance = null) =>
            frame.Plane3D.Contains(point, tolerance ?? ContainsReach(frame.Origin, point));

        /// <summary>True if the whole axis lies in the frame's plane, within <paramref name="tolerance"/> (linear, and angular in
        /// radians); null, the default, for the query rule's for the frame's origin and the axis's (decision 97807).</summary>
        public bool Contains(Axis3D axis, double? tolerance = null)
        {
            double reach = tolerance ?? ContainsReach(frame.Origin, axis.Origin);
            return frame.Plane3D.Contains(new Line3D(axis.Origin, axis.Direction), reach, Angle.FromRadians(reach));
        }

        /// <summary>Where a shape meets this frame's plane (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        internal ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(frame);

        /// <summary>The intersection with an axis: the axis if it lies in the plane, the crossing point, or null.</summary>
        public IGeometry? Intersect(Axis3D axis)
        {
            if (frame.Contains(axis))
                return axis;
            var line = new LineCurve3D(axis);
            var plane = new PlaneSurface(new CoordinateSystem(frame));
            if (line.Intersect(plane) is { IsSuccess: true, Value: [var hit] })
                return hit.Point;
            return null;
        }

        /// <summary>The intersection with another frame's plane: this frame if they coincide, the line where they cross, or null.</summary>
        public IGeometry? Intersect(Frame3D other)
        {
            if (frame.Contains(other.Origin) && frame.ZDirection.IsNear(other.ZDirection))
                return frame;
            var s1 = new PlaneSurface(frame.Plane3D);
            var s2 = new PlaneSurface(other.Plane3D);
            if (s1.Intersect(s2, Constants.Tolerance) is { IsSuccess: true, Value: [var curve, ..] })
            {
                var line = (curve as LineCurve3D) ?? throw new InvalidOperationException("plane intersection isn't a line");
                return line.Axis;
            }
            return null;
        }

        /// <summary>The point if it lies in the frame's plane, else null.</summary>
        public Point3D? Intersect(Point3D point) => frame.Contains(point) ? point : null;

        /// <summary>
        /// The intersection with a placement: the placement if it lies in the plane with the same normal, its origin if it
        /// lies in the plane otherwise, or null.
        /// </summary>
        public IGeometry? Intersect(Placement placement)
        {
            var placed = placement.Frame;
            if (!frame.Contains(placed.Origin))
                return null;
            return frame.ZDirection.IsNear(placed.ZDirection) ? placement : placed.Origin;
        }

        /// <summary>
        /// True if the origins are at most <paramref name="linearTolerance"/> apart (null, the default, for
        /// <c>Point3D.IsNear</c>'s reach: 1e-5, or 1e-9 of the largest coordinate past 10 m, decision 97807) and the X directions and the Z directions each turn by at most
        /// <paramref name="angularTolerance"/> (null, the default, for <see cref="Constants.NearAngularTolerance"/>, 1e-5
        /// radians), as <c>Point3D.IsNear</c> and <c>Direction3D.IsNear</c> (<c>==</c> is exact). A tolerance test, not an
        /// equality: don't key a set by it.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative, or NaN.</exception>
        public bool IsNear(Frame3D other, double? linearTolerance = null, Angle? angularTolerance = null) =>
            frame.Origin.IsNear(other.Origin, linearTolerance ?? PointExtensions.NearReach(PointExtensions.Extent(frame.Origin, other.Origin)))
            & frame.XDirection.IsNear(other.XDirection, angularTolerance ?? Constants.NearAngularTolerance)
            & frame.ZDirection.IsNear(other.ZDirection, angularTolerance ?? Constants.NearAngularTolerance);

        /// <summary>The kernel's plane of this frame: its surface, right-handed as the frame is.</summary>
        internal Plane3D Plane3D => new(new CoordinateSystem(frame));

        /// <summary>The frame moved by a placement.</summary>
        public static Frame3D operator *(Placement placement, Frame3D moved) => moved.Moved(placement);

        /// <summary>The frame moved by each placement in turn.</summary>
        public static IReadOnlyList<Frame3D> operator *(IEnumerable<Placement> placements, Frame3D moved)
            => [.. placements.Select(p => moved.Moved(p))];
    }

    /// <summary>
    /// A frame from directions used as given: build123d's keyword-argument construction. <see cref="At"/> normalizes its
    /// directions once more first, as build123d's positional one does.
    /// </summary>
    internal static Frame3D Create(Point3D origin, Vector3D? xDirection, Vector3D zDirection) => Build(origin, xDirection, zDirection);

    /// <summary>
    /// The normal of the frame a face makes, without working out its origin: what <c>Frame3D.Of(face).ZDirection</c> gives.
    /// </summary>
    /// <exception cref="ArgumentException">The face isn't planar.</exception>
    internal static Direction3D NormalOf(Face face)
    {
        var (x, z) = FaceDirections(face, null);
        return Build(Point3D.Origin, x, z).ZDirection;
    }

    static (Vector3D X, Vector3D Z) FaceDirections(Face face, Vector3D? xDirection)
    {
        if (!face.TryGetPlane(out _))
            throw new LayerArgumentException("Planes can only be created from planar faces");
        face.TryGetSurface(out var surface);
        Vector3D faceX;
        if (surface is BoundedSurface bounded)
        {
            faceX = bounded.Derivatives(0.5, 0.5, 1).DerivativeU;
        }
        else
        {
            var elementary = (surface as ElementarySurface)!;
            faceX = elementary.CoordinateSystem.XDirection;
        }
        return (xDirection ?? faceX, FaceNormal(face, surface));
    }

    /// <summary>The normal of a face where it is nearest the global origin (build123d's <c>get_topods_face_normal</c>).</summary>
    static Vector3D FaceNormal(Face face, Surface? surface)
    {
        if (surface is null || !surface.TryProjectNearest(Point3D.Origin, out var nearest))
            throw new InvalidOperationException("The face's surface has no point nearest the origin");
        return TopoUtil.FaceNormalVector(face, nearest.U, nearest.V);
    }

    static Vector3D NormalizedArgument(Vector3D v)
    {
        try
        {
            return v.Normalized();
        }
        catch (InvalidOperationException ex)
        {
            throw new LayerArgumentException("A plane's directions can't have zero length", ex);
        }
    }

    static Frame3D Build(Point3D origin, Vector3D? xDirection, Vector3D zDirection)
    {
        if (zDirection.Magnitude == 0.0)
            throw new LayerArgumentException("The Z direction can't be null.", nameof(zDirection));
        var z = zDirection.Normalized();
        Vector3D x;
        if (xDirection is null)
        {
            // The kernel picks an X direction normal to the Z direction
            x = new CoordinateSystem(origin, z.ToDirection()).XDirection.ToVector().Normalized();
        }
        else
        {
            if (xDirection.Value.Magnitude == 0.0)
                throw new LayerArgumentException("The X direction can't be null.", nameof(xDirection));
            x = xDirection.Value.Normalized();
        }
        return Make(origin, z, x);
    }

    static Frame3D Make(Point3D origin, Vector3D z, Vector3D x) => new(origin, z.ToDirection(), x.ToDirection());

    static BoxCorners TransformBox(BoundingBox box, GeneralTransform3D transform)
    {
        // The two corners are transformed as they are; the box isn't re-fitted around the result
        var (min, max) = box.IsEmpty ? (Point3D.Origin, Point3D.Origin) : (box.Minimum, box.Maximum);
        return new BoxCorners(min.Transformed(transform), max.Transformed(transform));
    }
}
