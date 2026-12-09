namespace Kerf.Modeling;

/// <summary>
/// The modeling layer's conveniences on the kernel's <see cref="Placement"/> (unit R2, decision 45001: the layer's
/// <c>Placement</c>, <c>Translation</c> and <c>Rotation</c> merged into it). A placement keeps its datum: shapes moved by one
/// placement are the same shape (<c>IsSame</c>), as shapes placed by one <c>Placement</c> were.
/// </summary>
/// <remarks><c>==</c> on placements is exact (the transformations); <see cref="IsNear"/> is the layer's equality, origin
/// and rotation's quaternion rounded to five decimal places.</remarks>
public static class PlacementExtensions
{
    extension(Placement placement)
    {
        /// <summary>Where a shape meets this placement (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        public ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(placement);

        /// <summary>The point if it is this placement's origin (to five decimal places), else null.</summary>
        public Point3D? Intersect(Point3D point) => placement.Origin.IsNear(point) ? point : null;

        /// <summary>This placement if the two are near (<see cref="IsNear"/>), the shared origin if only that is, else null.</summary>
        public IGeometry? Intersect(Placement other) =>
            placement.IsNear(other) ? placement : placement.Origin.IsNear(other.Origin) ? other.Origin : null;

        /// <summary>The intersection with an axis (see <c>Axis3D.Intersect(Placement)</c>).</summary>
        public IGeometry? Intersect(Axis3D axis) => axis.Intersect(placement);

        /// <summary>The intersection with a frame's plane (see <c>Frame3D.Intersect(Placement)</c>).</summary>
        public IGeometry? Intersect(Frame3D frame) => frame.Intersect(placement);

        /// <summary>True if the two are the same to five decimal places, in origin and in the rotation's quaternion: the
        /// modeling layer's equality of placements (<c>==</c> is exact).</summary>
        public bool IsNear(Placement other) => placement.Key == other.Key;

        internal ((double, double, double), (double, double, double, double)) Key
            => (placement.Origin.Key, GeomKey.Quaternion(placement.Transform.ToQuaternion()));

        /// <summary>
        /// A placement at <paramref name="origin"/>, turned by <paramref name="angle"/> about <paramref name="axis"/> through
        /// the origin, as one datum: the transformation Placement built for its position, direction and angle (a product of a
        /// translation and a rotation is two datums).
        /// </summary>
        internal static Placement TurnedAt(Point3D origin, Direction3D axis, Angle angle)
            => Placement.FromTransform(new Transform3D().WithRotation(new Axis3D(Point3D.Origin, axis), angle).WithTranslationPart(origin.ToVector()));

        /// <summary>This placement composed with each placement in turn.</summary>
        public static IReadOnlyList<Placement> operator *(Placement first, IEnumerable<Placement> placements)
            => [.. placements.Select(p => first * p)];
    }
}

/// <summary>Placements compared as <c>IsNear</c> does, for sets and keys: origin and quaternion rounded to five decimal
/// places. The kernel's own equality is exact.</summary>
public sealed class PlacementComparer : IEqualityComparer<Placement>
{
    /// <summary>The comparer.</summary>
    public static PlacementComparer Near { get; } = new();

    PlacementComparer() { }

    /// <inheritdoc/>
    public bool Equals(Placement a, Placement b) => a.IsNear(b);

    /// <inheritdoc/>
    public int GetHashCode(Placement p) => p.Key.GetHashCode();
}
