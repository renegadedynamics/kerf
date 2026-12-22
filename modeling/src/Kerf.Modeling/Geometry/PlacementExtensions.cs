namespace Kerf.Modeling;

/// <summary>
/// The modeling layer's conveniences on the kernel's <see cref="Placement"/> (unit R2, decision 3053: the layer's
/// <c>Placement</c>, <c>Translation</c> and <c>Rotation</c> merged into it). A placement keeps its datum: shapes moved by one
/// placement are the same shape (<c>IsSame</c>), as shapes placed by one <c>Placement</c> were.
/// </summary>
/// <remarks><c>==</c> on placements is exact (the transformations); <see cref="IsNear"/> is a tolerance test, origins within
/// a distance and turns within an angle (decision 3098), not an equality: it can't key a set
/// (<see cref="PlacementComparer.Rounded"/> can).</remarks>
public static class PlacementExtensions
{
    extension(Placement placement)
    {
        /// <summary>Where a shape meets this placement (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        internal ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(placement);

        /// <summary>The point if it is this placement's origin (<c>IsNear</c>, within <see cref="Constants.NearTolerance"/>), else null.</summary>
        public Point3D? Intersect(Point3D point) => placement.Origin.IsNear(point) ? point : null;

        /// <summary>This placement if the two are near (<see cref="IsNear"/>), the shared origin if only that is, else null.</summary>
        public IGeometry? Intersect(Placement other) =>
            placement.IsNear(other) ? placement : placement.Origin.IsNear(other.Origin) ? other.Origin : null;

        /// <summary>The intersection with an axis (see <c>Axis3D.Intersect(Placement)</c>).</summary>
        public IGeometry? Intersect(Axis3D axis) => axis.Intersect(placement);

        /// <summary>The intersection with a frame's plane (see <c>Frame3D.Intersect(Placement)</c>).</summary>
        public IGeometry? Intersect(Frame3D frame) => frame.Intersect(placement);

        /// <summary>
        /// True if the origins are at most <paramref name="linearTolerance"/> apart (null, the default, for
        /// <c>Point3D.IsNear</c>'s reach: 1e-5, or 1e-9 of the largest coordinate past 10 m, decision 97807) and the placements turn each of the X, Y and Z directions to within
        /// <paramref name="angularTolerance"/> of each other (null, the default, for
        /// <see cref="Constants.NearAngularTolerance"/>, 1e-5 radians), as <c>Point3D.IsNear</c> and
        /// <c>Direction3D.IsNear</c>: a mirrored placement isn't near its unmirrored twin. A scale, which a placement may
        /// carry (<c>Placement.FromTransform</c>), is compared too: the sizes of the two scales within the linear
        /// tolerance, as far as each moves the tip of a unit vector. <c>==</c> is exact. A tolerance test, not an equality:
        /// don't key a set by it.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative, or NaN.</exception>
        public bool IsNear(Placement other, double? linearTolerance = null, Angle? angularTolerance = null)
        {
            Transform3D mine = placement.Transform, theirs = other.Transform;
            double reach = linearTolerance ?? PointExtensions.NearReach(PointExtensions.Extent(placement.Origin, other.Origin));
            var angle = angularTolerance ?? Constants.NearAngularTolerance;
            bool near = placement.Origin.IsNear(other.Origin, reach)
                        & Math.Abs(Math.Abs(mine.ScaleFactor) - Math.Abs(theirs.ScaleFactor)) <= reach;
            foreach (var d in (ReadOnlySpan<Direction3D>)[Direction3D.UnitX, Direction3D.UnitY, Direction3D.UnitZ])
                near &= d.Transformed(mine).IsNear(d.Transformed(theirs), angle);
            return near;
        }

        // The scale's sign too: a mirror's quaternion may be another placement's (a point mirror's is the identity's)
        internal ((double, double, double), (double, double, double, double), int) Key
            => (placement.Origin.Key, GeomKey.Quaternion(placement.Transform.ToQuaternion()), Math.Sign(placement.Transform.ScaleFactor));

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

/// <summary>
/// Placements compared for sets and keys, by their origin and their rotation's quaternion rounded to five decimal places,
/// and whether they mirror (the sign of the scale): an equality, with a hash that agrees. It isn't <c>IsNear</c>, a tolerance test that can't key a set (decision 3099):
/// two placements a hair apart either side of a rounding boundary are different here, though near. The kernel's own
/// equality is exact.
/// </summary>
public sealed class PlacementComparer : IEqualityComparer<Placement>
{
    /// <summary>The comparer.</summary>
    public static PlacementComparer Rounded { get; } = new();

    PlacementComparer() { }

    /// <inheritdoc/>
    public bool Equals(Placement a, Placement b) => a.Key == b.Key;

    /// <inheritdoc/>
    public int GetHashCode(Placement p) => p.Key.GetHashCode();
}
