namespace Kerf.Modeling;

/// <summary>
/// build123d's conveniences on the kernel's <see cref="Point3D"/>, <see cref="Vector3D"/> and <see cref="Direction3D"/>,
/// which took the place of the layer's <c>Vector</c>: a position is a point, an offset a vector, a unit direction that
/// came from the kernel a direction.
/// </summary>
/// <remarks>
/// <c>==</c> on the kernel's values is exact. <c>IsNear</c> is a tolerance test (decision 53001): points and vectors within
/// a distance (<see cref="Constants.NearTolerance"/> by default), directions within an angle
/// (<see cref="Constants.NearAngularTolerance"/>). It isn't an equality: a point near a second, and the second near a
/// third, needn't make the first near the third, so it can't key a set or a dictionary. <see cref="PointComparer.Rounded"/>
/// can: it compares the components rounded to five decimal places, an equality, but not <c>IsNear</c>'s.
/// </remarks>
public static class PointExtensions
{
    internal static (double, double, double) KeyOf(double x, double y, double z) => (GeomKey.Round(x), GeomKey.Round(y), GeomKey.Round(z));

    /// <summary>A distance tolerance checked: zero or more, else <see cref="ArgumentOutOfRangeException"/> (NaN too).</summary>
    internal static double NearDistance(double tolerance, string name) =>
        tolerance >= 0 ? tolerance : throw new ArgumentOutOfRangeException(name, tolerance, "A tolerance is a distance, zero or more.");

    /// <summary>An angular tolerance checked, null for <see cref="Constants.NearAngularTolerance"/>: zero or more, else
    /// <see cref="ArgumentOutOfRangeException"/>.</summary>
    internal static Angle NearAngle(Angle? tolerance, string name) =>
        tolerance is not { } angle ? Constants.NearAngularTolerance
        : angle.Radians >= 0 ? angle
        : throw new ArgumentOutOfRangeException(name, angle, "An angular tolerance is an angle, zero or more.");

    static string Text(double x, double y, double z, string? format) =>
        $"({Formatting.Component(x, format)}, {Formatting.Component(y, format)}, {Formatting.Component(z, format)})";

    static string Labelled(string name, double x, double y, double z)
    {
        static string Component(double v) => Formatting.Component(v, "G6");
        return $"{name}: (X={Component(x)}, Y={Component(y)}, Z={Component(z)})";
    }

    extension(Point3D point)
    {
        internal (double, double, double) Key => KeyOf(point.X, point.Y, point.Z);

        /// <summary>
        /// True if the two points are at most <paramref name="tolerance"/> apart (<see cref="Constants.NearTolerance"/>,
        /// 1e-5, by default). A tolerance test, not an equality: don't key a set by it (see <see cref="PointComparer"/>).
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative or NaN.</exception>
        public bool IsNear(Point3D other, double tolerance = Constants.NearTolerance) =>
            point.DistanceTo(other) <= NearDistance(tolerance, nameof(tolerance));

        /// <summary>The vector from the origin to this point.</summary>
        public Vector3D ToVector() => new(point.X, point.Y, point.Z);

        /// <summary>The unsigned distance to a plane.</summary>
        public double DistanceTo(Frame3D frame) => frame.Plane3D.DistanceTo(point);

        /// <summary>The distance from a plane, positive on the side its Z direction points to.</summary>
        public double SignedDistanceTo(Frame3D frame) => (point - frame.Origin).Dot(frame.ZDirection);

        /// <summary>The projection of this point onto a plane.</summary>
        public Point3D ProjectToPlane(Frame3D frame)
        {
            Vector3D normal = frame.ZDirection;
            return point - normal * ((point - frame.Origin).Dot(normal) / Math.Pow(normal.Magnitude, 2));
        }

        /// <summary>This point transformed by a matrix: rotated, scaled, sheared and translated as it prescribes.</summary>
        // gp_GTrsf.Transforms applies the general transform directly; converting to a gp_Trsf first
        // would reject every matrix that isn't a similarity
        public Point3D Transformed(GeneralTransform3D transform) => transform * point;

        /// <summary>This point with each component rounded to a number of decimal places.</summary>
        public Point3D Rounded(int digits) => new(Math.Round(point.X, digits), Math.Round(point.Y, digits), Math.Round(point.Z, digits));

        /// <summary>The other point if the two are near (<c>IsNear</c>, within <see cref="Constants.NearTolerance"/>), else null.</summary>
        public Point3D? Intersect(Point3D other) => point.IsNear(other) ? other : null;

        /// <summary>This point if it lies on the axis, else null.</summary>
        public Point3D? Intersect(Axis3D axis) => axis.Intersect(point);

        /// <summary>This point if it lies in the plane, else null.</summary>
        public Point3D? Intersect(Frame3D frame) => frame.Intersect(point);

        /// <summary>This point if it is the placement's position, else null.</summary>
        public Point3D? Intersect(Placement placement) => placement.Intersect(point);

        /// <summary>Where a shape meets this point (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        public ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(point);

        /// <summary>"Point: (X=1, Y=2, Z=3)", with components to six significant figures.</summary>
        public string Describe() => Labelled("Point", point.X, point.Y, point.Z);

        /// <summary>"(x, y, z)" with each component in <paramref name="format"/>, a .NET numeric format ("G6" when null): values within tolerance of zero print as zero.</summary>
        public string Describe(string? format) => Text(point.X, point.Y, point.Z, format);
    }

    extension(Vector3D vector)
    {
        /// <summary>
        /// True if the two vectors differ by at most <paramref name="tolerance"/> (<see cref="Constants.NearTolerance"/>,
        /// 1e-5, by default): the length of their difference, as for two points. A tolerance test, not an equality.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative or NaN.</exception>
        public bool IsNear(Vector3D other, double tolerance = Constants.NearTolerance) =>
            (vector - other).Magnitude <= NearDistance(tolerance, nameof(tolerance));

        /// <summary>The point at this offset from the origin.</summary>
        public Point3D ToPoint() => new(vector.X, vector.Y, vector.Z);

        /// <summary>This vector as a unit direction.</summary>
        /// <exception cref="Exception">The vector has zero length (the kernel's construction error).</exception>
        public Direction3D ToDirection() => new(vector.X, vector.Y, vector.Z);

        /// <summary>The projection of this vector onto the line through the origin along <paramref name="line"/>.</summary>
        public Vector3D ProjectToLine(Vector3D line)
        {
            double length = line.Magnitude;
            return line * (vector.Dot(line) / (length * length));
        }

        /// <summary>
        /// This vector transformed by a matrix as a vector is, as the kernel's <c>Vector3D.Transformed</c>: turned, scaled
        /// and sheared, not translated (a vector has no position). Before 0.11 (as <c>Transform</c>) it was moved as the
        /// point at its tip, translation and all, unless <c>isDirection</c>; a point is moved with <c>Point3D</c>'s.
        /// </summary>
        /// <param name="transform">Any affine transformation.</param>
        public Vector3D Transformed(GeneralTransform3D transform)
        {
            // The translation removed by subtracting where the origin lands
            var tip = transform * vector.ToPoint();
            var origin = transform * Point3D.Origin;
            return tip.ToVector() - origin.ToVector();
        }

        /// <summary>This vector with each component rounded to a number of decimal places.</summary>
        public Vector3D Rounded(int digits) => new(Math.Round(vector.X, digits), Math.Round(vector.Y, digits), Math.Round(vector.Z, digits));

        /// <summary>"Vector: (X=1, Y=2, Z=3)", with components to six significant figures.</summary>
        public string Describe() => Labelled("Vector", vector.X, vector.Y, vector.Z);

        /// <summary>"(x, y, z)" with each component in <paramref name="format"/>, a .NET numeric format ("G6" when null): values within tolerance of zero print as zero.</summary>
        public string Describe(string? format) => Text(vector.X, vector.Y, vector.Z, format);
    }

    extension(Direction3D direction)
    {
        /// <summary>
        /// True if the angle between the two directions is at most <paramref name="tolerance"/>; null (the default) for
        /// <see cref="Constants.NearAngularTolerance"/>, 1e-5 radians. Opposite directions aren't near (the kernel's
        /// <c>IsParallel</c> takes either sense). A tolerance test, not an equality.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative.</exception>
        public bool IsNear(Direction3D other, Angle? tolerance = null) =>
            direction.IsEqual(other, NearAngle(tolerance, nameof(tolerance)));

        /// <summary>This direction made again from its components, normalised once more, as build123d's <c>gp_Dir(*v)</c> does.</summary>
        public Direction3D ToDirection() => new(direction.X, direction.Y, direction.Z);

        /// <summary>The dot product with a vector.</summary>
        public double Dot(Vector3D other) => direction.ToVector().Dot(other);

        /// <summary>"Direction: (X=1, Y=0, Z=0)", with components to six significant figures.</summary>
        public string Describe() => Labelled("Direction", direction.X, direction.Y, direction.Z);

        /// <summary>"(x, y, z)" with each component in <paramref name="format"/>, a .NET numeric format ("G6" when null): values within tolerance of zero print as zero.</summary>
        public string Describe(string? format) => Text(direction.X, direction.Y, direction.Z, format);
    }
}

/// <summary>
/// Points compared for sets and keys, with their components rounded to five decimal places: an equality, with a hash that
/// agrees. It isn't <c>IsNear</c>, a tolerance test that can't key a set (decision 53002): two points 1e-9 apart either
/// side of a rounding boundary are different here, though near, and two 9e-6 apart along each axis (1.6e-5 in all) may
/// be the same here, though not near.
/// </summary>
public sealed class PointComparer : IEqualityComparer<Point3D>
{
    /// <summary>The one instance: it holds no state.</summary>
    public static PointComparer Rounded { get; } = new();

    /// <inheritdoc/>
    public bool Equals(Point3D a, Point3D b) => a.Key == b.Key;

    /// <inheritdoc/>
    public int GetHashCode(Point3D p) => p.Key.GetHashCode();
}
