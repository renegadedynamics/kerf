namespace Kerf.Modeling;

/// <summary>
/// build123d's conveniences on the kernel's <see cref="Point3D"/>, <see cref="Vector3D"/> and <see cref="Direction3D"/>,
/// which took the place of the layer's <c>Vector</c>: a position is a point, an offset a vector, a unit direction that
/// came from the kernel a direction.
/// </summary>
/// <remarks>
/// <c>==</c> on the kernel's values is exact. <c>IsNear</c> is what the layer's <c>Vector</c> called equal: the
/// components rounded to five decimal places. <see cref="PointComparer"/> is the same for sets.
/// </remarks>
public static class PointExtensions
{
    internal static (double, double, double) KeyOf(double x, double y, double z) => (GeomKey.Round(x), GeomKey.Round(y), GeomKey.Round(z));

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

        /// <summary>The same point to within five decimal places: each component rounded, then compared.</summary>
        public bool IsNear(Point3D other) => point.Key == other.Key;

        /// <summary>The vector from the origin to this point.</summary>
        public Vector3D ToVector() => new(point.X, point.Y, point.Z);

        /// <summary>The centre of a point is the point itself, as for shapes.</summary>
        public Point3D Center() => point;

        /// <summary>The unsigned distance to a plane.</summary>
        public double DistanceTo(Plane plane) => plane.Pln.DistanceTo(point);

        /// <summary>The distance from a plane, positive on the side its Z direction points to.</summary>
        public double SignedDistanceTo(Plane plane) => (point - plane.Origin).Dot(plane.ZDirection);

        /// <summary>The projection of this point onto a plane.</summary>
        public Point3D ProjectToPlane(Plane plane)
        {
            Vector3D normal = plane.ZDirection;
            return point - normal * ((point - plane.Origin).Dot(normal) / Math.Pow(normal.Magnitude, 2));
        }

        /// <summary>This point transformed by a matrix: rotated, scaled, sheared and translated as it prescribes.</summary>
        // gp_GTrsf.Transforms applies the general transform directly; converting to a gp_Trsf first
        // would reject every matrix that isn't a similarity
        public Point3D Transformed(GeneralTransform3D transform) => transform * point;

        /// <summary>This point with each component rounded to a number of decimal places.</summary>
        public Point3D Rounded(int digits) => new(Math.Round(point.X, digits), Math.Round(point.Y, digits), Math.Round(point.Z, digits));

        /// <summary>The other point if the two are near (<c>IsNear</c>), else null.</summary>
        public Point3D? Intersect(Point3D other) => point.IsNear(other) ? other : null;

        /// <summary>This point if it lies on the axis, else null.</summary>
        public Point3D? Intersect(Axis axis) => axis.Intersect(point);

        /// <summary>This point if it lies in the plane, else null.</summary>
        public Point3D? Intersect(Plane plane) => plane.Intersect(point);

        /// <summary>This point if it is the location's position, else null.</summary>
        public Point3D? Intersect(Location location) => location.Intersect(point);

        /// <summary>Where a shape meets this point (the shape's <c>Intersect</c>), empty if nowhere.</summary>
        public ShapeList<Shape> Intersect(Shape shape) => shape.Intersect(point);

        /// <summary>"Point: (X=1, Y=2, Z=3)", with components to six significant figures.</summary>
        public string Describe() => Labelled("Point", point.X, point.Y, point.Z);

        /// <summary>"(x, y, z)" with each component in <paramref name="format"/>, a .NET numeric format ("G6" when null): values within tolerance of zero print as zero.</summary>
        public string Describe(string? format) => Text(point.X, point.Y, point.Z, format);
    }

    extension(Vector3D vector)
    {
        internal (double, double, double) Key => KeyOf(vector.X, vector.Y, vector.Z);

        /// <summary>The same vector to within five decimal places: each component rounded, then compared.</summary>
        public bool IsNear(Vector3D other) => vector.Key == other.Key;

        /// <summary>The point at this offset from the origin.</summary>
        public Point3D ToPoint() => new(vector.X, vector.Y, vector.Z);

        /// <summary>This vector as a unit direction.</summary>
        /// <exception cref="Exception">The vector has zero length (the kernel's construction error).</exception>
        public Direction3D ToDirection() => new(vector.X, vector.Y, vector.Z);

        /// <summary>The cross product. The kernel's <c>Crossed</c> and <c>^</c> are the same; this one reads like a direction's.</summary>
        public Vector3D Cross(Vector3D other) => vector.Cross(other);

        /// <summary>The unsigned angle to another vector, in degrees.</summary>
        /// <remarks>Interim (unit R1): degrees as a <c>double</c>, named so that the kernel's radians can't be mistaken for them. The <c>Angle</c> unit that follows R1 replaces it, as every angle in both layers becomes an <c>Angle</c>.</remarks>
        public double AngleInDegreesTo(Vector3D other) => vector.AngleTo(other) * Constants.RadToDeg;

        /// <summary>
        /// The signed angle to another vector, in degrees, positive when the turn is anticlockwise seen from
        /// the tip of <paramref name="normal"/> (default -Z).
        /// </summary>
        /// <remarks>Interim (unit R1): degrees as a <c>double</c>, named so that the kernel's radians can't be mistaken for them. The <c>Angle</c> unit that follows R1 replaces it, as every angle in both layers becomes an <c>Angle</c>.</remarks>
        public double SignedAngleInDegreesTo(Vector3D other, Vector3D? normal = null) =>
            vector.SignedAngleTo(other, normal ?? new Vector3D(0, 0, -1)) * Constants.RadToDeg;

        /// <summary>The projection of this vector onto the line through the origin along <paramref name="line"/>.</summary>
        public Vector3D ProjectToLine(Vector3D line)
        {
            double length = line.Magnitude;
            return line * (vector.Dot(line) / (length * length));
        }

        /// <summary>This vector rotated by an angle in degrees about an axis's direction (its position doesn't matter to a vector).</summary>
        public Vector3D Rotated(Axis axis, double angle) => vector.Rotated(axis.ToAxis3D(), angle * Constants.DegToRad);

        /// <summary>This vector transformed by a matrix as the point at its tip would be, or, as a direction, turned but not translated and returned with unit length.</summary>
        /// <param name="transform">Any affine transformation.</param>
        /// <param name="isDirection">Treat this as a direction: turned but not translated, and returned with unit length.</param>
        public Vector3D Transformed(GeneralTransform3D transform, bool isDirection = false)
        {
            var coords = transform * vector.ToPoint();
            if (!isDirection)
                return coords.ToVector();

            // A direction has no position: remove the translation by subtracting where the origin lands
            var origin = transform * Point3D.Origin;
            return (coords.ToVector() - origin.ToVector()).Normalized();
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
        internal (double, double, double) Key => KeyOf(direction.X, direction.Y, direction.Z);

        /// <summary>The same direction to within five decimal places: each component rounded, then compared.</summary>
        public bool IsNear(Direction3D other) => direction.Key == other.Key;


        /// <summary>This direction made again from its components, normalised once more, as build123d's <c>gp_Dir(*v)</c> does.</summary>
        public Direction3D ToDirection() => new(direction.X, direction.Y, direction.Z);

        /// <summary>The dot product with a vector.</summary>
        public double Dot(Vector3D other) => direction.ToVector().Dot(other);

        /// <summary>The cross product, as a vector: not normalised, unlike the kernel's <c>Crossed</c>, which refuses parallel directions.</summary>
        public Vector3D Cross(Vector3D other) => direction.ToVector().Cross(other);

        /// <summary>The unsigned angle to a vector, in degrees.</summary>
        /// <remarks>Interim (unit R1): degrees as a <c>double</c>, named so that the kernel's radians can't be mistaken for them. The <c>Angle</c> unit that follows R1 replaces it, as every angle in both layers becomes an <c>Angle</c>.</remarks>
        public double AngleInDegreesTo(Vector3D other) => direction.ToVector().AngleInDegreesTo(other);

        /// <summary>The signed angle to a vector, in degrees, positive when the turn is anticlockwise seen from the tip of <paramref name="normal"/> (default -Z).</summary>
        /// <remarks>Interim (unit R1): degrees as a <c>double</c>, named so that the kernel's radians can't be mistaken for them. The <c>Angle</c> unit that follows R1 replaces it, as every angle in both layers becomes an <c>Angle</c>.</remarks>
        public double SignedAngleInDegreesTo(Vector3D other, Vector3D? normal = null) => direction.ToVector().SignedAngleInDegreesTo(other, normal);

        /// <summary>"Direction: (X=1, Y=0, Z=0)", with components to six significant figures.</summary>
        public string Describe() => Labelled("Direction", direction.X, direction.Y, direction.Z);

        /// <summary>"(x, y, z)" with each component in <paramref name="format"/>, a .NET numeric format ("G6" when null): values within tolerance of zero print as zero.</summary>
        public string Describe(string? format) => Text(direction.X, direction.Y, direction.Z, format);
    }
}

/// <summary>Points compared as <c>IsNear</c> does, for sets: components rounded to five decimal places.</summary>
public sealed class PointComparer : IEqualityComparer<Point3D>
{
    /// <summary>The one instance: it holds no state.</summary>
    public static PointComparer Near { get; } = new();

    /// <inheritdoc/>
    public bool Equals(Point3D a, Point3D b) => a.IsNear(b);

    /// <inheritdoc/>
    public int GetHashCode(Point3D p) => p.Key.GetHashCode();
}
