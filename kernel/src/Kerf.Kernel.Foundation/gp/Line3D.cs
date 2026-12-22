// Port of: src/FoundationClasses/TKMath/gp/gp_Lin.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Lin.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;

namespace Kerf.Geometry;

/// <summary>An infinite line in 3D space, positioned by an axis (a location and a unit direction).</summary>
/// <remarks><c>new Line3D()</c> is the Z axis, as in OCCT; <c>default(Line3D)</c> is not valid.</remarks>
public readonly partial struct Line3D : IEquatable<Line3D>
{
    private readonly Axis3D _pos;

    /// <summary>The Z axis.</summary>
    public Line3D() => _pos = new Axis3D();

    /// <summary>The line along <paramref name="axis"/>.</summary>
    public Line3D(in Axis3D axis) => _pos = axis;

    /// <summary>The line through <paramref name="point"/> along <paramref name="direction"/>.</summary>
    public Line3D(in Point3D point, in Direction3D direction) => _pos = new Axis3D(point, direction);

    // Copies

    /// <summary>A copy with this direction, through the same point.</summary>
    public readonly Line3D WithDirection(in Direction3D direction)
    {
        Axis3D pos = _pos;
        pos = pos.WithDirection(direction);
        return new Line3D(pos);
    }

    /// <summary>A copy through <paramref name="point"/>, with the same direction.</summary>
    public readonly Line3D WithOrigin(in Point3D point)
    {
        Axis3D pos = _pos;
        pos = pos.WithOrigin(point);
        return new Line3D(pos);
    }

    /// <summary>A copy positioned by <paramref name="axis"/>.</summary>
    public readonly Line3D WithAxis(in Axis3D axis) => new(axis);

    // Queries

    /// <summary>The same line, running the other way.</summary>
    public readonly Line3D Reversed()
    {
        Axis3D pos = _pos;
        pos = pos.Reversed();
        return new Line3D(pos);
    }

    /// <summary>The unit direction.</summary>
    public readonly Direction3D Direction => _pos.Direction;

    /// <summary>The point the line is positioned by, where its parameter is 0.</summary>
    public readonly Point3D Origin => _pos.Origin;

    /// <summary>The axis the line is positioned by, which gives its location and sense.</summary>
    public readonly Axis3D Axis => _pos;

    /// <summary>The angle between the directions of the two lines, from 0° to 180°.</summary>
    public readonly Angle AngleTo(in Line3D other) => _pos.Direction.AngleTo(other._pos.Direction);

    /// <summary><see cref="AngleTo"/> as a number of radians, for the engine's own calls.</summary>
    internal readonly double AngleRadiansTo(in Line3D other) => _pos.Direction.AngleRadiansTo(other._pos.Direction);

    /// <summary>True when <paramref name="point"/> is within <paramref name="linearTolerance"/> of it.</summary>
    public readonly bool Contains(in Point3D point, double linearTolerance) => DistanceTo(point) <= linearTolerance;

    /// <summary>The distance from <paramref name="point"/> to the nearest point of the line.</summary>
    public readonly double DistanceTo(in Point3D point)
    {
        Xyz coord = point.XYZ();
        coord.Subtract((_pos.Origin).XYZ());
        coord.Cross((_pos.Direction).XYZ());
        return coord.Modulus();
    }

    /// <summary>The minimum distance between the two lines.</summary>
    public readonly double DistanceTo(in Line3D other)
    {
        if (_pos.IsParallel(other._pos, Constants.Resolution()))
        {
            return other.DistanceTo(_pos.Origin);
        }
        else
        {
            Direction3D dir = _pos.Direction.Cross(other._pos.Direction);
            return Math.Abs(new Vector3D(_pos.Origin, other._pos.Origin).Dot(new Vector3D(dir)));
        }
    }

    /// <summary>The square of the distance, without the square root where it can be avoided.</summary>
    public readonly double DistanceSquaredTo(in Point3D point)
    {
        Point3D loc = _pos.Origin;
        Vector3D v = new(point.X - loc.X, point.Y - loc.Y, point.Z - loc.Z);
        v = v.Cross(new Vector3D(_pos.Direction));
        return v.MagnitudeSquared;
    }

    /// <summary>The square of the minimum distance between the lines.</summary>
    public readonly double DistanceSquaredTo(in Line3D other)
    {
        double d = DistanceTo(other);
        return d * d;
    }

    /// <summary>The line through <paramref name="point"/> normal to this line and intersecting it.</summary>
    /// <exception cref="ArgumentException"><paramref name="point"/> is on this line.</exception>
    public readonly Line3D PerpendicularThrough(in Point3D point)
    {
        Point3D loc = _pos.Origin;
        Direction3D v = new(point.X - loc.X, point.Y - loc.Y, point.Z - loc.Z);
        v = _pos.Direction.CrossOfCross(v, _pos.Direction);
        return new Line3D(point, v);
    }

    /// <summary>The central symmetry through <paramref name="point"/>.</summary>
    public readonly Line3D Mirrored(in Point3D point)
    {
        Axis3D pos = _pos;
        pos = pos.Mirrored(point);
        return new Line3D(pos);
    }

    /// <summary>The half-turn about <paramref name="axis"/>.</summary>
    public readonly Line3D Mirrored(in Axis3D axis)
    {
        Axis3D pos = _pos;
        pos = pos.Mirrored(axis);
        return new Line3D(pos);
    }

    /// <summary>The reflection in the XY plane of <paramref name="frame"/>.</summary>
    public readonly Line3D Mirrored(in Frame3D frame)
    {
        Axis3D pos = _pos;
        pos = pos.Mirrored(frame);
        return new Line3D(pos);
    }

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/>, anticlockwise looking against the axis's direction.</summary>
    public readonly Line3D Rotated(in Axis3D axis, Angle angle)
        => Rotated(axis, angle.Radians);

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/> radians, anticlockwise looking against the axis's direction.</summary>
    internal readonly Line3D Rotated(in Axis3D axis, double angle)
    {
        Axis3D pos = _pos;
        pos = pos.Rotated(axis, angle);
        return new Line3D(pos);
    }

    /// <summary>The location scaled about <paramref name="center"/> by <paramref name="factor"/>. The direction stays, unless a negative factor reverses it.</summary>
    public readonly Line3D Scaled(double factor, in Point3D center)
    {
        Axis3D pos = _pos;
        pos = pos.Scaled(factor, center);
        return new Line3D(pos);
    }

    /// <summary>The image under <paramref name="transform"/>. The direction is transformed as a direction, so it stays a unit vector.</summary>
    public readonly Line3D Transformed(in Transform3D transform)
    {
        Axis3D pos = _pos;
        pos = pos.Transformed(transform);
        return new Line3D(pos);
    }

    /// <summary>Moved by <paramref name="vector"/>.</summary>
    public readonly Line3D Translated(in Vector3D vector)
    {
        Axis3D pos = _pos;
        pos = pos.Translated(vector);
        return new Line3D(pos);
    }

    /// <summary>Moved by the vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public readonly Line3D Translated(in Point3D point1, in Point3D point2)
    {
        Axis3D pos = _pos;
        pos = pos.Translated(new Vector3D(point1, point2));
        return new Line3D(pos);
    }

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Line3D other) => _pos.Equals(other._pos);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Line3D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Line3D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => _pos.GetHashCode();

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Line3D left, in Line3D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Line3D left, in Line3D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => $"Line3D({_pos.Origin}, {_pos.Direction})";
}
