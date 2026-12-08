// Port of: src/FoundationClasses/TKMath/gp/gp_Cone.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Cone.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Engine.Geometry;

namespace Kerf.Geometry;

/// <summary>
/// An infinite conical surface, defined by its semi-angle and its reference radius (the radius in the plane of
/// its coordinate system), and positioned by a coordinate system whose main axis is the cone's axis. It is
/// parameterised by <c>P(U, V) = O + (R + V * sin(Ang)) * (cos(U) * XDir + sin(U) * YDir) + V * cos(Ang) * ZDir</c>.
/// </summary>
/// <remarks>
/// <c>new Cone3D()</c> is OCCT's indefinite cone (reference radius <c>double.MaxValue</c>, semi-angle
/// PI/4); <c>default(Cone3D)</c> is not valid.
/// </remarks>
public readonly partial struct Cone3D : IEquatable<Cone3D>
{
    private readonly CoordinateSystem _pos;
    private readonly double _radius;
    private readonly double _semiAngle;

    /// <summary>An indefinite cone: a reference radius of <c>double.MaxValue</c> and a semi-angle of PI/4.</summary>
    public Cone3D()
    {
        _pos = new CoordinateSystem();
        _radius = RealLast();
        _semiAngle = M_PI * 0.25;
    }

    /// <exception cref="ArgumentException">
    /// <paramref name="radius"/> is negative, or |<paramref name="angle"/>| is not in (Resolution, 90° − Resolution) (the resolution in radians).
    /// </exception>
    public Cone3D(in CoordinateSystem coordinateSystem, Angle angle, double radius)
        : this(coordinateSystem, angle.Radians, radius)
    {
    }

    /// <exception cref="ArgumentException">
    /// <paramref name="radius"/> is negative, or |<paramref name="angle"/>| is not in (Resolution, PI/2 - Resolution).
    /// </exception>
    internal Cone3D(in CoordinateSystem coordinateSystem, double angle, double radius)
    {
        _pos = coordinateSystem;
        _radius = radius;
        _semiAngle = angle;
        double absAng = angle < 0.0 ? -angle : angle;
        Refusal.ArgumentIf(!(radius >= 0.0) || double.IsNaN(absAng) || absAng <= Constants.Resolution()
                                            || M_PI * 0.5 - absAng <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Cone() - invalid construction parameters");
    }

    // Copies

    /// <summary>A copy whose main axis is <paramref name="axis"/>. The old X direction is projected on to the new XY plane; if it is parallel to the axis, the old directions swap roles instead.</summary>
    public readonly Cone3D WithAxis(in Axis3D axis)
    {
        CoordinateSystem pos = _pos;
        pos = pos.WithAxis(axis);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>A copy moved so that its origin is <paramref name="origin"/>; its directions stay.</summary>
    public readonly Cone3D WithOrigin(in Point3D origin)
    {
        CoordinateSystem pos = _pos;
        pos = pos.WithOrigin(origin);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>A copy positioned by <paramref name="coordinateSystem"/>, keeping its size.</summary>
    public readonly Cone3D WithCoordinateSystem(in CoordinateSystem coordinateSystem)
    {
        CoordinateSystem pos = _pos;
        pos = coordinateSystem;
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>A copy with this reference radius.</summary>
    /// <exception cref="ArgumentException"><paramref name="radius"/> is negative.</exception>
    public readonly Cone3D WithRadius(double radius)
    {
        double newRadius = _radius;
        Refusal.ArgumentIf(!(radius >= 0.0), FailureKind.ConstructionError, "gp_Cone::SetRadius() - radius should be positive number");
        newRadius = radius;
        return new Cone3D(_pos, _semiAngle, newRadius);
    }

    /// <summary>A copy with this semi-angle.</summary>
    /// <exception cref="ArgumentException">|<paramref name="angle"/>| is not between the resolution and 90°.</exception>
    public readonly Cone3D WithSemiAngle(Angle angle)
        => WithSemiAngle(angle.Radians);

    /// <summary>A copy with this semi-angle, in radians.</summary>
    /// <exception cref="ArgumentException">|<paramref name="angle"/>| is not between the resolution and PI/2.</exception>
    internal readonly Cone3D WithSemiAngle(double angle)
    {
        double semiAngle = _semiAngle;
        Refusal.ArgumentIf(Math.Abs(angle) <= Constants.Resolution()
                                            || M_PI * 0.5 - Math.Abs(angle) <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Cone::SetSemiAngle() - invalid angle range");
        semiAngle = angle;
        return new Cone3D(_pos, semiAngle, _radius);
    }

    /// <summary>The same surface with U running the other way: the Y direction reverses, which flips the coordinate system's handedness.</summary>
    public readonly Cone3D UReversed()
    {
        CoordinateSystem pos = _pos;
        pos = pos.YReversed();
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>The same surface with V running the other way: the main direction reverses and the semi-angle changes sign.</summary>
    public readonly Cone3D VReversed()
    {
        CoordinateSystem pos = _pos;
        double semiAngle = _semiAngle;
        pos = pos.ZReversed();
        semiAngle = -semiAngle;
        return new Cone3D(pos, semiAngle, _radius);
    }

    // Queries

    /// <summary>The apex of the cone, on the negative side of the main axis when the semi-angle is positive.</summary>
    public readonly Point3D Apex
    {
        get
        {
            Xyz coord = _pos.ZDirection.XYZ();
            coord.Multiply(-_radius / Math.Tan(_semiAngle));
            coord.Add(_pos.Origin.XYZ());
            return new Point3D(coord);
        }
    }

    /// <summary>True when the coordinate system is right-handed.</summary>
    public readonly bool IsRightHanded => _pos.IsRightHanded;

    /// <summary>The symmetry axis.</summary>
    public readonly Axis3D Axis => _pos.Axis;

    /// <summary>
    /// The coefficients of the implicit equation in the global system:
    /// <c>A1.X^2 + A2.Y^2 + A3.Z^2 + 2.(B1.X.Y + B2.X.Z + B3.Y.Z) + 2.(C1.X + C2.Y + C3.Z) + D = 0</c>.
    /// </summary>
    public readonly void Coefficients(out double a1, out double a2, out double a3,
                                      out double b1, out double b2, out double b3,
                                      out double c1, out double c2, out double c3,
                                      out double d)
    {
        // Dans le repere du cone :
        // X**2 + Y**2 - (radius + Z * std::tan(semiAngle))**2 = 0.0
        Transform3D t = new Transform3D().WithChangeOfCoordinates(_pos);
        double kAng = Math.Tan(_semiAngle);
        double t11 = t.Value(1, 1);
        double t12 = t.Value(1, 2);
        double t13 = t.Value(1, 3);
        double t14 = t.Value(1, 4);
        double t21 = t.Value(2, 1);
        double t22 = t.Value(2, 2);
        double t23 = t.Value(2, 3);
        double t24 = t.Value(2, 4);
        double t31 = t.Value(3, 1) * kAng;
        double t32 = t.Value(3, 2) * kAng;
        double t33 = t.Value(3, 3) * kAng;
        double t34 = t.Value(3, 4) * kAng;
        a1 = t11 * t11 + t21 * t21 - t31 * t31;
        a2 = t12 * t12 + t22 * t22 - t32 * t32;
        a3 = t13 * t13 + t23 * t23 - t33 * t33;
        b1 = t11 * t12 + t21 * t22 - t31 * t32;
        b2 = t11 * t13 + t21 * t23 - t31 * t33;
        b3 = t12 * t13 + t22 * t23 - t32 * t33;
        c1 = t11 * t14 + t21 * t24 - t31 * (_radius + t34);
        c2 = t12 * t14 + t22 * t24 - t32 * (_radius + t34);
        c3 = t13 * t14 + t23 * t24 - t33 * (_radius + t34);
        d = t14 * t14 + t24 * t24 - _radius * _radius - t34 * t34 - 2.0 * _radius * t34;
    }

    /// <summary>The origin, the centre of the circle of reference radius.</summary>
    public readonly Point3D Origin => _pos.Origin;

    /// <summary>The coordinate system the surface is positioned by.</summary>
    public readonly CoordinateSystem CoordinateSystem => _pos;

    /// <summary>The radius of the cone in the plane of its coordinate system.</summary>
    public readonly double ReferenceRadius => _radius;

    /// <summary>The half-angle at the apex, between −90° and 90°, never 0.</summary>
    public readonly Angle SemiAngle => Angle.FromRadians(_semiAngle);

    /// <summary>The axis through the origin along the X direction: where the angular parameter is 0.</summary>
    public readonly Axis3D XAxis => new(_pos.Origin, _pos.XDirection);

    /// <summary>The axis through the origin along the Y direction: where the angular parameter is PI/2.</summary>
    public readonly Axis3D YAxis => new(_pos.Origin, _pos.YDirection);

    /// <summary>The central symmetry through <paramref name="point"/>.</summary>
    public readonly Cone3D Mirrored(in Point3D point)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(point);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>The half-turn about <paramref name="axis"/>.</summary>
    public readonly Cone3D Mirrored(in Axis3D axis)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(axis);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>The reflection in the XY plane of <paramref name="frame"/>.</summary>
    public readonly Cone3D Mirrored(in Frame3D frame)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(frame);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/>, anticlockwise looking against the axis's direction.</summary>
    public readonly Cone3D Rotated(in Axis3D axis, Angle angle)
        => Rotated(axis, angle.Radians);

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/> radians, anticlockwise looking against the axis's direction.</summary>
    internal readonly Cone3D Rotated(in Axis3D axis, double angle)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Rotated(axis, angle);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>Scaled about <paramref name="center"/> by <paramref name="factor"/>: the reference radius is multiplied by |factor|, and the semi-angle stays.</summary>
    public readonly Cone3D Scaled(double factor, in Point3D center)
    {
        CoordinateSystem pos = _pos;
        double radius = _radius;
        pos = pos.Scaled(factor, center);
        radius *= factor;
        if (radius < 0)
        {
            radius = -radius;
        }

        return new Cone3D(pos, _semiAngle, radius);
    }

    /// <summary>The image under <paramref name="transform"/>: the reference radius is multiplied by |ScaleFactor|, and the semi-angle stays.</summary>
    public readonly Cone3D Transformed(in Transform3D transform)
    {
        CoordinateSystem pos = _pos;
        double radius = _radius;
        pos = pos.Transformed(transform);
        radius *= transform.ScaleFactor;
        if (radius < 0)
        {
            radius = -radius;
        }

        return new Cone3D(pos, _semiAngle, radius);
    }

    /// <summary>Moved by <paramref name="vector"/>.</summary>
    public readonly Cone3D Translated(in Vector3D vector)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Translated(vector);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>Moved by the vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public readonly Cone3D Translated(in Point3D point1, in Point3D point2)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Translated(point1, point2);
        return new Cone3D(pos, _semiAngle, _radius);
    }

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Cone3D other)
        => _pos.Equals(other._pos) && _radius.Equals(other._radius) && _semiAngle.Equals(other._semiAngle);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Cone3D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Cone3D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => HashCode.Combine(_pos, _radius, _semiAngle);

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Cone3D left, in Cone3D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Cone3D left, in Cone3D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => FormattableString.Invariant($"Cone3D({_pos}, {_semiAngle:R}, {_radius:R})");
}
