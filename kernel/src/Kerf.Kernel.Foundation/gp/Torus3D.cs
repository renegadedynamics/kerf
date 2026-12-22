// Port of: src/FoundationClasses/TKMath/gp/gp_Torus.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Torus.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Engine.Geometry;

namespace Kerf.Geometry;

/// <summary>
/// A torus, defined by its major and minor radii and positioned by a coordinate system whose origin is the
/// centre: the surface is swept by a circle of the minor radius, in the plane (origin, X direction, main
/// direction) and centred on the X axis at the major radius, rotating about the main direction.
/// </summary>
/// <remarks>
/// <c>new Torus3D()</c> is OCCT's indefinite torus (major radius <c>double.MaxValue</c>, minor radius
/// <c>2.2e-308</c>); <c>default(Torus3D)</c> is not valid.
/// </remarks>
public readonly partial struct Torus3D : IEquatable<Torus3D>
{
    private readonly CoordinateSystem _pos;
    private readonly double _majorRadius;
    private readonly double _minorRadius;

    /// <summary>An indefinite torus, major radius <c>double.MaxValue</c> and minor radius next to zero, not a useful value until given real ones.</summary>
    public Torus3D()
    {
        _pos = new CoordinateSystem();
        _majorRadius = RealLast();
        _minorRadius = RealSmall();
    }

    /// <remarks>A torus with both radii 0 is allowed.</remarks>
    /// <exception cref="ArgumentException">A radius is negative.</exception>
    public Torus3D(in CoordinateSystem coordinateSystem, double majorRadius, double minorRadius)
    {
        _pos = coordinateSystem;
        _majorRadius = majorRadius;
        _minorRadius = minorRadius;
        Refusal.ArgumentIf(!(minorRadius >= 0.0) || !(majorRadius >= 0.0), FailureKind.ConstructionError, "gp_Torus() - invalid construction parameters");
    }

    // Copies

    /// <summary>A copy whose main axis is <paramref name="axis"/>. The old X direction is projected on to the new XY plane; if it is parallel to the axis, the old directions swap roles instead.</summary>
    public readonly Torus3D WithAxis(in Axis3D axis)
    {
        CoordinateSystem pos = _pos;
        pos = pos.WithAxis(axis);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>A copy moved so that its centre is <paramref name="origin"/>; its directions stay.</summary>
    public readonly Torus3D WithOrigin(in Point3D origin)
    {
        CoordinateSystem pos = _pos;
        pos = pos.WithOrigin(origin);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>A copy with this major radius.</summary>
    /// <exception cref="ArgumentException"><paramref name="majorRadius"/> is not greater than the minor radius.</exception>
    public readonly Torus3D WithMajorRadius(double majorRadius)
    {
        double newMajorRadius = _majorRadius;
        Refusal.ArgumentIf(majorRadius - _minorRadius <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Torus::SetMajorRadius() - invalid input parameters");
        newMajorRadius = majorRadius;
        return new Torus3D(_pos, newMajorRadius, _minorRadius);
    }

    /// <summary>A copy with this minor radius.</summary>
    /// <exception cref="ArgumentException"><paramref name="minorRadius"/> is negative, or not less than the major radius.</exception>
    public readonly Torus3D WithMinorRadius(double minorRadius)
    {
        double newMinorRadius = _minorRadius;
        Refusal.ArgumentIf(!(minorRadius >= 0.0)
                                            || _majorRadius - minorRadius <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Torus::SetMinorRadius() - invalid input parameters");
        newMinorRadius = minorRadius;
        return new Torus3D(_pos, _majorRadius, newMinorRadius);
    }

    /// <summary>A copy positioned by <paramref name="coordinateSystem"/>, keeping its size.</summary>
    public readonly Torus3D WithCoordinateSystem(in CoordinateSystem coordinateSystem)
    {
        CoordinateSystem pos = _pos;
        pos = coordinateSystem;
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>The same surface with U running the other way: the Y direction reverses, which flips the coordinate system's handedness.</summary>
    public readonly Torus3D UReversed()
    {
        CoordinateSystem pos = _pos;
        pos = pos.YReversed();
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>The same surface with V running the other way: the main direction reverses, which flips the coordinate system's handedness.</summary>
    public readonly Torus3D VReversed()
    {
        CoordinateSystem pos = _pos;
        pos = pos.ZReversed();
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    // Queries

    /// <summary>The surface area.</summary>
    public readonly double Area => 4.0 * M_PI * M_PI * _minorRadius * _majorRadius;

    /// <summary>True when the coordinate system is right-handed.</summary>
    public readonly bool IsRightHanded => _pos.IsRightHanded;

    /// <summary>The symmetry axis.</summary>
    public readonly Axis3D Axis => _pos.Axis;

    /// <summary>
    /// The 35 coefficients of the implicit quartic equation in the global system, in OCCT's order:
    /// X^4, Y^4, Z^4, X^3.Y, X^3.Z, Y^3.X, Y^3.Z, Z^3.X, Z^3.Y, X^2.Y^2, X^2.Z^2, Y^2.Z^2, X^2.Y.Z, X.Y^2.Z,
    /// X.Y.Z^2, X^3, Y^3, Z^3, X^2.Y, X^2.Z, Y^2.X, Y^2.Z, Z^2.X, Z^2.Y, X.Y.Z, X^2, Y^2, Z^2, X.Y, X.Z, Y.Z,
    /// X, Y, Z, 1.
    /// </summary>
    /// <remarks>
    /// OCCT fills an <c>NCollection_Array1</c> from its lower bound; the port fills a span from index 0, so
    /// OCCT's <c>Coef(Lower() + i)</c> is <c>theCoef[i]</c>.
    /// </remarks>
    /// <exception cref="ArgumentException"><paramref name="coefficients"/> has fewer than 35 elements.</exception>
    public readonly void Coefficients(Span<double> coefficients)
    {
        //  R = majorRadius;
        //  r = minorRadius.
        //  X = (R + r*cos(V))*cos(U)
        //  Y = (R + r*cos(V))*sin(U)
        //  Z = r*sin(V)
        // Therefore,
        //   4*R*R*(r*r - Z*Z) = (X*X + Y*Y + Z*Z - R*R - r*r)^2
        // Or
        //   X^4+Y^4+Z^4+
        //   2*((X*Y)^2+(X*Z)^2+(Y*Z)^2)-
        //   2*(R^2+r^2)*(X^2+Y^2)+
        //   2*(R^2-r^2)*Z^2+(R^2-r^2)^2 = 0.0
        const int lowIndex = 0;
        Refusal.ArgumentIf(coefficients.Length < 35, FailureKind.DimensionError, "gp_Torus::theCoefficients(): Dimension mismatch");

        Transform3D tr = new Transform3D().WithChangeOfCoordinates(_pos);
        double t11 = tr.Value(1, 1);
        double t12 = tr.Value(1, 2);
        double t13 = tr.Value(1, 3);
        double t14 = tr.Value(1, 4);
        double t21 = tr.Value(2, 1);
        double t22 = tr.Value(2, 2);
        double t23 = tr.Value(2, 3);
        double t24 = tr.Value(2, 4);
        double t31 = tr.Value(3, 1);
        double t32 = tr.Value(3, 2);
        double t33 = tr.Value(3, 3);
        double t34 = tr.Value(3, 4);

        double tcol1sq = t11 * t11 + t21 * t21 + t31 * t31;
        double tcol2sq = t12 * t12 + t22 * t22 + t32 * t32;
        double tcol3sq = t13 * t13 + t23 * t23 + t33 * t33;
        double tcol4sq = t14 * t14 + t24 * t24 + t34 * t34;
        double tcol1Tcol2 = t11 * t12 + t21 * t22 + t31 * t32;
        double tcol1Tcol3 = t11 * t13 + t21 * t23 + t31 * t33;
        double tcol2Tcol3 = t12 * t13 + t22 * t23 + t32 * t33;
        double tcol1Tcol4 = t11 * t14 + t21 * t24 + t31 * t34;
        double tcol2Tcol4 = t12 * t14 + t22 * t24 + t32 * t34;
        double tcol3Tcol4 = t13 * t14 + t23 * t24 + t33 * t34;

        double sumRadius = (_majorRadius * _majorRadius + _minorRadius * _minorRadius);
        double subRadius = (_majorRadius * _majorRadius - _minorRadius * _minorRadius);

        // After substitution
        // Transpose([X Y Z 1]) = aTr*Transpose([X Y Z 1])
        // we will obtain:
        coefficients[lowIndex] = tcol1sq * tcol1sq; // X^4
        coefficients[lowIndex + 1] = tcol2sq * tcol2sq; // Y^4
        coefficients[lowIndex + 2] = tcol3sq * tcol3sq; // Z^4
        coefficients[lowIndex + 3] = 4.0 * tcol1sq * tcol1Tcol2; // X^3*Y
        coefficients[lowIndex + 4] = 4.0 * tcol1sq * tcol1Tcol3; // X^3*Z
        coefficients[lowIndex + 5] = 4.0 * tcol2sq * tcol1Tcol2; // X*Y^3
        coefficients[lowIndex + 6] = 4.0 * tcol2sq * tcol2Tcol3; // Y^3*Z
        coefficients[lowIndex + 7] = 4.0 * tcol3sq * tcol1Tcol3; // X*Z^3
        coefficients[lowIndex + 8] = 4.0 * tcol3sq * tcol2Tcol3; // Y*Z^3
        coefficients[lowIndex + 9] = 2.0 * (tcol1sq * tcol2sq + 2.0 * tcol1Tcol2 * tcol1Tcol2); // X^2*Y^2
        coefficients[lowIndex + 10] =
            2.0 * (tcol1sq * tcol3sq + 2.0 * tcol1Tcol3 * tcol1Tcol3); // X^2*Z^2
        coefficients[lowIndex + 11] =
            2.0 * (tcol2sq * tcol3sq + 2.0 * tcol2Tcol3 * tcol2Tcol3); // Y^2*Z^2
        coefficients[lowIndex + 12] =
            4.0 * (tcol1sq * tcol2Tcol3 + 2.0 * tcol1Tcol2 * tcol1Tcol3); // X^2*Y*Z
        coefficients[lowIndex + 13] =
            4.0 * (tcol2sq * tcol1Tcol3 + 2.0 * tcol1Tcol2 * tcol2Tcol3); // X*Y^2*Z
        coefficients[lowIndex + 14] =
            4.0 * (tcol3sq * tcol1Tcol2 + 2.0 * tcol1Tcol3 * tcol2Tcol3); // X*Y*Z^2

        coefficients[lowIndex + 15] = 4.0 * tcol1sq * tcol1Tcol4; // X^3
        coefficients[lowIndex + 16] = 4.0 * tcol2sq * tcol2Tcol4; // Y^3
        coefficients[lowIndex + 17] = 4.0 * tcol3sq * tcol3Tcol4; // Z^3
        coefficients[lowIndex + 18] =
            4.0 * (tcol1sq * tcol2Tcol4 + 2.0 * tcol1Tcol4 * tcol1Tcol2); // X^2*Y
        coefficients[lowIndex + 19] =
            4.0 * (tcol1sq * tcol3Tcol4 + 2.0 * tcol1Tcol4 * tcol1Tcol3); // X^2*Z
        coefficients[lowIndex + 20] =
            4.0 * (tcol2sq * tcol1Tcol4 + 2.0 * tcol2Tcol4 * tcol1Tcol2); // X*Y^2
        coefficients[lowIndex + 21] =
            4.0 * (tcol2sq * tcol3Tcol4 + 2.0 * tcol2Tcol4 * tcol2Tcol3); // Y^2*Z
        coefficients[lowIndex + 22] =
            4.0 * (tcol3sq * tcol1Tcol4 + 2.0 * tcol3Tcol4 * tcol1Tcol3); // X*Z^2
        coefficients[lowIndex + 23] =
            4.0 * (tcol3sq * tcol2Tcol4 + 2.0 * tcol3Tcol4 * tcol2Tcol3); // Y*Z^2
        coefficients[lowIndex + 24] =
            8.0
            * (tcol1Tcol2 * tcol3Tcol4 + tcol2Tcol3 * tcol1Tcol4 + tcol2Tcol4 * tcol1Tcol3); // X*Y*Z

        coefficients[lowIndex + 25] = 2.0
                                  * (subRadius * t31 * t31 - sumRadius * (t11 * t11 + t21 * t21)
                                     + tcol4sq * tcol1sq + 2.0 * tcol1Tcol4 * tcol1Tcol4); // X^2
        coefficients[lowIndex + 26] = 2.0
                                  * (subRadius * t32 * t32 - sumRadius * (t12 * t12 + t22 * t22)
                                     + tcol4sq * tcol2sq + 2.0 * tcol2Tcol4 * tcol2Tcol4); // Y^2
        coefficients[lowIndex + 27] = 2.0
                                  * (subRadius * t33 * t33 - sumRadius * (t13 * t13 + t23 * t23)
                                     + tcol4sq * tcol3sq + 2.0 * tcol3Tcol4 * tcol3Tcol4); // Z^2
        coefficients[lowIndex + 28] = 4.0
                                  * (subRadius * t31 * t32 - sumRadius * (t11 * t12 + t21 * t22)
                                     + tcol4sq * tcol1Tcol2 + 2.0 * tcol1Tcol4 * tcol2Tcol4); // X*Y
        coefficients[lowIndex + 29] = 4.0
                                  * (subRadius * t31 * t33 - sumRadius * (t11 * t13 + t21 * t23)
                                     + tcol4sq * tcol1Tcol3 + 2.0 * tcol1Tcol4 * tcol3Tcol4); // X*Z
        coefficients[lowIndex + 30] = 4.0
                                  * (subRadius * t32 * t33 - sumRadius * (t12 * t13 + t22 * t23)
                                     + tcol4sq * tcol2Tcol3 + 2.0 * tcol2Tcol4 * tcol3Tcol4); // Y*Z

        coefficients[lowIndex + 31] = 4.0
                                  * (tcol4sq * tcol1Tcol4 + subRadius * t31 * t34
                                     - sumRadius * (t11 * t14 + t21 * t24)); // X
        coefficients[lowIndex + 32] = 4.0
                                  * (tcol4sq * tcol2Tcol4 + subRadius * t32 * t34
                                     - sumRadius * (t12 * t14 + t22 * t24)); // Y
        coefficients[lowIndex + 33] = 4.0
                                  * (tcol4sq * tcol3Tcol4 + subRadius * t33 * t34
                                     - sumRadius * (t13 * t14 + t23 * t24)); // Z;

        coefficients[lowIndex + 34] = 2.0 * subRadius * t34 * t34
                                  - 2.0 * sumRadius * (t14 * t14 + t24 * t24) + tcol4sq * tcol4sq
                                  + subRadius * subRadius;
    }

    /// <summary>The centre.</summary>
    public readonly Point3D Origin => _pos.Origin;

    /// <summary>The coordinate system the surface is positioned by.</summary>
    public readonly CoordinateSystem CoordinateSystem => _pos;

    /// <summary>The distance from the centre to the centre of the tube.</summary>
    public readonly double MajorRadius => _majorRadius;

    /// <summary>The radius of the tube.</summary>
    public readonly double MinorRadius => _minorRadius;

    /// <summary>The volume enclosed.</summary>
    public readonly double Volume => (M_PI * _minorRadius * _minorRadius) * (2.0 * M_PI * _majorRadius);

    /// <summary>The axis through the centre along the X direction: where the angular parameter is 0.</summary>
    public readonly Axis3D XAxis => new(_pos.Origin, _pos.XDirection);

    /// <summary>The axis through the centre along the Y direction: where the angular parameter is PI/2.</summary>
    public readonly Axis3D YAxis => new(_pos.Origin, _pos.YDirection);

    /// <summary>The central symmetry through <paramref name="point"/>.</summary>
    public readonly Torus3D Mirrored(in Point3D point)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(point);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>The half-turn about <paramref name="axis"/>.</summary>
    public readonly Torus3D Mirrored(in Axis3D axis)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(axis);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>The reflection in the XY plane of <paramref name="frame"/>.</summary>
    public readonly Torus3D Mirrored(in Frame3D frame)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Mirrored(frame);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/>, anticlockwise looking against the axis's direction.</summary>
    public readonly Torus3D Rotated(in Axis3D axis, Angle angle)
        => Rotated(axis, angle.Radians);

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/> radians, anticlockwise looking against the axis's direction.</summary>
    internal readonly Torus3D Rotated(in Axis3D axis, double angle)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Rotated(axis, angle);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>The torus scaled by |<paramref name="factor"/>| about <paramref name="center"/>.</summary>
    public readonly Torus3D Scaled(double factor, in Point3D center)
    {
        CoordinateSystem pos = _pos;
        double majorRadius = _majorRadius;
        double minorRadius = _minorRadius;
        pos = pos.Scaled(factor, center);
        majorRadius *= factor;
        if (majorRadius < 0)
        {
            majorRadius = -majorRadius;
        }

        minorRadius *= factor;
        if (minorRadius < 0)
        {
            minorRadius = -minorRadius;
        }

        return new Torus3D(pos, majorRadius, minorRadius);
    }

    /// <summary>The image under <paramref name="transform"/>: both radii are multiplied by |ScaleFactor|.</summary>
    public readonly Torus3D Transformed(in Transform3D transform)
    {
        CoordinateSystem pos = _pos;
        double majorRadius = _majorRadius;
        double minorRadius = _minorRadius;
        pos = pos.Transformed(transform);
        majorRadius *= transform.ScaleFactor;
        if (majorRadius < 0)
        {
            majorRadius = -majorRadius;
        }

        minorRadius *= transform.ScaleFactor;
        if (minorRadius < 0)
        {
            minorRadius = -minorRadius;
        }

        return new Torus3D(pos, majorRadius, minorRadius);
    }

    /// <summary>Moved by <paramref name="vector"/>.</summary>
    public readonly Torus3D Translated(in Vector3D vector)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Translated(vector);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>Moved by the vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public readonly Torus3D Translated(in Point3D point1, in Point3D point2)
    {
        CoordinateSystem pos = _pos;
        pos = pos.Translated(point1, point2);
        return new Torus3D(pos, _majorRadius, _minorRadius);
    }

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Torus3D other)
        => _pos.Equals(other._pos) && _majorRadius.Equals(other._majorRadius) && _minorRadius.Equals(other._minorRadius);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Torus3D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Torus3D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => HashCode.Combine(_pos, _majorRadius, _minorRadius);

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Torus3D left, in Torus3D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Torus3D left, in Torus3D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => FormattableString.Invariant($"Torus3D({_pos}, {_majorRadius:R}, {_minorRadius:R})");
}
