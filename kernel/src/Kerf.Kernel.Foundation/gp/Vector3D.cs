// Port of: src/FoundationClasses/TKMath/gp/gp_Vec.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Vec.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using static Kerf.Geometry.TransformForm;

namespace Kerf.Geometry;

/// <summary>A vector in 3D space.</summary>
public readonly partial struct Vector3D : IEquatable<Vector3D>
{
    private readonly Xyz _coord;

    /// <summary>The unit vector along <paramref name="direction"/>.</summary>
    public Vector3D(in Direction3D direction) => _coord = direction.XYZ();

    internal Vector3D(in Xyz coord) => _coord = coord;

    /// <summary>The vector with these components.</summary>
    public Vector3D(double x, double y, double z) => _coord = new Xyz(x, y, z);

    /// <summary>The vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public Vector3D(in Point3D point1, in Point3D point2) => _coord = point2.XYZ().Subtracted(point1.XYZ());

    // Copies

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(double weight1, in Vector3D vector1, double weight2, in Vector3D vector2, double weight3, in Vector3D vector3, in Vector3D vector4)
    {
        Xyz coord = default;
        coord.SetLinearForm(weight1, vector1._coord, weight2, vector2._coord, weight3, vector3._coord, vector4._coord);
        return new Vector3D(coord);
    }

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(double weight1, in Vector3D vector1, double weight2, in Vector3D vector2, double weight3, in Vector3D vector3)
    {
        Xyz coord = default;
        coord.SetLinearForm(weight1, vector1._coord, weight2, vector2._coord, weight3, vector3._coord);
        return new Vector3D(coord);
    }

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(double weight1, in Vector3D vector1, double weight2, in Vector3D vector2, in Vector3D vector3)
    {
        Xyz coord = default;
        coord.SetLinearForm(weight1, vector1._coord, weight2, vector2._coord, vector3._coord);
        return new Vector3D(coord);
    }

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(double weight1, in Vector3D vector1, double weight2, in Vector3D vector2)
    {
        Xyz coord = default;
        coord.SetLinearForm(weight1, vector1._coord, weight2, vector2._coord);
        return new Vector3D(coord);
    }

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(double weight1, in Vector3D vector1, in Vector3D vector2)
    {
        Xyz coord = default;
        coord.SetLinearForm(weight1, vector1._coord, vector2._coord);
        return new Vector3D(coord);
    }

    /// <summary>The linear form of the arguments, as OCCT's <c>SetLinearForm</c> computes it.</summary>
    public static Vector3D LinearCombination(in Vector3D vector1, in Vector3D vector2)
    {
        Xyz coord = default;
        coord.SetLinearForm(vector1._coord, vector2._coord);
        return new Vector3D(coord);
    }

    internal readonly Vector3D WithCoord(int index, double xi)
    {
        Xyz coord = _coord;
        coord.SetCoord(index, xi);
        return new Vector3D(coord);
    }

    internal readonly Vector3D WithCoord(double xv, double yv, double zv) => new(xv, yv, zv);

    /// <summary>A copy with its X component replaced.</summary>
    public readonly Vector3D WithX(double x) => new(x, _coord.Y(), _coord.Z());

    /// <summary>A copy with its Y component replaced.</summary>
    public readonly Vector3D WithY(double y) => new(_coord.X(), y, _coord.Z());

    /// <summary>A copy with its Z component replaced.</summary>
    public readonly Vector3D WithZ(double z) => new(_coord.X(), _coord.Y(), z);

    internal readonly Vector3D WithXYZ(in Xyz coord) => new(coord);

    // Queries

    internal readonly double Coord(int index) => _coord.Coord(index);

    internal readonly void Coord(out double xv, out double yv, out double zv)
    {
        xv = _coord.X();
        yv = _coord.Y();
        zv = _coord.Z();
    }

    /// <summary>The X component.</summary>
    public readonly double X => _coord.X();

    /// <summary>The Y component.</summary>
    public readonly double Y => _coord.Y();

    /// <summary>The Z component.</summary>
    public readonly double Z => _coord.Z();

    internal readonly Xyz XYZ() => _coord;

    /// <summary>
    /// True when the two differ by at most <paramref name="tolerance"/>: the length of their difference, as for two
    /// points. A tolerance test, not an equality (<c>==</c> is exact), so it can't key a set. Kerf.Modeling's
    /// <c>IsNear(other)</c> gives it a default, 1e-5.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative or NaN.</exception>
    public readonly bool IsNear(in Vector3D other, double tolerance)
        => (this - other).Magnitude <= Tolerances.CheckedDistance(tolerance, nameof(tolerance));

    // OCCT's IsEqual (the lengths within the linear tolerance, the directions within the angular one), for the engine:
    // not public, IsNear being the one tolerant comparison (decision 53001)
    /// <summary>True when the magnitudes differ by at most <paramref name="linearTolerance"/> and the angle between them is at most <paramref name="angularTolerance"/> radians. The angle isn't tested when either is no longer than <paramref name="linearTolerance"/>.</summary>
    internal readonly bool IsEqual(in Vector3D other, double linearTolerance, double angularTolerance)
    {
        double magnitude = Magnitude;
        double otherMagnitude = other.Magnitude;
        if (magnitude <= linearTolerance || otherMagnitude <= linearTolerance)
        {
            double val = Math.Abs(magnitude - otherMagnitude);
            return val <= linearTolerance;
        }
        else
        {
            double val = Math.Abs(magnitude - otherMagnitude);
            return val <= linearTolerance && AngleRadiansTo(other) <= angularTolerance;
        }
    }

    /// <summary>True when at right angles to <paramref name="other"/>, within <paramref name="angularTolerance"/>.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    public readonly bool IsNormal(in Vector3D other, Angle angularTolerance)
        => IsNormal(other, angularTolerance.Radians);

    /// <summary>True when at right angles to <paramref name="other"/>, within <paramref name="angularTolerance"/> radians.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    internal readonly bool IsNormal(in Vector3D other, double angularTolerance)
    {
        double ang = Math.Abs(M_PI_2 - AngleRadiansTo(other));
        return ang <= angularTolerance;
    }

    /// <summary>True when pointing the opposite way to <paramref name="other"/>, within <paramref name="angularTolerance"/>.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    public readonly bool IsOpposite(in Vector3D other, Angle angularTolerance)
        => IsOpposite(other, angularTolerance.Radians);

    /// <summary>True when pointing the opposite way to <paramref name="other"/>, within <paramref name="angularTolerance"/> radians.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    internal readonly bool IsOpposite(in Vector3D other, double angularTolerance)
    {
        double ang = M_PI - AngleRadiansTo(other);
        return ang <= angularTolerance;
    }

    /// <summary>True when parallel to <paramref name="other"/>, in either sense, within <paramref name="angularTolerance"/>.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    public readonly bool IsParallel(in Vector3D other, Angle angularTolerance)
        => IsParallel(other, angularTolerance.Radians);

    /// <summary>True when parallel to <paramref name="other"/>, in either sense, within <paramref name="angularTolerance"/> radians.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    internal readonly bool IsParallel(in Vector3D other, double angularTolerance)
    {
        double ang = AngleRadiansTo(other);
        return ang <= angularTolerance || M_PI - ang <= angularTolerance;
    }

    /// <summary>The angle between them, from 0° to 180°, with no sign.</summary>
    /// <exception cref="InvalidOperationException">Either vector is shorter than the resolution.</exception>
    public readonly Angle AngleTo(in Vector3D other) => Angle.FromRadians(AngleRadiansTo(other));

    /// <summary><see cref="AngleTo"/> as a number of radians, for the engine's own calls.</summary>
    internal readonly double AngleRadiansTo(in Vector3D other)
    {
        Refusal.StateIf(_coord.Modulus() <= Constants.Resolution() || other._coord.Modulus() <= Constants.Resolution(), FailureKind.NullVector, " ");
        return new Direction3D(_coord).AngleRadiansTo(new Direction3D(other._coord));
    }

    /// <summary>The angle to <paramref name="other"/>, from −180° to 180°: positive when this cross <paramref name="other"/> points to the same side as <paramref name="reference"/>.</summary>
    /// <exception cref="InvalidOperationException">Any of the three vectors is shorter than the resolution.</exception>
    public readonly Angle SignedAngleTo(in Vector3D other, in Vector3D reference) => Angle.FromRadians(SignedAngleRadiansTo(other, reference));

    /// <summary><see cref="SignedAngleTo"/> as a number of radians, for the engine's own calls.</summary>
    internal readonly double SignedAngleRadiansTo(in Vector3D other, in Vector3D reference)
    {
        Refusal.StateIf(_coord.Modulus() <= Constants.Resolution()
                                            || reference._coord.Modulus() <= Constants.Resolution()
                                            || other._coord.Modulus() <= Constants.Resolution(), FailureKind.NullVector, " ");
        return new Direction3D(_coord).SignedAngleRadiansTo(new Direction3D(other._coord), new Direction3D(reference._coord));
    }

    /// <summary>The length.</summary>
    public readonly double Magnitude => _coord.Modulus();

    /// <summary>The square of the length, without the square root: the cheaper one to compare.</summary>
    public readonly double MagnitudeSquared => _coord.SquareModulus();

    /// <summary>The sum.</summary>
    public readonly Vector3D Added(in Vector3D other)
    {
        Xyz coord = _coord;
        coord.Add(other._coord);
        return new Vector3D(coord);
    }

    /// <summary>This vector minus <paramref name="right"/>.</summary>
    public readonly Vector3D Subtracted(in Vector3D right)
    {
        Xyz coord = _coord;
        coord.Subtract(right._coord);
        return new Vector3D(coord);
    }

    /// <summary>Each component multiplied by <paramref name="scalar"/>.</summary>
    public readonly Vector3D Multiplied(double scalar)
    {
        Xyz coord = _coord;
        coord.Multiply(scalar);
        return new Vector3D(coord);
    }

    /// <summary>Each component divided by <paramref name="scalar"/>, which isn't checked for zero.</summary>
    public readonly Vector3D Divided(double scalar)
    {
        Xyz coord = _coord;
        coord.Divide(scalar);
        return new Vector3D(coord);
    }

    /// <summary>The cross product: this cross <paramref name="right"/>.</summary>
    public readonly Vector3D Cross(in Vector3D right)
    {
        Xyz coord = _coord;
        coord.Cross(right._coord);
        return new Vector3D(coord);
    }

    /// <summary>The magnitude of the cross product: |this| |<paramref name="right"/>| sin(angle).</summary>
    public readonly double CrossMagnitude(in Vector3D right) => _coord.CrossMagnitude(right._coord);

    /// <summary>The square of <see cref="CrossMagnitude"/>, without its square root.</summary>
    public readonly double CrossMagnitudeSquared(in Vector3D right) => _coord.CrossSquareMagnitude(right._coord);

    /// <summary>The triple product: this cross (<paramref name="first"/> cross <paramref name="second"/>).</summary>
    public readonly Vector3D CrossOfCross(in Vector3D first, in Vector3D second)
    {
        Xyz coord = _coord;
        coord.CrossCross(first._coord, second._coord);
        return new Vector3D(coord);
    }

    /// <summary>The dot product.</summary>
    public readonly double Dot(in Vector3D other) => _coord.Dot(other._coord);

    /// <summary>The scalar triple product: this dot (<paramref name="first"/> cross <paramref name="second"/>).</summary>
    public readonly double ScalarTripleProduct(in Vector3D first, in Vector3D second) => _coord.DotCross(first._coord, second._coord);

    /// <summary>The unit vector with this direction.</summary>
    /// <exception cref="InvalidOperationException">The vector is no longer than the resolution.</exception>
    public readonly Vector3D Normalized()
    {
        double d = _coord.Modulus();
        Refusal.StateIf(d <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Vec::Normalized() - vector has zero norm");
        Xyz coord = _coord;
        coord.Divide(d);
        return new Vector3D(coord);
    }

    /// <summary>The opposite.</summary>
    public readonly Vector3D Reversed()
    {
        Xyz coord = _coord;
        coord.Reverse();
        return new Vector3D(coord);
    }

    /// <summary>The half-turn about <paramref name="vector"/>: the part along it is kept and the part across it reversed. A zero-length mirror leaves it unchanged.</summary>
    public readonly Vector3D Mirrored(in Vector3D vector)
    {
        Xyz coord = _coord;
        double magnitude = vector._coord.Modulus();
        if (magnitude > Constants.Resolution())
        {
            Xyz mirrorVecXYZ = vector._coord;
            double origX = coord.X();
            double origY = coord.Y();
            double origZ = coord.Z();

            double normDirX = mirrorVecXYZ.X() / magnitude;
            double normDirY = mirrorVecXYZ.Y() / magnitude;
            double normDirZ = mirrorVecXYZ.Z() / magnitude;

            double crossTermXY = 2.0 * normDirX * normDirY;
            double crossTermXZ = 2.0 * normDirX * normDirZ;
            double crossTermYZ = 2.0 * normDirY * normDirZ;
            double xxTerm = 2.0 * normDirX * normDirX - 1.0;
            double yyTerm = 2.0 * normDirY * normDirY - 1.0;
            double zzTerm = 2.0 * normDirZ * normDirZ - 1.0;

            coord.SetX(xxTerm * origX + crossTermXY * origY + crossTermXZ * origZ);
            coord.SetY(crossTermXY * origX + yyTerm * origY + crossTermYZ * origZ);
            coord.SetZ(crossTermXZ * origX + crossTermYZ * origY + zzTerm * origZ);
        }
        return new Vector3D(coord);
    }

    /// <summary>The half-turn about the direction of <paramref name="axis"/>; a vector has no position, so the axis's location doesn't matter.</summary>
    public readonly Vector3D Mirrored(in Axis3D axis)
    {
        Xyz coord = _coord;
        Xyz directionXYZ = axis.Direction.XYZ();
        double origX = coord.X();
        double origY = coord.Y();
        double origZ = coord.Z();
        double dirX = directionXYZ.X();
        double dirY = directionXYZ.Y();
        double dirZ = directionXYZ.Z();

        double crossTermXY = 2.0 * dirX * dirY;
        double crossTermXZ = 2.0 * dirX * dirZ;
        double crossTermYZ = 2.0 * dirY * dirZ;
        double xxTerm = 2.0 * dirX * dirX - 1.0;
        double yyTerm = 2.0 * dirY * dirY - 1.0;
        double zzTerm = 2.0 * dirZ * dirZ - 1.0;

        coord.SetX(xxTerm * origX + crossTermXY * origY + crossTermXZ * origZ);
        coord.SetY(crossTermXY * origX + yyTerm * origY + crossTermYZ * origZ);
        coord.SetZ(crossTermXZ * origX + crossTermYZ * origY + zzTerm * origZ);
        return new Vector3D(coord);
    }

    /// <summary>The reflection in a plane normal to the main direction of <paramref name="frame"/>; a vector has no position, so the frame's location doesn't matter.</summary>
    public readonly Vector3D Mirrored(in Frame3D frame)
    {
        Xyz coord = _coord;
        Xyz zDir = frame.ZDirection.XYZ();
        Xyz mirXYZ = zDir.Crossed(coord);

        if (mirXYZ.Modulus() <= Constants.Resolution())
        {
            coord.Reverse();
        }
        else
        {
            Xyz newZ = zDir;
            newZ.Cross(mirXYZ);
            return Mirrored(new Vector3D(newZ));
        }
        return new Vector3D(coord);
    }

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/>, anticlockwise looking against the axis's direction. Only the axis's direction matters: a vector has no position.</summary>
    public readonly Vector3D Rotated(in Axis3D axis, Angle angle)
        => Rotated(axis, angle.Radians);

    /// <summary>Rotated about <paramref name="axis"/> by <paramref name="angle"/> radians, anticlockwise looking against the axis's direction. Only the axis's direction matters: a vector has no position.</summary>
    internal readonly Vector3D Rotated(in Axis3D axis, double angle)
    {
        Xyz coord = _coord;
        Transform3D t = new Transform3D().WithRotation(axis, angle);
        coord.Multiply(t.LinearPart);
        return new Vector3D(coord);
    }

    /// <summary>Each component multiplied by <paramref name="factor"/>.</summary>
    public readonly Vector3D Scaled(double factor)
    {
        Xyz coord = _coord;
        coord.Multiply(factor);
        return new Vector3D(coord);
    }

    /// <summary>The image under <paramref name="transformation"/>'s rotation and scale: translation has no effect on a vector.</summary>
    public readonly Vector3D Transformed(in Transform3D transformation)
    {
        Xyz coord = _coord;
        if (transformation.Form == Identity || transformation.Form == Translation)
        {
        }
        else if (transformation.Form == PointMirror)
        {
            coord.Reverse();
        }
        else if (transformation.Form == global::Kerf.Geometry.TransformForm.Scale)
        {
            coord.Multiply(transformation.ScaleFactor);
        }
        else
        {
            coord.Multiply(transformation.LinearPart);
        }
        return new Vector3D(coord);
    }

    /// <summary>The sum.</summary>
    public static Vector3D operator +(in Vector3D left, in Vector3D right) => left.Added(right);

    /// <summary>The difference.</summary>
    public static Vector3D operator -(in Vector3D left, in Vector3D right) => left.Subtracted(right);

    /// <summary>The opposite.</summary>
    public static Vector3D operator -(in Vector3D v) => v.Reversed();

    /// <summary>The dot product, as OCCT's <c>operator*</c>.</summary>
    public static double operator *(in Vector3D left, in Vector3D right) => left.Dot(right);

    /// <summary>The cross product, as OCCT's <c>operator^</c>.</summary>
    public static Vector3D operator ^(in Vector3D left, in Vector3D right) => left.Cross(right);

    /// <summary>Each component multiplied by the scalar.</summary>
    public static Vector3D operator *(in Vector3D v, double scalar) => v.Multiplied(scalar);

    /// <summary>Each component multiplied by the scalar.</summary>
    public static Vector3D operator *(double scalar, in Vector3D v) => v.Multiplied(scalar);

    /// <summary>Each component divided by the scalar, which isn't checked for zero.</summary>
    public static Vector3D operator /(in Vector3D v, double scalar) => v.Divided(scalar);

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Vector3D other) => _coord.Equals(other._coord);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Vector3D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Vector3D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => _coord.GetHashCode();

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Vector3D left, in Vector3D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Vector3D left, in Vector3D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => Constants.Format("Vector3D", _coord.X(), _coord.Y(), _coord.Z());
}
