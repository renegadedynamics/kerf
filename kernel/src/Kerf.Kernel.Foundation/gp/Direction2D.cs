// Port of: src/FoundationClasses/TKMath/gp/gp_Dir2d.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Dir2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using static Kerf.Geometry.TransformForm;

namespace Kerf.Geometry;

/// <summary>A unit vector in 2D space.</summary>
/// <remarks><c>new Direction2D()</c> is (1, 0), as in OCCT; <c>default(Direction2D)</c> is all zeros and not a valid direction.</remarks>
public readonly partial struct Direction2D : IEquatable<Direction2D>
{
    /// <summary>The four directions along the axes of the global system.</summary>
    internal enum D
    {
        /// <summary>(1, 0)</summary>
        X,
        /// <summary>(0, 1)</summary>
        Y,
        /// <summary>(-1, 0)</summary>
        NX,
        /// <summary>(0, -1)</summary>
        NY,
    }

    private readonly Xy _coord;

    /// <summary>A value of the fields as they are (unit 10G: the returning forms build their results with it).</summary>
    /// <remarks><paramref name="isUnit"/> tells it from the public constructor, which normalizes.</remarks>
    private Direction2D(in Xy coord, bool isUnit)
    {
        _coord = coord;
    }

    /// <summary>The X direction, (1, 0). <c>default(Direction2D)</c> is all zeros, and not a valid direction.</summary>
    public Direction2D() => _coord = new Xy(1.0, 0.0);

    internal Direction2D(D dir)
        => _coord = new Xy(dir == D.X ? 1.0 : dir == D.NX ? -1.0 : 0.0,
                             dir == D.Y ? 1.0 : dir == D.NY ? -1.0 : 0.0);

    /// <summary>The direction of <paramref name="vector"/>, normalised.</summary>
    /// <exception cref="ArgumentException">The vector has no length.</exception>
    public Direction2D(in Vector2D vector) : this(vector.XY()) { }

    internal Direction2D(in Xy xy) : this(xy.X(), xy.Y()) { }

    /// <summary>The direction of these components, normalised.</summary>
    /// <exception cref="ArgumentException">They have no length.</exception>
    public Direction2D(double x, double y)
    {
        _coord = default;
        double sqMod = x * x + y * y;
        if (sqMod >= (1.0 - Constants.Resolution()) && sqMod <= (1.0 + Constants.Resolution()))
        {
            _coord.SetCoord(x, y);
            return;
        }

        Refusal.ArgumentIf(!(sqMod > Constants.Resolution() * Constants.Resolution()) || double.IsInfinity(sqMod), FailureKind.ConstructionError, "gp_Dir2d() - input vector has zero norm");
        double d = Math.Sqrt(sqMod);
        _coord.SetCoord(x / d, y / d);
    }

    // Copies

    internal readonly Direction2D WithCoord(int index, double xi)
    {
        Refusal.RangeIf(index < 1 || index > 2, FailureKind.OutOfRange, "gp_Dir2d::SetCoord() - index is out of range [1, 2]");
        return index == 1 ? WithX(xi) : WithY(xi);
    }

    internal readonly Direction2D WithCoord(double xv, double yv)
    {
        Xy coord = _coord;
        double sqMod = xv * xv + yv * yv;
        if (sqMod >= (1.0 - Constants.Resolution()) && sqMod <= (1.0 + Constants.Resolution()))
        {
            coord.SetCoord(xv, yv);
            return new Direction2D(coord, isUnit: true);
        }

        Refusal.ArgumentIf(sqMod <= Constants.Resolution() * Constants.Resolution(), FailureKind.ConstructionError, "gp_Dir2d::SetCoord() - result vector has zero norm");
        double d = Math.Sqrt(sqMod);
        coord.SetCoord(xv / d, yv / d);
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>The direction with this X component replaced, then normalised, so the other components change too.</summary>
    /// <exception cref="ArgumentException">The result has no length.</exception>
    public readonly Direction2D WithX(double x) => WithCoord(x, _coord.Y());

    /// <summary>The direction with this Y component replaced, then normalised, so the other components change too.</summary>
    /// <exception cref="ArgumentException">The result has no length.</exception>
    public readonly Direction2D WithY(double y) => WithCoord(_coord.X(), y);

    internal readonly Direction2D WithXY(in Xy xy) => WithCoord(xy.X(), xy.Y());

    // Queries

    internal readonly double Coord(int index) => _coord.Coord(index);

    internal readonly void Coord(out double xv, out double yv) => _coord.Coord(out xv, out yv);

    /// <summary>The X component.</summary>
    public readonly double X => _coord.X();

    /// <summary>The Y component.</summary>
    public readonly double Y => _coord.Y();

    internal readonly Xy XY() => _coord;

    /// <summary>
    /// True when the angle to <paramref name="other"/> is at most <paramref name="tolerance"/> (opposite directions
    /// aren't near): a tolerance test, not an equality (<c>==</c> is exact), so it can't key a set. Kerf.Modeling's
    /// <c>IsNear(other)</c> gives it a default, 1e-5 radians.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative.</exception>
    public readonly bool IsNear(in Direction2D other, Angle tolerance)
        => IsEqual(other, Tolerances.CheckedAngle(tolerance, nameof(tolerance)).Radians);

    /// <summary>True when the angle to <paramref name="other"/> is at most <paramref name="angularTolerance"/> radians.</summary>
    internal readonly bool IsEqual(in Direction2D other, double angularTolerance)
    {
        double ang = AngleRadiansTo(other);
        if (ang < 0)
        {
            ang = -ang;
        }

        return ang <= angularTolerance;
    }

    /// <summary>True when at right angles to <paramref name="other"/>, within <paramref name="angularTolerance"/>.</summary>
    public readonly bool IsNormal(in Direction2D other, Angle angularTolerance)
        => IsNormal(other, angularTolerance.Radians);

    /// <summary>True when at right angles to <paramref name="other"/>, within <paramref name="angularTolerance"/> radians.</summary>
    internal readonly bool IsNormal(in Direction2D other, double angularTolerance)
    {
        double ang = AngleRadiansTo(other);
        if (ang < 0)
        {
            ang = -ang;
        }

        ang = M_PI / 2.0 - ang;
        if (ang < 0)
        {
            ang = -ang;
        }

        return ang <= angularTolerance;
    }

    /// <summary>True when pointing the opposite way to <paramref name="other"/>, within <paramref name="angularTolerance"/>.</summary>
    public readonly bool IsOpposite(in Direction2D other, Angle angularTolerance)
        => IsOpposite(other, angularTolerance.Radians);

    /// <summary>True when pointing the opposite way to <paramref name="other"/>, within <paramref name="angularTolerance"/> radians.</summary>
    internal readonly bool IsOpposite(in Direction2D other, double angularTolerance)
    {
        double ang = AngleRadiansTo(other);
        if (ang < 0)
        {
            ang = -ang;
        }

        return M_PI - ang <= angularTolerance;
    }

    /// <summary>True when parallel to <paramref name="other"/>, in either sense, within <paramref name="angularTolerance"/>.</summary>
    public readonly bool IsParallel(in Direction2D other, Angle angularTolerance)
        => IsParallel(other, angularTolerance.Radians);

    /// <summary>True when parallel to <paramref name="other"/>, in either sense, within <paramref name="angularTolerance"/> radians.</summary>
    internal readonly bool IsParallel(in Direction2D other, double angularTolerance)
    {
        double ang = AngleRadiansTo(other);
        if (ang < 0)
        {
            ang = -ang;
        }

        return ang <= angularTolerance || M_PI - ang <= angularTolerance;
    }

    /// <summary>The signed angle from this direction to <paramref name="other"/>, in (−180°, 180°].</summary>
    public readonly Angle AngleTo(in Direction2D other) => Angle.FromRadians(AngleRadiansTo(other));

    /// <summary><see cref="AngleTo"/> as a number of radians, for the engine's own calls.</summary>
    internal readonly double AngleRadiansTo(in Direction2D other)
    {
        double cosinus = _coord.Dot(other._coord);
        double sinus = _coord.Crossed(other._coord);
        if (cosinus > -0.70710678118655 && cosinus < 0.70710678118655)
        {
            if (sinus > 0.0)
            {
                return Math.Acos(cosinus);
            }
            else
            {
                return -Math.Acos(cosinus);
            }
        }
        else
        {
            if (cosinus > 0.0)
            {
                return Math.Asin(sinus);
            }
            else
            {
                if (sinus > 0.0)
                {
                    return M_PI - Math.Asin(sinus);
                }
                else
                {
                    return -M_PI - Math.Asin(sinus);
                }
            }
        }
    }

    /// <summary>The scalar cross product.</summary>
    public readonly double Cross(in Direction2D right) => _coord.Crossed(right._coord);

    /// <summary>The dot product.</summary>
    public readonly double Dot(in Direction2D other) => _coord.Dot(other._coord);

    /// <summary>The opposite direction.</summary>
    public readonly Direction2D Reversed()
    {
        Xy coord = _coord;
        coord.Reverse();
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>The reflection in the line along <paramref name="direction"/>: the part along it is kept and the part across it reversed.</summary>
    public readonly Direction2D Mirrored(in Direction2D direction)
    {
        Xy coord = _coord;
        Xy xy = direction._coord;
        double a = xy.X();
        double b = xy.Y();
        double x = coord.X();
        double y = coord.Y();
        double m1 = 2.0 * a * b;
        double xx = ((2.0 * a * a) - 1.0) * x + m1 * y;
        double yy = m1 * x + ((2.0 * b * b) - 1.0) * y;
        coord.SetCoord(xx, yy);
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>The reflection in the direction of <paramref name="axis"/>; a direction has no position, so the axis's location doesn't matter.</summary>
    public readonly Direction2D Mirrored(in Axis2D axis)
    {
        Xy coord = _coord;
        Xy xy = axis.Direction.XY();
        double a = xy.X();
        double b = xy.Y();
        double x = coord.X();
        double y = coord.Y();
        double m1 = 2.0 * a * b;
        double xx = ((2.0 * a * a) - 1.0) * x + m1 * y;
        double yy = m1 * x + ((2.0 * b * b) - 1.0) * y;
        coord.SetCoord(xx, yy);
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>Rotated by <paramref name="angle"/>, anticlockwise.</summary>
    public readonly Direction2D Rotated(Angle angle)
        => Rotated(angle.Radians);

    /// <summary>Rotated by <paramref name="angle"/> radians, anticlockwise.</summary>
    internal readonly Direction2D Rotated(double angle)
    {
        Xy coord = _coord;
        Transform2D t = new Transform2D().WithRotation(new Point2D(0.0, 0.0), angle);
        coord.Multiply(t.RotationPart);
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>The direction <paramref name="transform"/> gives: translation has no effect, and scale only by its sign. The result stays a unit vector.</summary>
    public readonly Direction2D Transformed(in Transform2D transform)
    {
        Xy coord = _coord;
        if (transform.Form == Identity || transform.Form == Translation)
        {
        }
        else if (transform.Form == PointMirror)
        {
            coord.Reverse();
        }
        else if (transform.Form == Scale)
        {
            if (transform.ScaleFactor < 0.0)
            {
                coord.Reverse();
            }
        }
        else
        {
            coord.Multiply(transform.RotationPart);
            double d = coord.Modulus();
            coord.Divide(d);
            if (transform.ScaleFactor < 0.0)
            {
                coord.Reverse();
            }
        }
        return new Direction2D(coord, isUnit: true);
    }

    /// <summary>The opposite direction.</summary>
    public static Direction2D operator -(in Direction2D v) => v.Reversed();

    /// <summary>The dot product, as OCCT's <c>operator*</c>.</summary>
    public static double operator *(in Direction2D left, in Direction2D right) => left.Dot(right);

    /// <summary>The scalar cross product, as OCCT's <c>operator^</c>.</summary>
    public static double operator ^(in Direction2D left, in Direction2D right) => left.Cross(right);

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Direction2D other) => _coord.Equals(other._coord);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Direction2D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Direction2D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => _coord.GetHashCode();

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Direction2D left, in Direction2D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Direction2D left, in Direction2D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => Constants.Format("Direction2D", _coord.X(), _coord.Y());
}
