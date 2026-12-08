// Port of: src/FoundationClasses/TKMath/gp/gp_Parab2d.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Parab2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Geometry;

/// <summary>
/// A parabola in 2D space, positioned by a coordinate system whose origin is the apex and whose X axis is the
/// axis of symmetry. In it the parabola is <c>Y^2 = (2 * P) * X</c>, where P = 2 * focal length.
/// </summary>
/// <remarks>
/// <c>new Parabola2D()</c> is OCCT's indefinite parabola (focal length <c>double.MaxValue</c>);
/// <c>default(Parabola2D)</c> is not valid.
/// </remarks>
public readonly partial struct Parabola2D : IEquatable<Parabola2D>
{
    private readonly Frame2D _pos;
    private readonly double _focalLength;

    /// <summary>An indefinite parabola with a focal length of <c>double.MaxValue</c>, not a useful value until given one.</summary>
    public Parabola2D()
    {
        _pos = new Frame2D();
        _focalLength = RealLast();
    }

    /// <summary>A parabola with the given axis of symmetry and focal length, direct when <paramref name="counterclockwise"/> is true.</summary>
    /// <exception cref="ArgumentException">The focal length is negative.</exception>
    public Parabola2D(in Axis2D mirrorAxis, double focalLength, bool counterclockwise = true)
    {
        _pos = new Frame2D(mirrorAxis, counterclockwise);
        _focalLength = focalLength;
        Refusal.ArgumentIf(!(focalLength >= 0.0), FailureKind.ConstructionError, "gp_Parab2d() - focal length should be >= 0");
    }

    /// <exception cref="ArgumentException">The focal length is negative.</exception>
    public Parabola2D(in Frame2D axes, double focalLength)
    {
        _pos = axes;
        _focalLength = focalLength;
        Refusal.ArgumentIf(!(focalLength >= 0.0), FailureKind.ConstructionError, "gp_Parab2d() - focal length should be >= 0");
    }

    /// <summary>
    /// The parabola with the given directrix and focus. When the focus is on the directrix, the axis of symmetry is
    /// the directrix turned by -PI/2 (or PI/2 when <paramref name="counterclockwise"/> is false) and the focal length is zero.
    /// </summary>
    public Parabola2D(in Axis2D directrix, in Point2D focus, bool counterclockwise = true)
    {
        Point2D dirLoc = directrix.Origin;
        Direction2D dirVec = directrix.Direction;

        Vector2D fVec = new(dirLoc, focus);

        Point2D origin = new(dirLoc.XY() + dirVec.XY() * (fVec.Dot(new Vector2D(dirVec))));
        Point2D apex = new(0.5 * (origin.XY() + focus.XY()));

        _focalLength = 0.5 * origin.DistanceTo(focus);

        Direction2D xDir = (_focalLength > 0.0)
                             ? new Direction2D(focus.XY() - origin.XY())
                             : directrix.Rotated(dirLoc, counterclockwise ? -M_PI_2 : M_PI_2).Direction;

        _pos = new Frame2D(apex, xDir, dirVec);
    }

    // Copies

    /// <summary>A copy with this focal length.</summary>
    /// <exception cref="ArgumentException"><paramref name="focalLength"/> is negative.</exception>
    public readonly Parabola2D WithFocalLength(double focalLength)
    {
        double length = _focalLength;
        Refusal.ArgumentIf(!(focalLength >= 0.0), FailureKind.ConstructionError, "gp_Parab2d::SetFocal() - focal length should be >= 0");
        length = focalLength;
        return new Parabola2D(_pos, length);
    }

    /// <summary>A copy moved so that its apex is <paramref name="point"/>; its directions stay.</summary>
    public readonly Parabola2D WithOrigin(in Point2D point)
    {
        Frame2D pos = _pos;
        pos = pos.WithOrigin(point);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>A copy whose apex and axis of symmetry come from <paramref name="axis"/>, keeping the handedness.</summary>
    public readonly Parabola2D WithMirrorAxis(in Axis2D axis)
    {
        Frame2D pos = _pos;
        pos = pos.WithXAxis(axis);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>A copy positioned by <paramref name="frame"/>, which replaces the whole frame.</summary>
    public readonly Parabola2D WithFrame(in Frame2D frame)
    {
        Frame2D pos = _pos;
        pos = pos.WithFrame(frame);
        return new Parabola2D(pos, _focalLength);
    }

    // Queries

    /// <summary>
    /// The coefficients of the parabola's implicit equation
    /// <c>A * X^2 + B * Y^2 + 2 * C * X * Y + 2 * D * X + 2 * E * Y + F = 0</c>.
    /// </summary>
    public readonly void Coefficients(out double a, out double b, out double c, out double d, out double e, out double f)
    {
        double p = 2.0 * _focalLength;
        Transform2D t = new Transform2D().WithChangeOfCoordinates(_pos.XAxis);
        double t11 = t.Value(1, 1);
        double t12 = t.Value(1, 2);
        double t13 = t.Value(1, 3);
        double t21 = t.Value(2, 1);
        double t22 = t.Value(2, 2);
        double t23 = t.Value(2, 3);
        a = t21 * t21;
        b = t22 * t22;
        c = t21 * t22;
        d = (t21 * t23) - (p * t11);
        e = (t22 * t23) - (p * t12);
        f = (t23 * t23) - (2.0 * p * t13);
    }

    /// <summary>The directrix: normal to the axis of symmetry, at the focal length on the side opposite the focus.</summary>
    public readonly Axis2D Directrix
    {
        get
        {
            Point2D p = new(_pos.Origin.X - _focalLength * _pos.XDirection.X,
                              _pos.Origin.Y - _focalLength * _pos.XDirection.Y);
            Direction2D v = _pos.YDirection;
            return new Axis2D(p, v);
        }
    }

    /// <summary>The distance between the apex and the focus.</summary>
    public readonly double FocalLength => _focalLength;

    /// <summary>The focus, at the focal length from the apex along the X axis.</summary>
    public readonly Point2D Focus
        => new(_pos.Origin.X + _focalLength * _pos.XDirection.X,
               _pos.Origin.Y + _focalLength * _pos.XDirection.Y);

    /// <summary>The apex.</summary>
    public readonly Point2D Origin => _pos.Origin;

    /// <summary>The axis of symmetry, from the apex towards the focus.</summary>
    public readonly Axis2D MirrorAxis => _pos.XAxis;

    /// <summary>The frame the curve is positioned by, whose X direction is parameter 0's and whose handedness is the sense it runs in.</summary>
    public readonly Frame2D Frame => _pos;

    /// <summary>The parameter: the distance between the focus and the directrix (2 * focal length).</summary>
    public readonly double SemiLatusRectum => 2.0 * _focalLength;

    /// <summary>True when the parabola's system is direct (counterclockwise).</summary>
    public readonly bool IsCounterclockwise => (_pos.XDirection.Cross(_pos.YDirection)) >= 0.0;

    /// <summary>The same curve, running the other way: the Y direction reverses, which flips the frame's handedness.</summary>
    public readonly Parabola2D Reversed()
    {
        Frame2D pos = _pos;
        Direction2D temp = _pos.YDirection;
        temp = temp.Reversed();
        pos = pos.WithFrame(new Frame2D(_pos.Origin, _pos.XDirection, temp));
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>The central symmetry through <paramref name="point"/>.</summary>
    public readonly Parabola2D Mirrored(in Point2D point)
    {
        Frame2D pos = _pos;
        pos = pos.Mirrored(point);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>The reflection in the line <paramref name="axis"/>.</summary>
    public readonly Parabola2D Mirrored(in Axis2D axis)
    {
        Frame2D pos = _pos;
        pos = pos.Mirrored(axis);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>Rotated about <paramref name="point"/> by <paramref name="angle"/>, anticlockwise.</summary>
    public readonly Parabola2D Rotated(in Point2D point, Angle angle)
        => Rotated(point, angle.Radians);

    /// <summary>Rotated about <paramref name="point"/> by <paramref name="angle"/> radians, anticlockwise.</summary>
    internal readonly Parabola2D Rotated(in Point2D point, double angle)
    {
        Frame2D pos = _pos;
        pos = pos.Rotated(point, angle);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>Scaled about <paramref name="center"/> by <paramref name="factor"/>: the focal length is multiplied by |factor|.</summary>
    public readonly Parabola2D Scaled(double factor, in Point2D center)
    {
        Frame2D pos = _pos;
        double focalLength = _focalLength;
        focalLength *= factor;
        if (focalLength < 0)
        {
            focalLength = -focalLength;
        }

        pos = pos.Scaled(factor, center);
        return new Parabola2D(pos, focalLength);
    }

    /// <summary>The image under <paramref name="transform"/>: the focal length is multiplied by |ScaleFactor|.</summary>
    public readonly Parabola2D Transformed(in Transform2D transform)
    {
        Frame2D pos = _pos;
        double focalLength = _focalLength;
        focalLength *= transform.ScaleFactor;
        if (focalLength < 0)
        {
            focalLength = -focalLength;
        }

        pos = pos.Transformed(transform);
        return new Parabola2D(pos, focalLength);
    }

    /// <summary>Moved by <paramref name="vector"/>.</summary>
    public readonly Parabola2D Translated(in Vector2D vector)
    {
        Frame2D pos = _pos;
        pos = pos.Translated(vector);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>Moved by the vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public readonly Parabola2D Translated(in Point2D point1, in Point2D point2)
    {
        Frame2D pos = _pos;
        pos = pos.Translated(point1, point2);
        return new Parabola2D(pos, _focalLength);
    }

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Parabola2D other) => _pos.Equals(other._pos) && _focalLength.Equals(other._focalLength);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Parabola2D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Parabola2D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => HashCode.Combine(_pos, _focalLength);

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Parabola2D left, in Parabola2D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Parabola2D left, in Parabola2D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => $"Parabola2D({_pos}, focal {_focalLength})";
}
