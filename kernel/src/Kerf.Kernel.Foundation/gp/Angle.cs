// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf.Geometry;

/// <summary>
/// An angle, held as the number it was made from together with its unit (unit ANG): every public angle in Kerf is one,
/// so a number can't be read in the wrong unit. Make one with <see cref="FromDegrees"/> or <see cref="FromRadians"/>,
/// read it with <see cref="Degrees"/> or <see cref="Radians"/>; there is no conversion to or from a number.
/// </summary>
/// <remarks>
/// <para>
/// The number is kept as given, so an angle reads back exactly in the unit it was made in: <c>FromDegrees(30).Degrees</c>
/// is 30, where converting to radians and back would give 29.999999999999996. Read in the other unit it is one
/// multiplication, <c>degrees * (π / 180)</c> or <c>radians * (180 / π)</c>, the same on every platform.
/// </para>
/// <para>
/// Equality, ordering and the hash go by <see cref="Radians"/>, so <c>FromDegrees(180) == FromRadians(Math.PI)</c>.
/// Two equal angles can print differently ("180°" and "3.141592653589793 rad"): <see cref="ToString()"/> writes the
/// unit the angle was made in.
/// </para>
/// <para>
/// No angle is normalized: −30°, 720° and a helix's 3,600° are different values. <see cref="Wrapped"/> and
/// <see cref="WrappedSigned"/> wrap one on request. <c>default(Angle)</c> is <see cref="Zero"/>.
/// </para>
/// </remarks>
public readonly struct Angle : IEquatable<Angle>, IComparable<Angle>, IComparable, IFormattable
{
    // π / 180 and 180 / π as Kerf has always converted (Kerf.Modeling's DegToRad and RadToDeg): one multiplication
    private const double RadiansPerDegree = Math.PI / 180.0;
    private const double DegreesPerRadian = 180.0 / Math.PI;

    private readonly double _value;
    private readonly bool _inDegrees;   // false: radians, so default(Angle) is 0 rad

    private Angle(double value, bool inDegrees)
    {
        _value = value;
        _inDegrees = inDegrees;
    }

    /// <summary>An angle of <paramref name="degrees"/> degrees, held in degrees.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="degrees"/> isn't finite.</exception>
    public static Angle FromDegrees(double degrees)
        => double.IsFinite(degrees) ? new Angle(degrees, inDegrees: true)
            : throw new KernelArgumentOutOfRangeException(nameof(degrees), degrees, "An angle must be finite.");

    /// <summary>An angle of <paramref name="radians"/> radians, held in radians.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="radians"/> isn't finite.</exception>
    public static Angle FromRadians(double radians)
        => double.IsFinite(radians) ? new Angle(radians, inDegrees: false)
            : throw new KernelArgumentOutOfRangeException(nameof(radians), radians, "An angle must be finite.");

    /// <summary>No angle: 0 radians, the same as <c>default(Angle)</c>.</summary>
    public static Angle Zero => default;

    /// <summary>A right angle, 90°, held in degrees.</summary>
    public static Angle RightAngle => new(90.0, inDegrees: true);

    /// <summary>A half turn, 180°, held in degrees.</summary>
    public static Angle HalfTurn => new(180.0, inDegrees: true);

    /// <summary>A full turn, 360°, held in degrees.</summary>
    public static Angle FullTurn => new(360.0, inDegrees: true);

    /// <summary>The angle in degrees: exactly the number it was made from if it was made in degrees.</summary>
    public double Degrees => _inDegrees ? _value : _value * DegreesPerRadian;

    /// <summary>The angle in radians: exactly the number it was made from if it was made in radians.</summary>
    public double Radians => _inDegrees ? _value * RadiansPerDegree : _value;

    /// <summary>A copy wrapped into [0°, 360°), in this angle's unit.</summary>
    public Angle Wrapped()
    {
        double period = _inDegrees ? 360.0 : 2 * Math.PI;
        double r = _value % period;
        if (r < 0)
        {
            r += period;
        }

        return new Angle(r >= period ? 0.0 : r + 0.0, _inDegrees);
    }

    /// <summary>A copy wrapped into (−180°, 180°], in this angle's unit.</summary>
    public Angle WrappedSigned()
    {
        double period = _inDegrees ? 360.0 : 2 * Math.PI, half = period / 2;
        double r = Wrapped()._value;
        return new Angle(r > half ? r - period : r, _inDegrees);
    }

    /// <summary>A copy without its sign, in this angle's unit.</summary>
    public Angle Absolute() => new(Math.Abs(_value), _inDegrees);

    /// <summary>The sum. Two angles held in one unit add in it, exactly as numbers do; otherwise in radians.</summary>
    /// <exception cref="OverflowException">The sum isn't finite.</exception>
    public static Angle operator +(Angle a, Angle b)
        => a._inDegrees == b._inDegrees ? Checked(a._value + b._value, a._inDegrees) : Checked(a.Radians + b.Radians, false);

    /// <summary>The difference. Two angles held in one unit subtract in it; otherwise in radians.</summary>
    /// <exception cref="OverflowException">The difference isn't finite.</exception>
    public static Angle operator -(Angle a, Angle b)
        => a._inDegrees == b._inDegrees ? Checked(a._value - b._value, a._inDegrees) : Checked(a.Radians - b.Radians, false);

    /// <summary>The angle the other way, in its own unit.</summary>
    public static Angle operator -(Angle a) => new(-a._value, a._inDegrees);

    /// <summary>The angle times <paramref name="factor"/>, in its own unit.</summary>
    /// <exception cref="OverflowException">The product isn't finite.</exception>
    public static Angle operator *(Angle a, double factor) => Checked(a._value * factor, a._inDegrees);

    /// <summary>The angle times <paramref name="factor"/>, in its own unit.</summary>
    /// <exception cref="OverflowException">The product isn't finite.</exception>
    public static Angle operator *(double factor, Angle a) => Checked(factor * a._value, a._inDegrees);

    /// <summary>The angle divided by <paramref name="divisor"/>, in its own unit.</summary>
    /// <exception cref="OverflowException">The quotient isn't finite (a divisor of 0, among others).</exception>
    public static Angle operator /(Angle a, double divisor) => Checked(a._value / divisor, a._inDegrees);

    /// <summary>The ratio of two angles, a plain number: in their unit when they share one, otherwise in radians.</summary>
    /// <exception cref="DivideByZeroException"><paramref name="b"/> is zero.</exception>
    public static double operator /(Angle a, Angle b)
    {
        if (b._value == 0)
        {
            throw new DivideByZeroException("An angle can't be divided by a zero angle.");
        }

        return a._inDegrees == b._inDegrees ? a._value / b._value : a.Radians / b.Radians;
    }

    /// <summary>Whether the two are the same angle, by <see cref="Radians"/>.</summary>
    public static bool operator ==(Angle a, Angle b) => a.Equals(b);

    /// <summary>Whether the two are different angles, by <see cref="Radians"/>.</summary>
    public static bool operator !=(Angle a, Angle b) => !a.Equals(b);

    /// <summary>Whether <paramref name="a"/> is the smaller, by <see cref="Radians"/>.</summary>
    public static bool operator <(Angle a, Angle b) => a.CompareTo(b) < 0;

    /// <summary>Whether <paramref name="a"/> is the larger, by <see cref="Radians"/>.</summary>
    public static bool operator >(Angle a, Angle b) => a.CompareTo(b) > 0;

    /// <summary>Whether <paramref name="a"/> is no larger, by <see cref="Radians"/>.</summary>
    public static bool operator <=(Angle a, Angle b) => a.CompareTo(b) <= 0;

    /// <summary>Whether <paramref name="a"/> is no smaller, by <see cref="Radians"/>.</summary>
    public static bool operator >=(Angle a, Angle b) => a.CompareTo(b) >= 0;

    /// <inheritdoc/>
    public bool Equals(Angle other) => Radians == other.Radians;

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is Angle other && Equals(other);

    /// <inheritdoc/>
    public override int GetHashCode() => (Radians + 0.0).GetHashCode();   // + 0.0: −0 hashes as 0, as it compares

    /// <inheritdoc/>
    public int CompareTo(Angle other) => Radians.CompareTo(other.Radians);

    /// <inheritdoc/>
    int IComparable.CompareTo(object? obj) => obj switch
    {
        null => 1,
        Angle other => CompareTo(other),
        _ => throw new KernelArgumentException("The object isn't an Angle.", nameof(obj)),
    };

    /// <summary>The angle in the unit it was made in, invariant: "30°" or "0.5235987755982988 rad".</summary>
    public override string ToString() => ToString(null, null);

    /// <summary>
    /// The angle in the unit it was made in, its number formatted by <paramref name="format"/> (a .NET numeric format;
    /// the shortest round-trip form by default) in <paramref name="provider"/>'s culture (the invariant culture by
    /// default), followed by "°" or " rad".
    /// </summary>
    public string ToString(string? format, IFormatProvider? provider)
        => _value.ToString(string.IsNullOrEmpty(format) ? "R" : format, provider ?? CultureInfo.InvariantCulture)
           + (_inDegrees ? "°" : " rad");

    private static Angle Checked(double value, bool inDegrees)
        => double.IsFinite(value) ? new Angle(value, inDegrees) : throw new OverflowException("The angle isn't finite.");
}
