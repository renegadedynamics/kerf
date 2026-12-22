// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>
/// A closed range of parameters, <see cref="Minimum"/> to <see cref="Maximum"/>: a curve's or an edge's range, a surface's
/// bounds in U or V (OCCT passes these as pairs of doubles).
/// </summary>
/// <remarks>An unbounded curve's range has infinite ends (OCCT's ±2e100). Equality is exact.</remarks>
/// <param name="Minimum">The first parameter.</param>
/// <param name="Maximum">The last parameter.</param>
public readonly record struct Interval(double Minimum, double Maximum)
{
    /// <summary>The length, <c>Max - Min</c>.</summary>
    public double Length => Maximum - Minimum;

    /// <summary>The middle, <c>(Min + Max) / 2</c>.</summary>
    public double Middle => 0.5 * (Minimum + Maximum);

    /// <summary>True if either end is infinite: beyond half of <see cref="Tolerances.Infinite"/>, as OCCT's
    /// <c>Precision::IsInfinite</c> (an unbounded curve's range is ±<see cref="Tolerances.Infinite"/>).</summary>
    public bool IsInfinite => Math.Abs(Minimum) >= 0.5 * Tolerances.Infinite || Math.Abs(Maximum) >= 0.5 * Tolerances.Infinite;

    /// <summary>True if <paramref name="value"/> is between the ends, both included, within <paramref name="tolerance"/>.</summary>
    public bool Contains(double value, double tolerance = 0) => value >= Minimum - tolerance && value <= Maximum + tolerance;

    /// <summary>The parameter at a fraction of the way from <see cref="Minimum"/> (0) to <see cref="Maximum"/> (1).</summary>
    public double At(double fraction) => Minimum + fraction * (Maximum - Minimum);

    /// <summary>The value brought into the interval: <see cref="Minimum"/> or <see cref="Maximum"/> if it is outside.</summary>
    public double Clamp(double value) => value < Minimum ? Minimum : value > Maximum ? Maximum : value;

    /// <inheritdoc/>
    public override string ToString() => $"[{Minimum}, {Maximum}]";
}
