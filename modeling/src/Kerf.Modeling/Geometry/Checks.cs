// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling;

/// <summary>Arguments checked before the kernel is given them, where it makes a curve of no length or of points that aren't
/// numbers without a word (decision 87609).</summary>
internal static class Checks
{
    /// <summary>How far past a limit, as a part of its size, a number worked out to be on it may be by rounding.</summary>
    internal const double Hair = 1e-9;

    /// <summary>Refuses a size that isn't above 0 and finite; <paramref name="what"/> says whose it is ("An arc's radius").</summary>
    internal static void Size(double value, string what)
    {
        if (!(value > 0) || !double.IsFinite(value))
            throw new LayerArgumentException($"{what} must be above 0 and finite; it was {Formatting.Number(value)}.");
    }

    /// <summary>Refuses a point with a coordinate that isn't a finite number.</summary>
    internal static void Finite(Point3D point, string what)
    {
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
            throw new LayerArgumentException($"{what} must have finite coordinates; it was {Formatting.Point(point)}.");
    }

    /// <summary>Refuses a number that isn't finite, by its parameter's name.</summary>
    internal static void Finite(double value, string paramName)
    {
        if (!double.IsFinite(value))
            throw new LayerArgumentOutOfRangeException(paramName, value, $"It must be a finite number; it was {Formatting.Number(value)}.");
    }
}
