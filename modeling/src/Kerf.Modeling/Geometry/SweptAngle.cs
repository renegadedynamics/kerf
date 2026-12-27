// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling;

/// <summary>
/// The one rule for an angle an arc or a revolution sweeps (decision 87601), as the kernel's cylinder has it: none, or more
/// than a full turn, is refused; within rounding of a full turn, either side, it is the full turn.
/// </summary>
internal static class SweptAngle
{
    // The kernel's own allowance (its angular tolerance, 1e-12 radians), below which there is no angle, or no gap left of a turn
    private static readonly double Rounding = Angle.FromRadians(1e-12).Degrees;

    /// <summary>The angle in degrees, exactly ±360 where it is a full turn within a hair.</summary>
    /// <param name="angle">The angle given.</param>
    /// <param name="paramName">The argument it was given as.</param>
    /// <param name="what">What sweeps it, to start a sentence: "An arc", "A revolution".</param>
    /// <exception cref="ArgumentOutOfRangeException">It is none, more than a full turn, or not a number.</exception>
    internal static double Degrees(Angle angle, string paramName, string what)
    {
        var degrees = angle.Degrees;
        var size = Math.Abs(degrees);
        if (!(size > Rounding))
            throw new LayerArgumentOutOfRangeException(paramName, angle, double.IsNaN(degrees)
                ? $"{what} needs an angle that is a number: more than 0° and at most 360°, or as much the other way."
                : $"{what} of {Formatting.Number(degrees)}° makes nothing: give an angle of more than 0° and at most 360°, or as much the other way.");
        // Past the full turn a sum of steps may be further out
        if (size > 360 * (1 + Checks.Hair))
            throw new LayerArgumentOutOfRangeException(paramName, angle,
                $"{what} of {Formatting.Number(degrees)}° is more than a full turn: give at most 360° either way.");
        return size > 360 - Rounding ? Math.CopySign(360, degrees) : degrees;
    }

    /// <summary>As <see cref="Degrees"/>, for a curve whose angles are a parameter without a period (a parabola's or a
    /// hyperbola's): any but none is an arc.</summary>
    internal static double Open(Angle angle, string paramName, string what)
    {
        var degrees = angle.Degrees;
        if (!double.IsFinite(degrees) || Math.Abs(degrees) <= Rounding)
            throw new LayerArgumentOutOfRangeException(paramName, angle, $"{what} of {Formatting.Number(degrees)}° makes nothing: give an angle that is finite and not 0°.");
        return degrees;
    }
}
