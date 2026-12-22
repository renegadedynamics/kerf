// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>
/// The kernel's standard tolerances, OCCT's <c>Precision</c>: what two points, angles or parameters must differ by to be
/// told apart. Options take a tolerance where OCCT takes one; these are the usual values.
/// </summary>
/// <remarks>The derived values are computed as OCCT computes them, so they equal the engine's to the bit.</remarks>
public static class Tolerances
{
    /// <summary>Two points closer than this are the same point: 1e-7 (model units). OCCT's <c>Precision::Confusion</c>.</summary>
    public const double Linear = 1e-7;

    /// <summary>Two directions at a smaller angle are parallel: 1e-12 radians. OCCT's <c>Precision::Angular</c>.</summary>
    public static Angle Angular { get; } = Angle.FromRadians(AngularRadians);

    /// <summary><see cref="Angular"/> as a number of radians, for the engine's own code (unit ANG: the public API holds angles as <see cref="Angle"/>).</summary>
    internal const double AngularRadians = 1e-12;

    /// <summary>A distance tolerance checked: zero or more, else <see cref="ArgumentOutOfRangeException"/> (NaN too).</summary>
    internal static double CheckedDistance(double tolerance, string name) =>
        tolerance >= 0 ? tolerance : throw new KernelArgumentOutOfRangeException(name, tolerance, "A tolerance is a distance, zero or more.");

    /// <summary>An angular tolerance checked: zero or more, else <see cref="ArgumentOutOfRangeException"/>.</summary>
    internal static Angle CheckedAngle(Angle tolerance, string name) =>
        tolerance.Radians >= 0 ? tolerance : throw new KernelArgumentOutOfRangeException(name, tolerance, "An angular tolerance is an angle, zero or more.");

    /// <summary>A value larger than any coordinate: 2e100. OCCT's <c>Precision::Infinite</c>.</summary>
    public const double Infinite = 2e100;

    /// <summary>Two parameters closer than this are the same, for a curve or surface of ordinary parametrisation:
    /// <see cref="Linear"/> × 0.01. OCCT's <c>Precision::PConfusion</c>.</summary>
    public static double Parametric { get; } = Linear * 0.01;

    /// <summary>The usual tolerance of an approximation: <see cref="Linear"/> × 10. OCCT's
    /// <c>Precision::Approximation</c>.</summary>
    public static double Approximation { get; } = Linear * 10.0;

    /// <summary>The usual tolerance of an intersection: <see cref="Linear"/> × 0.01. OCCT's
    /// <c>Precision::Intersection</c>.</summary>
    public static double Intersection { get; } = Linear * 0.01;
}
