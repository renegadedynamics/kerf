// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry;

/// <summary>The one test of a rational curve's or surface's weight, shared by every maker and setter of weights.</summary>
/// <remarks>
/// OCCT tests <c>weight &lt;= gp::Resolution()</c>, false for a NaN, which then passed, and the weights, compared by
/// their differences (false again), were taken for equal and dropped: a polynomial curve for the rational one asked
/// (decision 2436 for B-splines, 2963 for Béziers). An infinite weight passed too and gave NaN points. A weight is
/// allowed only when it is above gp::Resolution() and finite. A finite weight so large that its product with a pole
/// overflows (near 1.7e308) is still allowed, and gives infinite points, as in OCCT: no file or maker comes near it (the
/// largest weight in OCCT's data is 4.1e29), and refusing it would need the poles too.
/// </remarks>
internal static class RationalWeights
{
    /// <summary>True when <paramref name="weight"/> is above gp::Resolution() and finite; false for a NaN.</summary>
    public static bool IsAllowed(double weight) => weight > Constants.Resolution() && weight < double.PositiveInfinity;
}
