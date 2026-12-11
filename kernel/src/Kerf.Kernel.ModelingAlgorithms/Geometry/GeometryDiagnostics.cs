// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>The codes of geometry: curves and surfaces made, converted, approximated and intersected: <c>geometry.*</c>, one property per code (design-rules 1, N7).</summary>
public static class GeometryDiagnostics
{
    /// <summary>No B-spline fits the points within the options: <c>geometry.approximation-failed</c>.</summary>
    public static DiagnosticCode ApproximationFailed { get; } = new("geometry.approximation-failed");

    /// <summary>A curve couldn't be constructed from its data (OCCT's <c>gce_ErrorType</c>): <c>geometry.construction-failed</c>.</summary>
    public static DiagnosticCode ConstructionFailed { get; } = new("geometry.construction-failed");

    /// <summary>The curve couldn't be converted: <c>geometry.conversion-failed</c>.</summary>
    public static DiagnosticCode ConversionFailed { get; } = new("geometry.conversion-failed");

    /// <summary>
    /// No approximation of the curve within the tolerance was found, checked densely, even piece by piece:
    /// <c>geometry.conversion-inexact</c>, with the largest distance found as its value <c>largest</c> and the tolerance
    /// as <c>tolerance</c>. Also a warning on an operation's result where the engine kept an approximation further off than
    /// its tolerance with no exact form to fall back on (an offset curve's or surface's B-spline in healing, a loft or a
    /// sweep), the worst's figures as the same values (decision 2793).
    /// </summary>
    public static DiagnosticCode ConversionInexact { get; } = new("geometry.conversion-inexact");

    /// <summary>No B-spline passes through the points: <c>geometry.interpolation-failed</c>.</summary>
    public static DiagnosticCode InterpolationFailed { get; } = new("geometry.interpolation-failed");

    /// <summary>The extrema of a distance couldn't be computed, or aren't points: <c>geometry.extrema-failed</c>.</summary>
    public static DiagnosticCode ExtremaFailed { get; } = new("geometry.extrema-failed");

    /// <summary>The intersection couldn't be computed: <c>geometry.intersection-failed</c>.</summary>
    public static DiagnosticCode IntersectionFailed { get; } = new("geometry.intersection-failed");

    /// <summary>The curves to join don't meet end to end: <c>geometry.not-connected</c>.</summary>
    public static DiagnosticCode NotConnected { get; } = new("geometry.not-connected");

    /// <summary>A solver that failed: <c>geometry.tangents-failed</c>.</summary>
    public static DiagnosticCode TangentsFailed { get; } = new("geometry.tangents-failed");

    /// <summary>
    /// A warning: an intersection's walk went to its bound of 250,000 points without seeing its line close (decision 3019):
    /// <c>geometry.walk-at-bound</c>, with the walks cut to their first round, where they came back on their own start, as
    /// its value <c>cut</c>, and those kept as they were, a line far longer than it should be, as <c>kept</c>.
    /// </summary>
    public static DiagnosticCode WalkAtBound { get; } = new("geometry.walk-at-bound");

    /// <summary>A warning: the curve lies in the surface, so they meet along it, not at points: <c>geometry.curve-in-surface</c>.</summary>
    public static DiagnosticCode CurveInSurface { get; } = new("geometry.curve-in-surface");

    /// <summary>A warning: the curves overlap along a stretch, not at points: <c>geometry.curves-overlap</c>.</summary>
    public static DiagnosticCode CurvesOverlap { get; } = new("geometry.curves-overlap");
}
