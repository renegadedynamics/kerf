namespace Kerf.Modeling;

/// <summary>
/// Kerf's one rule for tangent and curvature continuity (decision 92403): what a loft's Tangent and Curvature ends are
/// held to (decisions 3260, 3263), what a <see cref="BridgeCurve"/> is held to at its ends, and a <see cref="Patch"/>'s
/// curvature edges (decision 93101).
/// </summary>
internal static class ContinuityRule
{
    /// <summary>How closely two tangent directions must agree to be G1, in radians (the loft's tangent ends).</summary>
    internal const double AngularTolerance = 1e-7;

    /// <summary>
    /// How closely two curvatures must agree to be G2: their difference (as vectors) over the larger of the two curvatures
    /// and one over the size of what is made (the loft's Curvature ends, decision 3260).
    /// </summary>
    internal const double CurvatureTolerance = 1e-6;

    /// <summary>
    /// The relative curvature difference by the rule: |k1 - k2| over the larger of |k1|, |k2| and 1/<paramref name="size"/>.
    /// </summary>
    internal static double CurvatureError(Vector3D k1, Vector3D k2, double size) =>
        (k1 - k2).Magnitude / Math.Max(Math.Max(k1.Magnitude, k2.Magnitude), 1 / size);

    /// <summary>
    /// The relative curvature difference by the same rule for two surfaces at a point: <paramref name="difference"/>, the
    /// largest difference of their normal curvatures over every direction (1/mm), over the larger of their largest
    /// curvatures <paramref name="k1"/>, <paramref name="k2"/> and 1/<paramref name="size"/> (a <see cref="Patch"/>'s
    /// curvature edges, decision 93101).
    /// </summary>
    internal static double CurvatureError(double difference, double k1, double k2, double size) =>
        Math.Abs(difference) / Math.Max(Math.Max(Math.Abs(k1), Math.Abs(k2)), 1 / size);

    /// <summary>
    /// The relative difference of two rates of change of curvature (dk/ds, as vectors), by the same rule one order up:
    /// over the larger of the two rates, the larger curvature over <paramref name="size"/> and 1/size².
    /// </summary>
    internal static double CurvatureRateError(Vector3D j1, Vector3D j2, double curvature, double size) =>
        (j1 - j2).Magnitude / Math.Max(Math.Max(j1.Magnitude, j2.Magnitude), Math.Max(curvature / size, 1 / (size * size)));
}
