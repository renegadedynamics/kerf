namespace Kerf.Modeling;

/// <summary>Tolerances used throughout build123d.</summary>
public static class Constants
{
    /// <summary>The default geometric tolerance (1e-6).</summary>
    public const double Tolerance = 1e-6;

    /// <summary>The number of decimal places <see cref="Tolerance"/> resolves (6).</summary>
    public const int ToleranceDigits = 6;

    /// <summary>A looser tolerance (1e-2), used for example as the default bounding box gap.</summary>
    public const double LooseTolerance = 1e-2;

    /// <summary>The angular tolerance the modeling layer's axis tests took when none was given (1e-5°): give it to the kernel's
    /// <c>Axis3D.IsParallel</c>, <c>IsNormal</c>, <c>IsOpposite</c> and <c>IsCoaxial</c>, which take theirs explicitly.</summary>
    public static Angle AngularTolerance { get; } = Angle.FromDegrees(1e-5);

    /// <summary>
    /// How far apart two points, or two vectors, may be for <c>IsNear</c> when no tolerance is given: 1e-5 (model units),
    /// the reach of the five-decimal-place rounding <c>IsNear</c> was before 0.11 (decision 53001), so what was near stays
    /// near. Positions and offsets compare by distance; directions by <see cref="NearAngularTolerance"/>.
    /// </summary>
    public const double NearTolerance = 1e-5;

    /// <summary>
    /// How far apart two directions may turn for <c>IsNear</c> when no tolerance is given: 1e-5 radians (about
    /// 5.7e-4°), the angle that moves a unit direction's tip by <see cref="NearTolerance"/>, so a direction and its unit
    /// vector are near alike (decision 53001). It is looser than <see cref="AngularTolerance"/>, the parallel tests'.
    /// </summary>
    public static Angle NearAngularTolerance { get; } = Angle.FromRadians(1e-5);

    /// <summary>Decimal places the rounded comparers (<c>PointComparer.Rounded</c>, <c>PlacementComparer.Rounded</c>)
    /// round to (5).</summary>
    internal const int KeyDigits = ToleranceDigits - 1;

    internal const double DegToRad = Math.PI / 180.0;
    internal const double RadToDeg = 180.0 / Math.PI;
}
