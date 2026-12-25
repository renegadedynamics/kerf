namespace Kerf.Modeling;

/// <summary>
/// What is said of input that builds, but likely not what was meant (GitHub issues 122 to 128, kernel decisions 3675 to
/// 3678): each looks at what was given, and raises a warning or a note without changing what is built.
/// </summary>
internal static partial class QuietChecks
{
    // The tilt, in radians, past which a direction is off one it should follow: 1°, as a sweep's own tilt is said
    internal static readonly double Leaning = SweepChecks.TiltSaid.Radians;

    internal static string Text(FormattableString text) => FormattableString.Invariant(text);
}
