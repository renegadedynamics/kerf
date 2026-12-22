namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// What a solve reports, made as Kerf's diagnostics: the code, the words, the constraints and entities concerned in
/// <see cref="Diagnostic.Ids"/>, the most concerned first, and the numbers a program needs in
/// <see cref="Diagnostic.Values"/> (sketching/docs/diagnostics.md).
/// </summary>
internal static class Issue
{
    public static Diagnostic Error(DiagnosticCode code, string message, IEnumerable<string> ids) =>
        Diagnostic.Error(code, message).WithIds(ids);

    public static Diagnostic Warning(DiagnosticCode code, string message, IEnumerable<string> ids) =>
        Diagnostic.Warning(code, message).WithIds(ids);

    /// <summary>
    /// The diagnostic carrying <paramref name="value"/> by <paramref name="name"/> where it is finite. A value that isn't
    /// (a residual that is NaN after a solve that went wrong) has no number to give; the words say it as it is.
    /// </summary>
    public static Diagnostic With(Diagnostic diagnostic, string name, double value) =>
        double.IsFinite(value) ? diagnostic.WithValue(name, value) : diagnostic;
}
