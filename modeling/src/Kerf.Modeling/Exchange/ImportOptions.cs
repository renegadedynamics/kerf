using Kerf.Exchange;

namespace Kerf.Modeling;

/// <summary>
/// How an importer reads (<see cref="Importers"/>): the limits for data that may be hostile or broken, and a name for the
/// data in the messages.
/// </summary>
public sealed record ImportOptions
{
    /// <summary>The defaults: <see cref="ReadLimits.Default"/>, and the data named by the reader.</summary>
    public static ImportOptions Default { get; } = new();

    /// <summary>The limits past which the data is refused with <c>exchange.limit-exceeded</c>.</summary>
    public ReadLimits Limits { get; init; } = ReadLimits.Default;

    /// <summary>
    /// What STEP's messages call the data ("Could not import <i>name</i>: …"): for a stream, "STEP data" if null; for a file,
    /// its full path if null. The other formats' messages don't name their data.
    /// </summary>
    public string? Name { get; init; }
}
