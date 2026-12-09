// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// How many reports have been made to the scopes that operations warn from (<see cref="InexactFits"/>,
/// <see cref="BoxFallbacks"/>, the walks at their bound), in the whole process: what work kept for another use within an
/// operation reads to tell that none was made while the work was done (decision 56201, placeholder). Work whose making
/// reported something isn't kept, as reading it again wouldn't report it again.
/// </summary>
/// <remarks>
/// A report anywhere in the process counts, on any thread and in any operation, so a reader that sees the count unchanged
/// knows that nothing it did reported; one that sees it changed may be wrong only towards keeping less. Reports are rare
/// (a fit past its tolerance, a box that fell back, a walk at its bound), so counting them costs nothing measurable.
/// </remarks>
internal static class ScopeReports
{
    private static long s_count;

    /// <summary>The reports made so far.</summary>
    internal static long Count => Interlocked.Read(ref s_count);

    /// <summary>Counts a report: the first thing each scope's <c>Report</c> does, whether or not a scope hears it.</summary>
    /// <remarks>
    /// The count must see every report, watched or not: a caller must never test for a watcher (as
    /// <c>InexactFits.IsWatched</c>) before reporting and skip the report when there is none, or must count here first. Work
    /// made under an unwatched check that skipped its report would be handed on, and a watched check reading it later
    /// wouldn't report what making it again would (decision 56202, placeholder).
    /// </remarks>
    internal static void Made() => Interlocked.Increment(ref s_count);
}
