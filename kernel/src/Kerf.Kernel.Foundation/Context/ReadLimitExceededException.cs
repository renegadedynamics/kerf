// New in Kerf (Swarf's request 70, decisions 7003 and 7008): a read refused whole past one of its limits. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// A read refused whole past one of its limits, met deep in the translation: the read's own bounds (a STEP read's
/// expansion, decision 7003) and, while a read is in progress (<see cref="InRead"/>), the engine's own guards on a shape
/// (decision 7008). It passes the catches that turn an entity's failure into a missing entity, as it is neither one of
/// the engine's failures nor of a bug's kinds, and the read gives it as its failure, <c>exchange.limit-exceeded</c> with
/// the <see cref="Count"/> and the <see cref="Limit"/>. A part of the data left out with nothing said, or a model reported
/// as read with its root missing, is what it prevents.
/// </summary>
/// <param name="message">The words of the read's failure, saying what was counted and the limit.</param>
/// <param name="count">What was counted, at least (the walk or the charge stops once past the limit).</param>
/// <param name="limit">The limit passed.</param>
internal sealed class ReadLimitExceededException(string message, long count, long limit) : Exception(message)
{
    // Whether a read is in progress on this flow, so that the engine's own guards refuse the read rather than the entity
    private static readonly ContextKey<bool> InReadKey = new("Read.InProgress", false);

    /// <summary>What was counted, at least.</summary>
    public long Count { get; } = count;

    /// <summary>The limit passed.</summary>
    public long Limit { get; } = limit;

    /// <summary>
    /// Whether a read is in progress on this flow (<see cref="EnterRead"/>): then a guard of the engine's own that would
    /// fail one entity throws this instead, refusing the whole read.
    /// </summary>
    public static bool InRead => InReadKey.Value;

    /// <summary>A read in progress until the scope is disposed, on this flow and the tasks started from it.</summary>
    public static OperationContext.Scope EnterRead() => OperationContext.Begin(InReadKey, true);
}
