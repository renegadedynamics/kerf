// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf;

/// <summary>
/// A wall-clock limit set with <see cref="Cancellation.Within"/> was reached, and what Kerf was doing inside it stopped
/// (decision 97501). It is a cancellation: nothing was changed (decision 1855), and there is no result to keep or cache, as
/// the same work may finish on a quieter machine or given longer. It is told apart from a user's cancel, which throws a plain
/// <see cref="OperationCanceledException"/>, so a limit reached is loud.
/// </summary>
public sealed class TimeLimitExceededException : OperationCanceledException
{
    /// <summary>A limit of <paramref name="limit"/> reached, observed on <paramref name="token"/>.</summary>
    /// <param name="limit">The limit set with <see cref="Cancellation.Within"/>.</param>
    /// <param name="token">The token whose cancel stopped the work.</param>
    /// <param name="inner">The cancellation the work threw, where it threw one first; or null.</param>
    public TimeLimitExceededException(TimeSpan limit, CancellationToken token = default, Exception? inner = null)
        : base(string.Create(CultureInfo.InvariantCulture,
                             $"The time limit of {limit.TotalSeconds:0.###} s set with Cancellation.Within was reached, so the work was stopped; nothing was changed."),
               inner, token)
    {
        Limit = limit;
    }

    /// <summary>The limit that was reached.</summary>
    public TimeSpan Limit { get; }
}
