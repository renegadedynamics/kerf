// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;

namespace Kerf;

/// <summary>
/// The cancellation of everything Kerf does on this flow of control, whether or not the call takes a token. A host that runs
/// a user's formula, or any code it can't change, wraps it once: <c>using (Cancellation.Use(token)) { … }</c>. An
/// operation given a token of its own obeys that one; one given none obeys this. It flows into parallel loops and tasks.
/// </summary>
/// <remarks>
/// <para>
/// An operation stopped this way throws <see cref="OperationCanceledException"/>, as if it had been given the token, and
/// leaves nothing changed: shapes are immutable, and a result that wasn't finished is dropped (decision 1855).
/// </para>
/// <para>
/// A scope is in force from <see cref="Use"/> until it is disposed, on the flow that opened it and in the tasks and
/// parallel loops started from it, and nowhere after: disposing it ends it everywhere, on whichever thread or task the
/// <c>Dispose</c> runs, and a task that outlives it goes back to the token that was in force outside it. Other callers,
/// on other threads, never see it.
/// </para>
/// <para>
/// Kerf has no time limits of its own: how long an operation may run is the caller's to say, with a token, or with
/// <see cref="Within"/>, a scope that cancels after a time and says so (<see cref="TimeLimitExceededException"/>). Long
/// operations are bounded by deterministic work budgets instead, the same on every machine, each a loud refusal naming
/// the budget (decision 97501).
/// </para>
/// </remarks>
public static class Cancellation
{
    // The innermost scope opened on this flow; an ended one is passed over to its parent
    private static readonly AsyncLocal<AmbientScope<Entry>?> Innermost = new();

    // A scope's token, and for one opened by Within, its time limit
    internal readonly record struct Entry(CancellationToken Token, TimeLimit? Limit);

    // The longest time a CancellationTokenSource's timer takes (CancelAfter's), about 49.7 days
    private static readonly TimeSpan LongestLimit = TimeSpan.FromMilliseconds(uint.MaxValue - 1.0);

    /// <summary>The token in force here, or <see cref="CancellationToken.None"/>.</summary>
    public static CancellationToken Current => AmbientScope<Entry>.Live(Innermost.Value)?.Value.Token ?? default;

    /// <summary>Makes <paramref name="token"/> the one in force until the result is disposed.</summary>
    public static Scope Use(CancellationToken token) => new(AmbientScope<Entry>.Open(Innermost, new Entry(token, null)));

    /// <summary>
    /// Makes the token in force, joined to a wall-clock limit of <paramref name="limit"/> from now, the one in force until
    /// the result is disposed: past the limit, what Kerf is doing inside the scope stops, as cancelled, and throws
    /// <see cref="TimeLimitExceededException"/> (an <see cref="OperationCanceledException"/>), so a limit reached is loud and
    /// told apart from a user's cancel, which still throws a plain <see cref="OperationCanceledException"/>. Nothing is
    /// changed by an operation stopped this way (decision 1855), and its result is never one to keep: a host that caches
    /// results caches neither (decision 97501). Scopes nest: the earliest limit stops the work, and the exception names it.
    /// </summary>
    /// <param name="limit">How long, from now; <see cref="Timeout.InfiniteTimeSpan"/> for no limit (the scope then only
    /// joins the token in force).</param>
    /// <returns>The scope, to dispose when the work is done.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The limit is zero or negative (and not
    /// <see cref="Timeout.InfiniteTimeSpan"/>), or more than about 49.7 days (4294967294 ms).</exception>
    /// <example>
    /// <code>
    /// using (Cancellation.Within(TimeSpan.FromSeconds(30)))
    /// {
    ///     var part = Operations.Loft(sections);   // throws TimeLimitExceededException past 30 s
    /// }
    /// </code>
    /// </example>
    public static Scope Within(TimeSpan limit)
    {
        if (limit != Timeout.InfiniteTimeSpan && (limit <= TimeSpan.Zero || limit > LongestLimit))
        {
            throw new KernelArgumentOutOfRangeException(nameof(limit), limit,
                "A time limit must be positive and at most 4294967294 ms (about 49.7 days), or Timeout.InfiniteTimeSpan for none.");
        }
        CancellationToken outer = Current;
        CancellationTokenSource source = outer.CanBeCanceled ? CancellationTokenSource.CreateLinkedTokenSource(outer) : new CancellationTokenSource();
        var timed = new TimeLimit(limit, source, outer);
        if (limit != Timeout.InfiniteTimeSpan)
        {
            source.CancelAfter(limit);
        }
        return new Scope(AmbientScope<Entry>.Open(Innermost, new Entry(source.Token, timed)), timed);
    }

    /// <summary>What <see cref="Use"/> and <see cref="Within"/> return: disposing it ends the scope, and the token that was in force outside it is again.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Entry>? _scope;
        private readonly TimeLimit? _limit;

        internal Scope(AmbientScope<Entry> scope, TimeLimit? limit = null) => (_scope, _limit) = (scope, limit);

        /// <summary>Ends the scope, wherever it is disposed: on the flow that opened it, and in the tasks started from it.</summary>
        public void Dispose()
        {
            _scope?.End(Innermost);
            _limit?.End();
        }
    }

    /// <summary>A limit set by <see cref="Within"/>: how long, the source its timer cancels, and the token in force outside it.</summary>
    internal sealed class TimeLimit(TimeSpan span, CancellationTokenSource source, CancellationToken outer)
    {
        public TimeSpan Span => span;

        // Reached: its source cancelled, and not by the token outside it (whose cancel is the caller's own)
        public bool Reached => source.IsCancellationRequested && !outer.IsCancellationRequested;

        // The timer stopped, so a scope ended early doesn't cancel later. The source isn't disposed: a task started inside
        // the scope that outlives it may still read or link its token
        public void End() => source.CancelAfter(Timeout.InfiniteTimeSpan);
    }

    /// <summary>
    /// Throws where <paramref name="token"/> is cancelled: <see cref="TimeLimitExceededException"/> where a limit set by
    /// <see cref="Within"/> in force here has been reached, else <see cref="OperationCanceledException"/>. For a host's or
    /// a script's own long loops, so that they stop as Kerf's do.
    /// </summary>
    /// <param name="token">The token to obey: an operation's own, or <see cref="Current"/>.</param>
    /// <exception cref="OperationCanceledException">The token was cancelled; a <see cref="TimeLimitExceededException"/>
    /// where the cancel was a time limit's.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void ThrowIfRequested(CancellationToken token)
    {
        if (token.IsCancellationRequested)
        {
            Throw(token);
        }
    }

    /// <summary>
    /// Throws where the token in force (<see cref="Current"/>) is cancelled, as <see cref="ThrowIfRequested(CancellationToken)"/>.
    /// For a long loop that has no progress range to ask; it costs an async-local read, so it goes at the level of an
    /// iteration that does real work, not an evaluation.
    /// </summary>
    /// <exception cref="OperationCanceledException">The token in force was cancelled; a <see cref="TimeLimitExceededException"/>
    /// where the cancel was a time limit's.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void ThrowIfRequested() => ThrowIfRequested(Current);

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Throw(CancellationToken token) => throw (Exception?)Reached(token) ?? new OperationCanceledException(token);

    // The limit reached among the Within scopes in force here, as the exception to throw; null for none. Each nested scope's
    // source is joined to the one outside it, so only the one whose own timer fired is reached
    private static TimeLimitExceededException? Reached(CancellationToken token, Exception? inner = null)
    {
        for (var scope = AmbientScope<Entry>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Entry>.Live(scope.Parent))
        {
            if (scope.Value.Limit is { Reached: true } limit)
            {
                return new TimeLimitExceededException(limit.Span, token, inner);
            }
        }
        return null;
    }

    /// <summary>
    /// A cancellation caught where the engine's work stops (a parallel loop's, which the runtime throws itself), as the
    /// caller should see it: <see cref="TimeLimitExceededException"/> where a limit set by <see cref="Within"/> in force here
    /// was reached, else itself.
    /// </summary>
    internal static OperationCanceledException Distinct(OperationCanceledException e) =>
        e is TimeLimitExceededException ? e : Reached(e.CancellationToken, e) ?? e;

    /// <summary>Throws <paramref name="e"/> as the caller should see it (<see cref="Distinct"/>): itself, its stack kept, or the time limit reached.</summary>
    [System.Diagnostics.CodeAnalysis.DoesNotReturn]
    internal static void Rethrow(OperationCanceledException e)
    {
        OperationCanceledException seen = Distinct(e);
        if (ReferenceEquals(seen, e))
        {
            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(e);
        }
        throw seen;
    }

    /// <summary>The token an operation obeys: its own if it was given one, else the one in force.</summary>
    internal static CancellationToken Effective(CancellationToken own) => own.CanBeCanceled ? own : Current;

    /// <summary>
    /// The scope of an operation given a token of its own, so that the checks deep in the engine read it. It costs nothing
    /// when the token is the one in force, as with none.
    /// </summary>
    internal static Scope Enter(CancellationToken effective) => effective == Current ? default : Use(effective);

}
