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
/// the budget (decision 3694).
/// </para>
/// </remarks>
public static class Cancellation
{
    // The innermost scope opened on this flow; an ended one is passed over to its parent
    private static readonly AsyncLocal<AmbientScope<Entry>?> Innermost = new();

    // A scope's token; the nearest limit set by Within in force where it was opened (its own, for a Within's scope); whether
    // it is that Within's own scope; and whether its token is one Kerf joined to the token in force (so its cancel may be
    // the limit's), not a caller's own; and what counts the work done inside it, or null
    internal readonly record struct Entry(CancellationToken Token, TimeLimit? Limit, bool Own = false, bool Joined = false, Action<int>? Counted = null);

    // The longest time a CancellationTokenSource's timer takes (CancelAfter's), about 49.7 days
    private static readonly TimeSpan LongestLimit = TimeSpan.FromMilliseconds(uint.MaxValue - 1.0);

    /// <summary>The token in force here, or <see cref="CancellationToken.None"/>.</summary>
    public static CancellationToken Current => AmbientScope<Entry>.Live(Innermost.Value)?.Value.Token ?? default;

    // The nearest limit in force here, or null
    private static TimeLimit? NearestLimit => AmbientScope<Entry>.Live(Innermost.Value)?.Value.Limit;

    // What counts the work here, or null
    private static Action<int>? NearestCounted => AmbientScope<Entry>.Live(Innermost.Value)?.Value.Counted;

    /// <summary>
    /// Makes <paramref name="token"/> the one in force until the result is disposed. A limit set by <see cref="Within"/>
    /// around it still stops the work inside (decision 3694).
    /// </summary>
    public static Scope Use(CancellationToken token) => new(AmbientScope<Entry>.Open(Innermost, new Entry(token, NearestLimit, Counted: NearestCounted)));

    /// <summary>
    /// As <see cref="Use"/>, for a token Kerf made by joining the token in force to its own (a construction's budget): its
    /// cancel is read as the limit's where a limit is reached. <paramref name="counted"/>: called with the work done inside, on whichever
    /// thread, one for each check and what <see cref="Count"/> is given, so that one engine call can be held to a count, the same on every machine.
    /// </summary>
    internal static Scope UseJoined(CancellationToken token, Action<int>? counted = null) =>
        new(AmbientScope<Entry>.Open(Innermost, new Entry(token, NearestLimit, Joined: true, Counted: counted ?? NearestCounted)));

    /// <summary>
    /// Makes the token in force, joined to a wall-clock limit of <paramref name="limit"/> from now, the one in force until
    /// the result is disposed: past the limit, what Kerf is doing inside the scope stops, as cancelled, and throws
    /// <see cref="TimeLimitExceededException"/> (an <see cref="OperationCanceledException"/>), so a limit reached is loud and
    /// told apart from a user's cancel, which still throws a plain <see cref="OperationCanceledException"/>. An operation
    /// inside given a token of its own obeys the limit too. Nothing is changed by an operation stopped this way (decision
    /// 1855), and its result is never one to keep: a host that caches results caches neither (decision 3694). Scopes nest:
    /// the earliest limit stops the work, and the exception names it. A limit under a millisecond has passed as the scope
    /// opens. The limit is read on the clock at every check as well as by its timer, so a timer that comes late on a busy
    /// machine doesn't let the work run past it.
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
    public static Scope Within(TimeSpan limit) => WithinOn(limit, null);

    /// <summary>
    /// For tests: as <see cref="Within"/>, the limit read on <paramref name="clock"/> at every check and by no
    /// timer, as where the thread pool is too busy to run one, so a test says at which check it passes (decision 3462).
    /// </summary>
    internal static Scope WithinOn(TimeSpan limit, TimeProvider? clock)
    {
        if (limit != Timeout.InfiniteTimeSpan && (limit <= TimeSpan.Zero || limit > LongestLimit))
        {
            throw new KernelArgumentOutOfRangeException(nameof(limit), limit,
                "A time limit must be positive and at most 4294967294 ms (about 49.7 days), or Timeout.InfiniteTimeSpan for none.");
        }
        CancellationToken outer = Current;
        CancellationTokenSource source = outer.CanBeCanceled ? CancellationTokenSource.CreateLinkedTokenSource(outer) : new CancellationTokenSource();
        var timed = new TimeLimit(limit, source, outer, NearestLimit, clock ?? TimeProvider.System);
        if (limit != Timeout.InfiniteTimeSpan)
        {
            // Under a millisecond the timer's due time rounds to none, but still goes by the thread pool's timer: cancelled
            // here, so it has passed as the scope opens, on any machine
            if (limit < TimeSpan.FromMilliseconds(1))
            {
                source.Cancel();
            }
            else if (clock is null)
            {
                source.CancelAfter(limit);
            }
        }
        return new Scope(AmbientScope<Entry>.Open(Innermost, new Entry(source.Token, timed, Own: true, Counted: NearestCounted)), timed);
    }

    /// <summary>What <see cref="Use"/> and <see cref="Within"/> return: disposing it ends the scope, and the token that was in force outside it is again.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Entry>? _scope;
        private readonly TimeLimit? _limit;

        internal Scope(AmbientScope<Entry> scope, TimeLimit? limit = null) => (_scope, _limit) = (scope, limit);

        /// <summary>For tests: the source a <see cref="Within"/> scope's limit is joined by, to see it go once the scope ends.</summary>
        internal CancellationTokenSource? LimitSourceForTests => _limit?.Source;

        /// <summary>Ends the scope, wherever it is disposed: on the flow that opened it, and in the tasks started from it.</summary>
        public void Dispose()
        {
            _scope?.End(Innermost);
            _limit?.End();
        }
    }

    /// <summary>
    /// A limit set by <see cref="Within"/>: how long, the source its timer cancels, the token in force outside it, the limit
    /// outside it, and when it ends (a timestamp of its clock, read at every check: decision 3694).
    /// </summary>
    internal sealed class TimeLimit(TimeSpan span, CancellationTokenSource source, CancellationToken outer, TimeLimit? parent, TimeProvider clock)
    {
        private readonly long _ends = span == Timeout.InfiniteTimeSpan ? long.MaxValue
            : clock.GetTimestamp() + (long)Math.Ceiling(span.TotalSeconds * clock.TimestampFrequency);

        private volatile bool _ended;

        public TimeSpan Span => span;

        public TimeLimit? Parent => parent;

        public CancellationToken Token => source.Token;

        public CancellationTokenSource Source => source;

        /// <summary>
        /// Reached: its time has passed (by its timer, or by the clock, its source then cancelled here so the tokens joined
        /// to it see it too), and the token outside it isn't cancelled (whose cancel is the caller's own). False once ended.
        /// </summary>
        public bool Reached
        {
            get
            {
                if (_ended || outer.IsCancellationRequested)
                {
                    return false;
                }
                if (source.IsCancellationRequested)
                {
                    return true;
                }
                if (_ends == long.MaxValue || clock.GetTimestamp() < _ends)
                {
                    return false;
                }
                try
                {
                    source.Cancel();
                }
                catch (ObjectDisposedException)
                {
                    return false;
                }
                return true;
            }
        }

        // Ended with its scope: the timer is stopped and the source disposed, which takes its registration off the token
        // outside it (a scope under a long-lived token kept it otherwise). A task started inside that outlives the scope
        // may still read its token, which stays as it was
        public void End()
        {
            _ended = true;
            source.Dispose();
        }
    }

    // The nearest limit reached among those in force here, or null; each nested limit's source is joined to the one
    // outside it, so only the one whose own time has passed is reached
    private static TimeLimit? ReachedLimit() => ReachedLimit(NearestLimit);

    private static TimeLimit? ReachedLimit(TimeLimit? nearest)
    {
        for (TimeLimit? limit = nearest; limit is not null; limit = limit.Parent)
        {
            if (limit.Reached)
            {
                return limit;
            }
        }
        return null;
    }

    /// <summary>Whether a limit set by <see cref="Within"/> in force here has been reached, for an engine's user-break check.</summary>
    internal static bool LimitReached() => Innermost.Value is not null && ReachedLimit() is not null;

    /// <summary>
    /// Throws where <paramref name="token"/> is cancelled, or where a limit set by <see cref="Within"/> in force here has
    /// been reached: <see cref="TimeLimitExceededException"/> for the limit, <see cref="OperationCanceledException"/> for a
    /// caller's cancel (a token cancelled that isn't the limit's, though a limit was reached too). For a host's or a
    /// script's own long loops, so that they stop as Kerf's do. Costs an async-local read, so it goes at the level of an
    /// iteration that does real work, not an evaluation.
    /// </summary>
    /// <param name="token">The token to obey: an operation's own, or <see cref="Current"/>.</param>
    /// <exception cref="OperationCanceledException">The token was cancelled; a <see cref="TimeLimitExceededException"/>
    /// where a time limit was reached.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void ThrowIfRequested(CancellationToken token)
    {
        if (token.IsCancellationRequested || (Innermost.Value is not null && Stopped()))
        {
            Throw(token);
        }
    }

    /// <summary>
    /// Throws where the token in force (<see cref="Current"/>) is cancelled, or a limit in force reached, as
    /// <see cref="ThrowIfRequested(CancellationToken)"/>.
    /// </summary>
    /// <exception cref="OperationCanceledException">The token in force was cancelled; a <see cref="TimeLimitExceededException"/>
    /// where a time limit was reached.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void ThrowIfRequested() => ThrowIfRequested(Current);

    // The check counted, where a scope counts them, and whether a limit is reached
    private static bool Stopped()
    {
        if (AmbientScope<Entry>.Live(Innermost.Value) is not { } scope)
        {
            return false;
        }
        scope.Value.Counted?.Invoke(1);
        return ReachedLimit(scope.Value.Limit) is not null;
    }

    /// <summary>Work about to be done that the checks alone don't show, for a scope that counts it (<see cref="UseJoined"/>); then a check.</summary>
    internal static void Count(int work)
    {
        NearestCounted?.Invoke(work);
        ThrowIfRequested();
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Throw(CancellationToken token) => throw As(token, null);

    // The exception for a stop seen on token: the limit's where one in force is reached and the cancel isn't a caller's own
    private static OperationCanceledException As(CancellationToken token, Exception? inner)
    {
        if (ReachedLimit() is not { } reached)
        {
            return inner as OperationCanceledException ?? new OperationCanceledException(token);
        }
        // A caller's own token cancelled inside the limit (one in force from a scope that isn't the limit's or Kerf's joined
        // one, or one given that isn't in force at all) is the caller's cancel, not the limit's
        bool inForce = false;
        for (var scope = AmbientScope<Entry>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Entry>.Live(scope.Parent))
        {
            Entry entry = scope.Value;
            inForce |= entry.Token == token;
            if (entry.Own)
            {
                break;
            }
            if (!entry.Joined && entry.Token.IsCancellationRequested)
            {
                return inner as OperationCanceledException ?? new OperationCanceledException(token);
            }
        }
        if (!inForce && token.IsCancellationRequested && !IsLimitToken(token, reached))
        {
            return inner as OperationCanceledException ?? new OperationCanceledException(token);
        }
        return new TimeLimitExceededException(reached.Span, token, inner);
    }

    private static bool IsLimitToken(CancellationToken token, TimeLimit? limit)
    {
        for (; limit is not null; limit = limit.Parent)
        {
            if (limit.Token == token)
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>
    /// A cancellation caught where the engine's work stops (a parallel loop's, which the runtime throws itself), as the
    /// caller should see it: <see cref="TimeLimitExceededException"/> where a limit set by <see cref="Within"/> in force here
    /// was reached and the cancel isn't a caller's own, else itself.
    /// </summary>
    internal static OperationCanceledException Distinct(OperationCanceledException e) =>
        e is TimeLimitExceededException ? e : As(e.CancellationToken, e);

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
