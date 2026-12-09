// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// The approximations kept further from what they stand for than their tolerance, deep in the engine, for the operation
/// running them to warn of (decision 2793). Several of OCCT's routines keep an approximation that missed its tolerance
/// where there is no exact form to fall back on (an offset curve's B-spline); the routine can't fail without failing a
/// result OCCT gives, and has no way to warn, so it reports here, and the public operation around it
/// (<c>EngineOperation.Run</c>) turns what was reported into the warning <c>geometry.conversion-inexact</c>.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="Cancellation"/> is (decision 2076): it flows into the parallel loops and
/// tasks started inside it, and a report reaches every scope open on the flow, so an operation run inside another warns,
/// and so does the outer one. Every public operation that returns a <see cref="Result{T}"/> opens one where it turns the
/// engine's failures into its result (<see cref="Watched{T}"/>, decision 2797), so a report always has a scope to reach;
/// one made outside every scope is a public entry point left unwatched, and refuses the fit with
/// <c>geometry.conversion-inexact</c> as an error (<see cref="Kerf.Engine.Foundation.UnwatchedFitException"/>, an
/// <see cref="ArithmeticException"/>, decision 2990), never a failure an operation could catch and carry on from.
/// </remarks>
internal static class InexactFits
{
    private static readonly AsyncLocal<AmbientScope<Ticket>?> Innermost = new();

    // A scope's recorder and the use of it the scope holds: a recorder is reused by later scopes (Watch), each use a new
    // generation, and a report carrying an old one is dropped, as it would have reached a scope that had ended
    // An isolating scope (WatchIsolated) keeps what's reported in it from the scopes round it
    internal readonly record struct Ticket(Recorder Recorder, int Generation, bool Isolates = false);

    // Recorders kept for reuse on this thread, so that a scope allocates none of its own (unit A1b-K: a public member's scope
    // on every call). A recorder is in at most one scope at a time: taken out by Watch, put back, its generation moved on,
    // by the scope's one Dispose
    [ThreadStatic]
    private static Recorder?[]? s_pool;

    [ThreadStatic]
    private static int s_pooled;

    private const int Pooled = 8;

    /// <summary>The worst approximation reported in a scope: how far it strays, and the tolerance it was asked for.</summary>
    internal sealed class Recorder
    {
        // Locked on itself, a plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private double _ratio;

        // Which use of the recorder this is: moved on when its scope ends, so a report or a read of a scope that has ended
        // is told apart from the scope that reuses it
        private int _generation;

        internal int Generation => Volatile.Read(ref _generation);

        /// <summary>The largest distance of the worst approximation reported, the one furthest past its tolerance.</summary>
        public double Largest { get; private set; }

        /// <summary>The tolerance the worst was asked for.</summary>
        public double Tolerance { get; private set; }

        /// <summary>How many approximations were reported.</summary>
        public int Count { get; private set; }

        /// <summary>What the worst approximated, in a few words ("an offset curve").</summary>
        public string What { get; private set; } = "";

        /// <summary>
        /// The warning (<c>geometry.conversion-inexact</c>, decision 2793) for the approximations kept further off than
        /// their tolerance, the worst's figures as the values <c>largest</c> and <c>tolerance</c>; null for none.
        /// </summary>
        public Diagnostic? Warning()
        {
            if (Count == 0)
            {
                return null;
            }

            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string others = Count == 1 ? "" : string.Create(culture, $" ({Count} approximations were, this the furthest)");
            if (!double.IsFinite(Largest))
            {
                return Diagnostic.Warning(Code, string.Create(culture,
                        $"The result may be off by more than {Tolerance:G3}: an approximation of {What} couldn't be proved within its tolerance of {Tolerance:G3}, and was kept, as there was no exact form to fall back on{others}."))
                    .WithValue("tolerance", Tolerance);
            }

            return Diagnostic.Warning(Code, string.Create(culture,
                    $"The result may be off by up to {Largest:G3}: an approximation of {What} was kept up to {Largest:G3} from it, past its tolerance of {Tolerance:G3}, as there was no exact form to fall back on{others}."))
                .WithValue("largest", Largest).WithValue("tolerance", Tolerance);
        }

        internal void Add(int generation, double largest, double tolerance, string what)
        {
            lock (this)
            {
                if (generation != _generation)
                {
                    // A report from a flow its scope outlived, reaching it as it ended: nobody reads the ended scope
                    return;
                }

                Count++;
                double ratio = tolerance > 0 ? largest / tolerance : double.PositiveInfinity;
                if (Count == 1 || ratio > _ratio)
                {
                    _ratio = ratio;
                    Largest = largest;
                    Tolerance = tolerance;
                    What = what;
                }
            }
        }

        // Ends this use, if it is the one given: the next generation, and nothing recorded. False where it had ended already
        internal bool End(int generation)
        {
            lock (this)
            {
                if (generation != _generation)
                {
                    return false;
                }

                _generation++;
                Count = 0;
                _ratio = 0;
                Largest = 0;
                Tolerance = 0;
                What = "";
                return true;
            }
        }
    }

    /// <summary>Opens a scope that records what's reported inside it until it is disposed.</summary>
    public static Scope Watch() => Open(isolates: false);

    /// <summary>
    /// Opens a scope that records what's reported inside it until it is disposed, and keeps it from the scopes round it:
    /// for a figure worked out on the side of an operation, whose fits are that figure's to judge, not the operation's
    /// result's to warn of (the mesh's volume check, decision 54001). The isolation is the scope's and ends with it: once
    /// it is disposed, a report made on the flow (one from work that outlived it) reaches the scopes round it as any does.
    /// </summary>
    public static Scope WatchIsolated() => Open(isolates: true);

    private static Scope Open(bool isolates)
    {
        Recorder recorder = s_pooled > 0 ? s_pool![--s_pooled]! : new Recorder();
        int generation = recorder.Generation;
        return new Scope(AmbientScope<Ticket>.Open(Innermost, new Ticket(recorder, generation, isolates)), recorder, generation);
    }

    // A recorder its scope has ended, back for reuse on this thread
    private static void Return(Recorder recorder)
    {
        s_pool ??= new Recorder?[Pooled];
        if (s_pooled < Pooled)
        {
            s_pool[s_pooled++] = recorder;
        }
    }

    /// <summary>
    /// Reports an approximation of <paramref name="what"/> kept up to <paramref name="largest"/> from it (a proved bound;
    /// infinite where none could be proved) where it was asked for <paramref name="tolerance"/>, to every scope open on
    /// this flow, out to the first that isolates (<see cref="WatchIsolated"/>).
    /// </summary>
    /// <exception cref="Kerf.Engine.Foundation.UnwatchedFitException">No scope is open: the public operation running this
    /// didn't open one (decision 2797). The fit can't be warned of, so it is refused with <c>geometry.conversion-inexact</c>
    /// as an error, as an <see cref="ArithmeticException"/> (decision 2990), not a programming error.</exception>
    public static void Report(double largest, double tolerance, string what)
    {
        ScopeReports.Made();
        var innermost = AmbientScope<Ticket>.Live(Innermost.Value);
        if (innermost is null)
        {
            Expect($"a report of {what}");
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string kept = double.IsFinite(largest)
                ? string.Create(culture, $"up to {largest:G3} from it, past its tolerance of {tolerance:G3}")
                : string.Create(culture, $"by an amount that couldn't be bounded within its tolerance of {tolerance:G3}");
            var error = Diagnostic.Error(Code, string.Create(culture,
                $"An approximation of {what} was kept {kept}, where nothing could warn of it: the result can't be trusted to its tolerance, so it is refused."))
                .WithValue("tolerance", tolerance);
            throw new Kerf.Engine.Foundation.UnwatchedFitException(double.IsFinite(largest) ? error.WithValue("largest", largest) : error);
        }

        for (var scope = innermost; scope is not null; scope = AmbientScope<Ticket>.Live(scope.Parent))
        {
            scope.Value.Recorder.Add(scope.Value.Generation, largest, tolerance, what);
            if (scope.Value.Isolates)
            {
                break;
            }
        }
    }

    /// <summary>
    /// Runs <paramref name="operation"/> inside a scope, its result given the warning for what was reported in it
    /// (<see cref="Recorder.Warning"/>): what every public operation's boundary wraps its work in (decision 2797). An
    /// expected failure that escapes the work (<see cref="ExpectedFailures.Is"/>: a measure it needed that couldn't be
    /// confirmed, say) is its result's error, as at every public boundary (decision 42003): a member that returns a result
    /// never throws one.
    /// </summary>
    public static Result<T> Watched<T>(Func<Result<T>> operation)
    {
        using Scope scope = Watch();
        Result<T> result;
        try
        {
            result = operation();
        }
        catch (Exception e) when (ExpectedFailures.Is(e))
        {
            result = Result<T>.Failure(ExpectedFailures.DiagnosticOf(e));
        }

        return scope.Recorded.Warning() is { } warning ? result.WithWarning(warning) : result;
    }

    /// <summary>Whether a scope is open on this flow: what the tests of the public boundaries check.</summary>
    internal static bool IsWatched => AmbientScope<Ticket>.Live(Innermost.Value) is not null;

    // The tests' hook (the review of f476fc251): while set on a flow, every fit proved and every report made on it outside
    // a scope is noted with where it was made, so a sweep of the public operations finds any boundary left unwatched
    // whether or not a fit there happened to miss its tolerance
    private static readonly AsyncLocal<Check?> Checking = new();

    /// <summary>What the tests' hook found: the fits measured inside a scope, and where one was outside every scope.</summary>
    internal sealed class Check
    {
        private int _watched;

        /// <summary>How many fits were measured inside a scope.</summary>
        public int Watched => Volatile.Read(ref _watched);

        /// <summary>Where a fit was measured, or a report made, outside every scope.</summary>
        public List<string> Unwatched { get; } = [];

        internal void Note(string what)
        {
            if (IsWatched)
            {
                Interlocked.Increment(ref _watched);
                return;
            }

            lock (Unwatched)
            {
                Unwatched.Add($"{what}, at{Environment.NewLine}{new System.Diagnostics.StackTrace(2, false)}");
            }
        }
    }

    /// <summary>For the tests: notes, until disposed, every fit proved (<see cref="Expect"/>) and every report made on this
    /// flow, and whether a scope was open.</summary>
    internal static IDisposable CheckWatched(out Check check)
    {
        var found = new Check();
        Check? before = Checking.Value;
        Checking.Value = found;
        check = found;
        return new Restore(() => Checking.Value = before);
    }

    /// <summary>
    /// Says that a fit of <paramref name="what"/> is being measured here, which only a watched operation may do: under the
    /// tests' hook (<see cref="CheckWatched"/>) noted; otherwise nothing.
    /// </summary>
    internal static void Expect(string what) => Checking.Value?.Note(what);

    private sealed class Restore(Action restore) : IDisposable
    {
        public void Dispose() => restore();
    }

    // geometry.conversion-inexact, as GeometryDiagnostics.ConversionInexact names it
    private static readonly DiagnosticCode Code = new("geometry.conversion-inexact");

    /// <summary>What <see cref="Watch"/> returns: its recorder, and disposing it ends the scope.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Ticket>? _scope;
        private readonly Recorder _recorder;
        private readonly int _generation;

        internal Scope(AmbientScope<Ticket> scope, Recorder recorder, int generation)
        {
            _scope = scope;
            _recorder = recorder;
            _generation = generation;
        }

        /// <summary>What was reported in the scope, read while it is open.</summary>
        /// <exception cref="InvalidOperationException">The scope has ended: its recorder is another scope's now.</exception>
        public Recorder Recorded => _recorder.Generation == _generation
            ? _recorder
            : throw new InvalidOperationException("The scope's recorder was read after the scope ended: read it inside the scope.");

        /// <summary>Ends the scope, wherever it is disposed, and puts its recorder back for reuse, once.</summary>
        public void Dispose()
        {
            if (_scope is null)
            {
                return;
            }

            _scope.End(Innermost);
            if (_recorder.End(_generation))
            {
                Return(_recorder);
            }
        }
    }
}
