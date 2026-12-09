// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf;

/// <summary>
/// The boundary of a public member that returns a <see cref="Result{T}"/> where its work can meet an expected failure
/// (batch A1b, unit A1b-K; decision 42001): the work runs inside a scope that watches for approximations kept past their
/// tolerance (<see cref="InexactFits"/>, decision 2797), whose warning the result carries, and the engine's expected
/// failures that carry a diagnostic become the result's error. Misuse (an argument or a state refused), cancellation and
/// bugs go on as thrown.
/// </summary>
internal static class ExpectedFailures
{
    /// <summary>
    /// Whether an exception is one of the engine's expected failures that carry their diagnostic: a measure that couldn't be
    /// confirmed (decision 2460), a point the classifier couldn't decide (2941), a fit kept past its tolerance where nothing
    /// watched (2990), a point by length that can't be given (2988). No public member lets one escape (decision 42003).
    /// </summary>
    internal static bool Is(Exception exception) =>
        exception is UnconfirmedMeasureException or UndecidedPointException or UnwatchedFitException or LengthPastEndException;

    /// <summary>The diagnostic an expected failure carries (<see cref="Is"/>).</summary>
    internal static Diagnostic DiagnosticOf(Exception exception) => exception switch
    {
        UnconfirmedMeasureException e => e.Diagnostic,
        UndecidedPointException e => e.Diagnostic,
        UnwatchedFitException e => e.Diagnostic,
        LengthPastEndException e => e.Diagnostic,
        _ => throw new System.Diagnostics.UnreachableException("Not an expected failure: " + exception.GetType().Name, exception),
    };

    /// <summary>Runs <paramref name="work"/> at a public boundary: its value, or its expected failure, as a result.</summary>
    internal static Result<T> Run<T>(Func<T> work)
    {
        using InexactFits.Scope fits = InexactFits.Watch();
        Result<T> result;
        try
        {
            result = work();
        }
        catch (Exception e) when (Is(e))
        {
            result = Result<T>.Failure(DiagnosticOf(e));
        }

        return fits.Recorded.Warning() is { } warning ? result.WithWarning(warning) : result;
    }

    /// <summary>
    /// <see cref="InexactFits.Watched{T}"/> for an operation whose result has no value (a writer's): its work inside a scope,
    /// an expected failure on the way its error, and a fit kept past its tolerance its warning, once.
    /// </summary>
    internal static Result Watched(Func<Result> work)
    {
        using InexactFits.Scope fits = InexactFits.Watch();
        Result result;
        try
        {
            result = work();
        }
        catch (Exception e) when (Is(e))
        {
            return Result.Failure(DiagnosticOf(e));
        }

        return result.IsSuccess && fits.Recorded.Warning() is { } warning && !result.Diagnostics.Any(d => d.Code == warning.Code)
            ? Result.Success([.. result.Diagnostics, warning])
            : result;
    }

    /// <summary>
    /// Runs a public check that says its verdict as a diagnostic (null where it finds nothing wrong): an expected failure met
    /// on the way is its verdict, the error the failure carries, as an unconfirmed volume already is (decision 2460). It
    /// opens no scope of its own, so a fit kept past its tolerance inside an operation's scope is that operation's warning, as
    /// it was, and one where nothing watches is the check's error, which it threw before 0.11 (decision 42001).
    /// </summary>
    internal static Diagnostic? Verdict<TState>(TState state, Func<TState, Diagnostic?> check)
    {
        try
        {
            return check(state);
        }
        catch (Exception e) when (Is(e))
        {
            return DiagnosticOf(e);
        }
    }

    /// <summary>As <see cref="Run{T}(Func{T})"/>, with the work's state passed in, so that a static lambda allocates nothing.</summary>
    internal static Result<T> Run<TState, T>(TState state, Func<TState, T> work)
    {
        using InexactFits.Scope fits = InexactFits.Watch();
        Result<T> result;
        try
        {
            result = work(state);
        }
        catch (Exception e) when (Is(e))
        {
            result = Result<T>.Failure(DiagnosticOf(e));
        }

        return fits.Recorded.Warning() is { } warning ? result.WithWarning(warning) : result;
    }
}
