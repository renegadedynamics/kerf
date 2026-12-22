// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Runtime.CompilerServices;

namespace Kerf;

/// <summary>Whose an exception is, as <see cref="Diagnostic.Whose(Exception)"/> tells it (decision 3035).</summary>
public enum Whose
{
    /// <summary>
    /// Not one Kerf marks: the caller's own code, what a caller's callback threw inside Kerf (a selector's predicate),
    /// cancellation, and an exception .NET's own code threw inside Kerf (a list indexed past its end), which Kerf doesn't yet
    /// mark as its fault where it leaves it. A precondition Kerf itself checked is <see cref="Caller"/>.
    /// </summary>
    NotKerfs,

    /// <summary>
    /// Kerf refusing what it was asked, because the geometry can't be made as asked (a fillet too large, a Boolean that
    /// failed, a shape that isn't valid, a measure Kerf couldn't confirm): a failure with the diagnostics a result would
    /// carry (a <see cref="ResultFailureException"/>), or one of the kernel's expected failures, which carries its error
    /// (decision 3367). Not a bug: the words say what to change. Reading the value of a failed result is read as that
    /// result's error says, a failed result the caller built itself included (so a caller's own <c>Result.Failure</c> read
    /// as a value is a refusal here, as Kerf's are).
    /// </summary>
    Refusal,

    /// <summary>
    /// A bug in Kerf: one it met and said (<c>kerf.engine-fault</c>), an exception it marked as its own fault (a check of data
    /// only Kerf makes, decision 3369), or a layer's broken internal invariant (decision 3375).
    /// </summary>
    Bug,

    /// <summary>
    /// The caller's: an argument Kerf refused, the caller's input. Usually a precondition the caller could have checked
    /// without the geometry (a null, a count, a size out of range, a NaN): <c>new Box(-1, 1, 1)</c>, <c>new Color(2, 0, 0)</c>,
    /// a polyline of one point; sometimes one only the geometry decides, from a constructor or plain method that can't
    /// return a failed result (three collinear points for an arc, a point off the curve given to <c>ParameterAtPoint</c>):
    /// decisions 3034 and 3374 list them. The exception is .NET's <see cref="ArgumentException"/>,
    /// <see cref="ArgumentOutOfRangeException"/> or <see cref="ArgumentNullException"/> to a caller catching it; this
    /// tells it from the same types thrown by anyone else (decision 3368).
    /// </summary>
    Caller,
}

/// <summary>
/// A failure thrown where a <see cref="Result{T}"/> can't be returned (an object's constructor, an operator, a member whose
/// value can't carry a warning), carrying the diagnostics the result would: <see cref="Whose.Refusal"/>, or, where its
/// error is <c>kerf.engine-fault</c>, <see cref="Whose.Bug"/>. The modeling layer's <c>ModelingException</c> is one.
/// </summary>
/// <remarks>
/// An <see cref="InvalidOperationException"/>, as the modeling layer's failures always were, so code catching that still
/// catches it.
/// </remarks>
public abstract class ResultFailureException : InvalidOperationException
{
    /// <summary>A failure with <paramref name="message"/> and <paramref name="diagnostics"/>, at least one an error.</summary>
    /// <exception cref="ArgumentException"><paramref name="diagnostics"/> has no error.</exception>
    protected ResultFailureException(string message, ImmutableArray<Diagnostic> diagnostics, Exception? innerException)
        : base(message, innerException)
    {
        if (diagnostics.IsDefault || !diagnostics.Any(d => d.IsError))
            throw new Kerf.Engine.Foundation.KernelArgumentException("A failure needs an error among its diagnostics.", nameof(diagnostics));
        Diagnostics = diagnostics;
    }

    /// <summary>The first error, as a failed result's <see cref="Result{T}.Error"/>.</summary>
    public Diagnostic Error => Diagnostics.First(d => d.IsError);

    /// <summary>The error (or errors), and any warnings met before it, as a failed result's <see cref="Result{T}.Diagnostics"/>.</summary>
    public ImmutableArray<Diagnostic> Diagnostics { get; }
}

/// <summary>
/// Reading a failed result's value (<see cref="Result{T}.Value"/>), a programmer's error: an
/// <see cref="InvalidOperationException"/>, as it always was, carrying the result's diagnostics, so
/// <see cref="Diagnostic.Whose(Exception)"/> reads it as its error says (decision 3370).
/// </summary>
internal sealed class FailedResultValueException(string message, ImmutableArray<Diagnostic> diagnostics)
    : ResultFailureException(message, diagnostics, null);

/// <summary>
/// A length the kernel refused to measure, thrown by a member that returns a double and so can't return the failure (the curve
/// evaluators' <c>Length</c> and <c>LengthBetween</c>, <c>Curve3D.LengthBetween</c>; decision 92101): an
/// <see cref="InvalidOperationException"/>, as such a member's refusals are, carrying the refusal's diagnostic, so a layer
/// over the kernel turns it into its own failure and <see cref="Diagnostic.Whose(Exception)"/> reads it as its error says.
/// </summary>
internal sealed class RefusedMeasureException(ImmutableArray<Diagnostic> diagnostics, Exception inner)
    : ResultFailureException(diagnostics.First(d => d.IsError).Message, diagnostics, inner);

/// <summary>
/// The mark Kerf puts on an exception of a bug's kind as it leaves Kerf (unit MOB places them), read by
/// <see cref="Diagnostic.Whose(Exception)"/>: kept beside the exception, not in it, so a caller can't make or copy one.
/// </summary>
internal static class BugMark
{
    private static readonly ConditionalWeakTable<Exception, object> Marked = [];
    private static readonly object Mark = new();

    /// <summary>Marks <paramref name="exception"/> as a bug in Kerf; false, so an exception filter marks without catching.</summary>
    internal static bool Set(Exception exception)
    {
        Marked.AddOrUpdate(exception, Mark);
        return false;
    }

    /// <summary>Whether <paramref name="exception"/> is marked as a bug in Kerf.</summary>
    internal static bool IsOn(Exception exception) => Marked.TryGetValue(exception, out _);
}
