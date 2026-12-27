using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// A failure a caller should expect, thrown where a <see cref="Result{T}"/> can't be returned: by an object's constructor
/// (<c>new Spline(points)</c>, <c>new ConvexPolyhedron(points)</c>), an operator (<c>a - b</c>) or a topological shape's
/// own method. It carries the error the <see cref="Result{T}"/> would: the same <see cref="ResultFailureException.Error"/>, with its code and
/// message, and the same <see cref="ResultFailureException.Diagnostics"/>.
/// </summary>
/// <remarks>
/// <para>
/// Each constructor that can throw it has a twin in <see cref="Operations"/> returning a <see cref="Result{T}"/>
/// (<c>Spline.Make</c>, <c>ConvexPolyhedron.Make</c>, …), for values that may not make a shape (decision 2008).
/// </para>
/// <para>
/// It is the kernel's <see cref="ResultFailureException"/>, an <see cref="InvalidOperationException"/> as the layer's
/// failures always were, so code catching that still catches it, and <see cref="Diagnostic.Whose(Exception)"/> tells it
/// Kerf's refusal (or a bug Kerf met, where its error is <c>kerf.engine-fault</c>). Misuse that a caller can always avoid by checking an argument on its own (a null, a count below the
/// least, a negative size the object checks, a missing optional value) still throws .NET's
/// <see cref="ArgumentException"/>s, and cancellation <see cref="OperationCanceledException"/>.
/// </para>
/// </remarks>
public sealed class ModelingException : ResultFailureException
{
    internal ModelingException(string message, ImmutableArray<Diagnostic> diagnostics, Exception? inner)
        : base(message, diagnostics, inner)
    {
    }

    /// <summary>
    /// What the operation made that isn't valid (<c>kerf.invalid-result</c>), if it kept it, as a failed result's
    /// <see cref="Result{T}.TryGetInvalid"/>: to look at or to draw, not to build on (decision 1742).
    /// </summary>
    public bool TryGetInvalid(out Shape invalid)
    {
        invalid = Invalid ?? default;
        return Invalid is not null;
    }

    // The shape it carries, if any; what was being done, and the diagnostics before that was said, so an outer operation
    // can say both ("extrude / fuse failed"): set by Failures
    internal Shape? Invalid { get; set; }

    internal string? Operation { get; set; }

    internal ImmutableArray<Diagnostic>? Cause { get; set; }

    // A kernel member's failed result, not yet said in context (Failures.ValueOrFailure, kernel decision 3008): the
    // operation round it says it in its own words, as it said the kernel's exception before 0.11
    internal bool Unsaid { get; init; }

    /// <summary>Whether it names or carries a shape.</summary>
    internal bool HoldsShapes => Invalid is not null || Diagnostics.Any(d => !d.Shapes.IsEmpty) || Cause is { } cause && cause.Any(d => !d.Shapes.IsEmpty);

    /// <summary>This failure of work done in <paramref name="frame"/> (<c>InFrame</c>), its shapes where they are outside it.</summary>
    internal ModelingException MovedBack(Kerf.Construction.LocalFrame frame)
    {
        // The diagnostics of the cause are often its own: each is moved once, so the two hold the same still
        var moved = new Dictionary<Diagnostic, Diagnostic>(ReferenceEqualityComparer.Instance);
        ImmutableArray<Diagnostic> Moved(ImmutableArray<Diagnostic> all) =>
            [.. all.Select(d => moved.TryGetValue(d, out var known) ? known : moved[d] = d.Relocated(new Passage(frame, Out: true)))];
        return new ModelingException(Message, Moved(Diagnostics), InnerException)
        {
            Invalid = Invalid is { } invalid ? Relocation.Of(invalid, new Passage(frame, Out: true)) : null,
            Operation = Operation,
            Cause = Cause is { } cause ? Moved(cause) : null,
            Unsaid = Unsaid,
        };
    }

    /// <summary>
    /// This failure with <paramref name="warnings"/>, raised before it in the step that failed, among its diagnostics
    /// (<paramref name="merged"/> puts them in order), so they aren't lost with the value they would have been on.
    /// </summary>
    internal ModelingException WithWarnings(IReadOnlyList<Diagnostic> warnings, Func<IReadOnlyList<Diagnostic>, ImmutableArray<Diagnostic>, ImmutableArray<Diagnostic>> merged)
    {
        var diagnostics = merged(warnings, Diagnostics);
        if (diagnostics.Length == Diagnostics.Length)
            return this;
        return new ModelingException(Message, diagnostics, InnerException)
        {
            Invalid = Invalid,
            Operation = Operation,
            Cause = Cause,
            Unsaid = Unsaid,
        };
    }
}
