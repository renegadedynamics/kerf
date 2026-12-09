// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;

namespace Kerf;

/// <summary>How serious a <see cref="Diagnostic"/> is.</summary>
public enum Severity
{
    /// <summary>The operation succeeded, but something deserves the caller's attention.</summary>
    Warning,

    /// <summary>The operation failed.</summary>
    Error,
}

/// <summary>
/// A diagnostic's code: a stable string for programs to test (<c>"boolean.self-interference"</c>), lower case, in
/// dot-separated words of letters, digits and hyphens. Codes are strings rather than an enum so that each area adds its
/// own (decision 1349, question 61); docs/api/diagnostics.md lists them.
/// </summary>
public readonly partial record struct DiagnosticCode
{
    /// <summary>A code; <paramref name="value"/> must have the form described on the type.</summary>
    /// <exception cref="ArgumentException">The value isn't a well-formed code.</exception>
    public DiagnosticCode(string value)
    {
        KernelArgumentNullException.ThrowIfNull(value);
        if (!IsWellFormed(value))
            throw new KernelArgumentException($"'{value}' isn't a diagnostic code: lower-case words of letters, digits and hyphens, separated by dots", nameof(value));
        Value = value;
    }

    /// <summary>The code's text, or null for the default code.</summary>
    public string Value { get; }

    /// <summary>The input is invalid for the operation: <c>kerf.invalid-input</c>.</summary>
    public static DiagnosticCode InvalidInput { get; } = new("kerf.invalid-input");

    /// <summary>An iterative computation didn't converge: <c>kerf.not-converged</c>.</summary>
    public static DiagnosticCode NotConverged { get; } = new("kerf.not-converged");

    /// <summary>The operation was cancelled: <c>kerf.canceled</c>.</summary>
    public static DiagnosticCode Canceled { get; } = new("kerf.canceled");

    /// <summary>A result that was never set (a default <see cref="Result{T}"/>): <c>kerf.uninitialized-result</c>.</summary>
    public static DiagnosticCode UninitializedResult { get; } = new("kerf.uninitialized-result");

    /// <summary>
    /// What the operation made isn't valid: <c>kerf.invalid-result</c>. The failure may carry it (<see cref="Result{T}.TryGetInvalid"/>).
    /// </summary>
    public static DiagnosticCode InvalidResult { get; } = new("kerf.invalid-result");

    /// <summary>The code's text.</summary>
    public override string ToString() => Value ?? "";

    /// <summary>Whether <paramref name="value"/> has a code's form, as a value's name must too.</summary>
    internal static bool IsWellFormed(string value) => IsPlainlyWellFormed(value) || Format().IsMatch(value);

    [GeneratedRegex("^[a-z0-9]+(-[a-z0-9]+)*(\\.[a-z0-9]+(-[a-z0-9]+)*)*$")]
    private static partial Regex Format();

    // What that pattern accepts, short of its '$' allowing a final newline. The well-known codes are made when this type is
    // first touched, so this keeps regular expressions out of opening a workbook (unit 11C).
    private static bool IsPlainlyWellFormed(string value)
    {
        char previous = '.';
        foreach (char c in value)
        {
            bool isWordCharacter = c is (>= 'a' and <= 'z') or (>= '0' and <= '9');
            if (!isWordCharacter && (c is not ('.' or '-') || previous is '.' or '-'))
            {
                return false;
            }
            previous = c;
        }
        return previous is not ('.' or '-');
    }

    /// <summary>The code of a fault: an exception from the engine that isn't one of OCCT's.</summary>
    public static DiagnosticCode EngineFault { get; } = new("kerf.engine-fault");

    /// <summary>An argument the kernel refused, said in context: <c>kerf.invalid-argument</c>.</summary>
    public static DiagnosticCode InvalidArgument { get; } = new("kerf.invalid-argument");
}

/// <summary>
/// Something an operation reports: a warning, or the error that made it fail. It has a stable <see cref="Code"/> for
/// programs, a plain <see cref="Message"/> for people and, through Kerf.Kernel.ModelingData's <c>Shapes</c>, the
/// sub-shapes it concerns, or in <see cref="Ids"/> the things it concerns that its caller named. Where a number matters
/// to a program (the most a fillet's radius can be), it carries it by name in <see cref="Values"/>, besides saying it in
/// words.
/// </summary>
public sealed record Diagnostic
{
    /// <summary>A warning or an error.</summary>
    public required Severity Severity
    {
        get;
        init => field = Enum.IsDefined(value) ? value : throw new KernelArgumentOutOfRangeException(nameof(value));
    }

    /// <summary>The code, stable for programs.</summary>
    public required DiagnosticCode Code
    {
        get;
        init => field = value.Value is null ? throw new KernelArgumentException("A diagnostic needs a code", nameof(value)) : value;
    }

    /// <summary>What happened, in plain English.</summary>
    public required string Message
    {
        get;
        init => field = value ?? throw new KernelArgumentNullException(nameof(value));
    }

    /// <summary>
    /// The sub-shapes concerned (Kerf.Kernel.ModelingData's holder of them, read and set through its <c>Shapes</c> and
    /// <c>WithShapes</c>, which compares them by <c>IsSame</c>: Foundation can't name shapes), or null.
    /// </summary>
    internal object? ShapeData { get; init; }

    /// <summary>
    /// The numbers the diagnostic carries, by name, in the order given: <c>limit</c> for a fillet that doesn't fit, say.
    /// Each code's documentation says which it carries; most carry none. Read one with <see cref="TryGetValue"/>.
    /// </summary>
    /// <exception cref="ArgumentException">Two values have the same name, or a value is <c>default</c>, which has no name (a
    /// value made with its constructor always has one).</exception>
    public ImmutableArray<DiagnosticValue> Values
    {
        get => field.IsDefault ? [] : field;
        init
        {
            for (int i = 0; i < value.Length; i++)
            {
                if (value[i].Name is null)
                    throw new KernelArgumentException("A value needs a name", nameof(value));
                for (int j = 0; j < i; j++)
                    if (value[j].Name == value[i].Name)
                        throw new KernelArgumentException($"Two values are named '{value[i].Name}'", nameof(value));
            }
            // Empty is kept as default, so that a diagnostic given no values equals one given an empty list
            field = value.IsDefaultOrEmpty ? default : value;
        }
    }

    /// <summary>
    /// The things the diagnostic concerns by the ids the caller gave them, the most concerned first: a sketch's constraints
    /// and entities, say (Kerf.Sketching). Empty where the operation names nothing by id, which means not known which,
    /// never that nothing is concerned. Each code's documentation says what its ids are. Compared in order, ordinally.
    /// </summary>
    /// <exception cref="ArgumentException">An id is null or empty.</exception>
    public ImmutableArray<string> Ids
    {
        get => field.IsDefault ? [] : field;
        init
        {
            foreach (string id in value.IsDefault ? [] : value)
                if (string.IsNullOrEmpty(id))
                    throw new KernelArgumentException("An id can't be null or empty", nameof(value));
            // Empty is kept as default, so that a diagnostic given no ids equals one given an empty list
            field = value.IsDefaultOrEmpty ? default : value;
        }
    }

    /// <summary>The diagnostic, concerning the things <paramref name="ids"/> name in place of any it named.</summary>
    /// <exception cref="ArgumentException">An id is null or empty.</exception>
    public Diagnostic WithIds(params ReadOnlySpan<string> ids) => this with { Ids = ImmutableArray.Create(ids) };

    /// <summary>The diagnostic, concerning the things <paramref name="ids"/> name in place of any it named.</summary>
    /// <exception cref="ArgumentException">An id is null or empty.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="ids"/> is null.</exception>
    public Diagnostic WithIds(IEnumerable<string> ids)
    {
        KernelArgumentNullException.ThrowIfNull(ids);
        return this with { Ids = [.. ids] };
    }

    /// <summary>The number named <paramref name="name"/>, if the diagnostic carries it.</summary>
    /// <example><code>
    /// if (diagnostic.Code == FilletDiagnostics.TooLarge &amp;&amp; diagnostic.TryGetValue(DiagnosticValue.Limit, out double most))
    ///     Console.WriteLine($"At most {most} mm");
    /// </code></example>
    /// <exception cref="ArgumentNullException"><paramref name="name"/> is null.</exception>
    public bool TryGetValue(string name, out double value)
    {
        KernelArgumentNullException.ThrowIfNull(name);
        foreach (var named in Values)
        {
            if (named.Name == name)
            {
                value = named.Value;
                return true;
            }
        }
        value = 0;
        return false;
    }

    /// <summary>The diagnostic, carrying <paramref name="value"/> by <paramref name="name"/>, in place of any value of that name.</summary>
    /// <exception cref="ArgumentException"><paramref name="name"/> isn't of a code's form, or <paramref name="value"/> isn't
    /// finite.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="name"/> is null.</exception>
    public Diagnostic WithValue(string name, double value)
    {
        var named = new DiagnosticValue(name, value);
        var values = Values;
        for (int i = 0; i < values.Length; i++)
            if (values[i].Name == name)
                return this with { Values = values.SetItem(i, named) };
        return this with { Values = values.Add(named) };
    }

    /// <summary>
    /// Whether the two are the same diagnostic: the same severity, code and message, the same sub-shapes in the same order,
    /// each the same shape as the kernel judges it (<c>IsSame</c>: the same data and placement, either orientation), and the
    /// same ids in the same order, and the same values in the same order (0 and -0 equal, as doubles are).
    /// </summary>
    public bool Equals(Diagnostic? other) =>
        other is not null
        && Severity == other.Severity
        && Code == other.Code
        && Message == other.Message
        // ModelingData's holder of the shapes compares them by IsSame, which Foundation can't name
        && Equals(ShapeData, other.ShapeData)
        && Ids.SequenceEqual(other.Ids, StringComparer.Ordinal)
        && Values.SequenceEqual(other.Values);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Severity);
        hash.Add(Code);
        hash.Add(Message);
        hash.Add(ShapeData);
        foreach (string id in Ids)
            hash.Add(id, StringComparer.Ordinal);
        foreach (var named in Values)
        {
            hash.Add(named.Name);
            // Equal values hash alike: 0 and -0 are equal but differ in their bits
            hash.Add(named.Value == 0 ? 0.0 : named.Value);
        }
        return hash.ToHashCode();
    }

    /// <summary>A diagnostic of <see cref="Severity.Error"/> severity.</summary>
    public static Diagnostic Error(DiagnosticCode code, string message) =>
        new() { Severity = Severity.Error, Code = code, Message = message };

    /// <summary>A diagnostic of <see cref="Severity.Warning"/> severity.</summary>
    public static Diagnostic Warning(DiagnosticCode code, string message) =>
        new() { Severity = Severity.Warning, Code = code, Message = message };

    /// <summary>
    /// The error for an exception the kernel threw: its kind of failure, in words, and its message, with the code the
    /// operations report it under (<c>engine.construction-error</c>, say), as a failed result carries it.
    /// </summary>
    /// <remarks>The operations turn the engine's failures into results; the values and evaluators refuse misuse (a
    /// direction of zero length) with .NET's exceptions, and a caller that catches one can report it the same way. For layers
    /// built over the kernel (Kerf.Modeling turns the kernel's thrown refusals into its own failures with it); an application
    /// never needs it, as every failure it meets is a result or the modelling layer's <c>ModelingException</c>. Since 0.11 no
    /// public member of the kernel throws an expected failure (they return <see cref="Result{T}"/>, decisions 42001 and 42003),
    /// and nothing in the kernel uses it; it leaves the public API once the modelling layer checks its own arguments (decision
    /// 2830, batch A1b's second half).</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="exception"/> is null.</exception>
    [System.ComponentModel.EditorBrowsable(System.ComponentModel.EditorBrowsableState.Never)]
    public static Diagnostic FromException(Exception exception) => Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(exception);

    /// <summary>
    /// Whether an exception is a bug in the port: of the kinds the engine catches as OCCT catches signals (a null reference,
    /// a bad cast, an index or argument out of range, an integer division by zero) but not one of the engine's own failures
    /// or refusals. Such an exception becomes an <c>kerf.engine-fault</c> diagnostic (<see cref="FromException"/>), and is never
    /// to be taken as OCCT's failure to do what it was asked.
    /// </summary>
    /// <remarks>For layers built over the kernel, so that their classification of a bug is the kernel's own, from one list
    /// (Kerf.Modeling's 2D fillet uses it; decision 2884, round 10). The kernel's own readers use the same list internally
    /// since 0.11 (unit A1b-K); it leaves the public API with the other helpers (decision 2830).</remarks>
    [System.ComponentModel.EditorBrowsable(System.ComponentModel.EditorBrowsableState.Never)]
    public static bool IsKernelBug(Exception exception) =>
        Kerf.Engine.Foundation.FailureDiagnostics.IsBug(exception);

    /// <summary>
    /// Whether an exception is a refusal of the kernel's: the .NET exception a value or evaluator throws on misuse, as
    /// opposed to one that didn't come from the kernel's checks; and a measure that couldn't be confirmed (an
    /// <see cref="ArithmeticException"/> with <c>measurement.accuracy-unconfirmed</c>, decision 2460), or a point the solid classifier
    /// couldn't decide (one with <c>measurement.classification-unknown</c>, decision 2941), or an approximation kept past its
    /// tolerance where nothing could warn of it (one with <c>geometry.conversion-inexact</c>, decision 2990), or a point by
    /// length that can't be given (an <see cref="InvalidOperationException"/> with <c>measurement.length-past-end</c>,
    /// decision 2988).
    /// </summary>
    /// <remarks>For layers built over the kernel (Kerf.Modeling turns the kernel's thrown refusals into its own failures with
    /// it); an application never needs it, as every failure it meets is a result or the modelling layer's
    /// <c>ModelingException</c>. Since 0.11 no public member of the kernel throws an expected failure
    /// (they return <see cref="Result{T}"/>, decisions 42001 and 42003), and nothing in the kernel uses it; it leaves the public
    /// API once the modelling layer checks its own arguments (decision 2830, batch A1b's second half).</remarks>
    [System.ComponentModel.EditorBrowsable(System.ComponentModel.EditorBrowsableState.Never)]
    public static bool IsKernelFailure(Exception exception) =>
        Kerf.Engine.Foundation.Refusal.IsFailure(exception) || exception is Kerf.Engine.Foundation.UnconfirmedMeasureException
        || exception is Kerf.Engine.Foundation.UndecidedPointException || exception is Kerf.Engine.Foundation.UnwatchedFitException
        || exception is Kerf.Engine.Foundation.LengthPastEndException;

    /// <summary>
    /// Whether an exception is one of the kernel's argument exceptions: an <see cref="ArgumentException"/> (or
    /// <see cref="ArgumentOutOfRangeException"/>, or <see cref="ArgumentNullException"/>) that a kernel member threw when it
    /// refused an argument, including the refusals <see cref="IsKernelFailure"/> knows, as opposed to one thrown by a
    /// caller's own checks or by .NET's code.
    /// </summary>
    /// <remarks>It is told by the exception's type, so it doesn't depend on where the runtime compiled the check: a check
    /// the JIT has inlined into the caller's method throws the same exception (decision 2028). For layers built over the
    /// kernel (Kerf.Modeling turns the kernel's thrown refusals into its own failures with it); an application never needs
    /// it, as every failure it meets is a result or the modelling layer's
    /// <c>ModelingException</c>. Since 0.11 no public member of the kernel throws an expected failure
    /// (they return <see cref="Result{T}"/>, decisions 42001 and 42003), and nothing in the kernel uses it; it leaves the public
    /// API once the modelling layer checks its own arguments (decision 2830, batch A1b's second half).</remarks>
    [System.ComponentModel.EditorBrowsable(System.ComponentModel.EditorBrowsableState.Never)]
    public static bool IsKernelArgumentError(Exception exception) =>
        exception is Kerf.Engine.Foundation.IKernelArgumentError;

    /// <summary>Whether this is an error.</summary>
    public bool IsError => Severity == Severity.Error;

    /// <summary>The diagnostic as a compiler would print it: <c>error boolean.self-interference: …</c>.</summary>
    public override string ToString() => $"{(IsError ? "error" : "warning")} {Code}: {Message}";

    /// <summary>The diagnostic of a default <see cref="Result{T}"/>, which was never given a value or an error.</summary>
    internal static Diagnostic DefaultResult { get; } =
        Error(DiagnosticCode.UninitializedResult, "The result was never set: it is a default value, neither a success nor a failure.");

    /// <summary>The first error among <paramref name="diagnostics"/>, or null.</summary>
    internal static Diagnostic? FirstError(ImmutableArray<Diagnostic> diagnostics)
    {
        foreach (var diagnostic in diagnostics)
            if (diagnostic.IsError)
                return diagnostic;
        return null;
    }

    /// <summary>
    /// The exception for reading a failed result's value, a programmer's error: its message is the first error's code
    /// and message, saying how many more errors there are.
    /// </summary>
    internal static InvalidOperationException NoValue(ImmutableArray<Diagnostic> diagnostics)
    {
        var first = FirstError(diagnostics)!;
        var errors = diagnostics.Count(d => d.IsError);
        var more = errors switch
        {
            1 => "",
            2 => " (and 1 more error)",
            _ => $" (and {errors - 1} more errors)",
        };
        return new InvalidOperationException(
            $"The result is a failure, with no value: {first.Code}: {first.Message}{more}. Check IsSuccess, or use TryGetValue, Match or the combinators.");
    }

    /// <summary>Checks that every diagnostic is a warning (for a success) or that there is an error (for a failure).</summary>
    internal static ImmutableArray<Diagnostic> Check(ImmutableArray<Diagnostic> diagnostics, bool success,
        [CallerArgumentExpression(nameof(diagnostics))] string? name = null)
    {
        if (diagnostics.IsDefault)
            diagnostics = [];
        foreach (var diagnostic in diagnostics)
            if (diagnostic is null)
                throw new KernelArgumentException("A diagnostic is null", name);
        var error = FirstError(diagnostics);
        if (success && error is not null)
            throw new KernelArgumentException($"A success can't carry an error ({error})", name);
        if (!success && error is null)
            throw new KernelArgumentException("A failure needs an error", name);
        return diagnostics;
    }
}
