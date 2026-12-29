// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;

namespace Kerf;

/// <summary>How serious a <see cref="Diagnostic"/> is.</summary>
/// <remarks>
/// In order, least first: a program may compare them (<c>severity &gt;= Severity.Warning</c> is what asks for attention).
/// A <see cref="Diagnostic"/> always has its severity given, never a default one: <c>Severity</c> is a required member.
/// </remarks>
public enum Severity
{
    /// <summary>
    /// The operation succeeded, and the diagnostic says something worth knowing that needs no attention: what the operation
    /// did, slowly or another way, with a result as sure as if it hadn't (decision 3371). A program may show it, or not.
    /// </summary>
    Info,

    /// <summary>The operation succeeded, but something deserves the caller's attention.</summary>
    Warning,

    /// <summary>The operation failed.</summary>
    Error,
}

/// <summary>
/// A diagnostic's code: a stable string for programs to test (<c>"boolean.self-interfering-shape"</c>), lower case, in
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

    /// <summary>
    /// A face of a result has an outline that doesn't close (decision 88201): <c>kerf.outline-open</c>, naming the face; a warning where
    /// what it was made from had such a fault.
    /// </summary>
    public static DiagnosticCode OutlineOpen { get; } = new("kerf.outline-open");

    /// <summary>
    /// A warning: a result's loosest edge or corner is looser than a thousandth of its size and than ten times the loosest of
    /// what it was made from (decision 88202): <c>kerf.tolerance-grown</c>. Its values: <c>largest</c>, the result's largest
    /// tolerance, and <c>inputs</c>, the largest of what it was made from. An operation whose own check says it with more to go on
    /// (<c>boolean.tolerance-grown</c>, <c>offset.tolerance-grown</c>) says that instead.
    /// </summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("kerf.tolerance-grown");

    /// <summary>
    /// Two faces of one solid of a result go through each other, where the operation changed at least one of them (decision 88205):
    /// <c>kerf.faces-cross</c>, naming both; a warning in a sheet that is in no solid. The validity check looks at each face by itself and passes them.
    /// </summary>
    public static DiagnosticCode FacesCross { get; } = new("kerf.faces-cross");

    /// <summary>
    /// A warning: whether faces of a result go through each other couldn't be told (decision 88205): <c>kerf.crossing-undecided</c>. The
    /// message says why: they lie too close together, a face couldn't be meshed to look, or there are too many to look at each.
    /// </summary>
    public static DiagnosticCode CrossingUndecided { get; } = new("kerf.crossing-undecided");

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
/// Something an operation reports: an info or a warning, or the error that made it fail. It has a stable <see cref="Code"/> for
/// programs, a plain <see cref="Message"/> for people and, through Kerf.Kernel.ModelingData's <c>Shapes</c>, the
/// sub-shapes it concerns, or in <see cref="Ids"/> the things it concerns that its caller named. Where a number matters
/// to a program (the most a fillet's radius can be), it carries it by name in <see cref="Values"/>, besides saying it in
/// words.
/// </summary>
public sealed record Diagnostic
{
    /// <summary>An error, a warning or an info.</summary>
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

    /// <summary>
    /// How many times it was met: 1, or, where a step of Kerf.Modeling met the same warning more than once (the same
    /// severity, code, words, ids and values, as a Boolean's attempts each say theirs), how many, the warning given once
    /// and naming every sub-shape any of them named, in the order first named.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Below 1.</exception>
    public int Count
    {
        get;
        init => field = value >= 1 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), $"A diagnostic is met at least once; the count was {value}.");
    } = 1;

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
    /// same ids in the same order, the same values in the same order (0 and -0 equal, as doubles are), and the same
    /// <see cref="Count"/>.
    /// </summary>
    public bool Equals(Diagnostic? other) =>
        other is not null
        && Severity == other.Severity
        && Code == other.Code
        && Message == other.Message
        // ModelingData's holder of the shapes compares them by IsSame, which Foundation can't name
        && Equals(ShapeData, other.ShapeData)
        && Ids.SequenceEqual(other.Ids, StringComparer.Ordinal)
        && Values.SequenceEqual(other.Values)
        && Count == other.Count;

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Severity);
        hash.Add(Code);
        hash.Add(Message);
        hash.Add(ShapeData);
        hash.Add(Count);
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

    /// <summary>A diagnostic of <see cref="Severity.Info"/> severity: worth knowing, needing no attention.</summary>
    public static Diagnostic Info(DiagnosticCode code, string message) =>
        new() { Severity = Severity.Info, Code = code, Message = message };

    /// <summary>
    /// Whose an exception is (decisions 3035 and 3368): a bug in Kerf (<see cref="Kerf.Whose.Bug"/>), Kerf refusing what it
    /// was asked because the geometry can't be made (<see cref="Kerf.Whose.Refusal"/>), a precondition Kerf checked that the
    /// caller broke (<see cref="Kerf.Whose.Caller"/>), or anything else, not marked by Kerf (<see cref="Kerf.Whose.NotKerfs"/>).
    /// The one supported way to tell them apart: it reads only what Kerf marks, never a public kind of exception or where it
    /// was thrown, so it answers the same in a trimmed or ahead-of-time build.
    /// </summary>
    /// <remarks>
    /// <para>
    /// A refusal is Kerf's own <see cref="ResultFailureException"/> (the modeling layer's sealed <c>ModelingException</c>, by
    /// its exact type and assembly: a type of another assembly deriving from <see cref="ResultFailureException"/> is
    /// <see cref="Kerf.Whose.NotKerfs"/>), thrown where a <see cref="Result{T}"/> can't be returned, with the diagnostics the
    /// result would carry; one whose error is <c>kerf.engine-fault</c> is a bug Kerf met and said, so
    /// <see cref="Kerf.Whose.Bug"/>. Reading a failed result's <see cref="Result{T}.Value"/> throws one carrying that
    /// result's diagnostics, so it is read as the result's error says (a failed result the caller built itself included;
    /// a default result's is <see cref="Kerf.Whose.NotKerfs"/>). The kernel's expected failures (a measure it couldn't
    /// confirm, <c>measurement.accuracy-unconfirmed</c>; a fit kept past its tolerance where nothing watched,
    /// <c>geometry.conversion-inexact</c>; a point it couldn't classify, <c>measurement.classification-unknown</c>; a point
    /// by length past a curve's end, <c>measurement.length-past-end</c>) never leave a public member, which returns them as
    /// a failed result's error; any that did would be a refusal too (decision 3367). A bug is also an exception Kerf has
    /// marked as its own fault where it left Kerf, and one of the kernel's own failures (of a type internal to it, so
    /// nothing else can throw one) that a public member let out where it should have returned a failed result, as an index
    /// past the end of one of the kernel's own collections now is, or a check of data only Kerf makes (decision 3369). So is
    /// a layer's broken internal invariant, a case its own code rules out (decision 3375).
    /// </para>
    /// <para>
    /// An argument exception Kerf throws is the caller's, <see cref="Kerf.Whose.Caller"/>: an argument Kerf refused, the
    /// caller's input. It is usually a precondition the caller could have checked cheaply without the geometry (a null, a
    /// count, a value out of range, a NaN), so <c>new Color(2, 0, 0)</c> and <c>new Box(-1, 1, 1)</c> are the caller's;
    /// sometimes it is one only the geometry decides (three collinear points for an arc, a point off a curve given to a
    /// plain method: decisions 3034 and 3374 list them). An operation returning a <see cref="Result{T}"/> gives what the
    /// geometry decides as a failed result, never an argument exception. An argument exception
    /// .NET's own code throws from inside Kerf (an index past the end of a list) is a fault in Kerf, but this can't tell it
    /// from the caller's own until Kerf marks its faults where they leave it: until then it is
    /// <see cref="Kerf.Whose.NotKerfs"/>, as is any other unmarked exception, an exception a caller's own callback threw
    /// inside Kerf (a selector's predicate) and cancellation.
    /// </para>
    /// <para>
    /// A <see cref="System.Reflection.TargetInvocationException"/> or an <see cref="AggregateException"/> (a reflected call,
    /// an awaited task) is read as what it wraps; an aggregate of several is Kerf's bug if any of them is (a bug is never
    /// hidden behind a caller's error beside it), else not Kerf's if any isn't, else the caller's if any is, else Kerf's
    /// refusal.
    /// </para>
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="exception"/> is null.</exception>
    public static Whose Whose(Exception exception)
    {
        Kerf.Engine.Foundation.KernelArgumentNullException.ThrowIfNull(exception);
        // A wrapper .NET puts round what was thrown (a task's, a reflected call's) is read as what it wraps, one of each
        // wrapped exceptions' at most: an aggregate of several is a bug if any is, else not Kerf's if any isn't
        exception = Unwrapped(exception);
        if (exception is AggregateException { InnerExceptions: { Count: > 1 } several })
        {
            var each = several.Select(Whose).ToList();
            return each.Contains(Kerf.Whose.Bug) ? Kerf.Whose.Bug
                : each.Contains(Kerf.Whose.NotKerfs) ? Kerf.Whose.NotKerfs
                : each.Contains(Kerf.Whose.Caller) ? Kerf.Whose.Caller
                : Kerf.Whose.Refusal;
        }
        if (BugMark.IsOn(exception) || exception is Kerf.Engine.Foundation.FailureException
            || exception is InvalidOperationException && IsLayersFault(exception.GetType()))
            return Kerf.Whose.Bug;
        if (exception is ResultFailureException failure && IsKerfs(failure.GetType()))
            return failure.Diagnostics.Any(d => d.IsError && d.Code == DiagnosticCode.EngineFault) ? Kerf.Whose.Bug : Kerf.Whose.Refusal;
        // The kernel's expected failures, each carrying its error, should never leave a public member (decision 3010); where
        // one does, it is Kerf's refusal as that error says, never the caller's (decision 3367)
        if (ExpectedFailures.Is(exception))
            return ExpectedFailures.DiagnosticOf(exception).Code == DiagnosticCode.EngineFault ? Kerf.Whose.Bug : Kerf.Whose.Refusal;
        // An argument Kerf refused: the kernel's own three types, or the layers' (decision 3368)
        if (exception is Kerf.Engine.Foundation.IKernelArgumentError || exception is ArgumentException && IsLayersArgument(exception.GetType()))
            return Kerf.Whose.Caller;
        return Kerf.Whose.NotKerfs;
    }

    // The layers' own argument types (Kerf.Modeling's and Kerf.Sketching's, each internal and sealed, from one shared source),
    // by their exact names and assemblies, as IsKerfs tells the modeling layer's failure: trim-safe, no reflection over members
    private static bool IsLayersArgument(Type type) =>
        type.IsSealed
        && type.FullName is "Kerf.Layers.LayerArgumentException" or "Kerf.Layers.LayerArgumentOutOfRangeException" or "Kerf.Layers.LayerArgumentNullException"
        && type.Assembly.GetName().Name is "Kerf.Modeling" or "Kerf.Sketching";

    // A layer's broken internal invariant (Kerf.Layers.LayerFaultException, internal and sealed, one per layer from the shared
    // source), told as the layers' argument types are: by exact name and assembly (decision 3375)
    private static bool IsLayersFault(Type type) =>
        type.IsSealed
        && type.FullName == "Kerf.Layers.LayerFaultException"
        && type.Assembly.GetName().Name is "Kerf.Modeling" or "Kerf.Sketching";

    // What a wrapper holds, through any number of them: a reflected call's, a task's of one
    private static Exception Unwrapped(Exception exception)
    {
        while (exception is System.Reflection.TargetInvocationException or AggregateException { InnerExceptions.Count: 1 }
               && exception.InnerException is { } inner)
            exception = inner;
        return exception;
    }

    // Kerf's own failure types, by their exact type: the modeling layer's sealed ModelingException, as its assembly names
    // it, so an exception of another assembly deriving from ResultFailureException is never read as Kerf's refusal
    private static bool IsKerfs(Type type) =>
        type == typeof(FailedResultValueException)
        || type.IsSealed && type.FullName == "Kerf.Modeling.ModelingException" && type.Assembly.GetName().Name == "Kerf.Modeling";

    /// <summary>Whether this is an error.</summary>
    public bool IsError => Severity == Severity.Error;

    /// <summary>The diagnostic as a compiler would print it: <c>error boolean.self-interfering-shape: …</c>, <c>warning …</c> or <c>info …</c>.</summary>
    public override string ToString() => $"{Severity switch { Severity.Error => "error", Severity.Warning => "warning", Severity.Info => "info", _ => throw new System.Diagnostics.UnreachableException() }} {Code}: {Message}{(Count > 1 ? $" ({Count} times)" : "")}";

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
        // It carries the result's diagnostics, so Whose reads it as its error says: a refusal, or a bug where that error is
        // kerf.engine-fault (decision 3370). A caller's own failed result is read as its own error says, too.
        var first = FirstError(diagnostics)!;
        var errors = diagnostics.Count(d => d.IsError);
        var more = errors switch
        {
            1 => "",
            2 => " (and 1 more error)",
            _ => $" (and {errors - 1} more errors)",
        };
        // The error's own closing period gives way to the sentence's, so it isn't said twice
        var message = $"The result is a failure, with no value: {first.Code}: {first.Message.TrimEnd('.')}{more}. Check IsSuccess, or use TryGetValue, Match or the combinators.";
        // A default result was never an operation's: its error is the caller's own, so nothing for Whose to read as Kerf's
        return first.Code == DiagnosticCode.UninitializedResult
            ? new InvalidOperationException(message)
            : new FailedResultValueException(message, diagnostics);
    }

    /// <summary>Checks that every diagnostic is a warning or an info (for a success) or that there is an error (for a failure).</summary>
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
