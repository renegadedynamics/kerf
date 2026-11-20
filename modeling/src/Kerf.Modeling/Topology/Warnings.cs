using System.Diagnostics;

namespace Kerf.Modeling;

/// <summary>
/// Warnings about operations that went ahead despite a problem, as build123d gives with Python's <c>warnings</c>. They
/// are written to the trace, and collected by each <see cref="Capture"/> scope the operation runs in, each with its code
/// and shapes (<see cref="WarningScope.Diagnostics"/>) as well as its words: a scope follows
/// its thread and async flow, so operations running at once on other threads (other cells, say) don't see each
/// other's warnings.
/// </summary>
/// <remarks>
/// A scope collects from <see cref="Capture"/> until it is disposed, on the flow that opened it and in the tasks and
/// parallel loops started from it, and nothing after: disposing it ends it everywhere, on whichever thread or task the
/// <c>Dispose</c> runs, and a warning raised once <c>Dispose</c> has returned (by a task that outlived the scope, say)
/// goes to the enclosing scopes still open, not to it.
/// </remarks>
public static class Warnings
{
    private static readonly AsyncLocal<WarningScope?> Current = new();

    /// <summary>
    /// A scope collecting the warnings raised until it is disposed, by this thread or the tasks it awaits; enclosing
    /// scopes collect them too.
    /// </summary>
    /// <example><code>
    /// using (var warnings = Warnings.Capture())
    /// {
    ///     var swept = Solid.Sweep(section, path);
    ///     ShowWarnings(warnings.Messages);
    /// }
    /// </code></example>
    public static WarningScope Capture() => Current.Value = new WarningScope(WarningScope.Live(Current.Value));

    /// <summary>
    /// A warning for the scopes open, which an operation that returns a result also adds to the result's diagnostics: a
    /// kernel's, with its code and shapes, or one of the layer's own raised for that.
    /// </summary>
    internal static void Warn(Diagnostic warning) => Warn(warning, forResults: true);

    /// <summary>
    /// A warning for the scopes open only, which an operation that returns a result doesn't add to its diagnostics: those
    /// the layer raised in words alone before they had codes, and a shorthand's kernel warnings.
    /// </summary>
    internal static void Note(Diagnostic warning) => Warn(warning, forResults: false);

    /// <summary>As <see cref="Note(Diagnostic)"/>, a warning of <paramref name="code"/> with <paramref name="message"/>.</summary>
    internal static void Note(DiagnosticCode code, string message) => Note(Diagnostic.Warning(code, message));

    private static void Warn(Diagnostic warning, bool forResults)
    {
        // A warning is a warning, whatever severity the diagnostic it came from had
        if (warning.IsError)
            warning = warning with { Severity = Severity.Warning };
        Trace.TraceWarning(warning.Message);
        for (var scope = Current.Value; scope is not null; scope = scope.Parent)
            scope.Add(warning, forResults);
    }

    /// <summary>Ends <paramref name="scope"/> here too, if it is this flow's innermost.</summary>
    internal static void Ended(WarningScope scope)
    {
        if (ReferenceEquals(Current.Value, scope))
            Current.Value = WarningScope.Live(scope.Parent);
    }
}

/// <summary>The warnings raised within a <see cref="Warnings.Capture"/> scope.</summary>
public sealed class WarningScope : IDisposable
{
    private readonly List<(Diagnostic Warning, bool ForResults)> _raised = [];
    // Set under the lock, so no warning is added once Dispose has returned
    private volatile bool _ended;

    internal WarningScope(WarningScope? parent) => Parent = parent;

    internal WarningScope? Parent { get; }

    /// <summary>The innermost scope from <paramref name="scope"/> out that hasn't ended.</summary>
    internal static WarningScope? Live(WarningScope? scope)
    {
        while (scope is { _ended: true })
            scope = scope.Parent;
        return scope;
    }

    /// <summary>The warnings so far, in the order they were raised.</summary>
    public IReadOnlyList<string> Messages
    {
        get
        {
            lock (_raised)
                return [.. _raised.Select(r => r.Warning.Message)];
        }
    }

    /// <summary>
    /// The warnings so far, in the order they were raised, each a <see cref="Diagnostic"/> of
    /// <see cref="Severity.Warning"/> with its code (<c>modeling.no-history</c>, <c>meshing.deflection-exceeded</c>,
    /// <c>modeling.not-cleaned</c>…), its message, which is <see cref="Messages"/>' text, and the shapes it concerns:
    /// for a program to tell warnings apart without reading their words. diagnostics.md lists the codes.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>A warning an operation's result carries reaches the scope too.</b> An operation that returns a
    /// <see cref="Result{T}"/> (<c>Operations.Sweep</c>, a Boolean's <c>Add</c>, <c>Text</c>…) puts the warnings it raised
    /// in the result's <c>Diagnostics</c>, and every scope open around it collects them as well, so a caller that reads
    /// both sees each twice. Read the result's for the operation's own warnings, and the scope's for those no result
    /// carries (the shorthands, <c>Select.New</c>, <c>Tessellate</c>). The two copies are equal (<c>Equals</c>), but for a
    /// sweep's, which the result gives under <c>modeling.sweep-warning</c> and the scope under the kernel's own code; a
    /// caller that reads both drops from the scope's those the result has.
    /// </para>
    /// </remarks>
    /// <example><code>
    /// using var warnings = Warnings.Capture();
    /// var part = Fillet(box, box.Edges(), 1).Value;
    /// foreach (Diagnostic warning in warnings.Diagnostics)
    ///     Show(warning.Code, warning.Message, warning.Shapes);
    /// </code></example>
    public IReadOnlyList<Diagnostic> Diagnostics
    {
        get
        {
            lock (_raised)
                return [.. _raised.Select(r => r.Warning)];
        }
    }

    /// <summary>
    /// The warnings so far, each with its code if it was raised to go into an operation's result (a kernel's warning, or one
    /// of the layer's raised for that), else null.
    /// </summary>
    internal IReadOnlyList<(string Message, DiagnosticCode? Code)> Raised
    {
        get
        {
            lock (_raised)
                return [.. _raised.Select(r => (r.Warning.Message, r.ForResults ? r.Warning.Code : (DiagnosticCode?)null))];
        }
    }

    /// <summary>The warnings so far, each with whether it was raised to go into an operation's result.</summary>
    internal IReadOnlyList<(Diagnostic Warning, bool ForResults)> RaisedWithKind
    {
        get
        {
            lock (_raised)
                return [.. _raised];
        }
    }

    // Tasks started in the scope may warn from several threads at once; an ended scope takes nothing
    internal void Add(Diagnostic warning, bool forResults)
    {
        if (_ended)
            return;
        lock (_raised)
        {
            if (!_ended)
                _raised.Add((warning, forResults));
        }
    }

    /// <summary>
    /// Ends the scope, wherever it is disposed: on the flow that opened it, and in the tasks started from it. Later
    /// warnings go to the enclosing scopes still open, if any.
    /// </summary>
    public void Dispose()
    {
        lock (_raised)
            _ended = true;
        Warnings.Ended(this);
    }
}
