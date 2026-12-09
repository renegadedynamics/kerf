using System.Collections.Immutable;
using Kerf.Booleans;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// What the modelling layer was doing when the kernel failed, as the start of the message ("box 0.0 × 1.0 × 1.0 failed: …"),
/// which Bento shows in a cell. It goes through the kernel's diagnostics.
/// </summary>
/// <remarks>
/// <para>
/// An operation that can fail in ways a caller should expect (a primitive with a zero size, a Boolean, a loft, a sweep)
/// runs its kernel calls inside <see cref="Doing{T}"/>. A kernel failure escaping them becomes a failure: its
/// diagnostics are the kernel's (the engine exception's, or a Boolean's alerts, with their codes and sub-shapes), each
/// error's message prefixed with what was being done. Operations nest: a failure inside a fuse inside an extrusion says
/// <c>extrude / fuse of … failed: …</c>.
/// </para>
/// <para>
/// Inside the layer a failure travels as a <see cref="ModelingException"/>, an <see cref="InvalidOperationException"/>
/// (decision 2008), holding its diagnostics (<see cref="Failed"/>), its message the first error's, its inner exception the
/// kernel's own. The public operations that can fail as a caller should expect
/// (<see cref="Operations"/>, the algebra's <c>Add</c>, <c>Subtract</c> and <c>Intersect</c>, the importers) catch it with
/// <see cref="Try{T}"/> and return a failed <see cref="Result{T}"/>; the shorthands that can't return a result (the
/// operators, the objects' constructors, the topological shapes' methods) let it escape, as reading a failed result's
/// value would. The modelling layer's own misuse errors (build123d's ArgumentException and
/// InvalidOperationException) keep their types and messages, but for those an object's constructor meets while building,
/// which are failures (<see cref="Building{T}"/>).
/// </para>
/// </remarks>
internal static class Failures
{
    /// <summary>
    /// Runs <paramref name="operation"/>, turning a kernel failure into a failure (<see cref="Failed"/>) that says what
    /// was being done (<paramref name="what"/>, only formatted on failure).
    /// </summary>
    internal static T Doing<T>(Func<string> what, Func<T> operation)
    {
        try
        {
            return operation();
        }
        catch (Exception e) when (IsKernelFailure(e))
        {
            throw In(what(), e);
        }
    }

    /// <inheritdoc cref="Doing{T}(Func{string}, Func{T})"/>
    internal static void Doing(Func<string> what, Action operation)
    {
        try
        {
            operation();
        }
        catch (Exception e) when (IsKernelFailure(e))
        {
            throw In(what(), e);
        }
    }

    /// <summary>
    /// Whether an exception is a failure of the kernel's (its own exceptions, or one this class made from them), as the
    /// modelling layer's best-effort paths catch.
    /// </summary>
    internal static bool IsKernelFailure(Exception e) => IsFailure(e) || Diagnostic.IsKernelFailure(e) || IsKernelArgumentError(e);

    /// <summary>Whether an exception is a failure this class made (<see cref="Failed"/>).</summary>
    internal static bool IsFailure(Exception e) => e is ModelingException;

    /// <summary>A failure's diagnostics (<see cref="Failed"/>), or none if the exception isn't one.</summary>
    internal static ImmutableArray<Diagnostic> DiagnosticsOf(Exception e) => e is ModelingException failure ? failure.Diagnostics : [];

    /// <summary>
    /// A failure with <paramref name="diagnostics"/> (at least one an error), as the layer carries one to the public
    /// operation that returns it as a result: a <see cref="ModelingException"/> whose message is the first error's, saying
    /// how many more there are.
    /// </summary>
    internal static ModelingException Failed(ImmutableArray<Diagnostic> diagnostics, Exception? inner = null)
    {
        diagnostics = Result<int>.Failure(diagnostics).Diagnostics;
        var errors = diagnostics.Count(d => d.IsError);
        var first = diagnostics.First(d => d.IsError).Message;
        var message = errors switch
        {
            1 => first,
            2 => $"{first} (and 1 more error)",
            _ => $"{first} (and {errors - 1} more errors)",
        };
        return new ModelingException(message, diagnostics, inner);
    }

    // The kernel's public API checks its arguments first (ArgumentException) where OCCT's own checks came later, as its
    // failures (Standard_DomainError): an argument the kernel refuses is the kernel's failure, said in context as one.
    // The kernel's argument exceptions are types of its own, so this doesn't depend on which frame threw: once the JIT
    // inlines a small kernel check into the layer's code, its throw comes from the layer's frame (decision 2028)
    private static bool IsKernelArgumentError(Exception e) => Diagnostic.IsKernelArgumentError(e);

    /// <summary>A refused argument's diagnostic: <c>kerf.invalid-argument</c>, with the kernel's message.</summary>
    private static Diagnostic ArgumentDiagnostic(ArgumentException e)
    {
        var message = e.ParamName is { } name ? e.Message.Replace($" (Parameter '{name}')", "", StringComparison.Ordinal) : e.Message;
        var newline = message.IndexOf('\n');
        return Diagnostic.Error(InvalidArgument, newline < 0 ? message : message[..newline].TrimEnd());
    }

    private static DiagnosticCode InvalidArgument => DiagnosticCode.InvalidArgument;

    /// <summary>
    /// A kernel operation's value, or, if it failed, a failure with its diagnostics that says what was being done
    /// (<paramref name="what"/>, only formatted on failure). Its warnings aren't read.
    /// </summary>
    internal static T Get<T>(Result<T> result, Func<string> what) =>
        result.TryGetValue(out var value) ? value : throw In(what(), Failed(result.Diagnostics).Carrying(result));

    /// <summary>
    /// The value of a kernel member that returns a result where it threw its failure before 0.11 (a measure, a box, a point
    /// by length: kernel decision 42001), or, if it failed, that failure thrown as the kernel's exception was: not yet said
    /// in context, so the operation round it (<see cref="Doing{T}(Func{string}, Func{T})"/>, <see cref="Building{T}"/>,
    /// <see cref="Try{T}"/>) says it in its own words, as it said the kernel's, and a caller with none round it meets the
    /// kernel's diagnostics as they are, in a <see cref="ModelingException"/>. A success's warnings are raised
    /// (<see cref="Warnings"/>), as <see cref="GetWarned{T}"/> raises them: a fit kept past its tolerance, which threw before
    /// 0.11 and is the result's warning since, is said, never dropped (decision 2793; A1b-K review 1).
    /// </summary>
    internal static T ValueOrFailure<T>(this Result<T> result)
    {
        if (!result.TryGetValue(out var value))
            throw new ModelingException(Failed(result.Diagnostics).Message, result.Diagnostics, null) { Unsaid = true };
        foreach (var diagnostic in result.Diagnostics)
            if (!diagnostic.IsError)
                Warnings.Note(diagnostic);
        return value;
    }

    /// <summary>As <see cref="Get{T}"/>, raising the operation's warnings (<see cref="Warnings"/>).</summary>
    internal static T GetWarned<T>(Result<T> result, Func<string> what)
    {
        var value = Get(result, what);
        foreach (var diagnostic in result.Diagnostics)
            if (!diagnostic.IsError)
                Warnings.Note(diagnostic);
        return value;
    }

    /// <summary>
    /// As <see cref="Get{T}"/>, raising the operation's warnings (<see cref="Warnings"/>) with their codes, for an
    /// operation that returns no result of its own to carry them (a mesh's <c>mesh.deflection-exceeded</c>).
    /// </summary>
    internal static T GetWarnedWithCodes<T>(Result<T> result, Func<string> what)
    {
        var value = Get(result, what);
        foreach (var diagnostic in result.Diagnostics)
            if (!diagnostic.IsError)
                Warnings.Warn(diagnostic);
        return value;
    }

    /// <summary>A kernel operation that returns no value: done, or a failure as <see cref="Get{T}"/>.</summary>
    internal static void Check(Result result, Func<string> what)
    {
        if (result.IsFailure)
            throw In(what(), Failed(result.Diagnostics));
    }

    /// <summary>
    /// Whether <paramref name="point"/> is inside <paramref name="shape"/>, outside it or on it; where the kernel's classifier
    /// couldn't decide (every line it tried touches a B-spline or Bézier face, kernel decision 2941), the failure
    /// <see cref="MeasurementDiagnostics.ClassificationUnknown"/>, never a guess.
    /// </summary>
    internal static Containment Classified(in Shape shape, Point3D point, double tolerance)
    {
        Containment state = shape.ClassifyPoint(point, tolerance).ValueOrFailure();
        return state != Containment.Unknown ? state
            : throw Expected(MeasurementDiagnostics.ClassificationUnknown, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"Whether the point ({point.X:G9}, {point.Y:G9}, {point.Z:G9}) is inside the solid couldn't be decided: no line the classifier tried from it could be proved to cross the solid's curved faces where it does. The point may be too near a curved surface, or the shape may be invalid (a face reaching far beyond the rest, or shells that don't close)."));
    }

    /// <summary>
    /// A failure the modelling layer detects that a caller should expect (a fillet that can't be built): an error with
    /// <paramref name="code"/> and <paramref name="message"/>, then the kernel's diagnostics that led to it, if any.
    /// </summary>
    internal static ModelingException Expected(DiagnosticCode code, string message, ImmutableArray<Diagnostic> kernel = default,
                                                       Exception? inner = null, params ReadOnlySpan<Shape> shapes)
    {
        var error = Diagnostic.Error(code, message);
        if (!shapes.IsEmpty)
            error = error.WithShapes(shapes);
        return Failed([error, .. kernel.IsDefault ? [] : kernel], inner);
    }

    /// <summary>
    /// The failure <see cref="ModelingDiagnostics.ForeignSelection"/> for those of <paramref name="given"/> that aren't among
    /// <paramref name="own"/> (a null one isn't), carrying them; or null if every one is. <paramref name="kind"/> and
    /// <paramref name="purpose"/> name one, as "edge" and "to chamfer".
    /// </summary>
    internal static ModelingException? Foreign<T>(IEnumerable<Shape> own, IReadOnlyList<T> given, string kind, string purpose) where T : IShape
    {
        var owned = new HashSet<Shape>(own, ShapeComparer.Same);
        Shape[] foreign = [.. given.Select(g => g.AsShape()).Where(g => g.IsDefault || !owned.Contains(g))];
        if (foreign.Length == 0)
            return null;
        // A selection made on another copy of the part (before it was rebuilt, or moved) is the usual cause
        bool one = foreign.Length == 1;
        string which = given.Count == 1 ? $"The {kind} {purpose}"
            : foreign.Length == given.Count ? $"The {given.Count} {Plural(kind)} {purpose}"
            : $"{foreign.Length} of the {given.Count} {Plural(kind)} {purpose}";
        string message = $"{which} {(one ? "isn't" : "aren't")} the shape's own: {(one ? "it was" : "they were")} taken from "
                         + $"another shape, or from another copy of this one. Select {(one ? "it" : "them")} from the shape itself.";
        return Expected(ModelingDiagnostics.ForeignSelection, message, shapes: foreign);
    }

    /// <summary>
    /// The failure <see cref="ModelingDiagnostics.NoFaces"/> for an operation that makes something of faces given none, only
    /// the shapes of <paramref name="given"/> (vertices, edges or wires), which it carries. <paramref name="what"/> says what
    /// there is nothing to do, as "extrude"; <paramref name="where"/>, if given, replaces "no faces were given".
    /// </summary>
    internal static ModelingException NoFaces(string what, IEnumerable<Shape> given, string? where = null)
    {
        Shape[] shapes = [.. given.Where(g => !g.IsDefault).SelectMany(TopoUtil.TopLevelShapes)];
        return Expected(ModelingDiagnostics.NoFaces,
                        $"There's nothing to {what}: {where ?? "no faces were given"}, only {Contents(shapes)}.", shapes: shapes);
    }

    /// <summary>
    /// The failure <see cref="ModelingDiagnostics.MixedDimensions"/> for an operation that works on a shape of one dimension
    /// (<paramref name="what"/>, as "fillet") given <paramref name="target"/>, which mixes them, carrying its shapes of the
    /// lower dimensions.
    /// </summary>
    internal static ModelingException MixedDimensions(string what, Shape target)
    {
        var shapes = TopoUtil.TopLevelShapes(target);
        var highest = shapes.Max(s => TopoUtil.Dim(s) ?? 0);
        Shape[] main = [.. shapes.Where(s => TopoUtil.Dim(s) == highest)];
        Shape[] others = [.. shapes.Where(s => TopoUtil.Dim(s) != highest)];
        return Expected(ModelingDiagnostics.MixedDimensions,
                        $"Can't {what} a shape that mixes {Contents(main)} with {Contents(others)}: a {what} works on shapes of one "
                        + $"dimension. {char.ToUpperInvariant(what[0])}{what[1..]} the {Plural(KindOf(main[0]))} on their own.",
                        shapes: others);
    }

    // "1 face", "2 edges and 3 vertices": how many there are of each kind, in the order first met
    private static string Contents(IEnumerable<Shape> shapes)
    {
        var counts = shapes.GroupBy(KindOf).Select(g => $"{g.Count()} {(g.Count() == 1 ? g.Key : Plural(g.Key))}").ToList();
        return counts.Count <= 1 ? string.Concat(counts) : $"{string.Join(", ", counts[..^1])} and {counts[^1]}";
    }

    private static string KindOf(Shape shape) => shape.Type switch
    {
        ShapeKind.Vertex => "vertex",
        ShapeKind.Edge => "edge",
        ShapeKind.Wire => "wire",
        ShapeKind.Face => "face",
        ShapeKind.Shell => "shell",
        ShapeKind.Solid => "solid",
        _ => "shape",
    };

    private static string Plural(string kind) => kind == "vertex" ? "vertices" : $"{kind}s";

    /// <summary>
    /// A failure the modelling layer detects from a kernel result: as <see cref="Expected(DiagnosticCode, string, ImmutableArray{Diagnostic}, Exception?, ReadOnlySpan{Shape})"/>,
    /// or, if the kernel made something invalid, the kernel's <c>kerf.invalid-result</c> with this advice after it, carrying the shape
    /// (decision 1742).
    /// </summary>
    internal static ModelingException Expected<T>(DiagnosticCode code, string message, Result<T> kernel)
    {
        if (!kernel.TryGetInvalid(out _))
            return Expected(code, message, kernel.Diagnostics);
        var diagnostics = kernel.Diagnostics;
        var error = diagnostics.First(d => d.IsError);
        return Failed(message.Length == 0 ? diagnostics : diagnostics.Replace(error, error with { Message = $"{error.Message} {message}" })).Carrying(kernel);
    }

    /// <summary>
    /// The failure for <paramref name="shape"/>, which isn't valid: <c>kerf.invalid-result</c>, saying what's wrong with what
    /// the operation made (<paramref name="what"/>), carrying it (decision 1742).
    /// </summary>
    internal static ModelingException Invalid(Shape shape, ValidationReport report, string what, string? advice = null)
    {
        var error = report.ToDiagnostic(what);
        if (advice is not null)
            error = error with { Message = $"{error.Message} {advice}" };
        var failure = Failed([error]);
        failure.Invalid = shape;
        return failure;
    }

    /// <summary>The failure for <paramref name="shape"/>, which is wrong for the reason <paramref name="error"/> gives, carrying it (decision 1860).</summary>
    internal static ModelingException Wrong(Shape shape, Diagnostic error)
    {
        var failure = Failed([error]);
        failure.Invalid = shape;
        return failure;
    }

    /// <summary><paramref name="shape"/> if it's valid, or the failure of <see cref="Invalid"/>.</summary>
    internal static T Valid<T>(T shape, string what, string? advice = null) where T : struct, IShape<T>
    {
        var report = shape.Validate();
        return report.IsValid ? shape : throw Invalid(shape.AsShape(), report, what, advice);
    }

    /// <summary>The shape a failure carries, if it does.</summary>
    internal static Shape? InvalidOf(Exception e) => (e as ModelingException)?.Invalid;

    // This failure with the invalid shape the kernel's result carries, if it does
    private static ModelingException Carrying<T>(this ModelingException failure, Result<T> kernel)
    {
        if (kernel.TryGetInvalid(out var invalid) && ShapeOf(invalid) is { } shape)
            failure.Invalid = shape;
        return failure;
    }

    private static Shape? ShapeOf<T>(T value) => value switch
    {
        ShapeWithHistory<Shape> built => built.Shape,
        ShapeWithHistory<Solid> built => built.Shape,
        ShapeWithHistory<Shell> built => built.Shape,
        ShapeWithHistory<Face> built => built.Shape,
        Kerf.Features.SplitFacesResult split => split.Shape,
        Shape shape => shape,
        Solid solid => solid,
        Shell shell => shell,
        Face face => face,
        _ => null,
    };

    /// <summary>A failure's value as the type a public operation returns, for <see cref="Result{T}.TryGetInvalid"/>.</summary>
    private static bool TryWrap<T>(Shape shape, out T value)
    {
        object? wrapped = default(T) switch
        {
            Shape => shape,
            Solid when shape.TryAs(out Solid solid) => solid,
            Shell when shape.TryAs(out Shell shell) => shell,
            Face when shape.TryAs(out Face face) => face,
            _ => null,
        };
        if (wrapped is null && !typeof(T).IsValueType)
        {
            if (typeof(T) == typeof(Part) || (typeof(T) == typeof(ModelShape) && TopoUtil.Dim(shape) == 3))
                wrapped = new Part(shape);
            else if (typeof(T) == typeof(Sketch) || (typeof(T) == typeof(ModelShape) && TopoUtil.Dim(shape) == 2))
                wrapped = new Sketch(shape);
            else if (typeof(T) == typeof(Curve) || typeof(T) == typeof(ModelShape))
                wrapped = new Curve(shape);
        }
        value = wrapped is T typed ? typed : default!;
        return wrapped is T;
    }

    /// <summary>
    /// A result of an object narrowed to its class, keeping the shape a failure carries: <c>Map</c> doesn't pass that on.
    /// </summary>
    internal static Result<T> Narrowed<T>(this Result<ModelShape> result) where T : ModelShape =>
        result.TryGetInvalid(out var invalid) && TryWrap(invalid.Shape, out T narrowed)
            ? Result<T>.Invalid(narrowed, result.Diagnostics)
            : result.Map(c => c.As<T>());

    /// <summary>
    /// Runs an operation, giving its value, or its failure as a result: a failure's diagnostics (<see cref="Failed"/>),
    /// or a kernel failure that escaped as another exception. Misuse (the modelling layer's own argument checks) and
    /// cancellation still throw. An invalid shape the failure carries is the result's (<c>TryGetInvalid</c>) where the
    /// result's type can hold it; an object's own <c>Make</c> (<c>Result&lt;Ellipse&gt;</c>) can't hold a shape that isn't
    /// that object, so there it is on the first error, among its shapes (decision 52001).
    /// </summary>
    internal static Result<T> Try<T>(Func<T> operation)
    {
        // The Booleans' checks an operation makes share their faces' work, for the operation alone (the kernel's decision 56201,
        // placeholder)
        using var checks = BooleanChecks.Share();
        try
        {
            return Result<T>.Success(operation());
        }
        catch (Exception e) when (IsFailure(e) && e is not ModelingException { Unsaid: true })
        {
            if (InvalidOf(e) is not { } invalid)
                return Result<T>.Failure(DiagnosticsOf(e));
            if (TryWrap(invalid, out T carried))
                return Result<T>.Invalid(carried, DiagnosticsOf(e));
            var diagnostics = DiagnosticsOf(e);
            int first = Enumerable.Range(0, diagnostics.Length).FirstOrDefault(i => diagnostics[i].IsError, -1);
            return first < 0 || diagnostics[first].Shapes.Contains(invalid)
                ? Result<T>.Failure(diagnostics)
                : Result<T>.Failure(diagnostics.SetItem(first, diagnostics[first].WithShapes([.. diagnostics[first].Shapes, invalid])));
        }
        catch (Exception e) when (e is not OperationCanceledException && IsKernelFailure(e))
        {
            return Result<T>.Failure(DiagnosticsOf(In("operation", e)));
        }
    }

    /// <summary>
    /// As <see cref="Try{T}"/>, with the warnings raised meanwhile (<see cref="Warnings"/>) on a successful result: each with
    /// <paramref name="code"/>, or, if that's null, those raised for results (<see cref="Warnings.Warn(Diagnostic)"/>), each
    /// with its own, keeping their shapes. The scopes round the operation get only what the result doesn't carry, so a
    /// caller meets each warning once; what it carries goes on only to an operation round this one, whose result then
    /// carries it in turn (an operation that uses another's value and drops its result would lose them otherwise).
    /// </summary>
    internal static Result<T> TryWarned<T>(DiagnosticCode? code, Func<T> operation)
    {
        Result<T> result;
        IReadOnlyList<(Diagnostic Warning, bool ForResults)> raised;
        WarningScope? outer;
        using (var warnings = Warnings.CaptureForResult())
        {
            outer = warnings.Parent;
            result = Try(operation);
            raised = warnings.RaisedWithKind;
        }
        bool succeeded = result.TryGetValue(out var value);
        bool nested = Warnings.InOperation(outer);
        var carried = ImmutableArray.CreateBuilder<Diagnostic>();
        foreach (var (warning, forResults) in raised)
        {
            bool carries = succeeded && (code is not null || forResults);
            // Each keeps the shapes and values it was raised with
            if (carries)
                carried.Add(code is { } given ? warning with { Code = given } : warning);
            if (!carries || nested)
                Warnings.Raise(outer, warning, forResults);
        }
        // Carried only on a success, so the value is there
        return carried.Count == 0 ? result : Result<T>.Success(value!, carried.ToImmutable());
    }

    /// <summary>
    /// Builds an object for its constructor, so that a failure met while building it is a <see cref="ModelingException"/>
    /// (decision 2008): one already said (<see cref="Failed"/>) as it is; the kernel's, said in context as
    /// <see cref="Doing{T}(Func{string}, Func{T})"/> does; the layer's own (an <see cref="ArgumentException"/> or
    /// <see cref="InvalidOperationException"/> from deep in the topology code) as <see cref="ModelingDiagnostics.ConstructionFailed"/>
    /// with its message. The constructor checks its arguments on their own before, and those errors stay .NET's.
    /// Cancellation still throws.
    /// </summary>
    internal static T Building<T>(Func<string> what, Func<T> build)
    {
        // As in Try: the checks of the Booleans it makes share their faces' work, for this alone
        using var checks = BooleanChecks.Share();
        try
        {
            return build();
        }
        catch (ModelingException e) when (!e.Unsaid)
        {
            throw;
        }
        catch (Exception e) when (e is not OperationCanceledException && (Diagnostic.IsKernelFailure(e) || IsKernelArgumentError(e) || e is ModelingException { Unsaid: true }))
        {
            throw In(what(), e);
        }
        catch (Exception e) when (e is ArgumentException or InvalidOperationException)
        {
            var message = e is ArgumentException { ParamName: { } name } ? e.Message.Replace($" (Parameter '{name}')", "", StringComparison.Ordinal) : e.Message;
            throw Failed([Diagnostic.Error(ModelingDiagnostics.ConstructionFailed, message)], e);
        }
    }

    /// <summary>The failure for a kernel failure met while doing <paramref name="what"/>.</summary>
    internal static ModelingException In(string what, Exception failure)
    {
        string operation = what;
        ImmutableArray<Diagnostic> cause;
        Exception kernel;
        if (failure is ModelingException known)
        {
            // An operation that reported its own failure in its own name isn't named twice ("loft / loft")
            if (known.Operation is { } inner && inner != what)
                operation = $"{what} / {inner}";
            cause = known.Cause ?? known.Diagnostics;
            kernel = failure.InnerException ?? failure;
        }
        else
        {
            cause = [failure is ArgumentException argument && !Diagnostic.IsKernelFailure(failure) ? ArgumentDiagnostic(argument) : Diagnostic.FromException(failure)];
            kernel = failure;
        }
        var diagnostics = cause.Select(d => d.IsError ? d with { Message = $"{operation} failed: {d.Message}" } : d).ToImmutableArray();
        var exception = Failed(diagnostics, kernel);
        exception.Invalid = InvalidOf(failure);
        exception.Operation = operation;
        exception.Cause = cause;
        return exception;
    }
}
