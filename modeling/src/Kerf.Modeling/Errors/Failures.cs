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
        catch (ModelingException e)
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
        catch (ModelingException e)
        {
            throw In(what(), e);
        }
    }

    /// <summary>
    /// Whether an exception is a failure (<see cref="Failed"/>): what the layer's best-effort paths catch. Since 0.11 the
    /// kernel throws no expected failure (its members return results, kernel decisions 3008 and 3010) and an argument
    /// exception is the caller's broken precondition, so the kernel's refusals of arguments are no longer read here (decision
    /// 3034). The kernel's own failures a few of its members still let out where the geometry can't be made (unit MOB's
    /// list) are Kerf's bugs (<see cref="Diagnostic.Whose(Exception)"/>) and reach the caller as they were thrown.
    /// </summary>
    internal static bool IsFailure(Exception e) => e is ModelingException;

    /// <summary>A failure's diagnostics (<see cref="Failed"/>), or none if the exception isn't one.</summary>
    internal static ImmutableArray<Diagnostic> DiagnosticsOf(Exception e) => e is ModelingException failure ? failure.Diagnostics : [];

    /// <summary>
    /// A length the kernel's curves measure (<c>Length</c>, <c>LengthBetween</c>), its refusal the layer's failure: the
    /// kernel's members that return a double throw a refusal as a <see cref="ResultFailureException"/> carrying its diagnostic
    /// (kernel decision 3685), and the layer's members fail with a <see cref="ModelingException"/> as everywhere else.
    /// </summary>
    internal static double Measured(Func<double> length)
    {
        try
        {
            return length();
        }
        catch (ResultFailureException e) when (e is not ModelingException)
        {
            throw Failed(e.Diagnostics, e);
        }
    }

    /// <summary>
    /// A failure with <paramref name="diagnostics"/> (at least one an error), as the layer carries one to the public
    /// operation that returns it as a result: a <see cref="ModelingException"/> whose message is the first error's, saying
    /// how many more there are. Each diagnostic once: the same one given twice (a kernel's failure that is also among its
    /// further failures) is kept once, as a failure carrying warnings always kept it (<see cref="WithWarnings"/>; lane TOL2:
    /// a fillet too large said its limit twice, and once where the info stating its tolerance came with it).
    /// </summary>
    internal static ModelingException Failed(ImmutableArray<Diagnostic> diagnostics, Exception? inner = null)
    {
        if (!diagnostics.IsDefault)
        {
            var seen = new HashSet<Diagnostic>(ReferenceEqualityComparer.Instance);
            diagnostics = [.. diagnostics.Where(seen.Add)];
        }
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

    /// <summary>
    /// A kernel operation's value, or, if it failed, a failure with its diagnostics that says what was being done
    /// (<paramref name="what"/>, only formatted on failure). Its warnings are raised for the step running
    /// (<see cref="WarningLog"/>): no kernel result's warning is dropped (decision 3033; K-15 gap G7).
    /// </summary>
    internal static T Get<T>(Result<T> result, Func<string> what)
    {
        if (!result.TryGetValue(out var value))
            throw In(what(), Failed(result.Diagnostics).Carrying(result));
        RaiseWarnings(result.Diagnostics);
        return value;
    }

    /// <summary>
    /// Where a kernel operation failed with a bug in the port met while the kernel turned its inputs' seams or spheres before a
    /// Boolean (<c>kerf.engine-fault</c> carrying the value <c>turning</c>), the failure to throw, as <see cref="Get{T}"/>
    /// would; null otherwise. For a route that reads any other failure as "keep what was made" or "try another way": a
    /// turning's fault is never read so, as what was made can be wrong where the fault stopped the check or the retry (the
    /// split lane's review 5, M1). Any other failure, a bug met in a Boolean itself too, is read as the route always read it
    /// (review 6, S1): there what the route falls back on doesn't hang on the Boolean that faulted.
    /// </summary>
    internal static ModelingException? Faulted<T>(Result<T> result, Func<string> what) =>
        result.IsFailure && result.Diagnostics.Any(IsTurningFault)
            ? In(what(), Failed(result.Diagnostics).Carrying(result))
            : null;

    /// <summary>Whether a diagnostic is a fault met turning a Boolean's inputs' seams or spheres: an error,
    /// <c>kerf.engine-fault</c>, carrying <c>turning</c> (kernel/docs/api/diagnostics.md; the kernel's <c>TurnedSeams.Fault</c>
    /// sets it).</summary>
    internal static bool IsTurningFault(Diagnostic d) => d.IsError && d.Code == DiagnosticCode.EngineFault && d.TryGetValue("turning", out _);

    /// <summary>As <see cref="Get{T}"/>, for a kernel sweep, which the layer runs in the frame asked and no other (kernel
    /// decision 3383), so it has no word of another frame to raise.</summary>
    internal static T GetSwept<T>(Result<T> result, Func<string> what) => Get(result, what);

    /// <summary>
    /// A kernel result's value, if it succeeded, its warnings raised for the step running as <see cref="Get{T}"/> raises
    /// them; a failure is the caller's to say. For the kernel results the layer reads directly, where a failure is turned
    /// into its own words or a fallback (decision 3033's list).
    /// </summary>
    internal static bool TryKeep<T>(this Result<T> result, [System.Diagnostics.CodeAnalysis.MaybeNullWhen(false)] out T value)
    {
        if (!result.TryGetValue(out value))
            return false;
        RaiseWarnings(result.Diagnostics);
        return true;
    }

    /// <summary>
    /// A successful kernel result's warnings, raised for the step running: for a result read before the step knew it would
    /// use it (a trial kept), raised once it is used (decision 3033's list).
    /// </summary>
    internal static void Keep<T>(Result<T> result)
    {
        if (result.IsSuccess)
            RaiseWarnings(result.Diagnostics);
    }

    // The warnings among a successful kernel result's diagnostics, raised for the step running
    internal static void RaiseWarnings(ImmutableArray<Diagnostic> diagnostics)
    {
        foreach (var diagnostic in diagnostics)
            if (!diagnostic.IsError)
                WarningLog.Raise(diagnostic);
    }

    /// <summary>
    /// The value of a kernel member that returns a result where it threw its failure before 0.11 (a measure, a box, a point
    /// by length: kernel decision 3008), or, if it failed, that failure thrown as the kernel's exception was: not yet said
    /// in context, so the operation round it (<see cref="Doing{T}(Func{string}, Func{T})"/>, <see cref="Building{T}"/>,
    /// <see cref="Try{T}"/>) says it in its own words, as it said the kernel's, and a caller with none round it meets the
    /// kernel's diagnostics as they are, in a <see cref="ModelingException"/>. A success's warnings are raised for the step
    /// running (<see cref="WarningLog"/>), as <see cref="Get{T}"/> raises them: a fit kept past its tolerance, which threw
    /// before 0.11 and is the result's warning since, is carried by what the step makes, or, in a member whose value can't
    /// carry it (a measure, a point), is thrown as the failure it threw before 0.11 (decision 3031).
    /// </summary>
    internal static T ValueOrFailure<T>(this Result<T> result)
    {
        if (!result.TryGetValue(out var value))
            throw new ModelingException(Failed(result.Diagnostics).Message, result.Diagnostics, null) { Unsaid = true };
        RaiseWarnings(result.Diagnostics);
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
    /// couldn't decide (every line it tried touches a curved face too closely, kernel decision 2941), the failure
    /// <see cref="MeasurementDiagnostics.ClassificationUnknown"/>, never a guess.
    /// </summary>
    internal static Containment Classified(in Shape shape, Point3D point, double tolerance)
    {
        Result<Containment> classified = shape.ClassifyPoint(point, tolerance);
        // Where the kernel's classifier failed (kernel decision 3692), its warning naming the fault isn't raised alone (a
        // member whose value can't carry a warning would throw it as its own error): it follows this error, which says so
        bool failed = classified.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.ClassificationFailed);
        Containment state = failed ? Containment.Unknown
            : classified.ValueOrFailure();
        if (state != Containment.Unknown)
            return state;
        throw Expected(MeasurementDiagnostics.ClassificationUnknown, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"Whether the point {Relocation.Point(point, static c => c.ToString("G9", System.Globalization.CultureInfo.InvariantCulture))} is inside the solid couldn't be decided: ")
            + (failed ? "the kernel's classifier failed (the next diagnostic says how): a fault of the kernel, or a shape damaged past what it can read."
                      : "no line the classifier tried from it could be proved to cross the solid's curved faces where it does. The point may be too near a curved surface, or the shape may be invalid (a face reaching far beyond the rest, or shells that don't close)."),
            kernel: classified.Diagnostics.Where(d => d.Code == MeasurementDiagnostics.ClassificationFailed).ToImmutableArray());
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
    /// Runs an operation as a step (<see cref="WarningLog"/>), giving its value, or its failure, as a result: a failure's
    /// diagnostics (<see cref="Failed"/>). Misuse (an argument exception: the caller's broken precondition, decision 3034),
    /// cancellation and a fault still throw. An invalid shape the failure carries is the result's (<c>TryGetInvalid</c>) where
    /// the result's type can hold it; an object's own <c>Make</c> (<c>Result&lt;Ellipse&gt;</c>) can't hold a shape that isn't
    /// that object, so there it is on the first error, among its shapes (decision 3037).
    /// </summary>
    /// <remarks>
    /// The warnings raised while it ran are the result's, in the order raised, and, where its value is an object
    /// (<see cref="ModelShape"/>), that object's own (<see cref="ModelShape.WarningHistory"/>), the same diagnostics, its
    /// inputs' histories beside them: so the two agree (decision 3032). A failure's diagnostics are its warnings, then its
    /// errors. A step inside another hands its warnings on to the outer one, which carries them too.
    /// </remarks>
    internal static Result<T> Try<T>(Func<T> operation)
    {
        Result<T> result;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            result = TryCore(operation);
        var raised = log.Raised;
        if (!result.TryGetValue(out var value))
        {
            if (raised.Count == 0)
                return result;
            var diagnostics = WithWarnings(raised, result.Diagnostics);
            return result.TryGetInvalid(out var invalid) ? Result<T>.Invalid(invalid, diagnostics) : Result<T>.Failure(diagnostics);
        }
        value = Carried(value, log);
        raised = log.Raised;
        if (log.Refusal is { } wrong)
            return FoundWrong<T>(wrong, raised);
        // A result weaker than the assurance required is refused (decision 3430)
        if (WarningLog.RequiredRefusal(value) is { } refused)
            return Refused(value, raised, refused);
        return raised.Count == 0 ? (ReferenceEquals(value, result.Value) ? result : Result<T>.Success(value)) : Result<T>.Success(value, [.. raised]);
    }

    // The refusal of a result weaker than required: its warnings, then the error
    private static Result<T> Refused<T>(T value, IReadOnlyList<Diagnostic> raised, Diagnostic refused) =>
        Result<T>.Failure(WithWarnings(raised, [refused]));

    // The refusal of a result the general checks found wrong (GeneralChecks): its warnings, then the error, carrying the shape as
    // any failure carries one
    private static Result<T> FoundWrong<T>((Shape Shape, Diagnostic Error) wrong, IReadOnlyList<Diagnostic> raised)
    {
        var failed = TryCore<T>(() => throw Wrong(wrong.Shape, wrong.Error));
        var diagnostics = WithWarnings(raised, failed.Diagnostics);
        return failed.TryGetInvalid(out var invalid) ? Result<T>.Invalid(invalid, diagnostics) : Result<T>.Failure(diagnostics);
    }

    /// <summary>
    /// An operation that builds its own result as a step (decision 3032): the warnings it raises and those its result
    /// already holds are the step's own, on the result and on the object it carries, each once; a failure it throws is its
    /// failure, as <see cref="Try{T}"/>'s.
    /// </summary>
    internal static Result<T> Carrying<T>(Func<Result<T>> operation)
    {
        Result<Result<T>> tried;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            tried = TryCore(() =>
            {
                var made = operation();
                foreach (var diagnostic in made.Diagnostics)
                    if (!diagnostic.IsError)
                        WarningLog.Raise(diagnostic);
                return made;
            });
        var raised = log.Raised;
        if (!tried.TryGetValue(out var result))
            return Result<T>.Failure(WithWarnings(raised, tried.Diagnostics));
        if (result.TryGetValue(out var value))
        {
            value = Carried(value, log);
            raised = log.Raised;
            if (log.Refusal is { } wrong)
                return FoundWrong<T>(wrong, raised);
            if (WarningLog.RequiredRefusal(value) is { } refused)
                return Refused(value, raised, refused);
            return Result<T>.Success(value, [.. raised]);
        }
        var diagnostics = WithWarnings(raised, [.. result.Diagnostics.Where(d => d.IsError)]);
        return result.TryGetInvalid(out var invalid) ? Result<T>.Invalid(invalid, diagnostics) : Result<T>.Failure(diagnostics);
    }

    /// <summary>
    /// <paramref name="value"/> carrying the step's warnings (<paramref name="log"/>'s) and its inputs' histories, where it
    /// is an object; any other value as it is (its result carries the warnings).
    /// </summary>
    internal static T Carried<T>(T value, WarningLog.Collector log)
    {
        // A loft's part, given with its report: the one value that holds an object rather than being one (found merging
        // FOLDPROOF: its part carried none of the loft's warnings)
        if (value is LoftedPart lofted)
            return (T)(object)(lofted with { Part = Carried(lofted.Part, log) });
        // A surface loft's, given with its report, likewise
        if (value is LoftedSurface surface)
            return (T)(object)(surface with { Surface = Carried(surface.Surface, log) });
        // A sweep's shape, given with its report, likewise
        if (value is ISwept swept)
            return (T)swept.Carrying(shape => Carried(shape, log));
        if (value is not ModelShape made)
            return value;
        // The general checks, of what the outermost step gives alone
        WarningLog.CheckResult(made.ShapeHeld, log, made.AssuranceHeld);
        // Its tags as the step leaves them (decision 77001); the outermost step's caller is warned of those lost or unknown, so
        // that what a trial or a stage inside it lost is said only if the result lacks it
        made = made.TagsAfterStep(log.Tagged, WarningLog.IsCarried ? null : log.AddAtEnd);
        // What the object already carries came from the step too (a copy of an input, an object made inside it)
        var history = WarningHistory.Of(log.Raised, [.. log.Inputs, made.WarningsHeld], log.Met);
        // How sure it is: what the step stated, above what it took in (decision 3430)
        var assurance = ShapeAssurance.AfterStep(log, made.AssuranceHeld);
        return (T)(object)made.WithWarnings(history).WithAssurance(assurance);
    }

    /// <summary>
    /// The general checks of a shape a constructor built as the outermost step, which collected in <paramref name="log"/>
    /// (<see cref="WarningLog.CheckResult"/>).
    /// </summary>
    /// <exception cref="ModelingException">The shape is proved wrong; it is carried.</exception>
    internal static void CheckAsBuilt(Shape shape, WarningLog.Collector log)
    {
        WarningLog.CheckResult(shape, log);
        if (log.Refusal is { } wrong)
            throw Wrong(wrong.Shape, wrong.Error).WithWarnings(log.Raised, WithWarnings);
    }

    // Warnings, then a failure's diagnostics, each once
    private static ImmutableArray<Diagnostic> WithWarnings(IReadOnlyList<Diagnostic> warnings, ImmutableArray<Diagnostic> diagnostics)
    {
        var seen = new HashSet<Diagnostic>(ReferenceEqualityComparer.Instance);
        var all = ImmutableArray.CreateBuilder<Diagnostic>();
        foreach (var d in diagnostics.Where(d => !d.IsError).Concat(warnings).Concat(diagnostics.Where(d => d.IsError)))
            if (seen.Add(d))
                all.Add(d);
        return all.ToImmutable();
    }

    /// <summary>
    /// Runs <paramref name="operation"/>, the work of a step that collects in <paramref name="log"/>; a failure escaping it
    /// carries the warnings raised before it, so they aren't lost with the value they would have been on.
    /// </summary>
    internal static T WarningsOnFailure<T>(WarningLog.Collector log, Func<T> operation)
    {
        try
        {
            return operation();
        }
        catch (ModelingException e) when (log.Raised.Count > 0)
        {
            throw e.WithWarnings(log.Raised, WithWarnings);
        }
    }

    /// <summary>
    /// What <paramref name="operation"/> gives and the warnings raised meanwhile, for a member that returns them beside its
    /// answer; a step around it hears them too, and a failure carries them.
    /// </summary>
    internal static (T Value, ImmutableArray<Diagnostic> Warnings) Answered<T>(Func<T> operation)
    {
        T value;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            value = WarningsOnFailure(log, operation);
        return (value, [.. log.Raised]);
    }

    /// <summary>
    /// What <paramref name="operation"/> gives, each warning raised meanwhile raised for the step running with
    /// <paramref name="subject"/> before its words: one of several alike pieces of a step's work, saying which.
    /// </summary>
    internal static T Naming<T>(Func<string> subject, Func<T> operation)
    {
        // Not handed on as they are: said again below, named
        WarningLog.Collector log;
        using (log = WarningLog.Trying())
        {
            try
            {
                return operation();
            }
            finally
            {
                log.Dispose();
                if (log.Raised.Count > 0)
                {
                    string name = subject();
                    foreach (var warning in log.Raised)
                        WarningLog.Raise(warning with { Message = $"{name}: {warning.Message}" });
                }
            }
        }
    }

    /// <summary>
    /// A shorthand that makes an object (an operator, <c>Scaled</c>, <c>Clean</c>) run as a step: the object carries the
    /// warnings raised meanwhile (<see cref="ModelShape.WarningHistory"/>), and a failure, which it throws, carries them.
    /// </summary>
    /// <remarks>
    /// Where what it makes isn't an object (a kernel shape given for one), it can't carry them: asked alone, they are thrown
    /// as <see cref="Uncarried{T}"/> throws them.
    /// </remarks>
    internal static T Step<T>(Func<T> operation)
    {
        bool outer = WarningLog.IsCarried;
        T made;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            made = WarningsOnFailure(log, operation);
        if (made is not ModelShape && !outer && WarningLog.NeedAttention(log.Raised))
            throw WarningLog.NotCarried(log.Raised);
        var carried = Carried(made, log);
        if (log.Refusal is { } wrong)
            throw Wrong(wrong.Shape, wrong.Error).WithWarnings(log.Raised, WithWarnings);
        // A shorthand's result weaker than the assurance required is refused, thrown (decision 3430)
        if (WarningLog.RequiredRefusal(carried) is { } refused)
            throw Failed(WithWarnings(log.Raised, [refused]));
        return carried;
    }

    /// <summary>
    /// A public member whose value can't carry a warning (a kernel shape, a measure), run whole before its warnings are
    /// judged: run inside a step, the step carries them; asked alone, a failure it meets is thrown with the warnings raised
    /// before it, and a value made with warnings is never given, the warnings thrown as the failure they would otherwise
    /// hide (decision 3031), every one of them, rather than the first as it was raised.
    /// </summary>
    internal static T Uncarried<T>(Func<T> operation)
    {
        if (WarningLog.IsCarried)
            return operation();
        T made;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            made = WarningsOnFailure(log, operation);
        if (WarningLog.NeedAttention(log.Raised))
            throw WarningLog.NotCarried(log.Raised);
        return made;
    }

    // The operation's value, or its failure as a result
    private static Result<T> TryCore<T>(Func<T> operation)
    {
        // The Booleans' checks an operation makes share their faces' work, for the operation alone (the kernel's decision 3124)
        using var checks = BooleanChecks.Use();
        try
        {
            return Result<T>.Success(operation());
        }
        catch (ModelingException e) when (!e.Unsaid)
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
        catch (ModelingException e)
        {
            return Result<T>.Failure(DiagnosticsOf(In("operation", e)));
        }
    }

    /// <summary>
    /// Builds an object for its constructor, so that a failure met while building it is a <see cref="ModelingException"/>
    /// (decision 2008): one already said (<see cref="Failed"/>) as it is; the kernel's, said in context as
    /// <see cref="Doing{T}(Func{string}, Func{T})"/> does; the layer's own (an <see cref="ArgumentException"/> or
    /// <see cref="InvalidOperationException"/> from deep in the topology code) as <see cref="ModelingDiagnostics.ConstructionFailed"/>
    /// with its message. The constructor checks its arguments on their own before, and those errors stay .NET's, as an argument the
    /// kernel refuses does (<see cref="IsKernelRefusal"/>, decision 3034).
    /// Cancellation still throws.
    /// </summary>
    internal static T Building<T>(Func<string> what, Func<T> build)
    {
        // As in Try: the checks of the Booleans it makes share their faces' work, for this alone
        using var checks = BooleanChecks.Use();
        try
        {
            return build();
        }
        catch (ModelingException e) when (!e.Unsaid)
        {
            throw;
        }
        catch (ModelingException e)
        {
            throw In(what(), e);
        }
        catch (Exception e) when (e is ArgumentException or InvalidOperationException && !IsKernelRefusal(e))
        {
            var message = e is ArgumentException { ParamName: { } name } ? e.Message.Replace($" (Parameter '{name}')", "", StringComparison.Ordinal) : e.Message;
            throw Failed([Diagnostic.Error(ModelingDiagnostics.ConstructionFailed, message)], e);
        }
    }

    // The kernel's argument exceptions are types of its own (KernelArgumentException and its two kin, internal to it; its
    // analyzer KERF0004 reports any other), each .NET's type of that name underneath: told by the assembly that defines the
    // exception's type, so a kernel refusal is told wherever the JIT compiled the check (kernel decision 2028), on the
    // public API alone (unit 10M1)
    private static readonly System.Reflection.Assembly Kernel = typeof(Diagnostic).Assembly;

    /// <summary>
    /// Whether <paramref name="e"/> is an argument the kernel refused: the caller's broken precondition, which every step of
    /// the layer lets through as it was thrown (decision 3034), where the layer's own argument exception met while building
    /// is a failure.
    /// </summary>
    internal static bool IsKernelRefusal(Exception e) => e is ArgumentException && e.GetType().Assembly == Kernel;

    /// <summary>The failure for a kernel failure met while doing <paramref name="what"/>.</summary>
    internal static ModelingException In(string what, ModelingException failure)
    {
        string operation = what;
        ImmutableArray<Diagnostic> cause;
        Exception kernel;
        // An operation that reported its own failure in its own name isn't named twice ("loft / loft")
        if (failure.Operation is { } inner && inner != what)
            operation = $"{what} / {inner}";
        cause = failure.Cause ?? failure.Diagnostics;
        kernel = failure.InnerException ?? failure;
        var diagnostics = cause.Select(d => d.IsError ? d with { Message = $"{operation} failed: {d.Message}" } : d).ToImmutableArray();
        var exception = Failed(diagnostics, kernel);
        exception.Invalid = InvalidOf(failure);
        exception.Operation = operation;
        exception.Cause = cause;
        return exception;
    }
}

/// <summary>
/// What a constructor makes as its step (<see cref="ModelShape"/>'s constructor taking a builder), made when the step runs and
/// kept for the rest of the constructor to read: the shape and what it was made with (a text's font).
/// </summary>
internal sealed class Deferred<T>(Func<T> make)
{
    private T? _made;
    private bool _done;

    /// <summary>Makes it, once.</summary>
    internal T Make()
    {
        if (!_done)
            (_made, _done) = (make(), true);
        return _made!;
    }

    /// <summary>What was made.</summary>
    internal T Made => _done ? _made! : throw new InvalidOperationException("Read before it was made.");
}
