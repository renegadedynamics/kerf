// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Exchange.Documents;
using Kerf.Engine.Exchange.Framework.Selection;
using Kerf.Engine.Exchange.Step;
using Kerf.Engine.Exchange.Step.Caf;
using Kerf.Engine.Exchange.Step.Construct;
using Kerf.Engine.Exchange.Step.Data;
using Kerf.Engine.Exchange.Step.Parser;
using Kerf.Engine.Foundation;
using Kerf.Meshing;
using Kerf.Topology;
using Units = Kerf.Engine.Exchange.Framework.UnitsMethods;

namespace Kerf.Exchange;

/// <summary>
/// STEP (ISO 10303-21), read and written through OCCT's STEPCAFControl over the assembly tree: parts, assemblies, names,
/// colours and placements (docs/api/exchange.md). Data that may be hostile is read within <see cref="ReadLimits"/>.
/// </summary>
public static class Step
{
    /// <summary>
    /// The model of STEP data: the free shapes as roots (one as it is, several in an assembly), assemblies with their
    /// components placed, names and colours. Data that refers to other STEP files is refused: there is no folder to read
    /// them from.
    /// </summary>
    /// <returns>The model, or a failure: <c>exchange.malformed</c>; <c>exchange.limit-exceeded</c> for data past
    /// <see cref="ReadLimits"/> (with the <c>count</c> and the <c>limit</c> where the limit is
    /// <see cref="ReadLimits.MaxNodes"/> or <see cref="ReadLimits.MaxExpandedShapes"/>, counted before the work they bound);
    /// <c>exchange.external-references-not-read</c>; the reader's status (<c>exchange.invalid-data</c>…);
    /// <see cref="ExchangeDiagnostics.NothingDone"/> for data that parsed but gave no shape (no product or shape representation, every entity
    /// of a type the reader doesn't support, or every root giving nothing: the message says which, decision 3001), with the
    /// warnings of what was left out; or <c>kerf.engine-fault</c> where the reader met a fault of its
    /// own, which is a bug in Kerf (decision 2889). A model that places a shared assembly or part in several places holds
    /// one node for it, in each (decision 2888). The model's lengths are millimetres, converted from the
    /// units the data declares, which its root's <see cref="ModelNode.FileUnits"/> names. A model may come with warnings:
    /// <see cref="ExchangeDiagnostics.EntitySkipped"/> for entities left out, <see cref="ExchangeDiagnostics.InvalidFace"/> for faces the read's check found
    /// invalid, <see cref="ExchangeDiagnostics.SolidNotClosed"/> for solids read back with a shell that isn't closed (held as
    /// open shells, decision 3644), <see cref="ExchangeDiagnostics.UnitMissing"/> for data declaring no length unit, <see cref="ExchangeDiagnostics.UnitUnnamed"/> for one without a
    /// name and <see cref="ExchangeDiagnostics.UnitsMixed"/> for several. A model read holds at least one face, edge or vertex: one that gives
    /// some parts and leaves others out is a success with those warnings.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<ModelNode> Read(Stream stream, StepReadOptions? options = null, IProgress<double>? progress = null,
                                         CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        return ReadCore("STEP data", stream, options ?? StepReadOptions.Default, null, progress, cancellationToken);
    }

    /// <summary>
    /// The model of a STEP file (see the stream form). With <see cref="StepReadOptions.ReadExternalReferences"/>, the other
    /// STEP files it refers to are read from its folder, and only from inside it.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="FileNotFoundException">There is no such file.</exception>
    public static Result<ModelNode> Read(string path, StepReadOptions? options = null, IProgress<double>? progress = null,
                                         CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(path);
        options ??= StepReadOptions.Default;
        string full = Path.GetFullPath(path);
        using var file = new FileStream(full, FileMode.Open, FileAccess.Read, FileShare.Read);
        return ReadCore(full, file, options, options.ReadExternalReferences ? Path.GetDirectoryName(full) : null, progress, cancellationToken);
    }

    /// <summary>
    /// <see cref="Read(Stream, StepReadOptions?, IProgress{double}?, CancellationToken)"/> with its input read
    /// asynchronously: the stream's bytes are read into memory without blocking a thread (up to
    /// <see cref="ReadLimits.MaxBytes"/> and one more, so data past the limit is refused as the synchronous form refuses
    /// it), then parsed and translated synchronously, on the thread the read finished on. The same result as the
    /// synchronous form, which parses as it reads: this one holds the file's bytes in memory while it parses.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<ModelNode>> ReadAsync(Stream stream, StepReadOptions? options = null, IProgress<double>? progress = null,
                                                    CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= StepReadOptions.Default;
        return MemorySpool.ReadThenAsync(stream, options.Limits.MaxBytes,
                                         data => ReadCore("STEP data", data, options, null, progress, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Read(string, StepReadOptions?, IProgress{double}?, CancellationToken)"/> with the file read
    /// asynchronously, as the stream form reads its stream. The file is opened before the task is returned, so a
    /// missing one throws as it does in the synchronous form. The other STEP files it refers to, with
    /// <see cref="StepReadOptions.ReadExternalReferences"/>, are read synchronously while it is translated.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="FileNotFoundException">There is no such file.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<ModelNode>> ReadAsync(string path, StepReadOptions? options = null, IProgress<double>? progress = null,
                                                    CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(path);
        options ??= StepReadOptions.Default;
        string full = Path.GetFullPath(path);
        var file = new FileStream(full, FileMode.Open, FileAccess.Read, FileShare.Read, 4096, FileOptions.Asynchronous | FileOptions.SequentialScan);
        return ReadFile(file, full, options, progress, cancellationToken);

        static async Task<Result<ModelNode>> ReadFile(FileStream file, string full, StepReadOptions options, IProgress<double>? progress,
                                                     CancellationToken cancellationToken)
        {
            MemorySpool data;
            using (file)
            {
                data = await MemorySpool.ReadFromAsync(file, options.Limits.MaxBytes, Cancellation.Effective(cancellationToken)).ConfigureAwait(false);
            }

            using (data)
            {
                return ReadCore(full, data, options, options.ReadExternalReferences ? Path.GetDirectoryName(full) : null, progress, cancellationToken);
            }
        }
    }

    /// <summary>
    /// <see cref="Write(ModelNode, Stream, StepWriteOptions?, IProgress{double}?, CancellationToken)"/> with its output
    /// written asynchronously: the STEP is built in memory, synchronously, on the caller's thread, then written to the
    /// stream without blocking a thread, and the stream flushed. The same bytes as the synchronous form, but for the
    /// time of writing in the header; nothing is written on a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream stream, StepWriteOptions? options = null, IProgress<double>? progress = null,
                                          CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(model, data, options, progress, cancellationToken), cancellationToken);
    }

    /// <summary>Writes a shape as STEP asynchronously: one part (see the model form).</summary>
    /// <exception cref="ArgumentException">The shape is null.</exception>
    public static Task<Result> WriteAsync(Shape shape, Stream stream, StepWriteOptions? options = null, IProgress<double>? progress = null,
                                          CancellationToken cancellationToken = default)
        => WriteAsync(ModelNode.Part(shape), stream, options, progress, cancellationToken);

    /// <summary>
    /// Writes a model as STEP (AP214): a product per part and assembly, the parts of one shape, name and colour written
    /// once and placed by each of their instances. The shapes are written as they are, without OCCT's shape processing.
    /// </summary>
    /// <returns>Success, with the warning <see cref="ExchangeDiagnostics.PartNotWritten"/> where a piece of the model has no
    /// STEP form and was left out; or a failure (<c>exchange.write-failed</c>) if the model couldn't be translated.</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(ModelNode model, Stream stream, StepWriteOptions? options = null, IProgress<double>? progress = null,
                               CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= StepWriteOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);

        // STEP holds solids and surfaces, not triangles: a mesh is written as the solid it bounds, its warnings with the
        // result, or the write fails with the mesh's own code (Swarf's request 38, decision 2809). It wrote an empty
        // part before
        var meshWarnings = new List<Diagnostic>();
        Result<ModelNode> solids = MeshesAsSolids(model, meshWarnings);
        if (!solids.TryGetValue(out ModelNode? solidModel))
        {
            return Result.Failure([.. solids.Diagnostics]);
        }

        Result written = WriteSolids(solidModel, stream, options, progress, cancellationToken);
        return meshWarnings.Count == 0 || written.IsFailure ? written : Result.Success([.. meshWarnings, .. written.Diagnostics.Where(d => !d.IsError)]);
    }

    // The model with each mesh in it (a mesh part's triangles, or mesh-only faces in a shape) made the solid it bounds
    private static Result<ModelNode> MeshesAsSolids(ModelNode node, List<Diagnostic> warnings)
    {
        ModelNode result = node;
        if (node.Mesh is { } mesh)
        {
            Result<Shape> solid = mesh.ToSolid();
            if (!solid.TryGetValue(out Shape made))
            {
                return Refused(solid, node);
            }

            warnings.AddRange(solid.Diagnostics);
            result = result with { Mesh = null, Shape = made };
        }
        else if (node.Shape is { } shape && MeshParts.Of(shape).HasMesh)
        {
            Result<Shape> solid = MeshParts.SolidOf(shape);
            if (!solid.TryGetValue(out Shape made))
            {
                return Refused(solid, node);
            }

            warnings.AddRange(solid.Diagnostics);
            result = result with { Shape = made };
        }

        if (!node.Children.IsDefaultOrEmpty)
        {
            var children = ImmutableArray.CreateBuilder<ModelNode>(node.Children.Length);
            foreach (ModelNode child in node.Children)
            {
                Result<ModelNode> converted = MeshesAsSolids(child, warnings);
                if (!converted.TryGetValue(out ModelNode? made))
                {
                    return converted;
                }

                children.Add(made);
            }

            result = result with { Children = children.MoveToImmutable() };
        }

        return result;

        static Result<ModelNode> Refused(Result<Shape> solid, ModelNode node) => Result<ModelNode>.Failure([.. solid.Diagnostics.Select(d => d.IsError ? d with
        {
            Message = $"STEP holds solids, not triangles, so a mesh is written as the solid it bounds, and {(node.Name is { Length: > 0 } name ? $"{name}'s" : "this one")} bounds none: {d.Message} (TriangleMesh.ToSolid, Operations.MeshToSolid in the modelling layer, say the same.)",
        } : d)]);
    }

    private static Result WriteSolids(ModelNode model, Stream stream, StepWriteOptions options, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        // The shapes' unit is the document's (XCAF's length unit, in metres); the file's is the writer's, which converts
        // every length from the one to the other (decision 2707: the file was the shapes' numbers labelled in its unit)
        double millimetres = options.Unit.MillimetersPerUnit();
        var shapesUnit = Units.GetLengthUnitByFactorValue(millimetres);
        var unit = Units.GetLengthUnitByFactorValue((options.FileUnit ?? options.Unit).MillimetersPerUnit());
        // An approximation the translation keeps past its tolerance is said (decision 2793): the tree's making too, which
        // copies a part met twice and can make its curves on faces on the fly (A1b-K review 1, decision 3010)
        using InexactFits.Scope fits = InexactFits.Watch();
        Tree tree = ExchangeTree.ToTree(model, mesh: null)
                                .WithLengthUnit(new DocumentLengthUnit(Units.DumpLengthUnit(shapesUnit), millimetres / 1000.0));
        var document = ExchangeDocument.FromTree(tree);
        var writer = new CafWriter();
        writer.SetColorMode(true);
        writer.SetNameMode(true);
        writer.SetLayerMode(true);
        writer.SetCleanDuplicates(options.CleanDuplicates);
        var parameters = writer.Writer().Model().InternalParameters;
        parameters.InitFromStatic(writer.Writer().WS().Statics());
        parameters.WriteUnit = unit;
        parameters.WriteSurfaceCurMode = options.WriteParametricCurves;
        parameters.WritePrecisionMode = (Parameters.WriteMode_PrecisionMode)(int)options.Uncertainty;
        parameters.CleanDuplicates = options.CleanDuplicates;
        parameters.WriteSchema = options.Schema switch
        {
            StepSchema.Ap203 => Parameters.WriteMode_StepSchema.WriteMode_StepSchema_AP203,
            StepSchema.Ap242 => Parameters.WriteMode_StepSchema.WriteMode_StepSchema_AP242DIS,
            StepSchema.Ap214 => Parameters.WriteMode_StepSchema.WriteMode_StepSchema_AP214IS,
            _ => throw new KernelArgumentOutOfRangeException(nameof(options), options.Schema, "An unknown STEP schema."),
        };
        bool done;
        try
        {
            done = writer.Transfer(document, in parameters, ModelType.AsIs, null, new ProgressIndicator(cancellationToken, progress).Start());
            Cancellation.ThrowIfRequested(cancellationToken);
            if (options.Timestamp is var timestamp
                && writer.Writer().Model().HeaderEntity(typeof(global::Kerf.Engine.Exchange.Step.Header.FileName)) is global::Kerf.Engine.Exchange.Step.Header.FileName fileName)
            {
                fileName.SetTimeStamp(new global::Kerf.Engine.TCollection_HAsciiString(timestamp));
            }

            using OperationContext.Scope texts = OperationContext.Begin(StepWriter.TextsAsDirectives, true);
            done = done && writer.WriteStream(stream) == ReturnStatus.RetDone;
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, $"The model couldn't be written as STEP ({FailureDiagnostics.PublicText(e)})."));
        }

        if (!done)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, "The model couldn't be written as STEP."));
        }

        Diagnostic?[] said =
        [
            global::Kerf.Engine.Foundation.EngineOperation.Inexact(fits.Recorded),
            Unwritten((writer.Writer().WS().NormAdaptor()?.ActorWrite() as ActorWrite)?.Unwritten ?? []),
        ];
        return said.Any(d => d is not null) ? Result.Success([.. said.OfType<Diagnostic>()]) : Result.Success();
    }

    // The warning for the pieces of the shapes the translation wrote nothing for (decision 3674), or null for none
    private static Diagnostic? Unwritten(List<Shape> pieces)
    {
        if (pieces.Count == 0)
        {
            return null;
        }

        string kinds = string.Join(", ", pieces.GroupBy(p => p.Type).Select(g => string.Create(CultureInfo.InvariantCulture, $"{g.Count()} {g.Key.ToString().ToLowerInvariant()}{(g.Count() == 1 ? "" : "s")}")));
        return Diagnostic.Warning(ExchangeDiagnostics.PartNotWritten,
                                  $"STEP has no form for some of the model, so it was left out of the file: {kinds}, without a curve or surface that can be written.")
                         .WithValue("count", pieces.Count).WithShapes([.. pieces]);
    }

    /// <summary>Writes a shape as STEP: one part (see the model form).</summary>
    /// <exception cref="ArgumentException">The shape is null.</exception>
    public static Result Write(Shape shape, Stream stream, StepWriteOptions? options = null, IProgress<double>? progress = null,
                               CancellationToken cancellationToken = default)
        => Write(ModelNode.Part(shape), stream, options, progress, cancellationToken);

    /// <summary>
    /// The warning for entities the reader couldn't load or translate, so that what refers to them is missing from the
    /// model (decision 2308): those whose data failed its checks as the file was loaded, a reference to an entity that
    /// isn't in the file among them, those whose translation recorded a failure, and those the translation refused
    /// (<paramref name="refused"/>: a B-spline whose data can't be a spline's, decision 2956, and an element of a
    /// geometric set that made nothing, decision 2957). Where nothing is left of the model (<paramref name="empty"/>, the
    /// read then failing, decision 3001), the warning says so (decision 2315). The entities the translation refused are
    /// listed first, in the order refused, then the others by number, and the reason names its entity ("The first (#n)
    /// says"), so that a face left out is found by its number among many unresolved references (decision 3135). Null
    /// where there are none.
    /// </summary>
    private static Diagnostic? SkippedEntities(CafReader reader, bool empty, EntityRefusals refused)
    {
        if (reader.Reader().WS() is not { } session || session.Model() is not StepModel model)
        {
            return null;
        }

        // The entities the translation refused, in the order refused, then the others by number (decision 3135: a face
        // left out is named first, not lost among the unresolved references after the first eight)
        var ids = new HashSet<int>();
        var refusedIds = new List<int>();
        var otherIds = new SortedSet<int>();
        string? reason = null;
        string? reasonOf = null;
        void Note(Kerf.Engine.Foundation.Transient? entity, Kerf.Engine.Exchange.Framework.FrameworkCheck? check, string? why = null)
        {
            int id = entity is null ? 0 : model.IdentLabel(entity);
            if (entity is null || !ids.Add(id))
            {
                return;
            }
            (why is not null ? (ICollection<int>)refusedIds : otherIds).Add(id);
            if (reason is null && why is not null)
            {
                reason = why;
            }
            if (reason is null && check is { FailCount: > 0 })
            {
                reason = check.CFail(1);
            }
            if (reason is not null)
            {
                reasonOf ??= FormattableString.Invariant($"#{id}");
            }
        }

        // The entities the translation refused first, as each says why, where the failures of what refers to them say
        // only that it wasn't made (decision 2956); an external file's are of its own data, not this file's numbers
        bool anyRefused = false;
        foreach ((Kerf.Engine.Foundation.Transient entity, string refusal) in refused.Refused)
        {
            if (model.Number(entity) > 0)
            {
                anyRefused = true;
                Note(entity, null, refusal);
            }
        }
        for (int number = 1; number <= model.EntityCount; number++)
        {
            if (model.IsErrorEntity(number))
            {
                Note(model.Value(number), model.ReportEntity(number)?.Check());
            }
        }
        if (session.TransferReader()?.TransientProcess() is { } process)
        {
            for (int item = 1; item <= process.MappedCount; item++)
            {
                if (process.MapItem(item) is { } binder && binder.Check() is { HasFailed: true } check)
                {
                    Note(process.Mapped(item), check);
                }
            }
        }
        // The attribute records the reader passed over (decision 2889): an external file's by its own number and its name,
        // after the file's own, as the file read numbers none of them (review 1, S4)
        var external = new SortedSet<(string File, int Number)>(Comparer<(string File, int Number)>.Create(
            (x, y) => string.CompareOrdinal(x.File, y.File) is var byFile and not 0 ? byFile : x.Number.CompareTo(y.Number)));
        foreach ((int number, string? file, string unread) in reader.UnreadAttributes)
        {
            if (file is null ? ids.Add(number) : external.Add((file, number)))
            {
                if (file is null)
                {
                    otherIds.Add(number);
                }
                if (reason is null)
                {
                    reason = unread;
                    reasonOf = file is null ? FormattableString.Invariant($"#{number}") : FormattableString.Invariant($"#{number} of {file}");
                }
            }
        }
        int count = ids.Count + external.Count;
        if (count == 0)
        {
            return null;
        }

        IEnumerable<string> named = refusedIds.Concat(otherIds).Select(id => FormattableString.Invariant($"#{id}"))
            .Concat(external.Select(x => FormattableString.Invariant($"#{x.Number} of {x.File}")));
        string listed = string.Join(", ", named.Take(8));
        string more = count > 8 ? FormattableString.Invariant($" and {count - 8} more") : "";
        // The first refused entity's reason leads the list; otherwise the reason is the first failure's text, of an
        // entity that needn't be the first listed, so it is said as that entity's (review 2)
        string why = string.IsNullOrWhiteSpace(reason) ? "" : anyRefused ? $" The first ({reasonOf}) says: {reason.Trim()}." : $" {reasonOf} says: {reason.Trim()}.";
        string nothing = empty ? " Nothing else was read: the model is empty." : "";
        return Diagnostic.Warning(ExchangeDiagnostics.EntitySkipped,
            FormattableString.Invariant($"{count} entities of the STEP data couldn't be read, and what refers to them is missing from the model{(anyRefused ? " or, where it could be, was made without them" : "")}: {listed}{more}.") + why + nothing)
            .WithValue("count", count);
    }

    /// <summary>
    /// The warning for the external references whose stated format is none of STEP's (decision 2958): read as STEP, as
    /// the file's content decides (the owner's ruling E1), and said as information; or, were the reader to pass them over
    /// (<c>CafReader.ReadsExternFormat</c>), passed over with their parts empty. Null where there are none.
    /// </summary>
    private static Diagnostic? ExternFormatsNamed(CafReader reader)
    {
        IReadOnlyList<(string Reference, string Format, bool Read, string? From)> named = reader.ExternFormatsNamed;
        if (named.Count == 0)
        {
            return null;
        }

        static string Listed<T>(IReadOnlyList<T> items, Func<T, string> one) =>
            string.Join(", ", items.Take(8).Select(one)) + (items.Count > 8 ? FormattableString.Invariant($" and {items.Count - 8} more") : "");

        var read = named.Where(n => n.Read).ToList();
        var passed = named.Where(n => !n.Read).ToList();
        string Item((string Reference, string Format, bool Read, string? From) n) =>
            n.From is null ? $"{n.Reference} ('{n.Format}')" : $"{n.Reference} ('{n.Format}', named in {n.From})";
        string Count(int count) => count == 1 ? "1 external reference" : FormattableString.Invariant($"{count} external references");
        var parts = new List<string>();
        if (read.Count > 0)
        {
            parts.Add($"{Count(read.Count)} of the STEP data {(read.Count == 1 ? "gives its" : "give their")} file's format as other than STEP AP203, AP214 or AP242, and {(read.Count == 1 ? "was" : "were")} read as STEP all the same, as the file's content decides: {Listed(read, Item)}.");
        }
        if (passed.Count > 0)
        {
            parts.Add($"{Count(passed.Count)} of the STEP data {(passed.Count == 1 ? "names a file" : "name files")} of a format other than STEP AP203, AP214 or AP242, which {(passed.Count == 1 ? "wasn't" : "weren't")} read, and the {(passed.Count == 1 ? "part it holds is" : "parts they hold are")} empty in the model: {Listed(passed, Item)}.");
        }
        return Diagnostic.Warning(ExchangeDiagnostics.ExternalReferencesNotRead, string.Join(" ", parts)).WithValue("count", named.Count);
    }

    /// <summary>
    /// The warning for the external references whose file gave no shape (decision 2960): a file that isn't STEP data, a
    /// STEP file of no shape, a reference that names no file, or no part, or the file read itself, a ring of files, the
    /// budget of external files spent. Their parts are empty in the model, where OCCT leaves them so without a word. Null
    /// where there are none.
    /// </summary>
    private static Diagnostic? ExternUnread(CafReader reader)
    {
        IReadOnlyList<(string Reference, string Why, string? From)> unread = reader.ExternUnread;
        if (unread.Count == 0)
        {
            return null;
        }

        string listed = string.Join("; ", unread.Take(8).Select(u => u.From is null ? $"{u.Reference}: {u.Why}" : $"{u.Reference}, named in {u.From}: {u.Why}"))
                        + (unread.Count > 8 ? FormattableString.Invariant($"; and {unread.Count - 8} more") : "");
        string count = unread.Count == 1 ? "1 external reference" : FormattableString.Invariant($"{unread.Count} external references");
        return Diagnostic.Warning(ExchangeDiagnostics.ExternalReferencesNotRead,
            $"{count} of the STEP data gave no shape, and the {(unread.Count == 1 ? "part it holds is" : "parts they hold are")} empty in the model: {listed}.")
            .WithValue("count", unread.Count);
    }

    /// <summary>
    /// Whether a part of the model holds a face, an edge or a vertex (decision 3001), where only a vertex was looked for
    /// before, so a model of tessellated faces, which have none, was called empty: each node once, however often it is
    /// placed (a model read shares them, decision 2888), where its compound of placed parts
    /// (<see cref="ModelNode.ToShape"/>) was explored before. A model of empty compounds, shells or solids holds nothing.
    /// </summary>
    private static bool HoldsShape(ModelNode model)
    {
        var seen = new HashSet<ModelNode>(ReferenceEqualityComparer.Instance);
        var stack = new Stack<ModelNode>();
        stack.Push(model);
        while (stack.Count > 0)
        {
            ModelNode node = stack.Pop();
            if (!seen.Add(node))
            {
                continue;
            }

            Cancellation.ThrowIfRequested();
            if (node.Mesh is not null
                || node.Shape is { } shape && (new Kerf.Engine.Topology.Explorer(shape, Kerf.Topology.ShapeKind.Face).More()
                                               || new Kerf.Engine.Topology.Explorer(shape, Kerf.Topology.ShapeKind.Edge).More()
                                               || new Kerf.Engine.Topology.Explorer(shape, Kerf.Topology.ShapeKind.Vertex).More()))
            {
                return true;
            }

            foreach (ModelNode child in node.Children)
            {
                stack.Push(child);
            }
        }

        return false;
    }

    /// <summary>
    /// The error of a read of data that parsed but gave no shape (<see cref="ExchangeDiagnostics.NothingDone"/>, decision 3001), saying why as
    /// far as the data shows it: it holds no entities; every entity is of a type the reader doesn't support; it holds no
    /// product or shape representation to transfer; or its roots, how many and of what kinds, gave nothing, and how many
    /// of them failed, with the first failure's text. With the values <c>entities</c> and <c>roots</c>.
    /// </summary>
    private static Diagnostic NothingRead(CafReader reader)
    {
        StepModel? model = reader.Reader().WS()?.Model() as StepModel;
        int entities = model?.EntityCount ?? 0;
        static string Entities(int n) => n == 1 ? "1 entity" : FormattableString.Invariant($"{n} entities");
        Diagnostic Error(string message, int roots) =>
            Diagnostic.Error(ExchangeDiagnostics.NothingDone, message).WithValue("entities", entities).WithValue("roots", roots);
        if (model is null || entities == 0)
        {
            return Error("Nothing was read: the STEP data holds no entities.", 0);
        }

        // The types the reader doesn't support, as the data spells them, in the order met
        var unsupported = new List<string>();
        int unknown = 0;
        for (int number = 1; number <= entities; number++)
        {
            if (model.Value(number) is UndefinedEntity entity)
            {
                unknown++;
                string type = entity.IsComplex ? "(" + string.Join(",", Chain(entity)) + ")" : entity.StepType();
                if (!unsupported.Contains(type, StringComparer.Ordinal))
                {
                    unsupported.Add(type);
                }
            }
        }
        string types = string.Join(", ", unsupported.Take(8)) + (unsupported.Count > 8 ? FormattableString.Invariant($" and {unsupported.Count - 8} more") : "");

        int count = reader.Reader().NbRootsForTransfer();
        if (count == 0)
        {
            return Error(unknown == entities
                ? $"Nothing was read: the STEP data holds no product or shape representation to read, as every one of its {Entities(entities)} is of a type the reader doesn't support ({types})."
                : $"Nothing was read: the STEP data holds no product or shape representation to read among its {Entities(entities)}"
                  + (unknown == 0 ? "." : FormattableString.Invariant($", {unknown} of them of types the reader doesn't support ({types}).")), 0);
        }

        // The roots by their STEP types, in the order met, and those whose transfer failed
        Kerf.Engine.Exchange.Step.Selections.StepType? signature = null;
        if (model.Protocol() is StepProtocol protocol)
        {
            signature = new Kerf.Engine.Exchange.Step.Selections.StepType();
            signature.SetProtocol(protocol);
        }
        var kinds = new List<string>();
        var ofKind = new Dictionary<string, int>(StringComparer.Ordinal);
        int failed = 0;
        string? reason = null;
        var process = reader.Reader().WS()?.TransferReader()?.TransientProcess();
        for (int i = 1; i <= count; i++)
        {
            Transient root = reader.Reader().RootForTransfer(i)!;
            string type = signature?.Value(root, model) ?? model.TypeName(root, complet: false);
            if (ofKind.TryGetValue(type, out int seen))
            {
                ofKind[type] = seen + 1;
            }
            else
            {
                kinds.Add(type);
                ofKind[type] = 1;
            }
            if (process?.Find(root)?.Check() is { HasFailed: true } check)
            {
                failed++;
                reason ??= check.FailCount > 0 ? check.CFail(1) : null;
            }
        }
        string roots = count == 1 ? "its root" : FormattableString.Invariant($"all {count} of its roots");
        string listed = string.Join(", ", kinds.Select(k => FormattableString.Invariant($"{ofKind[k]} {k}")));
        string failures = failed == 0
            ? ""
            : (failed == count ? (count == 1 ? "; its transfer failed" : "; the transfer of each failed") : FormattableString.Invariant($"; the transfer of {failed} of them failed"))
              + (string.IsNullOrWhiteSpace(reason) ? "" : $", the first saying: {reason.Trim()}");
        return Error($"Nothing was read: {roots} for transfer in the STEP data ({listed}) gave no shape{failures}.", count);

        static IEnumerable<string> Chain(UndefinedEntity? entity)
        {
            for (; entity is not null; entity = entity.Next())
            {
                yield return entity.StepType();
            }
        }
    }

    /// <summary>
    /// The warning of data some of whose parts declare no length unit, read as millimetres (<see cref="ExchangeDiagnostics.UnitMissing"/>),
    /// naming them, the first eight; null where every part declares one (decision 2707).
    /// </summary>
    private static Diagnostic? UnitMissingWarning(List<(string Part, string? Unit, double Millimetres)> declared)
    {
        List<string> parts = [.. declared.Where(d => d.Unit is null).Select(d => d.Part).Distinct(StringComparer.Ordinal)];
        if (parts.Count == 0)
        {
            return null;
        }

        string named = string.Join(", ", parts.Take(8).Select(p => $"'{p}'")) + (parts.Count > 8 ? FormattableString.Invariant($" and {parts.Count - 8} more") : "");
        string which = parts.Count == declared.Count
            ? "The STEP data doesn't say what unit its lengths are in"
            : $"The STEP data doesn't say what unit the lengths of {(parts.Count == 1 ? "a part" : "some parts")} are in ({named})";
        return Diagnostic.Warning(ExchangeDiagnostics.UnitMissing, $"{which}, so they are read as millimetres{(parts.Count == declared.Count ? $" ({named})" : "")}.");
    }

    /// <summary>
    /// The warnings of data some of whose parts declare a length unit without a name (<see cref="ExchangeDiagnostics.UnitUnnamed"/>): one for
    /// each size of such a unit, naming its parts (the first eight) with the size as <c>millimetres</c>, in the order the
    /// sizes are first met; none where no part has one (decision 2815). Two unnamed units of different sizes are two
    /// units, and each part is converted from its own.
    /// </summary>
    private static IEnumerable<Diagnostic> UnitUnnamedWarnings(List<(string Part, string? Unit, double Millimetres)> declared)
    {
        // NaN (a size that couldn't be worked out) is a group of its own
        foreach (var group in declared.Where(d => d.Unit is { Length: 0 }).GroupBy(d => double.IsNaN(d.Millimetres) ? double.NaN : d.Millimetres))
        {
            List<string> parts = [.. group.Select(d => d.Part).Distinct(StringComparer.Ordinal)];
            string named = string.Join(", ", parts.Take(8).Select(p => $"'{p}'")) + (parts.Count > 8 ? FormattableString.Invariant($" and {parts.Count - 8} more") : "");
            double millimetres = group.Key;
            string size = double.IsNaN(millimetres) ? " (of a size that can't be worked out)" : FormattableString.Invariant($" of {millimetres:G} mm");
            var warning = Diagnostic.Warning(ExchangeDiagnostics.UnitUnnamed, FormattableString.Invariant(
                $"The STEP data gives the length unit of {(parts.Count == 1 ? "a part" : "some parts")} ({named}) no name: its lengths are converted from that unit{size} to millimetres."));
            yield return double.IsNaN(millimetres) ? warning : warning.WithValue("millimetres", millimetres);
        }
    }

    /// <summary>
    /// The warning of data that declares more than one length unit, each part converted from its own
    /// (<see cref="ExchangeDiagnostics.UnitsMixed"/>); null for one or none (decision 2707).
    /// </summary>
    private static Diagnostic? UnitsMixedWarning(ImmutableArray<string> units) => units.Length > 1
        ? Diagnostic.Warning(ExchangeDiagnostics.UnitsMixed, $"The STEP data uses more than one length unit ({string.Join(", ", units.Select(u => u.Length == 0 ? "one without a name" : u))}); each part is converted from its own.")
        : null;

    /// <summary>
    /// The warning for edges on a periodic curve too short for the kernel to resolve (decision 2859): how many, and the
    /// STEP identifiers of the first eight. Null where there are none.
    /// </summary>
    private static Diagnostic? ShortPieces(CafReader reader)
    {
        if (reader.Reader().WS() is not { } session || session.TransferReader()?.TransientProcess() is not { } process
            || process.ShortPieces.Count == 0)
        {
            return null;
        }
        var ids = new SortedSet<int>();
        if (session.Model() is StepModel model)
        {
            foreach (var entity in process.ShortPieces)
            {
                if (model.IdentLabel(entity) is > 0 and var id)
                {
                    ids.Add(id);
                }
            }
        }
        int count = process.ShortPieces.Count;
        string which = ids.Count == 0
            ? ""
            : FormattableString.Invariant($" (#{string.Join(", #", ids.Take(8))}") + (ids.Count > 8 ? FormattableString.Invariant($" and {ids.Count - 8} more") : "") + ")";
        return Diagnostic.Warning(ConstructionDiagnostics.PieceTooShort,
            FormattableString.Invariant($"{(count == 1 ? "1 edge" : $"{count} edges")} of the STEP data{which} {(count == 1 ? "spans" : "span")} less of {(count == 1 ? "its" : "their")} periodic curve's parameter than the kernel resolves (1e-9), which the edge builder refuses: the model holds {(count == 1 ? "it" : "them")} as the file gives {(count == 1 ? "it" : "them")}, and an operation on {(count == 1 ? "it" : "them")} may take {(count == 1 ? "it" : "each")} for the whole curve or fail."));
    }

    /// <summary>
    /// The warning for faces the read's check found invalid after healing (decision 2314): how many, and the STEP
    /// identifiers of the faces they were read from, the first eight. Null where there are none.
    /// </summary>
    /// <summary>
    /// Kerf (decision 3135): the faces the healing left with no edge on a surface of infinite extent that couldn't be
    /// traced to the file's entity, so were kept as their surface's whole extent rather than left out unnamed, said as
    /// such (<c>exchange.invalid-face</c>). Null where there are none.
    /// </summary>
    private static Diagnostic? BoundlessFaces(CafReader reader)
    {
        if (reader.Reader().WS() is not { } session || session.TransferReader()?.TransientProcess() is not { } process
            || process.BoundlessFaces.Count == 0)
        {
            return null;
        }

        int count = process.BoundlessFaces.Count;
        return Diagnostic.Warning(ExchangeDiagnostics.InvalidFace, count == 1
            ? "1 face of the STEP data had all its edges removed by the healing, leaving its surface's whole extent, which is infinite; it couldn't be traced to its entity in the data, so the model holds it as healed rather than leave it out unnamed."
            : FormattableString.Invariant($"{count} faces of the STEP data had all their edges removed by the healing, leaving their surfaces' whole extent, which is infinite; they couldn't be traced to their entities in the data, so the model holds them as healed rather than leave them out unnamed."))
            .WithValue("count", count);
    }

    /// <summary>
    /// Kerf (decision 3380): the warning of a read whose shapes hold edges or vertices with tolerances above the read's
    /// largest (<c>read.maxprecision.val</c>), which the read reaches only where the data's edges lie that far off its
    /// surfaces (<see cref="ExchangeDiagnostics.ToleranceGrown"/>). One pass over each shape's edges and vertices, each
    /// once, reading only their tolerances; null where none is past it.
    /// </summary>
    private static Diagnostic? TolerancesGrown(CafReader reader, ModelNode model)
    {
        double limit = ReadLimit(reader);
        if (!(limit > 0))
        {
            return null;
        }
        var seenNodes = new HashSet<ModelNode>(ReferenceEqualityComparer.Instance);
        var seenShapes = new HashSet<object>(ReferenceEqualityComparer.Instance);
        var stack = new Stack<ModelNode>();
        stack.Push(model);
        int count = 0;
        double largest = 0;
        // Each part holding such a tolerance, by name, with its largest, in the order found
        var parts = new List<(string Name, double Largest)>();
        while (stack.Count > 0)
        {
            ModelNode node = stack.Pop();
            if (!seenNodes.Add(node))
            {
                continue;
            }
            Cancellation.ThrowIfRequested();
            if (node.Shape is { } shape)
            {
                double here = 0;
                foreach (ShapeKind kind in new[] { ShapeKind.Edge, ShapeKind.Vertex })
                {
                    for (var ex = new Kerf.Engine.Topology.Explorer(shape, kind); ex.More(); ex.Next())
                    {
                        Shape sub = ex.Current();
                        if (sub.TShape() is not { } t || !seenShapes.Add(t))
                        {
                            continue;
                        }
                        double tolerance = kind == ShapeKind.Edge
                            ? Kerf.Engine.Topology.Brep.Tool.Tolerance(Kerf.Engine.Topology.ShapeCasts.Edge(sub))
                            : Kerf.Engine.Topology.Brep.Tool.Tolerance(Kerf.Engine.Topology.ShapeCasts.Vertex(sub));
                        if (tolerance > limit * 1.001)
                        {
                            count++;
                            here = Math.Max(here, tolerance);
                        }
                    }
                }
                if (here > 0)
                {
                    // (Kerf's and OCCT's writers name a product they weren't given a name for 'Kerf STEP translator n' or
                    // 'Open CASCADE STEP translator n': no name of the maker's, so said as unnamed)
                    bool unnamed = string.IsNullOrEmpty(node.Name) || node.Name.Contains("STEP translator", StringComparison.Ordinal);
                    parts.Add((unnamed ? "an unnamed part" : $"'{node.Name}'", here));
                    largest = Math.Max(largest, here);
                }
            }
            foreach (ModelNode child in node.Children)
            {
                stack.Push(child);
            }
        }
        if (count == 0)
        {
            return null;
        }
        string which = count == 1 ? "1 edge or vertex" : FormattableString.Invariant($"{count} edges and vertices");
        string named = string.Join(", ", parts.Take(8).Select(p => FormattableString.Invariant($"{p.Name} ({p.Largest:G6} mm)")))
                       + (parts.Count > 8 ? FormattableString.Invariant($" and {parts.Count - 8} more") : "");
        return Diagnostic.Warning(ExchangeDiagnostics.ToleranceGrown, FormattableString.Invariant(
                $"{which} of the STEP data came out with tolerances above the read's largest, {limit:G6} mm, up to {largest:G6} mm, in {named}: the data's edges lie that far off its surfaces (a surface cut short of its face, or edges drawn elsewhere), and the read grew the tolerances to reach them. The shape checks as valid at those tolerances, but its volume, boxes and distances may be wrong by as much."))
            // decision 3745: a tolerance can come out infinite, which a diagnostic's value can't be
            .WithValue("count", count).WithValue("largest", Math.Min(largest, double.MaxValue)).WithValue(DiagnosticValue.Limit, limit);
    }

    // The read's own cap on tolerances: the larger of the file's uncertainty and read.maxprecision.val (ActorRead's
    // MaxTolerance3d for the healing), with a margin of a part in a thousand for the healing sitting at its cap (review 1
    // of decision 3380)
    private static double ReadLimit(CafReader reader)
    {
        double limit = reader.Reader().WS()?.Model() is StepModel stepModel ? stepModel.InternalParameters.ReadMaxPrecisionVal : 1.0;
        if (reader.Reader().WS()?.TransferReader()?.Actor() is global::Kerf.Engine.Exchange.Step.ActorRead actor)
        {
            limit = Math.Max(limit, actor.LargestMaxTolerance);
        }
        return limit;
    }

    /// <summary>
    /// Kerf (decision 3628): the model with the tolerances of its edges checked (<see cref="StatedTolerances"/>): each
    /// edge flagged SameParameter measured once, those found understated raised within <paramref name="limit"/>, and the
    /// warnings saying so (<see cref="ExchangeDiagnostics.ToleranceRaised"/>, <see cref="ExchangeDiagnostics.ToleranceUnderstated"/>).
    /// The model itself where nothing is raised. Kerf (decision 3630): with the warnings of edges left not SameParameter
    /// (<see cref="ExchangeDiagnostics.CurveOffEdge"/>) and of edges with no curve on a face (<see
    /// cref="ExchangeDiagnostics.CurveOnFaceMissing"/>), <paramref name="heal"/> saying whether the healing ran.
    /// </summary>
    private static (ModelNode Model, Diagnostic?[] Warnings) CheckTolerances(ModelNode model, double limit, bool heal)
    {
        var audit = new StatedTolerances(limit);
        var done = new Dictionary<ModelNode, ModelNode>(ReferenceEqualityComparer.Instance);
        ModelNode Checked(ModelNode node)
        {
            if (done.TryGetValue(node, out ModelNode? known))
            {
                return known;
            }
            Cancellation.ThrowIfRequested();
            ModelNode result = node;
            if (node.Shape is { } shape)
            {
                Shape now = audit.Checked(shape, PartName(node));
                if (!ReferenceEquals(now.TShape(), shape.TShape()))
                {
                    result = result with { Shape = now };
                }
            }
            if (!node.Children.IsEmpty)
            {
                ImmutableArray<ModelNode> children = [.. node.Children.Select(Checked)];
                bool changed = false;
                for (int i = 0; i < children.Length && !changed; i++)
                {
                    changed = !ReferenceEquals(children[i], node.Children[i]);
                }
                if (changed)
                {
                    result = result with { Children = children };
                }
            }
            done[node] = result;
            return result;
        }
        ModelNode checkedModel = Checked(model);
        return (checkedModel, [ToleranceWarning(audit.Raised, raised: true, limit), ToleranceWarning(audit.Understated, raised: false, limit),
                               CurveOffEdgeWarning(audit.OffEdge, audit.OffEdgeFaces, heal), CurveMissingWarning(audit.CurveMissing, audit.CurveMissingFaces, heal)]);
    }

    // The parts and the edges in each (their indices in the part's map of edges, from 1), the first eight of each
    private static string NamedEdges(List<StatedTolerances.Raise> edges)
    {
        var parts = edges.GroupBy(e => e.Part, StringComparer.Ordinal).ToList();
        return string.Join("; ", parts.Take(8).Select(p => FormattableString.Invariant(
                   $"{p.Key}: edge{(p.Count() == 1 ? "" : "s")} {string.Join(", ", p.Take(8).Select(e => e.Index))}{(p.Count() > 8 ? FormattableString.Invariant($" and {p.Count() - 8} more") : "")}")))
               + (parts.Count > 8 ? FormattableString.Invariant($"; and {parts.Count - 8} more parts") : "");
    }

    // Kerf (decision 3630): the warning for edges bounding faces left not SameParameter, with the furthest measured at
    // the same parameter; null where there are none
    internal static Diagnostic? CurveOffEdgeWarning(List<StatedTolerances.Raise> edges, int faces, bool heal)
    {
        if (edges.Count == 0)
        {
            return null;
        }
        int count = edges.Count;
        StatedTolerances.Raise worst = edges.MaxBy(e => double.IsNaN(e.Measured) ? double.PositiveInfinity : e.Measured);
        bool isMeasured = double.IsFinite(worst.Measured);
        string which = count == 1 ? "1 edge" : FormattableString.Invariant($"{count} edges");
        string on = faces == 1 ? "1 face" : FormattableString.Invariant($"{faces} faces");
        string furthest = isMeasured
            ? FormattableString.Invariant($"the furthest, edge {worst.Index} of {worst.Part}, stating {worst.Stated:G3} mm, has a curve on a face {worst.Measured:G4} mm from its 3D curve at the same parameter")
            : FormattableString.Invariant($"edge {worst.Index} of {worst.Part} couldn't be measured: {Unmeasured(worst)}");
        // Kerf (decision 3496): an edge that couldn't be measured wasn't left for straying, and isn't said to have been
        bool anyUnmeasured = edges.Exists(e => !double.IsFinite(e.Measured)), allUnmeasured = edges.TrueForAll(e => !double.IsFinite(e.Measured));
        string why = !heal ? "the read's healing is off (Heal), which fits them"
            : allUnmeasured ? "the healing left them so: it states no tolerance for a curve it can't measure"
            : "the healing left them so: it fits such curves where it can, and leaves one straying further than ten times its edge's size and 1 mm rather than state a tolerance that large"
              + (anyUnmeasured ? ", and one it can't measure rather than state a tolerance for it" : "");
        Diagnostic warning = Diagnostic.Warning(ExchangeDiagnostics.CurveOffEdge, FormattableString.Invariant(
                $"{which} of the STEP data, bounding {on}, are not SameParameter: their curves on faces aren't held to their 3D curves at the same parameter, so their tolerances say nothing of how far those lie ({NamedEdges(edges)}); {furthest}. {char.ToUpperInvariant(why[0])}{why[1..]}. A check of the shape finds them invalid; measures, Booleans and fillets near them may be wrong."))
            .WithValue("count", count).WithValue("faces", faces);
        return isMeasured ? warning.WithValue("largest", worst.Measured) : warning;
    }

    // Why an edge couldn't be measured (decision 3496): the bound of the measure's work, or a point of its curves
    private static string Unmeasured(StatedTolerances.Raise edge)
        => edge.PastBound ? "a curve of it on a face crosses more knot lines of the surface, or has more kinks, than are measured"
                          : "a point of its curves couldn't be evaluated";

    // Kerf (decision 3630): the warning for edges with no curve on a face they bound that isn't a plane; null where there
    // are none
    private static Diagnostic? CurveMissingWarning(List<StatedTolerances.Raise> edges, int faces, bool heal)
    {
        if (edges.Count == 0)
        {
            return null;
        }
        int count = edges.Count;
        string which = count == 1 ? "1 edge" : FormattableString.Invariant($"{count} edges");
        string on = faces == 1 ? "1 face" : FormattableString.Invariant($"{faces} faces");
        string why = heal ? "The healing couldn't make them." : "The read's healing is off (Heal), which makes them.";
        return Diagnostic.Warning(ExchangeDiagnostics.CurveOnFaceMissing, FormattableString.Invariant(
                $"{which} of the STEP data have no curve on {on} they bound, which aren't planes ({NamedEdges(edges)}). {why} Such faces can't be trimmed, meshed or checked by their edges: a check of the shape finds them invalid."))
            .WithValue("count", count).WithValue("faces", faces);
    }

    // A part as the warnings name it (Kerf's and OCCT's writers name a product they weren't given a name for 'Kerf STEP
    // translator n' or 'Open CASCADE STEP translator n': no name of the maker's, so said as unnamed)
    private static string PartName(ModelNode node)
        => string.IsNullOrEmpty(node.Name) || node.Name.Contains("STEP translator", StringComparison.Ordinal) ? "an unnamed part" : $"'{node.Name}'";

    // The warning for the edges raised, or for those understated and left, naming the parts and the edges in each (their
    // indices in the part's map of edges, from 1), the first eight of each; null where there are none
    internal static Diagnostic? ToleranceWarning(List<StatedTolerances.Raise> edges, bool raised, double limit)
    {
        if (edges.Count == 0)
        {
            return null;
        }
        int count = edges.Count;
        StatedTolerances.Raise worst = edges.MaxBy(e => e.Ratio);
        double largest = edges.Max(e => e.Measured);
        string named = NamedEdges(edges);
        string which = count == 1 ? "1 edge" : FormattableString.Invariant($"{count} edges");
        string furthest = double.IsFinite(worst.Measured)
            ? FormattableString.Invariant($"the furthest, edge {worst.Index} of {worst.Part}, states {worst.Stated:G3} mm and lies {worst.Measured:G4} mm off, {worst.Ratio:G3} times")
            : FormattableString.Invariant($"edge {worst.Index} of {worst.Part}, stating {worst.Stated:G3} mm, couldn't be measured: {Unmeasured(worst)}");
        if (raised)
        {
            return Diagnostic.Warning(ExchangeDiagnostics.ToleranceRaised, FormattableString.Invariant(
                    $"{which} of the STEP data stated tolerances below the distance between their 3D curves and their faces at the same parameter, as measured on every knot span ({named}); {furthest}. The read raised each to 5% over its measure, up to {1.05 * largest:G4} mm: the file had claimed them closer than they are."))
                .WithValue("count", count).WithValue("ratio", worst.Ratio).WithValue("largest", 1.05 * largest);
        }
        Diagnostic warning = Diagnostic.Warning(ExchangeDiagnostics.ToleranceUnderstated, FormattableString.Invariant(
                $"{which} of the STEP data state tolerances below the distance between their 3D curves and their faces at the same parameter, as measured on every knot span, and weren't raised: past the read's largest tolerance, {limit:G6} mm, or not measurable ({named}); {furthest}. They are left as read: measures, Booleans and fillets near them may be wrong by as much."))
            .WithValue("count", count).WithValue(DiagnosticValue.Limit, limit);
        return double.IsFinite(worst.Ratio) ? warning.WithValue("ratio", worst.Ratio).WithValue("largest", largest) : warning;
    }

    /// <summary>
    /// Kerf (decision 3644): the warning for solids of the data the read left as shells that aren't closed, or as
    /// solids whose shell isn't closed (<see cref="ExchangeDiagnostics.SolidNotClosed"/>): how many, and the STEP
    /// identifiers of the entities they were read from, the first eight. Null where there are none.
    /// </summary>
    private static Diagnostic? OpenSolids(CafReader reader)
    {
        if (reader.Reader().WS() is not { } session || session.TransferReader()?.TransientProcess() is not { } process
            || process.OpenSolids.Count == 0)
        {
            return null;
        }

        var ids = new SortedSet<int>();
        if (session.Model() is StepModel model)
        {
            foreach ((_, var entity) in process.OpenSolids)
            {
                if (entity is not null && model.IdentLabel(entity) is > 0 and var id)
                {
                    ids.Add(id);
                }
            }
        }

        int count = process.OpenSolids.Count;
        string which = ids.Count == 0
            ? ""
            : FormattableString.Invariant($" (from {string.Join(", ", ids.Take(8).Select(id => FormattableString.Invariant($"#{id}")))}")
              + (ids.Count > 8 ? FormattableString.Invariant($" and {ids.Count - 8} more") : "") + ")";
        return Diagnostic.Warning(ExchangeDiagnostics.SolidNotClosed, count == 1
                ? $"1 solid of the STEP data{which} couldn't be read closed: an edge of its shell bounds one face only, or a shell of it (a void's) was left out of it. The model holds it as an open shell, or a solid whose shell is open or missing (a loose shell beside it), which has no volume, or a wrong one."
                : FormattableString.Invariant($"{count} solids of the STEP data{which} couldn't be read closed: an edge of each one's shell bounds one face only, or a shell of it (a void's) was left out of it. The model holds them as open shells, or solids whose shells are open or missing (loose shells beside them), which have no volume, or a wrong one."))
            .WithValue("count", count);
    }

    private static Diagnostic? InvalidFaces(CafReader reader)
    {
        if (reader.Reader().WS() is not { } session || session.TransferReader()?.TransientProcess() is not { } process
            || process.InvalidFaces.Count == 0)
        {
            return null;
        }

        var ids = new SortedSet<int>();
        if (session.Model() is StepModel model)
        {
            foreach ((_, var entity) in process.InvalidFaces)
            {
                if (entity is not null && model.IdentLabel(entity) is > 0 and var id)
                {
                    ids.Add(id);
                }
            }
        }

        int count = process.InvalidFaces.Count;
        string faces = count == 1 ? "1 face" : FormattableString.Invariant($"{count} faces");
        string which = ids.Count == 0
            ? ""
            : FormattableString.Invariant($" (from {string.Join(", ", ids.Take(8).Select(id => FormattableString.Invariant($"#{id}")))}")
              + (ids.Count > 8 ? FormattableString.Invariant($" and {ids.Count - 8} more") : "") + ")";
        string them = count == 1 ? "it" : "them";
        return Diagnostic.Warning(ExchangeDiagnostics.InvalidFace,
            $"{faces} of the STEP data {(count == 1 ? "is" : "are")} invalid as read{which}: the healing reported on {them}, a vertex lies off its edge's curve or {(count == 1 ? "it is" : "they are")} bounded by two edges or fewer, and the check of such faces found {them} wrong. The model holds {them} as read.");
    }

    private static Result<ModelNode> ReadCore(string name, Stream stream, StepReadOptions options, string? folder, IProgress<double>? progress,
                                              CancellationToken cancellationToken)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        ReadLimits limits = options.Limits;
        var report = new ParserLimitReport();
        var stepLimits = new ParserReadLimits { MaxFileSize = limits.MaxBytes, MaxRecords = limits.MaxEntities, MaxDepth = limits.MaxDepth, Report = report };
        var reader = new CafReader();
        reader.SetColorMode(true);
        reader.SetNameMode(true);
        reader.SetLayerMode(true);
        // No external file is read from a stream unless given a resolver (decision 1285): these are read from the
        // file's folder, and refused outside it
        if (folder is not null)
        {
            reader.SetExternFileResolver(CafReader.FolderResolver(folder));
        }

        var indicator = new ProgressIndicator(cancellationToken, progress);
        // What the read may expand one place at a time where the data shares a shape (decision 2887)
        using OperationContext.Scope budget = ReadBudget.Enter(limits.MaxExpandedShapes);
        // The engine's own guards on a shape refuse the read, not an entity (decision 2892)
        using OperationContext.Scope inRead = ReadLimitExceededException.EnterRead();
        // The entities the translation refuses, each with why, for the warning to name (decisions 2956 and 2957)
        using OperationContext.Scope refusing = EntityRefusals.Enter();
        EntityRefusals refused = EntityRefusals.Current!;
        // Each edge's distance from its curves on faces worked out once for the healing and the check of the tolerances
        // after it (decision 88501); the table goes with the read
        using var kept = global::Kerf.Engine.Healing.Analysis.KeptDeviations.Keep();
        try
        {
            var status = reader.ReadStream(name, stream, indicator.Start(), stepLimits);
            Cancellation.ThrowIfRequested(cancellationToken);
            // Kerf: the parser's limits refuse the data as such, not as a failure to read it (decision 1965)
            if (status != ReturnStatus.RetDone && report.Exceeded is { } limit)
            {
                return Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, $"The STEP data is larger than the limits: its {limit} is above the limit."));
            }
            if (ExchangeStatusDiagnostics.ToDiagnostic(status) is { } error)
            {
                return Result<ModelNode>.Failure(error);
            }

            if (folder is null)
            {
                // OCCT reads a file's external references from the disk while transferring: never for data from a stream
                var references = new ExternRefs(reader.Reader().WS()!);
                if (references.LoadExternRefs() && references.ExternRefCount > 0)
                {
                    return Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.ExternalReferencesNotRead,
                        $"The STEP data refers to {references.ExternRefCount} other STEP file(s), which aren't read from a stream."));
                }
            }

            if (!options.Heal)
            {
                // No shape processing after translation: OCCT's flags set, and empty
                reader.Reader().SetShapeProcessFlags(new global::Kerf.Engine.Healing.Process.ShapeProcess.OperationsFlags());
            }

            var document = new ExchangeDocument();
            // An approximation the translation or its healing keeps past its tolerance is said (decision 2797)
            using InexactFits.Scope fits = InexactFits.Watch();
            reader.Transfer(document, new ProgressIndicator(cancellationToken).Start());
            Cancellation.ThrowIfRequested(cancellationToken);
            Tree tree = document.ToTree();
            // The model's nodes counted before any is built, each shared one at every place it is placed: the same walk over
            // the same tree as the build's, memoised (Swarf's request 70, decision 2888)
            (long nodes, int nesting) = ExchangeTree.Measure(tree);
            if (nesting > ModelNode.MaxNesting)
            {
                throw new InvalidDataException($"Its assemblies are nested more than {ModelNode.MaxNesting} deep.");
            }
            if (nodes > limits.MaxNodes)
            {
                return Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, FormattableString.Invariant(
                        $"The STEP data's model has {nodes} nodes once each shared assembly or part is counted at every place it is placed, more than the limit of {limits.MaxNodes} (ReadLimits.MaxNodes). Data that places so many may be made to fill memory; a real assembly this large can be read with a higher limit."))
                    .WithValue("count", nodes).WithValue(DiagnosticValue.Limit, limits.MaxNodes));
            }

            ModelNode? read = ExchangeTree.FromTree(tree, options.ReadProductNames, meshes: false, share: true);
            // A read that gives no shape fails, saying why, with the warnings of what was left out: an empty success looks to
            // a caller like a valid model of nothing (the owner's ruling of 7 December 2026, decision 3001)
            bool empty = read is null || !HoldsShape(read);
            // Kerf (decision 3628): the tolerances the file and the healing state checked against the curves' measured
            // distance, the understated raised within the read's largest
            Diagnostic?[] tolerances = [];
            if (!empty && !StatedTolerances.IsOff)
            {
                (read, tolerances) = CheckTolerances(read!, ReadLimit(reader), options.Heal);
            }
            // The length units the file declares, which every length read was converted from: every representation's that
            // holds geometry, as a part in another unit, or in none, may sit under a root in millimetres (decision 2707)
            List<(string Part, string? Unit, double Millimetres)> declared = reader.Reader().GeometryLengthUnits();
            ImmutableArray<string> units = [.. declared.Select(d => d.Unit).OfType<string>().Distinct(StringComparer.Ordinal)];
            ImmutableArray<Diagnostic> warnings =
                [.. new[] { SkippedEntities(reader, empty, refused), ExternUnread(reader), ExternFormatsNamed(reader), InvalidFaces(reader), OpenSolids(reader), BoundlessFaces(reader), ShortPieces(reader), UnitMissingWarning(declared), empty ? null : TolerancesGrown(reader, read!) }.Concat(tolerances).Concat(UnitUnnamedWarnings(declared)).Append(UnitsMixedWarning(units))
                    .Append(global::Kerf.Engine.Foundation.EngineOperation.Inexact(fits.Recorded)).OfType<Diagnostic>()];
            if (empty)
            {
                return Result<ModelNode>.Failure(NothingRead(reader), warnings);
            }
            ModelNode model = read! with { FileUnits = units };
            return warnings.Length == 0 ? model : Result<ModelNode>.Success(model, warnings);
        }
        catch (ReadLimitExceededException e)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, e.Message)
                .WithValue("count", e.Count).WithValue(DiagnosticValue.Limit, e.Limit));
        }
        catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<ModelNode>.Failure(ExchangeTree.BadData(e, "STEP"));
        }
        catch (Exception e) when (Kerf.Engine.Foundation.FailureDiagnostics.IsBug(e))
        {
            // A fault of the reader's own, met on data that is likely damaged: said with the fault's code, never thrown
            // (Swarf's request 70, decision 2889)
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<ModelNode>.Failure(ExchangeTree.ReaderFault(e, "STEP"));
        }
    }
}
