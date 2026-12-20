using System.Text;
using Kerf.Exchange;

namespace Kerf.Modeling;

/// <summary>
/// The tolerances the mesh exports mesh to (decision 2705): <c>Tolerance</c>, the most a facet may stand off the true
/// surface, a distance in the model's units (millimetres) whatever the model's size; and <c>AngleRadians</c>, the most two
/// neighbouring facets may turn, in radians, which keeps a small hole round. Before 0.10 the distance was relative to each
/// edge's size, as build123d's; it is a distance now, and its only meaning.
/// </summary>
internal static class ExportTolerances
{
    /// <summary>A hundredth of a millimetre: finer than any printer shows; the floor of <see cref="Deflection"/>.</summary>
    public const double Tolerance = 0.01;

    /// <summary>
    /// The distance a facet may stand off the true surface where none is given (decision 97808): the export rule's
    /// (<see cref="ModelingTolerances.ExportDeflection"/>), the larger of 0.01 mm and 1e-5 of the shape's box diagonal, so a
    /// model over 1 m across is meshed relative to its size and a 10 m model to 0.1 mm, not to a huge mesh at 0.01.
    /// </summary>
    public static double Deflection(IShape shape)
    {
        var (size, _) = ToleranceSizes.Of(shape.AsShape());
        return ModelingTolerances.Current.ExportDeflection.Apply(size).Value;
    }

    /// <summary>0.1 radians, about 5.7°, as build123d's.</summary>
    public const double AngleRadians = 0.1;

    /// <summary>The writers' mark: Kerf.Modeling, as STEP's originating system.</summary>
    public const string Producer = "Kerf.Modeling";

    /// <summary>The modeling layer's STEP options where none are given: millimeters, with pcurves, average precision.</summary>
    public static readonly StepWriteOptions Step = new();

    /// <summary>The modeling layer's STL options where none are given: binary, to 0.01 mm and 0.1 radians, marked "Kerf.Modeling".</summary>
    public static readonly StlWriteOptions Stl = new() { AngularDeflection = Angle.FromRadians(AngleRadians), Producer = Producer };

    /// <summary>The modeling layer's glTF options where none are given: JSON, from millimeters, to 0.01 mm and 0.1 radians,
    /// marked "Kerf.Modeling".</summary>
    public static readonly GltfWriteOptions Gltf = new() { Binary = false, AngularDeflection = Angle.FromRadians(AngleRadians), Producer = Producer };

    /// <summary>The modeling layer's 3MF options where none are given: millimeters, to 0.01 mm and 0.1 radians, marked "Kerf.Modeling".</summary>
    public static readonly ThreeMfWriteOptions ThreeMf = new() { AngularDeflection = Angle.FromRadians(AngleRadians), Producer = Producer };

    /// <summary>
    /// The modeling layer's shapes are in millimeters: a write option's <c>Unit</c> is the shapes' unit, so it must be
    /// millimeters here; the file's unit is <c>FileUnit</c>.
    /// </summary>
    /// <exception cref="ArgumentException">The unit isn't millimeters.</exception>
    public static void Millimetres(LengthUnit unit, string name)
    {
        if (unit != LengthUnit.Millimeter)
        {
            throw new LayerArgumentException($"Kerf.Modeling's shapes are in millimeters, so {name}.Unit must be Millimeter; to write the file in {unit}, set FileUnit (before 0.11, Unit was the file's unit).", name);
        }
    }

    /// <summary>
    /// The options as the modeling layer writes with them: a field left unset (null) is the modeling layer's, as before
    /// 0.11 (the owner's ruling, 8 December 2026): <see cref="Tolerance"/>, <see cref="AngleRadians"/>, <see cref="Producer"/>,
    /// and for glTF JSON rather than binary.
    /// </summary>
    public static StlWriteOptions Filled(StlWriteOptions options, IShape shape) => options with
    {
        LinearDeflection = options.LinearDeflection ?? Deflection(shape),
        AngularDeflection = options.AngularDeflection ?? Angle.FromRadians(AngleRadians),
        Producer = options.Producer ?? Producer,
    };

    /// <inheritdoc cref="Filled(StlWriteOptions, IShape)"/>
    public static GltfWriteOptions Filled(GltfWriteOptions options, IShape shape) => options with
    {
        Binary = options.Binary ?? false,
        LinearDeflection = options.LinearDeflection ?? Deflection(shape),
        AngularDeflection = options.AngularDeflection ?? Angle.FromRadians(AngleRadians),
        Producer = options.Producer ?? Producer,
    };

    /// <inheritdoc cref="Filled(StlWriteOptions, IShape)"/>
    public static ThreeMfWriteOptions Filled(ThreeMfWriteOptions options, IShape shape) => options with
    {
        LinearDeflection = options.LinearDeflection ?? Deflection(shape),
        AngularDeflection = options.AngularDeflection ?? Angle.FromRadians(AngleRadians),
        Producer = options.Producer ?? Producer,
    };

    public static double Checked(double value, string name) =>
        value > 0 && double.IsFinite(value) ? value : throw new LayerArgumentOutOfRangeException(name, value, "The tolerance must be a finite number more than zero.");

    /// <summary>A writer's mark as every format can hold it: printable ASCII, at most 80 characters, as an STL header.</summary>
    public static string? CheckedProducer(string? value, string name, bool stl = false) =>
        value is not null && (value.Length > 80 || value.Any(c => c is < ' ' or > '~'))
            ? throw new LayerArgumentException("The producer's name must be printable ASCII of at most 80 characters, as an STL header holds it.", name)
            : stl && value is not null && value.TrimStart().StartsWith("solid", StringComparison.OrdinalIgnoreCase)
                ? throw new LayerArgumentException("An STL's mark can't begin \"solid\": a binary file would look like text.", name)
                : value;
}

/// <summary>
/// build123d's 3D exporters (<c>exporters3d.py</c>): BREP, STEP, STL and glTF, and 3MF (build123d's <c>Mesher</c>).
/// Each writes a stream, with cancellation; the file forms write a file. None changes the shape it's given: the mesh
/// formats mesh private copies, as <c>Tessellate</c> does.
/// </summary>
/// <remarks>
/// <para>
/// Each returns a <see cref="Result"/>, as the importers do: an empty shape is
/// <c>modeling.nothing-exported</c>, a mesh that can't be made is the mesher's diagnostic, a writer's failure the exchange's
/// (<c>exchange.write-failed</c>, <c>exchange.failed</c>), and a file or stream that can't be written
/// <c>exchange.write-failed</c>. Misuse throws: a null argument, a unit that isn't a length
/// (<see cref="ArgumentException"/>), a folder that doesn't exist (<see cref="DirectoryNotFoundException"/>, as a
/// missing file is for the importers). Cancellation throws <see cref="OperationCanceledException"/>.
/// </para>
/// <para>
/// STEP is written as build123d writes it: through an assembly document (Kerf's STEPCAFControl over its XdeDoc
/// tree), a product per part and assembly, named by its label and coloured by its colour. The FILE_NAME header carries
/// the shape's label, the time stamp given and "Kerf.Modeling" as the originating system, where build123d names itself.
/// </para>
/// <para>
/// STL, glTF and 3MF are written by Kerf's writers. glTF and 3MF keep the assembly tree, its labels and colours.
/// </para>
/// </remarks>
public static class Exporters3D
{
    /// <summary>Writes a shape as BREP (OCCT's text format, with any triangulations).</summary>
    public static Result ExportBrep(IShape shape, Stream stream)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        return Export(shape, () =>
        {
            stream.Write(Extras.WriteBRep(shape.AsShape(), withTriangles: true));
            return Result.Success();
        });
    }

    /// <summary>Writes a shape to a BREP file.</summary>
    public static Result ExportBrep(IShape shape, string path) => ToFile(path, s => ExportBrep(shape, s));

    /// <summary>
    /// Writes a shape or assembly as STEP (AP214, as OCCT writes by default). As build123d's <c>export_step</c>: an
    /// assembly (a compound with <see cref="Assembly.Children"/>) is written as one, each child a component at
    /// its placement, children of one shape, label and color written once; labels name the products and colors color
    /// them.
    /// </summary>
    public static Result ExportStep(IShape shape, Stream stream, StepWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        options ??= ExportTolerances.Step;
        // The model is in millimeters, converted to the file's unit (decision 2707)
        ExportTolerances.Millimetres(options.Unit, nameof(options));
        var writeOptions = options;
        return Export(shape, () =>
        {
            using var text = new MemoryStream();
            var written = Step.Write(StepTree(shape), text, writeOptions, cancellationToken: cancellationToken);
            if (written.IsFailure)
                return written;
            StepHeader.Write(stream, text.GetBuffer().AsSpan(0, (int)text.Length), shape is ModelShape { Label.Length: > 0 } labelled ? labelled.Label : null, options.Timestamp, "Kerf.Modeling");
            return written;
        });
    }

    /// <summary>Writes a shape to a STEP file.</summary>
    public static Result ExportStep(IShape shape, string path, StepWriteOptions? options = null, CancellationToken cancellationToken = default)
        => ToFile(path, s => ExportStep(shape, s, options, cancellationToken));

    /// <summary>
    /// Writes a shape's or assembly's mesh as STL, binary or ASCII: every part meshed as drawn and placed last, its points
    /// shared by topology, so a closed solid's file is closed (decision 2704). A mesh already made is written with
    /// <see cref="Stl.Write(global::Kerf.Meshing.TriangleMesh, Stream, StlWriteOptions?, CancellationToken)"/>.
    /// </summary>
    public static Result ExportStl(IShape shape, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        options = ExportTolerances.Filled(options ?? ExportTolerances.Stl, shape);
        var writeOptions = new StlWriteOptions { Ascii = options.Ascii, LinearDeflection = options.LinearDeflection, AngularDeflection = options.AngularDeflection, Producer = options.Producer };
        return Export(shape, () => Stl.Write(MeshTree(shape), stream, writeOptions, cancellationToken));
    }

    /// <summary>Writes a shape's mesh to an STL file, whose folder must exist.</summary>
    public static Result ExportStl(IShape shape, string path, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
        => ToFile(path, s => ExportStl(shape, s, options, cancellationToken));

    /// <summary>
    /// Writes a shape or assembly as glTF 2.0: binary (<c>.glb</c>), or JSON (<c>.gltf</c>) with its buffer embedded
    /// as a <c>data:</c> URI, since one stream can't carry the <c>.bin</c> file beside it. Z-up turned Y-up, and the
    /// unit into metres, as glTF wants; a material per colour; a node per assembly child, named by its label.
    /// </summary>
    public static Result ExportGltf(IShape shape, Stream stream, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var writeOptions = GltfOptions(options ?? ExportTolerances.Gltf, shape);
        return Export(shape, () => Gltf.Write(MeshTree(shape), stream, writeOptions, cancellationToken));
    }

    /// <summary>
    /// Writes a shape or assembly to a glTF 2.0 file: binary, or JSON with its buffer in a <c>.bin</c> file of the
    /// same name beside it, as build123d's.
    /// </summary>
    public static Result ExportGltf(IShape shape, string path, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        options = ExportTolerances.Filled(options ?? ExportTolerances.Gltf, shape);
        if (options.Binary == true)
            return ToFile(path, s => ExportGltf(shape, s, options, cancellationToken));
        var writeOptions = GltfOptions(options, shape);
        var binPath = Path.ChangeExtension(path, ".bin");
        using var bin = new MemoryStream();
        var done = ToFile(path, s => Export(shape, () => Gltf.Write(MeshTree(shape), s, bin, Path.GetFileName(binPath), writeOptions, cancellationToken)));
        if (done.IsFailure || bin.Length == 0)
            return done;
        try
        {
            File.WriteAllBytes(binPath, bin.ToArray());
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, $"{binPath} couldn't be written: {e.Message}"));
        }
        return done;
    }

    /// <summary>
    /// Writes a shape or assembly as 3MF (3MF Core: a mesh object per part, a components object per assembly, a base
    /// material per colour). build123d writes 3MF through its <c>Mesher</c> (lib3mf); this is its <c>add_shape</c> and
    /// <c>write</c> in one, with <c>add_shape</c>'s deflections.
    /// </summary>
    public static Result ExportThreeMf(IShape shape, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        options ??= ExportTolerances.ThreeMf;
        // The model is in millimeters, converted to the file's unit (decision 2707)
        ExportTolerances.Millimetres(options.Unit, nameof(options));
        var writeOptions = ExportTolerances.Filled(options, shape);
        return Export(shape, () => ThreeMf.Write(MeshTree(shape), stream, writeOptions, cancellationToken));
    }

    /// <summary>Writes a shape or assembly to a 3MF file.</summary>
    public static Result ExportThreeMf(IShape shape, string path, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
        => ToFile(path, s => ExportThreeMf(shape, s, options, cancellationToken));

    /// <summary>
    /// <see cref="ExportBrep(IShape, Stream)"/> with the data written asynchronously: the BREP is made in memory,
    /// synchronously, then written to the stream without blocking a thread, and the stream flushed. The same bytes;
    /// nothing is written on a failure.
    /// </summary>
    public static Task<Result> ExportBrepAsync(IShape shape, Stream stream, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        return AsyncIo.ToStreamAsync(stream, s => ExportBrep(shape, s), cancellationToken);
    }

    /// <summary>Writes a shape to a BREP file asynchronously (see the stream form). A missing folder throws at once.</summary>
    public static Task<Result> ExportBrepAsync(IShape shape, string path, CancellationToken cancellationToken = default)
        => AsyncIo.ToFileAsync(path, s => ExportBrep(shape, s), cancellationToken);

    /// <summary>
    /// <see cref="ExportStep(IShape, Stream, StepWriteOptions?, CancellationToken)"/> with the data written
    /// asynchronously: the STEP is made in memory, synchronously, then written to the stream without blocking a thread,
    /// and the stream flushed. The same bytes (the header's time stamp is
    /// <see cref="StepWriteOptions.Timestamp"/>, fixed by default); nothing is written on a failure.
    /// </summary>
    public static Task<Result> ExportStepAsync(IShape shape, Stream stream, StepWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        ExportTolerances.Millimetres((options ?? ExportTolerances.Step).Unit, nameof(options));
        return AsyncIo.ToStreamAsync(stream, s => ExportStep(shape, s, options, cancellationToken), cancellationToken);
    }

    /// <summary>Writes a shape to a STEP file asynchronously (see the stream form). A missing folder throws at once.</summary>
    public static Task<Result> ExportStepAsync(IShape shape, string path, StepWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        ExportTolerances.Millimetres((options ?? ExportTolerances.Step).Unit, nameof(options));
        return AsyncIo.ToFileAsync(path, s => ExportStep(shape, s, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="ExportStl(IShape, Stream, StlWriteOptions?, CancellationToken)"/> with the data written
    /// asynchronously: the shape is meshed and the STL made in memory, synchronously, then written to the stream without
    /// blocking a thread, and the stream flushed. The same bytes; nothing is written on a failure.
    /// </summary>
    public static Task<Result> ExportStlAsync(IShape shape, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        return AsyncIo.ToStreamAsync(stream, s => ExportStl(shape, s, options, cancellationToken), cancellationToken);
    }

    /// <summary>Writes a shape's mesh to an STL file asynchronously (see the stream form). A missing folder throws at once.</summary>
    public static Task<Result> ExportStlAsync(IShape shape, string path, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
        => AsyncIo.ToFileAsync(path, s => ExportStl(shape, s, options, cancellationToken), cancellationToken);

    /// <summary>
    /// <see cref="ExportGltf(IShape, Stream, GltfWriteOptions?, CancellationToken)"/> with the data written
    /// asynchronously: the shape is meshed and the glTF made in memory, synchronously, then written to the stream
    /// without blocking a thread, and the stream flushed. The same bytes; nothing is written on a failure.
    /// </summary>
    public static Task<Result> ExportGltfAsync(IShape shape, Stream stream, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        ExportTolerances.Millimetres((options ?? ExportTolerances.Gltf).Unit, nameof(options));
        return AsyncIo.ToStreamAsync(stream, s => ExportGltf(shape, s, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// Writes a shape or assembly to a glTF 2.0 file asynchronously (see the stream form): binary, or JSON with its
    /// buffer in a <c>.bin</c> file of the same name beside it, written after it. A missing folder throws at once.
    /// </summary>
    public static Task<Result> ExportGltfAsync(IShape shape, string path, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        options = ExportTolerances.Filled(options ?? ExportTolerances.Gltf, shape);
        var writeOptions = GltfOptions(options, shape);
        if (options.Binary == true)
            return AsyncIo.ToFileAsync(path, s => ExportGltf(shape, s, options, cancellationToken), cancellationToken);
        AsyncIo.CheckFolder(path);
        var binPath = Path.ChangeExtension(path, ".bin");
        return WriteFiles();

        async Task<Result> WriteFiles()
        {
            var token = AsyncIo.Effective(cancellationToken);
            Cancellation.ThrowIfRequested(token);
            using var json = new MemoryStream();
            using var bin = new MemoryStream();
            var done = Export(shape, () => Gltf.Write(MeshTree(shape), json, bin, Path.GetFileName(binPath), writeOptions, cancellationToken));
            if (done.IsFailure)
                return done;
            if (await AsyncIo.WriteFileAsync(path, json, token).ConfigureAwait(false) is { } jsonFailed)
                return jsonFailed;
            if (bin.Length == 0)
                return done;
            return await AsyncIo.WriteFileAsync(binPath, bin, token).ConfigureAwait(false) ?? done;
        }
    }

    /// <summary>
    /// <see cref="ExportThreeMf(IShape, Stream, ThreeMfWriteOptions?, CancellationToken)"/> with the data written
    /// asynchronously: the shape is meshed and the 3MF made in memory, synchronously, then written to the stream without
    /// blocking a thread, and the stream flushed. The same bytes; nothing is written on a failure.
    /// </summary>
    public static Task<Result> ExportThreeMfAsync(IShape shape, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        ExportTolerances.Millimetres((options ?? ExportTolerances.ThreeMf).Unit, nameof(options));
        return AsyncIo.ToStreamAsync(stream, s => ExportThreeMf(shape, s, options, cancellationToken), cancellationToken);
    }

    /// <summary>Writes a shape or assembly to a 3MF file asynchronously (see the stream form). A missing folder throws at once.</summary>
    public static Task<Result> ExportThreeMfAsync(IShape shape, string path, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        ExportTolerances.Millimetres((options ?? ExportTolerances.ThreeMf).Unit, nameof(options));
        return AsyncIo.ToFileAsync(path, s => ExportThreeMf(shape, s, options, cancellationToken), cancellationToken);
    }

    // An export's failures as its result: nothing to write, a failure carried up from the kernel, or a stream or
    // file that can't be written
    private static Result Export(IShape shape, Func<Result> write)
    {
        if (shape.IsEmpty)
            return Result.Failure(Diagnostic.Error(ModelingDiagnostics.NothingExported, $"There is nothing to export: the {shape.GetType().Name} is empty"));
        Result<Result> done;
        try
        {
            done = Failures.Try(write);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, $"The data couldn't be written: {e.Message}"));
        }
        return done.TryGetValue(out var result) ? result : Result.Failure(done.Diagnostics);
    }

    // The data is made in memory and written only if it's whole, so a failure leaves no partial file. The folder must
    // exist, as build123d's export_stl requires.
    internal static Result ToFile(string filePath, Func<Stream, Result> write)
    {
        LayerArgumentNullException.ThrowIfNull(filePath);
        var folder = Path.GetDirectoryName(Path.GetFullPath(filePath));
        if (folder is not null && !Directory.Exists(folder))
            throw new DirectoryNotFoundException($"No such folder: {folder}");
        using var buffer = new MemoryStream();
        var written = write(buffer);
        if (written.IsFailure)
            return written;
        try
        {
            using var file = new FileStream(filePath, FileMode.Create, FileAccess.Write, FileShare.None);
            buffer.Position = 0;
            buffer.CopyTo(file);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, $"{filePath} couldn't be written: {e.Message}"));
        }
        return written;
    }

    // The tree the mesh writers take (they mesh each part to the options' tolerance, a distance: decision 2705): the
    // tree STEP is written from
    private static ModelNode MeshTree(IShape shape) => StepTree(shape);

    // The tree STEP is written from, as build123d's _create_xde: an assembly per compound with children, the other
    // shapes as parts, labels and colours as they are (the writers resolve a part's inherited colour)
    private static ModelNode StepTree(IShape shape)
    {
        var model = shape as ModelShape;
        string? name = model is { Label.Length: > 0 } ? model.Label : null;
        var color = model?.Color;
        if (model is Assembly { Children.Count: > 0 } assembly)
        {
            var children = assembly.Children.Where(c => !c.IsEmpty).Select(c => StepTree(c)).ToList();
            return ModelNode.Assembly(children, name, assembly.Shape.Placement, color);
        }
        return ModelNode.Part(shape.AsShape(), name, color);
    }

    // The model is in millimeters, as STEP's and 3MF's (glTF converts to meters itself)
    private static GltfWriteOptions GltfOptions(GltfWriteOptions options, IShape shape)
    {
        ExportTolerances.Millimetres(options.Unit, nameof(options));
        return ExportTolerances.Filled(options, shape);
    }

}

/// <summary>
/// The header of a STEP file: OCCT writes FILE_NAME from the time of writing and its own names; build123d sets the
/// model's name, the time stamp and the originating system. The record is rewritten in the text.
/// </summary>
internal static class StepHeader
{
    /// <summary>
    /// The STEP text with FILE_NAME's name, time stamp and originating system replaced by those given (null keeps
    /// OCCT's). The other arguments, and the layout, stay as OCCT wrote them.
    /// </summary>
    internal static byte[] WithFileName(byte[] step, string? name, string? timestamp, string? originatingSystem)
    {
        using var output = new MemoryStream(step.Length + 256);
        Write(output, step, name, timestamp, originatingSystem);
        return output.ToArray();
    }

    /// <summary>
    /// Writes the STEP text to the stream with FILE_NAME's name, time stamp and originating system replaced, as
    /// <see cref="WithFileName"/>. Only the record is rewritten: the text before and after it is written as it is, so a
    /// large file isn't copied (unit 14A: as a string and back it was three to five copies of each file).
    /// </summary>
    internal static void Write(Stream output, ReadOnlySpan<byte> step, string? name, string? timestamp, string? originatingSystem)
    {
        // Part 21 text is 8-bit, a byte to a character (Latin-1)
        int start = step.IndexOf("FILE_NAME("u8);
        int data = step.IndexOf("DATA;"u8);
        List<(int From, int To)> spans = start < 0 || (data >= 0 && start > data) ? [] : Arguments(step, start + "FILE_NAME(".Length);
        if (spans.Count != 7)
        {
            output.Write(step);
            return;
        }
        int written = 0;
        foreach (var (index, value) in new (int Index, string? Value)[] { (0, name), (1, timestamp), (5, originatingSystem) })
        {
            if (value is null)
                continue;
            var (from, to) = spans[index];
            output.Write(step[written..from]);
            output.Write(Encoding.Latin1.GetBytes(Encode(value)));
            written = to;
        }
        output.Write(step[written..]);
    }

    // The spans of the record's top-level arguments, trimmed of the white space around them
    private static List<(int From, int To)> Arguments(ReadOnlySpan<byte> text, int i)
    {
        var spans = new List<(int, int)>();
        int depth = 0, argument = i;
        bool quoted = false;
        for (; i < text.Length; i++)
        {
            char c = (char)text[i];
            if (quoted)
            {
                if (c == '\'')
                {
                    if (i + 1 < text.Length && text[i + 1] == '\'')
                        i++;
                    else
                        quoted = false;
                }
                continue;
            }
            if (c == '\'')
                quoted = true;
            else if (c == '(')
                depth++;
            else if (c == ')' && depth > 0)
                depth--;
            else if (c is ',' or ')' && depth == 0)
            {
                spans.Add(Trimmed(text, argument, i));
                if (c == ')')
                    return spans;
                argument = i + 1;
            }
        }
        return [];
    }

    private static (int, int) Trimmed(ReadOnlySpan<byte> text, int from, int to)
    {
        while (from < to && char.IsWhiteSpace((char)text[from]))
            from++;
        while (to > from && char.IsWhiteSpace((char)text[to - 1]))
            to--;
        return (from, to);
    }

    /// <summary>A Part 21 string: quotes and backslashes doubled, other than printable ASCII as <c>\X2\</c> or <c>\X4\</c>.</summary>
    internal static string Encode(string value)
    {
        var s = new StringBuilder("'");
        foreach (var rune in value.EnumerateRunes())
        {
            int v = rune.Value;
            if (v == '\'')
                s.Append("''");
            else if (v == '\\')
                s.Append("\\\\");
            else if (v is >= 0x20 and < 0x7F)
                s.Append((char)v);
            else if (v <= 0xFFFF)
                s.Append("\\X2\\").Append(v.ToString("X4", System.Globalization.CultureInfo.InvariantCulture)).Append("\\X0\\");
            else
                s.Append("\\X4\\").Append(v.ToString("X8", System.Globalization.CultureInfo.InvariantCulture)).Append("\\X0\\");
        }
        return s.Append('\'').ToString();
    }
}
