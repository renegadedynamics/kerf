using Kerf.Exchange;

namespace Kerf.Modeling;

/// <summary>
/// build123d's importers (<c>importers.py</c>): models from BREP, STEP and STL data, and from glTF (not in build123d).
/// Each reads a stream or a file, with <see cref="ImportOptions"/> (limits for hostile data, a name for the data) and a
/// cancellation token last, and gives the model as a <see cref="ModelShape"/>: a <see cref="Part"/>, <see cref="Sketch"/>
/// or <see cref="Curve"/> by the dimension of what was read, or an <see cref="Assembly"/> where it has children (or mixes
/// dimensions). Data that can't be read is a failed <see cref="Result{T}"/> with the kernel's diagnostic:
/// <c>exchange.malformed</c> or <c>exchange.invalid-data</c> for data that isn't the format, <c>exchange.limit-exceeded</c>
/// for data past a limit, <c>exchange.external-references-not-read</c> for STEP data that refers to other files,
/// <c>exchange.nothing-done</c> for STEP data that parses but gives no shape. A missing file
/// throws <see cref="FileNotFoundException"/>, and a unit that isn't a length <see cref="ArgumentException"/>.
/// </summary>
/// <remarks>STEP keeps its names, colours and assemblies (Kerf's STEPCAFControl).</remarks>
public static class Importers
{
    /// <summary>
    /// The model of BREP data (OCCT's text format): a part, sketch or curve by its dimension, else an assembly leaf. Data
    /// that makes the read do more than <see cref="ReadLimits.MaxPlacementItems"/>, <see cref="ReadLimits.MaxTraversalSteps"/>,
    /// <see cref="ReadLimits.MaxSubShapes"/> or <see cref="ReadLimits.MaxExpandedShapes"/> allow is refused with
    /// <c>exchange.limit-exceeded</c>, before the work (the kernel's decisions 2693 to 2695, 2687), and the token is heard
    /// throughout. A root placed with a scale is made part of the geometry, with the kernel's warning
    /// <c>exchange.root-scaled</c> (decision 2691).
    /// </summary>
    public static Result<ModelShape> ImportBrep(Stream stream, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var limits = LimitsOf(options);
        var maxBytes = limits.MaxBytes;
        if (ReadAll(stream, maxBytes, cancellationToken) is not { } bytes)
            return Result<ModelShape>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, $"The BREP data is larger than the limit of {maxBytes} bytes"));
        return FromBrep(Extras.ReadBRep(bytes, limits, cancellationToken), cancellationToken);
    }

    // The kernel's read as a model, its walk of the compounds hearing the token; a limit named as this caller sets it
    private static Result<ModelShape> FromBrep(Result<Shape> read, CancellationToken cancellationToken)
    {
        if (read.Error is { } error && error.Code == ExchangeDiagnostics.LimitExceeded)
            return Result<ModelShape>.Failure(error);
        using var cancellation = Kerf.Cancellation.Use(AsyncIo.Effective(cancellationToken));
        return Modeled(read, ModelShape.For);
    }

    // The model of what the kernel read, as a step (decision 3032): the reader's warnings, and those raised making the model,
    // are the result's and the model's alike
    // An import reads Unverified until Verify audits it (the owner's ruling; decision 98601)
    private static Result<ModelShape> Modeled<T>(Result<T> read, Func<T, ModelShape> make) => Failures.Carrying(() =>
    {
        Assured.Imported("a file");
        return read.Map(make);
    });

    /// <summary>The model of a BREP file.</summary>
    public static Result<ModelShape> ImportBrep(string path, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        using var file = OpenRead(path);
        return ImportBrep(file, options, cancellationToken);
    }

    /// <summary>
    /// <see cref="ImportBrep(Stream, ImportOptions?, CancellationToken)"/> with the data read asynchronously into memory,
    /// then parsed synchronously on the thread the read finished on. The same result.
    /// </summary>
    public static Task<Result<ModelShape>> ImportBrepAsync(Stream stream, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var maxBytes = LimitsOf(options).MaxBytes;
        return Read();

        async Task<Result<ModelShape>> Read()
        {
            if (await AsyncIo.ReadAllAsync(stream, maxBytes, AsyncIo.Effective(cancellationToken)).ConfigureAwait(false) is not { } bytes)
                return Result<ModelShape>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, $"The BREP data is larger than the limit of {maxBytes} bytes"));
            return FromBrep(Extras.ReadBRep(bytes, LimitsOf(options), cancellationToken), cancellationToken);
        }
    }

    /// <summary>The model of a BREP file, read asynchronously (see the stream form). A missing file throws at once.</summary>
    public static Task<Result<ModelShape>> ImportBrepAsync(string path, ImportOptions? options = null, CancellationToken cancellationToken = default)
        => AsyncIo.ReadFileAsync(path, file => ImportBrepAsync(file, options, cancellationToken));

    /// <summary>
    /// The model of STEP data, as build123d's <c>import_step</c>: the file's assembly tree as compounds whose
    /// <see cref="Assembly.Children"/> are its components, each placed by its placement, with the product names
    /// as labels and the colours (a shape's own, else its product's); one free shape is returned as it is, several in a
    /// compound of them. <see cref="ImportOptions.Name"/> names the data in the messages ("STEP data" if not given). Data
    /// that refers to other STEP files is refused, as there is no folder to read them from. The root's
    /// <see cref="ModelShape.FileUnits"/> names the length units the file declares, from which every length was converted to
    /// millimetres, and the reader's warnings come with it: <c>exchange.unit-missing</c> naming parts that declare none (read
    /// as millimetres), <c>exchange.unit-unnamed</c> for a unit without a name and <c>exchange.units-mixed</c> for several.
    /// Data that parses but gives no shape (no product or shape representation, every entity of a type the reader doesn't
    /// support, or every root giving nothing) fails with <c>exchange.nothing-done</c> (the kernel's <c>ExchangeDiagnostics.NothingDone</c>),
    /// its message saying which, with the warnings of what was left out (the kernel's decision 3001); data that gives some
    /// shapes and leaves others out succeeds, with those warnings (<c>exchange.entity-skipped</c>).
    /// </summary>
    public static Result<ModelShape> ImportStep(Stream stream, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var name = options?.Name ?? "STEP data";
        var read = Step.Read(stream, StepOptions(options, externalFiles: false), cancellationToken: cancellationToken);
        return FromStep(read, name, cancellationToken);
    }

    /// <summary>
    /// The model of a STEP file (see the stream form). Other STEP files it refers to are read from its folder, as OCCT
    /// reads them. The messages name the file by its full fullPath, or by <see cref="ImportOptions.Name"/> if given.
    /// </summary>
    public static Result<ModelShape> ImportStep(string path, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        using var file = OpenRead(path);
        var fullPath = Path.GetFullPath(path);
        var read = Step.Read(fullPath, StepOptions(options, externalFiles: true), cancellationToken: cancellationToken);
        return FromStep(read, options?.Name ?? fullPath, cancellationToken);
    }

    private static StepReadOptions StepOptions(ImportOptions? options, bool externalFiles) =>
        new() { Limits = LimitsOf(options), ReadExternalReferences = externalFiles };

    private static ReadLimits LimitsOf(ImportOptions? options) => options?.Limits ?? ReadLimits.Default;

    /// <summary>
    /// <see cref="ImportStep(Stream, ImportOptions?, CancellationToken)"/> with the data read asynchronously into
    /// memory, then parsed and translated synchronously on the thread the read finished on. The same result.
    /// </summary>
    public static Task<Result<ModelShape>> ImportStepAsync(Stream stream, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var name = options?.Name ?? "STEP data";
        var stepOptions = StepOptions(options, externalFiles: false);
        return Read();

        async Task<Result<ModelShape>> Read() =>
            FromStep(await Step.ReadAsync(stream, stepOptions, cancellationToken: cancellationToken).ConfigureAwait(false), name, cancellationToken);
    }

    /// <summary>
    /// The model of a STEP file, read asynchronously (see the stream form). A missing file throws at once. Other STEP
    /// files it refers to are read from its folder, synchronously, while it is translated.
    /// </summary>
    public static Task<Result<ModelShape>> ImportStepAsync(string path, ImportOptions? options = null, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        if (!File.Exists(path))
            throw new FileNotFoundException($"No such file: {path}", path);
        var fullPath = Path.GetFullPath(path);
        var reading = Step.ReadAsync(fullPath, StepOptions(options, externalFiles: true), cancellationToken: cancellationToken);
        var name = options?.Name ?? fullPath;
        return Read();

        async Task<Result<ModelShape>> Read() => FromStep(await reading.ConfigureAwait(false), name, cancellationToken);
    }

    // The model of STEP data read, or the reader's failure, saying which data. A model read shares its repeated nodes, each
    // made an object of its own at every place it is placed, as many as the reader's limit allows: so the walk hears
    // the cancellation (Swarf's request 70)
    private static Result<ModelShape> FromStep(Result<ModelNode> read, string name, CancellationToken cancellationToken) =>
        Failures.Carrying(() =>
        {
            // An import reads Unverified until Verify audits it (the owner's ruling; decision 98601)
            Assured.Imported("STEP");
            return FromStepCore(read, name, cancellationToken);
        });

    private static Result<ModelShape> FromStepCore(Result<ModelNode> read, string name, CancellationToken cancellationToken)
    {
        if (read.Error is { } error)
        {
            // Data refused for its references says so; data past a limit says so, naming the limit as this caller sets it
            // (Swarf's request 70, review 1); other data that can't be read says which and why
            if (error.Code.Value is "exchange.external-references-not-read")
                return Result<ModelShape>.Failure(read.Diagnostics);
            if (error.Code == ExchangeDiagnostics.LimitExceeded)
                return Result<ModelShape>.Failure(error with { Message = $"Could not import {name}: it is past the import's limits. {error.Message}" });
            // Data that parsed but gave no shape says why, with the warnings of what was left out (the kernel's decision
            // 3001): an empty model would look like a valid model of nothing
            if (error.Code == ExchangeDiagnostics.NothingDone)
                return Result<ModelShape>.Failure(error with { Message = $"Could not import {name}: {error.Message}" }, [.. read.Diagnostics.Where(d => !d.IsError)]);
            return Result<ModelShape>.Failure(error with { Message = $"Could not import {name}: it isn't readable STEP data. {error.Message}" });
        }
        var root = read.Value;
        var token = AsyncIo.Effective(cancellationToken);
        // A model read holds a face, an edge or a vertex: one that would hold none is the reader's failure (the kernel's
        // decision 3001), so there is no empty model to make here
        ModelShape model = FromModel(root, token);
        // The units the file declares, on the root, as the kernel's model has them (Swarf's request 49)
        model = model.WithFileUnits(root.FileUnits);
        // The reader's warnings come with the model: the entities it had to leave out (the kernel's decision 2308)
        return Result<ModelShape>.Success(model, [.. read.Diagnostics]);
    }

    private static ModelShape FromModel(ModelNode node, CancellationToken cancellationToken)
    {
        Cancellation.ThrowIfRequested(cancellationToken);
        var label = node.Name ?? "";
        Color? color = node.Color;
        if (node.Shape is { } shape)
            return Leaf(shape, label, color);
        // A mesh read (glTF): a face holding only its triangles, as they were read
        if (node.Mesh is { } mesh)
            return Leaf(mesh.ToFace(), label, color);
        // An assembly placed with a scale, which a shape's placement doesn't take (the kernel's decision 2452): one shape,
        // its parts with the scale made part of their geometry
        if (Math.Abs(Math.Abs(node.Placement.Transform.ScaleFactor) - 1.0) > 1e-14)
            return Leaf(node.ToShape().ValueOrFailure(), label, color);
        var children = node.Children.Select(child => FromModel(child, cancellationToken)).ToList();
        var assembly = new Assembly(children, label, color);
        return node.Placement.IsIdentity ? assembly : assembly.Located(node.Placement);
    }

    // The object for a part of the tree: a kernel shape can't hold a label or a colour
    private static ModelShape Leaf(Shape shape, string label, Color? color) => shape.Dim switch
    {
        3 => new Part(shape, label, color),
        2 => new Sketch(shape, label, color),
        1 => new Curve(shape, label, color),
        _ => new Assembly(shape, label, color),
    };

    /// <summary>
    /// The model of STL data (binary or ASCII): a <see cref="Sketch"/> of one face holding the triangles, with no surface,
    /// fast to read and to show, as build123d's. <paramref name="modelUnit"/> is the data's unit, scaled to millimetres
    /// (Blender writes metres). The kernel's <c>Stl.Read</c> gives the triangles themselves, a <c>TriangleMesh</c>, whose
    /// <c>ToFace</c> the sketch holds. Text whose line can't be read fails, naming it (<c>exchange.malformed</c> with its
    /// <c>line</c>), and a triangle with two corners at one point is left out, said (<c>exchange.triangles-dropped</c>).
    /// </summary>
    public static Result<ModelShape> ImportStl(Stream stream, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                               CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var stlOptions = StlOptions(modelUnit, options);
        // The face holding the triangles read, with no surface
        return Modeled(Stl.Read(stream, stlOptions, cancellationToken), mesh => ModelShape.For(mesh.ToFace()));
    }

    private static StlReadOptions StlOptions(LengthUnit modelUnit, ImportOptions? options) =>
        new() { Limits = LimitsOf(options), Unit = ExchangeUnits.LengthUnit(modelUnit, "model_scale") };

    /// <summary>The model of an STL file: a sketch of one face holding its triangles.</summary>
    public static Result<ModelShape> ImportStl(string path, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                               CancellationToken cancellationToken = default)
    {
        using var file = OpenRead(path);
        return ImportStl(file, modelUnit, options, cancellationToken);
    }

    /// <summary>
    /// <see cref="ImportStl(Stream, LengthUnit, ImportOptions?, CancellationToken)"/> with the data read asynchronously into
    /// memory, then parsed synchronously on the thread the read finished on. The same result.
    /// </summary>
    public static Task<Result<ModelShape>> ImportStlAsync(Stream stream, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                          CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var stlOptions = StlOptions(modelUnit, options);
        return Read();

        async Task<Result<ModelShape>> Read() =>
            Modeled(await Stl.ReadAsync(stream, stlOptions, cancellationToken).ConfigureAwait(false), mesh => ModelShape.For(mesh.ToFace()));
    }

    /// <summary>The model of an STL file, read asynchronously (see the stream form). A missing file throws at once.</summary>
    public static Task<Result<ModelShape>> ImportStlAsync(string path, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                          CancellationToken cancellationToken = default)
    {
        ExchangeUnits.LengthUnit(modelUnit, "model_scale");
        return AsyncIo.ReadFileAsync(path, file => ImportStlAsync(file, modelUnit, options, cancellationToken));
    }

    /// <summary>
    /// The model of glTF 2.0 data (<c>.glb</c>, or <c>.gltf</c> with its buffers embedded), Y-up turned Z-up, in
    /// <paramref name="modelUnit"/>: a part is a compound of faces holding only triangles, with the mesh's name and
    /// colour; a scene of several parts or a node hierarchy is an assembly (<see cref="Assembly.Children"/>).
    /// Not in build123d.
    /// </summary>
    public static Result<ModelShape> ImportGltf(Stream stream, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        return Modeled(Gltf.Read(stream, GltfOptions(modelUnit, options), cancellationToken), node => FromModel(node, AsyncIo.Effective(cancellationToken)));
    }

    private static GltfReadOptions GltfOptions(LengthUnit modelUnit, ImportOptions? options) =>
        new() { Limits = LimitsOf(options), Unit = ExchangeUnits.LengthUnit(modelUnit, "model_unit") };

    /// <summary>The model of a glTF 2.0 file. External buffers aren't read.</summary>
    public static Result<ModelShape> ImportGltf(string path, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                CancellationToken cancellationToken = default)
    {
        using var file = OpenRead(path);
        return ImportGltf(file, modelUnit, options, cancellationToken);
    }

    /// <summary>
    /// <see cref="ImportGltf(Stream, LengthUnit, ImportOptions?, CancellationToken)"/> with the data read asynchronously into
    /// memory, then parsed synchronously on the thread the read finished on. The same result.
    /// </summary>
    public static Task<Result<ModelShape>> ImportGltfAsync(Stream stream, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                           CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(stream);
        var gltfOptions = GltfOptions(modelUnit, options);
        return Read();

        async Task<Result<ModelShape>> Read() =>
            Modeled(await Gltf.ReadAsync(stream, gltfOptions, cancellationToken).ConfigureAwait(false), node => FromModel(node, AsyncIo.Effective(cancellationToken)));
    }

    /// <summary>The model of a glTF 2.0 file, read asynchronously (see the stream form). A missing file throws at once. External buffers aren't read.</summary>
    public static Task<Result<ModelShape>> ImportGltfAsync(string path, LengthUnit modelUnit = LengthUnit.Millimeter, ImportOptions? options = null,
                                                           CancellationToken cancellationToken = default)
    {
        ExchangeUnits.LengthUnit(modelUnit, "model_unit");
        return AsyncIo.ReadFileAsync(path, file => ImportGltfAsync(file, modelUnit, options, cancellationToken));
    }

    internal static FileStream OpenRead(string fileName)
    {
        LayerArgumentNullException.ThrowIfNull(fileName);
        if (!File.Exists(fileName))
            throw new FileNotFoundException($"No such file: {fileName}", fileName);
        return new FileStream(fileName, FileMode.Open, FileAccess.Read, FileShare.Read);
    }


    // The stream's bytes, or null past the limit
    private static byte[]? ReadAll(Stream stream, long maxBytes, CancellationToken cancellationToken)
    {
        using var memory = new MemoryStream();
        var buffer = new byte[81920];
        long total = 0;
        int n;
        while ((n = stream.Read(buffer, 0, buffer.Length)) > 0)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            total += n;
            if (total > maxBytes)
                return null;
            memory.Write(buffer, 0, n);
        }
        return memory.ToArray();
    }
}

/// <summary>build123d's length units in millimetres, for the importers and exporters.</summary>
internal static class ExchangeUnits
{
    /// <summary>The size of a length unit in millimetres; a mass unit is refused, naming the parameter as build123d does.</summary>
    internal static double Millimetres(LengthUnit unit, string parameter) => unit switch
    {
        Kerf.Exchange.LengthUnit.Micrometer => 0.001,
        Kerf.Exchange.LengthUnit.Millimeter => 1.0,
        Kerf.Exchange.LengthUnit.Centimeter => 10.0,
        Kerf.Exchange.LengthUnit.Meter => 1000.0,
        Kerf.Exchange.LengthUnit.Inch => 25.4,
        Kerf.Exchange.LengthUnit.Foot => 304.8,
        _ => throw new LayerArgumentException($"{parameter} must be one of: Micrometer, Millimeter, Centimeter, Meter, Inch, Foot"),
    };

    /// <summary>The kernel's length unit of a build123d length unit; a mass unit is refused, as <see cref="Millimetres"/>.</summary>
    internal static LengthUnit LengthUnit(LengthUnit unit, string parameter)
    {
        Millimetres(unit, parameter);
        return unit switch
        {
            Kerf.Exchange.LengthUnit.Micrometer => global::Kerf.Exchange.LengthUnit.Micrometer,
            Kerf.Exchange.LengthUnit.Centimeter => global::Kerf.Exchange.LengthUnit.Centimeter,
            Kerf.Exchange.LengthUnit.Meter => global::Kerf.Exchange.LengthUnit.Meter,
            Kerf.Exchange.LengthUnit.Inch => global::Kerf.Exchange.LengthUnit.Inch,
            Kerf.Exchange.LengthUnit.Foot => global::Kerf.Exchange.LengthUnit.Foot,
            _ => global::Kerf.Exchange.LengthUnit.Millimeter,
        };
    }
}
