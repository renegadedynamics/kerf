// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Drawing;
using Kerf.Meshing;
using Kerf.Topology;
using Kerf.Geometry;

namespace Kerf.Exchange;

/// <summary>
/// A node of a model's assembly tree, as the exchange formats read and write it: a part (a <see cref="Shape"/>, or a
/// <see cref="Mesh"/> for the mesh formats) or an assembly of <see cref="Children"/>, with a name and a colour.
/// </summary>
/// <remarks>
/// A part's shape carries its own placement (a part read from STEP is placed where its instance puts it); an
/// assembly's <see cref="Placement"/> places its children in its parent. A null <see cref="Color"/> inherits the
/// parent's.
/// </remarks>
public sealed record ModelNode
{
    /// <summary>The name, or null.</summary>
    public string? Name { get; init; }

    /// <summary>The colour, or null to inherit the parent's.</summary>
    public Color? Color { get; init; }

    /// <summary>An assembly's placement in its parent; the identity for a part, whose shape is placed itself.</summary>
    public Placement Placement { get; init; } = new();

    /// <summary>A part's shape; null for an assembly or a mesh.</summary>
    public Shape? Shape { get; init; }

    /// <summary>
    /// A part's mesh, its triangles on its points (decision 2812), as the mesh formats (STL, glTF) read one and every
    /// mesh writer writes it; null for an assembly or a shape. Placed by the assemblies above it, as a shape is.
    /// </summary>
    public TriangleMesh? Mesh { get; init; }

    /// <summary>An assembly's children; empty for a part.</summary>
    /// <exception cref="ArgumentException">The tree would be nested more than <see cref="MaxNesting"/> deep.</exception>
    public ImmutableArray<ModelNode> Children
    {
        get;
        init
        {
            field = value;
            int nesting = 0;
            foreach (ModelNode child in value)
            {
                nesting = Math.Max(nesting, child._nesting + 1);
            }

            if (nesting > MaxNesting)
            {
                throw new KernelArgumentException($"Assemblies are nested more than {MaxNesting} deep.", nameof(value));
            }

            _nesting = nesting;
        }
    } = [];

    /// <summary>
    /// The most levels of assembly a model can have (decision 1854): the writers recurse once a level, a stack overflow
    /// ends the process, and on a 1 MB stack they fail at about 120. No real model comes near it.
    /// </summary>
    public const int MaxNesting = 64;

    private readonly int _nesting;

    /// <summary>
    /// The length units the file a model was read from declares, by the names it gives them ("INCH", "millimetre"), each
    /// once, in the order met; set on the root of a model read from STEP, whose lengths were converted from them to
    /// millimetres (decision 2707), and empty otherwise. A unit the file converts from another without naming it is the
    /// empty name, "" (decision 2815; <c>ExchangeDiagnostics.UnitUnnamed</c> warns of it with its size).
    /// </summary>
    public ImmutableArray<string> FileUnits { get; init; } = [];

    /// <summary>True for a part: a shape or a mesh.</summary>
    public bool IsPart => Shape is not null || Mesh is not null;

    /// <summary>A part of a shape (placed by its own placement).</summary>
    /// <exception cref="ArgumentException">The shape is null.</exception>
    public static ModelNode Part(Shape shape, string? name = null, Color? color = null)
        => shape.IsDefault ? throw new KernelArgumentException("The shape is null.", nameof(shape)) : new() { Shape = shape, Name = name, Color = color };

    /// <summary>A part of a mesh (a shape's: <see cref="ShapeMesh.ToTriangleMesh"/>).</summary>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static ModelNode Part(TriangleMesh mesh, string? name = null, Color? color = null)
        => new() { Mesh = mesh ?? throw new KernelArgumentNullException(nameof(mesh)), Name = name, Color = color };

    /// <summary>An assembly of children at a placement.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="children"/> is null.</exception>
    public static ModelNode Assembly(IEnumerable<ModelNode> children, string? name = null, Placement? placement = null, Color? color = null)
    {
        KernelArgumentNullException.ThrowIfNull(children);
        ImmutableArray<ModelNode> list = [.. children];
        if (list.Any(c => c is null))
        {
            throw new KernelArgumentException("A child is null.", nameof(children));
        }

        return new() { Children = list, Name = name, Placement = placement ?? new Placement(), Color = color };
    }

    /// <summary>
    /// The parts' shapes placed, in one compound (a part's shape itself); a mesh part as the face holding its triangles
    /// (<see cref="TriangleMesh.ToFace"/>), which every measure and operation reads as the mesh it is (decision 2809).
    /// Meshes were left out before, so a glTF read made a shape of nothing.
    /// </summary>
    /// <returns>The shape; an approximation kept past its tolerance while placing the parts is the result's warning
    /// (decision 2797). Before 0.11 such an approximation threw (decision 3008).</returns>
    public Result<Shape> ToShape()
    {
        if (Shape is { } shape)
        {
            return shape;
        }

        return ExpectedFailures.Run(this, static node =>
        {
            var shapes = new List<Shape>();
            Collect(node, new Placement(), shapes);
            return (Shape)Compound.Create(shapes);
        });
    }

    /// <summary>
    /// The model as a scene for <see cref="Renderer"/>: each part meshed (a shape with <paramref name="meshOptions"/>,
    /// or a deflection of a thousandth of its size) at its place, in its colour or its nearest ancestor's
    /// (<paramref name="defaultColor"/>, light grey by default, where none has one).
    /// </summary>
    /// <returns>The scene, or the first part's meshing failure.</returns>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public Result<Scene> ToScene(MeshOptions? meshOptions = null, Color? defaultColor = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        InexactFits.Watched(() => ToSceneWatched(meshOptions, defaultColor, cancellationToken));

    private Result<Scene> ToSceneWatched(MeshOptions? meshOptions = null, Color? defaultColor = null, CancellationToken cancellationToken = default)
    {
        var items = new List<SceneItem>();
        var warnings = new List<Diagnostic>();
        Diagnostic? failure = Collect(this, new Placement(), defaultColor ?? SceneItem.DefaultColor, meshOptions, items, warnings, cancellationToken);
        return failure is not null ? Result<Scene>.Failure(failure, [.. warnings]) : Result<Scene>.Success(new Scene(items), [.. warnings]);
    }

    private static Diagnostic? Collect(ModelNode node, Placement placement, Color color, MeshOptions? meshOptions, List<SceneItem> items,
                                       List<Diagnostic> warnings, CancellationToken cancellationToken)
    {
        Cancellation.ThrowIfRequested(cancellationToken);
        color = node.Color ?? color;
        if (node.Shape is { } shape)
        {
            Shape placed = placement.IsIdentity ? shape : global::Kerf.Engine.Construction.Api.Transform.Placed(shape, placement);
            Result<MeshOptions> meshing = meshOptions ?? Renderer.DefaultMeshOptions(placed);
            Result<ShapeMesh> mesh = meshing.Bind(o => Mesher.Mesh(placed, o, null, cancellationToken));
            warnings.AddRange(mesh.Diagnostics.Where(d => !d.IsError));
            if (!mesh.TryGetValue(out ShapeMesh? value))
            {
                return mesh.Error;
            }

            items.Add(new SceneItem(value, color));
            return null;
        }

        if (node.Mesh is { } part)
        {
            // Its face meshed, which keeps the face's own triangles, as it has no surface to mesh again
            Result<ShapeMesh> shown = Mesher.Mesh(part.ToFace(), MeshOptions.Default, null, cancellationToken);
            warnings.AddRange(shown.Diagnostics.Where(d => !d.IsError));
            if (!shown.TryGetValue(out ShapeMesh? value))
            {
                return shown.Error;
            }

            items.Add(new SceneItem(value, color) { Transform = placement.Transform });
            return null;
        }

        Placement inner = placement * node.Placement;
        foreach (ModelNode child in node.Children)
        {
            if (Collect(child, inner, color, meshOptions, items, warnings, cancellationToken) is { } failure)
            {
                return failure;
            }
        }

        return null;
    }

    private static void Collect(ModelNode node, Placement placement, List<Shape> shapes)
    {
        if (node.Shape is { } shape)
        {
            // a placement with a scale made part of the geometry (decision 2452)
            shapes.Add(placement.IsIdentity ? shape : global::Kerf.Engine.Construction.Api.Transform.Placed(shape, placement));
            return;
        }

        if (node.Mesh is { } mesh)
        {
            Shape face = mesh.ToFace();
            shapes.Add(placement.IsIdentity ? face : global::Kerf.Engine.Construction.Api.Transform.Placed(face, placement));
            return;
        }

        Placement inner = placement * node.Placement;
        foreach (ModelNode child in node.Children)
        {
            Collect(child, inner, shapes);
        }
    }
}

/// <summary>A length unit of an exchange format.</summary>
public enum LengthUnit
{
    /// <summary>The millimetre.</summary>
    Millimeter = 0,

    /// <summary>The micrometre.</summary>
    Micrometer = 1,

    /// <summary>The centimetre.</summary>
    Centimeter = 2,

    /// <summary>The metre.</summary>
    Meter = 3,

    /// <summary>The inch.</summary>
    Inch = 4,

    /// <summary>The foot.</summary>
    Foot = 5,
}

/// <summary>The conversions of <see cref="LengthUnit"/>.</summary>
public static class LengthUnits
{
    /// <summary>The unit's size in millimetres.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Not one of the enum's units.</exception>
    public static double MillimetersPerUnit(this LengthUnit unit) => unit switch
    {
        LengthUnit.Millimeter => 1.0,
        LengthUnit.Micrometer => 0.001,
        LengthUnit.Centimeter => 10.0,
        LengthUnit.Meter => 1000.0,
        LengthUnit.Inch => 25.4,
        LengthUnit.Foot => 304.8,
        _ => throw new KernelArgumentOutOfRangeException(nameof(unit), unit, "Not a length unit."),
    };

    /// <summary>The unit's symbol: "mm", "µm", "cm", "m", "in" or "ft".</summary>
    /// <exception cref="ArgumentOutOfRangeException">Not one of the enum's units.</exception>
    public static string Symbol(this LengthUnit unit) => unit switch
    {
        LengthUnit.Millimeter => "mm",
        LengthUnit.Micrometer => "µm",
        LengthUnit.Centimeter => "cm",
        LengthUnit.Meter => "m",
        LengthUnit.Inch => "in",
        LengthUnit.Foot => "ft",
        _ => throw new KernelArgumentOutOfRangeException(nameof(unit), unit, "Not a length unit."),
    };
}

/// <summary>
/// What a reader refuses rather than allocate for, reading data that may be hostile (bento-integration.md, section 7).
/// Every reader takes the limits that apply to its format.
/// </summary>
public sealed record ReadLimits
{
    /// <summary>A gigabyte, 20 million STEP records, 50 million triangles: any reasonable model.</summary>
    public static ReadLimits Default { get; } = new();

    /// <summary>The most bytes read from the stream (every format).</summary>
    public long MaxBytes { get; init; } = 1L << 30;

    /// <summary>The most STEP records.</summary>
    public int MaxEntities { get; init; } = 20_000_000;

    /// <summary>The deepest nesting: STEP's parameter lists, glTF's node hierarchy.</summary>
    public int MaxDepth { get; init; } = 1_000;

    /// <summary>The most triangles (STL, glTF): a glTF mesh's counted at each place it stands (decision 83507).</summary>
    public long MaxTriangles { get; init; } = 50_000_000;

    /// <summary>
    /// The most nodes: glTF's nodes in the data; the nodes of the model a STEP read gives, each assembly or part counted at
    /// every place it is placed, as a walk of the model meets them (decision 2888). Counted before any is built, over the
    /// data's shared assemblies, so data a few kilobytes long that places a shared assembly in a shared assembly, many
    /// deep, is refused at once rather than filling memory.
    /// </summary>
    public int MaxNodes { get; init; } = 1_000_000;

    /// <summary>
    /// The most sub-shapes a STEP read expands one place at a time where the data shares a shape in many: those it copies
    /// to give a mapped item or a placement a scale (a copy holds each sub-shape at every place the original uses it, and
    /// copies of copies multiply), and those a representation listing a shape and a piece of it walks. Counted before the
    /// work, each sub-shape at every place it is used (decision 2887). A BREP read's copy of a shape whose root placement
    /// has a scale is bounded by it too (decision 2695).
    /// </summary>
    public long MaxExpandedShapes { get; init; } = 2_000_000;

    /// <summary>
    /// The most placement items a BREP read's table of placements makes (decision 2693): each item of every placement it
    /// builds, and of the products and powers it builds them from, and each placement's items again as it is numbered.
    /// Counted before each is made. A real shape's placements are one to a few items each; a placement of a thousand
    /// items, which the format allows, can be made by a line of a dozen bytes, and the table keeps it (about 170 bytes an
    /// item), so data a megabyte long could otherwise hold gigabytes.
    /// </summary>
    public long MaxPlacementItems { get; init; } = 2_000_000;

    /// <summary>
    /// The most steps a BREP read's walks may take where the data's listings, not its size, set their length (decision
    /// 2694): the check of every sub-shape's placement for a scale (each sub-shape at every place it is used, and each item
    /// of its placement composed there; a wire listing an edge a thousand times, in a face listing the wire a thousand
    /// times, and so on up, is a million million places from a few kilobytes); each curve of an edge compared as another
    /// is added to it; and the finishing of every face of version-1 data, used or not (each edge use against its edge's
    /// curves). Counted before each walk, as an upper bound of it.
    /// </summary>
    public long MaxTraversalSteps { get; init; } = 200_000_000;

    /// <summary>
    /// The most sub-shapes a BREP read's table of shapes may list (decision 2687): every shape each entry of the table
    /// lists as part of it, in every entry, whether the root uses the entry or not, as the read builds each. Counted as
    /// the table is read, before each is built. A sub-shape takes as little as five bytes of the data, and reading it
    /// allocates a few hundred, so a shell listing one face 20 million times, 683 KB zipped, held 4 GB before its walk was
    /// refused. OCCT's data lists at most 9,723 (<c>bug27845_shape.brep</c>); 20,000 distinct boxes, 1.24 million.
    /// </summary>
    public long MaxSubShapes { get; init; } = 10_000_000;
}

/// <summary>How STEP is read.</summary>
public sealed record StepReadOptions
{
    /// <summary>The default limits; product names; no external references.</summary>
    public static StepReadOptions Default { get; } = new();

    /// <summary>What this read refuses rather than allocate for.</summary>
    public ReadLimits Limits { get; init; } = ReadLimits.Default;

    /// <summary>
    /// Heal the shapes read (OCCT's shape processing after translation, <c>ShapeFix_Shape</c> with STEP's parameters);
    /// false gives the shapes as the file describes them, which may be invalid.
    /// </summary>
    public bool Heal { get; init; } = true;

    /// <summary>Name the nodes by their products (else their instances), as build123d names STEP's components.</summary>
    public bool ReadProductNames { get; init; } = true;

    /// <summary>
    /// Read the other STEP files the data refers to, from the file's folder and only from inside it (with
    /// <c>Step.Read(path)</c>); otherwise data that refers to other files is refused.
    /// </summary>
    public bool ReadExternalReferences { get; init; }
}

/// <summary>The precision STEP records in its uncertainty (OCCT's <c>write.precision.mode</c>).</summary>
public enum StepUncertainty
{
    /// <summary>The least tolerance of the shapes.</summary>
    Least = -1,

    /// <summary>The average tolerance (OCCT's default).</summary>
    Average = 0,

    /// <summary>The greatest tolerance.</summary>
    Greatest = 1,
}

/// <summary>How STEP is written (AP214).</summary>
public sealed record StepWriteOptions
{
    /// <summary>Millimetres, with pcurves, average precision.</summary>
    public static StepWriteOptions Default { get; } = new();

    /// <summary>The shapes' unit: the unit their numbers are in.</summary>
    public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;

    /// <summary>
    /// The unit the file is written in, its numbers converted from <see cref="Unit"/> (a 10 mm box written in inches
    /// holds 0.3937…); null to write the shapes' own unit (decision 2707).
    /// </summary>
    public LengthUnit? FileUnit { get; init; }

    /// <summary>Write the edges' curves on their faces (OCCT's <c>write.surfacecurve.mode</c>).</summary>
    public bool WriteParametricCurves { get; init; } = true;

    /// <summary>The precision recorded.</summary>
    public StepUncertainty Uncertainty { get; init; } = StepUncertainty.Average;

    /// <summary>The application protocol written (OCCT's <c>write.step.schema</c>).</summary>
    public StepSchema Schema { get; init; } = StepSchema.Ap214;

    /// <summary>The time stamp <see cref="Timestamp"/> has by default, <c>2000-01-01T00:00:00</c> (decision 3117).</summary>
    public const string FixedTimestamp = "2000-01-01T00:00:00";

    /// <summary>
    /// The time stamp written in the header's FILE_NAME, an ISO 8601 time: <see cref="FixedTimestamp"/> by default, so a
    /// shape written twice gives the same bytes (decision 3117). For the time of writing, give it:
    /// <c>DateTime.UtcNow.ToString("s", CultureInfo.InvariantCulture)</c>.
    /// </summary>
    /// <exception cref="ArgumentNullException">Set to null.</exception>
    public string Timestamp
    {
        get => _timestamp;
        init => _timestamp = value ?? throw new KernelArgumentNullException(nameof(Timestamp), "A STEP file's time stamp can't be null: StepWriteOptions.FixedTimestamp is the default, DateTime.UtcNow.ToString(\"s\") the time of writing.");
    }

    private readonly string _timestamp = FixedTimestamp;

    /// <summary>
    /// Merge equal points, directions, lines, planes, circles and placements after the transfer, and remove the duplicates,
    /// for a smaller file holding the same shapes (OCCT's <c>write.cleanduplicates</c>). Off by default, as in OCCT.
    /// </summary>
    public bool CleanDuplicates { get; init; }
}

/// <summary>The STEP application protocols written.</summary>
public enum StepSchema
{
    /// <summary>AP214 (automotive design, the international standard): OCCT's default, colours and layers.</summary>
    Ap214,

    /// <summary>AP203 (configuration-controlled design): shapes only, no colours.</summary>
    Ap203,

    /// <summary>AP242 (managed model-based 3D engineering).</summary>
    Ap242,
}

/// <summary>How STL is read.</summary>
public sealed record StlReadOptions
{
    /// <summary>The default limits, millimetres.</summary>
    public static StlReadOptions Default { get; } = new();

    /// <summary>The limits (bytes, triangles).</summary>
    public ReadLimits Limits { get; init; } = ReadLimits.Default;

    /// <summary>The data's unit, scaled to millimetres.</summary>
    public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;
}

/// <summary>
/// The tolerances the mesh writers mesh a shape to (decision 2705): one meaning, a distance in the model's units, and an
/// angle. Shared by <see cref="StlWriteOptions"/>, <see cref="ThreeMfWriteOptions"/>, <see cref="ObjWriteOptions"/> and
/// <see cref="GltfWriteOptions"/>; a mesh given to a writer is written as it is.
/// </summary>
internal static class WriteTolerances
{
    /// <summary>The default distance: a thousandth of the model's unit, as <see cref="MeshOptions.Default"/>.</summary>
    public const double Tolerance = 1e-3;

    /// <summary>The default angle, 0.5 radians (about 28.6°), as <see cref="MeshOptions.Default"/>.</summary>
    public const double AngleRadians = 0.5;

    public static double Checked(double value, string name) =>
        value > 0 && double.IsFinite(value) ? value : throw new KernelArgumentOutOfRangeException(name, value, "The tolerance must be a finite number more than zero.");

    /// <summary>A tolerance that may be left unset (null): checked where it is set.</summary>
    public static double? Checked(double? value, string name) => value is { } set ? Checked(set, name) : null;

    /// <summary>An angular tolerance: more than zero (an <see cref="Angle"/> is always finite).</summary>
    public static Angle Checked(Angle value, string name) =>
        value.Radians > 0 ? value : throw new KernelArgumentOutOfRangeException(name, value, "The tolerance must be an angle more than zero.");

    /// <summary>An angular tolerance that may be left unset (null): checked where it is set.</summary>
    public static Angle? Checked(Angle? value, string name) => value is { } set ? Checked(set, name) : null;

    /// <summary>The mark a writer writes: the kernel's, "Kerf", where none is set (null); none where it is empty.</summary>
    public static string? Mark(string? producer) => producer is null ? "Kerf" : producer.Length == 0 ? null : producer;

    /// <summary>The producer's name, as it can be written in any of the formats: printable ASCII, at most 80 characters.</summary>
    public static string? Producer(string? value, string name) =>
        value is null || (value.Length <= 80 && value.All(c => c is >= ' ' and <= '~'))
            ? value
            : throw new KernelArgumentException("The producer's name must be printable ASCII of at most 80 characters, as an STL header holds it.", name);

    /// <summary>The mesher's options of a distance and an angle (absolute, in parallel: the serial result); either left unset
    /// (null) is the kernel's default, <see cref="Tolerance"/> or <see cref="AngleRadians"/>.</summary>
    public static MeshOptions Mesh(double? tolerance, double? angle) =>
        new() { LinearDeflection = tolerance ?? Tolerance, AngularDeflection = Angle.FromRadians(angle ?? AngleRadians), Parallel = true };
}

/// <summary>How STL is written.</summary>
public sealed record StlWriteOptions
{
    /// <summary>Binary STL, the compact form, marked "Kerf".</summary>
    public static StlWriteOptions Default { get; } = new();

    /// <summary>ASCII (with LF line ends) rather than binary.</summary>
    public bool Ascii { get; init; }

    /// <summary>
    /// The most a shape's mesh may stand off its surface, a distance in the model's units (decision 2705); only for parts
    /// given as shapes. Null (the default) for the caller's default: the kernel's 0.001, or the modeling layer's 0.01 mm.
    /// </summary>
    public double? LinearDeflection { get; init => field = WriteTolerances.Checked(value, nameof(LinearDeflection)); }

    /// <summary>The largest angle between neighbouring facets of a shape's mesh; null (the default) for the caller's
    /// default: the kernel's 0.5 radians (about 28.6°), or the modeling layer's 0.1 radians (about 5.7°).</summary>
    public Angle? AngularDeflection { get; init => field = WriteTolerances.Checked(value, nameof(AngularDeflection)); }

    /// <summary>
    /// The writer's mark (decision 2706): the binary header's text (padded with zeros), or the name after <c>solid</c>
    /// in ASCII; empty for none, null (the default) for the caller's default: the kernel's "Kerf", or the modeling
    /// layer's "Kerf.Modeling". Printable ASCII, at most 80 characters, and not beginning "solid", which would make a
    /// binary file look like text to readers that judge by its first word.
    /// </summary>
    public string? Producer
    {
        get;
        init => field = WriteTolerances.Producer(value, nameof(Producer)) is { } text && text.TrimStart().StartsWith("solid", StringComparison.OrdinalIgnoreCase)
            ? throw new KernelArgumentException("An STL's mark can't begin \"solid\": a binary file would look like text.", nameof(Producer))
            : value;
    }
}

/// <summary>How glTF is read.</summary>
public sealed record GltfReadOptions
{
    /// <summary>The default limits, millimetres.</summary>
    public static GltfReadOptions Default { get; } = new();

    /// <summary>The limits (bytes, nodes, depth, triangles).</summary>
    public ReadLimits Limits { get; init; } = ReadLimits.Default;

    /// <summary>The unit the model is read into (glTF is in metres, Y up; the reader turns it Z up).</summary>
    public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;
}

/// <summary>How glTF is written.</summary>
public sealed record GltfWriteOptions
{
    /// <summary>Binary (<c>.glb</c>), millimetres, the default mesh.</summary>
    public static GltfWriteOptions Default { get; } = new();

    /// <summary>Binary (<c>.glb</c>); otherwise JSON with the buffer embedded as a <c>data:</c> URI, since one stream
    /// can't carry the <c>.bin</c> file beside it. Null (the default) for the caller's default: binary in the kernel, JSON in
    /// the modeling layer.</summary>
    public bool? Binary { get; init; }

    /// <summary>The shapes' unit (glTF is in metres).</summary>
    public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;

    /// <summary>The most a part's mesh may stand off its surface, a distance in the shapes' unit (decision 2705); meshes
    /// are written as they are; null (the default) for the caller's default: the kernel's 0.001, or the modeling layer's
    /// 0.01 mm.</summary>
    public double? LinearDeflection { get; init => field = WriteTolerances.Checked(value, nameof(LinearDeflection)); }

    /// <summary>The largest angle between neighbouring facets of a part's mesh; null (the default) for the caller's
    /// default: the kernel's 0.5 radians (about 28.6°), or the modeling layer's 0.1 radians (about 5.7°).</summary>
    public Angle? AngularDeflection { get; init => field = WriteTolerances.Checked(value, nameof(AngularDeflection)); }

    /// <summary>The writer's mark, the file's <c>asset.generator</c> (decision 2706); empty for none, null (the default) for
    /// the caller's default: the kernel's "Kerf", or the modeling layer's "Kerf.Modeling". Printable ASCII, at most 80
    /// characters; another throws as it is set.</summary>
    public string? Producer { get; init => field = WriteTolerances.Producer(value, nameof(Producer)); }
}

/// <summary>How 3MF is written (3MF Core).</summary>
public sealed record ThreeMfWriteOptions
{
    /// <summary>Millimetres, the default mesh, marked "Kerf".</summary>
    public static ThreeMfWriteOptions Default { get; } = new();

    /// <summary>The shapes' unit: the unit their numbers are in.</summary>
    public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;

    /// <summary>
    /// The unit the file is written in (its <c>unit</c>), the numbers converted from <see cref="Unit"/>; null to write
    /// the shapes' own unit (decision 2707).
    /// </summary>
    public LengthUnit? FileUnit { get; init; }

    /// <summary>The most a part's mesh may stand off its surface, a distance in the shapes' unit (decision 2705); meshes
    /// are written as they are; null (the default) for the caller's default: the kernel's 0.001, or the modeling layer's
    /// 0.01 mm.</summary>
    public double? LinearDeflection { get; init => field = WriteTolerances.Checked(value, nameof(LinearDeflection)); }

    /// <summary>The largest angle between neighbouring facets of a part's mesh; null (the default) for the caller's
    /// default: the kernel's 0.5 radians (about 28.6°), or the modeling layer's 0.1 radians (about 5.7°).</summary>
    public Angle? AngularDeflection { get; init => field = WriteTolerances.Checked(value, nameof(AngularDeflection)); }

    /// <summary>The writer's mark, the model's <c>Application</c> metadata (decision 2706); empty for none, null (the default)
    /// for the caller's default: the kernel's "Kerf", or the modeling layer's "Kerf.Modeling". Printable ASCII, at most 80
    /// characters; another throws as it is set.</summary>
    public string? Producer { get; init => field = WriteTolerances.Producer(value, nameof(Producer)); }
}

/// <summary>How Wavefront OBJ is written.</summary>
public sealed record ObjWriteOptions
{
    /// <summary>Model units, Z up, with normals, the default mesh.</summary>
    public static ObjWriteOptions Default { get; } = new();

    /// <summary>Scale the coordinates by this.</summary>
    public double Scale { get; init; } = 1.0;

    /// <summary>Turn Z up into Y up.</summary>
    public bool YUp { get; init; }

    /// <summary>Write the nodes' normals.</summary>
    public bool Normals { get; init; } = true;

    /// <summary>The most a part's mesh may stand off its surface, a distance in the model's units (decision 2705); meshes
    /// are written as they are.</summary>
    public double LinearDeflection { get; init => field = WriteTolerances.Checked(value, nameof(LinearDeflection)); } = WriteTolerances.Tolerance;

    /// <summary>The largest angle between neighbouring facets of a part's mesh; 0.5 radians (about 28.6°) by default.</summary>
    public Angle AngularDeflection { get; init => field = WriteTolerances.Checked(value, nameof(AngularDeflection)); } = Angle.FromRadians(WriteTolerances.AngleRadians);

    /// <summary>The writer's mark, the file's first comment (decision 2706); empty for none, null (the default) for the
    /// kernel's "Kerf", as the other writers' options. Printable ASCII, at most 80 characters; another throws as it is
    /// set.</summary>
    public string? Producer { get; init => field = WriteTolerances.Producer(value, nameof(Producer)); }
}

/// <summary>How BREP (OCCT's own format) is written.</summary>
public sealed record BrepWriteOptions
{
    /// <summary>Text, with any stored meshes, without normals.</summary>
    public static BrepWriteOptions Default { get; } = new();

    /// <summary>OCCT's binary format rather than its text.</summary>
    public bool Binary { get; init; }

    /// <summary>Write the meshes stored on the faces (a BREP file read with them).</summary>
    public bool WithTriangles { get; init; } = true;

    /// <summary>Write the meshes' normals too.</summary>
    public bool WithNormals { get; init; }
}
