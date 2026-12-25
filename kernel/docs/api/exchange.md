# API review: exchange

*Unit 10D, draft. Namespace `Kerf.Exchange`, in DataExchange (BREP and the shared types in ModelingData). Engine:
`Kerf.Engine.Exchange` and its sub-namespaces: `Step` (STEPControl, STEPCAFControl, the 1,300 entity classes and
their readers), `Framework` (Interface, Transfer, IFSelect, XSControl), `Stl`, `Gltf`, `ThreeMf`, `Obj`, `Brep`,
`Documents` (XdeDoc).*

## Main types

New: one static class per format, `Step`, `Stl`, `Gltf`, `ThreeMf`, `Obj`, `Brep`; `ModelNode` (an assembly tree with
names, colours and placements); `ColorRgba`; `LengthUnit`; `ReadLimits`; options records per format.

```csharp
public static class Step
{
    public static Result<ModelNode> Read(Stream stream, StepReadOptions? options = null,
                                         IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    public static Result<ModelNode> Read(string path, StepReadOptions? options = null, …);   // resolves external references beside it
    public static Result Write(ModelNode model, Stream stream, StepWriteOptions? options = null, …);
    public static Result Write(Shape shape, Stream stream, StepWriteOptions? options = null, …);
}

public static class Stl
{
    public static Result<TriangleMesh> Read(Stream stream, StlReadOptions? options = null, CancellationToken cancellationToken = default);  // its triangles
    public static Result Write(TriangleMesh mesh, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default);
    public static Result Write(ModelNode model, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default);
    public static DiagnosticCode NotFinite { get; }            // exchange.not-finite: a corner that isn't a finite number
    public static DiagnosticCode TrianglesDropped { get; }     // exchange.triangles-dropped: two corners at one point, left out (warning)
    public static DiagnosticCode Unterminated { get; }         // exchange.unterminated: text without its endsolid (warning)
}

public static class ThreeMf
{
    public static Result Write(ModelNode model, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default);
    public static Result Write(IReadOnlyList<ModelNode> items, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default);   // a build item each
}

public static class Gltf   // and ThreeMf.Write, Obj.Read: the same shape
{
    public static Result<ModelNode> Read(Stream stream, GltfReadOptions? options = null, CancellationToken cancellationToken = default);
    public static Result Write(ModelNode model, Stream stream, GltfWriteOptions? options = null, CancellationToken cancellationToken = default);
}

public static class Brep
{
    public static Result<Shape> Read(Stream stream, ReadLimits? limits = null, CancellationToken cancellationToken = default);
    public static Result<Shape> Read(Stream stream, ReadLimits? limits, BrepBudget? budget, CancellationToken cancellationToken = default);   // decision 2688
    public static Result Write(Shape shape, Stream stream, BrepWriteOptions? options = null);   // text or binary, with or without triangles
    public static DiagnosticCode RootScaled { get; }           // exchange.root-scaled: a root's scale made part of the geometry (warning, decision 2691)
    public static DiagnosticCode MirrorInside { get; }         // exchange.mirror-inside: mirrored faces of a shell whose outside can't be told, left as the BREP data holds them, or a solid read inside out as its mirror was allowed for (warning, decisions 3659, 79201)
}

public sealed class BrepBudget                                  // what several BREP reads may make and walk together (decision 2688)
{
    public BrepBudget(long placementItems, long walkSteps, long subShapes);
    public long PlacementItems { get; }  public long WalkSteps { get; }  public long SubShapes { get; }   // left
    public long PlacementItemsUsed { get; }  public long WalkStepsUsed { get; }  public long SubShapesUsed { get; }
    public BrepCountKind? Exceeded { get; }                         // the allowance that refused the last read, if the budget did
}

public enum BrepCountKind { PlacementItems, WalkSteps, SubShapes }

public sealed record ModelNode
{
    public string? Name { get; init; }
    public ColorRgba? Color { get; init; }                     // null: inherit the parent's
    public Transform3D Placement { get; init; } = Transform3D.Identity;   // relative to the parent
    public Shape? Shape { get; init; }                         // a part; null for an assembly or a mesh
    public TriangleMesh? Mesh { get; init; }                   // a part of triangles (decision 2812); null for an assembly or a shape
    public ImmutableArray<ModelNode> Children { get; init; } = [];
    public static ModelNode Part(Shape shape, string? name = null, ColorRgba? color = null);
    public static ModelNode Part(TriangleMesh mesh, string? name = null, ColorRgba? color = null);
    public static ModelNode Assembly(IEnumerable<ModelNode> children, string? name = null, Transform3D? placement = null);
    public Result<Shape> ToShape();                             // the parts placed, as one compound (decision 3008)
}

public readonly record struct ColorRgba(float R, float G, float B, float A = 1)     // linear RGB, as OCCT keeps colours
{
    public static ColorRgba FromSrgb(double r, double g, double b, double a = 1);
    public (double R, double G, double B, double A) ToSrgb();
}

public sealed record ReadLimits                                 // hostile input: refuse rather than allocate
{
    public static ReadLimits Default { get; } = new();
    public long MaxBytes { get; init; } = 1L << 30;
    public int MaxEntities { get; init; } = 20_000_000;   public int MaxDepth { get; init; } = 1_000;
    public long MaxTriangles { get; init; } = 50_000_000;       // a glTF mesh's at each place it stands (decision 3679)
    public int MaxNodes { get; init; } = 1_000_000;
    public long MaxExpandedShapes { get; init; } = 2_000_000;   // STEP, and BREP's scaled root: sub-shapes copied for a scale (decisions 2887, 2695)
    public long MaxPlacementItems { get; init; } = 2_000_000;   // BREP: items its table of placements makes (decision 2693)
    public long MaxWalkSteps { get; init; } = 200_000_000;      // BREP: steps of walks its listings make long (decision 2694)
    public long MaxSubShapes { get; init; } = 10_000_000;       // BREP: sub-shapes its table of shapes lists (decision 2687)
}

public sealed record StepReadOptions { public ReadLimits Limits { get; init; } = ReadLimits.Default; public bool Heal { get; init; } = true;
                                       public bool ProductNames { get; init; } = true; public bool ExternalReferences { get; init; } }
public sealed record StepWriteOptions { public LengthUnit Unit { get; init; } = LengthUnit.Millimeter; public bool WritePcurves { get; init; } = true;
                                        public StepUncertainty Precision { get; init; } = StepUncertainty.Average; public string Timestamp { get; init; } = FixedTimestamp; // "2000-01-01T00:00:00"; not null
                                        public StepSchema Schema { get; init; } = StepSchema.Ap214; public bool CleanDuplicates { get; init; } }
public sealed record GltfWriteOptions { public bool Binary { get; init; } = true; public LengthUnit Unit { get; init; } = LengthUnit.Millimeter;
                                        public double Tolerance { get; init; } = 1e-3; public double Angle { get; init; } = 0.5;
                                        public string? Producer { get; init; } = "Kerf"; }
// StlWriteOptions (Ascii), ThreeMfWriteOptions (Unit, FileUnit), ObjWriteOptions (Scale, YUp, Normals): the same
// Tolerance, Angle and Producer; StepWriteOptions has FileUnit too
```

- **Readers take streams, limits and cancellation**, as build123d.NET's `Importers` and Bento's `CAD_IO_` functions do
  today; a malformed or over-limit file is a failed `Result` with `exchange.malformed`, `exchange.limit-exceeded`
  (with which limit), `exchange.unsupported-schema`; skipped entities are warnings (`exchange.entity-skipped`) with
  their STEP ids in the message (made since decision 2308: entities whose data failed its checks, an unresolved
  reference among them, or whose translation failed; the first eight ids and the first failure's text; and, where nothing
  else was read, that the model is empty, decision 2315). A STEP read that gives no shape at all, no face, edge or
  vertex, from data that parsed fails with `exchange.nothing-done` (`ExchangeDiagnostics.NothingDone`), saying why: no product or shape
  representation, every entity of a type the reader doesn't support, or every root giving nothing, how many and of what
  kinds; the warnings come with it (decision 3001). A read that gives some shapes succeeds with its warnings. Faces the STEP reader may have read wrongly are checked
  (decision 2314): those the healing reported on, those with a vertex off its edge's curve by more than the file's
  uncertainty and those bounded by two edges or fewer, slivers (decision 2427), as `Validate` checks a face; an invalid one is a warning (`exchange.invalid-face`) with how many faces and
  the STEP ids of the faces they were read from, on a read that still succeeds. `ExchangeDiagnostics.InvalidFace` and
  `ExchangeDiagnostics.EntitySkipped` are the two warnings' codes. Assemblies nest at most `ModelNode.MaxNesting`, 64 levels, in a file or in code (decision 1854).
  A STEP read is bounded by what the data makes it do, not only by its size (Swarf's request 70): its model's nodes,
  each shared assembly or part counted at every place it is placed, are counted before any is built and refused past
  `MaxNodes` (decision 2888), and the sub-shapes it copies to give a mapped item or a placement a scale are counted
  before each copy and refused past `MaxExpandedShapes` (decision 2887), each with the `count` and the `limit`; so data
  of a few kilobytes that places a shared assembly in a shared assembly many deep is refused in a fraction of a second.
  Data that passes Kerf's own guards on a shape during the read (a compound whose walk would visit more than 100,000,000
  shapes, compounds nested more than 64 deep) is refused whole the same way, with what was counted and the limit, which
  no option raises (decision 2892); never read in part.
  A model read holds one node for a shared assembly or part, in every place it is placed, and roots given one shared
  representation read it once (decision 2891). Cancel is heard throughout the read: within 25 ms at nearly
  every point measured, 0.21 s at worst (decision 2890). An attribute record of damaged data (a colour, a name, a validation
  property, a layer) whose references are missing or of the wrong kind is passed over and named in
  `exchange.entity-skipped`; a fault of the reader's own is `kerf.engine-fault`, never an exception (decision 2889).
  A BREP read is bounded the same way (Swarf's request 70, decisions 2693 to 2699): the items its table of placements
  makes, past `MaxPlacementItems`; the steps of its walks that the data's listings make long (the check of every
  sub-shape's placement for a scale, each curve of an edge compared as another is added, the finishing of every
  version-1 face), past `MaxTraversalSteps`; and the copy that makes a scaled root's scale part of the geometry, past
  `MaxExpandedShapes`; each counted before the work, refused with `exchange.limit-exceeded`, the `count` and the
  `limit`. Cancel is heard throughout. A placement that isn't rigid (a shear, a scale that differs along its axes), which
  OCCT squares up without a word, is refused, `exchange.malformed` with its number as `placement` and how far it departs
  from a turn as `departure`; a turn written to ten or more significant digits reads alike at the root and below it,
  squared up to the turn, as is a uniform scale within 1e-9 of one, which can't be told from such a turn (a point moves
  by at most 1e-9 of its distance from the placement's origin). Each placement item made, composed or inverted is
  counted by its power's bits, as composing it works out its transformation to its power a round for each bit, so
  `MaxTraversalSteps` bounds the time alike whatever the powers; an item's power past the 2,147,483,647 either way it holds,
  which OCCT wraps without a word, is `exchange.malformed` with `power` (and `placement` where the table makes it)
  (decision 2699). A root scaled past what the geometry holds is `exchange.malformed`, never an exception.
  The sub-shapes its table of shapes lists, each built as it is read, are counted as they are read, in every entry,
  used or not, and refused past `MaxSubShapes` (decision 2687); Cancel is heard within one entry of the table (decision
  2689). Reads sharing a `BrepBudget` are bounded together by what is left of its placement items, walk steps and
  sub-shapes, each charged what it counted, which the budget reports; a read refused by the budget rather than its own
  limits says so, with what was left as its `limit`, and the budget's `Exceeded` names the allowance (decision 2688). A
  root placed with a scale is made part of the geometry with the warning `exchange.root-scaled` and its `scale`, which
  the refusal of its copy past `MaxExpandedShapes` gives too (decision 2691). Nothing is written to the console: a line
  OCCT's reader prints ("Not a TShape table") is given in the failure (decision 2690).
- **Writers take the mesh or tree they write.** Each mesh writer (STL, 3MF, OBJ, glTF) takes a `TriangleMesh`
  (meshing.md, decision 2812), as a part of a `ModelNode` (or, for STL, alone), and writes it as it is: its triangles in
  its order on its points in its order, each to the format's precision, so the bytes written are the mesh a caller
  checked, and an imported mesh is written exactly, without meshing a face of it. A shape's mesh is written as
  `ShapeMesh.ToTriangleMesh()` gives it, its triangles on its shared points. A part given as a shape is meshed to `Tolerance`, the most a facet may stand off the surface, a
  distance in the shapes' unit, and `Angle`, in radians: one meaning (decision 2705; before 0.10 the options held a
  `MeshOptions`, which could be relative to each edge's size). A shape is meshed as drawn and placed last (decision
  2704). A closed solid's mesh is written closed: every point the same numbers in every face meeting it, and 3MF and OBJ
  write a vertex per point of the part, so they are closed by their indices too; glTF keeps a face's normals apart from
  its neighbours' and gives a point's copies one position; STL writes each point's numbers. `Stl.Write` is Kerf's own
  (decision 2704): binary, or ASCII with LF line ends, each number in single precision. glTF writes a mesh part as one
  primitive on its points, so its normals are shared where its triangles share a point (a shape's faces keep theirs
  apart: give the writer the shape).
- **The writer's mark** (decision 2706): `Producer`, "Kerf" by default, null for none, is the binary STL's header
  (never beginning "solid") or the name after `solid`, 3MF's `Application` metadata, glTF's `asset.generator` and OBJ's
  first comment. A 3MF of several bodies is `ThreeMf.Write(items)`, each node a build item and an object named by its
  name; a mesh's object is at no transform. 3MF numbers are written in single precision (as every reader keeps them),
  the shortest that reads back the same, and never with an exponent.
- **Units** in the API are explicit (`LengthUnit`): shapes are in millimetres unless a reader's options say otherwise.
  A writer's `Unit` is the shapes'; STEP's and 3MF's `FileUnit` is the unit the file is written in, the numbers
  converted to it (decision 2707). A model read from STEP names the units its parts' geometry declares
  (`ModelNode.FileUnits`), and warns of a part with none (`exchange.unit-missing`, naming it, read as millimetres) or of
  several units (`exchange.units-mixed`).
- **Grown tolerances are said** (decision 3380): a STEP read whose edges or vertices came out with tolerances above
  the read's largest (1 mm), as where the data's edges lie that far off its surfaces, warns `exchange.tolerance-grown`,
  naming the parts and the largest tolerance. Kerf's own writer writes a turned or extruded face's surface over the
  whole face, past its basis curve's trim where the face reaches past it (decision 3379, Swarf's request 67).
- **STL is binary by its length** (decision 2708): data of 84 bytes and 50 for each triangle its header counts is read
  as binary, whatever its first bytes; otherwise its first bytes decide, as OCCT's. A corner that isn't a finite number
  is refused, `exchange.not-finite`, and one past 1e9 is `exchange.out-of-range`, each with its `triangle` value, the
  first such triangle from 1.
- **STL that can't be read is refused, never read in part** (decision 2813). OCCT's reader stopped at a line of text it
  couldn't read, or at binary data ending before its count, and kept the triangles before it as a success. Kerf's fails
  with `exchange.malformed` and the `line` (text, from 1, as an editor counts lines, CR LF or LF) or the first missing
  `triangle` (binary): a vertex line must be `vertex` and three numbers, each followed by white space, so a word, a
  decimal comma (`1,5`), a unit (`10mm`) or a line cut short fails; a facet must have its `outer loop`, three vertices,
  `endloop` and `endfacet` (a fourth vertex, a polygon, fails rather than losing a corner); text ending inside a facet
  fails. Blank lines between facets are passed over. Text ending without `endsolid` after a whole facet is read, with
  the warning `exchange.unterminated` and its last `line`, as it may have been cut short there.
- **A triangle left out is said** (decision 2814). The reader joins corners whose numbers are equal into one point, so
  a triangle with two corners at one point has no area; it is left out, as OCCT did, but with the warning
  `exchange.triangles-dropped` (its first `triangle`, from 1 in the data's order, and the `count`; the message names
  the first ten). A triangle with three corners in a line is kept: it holds the mesh closed through those points. glTF's
  reader says the same of a triangle with two corners at one node.
- **No writer writes what Kerf wouldn't read back** (decision 2816): a coordinate further than `Stl.MaxCoordinate` (1e9)
  from the origin, in the file's unit, fails the write with `exchange.out-of-range`, its `point` and `limit`. A part
  whose box isn't known (a damaged face, whose box is the whole space) is judged by its mesh, as STL judges every part
  (decision 2682), and written where it fits, with the box's reason (`measurement.box-fallback`, naming the part); a part
  that can't be meshed fails with its meshing's error. Every mesh writer says a part's faces not meshed
  (`mesh.faces-not-meshed`, naming the faces), whether or not a step of the mesher said so (decision 2742), so
  a file missing a face is never written in silence; a part none of whose faces is meshed fails the write with
  `mesh.failed`, as `Mesh` does, rather than being written as nothing. A part with no faces (a line, an edge, a wire)
  puts nothing in a mesh file, as Kerf's mesh writers write only faces' triangles (glTF and OBJ could hold lines), and is
  said with the warning `exchange.part-not-written`, naming it (decision 2743); STL, with nothing at all to write, still
  refuses (`exchange.write-failed`). A writer that stops at a part keeps the warnings it had already collected for the
  parts before it (decision 2744).
- **What the readers pass over is said** (decision 2816): bytes after a binary STL's counted triangles that aren't
  another binary file (`exchange.trailing-data`, its `bytes`; a count one short leaves 50), a glTF primitive of points
  or lines (`exchange.primitive-skipped`, its `mesh` and `primitive`), a glTF extension of the looks only
  (`exchange.extension-ignored`), and what changes a glTF model's shapes and isn't read: copies placed by
  `EXT_mesh_gpu_instancing`, skins, morph targets in use, hidden nodes and extensions Kerf doesn't know
  (`exchange.content-skipped`, its `count`; decision 3679). `-0` and `0` are one point; a Ctrl-Z after `endsolid` ends the text.
- **A unit without a name** (decision 2815): a STEP length unit converted from another but named `''` is a unit, its
  lengths converted by its factor, rightly: `FileUnits` holds it as `""`, and the read warns `exchange.unit-unnamed`
  (`ExchangeDiagnostics.UnitUnnamed`), one for each size of such a unit, naming its parts, with the size as `millimetres`, not
  `exchange.unit-missing`.

## Async reading and writing

*Unit 14G, decision 2061.* Each reader and writer has an async form, `ReadAsync` or `WriteAsync`, with the same
parameters and a `CancellationToken`, returning a `Task<Result<…>>` or `Task<Result>`:

```csharp
public static Task<Result<ModelNode>> ReadAsync(Stream stream, StepReadOptions? options = null, IProgress<double>? progress = null, CancellationToken cancellationToken = default);   // Step
public static Task<Result<ModelNode>> ReadAsync(string path, …);                                                // Step: the file opened before the task
public static Task<Result> WriteAsync(ModelNode model, Stream stream, StepWriteOptions? options = null, …);    // Step, Gltf, ThreeMf, Obj (two streams)
public static Task<Result<Shape>> ReadAsync(Stream stream, ReadLimits? limits = null, CancellationToken cancellationToken = default);   // Brep
public static Task<Result<Shape>> ReadAsync(Stream stream, ReadLimits? limits, BrepBudget? budget, CancellationToken cancellationToken = default);   // Brep
public static Task<Result> WriteAsync(Shape shape, Stream stream, BrepWriteOptions? options = null, CancellationToken cancellationToken = default);
public static Task<Result<TriangleMesh>> ReadAsync(Stream stream, StlReadOptions? options = null, …);           // Stl; Gltf's gives a ModelNode
```

- **Only the I/O is asynchronous.** A reader reads the stream from its position into memory (in chunks, at most the
  limit's `MaxBytes` and one byte more, so data past the limit is refused with the synchronous form's diagnostic), then
  parses it synchronously on the thread the read finished on. A writer builds its output in memory synchronously, on
  the calling thread before the task is returned, then writes it and flushes the stream. Parsing and building are CPU
  work: wrapped in a task they would hide their cost and take the choice of threads from the caller (decision 2046).
- **The same results:** the same values, diagnostics and bytes as the synchronous forms (STEP's time of writing aside),
  checked by tests through a stream that refuses synchronous reads and writes. A writer that fails writes nothing.
- **The cost is memory:** the file's bytes, held while it's parsed (STEP's synchronous reader parses as it reads) or
  before it's written. Measured on the largest STEP file of OCCT's dataset (`bug30790.step`, 22.4 MB; three runs of each
  form, a process each, on a loaded machine): reading allocates 2,338 to 2,347 MB where the synchronous form allocates
  2,316 to 2,325 MB, 22 to 26 MB more; writing its model back (31.1 MB) allocates 537 to 541 MB against 506 to 512 MB.
  The peak heap and working set vary by more than that from run to run (sampled peaks of 280 to 410 MB either way),
  so no difference shows in them.
- **Arguments are checked before the task:** a null argument, and for `Step.ReadAsync(path)` a missing file, throw at
  once, as the synchronous forms do; cancellation cancels the task. `Step.ReadAsync(path)` with
  `ReadExternalReferences` reads the files the data refers to synchronously, while it is translated.
- Fonts (`Font.ReadAsync`, `ReadCollectionAsync`) and drawings (`Svg.WriteAsync`, `Png.WriteAsync`) work the same way:
  fonts.md, drawing.md.

## Examples

```csharp
var read = Step.Read(stream, new StepReadOptions { Limits = ReadLimits.Default with { MaxBytes = 200 << 20 } },
                     cancellationToken: cancel);
if (!read.IsSuccess) return CellError.Value(read.Error!.Message);    // Bento's #VALUE!
Shape everything = read.Value.ToShape().Value;
```

```csharp
var model = ModelNode.Assembly([ModelNode.Part(body, "Body", ColorRgba.FromSrgb(0.9, 0.7, 0.1)),
                                ModelNode.Part(lid, "Lid")], name: "Box");
Step.Write(model, file, new StepWriteOptions { Unit = LengthUnit.Millimeter }).GetValueOrThrow();
```

```csharp
Stl.Write(part.Mesh(new MeshOptions { LinearDeflection = 1e-3 }).Value.ToTriangleMesh()!, stream, new StlWriteOptions { Producer = "Written by my app" });
```

```csharp
TriangleMesh scanned = Stl.Read(stream).Value;    // the triangles, as the file holds them
Face face = scanned.ToFace();                     // one face holding them, to model with
```

```csharp
Brep.Write(shape, stream, new BrepWriteOptions { WithTriangles = false });
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `STEPControl_Reader` (`ReadStream`, `TransferRoots`, `OneShape`), `IFSelect_ReturnStatus` | `Step.Read` → `Result<ModelNode>` |
| `STEPCAFControl_Reader` with `XdeDoc_Document` (names, colours, assemblies) | `Step.Read` → `ModelNode` |
| `STEPControl_Writer`, `STEPCAFControl_Writer`, `STEPControl_StepModelType`, `Interface_Static` settings | `Step.Write` with `StepWriteOptions` |
| `StepFile_ReadLimits` | `ReadLimits` (one record for all readers) |
| `StlAPI_Writer`, `RWStl.ReadStream` | `Stl.Write(TriangleMesh)` (Kerf's own writer since 0.10), `Stl.Read` |
| `RWGltf_CafWriter`, `RWGltf_CafReader` | `Gltf.Write`, `Gltf.Read` |
| `RW3mf_…Writer` | `ThreeMf.Write` |
| `RWObj_CafReader` | `Obj.Read` |
| `BRepTools.Write/Read`, `BinTools.Write/Read` | `Brep.Write`, `Brep.Read` |
| `Quantity_Color`, `Quantity_ColorRGBA`, `Quantity_TypeOfColor` | `ColorRgba` |
| `XdeDoc_LengthUnit`, `UnitsMethods` | `LengthUnit` |
| build123d.NET's `ExchangeNode`, `ExchangeReadLimits`, `StepWriteSettings`, `Extras.ReadStl/WriteGltf…` | `ModelNode`, `ReadLimits`, `StepWriteOptions`, the format classes |

**Disappears from public:** the whole STEP entity model (`StepBasic_…` to `StepVisual_…`, about 1,300 classes), the
`Interface`/`Transfer`/`IFSelect` framework, `XSControl_WorkSession`, `XdeDoc`'s label API, `Interface_Static`'s
string-keyed settings, `Message_ProgressRange`.

## Open points

- `ModelNode` covers parts, assemblies, names, colours and placements, which is all the modelling layer and Bento use.
  Layers, materials, PMI and validation properties stay in the engine's document until someone needs them.
- IGES isn't ported; nothing here names it.
- Whether `Step.Read(path)` belongs in the kernel (file access, external references) or only streams, with the
  modelling layer resolving files. Proposed: both, since external references need a base folder.
