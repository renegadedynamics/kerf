# API review: healing

*Unit 10D, draft. Namespace `Kerf.Healing`, in ModelingAlgorithms. Engine: `Kerf.Engine.Healing` (ShapeFix,
ShapeAnalysis, ShapeUpgrade, ShapeCustom, ShapeBuild, ShapeConstruct, ShapeExtend, ShapeProcess, BRepCheck, Sewing).*

## Main types

New: `HealingOperations`, `FixOptions`, `SewOptions`, `SimplifyOptions`, `BSplineConversionOptions`, `ValidationReport`,
`ShapeProblem`, `ResultChecks`, `GeneralCheck`, `CheckOutcome`.

```csharp
public static class HealingOperations   // extension members on Shape
{
    public static ValidationReport Validate(Shape shape, ValidationOptions? options = null);      // BRepCheck_Analyzer
    public static Result<ShapeWithHistory<Shape>> Fix(Shape shape, FixOptions? options = null,                 // ShapeFix_Shape
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    public static Result<ShapeWithHistory<Shape>> Sew(IEnumerable<Shape> shapes, SewOptions? options = null, …);    // BRepBuilderAPI_Sewing
    public static Result<ShapeWithHistory<Shape>> Simplify(Shape shape, SimplifyOptions? options = null);           // ShapeUpgrade_UnifySameDomain
    public static Result<ShapeWithHistory<Solid>> MakeSolid(Shell shell);                                     // ShapeFix_Solid.SolidFromShell
    public static Result<ShapeWithHistory<Shape>> FixWireframe(Shape shape, double tolerance);               // ShapeFix_Wireframe: gaps, small edges
    public static Result<ImmutableArray<Wire>> ConnectEdges(IEnumerable<Edge> edges, double tolerance, bool shared = false);  // ShapeAnalysis_FreeBounds
    public static Result<ImmutableArray<Wire>> OpenBoundaries(Shape shellOrFaces, double tolerance);  // open edges of a shell
    public static Result<ShapeWithHistory<Shape>> ConvertToBSpline(Shape shape, BSplineConversionOptions? options = null);  // ShapeCustom
    public static Result<ShapeWithHistory<Shape>> RaiseTolerances(Shape shape, IEnumerable<(Shape Part, double Tolerance)> raises);  // BRep_Builder::UpdateEdge, UpdateVertex, UpdateFace
    public static Result<ShapeWithHistory<Shape>> MarkSmoothEdges(Shape shape, Angle? tolerance = null);  // BRepLib::EncodeRegularity
}

public sealed record ValidationReport
{
    public bool IsValid { get; init; }
    public ImmutableArray<ShapeProblem> Problems { get; init; }       // each: the sub-shape, a code, a message
}

public sealed record FixOptions
{
    public static FixOptions Default { get; } = new();
    public double Precision { get; init; } = 1e-7;
    public double MaxTolerance { get; init; } = 1.0;
    public bool FixSolids { get; init; } = true;  public bool FixShells { get; init; } = true;
    public bool FixFaces { get; init; } = true;   public bool FixWires { get; init; } = true;
    public bool FixSmallEdges { get; init; } = true;
}

public sealed record SimplifyOptions
{
    public bool Edges { get; init; } = true;  public bool Faces { get; init; } = true;
    public bool ConcatBSplines { get; init; } = true;
    public double LinearTolerance { get; init; } = 1e-7;  public double AngularTolerance { get; init; } = 1e-12;
}
```

- **No copy before fixing.** The modelling layer copies a shape (`PrivateCopy(obj, copyGeometry: true)`) before
  `ShapeFix_Shape` today, because ShapeFix writes into its input; the public `Fix` never does (plan 2.4, unit 10H4).
- `Validate` returns a report, not a `Result`: an invalid shape is a finding, not a failed operation.
- **What `Fix` can't fix is a failure** (decision 1742): `kerf.invalid-result`, with the shapes left invalid, carrying what fixing
  did for `TryGetInvalid`, as it may be as good as the shape can be made. `FixOptions.CheckResult = false` leaves the check out.
- **`Simplify` never moves a boundary on spheres made turned or near-coincident** (decision 2823): where merging such faces changed a solid's volume (or, holding no solid,
  the faces' area) by more than the shape's largest tolerance and the linear tolerance over the faces merged, it fails
  `healing.simplify-failed`, with what it made for `TryGetInvalid`.
- **`RaiseTolerances` raises, never lowers** (decision 3712): each vertex, edge or face given takes the tolerance given
  where that is more than its own; an edge's vertices go up with it, and a face's edges and vertices with the face, so a
  vertex's tolerance stays at least its edges' and an edge's at least its faces'. It runs in a working overlay: the input
  is unchanged, the result shares every sub-shape that didn't change, and its history maps each one that did, and the
  faces and solids rebuilt above them. It is for a caller that has measured how far a part lies from where its tolerance
  says, and states it: Kerf.Modeling's sewing raises an edge it left off its faces (decision 3713). A larger tolerance
  is a wider fuzz: Booleans and checks treat anything within it of the part as touching it.
- **`SewOptions.RefitEdges` fits a loosely sewn edge again, closer** (decisions 95351 to 95354); it is off by default. The sewing fits
  one edge's curve on its face to the other's only within 1e-5, whatever tolerance is asked, so an arc sewn to a rational
  B-spline of the same arc can state up to 1e-5 though the two meet exactly. Turn it on where a sewn edge's tolerance came
  out above `Tolerance` and the edges given lie within that of each other. Edges that truly lie apart come out as without it.
  The vertices keep what the first fit gave them, which can be past `Tolerance` (up to 1.1e-5), as any sewn vertex's can; Kerf.Modeling warns of it after a second try.
  Sewing can take several times as long, so sew without it first. Kerf.Modeling's `Enclose`, `Sew` and `Openings` do this:
  they turn it on only for a second try, after refusing the first. Sewing looks for no crossings between faces, and the
  checks that do can miss one that lies wholly inside two faces.
- **`MarkSmoothEdges` marks, never unmarks** (decision 86406): an edge whose two faces run on into each other within the angle
  all along it (1e-12 radians by default, an extrusion's own) is marked smooth, as sweeps, ruled lofts and STEP files mark theirs. Drafts and fillets go on over such an
  edge, and drawings give it as `LineKind.Smooth`, or `Seam` between two pieces of one surface. That it is smooth all along is
  proved, span by span, not sampled, for planes, cylinders, cones, spheres, and B-spline faces whose edge runs along a line of
  their parameters, as a loft's do. An edge beside any other surface (a torus, say), or not proved, stays unmarked.
- **`ResultChecks.CheckResult(result, inputs)` makes the checks that suit any operation's result** (provisional decisions 88201 to 88205),
  of what the operation made against what it was given: outlines that close, tolerances not grown, faces of one solid that
  don't pass through each other. Each comes back as a `GeneralCheck`, passed, failed, undecided or not run, with how it was decided or why it wasn't, and
  the `Diagnostic` to report, an error only for a fault that is proved and the inputs didn't have. `AlreadyInInput` is true of one they had at that very place. The kernel's operations don't make them; Kerf.Modeling
  does, on everything its operations give.
- **Diagnostics:** `kerf.invalid-result`, `kerf.outline-open`, `kerf.tolerance-grown`, `kerf.faces-cross`, `kerf.crossing-undecided`, `healing.sewing-failed`, `healing.simplify-failed`,
  `healing.shell-not-closed`; `ShapeProblem` codes from `BRepCheck_Status` by name (`check.not-closed`,
  `check.self-intersecting-wire`, `check.bad-orientation`…).

## Examples

```csharp
var report = shape.Validate();
if (!report.IsValid) shape = shape.Fix().Value;
```

```csharp
foreach (var check in ResultChecks.CheckResult(result, [part, tool]))
    if (check.Diagnostic is { } said) Console.WriteLine(said);
```

```csharp
Shape shell = HealingOperations.Sew(faces, new SewOptions { Tolerance = 1e-4 }).Value;
Solid closed = HealingOperations.MakeSolid((Shell)shell).Value;
```

```csharp
var options = new SewOptions { Tolerance = 1e-6 };
Shape sewn = HealingOperations.Sew(faces, options).Value.Shape;
if (sewn.AllEdges().Any(e => e.Tolerance > options.Tolerance))
    sewn = HealingOperations.Sew(faces, options with { RefitEdges = true }).Value.Shape;
```

```csharp
Shape tidy = part.Simplify(new SimplifyOptions { ConcatBSplines = false }).Value;
```

```csharp
var wires = HealingOperations.ConnectEdges(looseEdges, tolerance: 1e-3).Value;
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `BRepCheck_Analyzer(shape).IsValid()`, `Result(sub)`, `BRepCheck_Status` | `Validate` → `ValidationReport` |
| `new ShapeFix_Shape(copy)`, `SetPrecision`, `SetMaxTolerance`, `FixSolidMode()`… `Perform()`, `Shape()` | `Fix` with `FixOptions` |
| `ShapeFix_Face`, `ShapeFix_Solid`, `ShapeFix_Wireframe` | `FixOptions`, `MakeSolid`, `FixWireframe` |
| `BRepBuilderAPI_Sewing` (`Add`, `Perform`, `SewedShape`) | `Sew` |
| `ShapeUpgrade_UnifySameDomain(shape, edges, faces, concat)`, `Build()`, `History()` | `Simplify`; history in `ShapeWithHistory` |
| `ShapeAnalysis_FreeBounds.ConnectEdgesToWires`, `GetOpenWires` | `ConnectEdges`, `OpenBoundaries` |
| `ShapeAnalysis_Shell`, `ShapeAnalysis_Edge` | `Validate`'s report |
| `ShapeAnalysis_Surface.ValueOfUV` | `FaceSurface.Parameters` (topology.md) |
| `ShapeCustom.BSplineRestriction`, `ShapeCustom_RestrictionParameters` | `ConvertToBSpline`, `BSplineConversionOptions` |
| `ShapeBuild_ReShape`, `BRepTools_ReShape` | Engine (the working overlay of plan 2.4); `ShapeHistory` outside |

**Disappears:** `ShapeExtend_Status` and the `Status(…)` queries, `ShapeFix_Root`, `ShapeProcess` and its operator
registry (engine: data exchange's healing sequence), `Message_Msg` texts.

## Open points

- `ShapeProcess` (the configurable sequence STEP's reader runs) has no public face; `StepReadOptions.Heal` turns it on
  or off. A public sequence API can wait for a user.
