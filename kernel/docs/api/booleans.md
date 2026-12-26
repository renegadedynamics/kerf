# API review: Booleans

*Unit 10D, draft; unit 10L2 implemented it (README.md, section 11, has what differs and what is left). Namespace `Kerf.Booleans`, in ModelingAlgorithms. Engine: `Kerf.Engine.Booleans` (BOPAlgo, BOPDS,
BOPTools, BRepAlgoAPI) and `Kerf.Engine.Booleans.Legacy` (TopOpeBRep*, the old Booleans that fillets still use).*

## Main types

New: `BooleanOperations`, `BooleanOptions`, `CoincidentFaces` (Off, Shift, Full), `SplitOptions`.

```csharp
public static class BooleanOperations   // each also an extension member: a.Fuse(b), a.Cut(b), a.Intersect(b)
{
    public static Result<ShapeWithHistory<Shape>> Fuse(Shape a, Shape b, BooleanOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    public static Result<ShapeWithHistory<Shape>> Fuse(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null, …);
    public static Result<ShapeWithHistory<Shape>> FuseAll(IReadOnlyList<Shape> shapes, BooleanOptions? options = null, …);  // n-ary, one operation
    public static Result<ShapeWithHistory<Shape>> Cut(Shape a, Shape b, …);       public static Result<ShapeWithHistory<Shape>> Cut(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, …);
    public static Result<ShapeWithHistory<Shape>> Intersect(Shape a, Shape b, …); public static Result<ShapeWithHistory<Shape>> Intersect(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, …);
    public static Result<ShapeWithHistory<Shape>> Section(Shape a, Shape b, BooleanOptions? options = null, …);   // edges and vertices
    public static Result<SectionCurves> SectionCurves(Face first, Face second, BooleanOptions? options = null, CancellationToken cancellationToken = default);
        // the section of two faces as geometry: curves with their curves on both faces, and touch points (decision 3636)
    public static Result<ShapeWithHistory<Shape>> Split(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, SplitOptions? options = null, …);
    public static Result<ShapeWithHistory<Shape>> Partition(IReadOnlyList<Shape> shapes, BooleanOptions? options = null, …);  // General Fuse
}

public sealed class SectionCurves { public ImmutableArray<SectionPiece> Curves { get; } public ImmutableArray<SectionTouch> Touches { get; } }
public sealed record SectionPiece(Curve3D Curve, Interval Range, Curve2D OnFirst, Curve2D OnSecond, double Tolerance);
public readonly record struct SectionTouch(Point3D Point, Point2D OnFirst, Point2D OnSecond);

public sealed record BooleanOptions
{
    public static BooleanOptions Default { get; } = new();
    public double FuzzyValue { get; init; }                  // 0: exact; OCCT's SetFuzzyValue
    public CoincidentFaces Glue { get; init; } = CoincidentFaces.None;      // shapes known to touch only by coinciding faces
    public bool Parallel { get; init; } = true;
    public bool CheckInverted { get; init; } = true;
    public bool UseObb { get; init; }
    public bool Simplify { get; init; } = true;              // unify same-domain faces and edges after (SimplifyResult);
                                                             // its history is composed into the result's; not for Split,
                                                             // Partition or Section, whose pieces it would join (decision 2473)
    public bool ApproximateSection { get; init; } = true;    // Section only (decision 1836)
    public bool? ParallelVolumes { get; init; }              // the volume check's integration on several threads; null: the scope's
}
```

- **Parallel volumes** (decision 2092): `ParallelVolumes = true` integrates the volumes the check measures, where one has
  16 faces or more to integrate, on the thread pool, summed in the faces' order, so the verdict and every figure are the
  same to the bit as off; `false` keeps them on the calling thread; null, the default, follows the scope
  `ParallelVolumes.Use()` (namespace `Kerf`), which is off unless opened. For one large part on a processor that's otherwise
  idle; parts already built side by side pay processor time and waits for it. `MassOptions.ParallelVolumes` is the same
  for the mass properties.

- **Shared check work** (decisions 3124 to 3126): `using (BooleanChecks.Use()) { … }` (namespace
  `Kerf.Booleans`) lets the checks of Booleans' results made inside it hand each other the work they built for each face
  (its intersector, polyhedron and boxes, its 2D classifier), so a face checked again isn't built again. It changes speed
  only, never results: every verdict, warning, error and figure is the same, to the bit, with or without it. Each checked
  Boolean, `RetryWithVolumeCheck`, `RetryWithSpheresTurned` and every `Kerf.Modeling` operation already opens one of its own,
  so a Boolean made again or checked twice within one call gains without it; a scope opened inside another is part of it.
  A caller may open one round a whole rebuild (a model's recompute, a script's run), so that consecutive operations on the
  same part hand on their checks' work too. Like `ParallelVolumes.Use()` and `Cancellation.Use(token)`, it flows into tasks
  and parallel loops started inside it, `await Task.Run(…)` included, and ends everywhere when disposed, on whichever thread
  that runs; checks running at once in its tasks each take a face's work alone. Open it with `using`, round one rebuild,
  and never hold it open between rebuilds or for a document's life: between checks it keeps the last clean check's work
  alive with the faces it was made for (about 6 MB, measured after building the shaft gauge's 57 Booleans in one scope),
  and a scope never disposed has no finalizer to end it, so it stays in force on its flow and in the tasks started from it.

- **Non-destructive always:** OCCT's `SetNonDestructive(false)` let the algorithm change its inputs' tolerances; the
  public API never does (plan 2.4). Until 10H2 the engine keeps its copy at entry for this.
- **Diagnostics** from BOPAlgo's alerts: `boolean.self-interference` (with the shapes), `boolean.too-small-edge`,
  `boolean.not-valid-input`, `boolean.unsupported-type`, `boolean.empty-result` (a warning), `boolean.failed`.
  Warnings from a successful run (OCCT's warning alerts) stay on the result.

- **A result proved wrong fails** with `kerf.invalid-result`, carrying the shape, under the same `CheckResult` as the validity check (decisions 1860 to 1868), for Fuse, Cut and Common of solids:

| Operation | Must hold, with A, B and R the volumes |
|---|---|
| Common | R ≤ min(A, B). If it's empty, no two points may lie well inside both |
| Cut | A − B ≤ R ≤ A. If it removed nothing, no two points may lie well inside both and still in R |
| Fuse | max(A, B) ≤ R ≤ A + B |
| Any | No solid of the result inside out |
| Any, inputs of one solid each | Each input's faces lie where the other input puts them. Outside the other: on a fuse's boundary, outside a common, and for a cut on its boundary if they're the object's, outside it if they're the tool's. Inside the other: inside a fuse, on a common's boundary, and for a cut outside it if they're the object's, on its boundary if they're the tool's. No two points of a 2 by 2 grid on each face may say otherwise (decisions 2348, 2351) |

  A result proved wrong is first made again with its inputs' spheres turned, where a pole of one lies on the other inputs within ten times their tolerances: each such face remade on its sphere turned, the same solid, its poles and seam away from where the inputs cross (warning `boolean.retried-with-spheres-turned`; decision 2820). A result that passed but whose tolerance grew over such a pole, an exact edge's or a vertex's past ten times its inputs' (an approximated edge's past 300 times), is made again so too; any other result that passed is returned as made. A result made so is kept only if it's valid, checked right against the inputs as given, its edges not grown so and its vertices no more than twice the first attempt's (and a hundred-thousandth of its size), and its volume what a second Boolean of the turned inputs gives. Its spherical faces lie on the turned spheres, so its seams and poles move: an edge on them may come back split where a new seam crosses it, and the old seams and poles are removed in the history. Then with its inputs the other way round (warning `boolean.retried-with-inputs-swapped`; decision 1937), then with a fuzzy value of ten times the inputs' largest tolerance, and then of a thousand times it while that's no more than a hundred-thousandth of the largest input's size (warning `boolean.retried-with-fuzzy-tolerance`, naming it; decisions 2103 and 2117), and then with each crossing near a vertex given a vertex of its own, where OCCT grows the one vertex over them, kept where two ways of doing that agree in volume and area (warning `boolean.retried-with-separate-crossing-vertices`; decision 2364). Then with spheres turned whose poles only come near the other inputs (decision 86703); then, a cut or fuse of several tools, with half of them and then the rest on what that made, each part checked and made again its own ways (warning `boolean.retried-one-after-another`; decision 87402); and last with the seams of the inputs' curved faces moved to where they lie furthest from the other inputs' boundary (warning `boolean.retried-with-seams-turned`; decision 87401), kept, as those spheres are, only if points in both inputs prove it right, and with no edge or vertex looser than a thousandth of the smallest input's size. A Boolean whose solids couldn't be built, or that met a point it couldn't place though its inputs are valid, is made again the same ways (decision 87405). A result that passed with an edge's or a vertex's tolerance grown past 300 times its inputs' and a thousandth of its size is made again with its poles and seams moved too, and that one given where it is proved right without the growth; where none is, and points clear of the inputs' faces say the result is wrong, it is refused (`kerf.invalid-result`; decision 87403). An invalid result is made again the same ways (decision 2366). A retry is kept only if it's valid and passes every check the first had, judged by the inputs' tolerances, never by one the retry grew or its fuzzy value (a result of the whole first input made with a fuzzy value as large as the inputs' offset was passed; decision 2822); otherwise the first failure stands. A result that says one input lies inside the other, or that they barely overlap, is tested by the inputs' tolerance where each point is, and for near-coincident inputs on a finer grid; a result whose edges' tolerance the Boolean grew past 300 times its inputs' and a tenth of its size (without tolerance) is refused (decisions 2821, 2822). The simplification only tidies: where merging faces on spheres made turned, or near-coincident with another of its spheres, would move the boundary of a valid result (its volume changed by more than the inputs' tolerance over the faces it merged), the result is returned as made, with the warning `boolean.not-simplified` (decision 2823). An empty common, or a cut that removed nothing, is looked for at a grid of points in the boxes' overlap and at points just inside the inputs' faces (decision 2104).

  Each with a margin of a ten-thousandth of the larger input, and more for large tolerances or a fuzzy value. Nothing is said where anything isn't a solid (faces, shells, half-spaces), for an input that isn't valid, or about Split, Partition and Section. `BooleanVolumes.Check(rule, arguments, tools, result, fuzzyValue)` is the check itself, for a caller that runs one with `CheckResult = false` and tidies after, as `Kerf.Modeling` does. `BooleanOperations.RetryWithVolumeCheck(rule, arguments, tools, options)` makes again, in the same ways, a result such a caller proved wrong: the first that passes, with its warning, or `boolean.failed`. `BooleanOperations.RetryWithSpheresTurned(rule, arguments, tools, result, options)` makes again with the spheres turned a result such a caller checked right whose tolerance grew over a pole, or gives null.

  A result whose faces' boundaries are open in their parameters inside a vertex's tolerance, where its inputs' aren't, is made again with each crossing near a vertex held apart, up to four ways, each checked as the first was, and the first of them with no gaps its inputs hadn't and the first's volume and area to 1e-6 is kept (decisions 2257, 2276, 2288 and 2291). Either way the result says so with the warning `boolean.made-again-closed` (`BooleanDiagnostics.MadeAgainClosed`; decision 3022), which counts the gaps and says whether one of those ways closed them, as this is slow: a face crossed almost tangentially, as a thin feature grazing a curved face, is the usual cause. Its values say the same for a program (decision 3088): `exact`, 1 where one of those ways is the result and its faces have no gap at all, and 0 otherwise (the first stands, or gaps remain, which a count can't tell from the inputs' own); `gaps`, the first result's gaps; `input-gaps`, its inputs'; `gaps-left`, the result's. A result with `exact` 1 is as sure as a Boolean that never needed making again: made from the inputs as given (with their spheres turned, where it also carries `boolean.retried-with-spheres-turned`), with no fuzzy value but the one asked for, each crossing near a vertex a vertex of its own; valid; passing the check judged by its inputs' tolerances alone; with the first result's volume and area to 1e-6; and closed. Only its edges and vertices near those crossings differ from the first's (and, turned, its spheres' seams and poles). The value describes the Boolean as `BooleanOperations` made it: a caller that goes on to make it again (as Kerf.Modeling may) can carry more than one such warning, and should trust `exact` 1 only where none says 0. With `exact` 0 the result is checked no less than any other Boolean's, but its faces are open inside a vertex's tolerance, read across by Kerf's measurements, mesher and classifiers, and perhaps not by another program's.

  Every common, cut and fuse of closed solids, checked or not, must keep each edge where a face of an object crosses a face of a tool at an angle (the sine between their normals at least 0.01), inside both (ten of their edges' and vertices' tolerances, and the fuzzy value, from those), and longer than ten of its tolerances: there all four of in both, in either alone and in neither meet, so each of the three results has its boundary along the crossing. One that doesn't is missing a piece: a thin shell's rim met by a box's top tilted 0.001 degree a hair from the rim's seam lost the sliver above it, right in the result's grown tolerances and far below what the volume rules or a point can see. It fails with `boolean.section-edge-lost` (`BooleanDiagnostics.SectionEdgeLost`), naming the faces and where they cross, after the usual ways of making it again where the result is checked. With `CheckResult = false` it fails too, carrying the result as made for `TryGetInvalid`: unchecked means not proved, and this result is proved wrong (decision 3342). An edge that is there but divides nothing counts as missing: one inside a face, or one where both solids came back whole through each other. Splits and partitions are held to the same rule, and an unchecked section fails where its curve stops while the faces go on crossing. A tolerance the Boolean itself grew excuses only an edge no longer than a hundredth of the smaller face. Where an edge is there and divides nothing, or only such a tolerance would excuse it, points in the four parts about the crossing decide: the Boolean fails where the result has them wrong, and succeeds with the warning `boolean.section-edge-undecided` (`BooleanDiagnostics.SectionEdgeUndecided`) where the parts are too thin for a point to tell (decision 84802).

  A section of faces one of which isn't elementary (a B-spline, Bezier, offset, extruded or revolved surface), checked or not, fails with `boolean.section-contact-missed`, carrying the section for `TryGetInvalid`, where the faces are proved to touch, within their tolerances, with parallel normals, inside both and clear of their edges by a hundredth of the smaller face, at a point no edge or vertex of the section comes near (decisions 3359 to 3362). The intersector doesn't yet trace a tangential contact on such faces: before, a tangent line came back as its two ends and a touch point as nothing, each a success. Booleans are unchanged: on such contacts they keep the right volume and solid count, without the shared edge or vertex where the solids touch.

  A checked split (decisions 3344, 3347, 3348 and 3349) proves its pieces are the solids it was given, divided. It fails with `kerf.invalid-result`, carrying the pieces for `TryGetInvalid`, where an argument solid's pieces (by the split's history, as they lie in the result) don't close where the split changed them (a piece missing a face), don't sum to its volume, to 2e-6 of it, or one is inside out; where a solid of the result is no piece of a solid given, or the result holds a solid twice; where a piece lies on both sides of a plane face of the tools, more than ten times its tolerance past it, where the face covers the piece: a plane with no bounds, or a face of a plane, or of a B-spline or other surface flat within its tolerance, of any outline (a disc, a square with a hole, an L) that holds the piece's box seen along its normal with no edge of it in that shadow; or where any other face of the tools (curved, or a plane face that doesn't cover the piece) passes through a piece uncut: the piece holds it inside as an internal face though no edge of the face comes into the piece's box, or, with no internal face and no face on the tool face's surface, points either side of the face are both inside the piece, where the face is nearest the middle of the piece's box or the eight points halfway from there to its corners. A plane through a torus's axis within a few tolerances of its seam broke these: half the torus lost, or a half torus kept whole with the plane's half discs inside it as internal faces, each valid and a success; so did the side of a large cylinder through a torus's or a sphere's axis, which left the solid whole. The pieces' sum is measured by the faces the split made or divided only, so a split of a part of many faces costs little more than the split. What isn't judged: arguments that are meshes, and solids whose volume isn't positive, have no rule of volume; the rule of sides samples the piece's boundary (its vertices, fifteen points inside each edge, six by six of each face), so a small cap past the plane between the samples isn't seen; a face that isn't a covering plane is tried at those nine points only, and one whose edge comes into the piece's box may rightly end inside it, so elsewhere only the volumes judge it; and a piece lost to under 2e-6 of its solid (a seam's sliver on a small feature of a large part) isn't seen. `BooleanOperations.CheckSplit(arguments, tools, split)` is the check itself, for a caller that splits with `CheckResult = false`, as `Kerf.Modeling` does. Nothing makes a failed split again: made with a fuzzy value it comes out snapped to the seam or uncut further out, so it fails. A split near a seam is no longer made wrong: before a split, each periodic face's seam (a torus's either seam, a cone's, cylinder's, sphere's, a surface of revolution's, a periodic B-spline's) that runs within a hundred tolerances of the tools, or a hundred-millionth of its size, without crossing them, is moved away from them on the same surface, and a sphere whose poles lie on the tools is turned, poles and seam both (decisions 3350 to 3353); the history runs from the faces given, the new seam the old one's image. Only for bodies whose periodic faces stand alone: where two periodic faces sharing an edge both have their seam near the tools (a cylinder with a filleted or chamfered rim, a stepped shaft revolved from a profile), nothing is moved for any body of the operation (one filleted pin stops the turning of a plain cylinder beside it too) and the split is made as before: at small scales (1e-3, 1e-4 rad from the seams) a piece keeps an edge grown over the sliver between the plane and the old seam, and its volume, closed across that edge (decision 3407), is right; its faces alone seemed a part in 1e5 off. A common, cut or fuse does the same for a seam that runs along a plane face of the other inputs (a box's face 1e-4 rad from a torus's seam lost the sliver, within the check's band); not near curved faces, where the turning made again (decision 2820) judges. A plane within one tolerance of a seam still lands on it, as it may. Each image in the history is its own shape's: a seam end's moved vertex lies on that end's circle, a new seam piece is the image of the old pieces beside it, and a vertex where the new seam splits an open edge is new (decision 3354). A fault of Kerf's own met while the seams are moved fails the operation with `kerf.engine-fault` carrying the value `turning` = 1, rather than making it as given; a fault met in the Boolean itself carries none, and a caller that falls back on another way after a failed Boolean may do so for it.

## Examples

```csharp
Shape bracket = BooleanOperations.Cut(plate, holes).Value;          // holes: a compound or a list of tools
```

```csharp
var fused = a.Fuse(b, new BooleanOptions { FuzzyValue = 1e-5, Glue = CoincidentFaces.Partial });
if (!fused.IsSuccess)
    foreach (var d in fused.Diagnostics) log.Add($"{d.Code}: {d.Message} ({d.Shapes.Length} shapes)");
```

```csharp
var halves = BooleanOperations.Split([part], [splittingFace]).Value;
foreach (Solid half in halves.Shape.SubShapes<Solid>()) …
```

```csharp
Shape crossing = BooleanOperations.Section(part, planeFace).Value;  // edges where they meet
```

```csharp
var cut = BooleanOperations.Cut(block, cutter);
IReadOnlyList<Shape> newFaces = cut.Value.History.Generated(cutterFace);  // the modelling layer's Select.LAST
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `new BRepAlgoAPI_Fuse(a, b)`, `SetArguments`, `SetTools`, `Build()`, `IsDone()`, `Shape()` | `BooleanOperations.Fuse(a, b)` / `Fuse(arguments, tools)` |
| `BRepAlgoAPI_Cut`, `Common`, `Section` | `Cut`, `Intersect`, `Section` |
| `BRepAlgoAPI_Splitter`, `BOPAlgo_Splitter` | `Split` |
| `BRepAlgoAPI_BuilderAlgo` (General Fuse) | `Partition` |
| `SetFuzzyValue`, `SetGlue(BOPAlgo_GlueEnum)`, `SetRunParallel`, `SetUseOBB`, `SetCheckInverted` | `BooleanOptions` |
| `SetNonDestructive(true)` | Always |
| `SimplifyResult(…)`, then `ShapeUpgrade_UnifySameDomain` and merged histories | `BooleanOptions.Simplify` |
| `HasErrors()`, `HasWarnings()`, `GetReport()`, `DumpErrors`, `BOPAlgo_Alert…` | `Result.Diagnostics` |
| `Modified(s)`, `Generated(s)`, `IsDeleted(s)`, `History()` | `ShapeWithHistory.History` |
| `BRepAlgoAPI_Section(a, b, false)` then `Approximation`, `ComputePCurveOn1` | `BooleanOptions.ApproximateSection`; pcurves always |

**Disappears:** `BRepAlgoAPI_Algo`/`BuilderAlgo`/`BooleanOperation` as types callers see, `BOPAlgo_Options`,
`BOPAlgo_ToolsProvider`, the `Message_Report`.

## Open points

- `Fuse(a, b)` and `FuseAll(shapes)` are separate names so overload resolution never confuses one shape list with
  arguments and tools.
- The modelling layer's "clean" step (unify after every Boolean) becomes `Simplify = true` by default here; build123d
  cleans by default too. Agree that the kernel's default matches.
