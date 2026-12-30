# API review: fillets and chamfers

*Unit 10D, draft; unit 10L2 implemented it (README.md, section 11, has what differs and what is left). Namespace `Kerf.Fillets`, in ModelingAlgorithms. Engine: `Kerf.Engine.Fillets` (ChFi3d, ChFiDS,
ChFiKPart, BRepBlend, Blend, BlendFunc, FilletSurf) and `Kerf.Engine.Fillets.Planar` (ChFi2d).*

## Main types

New: `FilletOperations`, `FilletOptions`, `ChamferOptions`, `FilletSurfaceForm` (Rational, QuasiAngular, Polynomial), `FilletSection` (Circular, Curvature),
`EdgeChamfer` and `EdgeFillet` (per-edge values).

```csharp
public static class FilletOperations   // extension members on Shape and Face
{
    // 3D: BRepFilletAPI_MakeFillet
    public static Result<ShapeWithHistory<Shape>> Fillet(Shape shape, IEnumerable<Edge> edges, double radius, FilletOptions? options = null,
                                              IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    public static Result<ShapeWithHistory<Shape>> Fillet(Shape shape, IEnumerable<EdgeFillet> edges, FilletOptions? options = null, …);
    // 3D: BRepFilletAPI_MakeChamfer
    public static Result<ShapeWithHistory<Shape>> Chamfer(Shape shape, IEnumerable<Edge> edges, double distance, ChamferOptions? options = null, …);
    public static Result<ShapeWithHistory<Shape>> Chamfer(Shape shape, IEnumerable<EdgeChamfer> edges, ChamferOptions? options = null, …);
    // 2D, on a planar face's vertices: BRepFilletAPI_MakeFillet2d
    public static Result<ShapeWithHistory<Face>> Fillet2D(Face face, IEnumerable<Vertex> vertices, double radius);
    public static Result<ShapeWithHistory<Face>> Chamfer2D(Face face, IEnumerable<Vertex> vertices, double distance, double? distance2 = null);
    public static Result<ShapeWithHistory<Face>> Chamfer2D(Face face, Vertex vertex, double distance, double angle);
}

public readonly record struct EdgeFillet(Edge Edge, double Radius, double? EndRadius = null)  // EndRadius: linear along the chain
{
    public static EdgeFillet Along(Edge edge, RadiusLaw law);
    public RadiusLaw? Law { get; }
}
public sealed class RadiusLaw   // Kind, Degree, Knots, Radii, Size
{
    public static RadiusLaw Linear(double start, double end);     // either may be 0
    public static RadiusLaw Smooth(double start, double end);     // an S-curve, level at both ends
    public static RadiusLaw Spline(int degree, IEnumerable<double> knots, IEnumerable<double> radii);
    public static RadiusLaw TaperToFit(double radius);
    public static RadiusLaw ChordWidth(double width);
    public RadiusLaw Reversed();
    public double? RadiusAt(double position);
}
public readonly record struct EdgeChamfer(Edge Edge, double Distance, double? Distance2 = null, double? Angle = null, Face? ReferenceFace = null);

public sealed record FilletOptions
{
    public static FilletOptions Default { get; } = new();
    public FilletSurfaceForm Shape { get; init; } = FilletSurfaceForm.Rational;
    public FilletSection Section { get; init; }                  // Circular (default) or Curvature: G2 with the faces
    public Continuity InternalContinuity { get; init; } = Continuity.C1;
    public double AngularTolerance { get; init; } = 0.01;
    public FilletTolerances Tolerances { get; init; } = FilletTolerances.Default;   // SetParams' six values, named
    public TightCorners TightCorners { get; init; } = TightCorners.Refuse;          // past a tight corner: refuse, or use it up
}

public sealed record ChamferOptions
{
    public static ChamferOptions Default { get; } = new();
    public bool CheckResult { get; init; } = true;
    public ChamferMode Mode { get; init; } = ChamferMode.ByDistances;
    public TightCorners TightCorners { get; init; } = TightCorners.Refuse;
    public TimeSpan Timeout { get; init; } = Timeout.InfiniteTimeSpan;    // no limit; a positive TimeSpan for one
}
```

- **Diagnostics** from `ChFiDS_ErrorStatus` and the stripe errors: `fillet.walking-failure`, `fillet.start-failure`,
  `fillet.twisted-surface`, `fillet.radius-changes-at-a-corner`, `fillet.radius-too-large`, `fillet.no-result`, each with the edges (`Shapes`) whose
  contour failed. Today the modelling layer reads `NbFaultyContours`, `FaultyContour`, `StripeStatus` to say which
  edges failed; that becomes the diagnostics' shapes.
- **A changing radius at a corner of the ball's path** (decisions 2341, 2413 to 2415): where the rolling ball comes to rest on an edge or leaves it, or passes between faces of unlike curvature, with the radius changing (`EndRadius`), the surface it sweeps has a piece of the ball or a crease. Where the corner's two circles are within a thousandth of the ball's radius of each other the fillet's surfaces are made to meet there; wider, the corner is built: a small spherical face whose two corners are the contacts (two of its edges are degenerated), or an edge the fillet's faces end on and aren't tangent across. So such a fillet can have a few more faces than its edges' faces give, and an edge inside it that isn't smooth: for each such edge whose faces are more than `AngularTolerance` apart the result, a success, has a warning, `fillet.creased`, with the angle, where the crease is, and the edge as its shape (decision 2421). Where a corner can't be built, or two of the fillet's surfaces don't meet, it fails with `fillet.radius-changes-at-a-corner`.
- **A radius law** (decisions 81101 to 81125): the radius is the law's at each position along the whole chain of tangent edges, 0 to 1 by length, in the direction of the first edge given on it (its orientation); on a closed chain from that edge's start, and the law must end at the radius it starts at (`fillet.law-not-closed`). One law a chain: two laws, or a varying radius on one edge and a constant radius on another, fail with `fillet.conflicting-radii`, and so does a radius to an end radius round a closed chain with `fillet.law-not-closed`, both of which built before the lane with the radius varying along its own edge only. A fillet made by `Along` takes no `Radius` or `EndRadius` set by `with` (an argument exception). The round is the surface the balls sweep: a cone between two planes under `Linear`. Past an open chain's ends the law goes on along its end slope, which decides the last sliver of the round at the end faces. A law whose slope jumps gives a crease (`fillet.creased`) or a piece of the ball. Where a contact would leave its face at a sharp edge, the law is refused (`fillet.too-large`) with where, the room there, the scale of it that fits (`scale`, built before it is said: decision 81118) and the greatest radius it then reaches (`limit`); part way along a chain it has to clear the face's end by the tolerance, where at an open chain's end it may come just to it (decision 81113), and the foot of a boss or a rib on a face is an end of the face like any other (decision 81107), while one standing where the room isn't read, as on the face at the chain's end, is refused of the result (`fillet.reaches-feature`: a round takes only what lies wholly in the corner behind both faces of an edge, decision 81116, which holds for constant radii and chamfers too), and a pocket or a hole is no end but is cut through the round (decision 81119); `TaperToFit` makes the radius smaller there instead (`fillet.tapered-to-fit`). Where it is made smaller the radius is nowhere more than the room and nowhere less than nine tenths of the least room; it is not nine tenths of the room at each place. The tapered law is a cubic of eight even spans (more where eight don't keep it within the room) whose control radii are the lesser of the radius asked and nine tenths of the room at their places, so it is smaller over more of the chain than where the radius doesn't fit (as far as a quarter of the chain either side, further beside a feature narrower than a span), and between two such places it can keep more than nine tenths of the room. Each round is measured against balls solved apart from its construction (`fillet.round-measured`: every knot span of its faces at three points for each coefficient, and the faces' boundaries, each peak followed up but those under a hundredth of the largest; decision 81108), and one further off than its tolerance and radius allow fails with `fillet.off-round`.
- **At a limit** (decision 1847): straight edges between planes, where a face just disappears, are built after ChFi3d fails; `FilletRadiusBound(edges).Value?.Value` gives the largest radius they can take, and a size that doesn't fit fails with `fillet.too-large`, saying what does, or is built past the face's end with the warning `fillet.past-face-end`. A radius within the shape's tolerance of that is that, and one above it that isn't built so fails at once, without trying (decision 1898), unless the next face is within what ChFi3d calls tangent, where there's no limit (1899).
- **A curvature-continuous round** (`FilletOptions.Section = FilletSection.Curvature`; decisions 95401 to 95406): the round leaves each face with that face's own curvature, so reflections run over the join without a kink. **The radius is the rolling ball's, not the section's own**: the round runs between the two lines where a ball of that radius touches the faces, as the circular one does, and is tightest in two bands, one near each face (at a square edge a radius of 0.60 of the size, 13% of the section's length from each contact), with a flatter strip between them (1.39 of the size in the middle). A size that fits the circular round can still be refused: one that uses a face up exactly, and one whose circular round rests against or cuts through a hole or a wall; the radius bounds and searches are the circular round's (20 on a 40 × 30 × 20 block, refused here, where 19.99998 builds). The size sets where the round meets the faces, as the circular round's does, and isn't a constant radius. Equal area between flat faces: it takes off, or on an inside edge adds, what the circular round does (a 40 × 30 × 20 block's long edge at 3: 23922.743339 either way). Beside a curved face the area differs a little (2.368 against 2.250 mm² for a ball of 2 between a plate and a pipe of radius 10 sunk 4 into it). Built on straight edges between two planes, or a plane and the outside of a cylinder along the edge (the ball outside it), and on circular edges between a plane and a cylinder square to it, whole or part way round, inside and outside, one edge or several that don't meet; a straight edge's ends may be on planes at 2.9 degrees or more to the edge, or on cylinders whose axis is at 12.9 degrees or more to it, an arc's on planes through its axis. The face is an exact rational surface, not a fit. Refused with `fillet.section-not-built`, never made circular instead: **edges that meet at a corner, join smoothly or turn by less than about 5.7 degrees, which aren't made with this section yet** (round them with the circular section, or choose edges that don't meet; after a round of this section, this section can't be used on an edge that meets it at a sharp corner, nor is the circular one built there at the first round's size or near it (a clearly smaller one may be), so round such corners with the circular section throughout), radii that vary, a straight edge with the ball inside a cylinder (this section would pass through the flat face close to its contact) or between two cylinders, any other face or edge, anything in or near the space between the two rounds (the space is taken to the furthest of a slanted end, so a thin wall there can refuse it with nothing in the way), another solid of a compound in or near what an inside round fills, an end on a cylinder that a side of the edge meets very nearly tangent but not exactly (a file's rounded numbers can do it; the message gives the distance), one that the round's own border only just touches or cuts by less than about 1.5% of the size (0.03 mm for a round of 2; a somewhat smaller size, or the circular round, may do), a size whose circular round comes with a warning, one that uses a face up, and a corner that could be collapsed, tighter than the radius, with `TightCorners` at `Collapse` (made with the circular section only; elsewhere, as at a disc's rim, that option changes nothing); Kerf.Modeling's guide lists them all, with a part for each. The circular round's own refusals come first, with their own codes (`fillet.off-round`, `fillet.too-large`, `fillet.self-intersecting`). Every result states `fillet.round-measured`. Once warmed up, it takes 6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44 beside a cylinder along the edge or with ends that aren't square to it, and 44 to 97 against 23 to 33 on a plate with 100 holes. The first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores). A fine mesh of it has many more triangles than one of a circular round.
- **A chamfer's distance is a chord** (decision 3199): with `ChamferMode.ByDistances`, each distance is the straight-line distance from the original edge, in the plane square to it, to the chamfer's contact on that side, as OCCT's `BlendFunc_Corde` measures it. On a plane it's the distance along the face. Where the contact runs past the face's end onto a face ChFi3d takes as tangent (decision 1899), as onto a round beyond a flat, the contact follows that face, where the face chain is that far from the edge: a fin 40 × 2 × 10 whose far top edge is rounded 1, chamfered 1.1 and 1.5 on its near top edge, meets the round at (1.1000, 9.9950) and (1.4943, 9.8693), 767.1126 and 743.5184 (`ChamferTangentRoundTests`). It's not the foot of a rolling ball's offset point, as Parasolid-family modellers measure: `ChamferMode.RollingBall` is that (below).
- **A chamfer by a distance and an angle whose distance leaves its reference face onto a tangent face** (decision 3200) fails with `fillet.too-large`, saying why, its `DiagnosticValue.Limit` how far from the edge the reference face meets the tangent one (on a straight edge or a whole circle, wherever along it the contact leaves; on other edges, wherever a tangent edge comes within the length): ChFi3d measures the angle from the next face's tangent at the contact, not from the reference face, so a 45° chamfer of 1.5 on the fin above was a 0.542 setback down the wall, 25.7 mm³ off, without a word. One whose contact stays on the face, or runs past a face's end at a sharp edge (decision 3183), is as before. **On a straight edge between planes whose reference face ends at a straight edge along it, onto a convex round, it's built, the angle measured from the reference face's plane** (decision 3604): the contact on the round at the chord distance, the chamfer's face through it at the angle, built as the chamfer by the two distances that gives and checked on the result (the chord between the contacts is its face at a quarter, half and three quarters along the edge). On the fin above, 1.5 at 45° meets the round at (1.4943, 9.8693) and the wall 1.625 down, 739.7827; 1.1 at 45°, 767.0026. The rest stay refused: a whole circle's rim, a far edge at a slant, a concave round, and a face at the angle that misses the other face.
- **A rolling-ball chamfer past a flat onto a round** (decision 3605): with `ChamferMode.RollingBall`, on a straight edge between planes where the ball's contact runs past one face's end onto a convex round tangent to it, the ball rolls on: its centre the radius from the other plane and the radius inside the round, its feet the contacts, as SolidCore and Parasolid-family modellers measure it. A wall 4 thick whose far top edge is rounded 3, its near top edge chamfered by a ball of 1.5, meets the wall 1.586 down and the round at (2, 9.8284), 1454.709780, SolidCore's figure. It's built as the chamfer by those contacts' distances and checked on the result as above. Refused (`fillet.too-large`): a ball no smaller than the round (its offset folds; SolidCore refuses it too), contacts past both faces' ends onto rounds, a foot past the round's end, and a contact running onto a tangent face of any other kind.
- **A chamfer on a face too narrow for it** (decisions 89621 and 89622) is built past the face's end with the warning `fillet.past-face-end`, its message saying which face and from where to where along the edge it runs out, and its `DiagnosticValue.Limit` the most that fits. Edges the chamfer runs on to are judged with those asked. **Not judged**, and built with no such word unless an older rule has one: `Mode` other than `ByDistances` (`ConstantThroat`, `ConstantThroatWithPenetration`, `RollingBall`); any chamfer with `CheckResult` off; an edge that is neither straight nor a circle or an arc (an ellipse, a spline); a face beside the edge that is no plane, cylinder or cone; for a chamfer by an angle, the face the distance isn't on, where the corner's angle can't be read from the two faces; and what lies past an edge that a face carries on smoothly over, so a face split by a seam along the edge isn't judged past the seam. A hole or a pocket can take more than half of the contact at a middle length and less at a longer one, so a length below `ChamferDistanceBound` can still be warned of.
- **A chamfer past a bend** (decision 1985): a length on a plane past the tightest convex circle or ellipse of an edge in it, on the contour ChFi3d carries the edges round, fails with `fillet.too-large` before anything is built, saying what fits. At it, ChFi3d is asked, and a failure says the edge closes to a point. `ChamferDistanceBound(edges)?.Value` gives the least of that and a face's width (decision 1987).
- **A fillet past a bend** (decision 2974): as a chamfer's, a radius whose contact on a plane beside the contour passes the centre of a convex circle (or the tightest curvature of a convex ellipse) in it, the other face a cylinder or cone about the circle's axis or a wall swept square to the plane, fails with `fillet.too-large` before anything is built, saying what fits, each contour judged by its own radius (a law by its radius on each edge); a constant radius within the shape's tolerance above the limit is taken as the limit, where ChFi3d is asked and is right (a rim's corner there is a sphere). `FilletRadiusBound` and `FindMaximumFilletRadius` include it, rounded down to nine places. A B-spline outline isn't judged yet. OCCT built upstream's trefoil slab at its lobes' radius and past it, valid and up to 1,360 mm³ low.
- **A fillet past a tight corner, built** (decisions 95201, 95202; [fillet-corners.md](../fillet-corners.md)): with `FilletOptions.TightCorners` at `Collapse`, a chain round a planar face with upright walls whose convex corner rounds are of no more than the fillet's radius is built, each such corner used up and the rounds beside it carried on until they meet. What isn't built is refused with the default's `fillet.too-large`, saying why; the default's refusal says that the option may build it, where the walls and corners are what it needs. `FilletRadiusBound` answers for the default.
- **Shallow corners and edges left out** (decisions 2972, 2973): a corner whose faces meet at less than 0.1 radians is rounded or chamfered, as upstream does since 3f3d32d9f3, where OCCT 8.0.1 left it sharp and built the rest without a word; only an edge stored G1 or more, or whose faces are tangent within 1e-6 radians (for a fillet of radius r, within √(8e-7/r), where its fillet would differ from it by under 1e-7), is smooth, and is left out without a word (nothing is there to round). Any other edge asked for that the algorithm makes nothing of (one that bounds one face only) fails the whole fillet or chamfer with `fillet.not-rounded`, naming it. A prism or revolution codes a profile's corner G1 only within 1e-12 radians (it was 0.00175).
- **Edges that meet** (decision 2125): a result whose edges meet where no vertex is, or run along each other, fails with `fillet.self-intersecting`, carrying it and naming the edges, after the validity and tolerance checks; `CheckResult = false` leaves it out. Only the edges of faces the operation made or trimmed are asked, boxes first, and pairs that share a vertex are settled by their tangents and curvatures. A fillet's face that only narrows to a point between two of its edges is built with a vertex there, in two faces (decision 2131).
- **A chamfer ChFi3d can't build on B-spline faces** (decisions 2146, 2172, 2179): where ChFi3d fails at a corner, or makes something invalid, and the check is on, the chamfer faces are built Kerf's own way and carried on until they meet; a solid is returned only once its volume matches the input's less the chamfers' exact sections and their corners'. It takes seconds (about 14 s for reliability.md's loft), so its work has a budget (decision 3697): 100,000 steps (each look between its steps, each progress report of its fuse), counted, not timed, so a chamfer builds or fails alike on every machine; past it the chamfer fails with `fillet.work-limit-reached`, values `steps` and `work-limit`, whose message names the budget and how to raise it (`ChamferOptions.WorkLimitScale`, 1 by default), ChFi3d's own failure after it among the diagnostics. There is no time limit (decision 3695, in place of `ChamferOptions.Timeout`): the caller's token, the one in force, or `Cancellation.Within` stops it, as a cancellation. The limit is wall-clock time, so a chamfer close to it can build on a quiet machine and fail on a busy one: a caller who sets one should leave room, or set its own deadline with a token instead.
- **A chamfer that runs on to where its faces meet smoothly** (decision 2467): a chamfer carried along edges tangent to those asked to a vertex whose other edges are all between faces tangent to each other, as a box's vertical edges run up the mitre between two fillets of its top, fails, where it fails, with `fillet.tangent-end`: the message names the first such vertex, how many more there are, and says that another length is unlikely to help and that chamfering before filleting does; its `Shapes` are the edges asked whose chamfer runs on, ChFi3d's own failure after it. ChFi3d's corner there degenerates and Kerf's own construction can't end a band there; a length may build by chance where the contacts end just clear of the seams. Kerf's construction no longer drops a stripe it set aside and couldn't build its own way: it gives up instead, so such a chamfer fails rather than throwing (decision 2467).
- **The band about a limit** (decision 2047): `FilletRadiusBound(edges)` and `ChamferDistanceBound(edges)` give the limit as a `Result<SizeBound?>` (decision 3008), its `Value` and the `Tolerance` within which a size is taken as it; `SafeMaximum`, the value less twice that, is the largest size asked of the algorithm as itself. `Kerf.Modeling`'s `FindMaximumFilletRadius` and `FindMaximumChamferDistance` try it where the limit itself doesn't build.
- 2D fillets and chamfers return the face; their history maps each vertex to the new edge (`Generated(vertex)`).

## Examples

```csharp
var rounded = FilletOperations.Fillet(box, box.AllEdges().Where(IsVertical), radius: 2);
if (!rounded.IsSuccess) return $"#VALUE! {rounded.Error!.Message}";   // "The fillet of radius 2 failed on 4 edges: …"
```

```csharp
var chamfered = part.Chamfer(topEdges, 1.5, new ChamferOptions());
```

```csharp
var varying = part.Fillet([new EdgeFillet(edge, Radius: 1, EndRadius: 3)]);          // straight from 1 to 3
var closing = part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Linear(4, 0))]);         // to nothing at the far corner
var tapered = part.Fillet([EdgeFillet.Along(edge, RadiusLaw.TaperToFit(3))]);        // 3, less where 3 doesn't fit
var smooth = part.Fillet([edge], 3, new FilletOptions { Section = FilletSection.Curvature }); // G2 with both faces
```

```csharp
Face rounded2D = FilletOperations.Fillet2D(sketchFace, sketchFace.Vertices(), 5).Value;
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `new BRepFilletAPI_MakeFillet(shape)`, `Add(radius, edge)`, `Build()`, `IsDone()` | `FilletOperations.Fillet(shape, edges, radius)` |
| `Add(r1, r2, edge)`, `SetRadius(…)` | `EdgeFillet(edge, radius, endRadius)` |
| `SetParams(Tang, Tesp, T2d, TApp3d, TolApp2d, Fleche)`, `SetContinuity` | `FilletOptions.Tolerances`, `InternalContinuity` |
| `ChFi3d_FilletShape` | `FilletSurfaceForm` |
| `NbFaultyContours`, `FaultyContour`, `StripeStatus`, `ChFiDS_ErrorStatus` | `Diagnostics` with codes and edges |
| `BRepFilletAPI_MakeChamfer` (`Add(d, edge)`, `Add(d1, d2, edge, face)`, `AddDA`) | `Chamfer` with `EdgeChamfer` |
| `BRepFilletAPI_MakeFillet2d` (`AddFillet`, `AddChamfer`, `Status`) | `Fillet2D`, `Chamfer2D` |
| `Modified`, `Generated`, `IsDeleted`, `NewFaces(i)` | `ShapeWithHistory.History` |

**Disappears:** `BRepFilletAPI_LocalOperation`, the contour/stripe accessors (`NbContours`, `Contour`, `Value`,
`Length`, `FirstVertex`…), `ChFi2d_ConstructionError`.

## Open points

- The modelling layer's chamfer by distance and angle needs a reference face; `EdgeChamfer.ReferenceFace` defaults to
  the first face of the edge, as build123d does.
- A partial result (some contours built) isn't returned: OCCT builds all or none for `Build()`. Keep it so.
