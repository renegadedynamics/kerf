# Changelog

All notable changes to the Kerf.Kernel packages (until 0.2.0 the OCCT.NET packages). Versions follow [SemVer](https://semver.org); before 1.0 a minor
version may break the API.

## 0.14.0

0.14.0 is about results that were wrong and said nothing. Fillets and chamfers, offsets and hollows, moved and drafted faces, Booleans at a seam or a pole, points
beside a solid, meshes of narrow faces and parts placed far from the origin are right in many cases where they were wrong or refused, and
where Kerf can't make a thing right it says so more often. `ResultChecks` has the checks that suit any result, and Kerf.Modeling makes them after every operation.

To upgrade, rebuild; nothing was removed. Read "Breaking changes" and "Results that change", then "Right in 0.13.1, and refused now". Each
entry under "In detail" names its decision.

### Breaking changes

- **A chamfer on a face too narrow for it is refused**, `fillet.too-large`. `ChamferOptions.NarrowFaces = NarrowFaceChamfer.Continue` carries on past the face, as
  before, with the warning `fillet.past-face-end`.
- **An `EdgeFillet` with two radii is linear between them**, as documented, along the whole chain of tangent edges. It followed an S-shaped curve.
  Two different radii round a closed chain are refused.

### Results that change

- **Booleans whose faces cross where the result isn't divided fail**, `boolean.section-edge-lost`. Curved parts refused because of a seam or pole are made, with a warning
  that says how.
- **Fillet corners** are the ball's skin or the mitre of the rounds where a patch was left; where a patch stays it is said, `fillet.corner-patched`.
- **Blends that reached a pin, boss or lug** are refused, `fillet.reaches-feature`; pockets and holes are cut through them. Those that go on past their edge's end warn.
- **Offsets past a hollow bend** have the fold cut away, or are refused. `ThickSolid` may give several solids, with `offset.not-connected-shell`. A hollow or offset
  with a room filled in is made right or refused.
- **`OffsetFaces` leaves alone what the move doesn't reach**, makes many more moves, and follows one rule for the features beside a face.
- **`Surfaces.Gordon` is smooth between its curves** where it can be, and warns where it isn't, `construction.gordon-creased`.
- **Meshes** keep to their deflection on more faces, and warn where a closed solid's mesh is open, `mesh.open`.
- **STEP** keeps every digit of large coordinates.
- **History** names more edges and vertices, and leaves unknown what it can't tell.

### New

- **Fillets:** `RadiusLaw`, `EdgeFillet.Along`, `FilletOptions.Section`, `FilletOptions.TightCorners` and `FilletOptions.MeasureRounds`.
- **`FaceSplits.SplitFaces`, `SurfaceExtend.ExtendSheet` and `SurfaceExtend.UntrimFace`.**
- **`ResultChecks.CheckResult`**, the general checks of a result (provisional), and **`LocalFrame`**, for work near the origin on parts placed far from it.
- **`HealingOperations.MarkSmoothEdges`, `SewOptions.RefitEdges`, `DrawingOptions.IncludeSeams`, `GordonSurface.Creased()`** and `OffsetVolumes.InMitres`.
- **Codes:** `ConflictingRadii`, `CornerPatched`, `LawNotClosed`, `PastArcEnd`, `PastEdgeEnd`, `ReachesFeature`, `RestsOnRim`, `RoundMeasured`, `RunsOn`, `SectionNotBuilt` and
  `TaperedToFit` of fillets; `CutLevel`, `FaceGone`, `LeftHanging` and `ThroughWall` of offsets; four of Booleans; the four `kerf.` codes of the general checks;
  `mesh.volume-mismatch`, `exchange.precision-lost`, and those of the new operations.

### Right in 0.13.1, and refused now

Each fails with an error that says where; none gives a wrong part. They are planned to build again in 0.15.0.

- **Nine moved or drafted parts we know of** (`OffsetFaces`, `Draft`), beside 289 that are newly right in the same tests: a round block with a
  hole and two box cuts, its side drafted 2.4°; a slotted bar with a rib, a hollow's side moved in; a tapered bore beside two pockets,
  drafted 11° narrower; a cone's top raised past a round post's end (make two moves, the first no higher than the post); a shaft with three V
  notches, its side moved out; a bore with a leaning pocket, drafted; a tapered shaft with a slot and a five-sided pocket, drafted; a shaft with a
  sloping, round-floored cut, drafted; and a shaft with two leaning pockets close together, drafted. There may be a few more
  of these kinds. Where you can, move or draft the plain part first and cut the pockets after.
- **A chamfer wider than the strip of face that a post leaves beside the edge**, with `NarrowFaces.Continue` too. Chamfer first and add the post
  after, or take a chamfer no wider than the strip.
- **Chamfers at inside edges and beside narrow faces**, by default: see "Breaking changes".
- **The fillet at a lofted boss's foot where it runs into the boss's end.**
- **Hollows in which a room all but vanishes**, and seven whose opened floor has something lower than the wall beside it. Change the wall a little.
- **Sewing of a few boxes** with a face that runs on well past the end of its spline's knots.

### Known faults

Kerf.Modeling's CHANGELOG lists them. Those met only by calling the kernel directly:

- **`Fuse` called on its own on the feet of two bosses whose rounds overlap** can count the overlap twice, with nothing said.
- **A union with `CheckResult = false`** can take a solid that touches another for a hole in it.

### In detail

#### Changed: a chamfer on a face too narrow for it is refused by default (breaking)

- **A chamfer is refused with `fillet.too-large` where a face beside its edge is too narrow for it anywhere along the edge** (decisions 3819 and 3822), as 6
  along a top 4 wide, or one that tapers from 8 to 2. These were built past the face's end, some without a word. The error names the edge and the face, says from
  where to where along the edge it runs out, and gives the most that fits as `DiagnosticValue.Limit` where a length just under it builds. **`ChamferOptions.NarrowFaces =
  NarrowFaceChamfer.Continue`** builds them as before, with the warning `fillet.past-face-end`, which says the same.
  **An example:** a plate 48 by 30 by 12, its corners square, with a slot 36 long, 6 wide and 7 deep, 4 behind its front edge, that edge chamfered 6.5. 0.13.1 built it, taking 901.5,
  with `fillet.past-face-end`; now it's refused by default with most 4, and `Continue` builds the same 901.5 with that warning, and with `fillet.through-wall`.
- **Inside edges are refused too**, as the foot of a boss of radius 8 on a bar 17 wide, chamfered 2 where the land beside it is 0.5. 0.13.1 built many of these right and without a word;
  `Continue` builds them with the warning, also over a wall that stands beside the land.
- A face is judged along the edge itself, not past its ends. An acute corner has room; a corner that is broken has it too where the side beyond the break turns
  away from the edge by 45 degrees or more, and a sharper corner, broken, has run out. At a hole the face has run out only where the chamfer's contact is off it for
  more than half of its length, also at a hole by the edge's end, if its rim is closed inside the face. Edges that go on smoothly, as round a rounded corner, are one run for
  that, but a straight edge is judged by the half of its own contact, so a tray's thin wall counts whether the tray's outer corners are rounded or not.
- **Holes by a plate's rounded corner no longer make its chamfer fail** where they take less than half of the whole run's contact: 0.13.1 failed them (`fillet.failed`).
- A chamfer past the radius of an arc beside it names `ChamferOptions.TightCorners` in its message.
- Edges the chamfer runs on to are judged with those asked, also for two unequal lengths or an angle. **Not judged**, and built or refused as before: modes other than
  `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes, cylinders and cones, some chamfers by an angle, and what lies past a
  seam that a face carries on smoothly over (decision 3819).
- **A slot or a hole that breaks out through the side of the part at the edge's end** counts by the half as well: the chamfer is built where it's off the face there for no more than
  half of the edge, some that 0.13.1 failed among them, and over more than half it's refused.
- **With `Continue`, chamfers of two lengths that meet, on ends that lean and on faces shared by two of them go on past a face's end too**, which were refused.
- **Past a face that ends at a concave edge within its reach an outside edge's chamfer is refused whatever the option says**, with the most that fits. 0.13.1 built these, cut off at
  the plane of what stands there, and 0.14.0 doesn't: along a top that narrows towards a wall at its far edge (8 to 2, chamfered 3 or 6); OCCT's `chamfer` A5, down an
  upright edge whose foot stands beside the slope of an earlier chamfer; down a pocket's wall past a floor that slopes (5 deep to 8, chamfered 7), all three without a word;
  and, with `fillet.past-face-end`, past a floor that steps, or against a block at the edge's end. Chamfer first and add the wall, the
  block or the pocket after, or chamfer by the most that fits.
- **`fillet.through-wall` is now given where a chamfer goes through the wall of a tray or a pocket beside its edge** (decision 3821).

#### Added: general checks of an operation's result (GitHub issue 214)

- **New: `ResultChecks.CheckResult(result, inputs, cannotCross)`** (`Kerf.Healing`; provisional decisions 3795 to 3797) makes the checks that suit any
  operation's result and says what became of each: passed, failed, undecided or not run, with why, and the diagnostic to report.
  A caller that can prove from how a shape was made that no two of its faces cross leaves that search out with `cannotCross`.
  Kerf.Modeling makes them on everything its operations give.
- **New: `kerf.outline-open`** (`DiagnosticCode.OutlineOpen`), a face whose outline doesn't close.
- **New warning `kerf.tolerance-grown`** (`DiagnosticCode.ToleranceGrown`): the result's loosest edge or corner is looser than a
  thousandth of its size and than ten times the loosest of what it was made from.
- **New: `kerf.faces-cross`** (`DiagnosticCode.FacesCross`; provisional decision 3799), two faces of one solid of a result pass
  through each other, anywhere or along an edge that divides neither, which `Validate` passes (a warning in a sheet that is in no solid), and the warning **`kerf.crossing-undecided`** (`DiagnosticCode.CrossingUndecided`), where that couldn't be told, or they go past each other by no more than ten times the looseness of their edges.
- **New warning `mesh.volume-mismatch`** (`MeshDiagnostics.VolumeMismatch`; provisional decision 3800), from the mesher, the mesh writers,
  `Render` and `ToScene`: a closed solid's mesh holds more, or less, than a mesh within its deflection could.
  `mesh.volume-short` stays as it was, and only one of the two is given for a solid.

#### Added: chamfers as wide as the face beside them

- **A chamfer that uses a face up exactly now builds** (decision 3811): round or along the rim of a pocket or basin as wide as the rim, down to a
  pocket's floor or the plate a boss stands on, two chamfers that meet in the middle of a face, and an arc's chamfer the whole height of its wall. The
  face is gone from the result, with no strip left.
- **Chamfers round a basin whose walls lean differently now build at every corner**, also where its walls are flat splines, as a ruled loft makes them
  (decision 3813). The chamfered part then has planes where those walls were.
- **A refusal of one length gives the most that fits in more cases** (decision 3814), and that length builds.
- **Results change:** a chamfer within the tolerance of its limit on an arc's wall gave a strip less than 1e-7 wide, and now gives none. Two chamfers a hair
  past where they reach a leaning face's corner could leave that corner standing, a wrong part; they now give the right one or are refused (decision 3815).
  Some chamfers that ran on past their edge's end into a wall, with a warning, as in lofted pockets with a sloping floor, now stop at it (decision 3816).
- **Not changed:** past the end of a face a chamfer is refused, except where it was built before (decision 3812).
- **`fillet.through-wall` is now given where a chamfer opens a slit or a hidden space behind a flat wall beside its edge** (decision 3817). No shape
  changes. `FindMaximumChamferDistance` stops at that wall: 1.8 where it gave 4 on a block with a T slot inside.

#### Added: a local frame for operations on parts placed far off

- **New: `LocalFrame`** (`Kerf.Construction`; decision 3854). `LocalFrame.For(shapes)` gives a frame where shapes were drawn near
  the origin and placed further from it than 1,024 times their size, and null anywhere else. Move everything an operation is
  given by its `Into`, run it, and take what it makes out by `frame.MovedBack(shape)`, which gives it the placement it would have had
  if the work had been done where the shapes are; a face left alone is the same face (decision 3860). `LocalFrame.PlacedAt` is for work
  that puts something drawn elsewhere at a place it met. The modelling layer's operations do so themselves; the kernel's work where the shapes are, as before.
  `frame.Use()` makes the messages written meanwhile give their points where the shapes are, and `LocalFrame.InWorld` does the
  same for a caller's own.

#### Added: curvature-continuous fillets

- **Added: `FilletOptions.Section`, with `FilletSection.Curvature`** (decisions 3861 to 3866): a round that leaves each face
  with that face's own curvature (G2), where the circular round is only tangent. The default is `Circular`, and a fillet that
  doesn't ask is unchanged.
- **The size is the rolling ball's radius, not the section's own.** The round runs between the lines where a ball of that radius
  touches the faces, as the circular one does; it is tightest in two bands, one near each face
  (a radius of 0.60 of the size at a square edge), with a flatter strip between them (1.39 of the size). Equal area between flat faces; beside a curved face the area differs a little (2.368 against 2.250 mm² for a
  ball of 2 between a plate and a pipe of radius 10 sunk 4 into it).
- **Built** on straight edges between two planes, or a plane and the outside of a cylinder along the edge, and on circular edges
  between a plane and a cylinder square to it, inside and outside, one or several that don't meet. The face is an exact rational surface.
- **Edges that meet at a corner, or join smoothly, aren't made with this section yet**, in one call or one after the other: round them with the circular section, or choose edges that don't meet. After such a round, this section can't be used on an edge that meets it at a sharp corner, nor is the circular one built there at the first round's size or near it (a clearly smaller one may be): round such corners with the circular section throughout.
- **Refused, never made circular instead** (new code `fillet.section-not-built`): those, radii that vary, other faces and edges, a hole, void, boss or another solid in the space where the two rounds differ or that the round fills, and a
  size that uses a face up. The message says why, and whether the circular round was made on the way, and so may do.
- **Refused: a straight edge where the ball rolls inside a cylinder**, such as a bar cut by a flat (this section would pass through the
  flat close to its contact).
- **Refused: a corner that could be collapsed, with `TightCorners.Collapse`**, naming both options: the corner is collapsed with the circular section only.
- **Refused: a straight edge between two cylinders**, such as two bars side by side (the circular round it is made from is a fitted
  surface there).
- **Stated on every result** (`fillet.round-measured`): the round's distance from its section, and `curvature-deviation`, how far
  its curvature is from the faces' at the joins, both measured on the face as built.
- **Cost**: once warmed up, 6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44
  beside a cylinder along the edge or with ends that aren't square to it, and 44 to 97 against 23 to 33 on a plate with 100 holes. The
  first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores).

#### New: a warning where a fillet or chamfer runs on into an edge nobody asked for

- A blend carries on along the chain of edges while the faces beside it meet within 0.1 radians, as before. Where it goes over a join of 0.01 radians
  (0.57 degrees) or more into an edge that wasn't asked for, it now says so, `fillet.runs-on`, with the join's angle and the edge, once for each chain (decision 3880).
  No result changes; ask for that edge too and nothing is said.

#### New: a round whose ball rests on a hole's rim says so

- An inside edge's fillet that reaches a little way over a hole or a pocket in the wall beside it is the ball's own round, which rests on the rim there and
  fills less than rounding first and drilling afterwards. It now says so, `fillet.rests-on-rim`, an information (decision 3881). No result changes.

#### New: a fillet or chamfer that goes on past a round notch into the rest of its edge says so

- Where a notch breaks an edge in two and the blend of one piece reaches further in than the notch, it goes on behind it and takes the other piece too. That
  was said at square and slanting notches and is now said at round ones, `fillet.past-edge-end` (decision 3882): the result is much more than the blend of
  the piece asked for, 18.922 for 4.311 in the plainest case. Results are unchanged, but one that would take the whole of a face there is refused.

#### New: shells opened at a flat face with rounded edges

- **A shell opened at a flat face whose edges are rounded, moved inwards, is made** (decision 3998): a box, a slab or a pot
  with its top edges rounded and its flat top open. 0.13.1 refused it, and before that it came out shut in silence. Either join does. Where the wall is
  thinner than the round, or equal to it, the whole flat face is open and its walls go straight in from its edge; where it is
  thicker, a flat rim is left. Several openings, those that share a sharp edge among them, holes through the opening, tilted openings and splines beside it work too.
- **Results change: some of these that were refused are made**, among them pots and rounded rectangles with the intersection
  join, which gave `offset.miter-not-straight`.
- **An opening covered whole beside a rounded edge is refused** (decision 3741) where the wall is thicker than the round and
  the engine left a hollow out: the round's surface run on seemed to reach across the opening, so it was given shut.
- **Such a shell that can't be shown right is refused**: a pad or a blind hole in the opening, whose shell would come apart; a
  wall as thick as the round or thicker where the sides aren't square to the opening; a pocket in a side too near the opening;
  a face over a step; a hole from below that ends less than about twice the wall beneath the opening, which a sharp box can have;
  and openings whose shared sharp edge isn't square or is broken by a notch.
- **`IntersectAllFaces` and `RemoveInternalEdges` don't matter to such a shell:** it is built as if both were set.
- **Known, as with any offset of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.

#### Added: `SewOptions.RefitEdges`

- **`SewOptions.RefitEdges`**, false by default: `HealingOperations.Sew` fits an edge again, closer, where its own fit left the
  edge further from its faces than the tolerance asked, though the two edges sewn meet (an arc and a rational B-spline of the
  same arc, say). It can take several times as long. Without it, sewing gives what it gave (decisions 4011 to 4014).

#### New: faces split by curves or shapes, a sheet extended, a face untrimmed

- **New: `Kerf.Features.FaceSplits.SplitFaces(shape, faces, by)`** (decision 4132): some of a shape's faces divided by
  curves lying on them or by another shape's faces. Every piece of the cut must have two different pieces of its face
  beside it, their areas must sum to the face's, and a solid must keep its volume; anything else is refused.
  New codes: `feature.not-split`, and the warning `feature.face-not-split`. A crossing that the kernel's section loses
  between free-form faces is looked for from the surfaces alone, found again from smaller pieces, or refused (4135).
- **New: `Kerf.Construction.SurfaceExtend.ExtendSheet(sheet, edge, distance)` and `.UntrimFace(shape, face, holes)`**
  (decisions 4133, 4134): a sheet carried on along its surface past a free edge, and a face's holes filled along its
  surface. New codes: `construction.extend-failed` and `construction.untrim-failed`.
- **Pieces that meet along a seam are made one face** in the surface's parameters, their edges' curves moved by whole
  periods, for these operations alone; `Split` and the Booleans are as they were.
- **No result of an existing operation changes, and none takes longer:** nothing they run was altered.

#### Added: fillets past tight corners

- **`FilletOptions.TightCorners`** (`Refuse` by default, or `Collapse`, the chamfer's enum; decisions 4147 and 4148;
  `docs/fillet-corners.md`): a fillet round a flat face whose walls are square to it, by more than the radius of the upright
  rounds between them, as a box's top or a pocket's floor. The corner is used up and the rounds beside it are carried on until
  they meet, tangent all round. A box 40 × 20 × 20 with upright rounds of 2, its top rounded 5: 15341.1798.
- Drafted and curved walls, varying radii, other picked edges meeting the loop, walls without room and anything of the part in
  the way are refused, saying which. Default results are unchanged; the refusal at a tight corner now says that the option
  may build it, where the walls and corners are what it needs.

#### Added: fillets whose radius follows a law

- **`EdgeFillet.Along(edge, law)` rounds an edge's whole chain of tangent edges by a `RadiusLaw`:** `Linear(start, end)`,
  `Smooth(start, end)` (the S-shaped curve, level at both ends), `Spline(degree, knots, radii)`, `TaperToFit(radius)` (one radius,
  made smaller only where it wouldn't fit, with the warning `fillet.tapered-to-fit` saying where) and `ChordWidth(width)` (the round one
  width across). An end radius of 0 closes the round to the corner there. The law runs by length, in the direction of the first
  edge given on the chain (decisions 4161 to 4165).
- **A law that doesn't fit is refused before anything is built** (`fillet.too-large`): where along the chain, the radius there, the
  most that fits, and how much of the law does. New failures: `fillet.conflicting-radii` (two laws, or a law and a constant radius, on one
  chain) and `fillet.law-not-closed` (a closed chain whose law ends at another radius than it starts at).
- **Every round of varying radius is measured** against the surface its ball sweeps, the balls solved apart from its
  construction, and the figure stated as the information `fillet.round-measured`; one further off than its tolerance allows fails
  (`fillet.off-round`). `FilletOptions.MeasureRounds` asks the same of constant radii (decision 4166). The figure is read at
  three points for each coefficient of the round's surfaces and along their boundaries: a look ten times as close finds
  between 0.98 and 1.00 of it (decision 4168).
- **A law that doesn't fit part way along a chain** says the greatest radius the law scaled to fit really reaches (`limit`)
  and the scale (`scale`); the law scaled as said builds: it is built before it is said, beside a round wall a few fit tolerances under the room (decision 4178). There the round has to clear the end of the face beside it by the
  tolerance; at an open chain's end it may come just to it (decision 4173).
- **`EdgeFillet.Along(edge, law) with { EndRadius = … }` or `with { Radius = … }` throws**: a law is the whole of the radius.
- `TaperToFit` is nowhere more than the room and nowhere less than nine tenths of the least room, and is smaller over more of
  the chain than where the radius doesn't fit (its law is a cubic of eight spans).

#### Changed: a fillet's radius to `EndRadius` is linear

- **`new EdgeFillet(edge, r1, r2)` now runs straight from `r1` to `r2`,** as its documentation said. It built OCCT's S-shaped law,
  slower at both ends and steepest in the middle, so a fillet with two radii changes between its ends (its radii at the ends are the
  same): for an edge rounded 2 to 5, by up to 0.16 in radius. **To upgrade:** nothing, where the straight run was wanted; to keep the shape it had, give the cubic with control radii r1, r1 + d/7,
  r2 - d/7 and r2 (d = r2 - r1): `RadiusLaw.Spline(3, [0, 0, 0, 0, 1, 1, 1, 1], [2, 17.0 / 7, 32.0 / 7, 5])` for 2 to 5.
  `RadiusLaw.Smooth(r1, r2)` is the S-curve level at both ends. It also runs along the whole chain of tangent edges, where it ran along the edge given with its neighbours
  at the nearer end's radius, and starts at the start of the edge as given (a reversed edge's own start), where it started at the curve's
  (decision 4161).
- `EndRadius`, or `Radius` with one, may be 0.
- **Two radii that built before and are now refused**, each because the radius runs along the whole chain of tangent edges:
  round a **closed chain** (a rim, a loop of lines and arcs) `new EdgeFillet(edge, r1, r2)` with different radii fails with
  `fillet.law-not-closed` (give a `RadiusLaw.Spline` that ends at
  the radius it starts at); and on a chain **given a varying radius on one edge and a constant radius on another** it fails
  with `fillet.conflicting-radii`, where the varying radius ran along its own edge only (give the chain one law). Edges of one
  chain each given a constant radius build as before.
- A boss or a rib standing on a face wholly inside a two-radius round was deleted without a word; it is now refused
  (`fillet.too-large`, saying where the round meets its foot; decision 4167).

#### Fixed: a fillet or chamfer of a round edge that ends at a flat or a keyway

- **The round edge of a shaft with a flat, or of a bore with a keyway, is now blended all the way** (decision 3751). Where the size reached the depth of
  that cut, the blend left the arc in a straight line and left material: 1.4 % too little was taken on a shaft of radius 10 with a flat 1 deep, chamfered 1.5,
  and 55 % too little with six such flats. OCCT does the same. It is now what blending the edge before making the cut gives, and larger sizes that failed build too.
- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; decision 3750), where that can't be done, as at a wall that an arc meets at a slant or a rib on the flat:
  the result is as before, and leaves material. A smaller size, or blending the edge before adding the wall, gives the right shape.

#### Fixed: SVG arcs near a half turn, and the sight-line check on lines that lie on lines

- **Fixed: `Svg` wrote a circle as two half circles, which a reader draws off by the square root of the rounding** (0.1 mm
  at a radius of 10): an arc of more than a third of a turn is now written in pieces of a quarter turn or less, and a flat ellipse as cubics (150 x 0.1 was
  drawn 1.09 off) (issue 268; decision 3764). **Results change:** the text of such a path; the curve is the same.
- **Fixed: `DrawingOptions.CheckVisibility` refused a right page** where a covered line lies on one rightly visible, as
  where two pipes cross (issue 270; decision 3765).
- **New: `DrawingOptions.IncludeSeams`**, true by default: false leaves out `LineKind.Seam` lines (issue 270; decision
  3763).

#### Fixed: a hollow with edges off its faces came out valid and wrong

- **`Hollow`, `ThickSolid` and `Offset` refuse a result with an edge that really lies off a face it bounds**, though the edge's own tolerance hides it
  (`kerf.invalid-result`, with the values `gap` and `tolerance`; decision 3777). The public `OffsetVolumes.Check` and `CheckFaces` ask the same, for what a
  repair makes of an offset, and the new `OffsetVolumes.CheckEdges(input, distance, result, operationName)` asks only that. Two
  bosses of radius 10, 15 apart on a block, hollowed by 4.9 with mitred joins and the bottom open, came back from the repair as 148136.25 where
  141290.22 is right. 0.13.1 refused it. An edge with a large tolerance that does lie on its faces is still only warned of.
- **An offset with no join at a sharp corner where a face meets itself is refused too**, with the corner's place and what to do: draw the closed curve as
  two edges that meet at the corner. A prism on a closed B-spline with a corner of 90 degrees at its seam, offset by 0.3, came back as 60.2212 where 60.3085
  is right, in 0.13.1 as well; its side face alone by 0.3 or -0.3 likewise (decision 3777).

#### Fixed: Booleans of round wires and rings that ignored each other (issues 207 and 224)

- **Fixed: a bent round wire sunk into a ring could come out of a union as two solids, and a cut could take nothing off,
  with no error** (decision 3778). Where the curve in which two tori cross ran over a seam, its short piece past the seam
  could be missed. It is now found. OCCT 8.0.1 has the same fault.
- **Fixed: a straight wire through a ring could be left out of the union, or its hole not cut, where the ring's seam runs
  through the crossing** (issue 224; decisions 3778 and 3782). The same mend finds the short piece past the seam where a
  cylinder, cone or sphere crosses a torus or a spline surface. A line that stopped at a point another line had marked could
  also end on the wrong line, 3.0 away on a ring of 40 by 1.5; it now ends where it stopped. OCCT has this fault as well.
- **Fixed: a union of several solids could leave one of them whole through the others, with no error** (issue 224; decision
  3781): the check compares the volumes of all the inputs together, so what one tool shared hid what another didn't. It now
  also fails (`kerf.invalid-result`) where two solids of the result go through each other, unless the overlap is thinner than
  about 0.2% of the smaller solid's size, or a small corner.
- **Fixed: a small ring cut from, joined to or crossed with a larger one could take 7.13 too much**, by where its seam lay
  (issue 235; decision 3778).
- **Fixed: a small ball cut from the side of an oval bar could run on without end** (issue 241; decision 3779). It is now
  refused in about 2 s (`boolean.section-edge-lost`); the right cut still isn't made.
- **Fixed: a ring round an oval bar could be joined at one end of the oval only** (issue 243; decision 3778). Its cut, union
  and common are right.
- **Fixed: a ball half in a bar could be taken whole, and one of four ball feet left unjoined, with no error** (issues 242 and
  244; decision 3779). Both now fail with `boolean.section-edge-lost`; the feet joined one after another are right.
- **A ring and a shank as thick as its tube** (issue 248; decision 3779): rings of 8 by 2 and 12 by 3 now fail, and one of 8
  by 1 is right.
- **Known limit:** a union of several can still lose part of one tool with nothing said: a ring against a cylinder's side, with
  a pin elsewhere (one row of issue 236). Join them one at a time.
- **Fixed: a pipe shell round a right corner could leave the two tubes untrimmed, through each other** (decision 3778), where
  they cross over their seams, as an elliptic profile's can. OCCT 8.0.1 does this too.
- **A union, cut, common, split or partition whose faces cross but aren't divided there now fails**
  (`boolean.section-edge-lost`, checked or not; decision 3779). Before, the edge could be in the result without dividing
  anything, and the check took it for kept. Splits and partitions are now checked too, and an unchecked section fails where
  its curve stops while the faces go on crossing.
- **New warning `boolean.section-edge-undecided`** (`BooleanDiagnostics.SectionEdgeUndecided`; decision 3779): two faces cross
  where the result isn't divided, but the parts there are too thin to say whether anything is missing. The result stands.
- **Results change:** some Booleans that succeeded now fail. In nearly all we found, the earlier result was wrong; a few were
  right to within a sliver that wasn't divided (6e-7 of volume and less), or came from an input with very loose tolerances.
  Many more that failed, or were wrong, are now right.
- **Upgrading: if a Boolean that succeeded now fails with `boolean.section-edge-lost`**, its earlier result most
  likely wasn't divided where the message says the faces cross. So don't go back to the old result: compare its
  volume with what you expect. To get a right one:
  - leave `CheckResult` on, the default: a checked union, cut or common is made again in other ways before it fails;
  - look at the point the message names, and move or resize one input a little if the faces there only graze each other
    or nearly coincide;
  - if an input carries loose tolerances (an imported file with 1e-3 of its size, say), heal it or tighten them first;
  - try a small `FuzzyTolerance`, or cut and join in another order.
  - `TryGetInvalid` still gives the result as it was made, if you want to look at it.
- **Known limits** (decision 3780): a union with `CheckResult = false` can still take a solid that touches another for a hole
  in it. The checked union, the default, was right or refused in each case found.

#### Fixed: a chamfer cut past the end of its edge into the wall the edge ends at

- **Fixed: `Chamfer` of an edge that ends at an upright standing on the part could cut on into the upright, valid and
  without a word** (decision 3783). It happened where the edge runs away from the upright at a slope, or the upright's
  front leans out over it: OCCT carries the chamfer on through the faces round the edge's end. The chamfer now stops in
  the plane of the upright's side (or on its surface, where it is curved). The same holds for a concave edge, whose fill
  ran on past the wall it ends at. All sizes: one length, two lengths, a length and an angle.
- **Upgrade note: chamfers whose edge ends at a wall can come out smaller.** A slab with its corners cut at 45 degrees
  under an upright: 32607.95 before, 32608.370 now. In the worst case measured the chamfer took 9.255 where 4.023 is
  right. Edges that end square to a wall with a level edge are the same to the last bit, and so is every chamfer that
  doesn't end at a wall.
- **Between two walls, one on each face, the chamfer stops at the facing one**, which the edge runs into most squarely,
  whatever the chamfer's lengths. There is no setting for it. Where it runs into both as squarely, it runs on to the one the cut
  meets, as in 0.13.1.
- **Some that were refused now build:** 11 of 206 refused single edges in 80 random bodies. None that built is refused.
- **New warning, `fillet.past-edge-end`** (`FilletDiagnostics.PastEdgeEnd`; decision 3784): the chamfer still runs on past a
  wall its edge ends at, where Kerf can't stop it yet, as at a wall that reaches less far down beside the edge than the
  chamfer does (7 for 4). It was silent. It looks only at edges that end at a wall.
- **Fixed: a chamfer at a post with sides narrower than the chamfer is wide was cut short at the first side's plane, with
  nothing said** (decision 3790): a hexagonal post flush with a slab's front, radius 4, chamfer 3: 56.18 for 61.60. The chamfer
  goes on to the post's next side, as in 0.13.1, and at a hollow of that shape no longer has a false `fillet.past-edge-end`.
  Two lengths or an angle there, which 0.13.1 refuses and which came out short, are refused again. So does one at a post over
  the slab's end, on to that end: 117.00 for 120.84.
- **`fillet.past-edge-end` is also given where the chamfer is wider than the whole post**: it stops in the plane of the post's
  first side, carried on past the post, unless that side is square to the edge, or ends the chamfer on one of its two faces (decision 3790). It was silent.
- **Fillets are not changed**, nor `Kerf.Engine`'s own chamfer builder, which stays as OCCT's.
- **Known misses, not new, and silent:** a nook, a wall on each face of the edge square to it (3.972 for 4), and a round upright
  that overhangs the slab with its underside level with the edge's end (4.791 for 4.349), and an edge that turns inwards from
  the slab's front below a leaning upright (1.920 for 1.885). Half the rim of a cylinder that
  ends at two walls is still refused.
- **Fixed: a small chamfer at a round boss's foot could run on past the foot's end, along a step that begins there, with
  no warning** (decision 3786). It now ends at the boss's end where the boss is flush with the bar's, and warns
  (`fillet.past-edge-end`) where it can't be ended there. The same edge in a pocket of that shape, cut past its end
  at every size, warns too. The same check, and so the same warning, holds for fillets.
- **Fixed: a chamfer or fillet at the foot of a boss that stands on a floor and hangs over its end could run on past the
  foot's end over a step, with no warning**, where the boss's underside is level with the floor (decision 3788). It warns now.
- **Fixed: a fillet at the foot of a boss flush with a bar's end, by a step that begins there, ran on over the step**, with a
  warning (decision 3791); 0.13.1 was right. It ends where the boss does again. A chamfer of such a foot is made faster too.
- **A chamfer at a post with rounded corners is made as at one with sharp corners** (decision 3792). Where the post's side leans over the edge by less than 45
  degrees, the new rule for narrow faces refused it with `fillet.too-large`; 0.13.1 built it right.
- **`fillet.past-edge-end` is no longer given where a blend ends at one face after another at its edge's end, each line of it at just one** (decision 3793), as
  at an edge that ends at a short side with a steeper one behind it. The blends are as they were.
- **New warning: a fillet or chamfer whose end cuts into the part says so** (`fillet.past-edge-end`, decision 3789), as at the
  foot of a round boss that comes to a leaning side at a tangent. The shape is as before, and is wrong at that end.
- **New warning: a fillet at the foot of a round boss flush with a bar's end says so where it runs on over a step beside it** (`fillet.past-edge-end`, decision 3794), where
  the step's side turns away from the foot. The shape is as before, and has too much at that end.

#### Fixed: points that classified on the wrong side of a solid

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, where the line that decides it
  missed a crossing on a surface of revolution (decision 3803), crossed inside the tolerance of a loose edge or
  vertex (decision 3804), or crossed an edge just behind the point (decision 3805). `Distance` gave the wrong side at such a point, and Booleans were refused, or gave a wrong
  result, on five parts of OCCT's corpus. Crossings with surfaces of revolution and extrusion are now proved along the
  swept curve, for every line and any distance from the origin (decision 3806). A point beside a very loose edge may now be undecided, `measurement.classification-unknown`, where it was
  answered before: 2 of 868,000 tried.

#### Fixed: points by an offset wall that classified on the wrong side of a solid

- **Fixed: a point near the edge of a hollow's inner wall could classify on the wrong side, with no diagnostic**, where the wall is an offset surface
  (of a revolved or extruded curve, or of a B-spline surface). The line
  that decides it could miss its crossing with the wall, and since decision 3803 a second line could agree by running along the first. Such crossings are now proved
  where that is quick (decisions 3807 and 3809), and a line along one already asked no longer counts as a second (3808). Nor does a line decide that leaves the solid through the
  sliver a gap in a face's outline cuts off it (3810).

#### Cancelled at once, and somewhat faster: an edge that lies along a curved face

- **Fixed: a Boolean or a chamfer with an edge along a curved face could be deaf to a cancel or a time limit for 20
  seconds and more** (decision 3823). Such an edge can give the intersection of a curve and a surface a quarter of a
  million points to start from, and they were put in order by OCCT's bubble sorts, whose work grows as the square of
  them. They are now sorted in the same order, to the bit, and a cancel is heard there. The results are the same. **Such
  a call can still take minutes, or longer,** where nobody cancels it. An obround pocket (23 by 12, 3 deep) with its rim
  chamfered by its whole depth went from 434 to 288 s; two ordinary rounded pockets chamfered by theirs (24 by 16 with
  corners of 5, 4 deep; 30 by 20 with corners of 3, 5 deep) took 22 and 24 minutes, and came out right; a hundredth
  less than the depth took 3 seconds. They can be cancelled.

#### Fixed: a round lost on a part placed far from the origin

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (new since 0.13.1, which refused these; decision 3824). They are now built, and a fillet's or a chamfer's result that still has an edge asked for,
  as sharp as it was and all along, is refused.
- **Fillets that were refused only because the part is far from the origin now build** (decision 3825): one that fails further than 64 times the
  part's size away is tried once more near the origin. Such a failure takes two to four times as long.
- **Fixed: a fillet or a Boolean could run for minutes or longer where two curved edges lie side by side just past the tolerance**, about 3e-7 apart, and
  couldn't be cancelled (decision 3826), as where a round leaves 3e-7 of a tube's wall. 0.13.1 did too.
- **Fixed: a fillet or a Boolean of two faces that all but lie on one another could take most of a minute to hear a cancellation** (decision 3828).
- **A chamfer's work limit now stops a long search for where two edges meet** (decision 3830), so that some chamfers that took minutes to be refused stop with
  `fillet.work-limit-reached`. What was built is the same.

#### Fixed: parts far from the origin

- **Fixed: Booleans of parts placed 100 m and more from the origin made shapes that wouldn't mesh**
  (`mesh.faces-refused`; decision 3831). About half of those tried with curved faces were refused.
- **Fixed: principal moments of a part drawn far off were wrong, without a word** (decision 3833), from 1 km for a part
  of 30 mm and from 100 m for one of 1 mm, by up to 67%. They are now worked out about the middle of the part. Moments and
  centres near the origin can move in their last digits (a compound's by up to 1.6e-6 of their size, which is as closely as
  they are integrated); lengths, areas and volumes don't.
- **Fixed: `Bounds` was too large for some curved faces far off**, by up to 7 mm at 100 km (decision 3835). The box is
  worked out near the origin and moved back. A box further off than 32 times its size is rounded outward by its last digits,
  so that it is never short of the shape; a nearer one is as before.
- **Fixed: `Validate` and `IsValid` called some sound parts placed 1 km and more from the origin invalid** (decision 3834; 38 of 576 tried). A shape is now
  checked without its own placement, which can't make it wrong.
- **New warning `exchange.precision-lost`** (`ExchangeDiagnostics.PrecisionLost`; decision 3836): STL, 3MF
  and glTF hold points in seven digits. Where that moves a mesh's points by more than its deflection, the writer says so,
  and how far: for a part far from the origin, and for one whose pieces are far apart. The file is written as before.
- **glTF: a part further from its own origin than 256 times its size keeps its shape** (decision 3837). It is written
  about a point near it, its node's matrix holding the distance; and a part whose solids are too far apart for its deflection
  has a node for each. Files of other parts are the same to the byte.
- **STEP: coordinates of 100,000 and more are written with every digit they need** (decision 3838), where 13 were written. A
  cylinder drawn at 10 km or a ring at 100 km came back not valid, and parts came back microns off. Files of parts with
  such coordinates are a little longer.
- **Fixed: calls that left a shape's placement out** (decision 3832): taking a 2D fillet or chamfer off a placed face,
  removing a wire's loop on a placed face, normals made to agree across edges on a placed mesh, points scattered over a face
  whose surface has its own placement, and the triangles written beside a STEP file's faces.

#### Fixed: fillet corners filled with a patch that wasn't the round

- **Fixed: where two fillets meet at a corner, the corner could be filled with a patch that stood off the round, valid
  and without a word** (decisions 3839 to 3846). The patch was out by 0.16 to 0.78 of the radius, and the result had
  one face more than it should. You met it in four ways:
  - rounding an edge longer than about 30 to 50 radii that ends under a curved top, together with the upright edge at
    its end. A block 10 wide and 50 deep under a curved top, rounded by 1, took off 3.827 where 3.949 is right;
  - rounding two edges by different radii at the corner of a box under a cylinder;
  - rounding two edges of nearly the same slope under a curved top, which touch the upright edge 10 to 30 fit
    tolerances apart. The smallest case found: a 10 mm block with a quadratic Bézier top, radius 1 and a gap of
    1.2e-5, took off 0.0057 mm³ too little. Most often this one was refused, with "Not closed" or "Bad orientation";
  - rounding the edges of a surface fitted in patches with creases between, where the fillet's end is known to less than
    the gap: a 7 x 7 bump on a 10 mm slab at radius 0.1.
- **Results change:** these corners now build as the two rounds meeting in a mitre. Of 24,000 corners of ordinary parts
  165 were wrong before; 162 of those now build right
  and 3 are refused, 109 that were refused now build, and no other corner changed. Chamfers find their corners the same
  way, and those that were refused for the third reason now build.
- **A patch that isn't the round is refused** (decision 3843): where a corner of two rounds is still
  filled, the patch is checked against the rolling ball. A cylinder cut by a plane with a big round was 0.73 of the
  radius out by another way, and is now refused. So are a top edge and the upright edge under it where the upright edge is nearly smooth
  (its faces at 172 degrees), whose patch was 0.5 to 0.63 of the radius out, and OCCT's own cases blend/simple/W4 and
  blend/tolblend_simple/F4, whose patches were folded and outside the body.
- **The same check covers fillets of a changing radius, and the end of a single fillet among flat, cylindrical, conical, spherical
  and toroidal faces,** at corners of three edges. Patches there
  were 0.07 to 3.9 of the radius out, on hulls, cut cones and crossing cylinders, and are now refused.
- **Fixed: two small chamfers of different distances could be wrong at their corner, by the order of the edges** (decision 3845).
  0.0014 and 0.0018 on a cube were out by a fifth of the smaller; they are now exact. Chamfers whose contacts on the third edge
  are up to 1e-3 apart can change slightly.
- **Native OCCT 8.0.1 has the first and third of these**, with the same figures.
- **Known faults, not new:** corners between a convex and a concave edge, knees (two fillets about an edge of the other
  kind) are not checked, nor are corners of more than three edges, where OCCT's blend is typically 0.2 of the radius off the ball. 79 of 1,920 corners of domed boxes and 671 of 5,169 corners in
  STEP files are refused for other reasons, as before.

#### Fixed: checking some sweeps and lofts for crossings ran out of memory

- **Fixed: a sweep with a long flat side beside a small rounded corner could take gigabytes, or all the memory there was,
  while its result was checked** (decision 3847; in every version with the check). A gutter of radius 0.1 round one corner of
  60° between legs of 30, set down slantwise, ran out under 4 GB; so did an off-centre rectangle of 0.72 by 0.24 round a
  closed path of ordinary size, as one of its sides passes 0.04 from the path. The check now takes about the same memory
  whatever the sides' length: 14 MB for that whole sweep, legs of 30 or of 30,000.
- **Faster:** over 3,400 random sweeps the check took 94 s in all, where it took 650 s; on small ones it takes about as long
  as before. A ruled loft with many small faces beside a long one, or a sweep of a section of many sides along an arc, is
  checked in under half the time: 7 s for a gear's section of 25 teeth, not 130 s.
- **Every answer is the same**, the message and the place it names included, wherever the old check finished (decision 3848).
- **New refusal: a check that isn't finished says so** (decision 3849). A shape with so many pieces close to one another that
  the search reaches its work budget is refused with `construction.sweep-folds` or `construction.loft-folds`, the message
  saying that the search for a crossing wasn't finished. No shape of the tests uses a thirtieth of a limit; a gear's
  section of over about 130 teeth along an arc does pass it, where the check used to take over 700 s for 50 teeth.
  The refusal gives the limit it reached. The pairs of pieces the check keeps are bounded, at about 1.2 GB for the whole
  process; the rest of its memory grows with the number of faces, as before: by about
  57 KB a face in ruled lofts, and more in threads.
- **Cancelling** stops the check at every stage; the part that filled the memory didn't look.

#### Fixed: rounds that overlap a neighbouring round

- **Changed: two feet, or two holes' mouths, whose fillets overlap are now always the two joined**, whichever is made first and in one call or two
  (decision 3850, which corrects 3993). With the larger first, the smaller's ball could be rolled on up the larger's round instead, and as a gap grew the
  part went from one to the other, by up to 0.16 in volume on bosses of radius 6 and 3. Bosses with bores in them are the same.
- **Fixed: a fillet beside another round it overlaps could keep both whole where they cross** (decision 3851): valid, nothing said, and
  what the two share in the volume twice, up to 0.13 of 46,713. Such a call now gives the right part or fails.
- **Where the two can't be joined the call fails** with `fillet.reaches-feature`, or `fillet.failed` for one call, saying that they overlap. Those are
  mostly rounds that only just do: a radius a tenth larger often joins, and one a tenth smaller is often clear.
- **Feet that overlap are built in one call** (decision 3853): round, square or slots. They failed with `fillet.failed`.
- **Upgrade note:** some calls that gave a part now fail, or give the two joined where they gave the ball. In 12,994 tried, 371 that now
  fail had the overlap twice, 313 were the ball with no join to be had, and 86 only just overlapped, 85 of them the ball by less than 1.2e-4 in height.
- **As before:** beside a wall's round, a bend, or a boss that hangs over the plate's edge, a smaller fillet made second still rolls on up it.
- **Known miss:** `Fuse` called on its own on two such feet can count the overlap twice, with no warning.

#### Fixed: a fillet or chamfer of one size could delete or cut what stands past its edge's end

- **Fixed: a lug, tab or plate at the end of the edge, flush with a face beside it or on a rounded corner, was taken away whole or in part
  without a word** by a constant radius or a chamfer (decision 3867; as in 0.13). Taken whole, it is now refused, `fillet.reaches-feature`. Taken in
  part, the result is as it was, with the warning `fillet.past-edge-end`.
- **New warnings on results that don't change:** a fillet or chamfer deeper than a step past the edge's end goes on over the step's lower part, and one
  past a notch over the notch's far side. It now says so (`fillet.past-edge-end`), as fillets of varying radius did. Kerf can't tell a step meant to be
  rounded from a lug that isn't. A fill in an inside edge says so where it goes on over a lug flush with the floor.
- **Fixed: a slanted hole across an edge's end could be filled in** where most of it, not all, was in the round. Refused.
- **Also with more than one edge asked:** a second edge that meets the first at a corner doesn't hide what the first takes past its other end, nor does one on the lug itself or on the end face, nor a post or pin at the edge's own end (decision 3872). A gusset
  whose slope starts at the edge's own end is said to be cut where it's narrower than the blend. A wider one is a slanted end, and the blend goes through it with
  no warning (decision 3870).
- **Fixed: a fillet could run for minutes and not stop when cancelled**, where the Boolean that puts a hole or a pin back on the blended part was tried with a
  fuzzy value nearly as large as the part. The points it then finds on one line are counted, and too many refuse it. The loop, and the walks along a blend, stop when cancelled (decision 3871).
- **Fixed: a small blend on a lug and a large one on the edge it stands at the end of**, asked together where the algorithm fails and the blend is cut as a region, could take a large notch out of the part (231 of 96,000), with only
  `fillet.through-wall` said. Refused (decision 3873).

#### Fixed: every edge of a bar with a round boss as wide as it, rounded in one call

- **Results change** where the boss's rim is among the edges and its seam meets the foot (decision 3875): the gallery's cast bearing unit now
  has a volume of 74743.729, and not 74746.670, which was valid and wrong, without a warning, at the four places where the boss's wall runs into
  the bar's sides.

#### Fixed: rounds and chamfers refused for a crossing or an overlap that isn't theirs

- **A body of a compound can be blended where it already overlapped another**, a solid, an open shell or a sheet (decision 3876). It was refused as crossing
  the other body. A blend that newly runs into a body is still refused, also where the two already overlapped somewhere else.
- **A convex and a concave blend near each other build where a corner's blend ends one before it reaches the other** (decision 3877): a rib's foot, its
  upright and a hole's rim level with it, chamfered together, or edges of a slot's floor that meet at an angle.
- **An edge beside a narrow flat that bends by a few degrees is rounded and chamfered over the bend as before** (decision 3878): the check of what a blend takes refused it.
- **Fixed: the check for crossing faces could end the program** (stack overflow) on shelled parts with spline sides (decision 3879).

#### Fixed: a false warning on a rim with a notch across it

- `fillet.past-edge-end` was given for a rim with a keyway where the blend reaches the keyway's walls or floor, though the result was right. It isn't now (decision 3883). No result changes.
- Such a chamfer that is too large was refused with `fillet.too-large` and a limit that was too small: 1.604, where 1.89 builds right. It is now refused with `fillet.off-round` or `fillet.failed`, without a limit.

#### Fixed: hollows refused that can be made, and rooms lost with nothing said

- **More hollows with openings are made** (decision 3885): open at a step's riser, at a wall of a pocket or of a hole, at the side of a rib, round bosses, at two sides that meet. They were refused.
- **Solids whose faces are rational splines, as in many STEP files, are offset and hollowed** (decision 3884). A face with doubled knots was refused as creased, though it runs on smoothly.
- **Results change: an offset or hollow with a room filled in, or an opening left shut, is made another way or refused** (decisions 4088 and 4089), and the error says where the room was. A room is told at a hundred-thousandth of the wall's depth, whatever tolerances the solid's faces record. Where the check can't tell, the result comes with the warning `offset.unverified`, which says why and, where it is known, the place and depth.
- **Results change: `ThickSolid` gives a hollow that falls into separate solids, all of them in one result, with the warning `offset.not-connected-shell`**, whose value `solids` is their number (decision 3889). It was refused before. A wall outwards is still refused, and says why. `Hollow`, which gives one solid, still refuses it and says so.
- **New: `OffsetVolumes.InMitres`** (decision 3886), which `Kerf.Modeling`'s check of a hollow uses.
- **Results change: a hollow with wall left beneath an opened flat face, beside a step, boss, rib or keyway lower than the wall or slanting towards the opening, is refused** (decision 3890). The error comes first and says where, how high the rise is, and that a thinner wall may work.
- **The check for wall left beneath an opening takes less time**, with the same answers: places no face above can reach, and those beside one flat face, aren't measured (decision 3890).

#### Fixed: the history of drafts, fillets, chamfers and offsets

- **Fixed: a fillet or chamfer could call an edge or vertex removed that is still in the result** (decision 3894).
  Over 300 random parts, 109 of 5,370 edges a fillet kept and 115 of 5,359 a chamfer kept were lost this way.
- **Fixed: a draft said nothing of edges and vertices** (decision 3895). Its history now says what each became.
- **Fixed: an offset could tie a vertex to one far from it** (decision 3896), such as the other end of a cylinder's
  seam, more than 12 mm away in one case. Where the right one can't be told, the history now names none, and doesn't
  call the vertex removed.
- **Fixed: a round offset called the edges and corners its faces' offsets still meet in deleted** (decision 3896):
  every edge of a box offset inwards, and every concave one outwards. The new edge is now generated from the old, where the
  two faces share one edge before and after, in the same place along both; otherwise what became of it is unknown, not a deletion.
- **Fixed: a fillet or chamfer done in several steps lost the removal of an edge or corner that had generated something**
  (decision 3894). The histories of Booleans, sections and splits, `ShapeHistory.Then` and `Compose` are unchanged.
- **Results change:** histories only. The shapes made are the same to the bit.
- **Known misses:** a new rim edge of a fillet that runs along an old edge isn't named from it.
- **Cost:** on a busy machine, the fastest of two or three rounds: a mitred offset 37 to 44 ms, `OffsetFaces` 30 to 40 ms and a
  round offset 131 to 150 ms on small parts. Drafts, fillets, chamfers and a 100-hole plate differ by less than the noise.

#### Fixed: hollows that were still wrong with nothing said

- **Two faces that meet in two places are offset with mitred joins** (decisions 3898, 3899): overlapping bosses, a rod with
  a flat, a lens. A block with two overlapping bosses, hollowed by 2, lost both from its hollow, or was refused, as the
  cylinders' seams lay.
- **A wall open at one side is as thick as asked all round** (decision 3901, GitHub issue 180): a hopper gave 0.66 where 2.6
  was asked, with the intersection join. It and its like are made right.
- **Results change: some walls that came out wrong are refused**, and the error says where (decisions 3901, 3903, 3904): shells
  outwards of blocks whose slanted groove runs out through a rounded edge, up to 1.4% out in volume.
- **A room lost from an offset inwards is found beside spline faces and concave edges too** (decisions 3902, 3905), and refused.
- **A room beside an opening that doesn't reach it is no longer lost with nothing said** (decision 3904): a slotted block opened
  at the slot's side, its walls more than half the block below the slot, is refused.
- **Mitred offsets that lose or fill in a room are refused** (decisions 3898, 3901, 3902, 3904): a round boss with a rib, a
  countersink beside a hole, a gap that a wall outwards closes.

#### Fixed: a Boolean with a ball whose pole comes near a side could run for days

- **Fixed: a cut or common with a sphere whose pole comes near the other shape's surface could run for days, and no
  time limit stopped it** (issue 247; decisions 3907 and 3908). An end of the section beside the pole was moved 1e13
  round it, and the face built there was searched one turn at a time. A face whose curves run over more than a million
  periods of its surface is now refused, with a message that says so, as is a section moved more than five turns round
  one (issue 241).
- **Results change: some Booleans of solids that were refused are made.** Where every other way of making a Boolean again
  fails, it is made once more with its spheres turned if a pole comes within a hundredth of the radius of the other
  inputs, and kept only if points about each crossing show it is right (`boolean.retried-with-spheres-turned`; decision
  3909). Of 24,000 random Booleans with small tools at seams and poles, 133 of 508 refused before are now made. Sheets,
  wires and solids of one side that may overlap are refused as before.
- **A Boolean made after such a refusal is proved right or refused** (`kerf.invalid-result`; decision 3911): it must hold
  what it should at points, with no tolerance grown enough to hide a part of it. One given says so with the new warning
  `boolean.curve-ran-away` (`BooleanDiagnostics.CurveRanAway`). `RetryWithSpheresTurned` can give an invalid result for it.
  A sheet can't be proved so, and is refused: 2 of 15,600 random sheet Booleans that came out right before.
- **A time limit or cancel stops a Boolean sooner** (`Cancellation.Within`, `Use`; decision 3910). The token is now also
  looked at between a Boolean's parallel jobs, inside its curve fitting, where 1.2 s could pass without a look, and in the
  mesher's triangles, where 19 s could.

#### Fixed: a cone or cylinder whose seam is a segment in its parameters couldn't have its faces moved

- **Fixed: `OffsetFaces` and hollows refused a sound cone or cylinder for how its seam was written** (issue 226; decision
  3914). Where the seam's curve in the face's parameters was a segment (a Bezier or B-spline of degree 1, as lofts and
  some files have) rather than a line, moving the side, or a face beside it, was refused ("the moved faces don't make one
  solid"), and so was hollowing it with a branch or a bore. Such a segment is now read as the line it is. Shapes already
  saved, and STEP files, with such seams work too.
- **Fixed: the same for the kernel's ruled lofts** (`Sweeps.Loft` with `Ruled`; decision 3916), of circles, and of outlines
  with lines and arcs: their edges from section to section are now lines run by their length, as a primitive's are. Drafts
  of such lofts build too. **Results change:** the parameter of such an edge runs from 0 to its length, where it ran from
  0 to 1; its points are the same.
- **Fixed: cones and cylinders on one axis that meet at under 5.7° are offset exactly** (issue 249; decision 3917), whatever made them. Hollows,
  mitred offsets and moved faces of such posts were refused, or built with a tolerance grown to the gap between their offset
  sides. **Results change:** the volume by up to a few millionths, to the exact one; a wall round a slight dent has a narrow round
  face there; the `offset.tolerance-grown` warning goes. The inner edge of a pot that
  bends slightly now lies where its walls cross, so its inner wall is meshed within the deflection (issue 246's pot).
- **Fixed: a draft of a face that runs smoothly into one not drafted with it could be wrong, and said nothing** (decision 3918),
  where their edge isn't marked smooth: the face beside stood past the drafted one. It is now refused
  (`feature.draft-face-failed`), naming both faces. Draft the faces it runs into along with it.
- **Fixed: a draft of a side made of bands in one plane, or on one cylinder or cone, marked smooth where they join, was refused**
  (decision 3920). The bands are drafted as one, and the joints stay in their planes.
- **Fixed: a draft of a shape with some hundreds of smooth sides ended the process with a stack overflow** (decision 3921), such as
  an extrusion of 700 sides. Any number of sides is drafted now, and `Cancellation` stops a long draft.
- **New: `HealingOperations.MarkSmoothEdges(shape, tolerance)`** (decision 3919): the shape with its edges marked smooth where
  their two faces run on into each other within an angle all along it (1e-12 radians by default): proved, not
  sampled, for planes, cylinders, cones, spheres and B-splines along a line of their parameters; any other edge is left. Drafts go on over such an edge, and drawings
  give it as `LineKind.Smooth`, or `Seam` between two pieces of one surface.

#### Fixed: lofts overlapping themselves at an edge, a corner or a crease built valid

- **Fixed: a loft whose parts press into each other along an edge could build valid, without a word**
  (`construction.loft-folds`; decision 3922). These were known misses: a smooth loft whose
  sections have a corner at their seam pointing at another part of the loft (valid at overlaps up to 2.9e-2 of its
  size), a ruled loft whose legs touch at the circles between its faces (up to 2.9e-3), a loft that closes in a sharp
  crease and crosses itself right beside it, and a loft whose end ring presses into another turn of it. A checked loft
  is now also tested along every edge between its faces and every seam: the edge against the other parts of the result
  near it, and the two sheets either side of a crease against each other. Each of the four is refused at every overlap
  tried above the tolerance, at the size and a thousand times it, and says which: "passes into another part of itself
  at an edge" or "passes through itself beside the edge it closes at", with what to do about it.
- **Results change: some lofts that built are refused.** Of 8,000 random lofts closing in a crease 33 more are refused
  (each crosses itself beside the crease, by 3.6e-7 to 4.5e-4 of its size on slices across it); of 560 with cornered
  sections 24 more (22 measured overlapping, one crossing beside its seam, one folded at its end ring). No loft of 600
  with sections that come close to themselves at a notch, a slit or a thin wall changed, and none of 400 round ones but
  the three with contact.
- **Cost:** a checked loft takes 1.04 to 1.38 times as long (round sections 1.04 to 1.09; sections with corners and
  ruled lofts 1.13 to 1.38); the lofts of the kinds fixed, up to 1.6 times. A ruled loft of 40 edges and 80 sections takes about 1.6 times as long and
  allocates as much as before.
- **Known misses, not new** (decision 3922): two kinds of contact can still build valid, without a word. A flat end of
  a loft pressed onto a flat side of the same loft builds up to 1.0e-3 deep on a loft 16 long (it built up to 3.2e-3
  before), and near that depth the verdict can change with where the loft is placed. A loft to a point can push its tip
  into its own side by up to 1.8e-3 at size 16.5, as before. Leave such ends more room than that.
- **The advice beside a crease** says to open the angle or use fewer sections: more sections make such a crossing
  worse. The same message covers a side that overshoots an end section and a section that crosses itself.
- **Not covered:** sweeps (`construction.sweep-folds`) are checked as before.

#### Fixed: face moves and drafts refused where the solid gains or loses a face, edge or corner

- **Fixed: `OffsetFaces` refused a face moved past a notch or a hole beside it**, a face that touches another in its plane at one
  corner, one piece of a split face, and a top beside a boss that hangs over a splined side (decision 3923). What the face passes
  through is now added or taken away. A move that would leave a pit, a fin or a ledge standing on its own is refused (decision 3931). What these
  ways may do is limited by counted work, the same on any machine, and a refusal says so where that stopped it (decision 3929).
- **Fixed: `Draft` failed where the drafted face goes past where its neighbours meet**, past a hole near its rim, or in under what
  stands on its rim (decision 3924). Where neither way makes it, the error says what stopped each.
- **Fixed: `Draft` gave a solid that passed through itself, and nothing said**, where a face is drafted in through a hole that isn't
  beside it. It's now made right, or refused with the faces that meet (decision 3924).
- **Fixed: `OffsetFaces` could lose the last nick of a hole or notch a round side moves in past** (decision 3923).
- **`Draft` of a compound is refused where a solid of it would pass through itself, and of a shell warns `feature.unverified`** where it
  may (decision 3927). `Draft` gives the same warning where it can't settle whether a solid it made passes through itself (decision 3924).
- **Fixed: `OffsetFaces` and `Draft` could leave part of a slot's or groove's floor standing out of the moved wall**, or a pit in a wall
  moved out across a rib's top, where the floor slopes, is stepped or bulges and comes out at a face beside the wall. The solid was
  valid and nothing was said. It's now made right, or refused (decision 3931).
- **What a moved or drafted face does to what it passes follows one rule** (decision 3931), and every result is held to it before
  it is given. What the picked faces don't reach isn't changed: a post on a tray's floor stays when the rim is lowered past its top,
  and a pin between feet when the feet are shortened. A slot or notch closed in by the faces beside them goes where they pass its
  floor; a boss that stands out of a moved wall stays, and is never cut off flush with it. Where what they reach could go as well as
  stay, the call fails and the error says both readings: a post in a pocket that the move does away with, or a bar on the top that
  would be left hanging over a wall moved in. `Draft` still leaves a pad on the top hanging over a wall drafted in under it (decision 3924).
- **New warning `offset.left-hanging`** (`OffsetDiagnostics.LeftHanging`; from `Draft`; decision 3924, amended; the name is provisional).
  A face drafted in past a step or pad beside it that wasn't picked leaves it hanging out past the face, as before, and now says
  so: it could as well have been cut along the face. It names the face left hanging and gives a place. Pick the step's or pad's faces
  too and it leans with the face; draft less far and the face stays clear of it.
- **New warning `offset.face-gone`** (`OffsetDiagnostics.FaceGone`; from `Draft`; decision 3924, amended; the name is provisional).
  Where the faces beside a drafted face now run over the whole of it, the shape is given and it is said that the face has no part left,
  naming it and a place where it was: a shaft's taper drafted straighter than a neck in it, for one. 0.13.1 refused these.
- **A cone isn't drafted about a neutral plane beyond its apex** (decision 3924, amended): where the plane meets the cone of a face
  only on the far side of the apex from the face, there is no circle to turn it about, and `Draft` fails with
  `feature.draft-face-failed`, naming the face and saying to take a plane on the face's own side of the apex. A cone was made there
  that no reading of the draft gives; 0.13.1 refused these.
- **`Draft` refuses a round side that comes to a point before its end** (decision 3924, amended by review 6): a pin 2 in radius and 20
  high drafted 20 degrees about its foot came as two cones touching at a point, 446 of volume for 23, valid and with nothing said, in
  0.13.1 too. `feature.draft-face-failed` now says so; a smaller angle, or a neutral plane nearer the end, may build.
- **A refused `OffsetFaces` says what the move would do** where a solid could be made and wasn't what the rule gives, in place of how
  one way of making it failed.
- **New warnings on a right result, `offset.through-wall` and `offset.cut-level`** (`OffsetDiagnostics.ThroughWall`, `CutLevel`; from
  `OffsetFaces` and `Draft`; decision 3931). The first where a face moved or drafted inwards goes right through the wall it is a side
  of, so that the pocket or bore behind is open; it names the face. The second where the faces go past the top of something that
  wasn't picked and is joined to the walls beside them (a rib across a tray, the rim lowered past its top; a step of a pocket's
  floor): it is cut level with them, could as well have been left standing, and the warning names the faces lost. A post that stands
  free stays, as before. The base refused all of these.
- **`OffsetFaces` and `Draft` refuse a result that leaves a strip of a picked face where it was** (decision 3931): in front of a post
  that stands on the face's edge, a fin of the old top was left with nothing said. A round log in a wall's top edge is no longer
  made longer by a draft of the wall.
- **Known: three kinds of move that were made before this change are refused** by the rule's judge (decision 3931), each with an error and none with
  a wrong solid: a wall thickened beside a gusset that a hole breaks; a cone's or a leaning block's top moved up past the end of a
  round post at its rim; and a shaft's land or a clevis base's top moved past a keyway, groove and bore together. To be mended in 0.15.0.
- **`OffsetFaces` and `Draft` refuse to fill a hollow that isn't in front of the moved faces** (decision 3931): a base raised past the
  lowest point of a pin hole through the lugs or the post that stand on it, by however little, or past a hollow in the underside of
  something that hangs over it. Such moves were refused before this change too.
- **`OffsetFaces` and `Draft` refuse a result in which a piece the moved faces add was left out, or a groove's wall cut into the new
  face** (decision 3931): where grooves in a side, or ring grooves round a bar or in a bore, cross in what the faces pass through, so
  that a bar or ring between them comes loose. A draft or move that leaves the part in two solids was refused before this change too.
- **`OffsetFaces` and `Draft` refuse to leave behind what a rib or boss fills of a hole that breaks out through the side it stands on**
  (decision 3931): the rib's side moved in part of the way across the hole would leave the rest of the filling there, closed by a wall
  the part never had. 0.13.1 refused these too.
- **They also refuse to leave part of a round hollow or a flat-sided pocket filled where a rib or boss over it is moved in** (decision 3931): a
  slab with two balls' hollows, r 3.1 and 3.4, under a rib came as 31,928.5 for 31,890.6, valid and with nothing said. 0.13.1 refused these too.
- **`OffsetFaces` refuses to move a ball's side out past the flat face it stands on** (decision 3931), and keyways along a round side that
  cross in what the side adds are refused as grooves are.
- **`OffsetFaces` and `Draft` warn with `offset.unverified` where a wall beside the moved face is neither flat nor round** and a narrow strip
  of the face lies beside it (decision 3931): whether a piece of what the face adds was cut off couldn't be told there. 0.13.1 gave
  such parts with nothing said, and they are the same parts.
- **Known: a groove round a bar that narrows outwards closes to a void inside the part** when the side is moved out past where its walls
  meet (decision 3931). The volume is right, and nothing is said.
- **`OffsetFaces` and `Draft` refuse a side moved or drafted out past where a slot with round walls comes into the slot beside it** (decision 3931),
  as past keyways that cross only towards the wide end of a drafted bar. Where neither this nor turning back happens before the
  new side, more of them are made than in 0.13.1.
- **Neither lets what it adds come out past a flat face beside the moved ones that the whole part lies behind** (decision 3931): a side
  with a bent slot in it could come out below the block's bottom. It is refused, and the error gives a place.
- **Where the openings of two cuts overlap in the face that is moved or drafted, the solid has one opening there**, and it is that
  opening's outline that is carried on (decision 3931): a slanted hole that breaks into a slot stops at the slot's far wall and doesn't
  come out beyond it.
- **Both refuse a side moved in behind a round bar along it** where another face cuts the bar's side off before it comes round to the wall
  (decision 3931): a foot of what the face passes would stay under the bar.
- **A shaft with a five-sided pocket in its side is drafted wider and moved out again** (decision 3931): it was refused, where 0.13.1 makes it.
- **`OffsetFaces` and `Draft` refuse a side with a pocket that opens into a groove or another pocket beside it, where one comes out past the
  other's far wall in what the side adds** (decision 3931): the pocket was ended at the groove and the part past it filled, or a wedge past
  its own wall was cut out there, and nothing was said. 0.13.1 refused most of these. To be made right in 0.15.0.
- **A bore or shaft with a box-shaped pocket that leans along its axis is moved and drafted again** (decision 3931): it was refused, where 0.13.1 makes it.

#### Fixed: hollows that were right and were refused

- **A wall outwards beside an opening that meets its floor at under 3 degrees is made again** (decision 3933): a tray whose floor falls 1 degree to a
  valley, one side of the floor open, was refused as too thick. 0.13.1 made it; no released version refused it.
- **An offset inwards no longer leaves slivers where there is no room** (decision 3934): a bar with slots, moved in nearly to its middle, came out as its
  core and a sliver for each round face between them, with nothing said and up to three times its volume; `ThickSolid` with nothing opened gave them as
  rooms of its wall. Both had them in 0.13.1 too.

#### Fixed: fillets at corners of four edges and more

- **Fixed: where two or more of the edges at a corner of four or more were rounded, the corner was filled with a patch
  that wasn't the round, valid and without a word** (decisions 3936 to 3948; OCCT does the same). Every edge rounded
  by one radius now leaves the ball's skin; anything else leaves the mitre. At made corners of four to eight edges,
  right before and now: two rounds 116 and 4,242 of 4,407; more but not all of the edges 4 and 2,628 of 2,771; all by
  one radius 1,468 and 2,741 of 2,745; all by radii that differ none and 2,597 of 2,736. The rest carry a warning, but
  for seven of 13,856, 0.04 of the radius off at most.
- **The mitre** is what each round leaves, cut alone, in common (between concave edges, what either adds). It covers
  curved faces, chains and loops through several such corners, and radii that change along an edge, and doesn't depend
  on the order of the edges, but where only the order asked can be built (decision 3948). The result is held to each round asked, so that none can be missing (decision 3944).
- **Radii less than 1e-7 apart are one,** as 0.3 and 0.1 + 0.2 (decision 3945).
- **The ball's skin,** where every edge of a corner of planes is rounded by one radius: pieces of ball and cylinder.
- **A corner of three edges and two rounds that was refused for its patch** (decision 3843) is built as the mitre where
  that can be proved, as a hexagonal prism's upright and top edge past 4.33. What is still refused says which corner,
  how far off it is and what to try.
- **New warning `fillet.corner-patched`** (`FilletDiagnostics.CornerPatched`) for each corner of four edges or more that
  is still filled with a patch more than 0.01 of the radius off the ball, or in the place of a mitre, with the values
  `off` and `radius`, and the corner and its edges as shapes. Also where two rounds along spline edges, as a loft's
  rim, are mitred round a re-entrant corner, where the ball would turn (decision 3946; no `off`): those were silent.
- **Fixed: a corner of two edges at different angles was held to what any of the other edges leaves, not all of them,**
  where three edges or more were asked, in fillets and chamfers (decision 3942).
- **Results change** at such corners: other volumes and other faces. Fillets without such a corner are as they were.
- **Time:** the mitre of three rounds or more takes up to 2.7 times as long as the patch did, and of all the edges with
  radii that differ 3 to 4 times, as each round after the first is a Boolean; on an imported part with curved faces up
  to 3.5 and 18 times (1.4 s). Now and then up to four ways are tried, for seconds, before the patch is kept.

#### Fixed: meshes that strayed from their part or were left open, some without a word

- **Fixed: a face with loose edges was meshed coarsely at any deflection, and nothing said so** (issue 149; decision
  3949). The mesher raises a face's deflection to twice its edges' largest tolerance, and the check on the finished mesh
  used the raised figure too. The inner wall of a loft through circles of radius 30, 33 and 20, hollowed by 2 and open
  at the bottom, came out 0.11 off at a deflection of 0.05, 0.01 and 0.002 alike, in silence. Every face is now
  measured against the deflection asked, and `mesh.deflection-exceeded` names such a face, with its true distance, the
  deflection its edges raise it to and their largest tolerance, and says so if the edges don't account for all of it. Such a face is
  now meshed again to the deflection asked: that wall is within 0.05 at 0.05 and within 0.01 at 0.01, and 0.004 off at 0.002, as its edges are, with
  the warning. The same mends hollowed pots with one loose inner edge, which were 0.10 to 0.20 off at any deflection (issues 246 and 250).
- **Where the edges themselves are off the surface by more than the deflection, the warning says so too:** "Its edges are
  up to X from its surface, and the mesh follows them", with X as a new value, `edges`. No mesh that meets the face beside
  can be nearer than that.
- **Fixed: a turned spline side strayed up to 22 times its deflection** (issue 178; decision 3950): 0.42 at 0.1, and
  0.22 at 0.01 for an S-shaped one, with a warning. Triangles that still stray after the mesher's passes are now split
  until they don't, or can't be split further. A very fine deflection may still not be reached, and the warning says so: at 0.0001 of its
  size, 11 of 14 slightly turned splines stay 5.7 to 18 times past it. So do most cut cones 100,000 across or so. The same mends most faces that warned before, on fillets, lofts and imported parts. No split turns a
  triangle over against the surface or leaves one of no width; where that leaves no way, the mesh stays as it was, with its warning.
- **Fixed: a false warning on a plain turned cylinder** (issue 178; decision 3951). A straight spline revolved was
  said to be up to 0.034 off at 0.01 where it is 0.005 off.
- **Fixed: edges drawn inside a sphere's or a torus's face lost up to all of the mesh's volume** (decision 3953). Three
  edges from one place left a third to a half of a sphere out, and a sphere with an arc fused to its pole had a mesh of
  no volume. Some tori with such edges were also left open beside them. Of 2,800 random faces with one to five such edges,
  on seven kinds of solid, 2,790 are closed, unfolded and of the right volume (2,254 in 0.13.0, 2,278 with 0.13.1's mend of
  issue 150 alone), and each of the others gives a warning (152 gave none in 0.13.0).
- **Fixed: a solid's mesh was open along a narrow step, and nothing said so** (issue 225; decision 3954). A post with a cap
  0.0081 narrower on top had 43 to 107 open sides in its STL at five of six deflections. The chords of the step's two
  circles crossed, and the mesher filled only a part between them. The chords that cross are now divided, only where the
  face would come out open. At some deflections a narrow step can still be left open or unmeshed, and says so.
- **Partly fixed: a post whose cap, or whose foot, is a hair smaller or larger than it, or touches its outline, was open at many
  deflections, often with nothing said** (issues 237, 245 and 251; decision 3954). Over three posts lofted from ovals with steps up to 0.05, at six
  deflections each, 80 of 144 meshes were open or of the wrong volume (up to 24% too much), 42 of them in silence. 35 are now, and every one says so
  with `mesh.faces-not-meshed`: the ring of the step isn't meshed there. An oval post touching its round foot is closed at 10 of 14 settings
  (4 before, 6 open in silence) and says so at the other 4. A slot of 20 x 10 on a round foot is written closed at the
  exporter's own settings, where it had 86 open sides and 2.9% too little volume. A cylinder of 5 on one of 10, touching its side, still has 3 open sides at some
  settings, and so do many round posts off their foot's centre: these aren't mended, only warned of.
- **Fixed: a cone with a hole through its side was meshed 3.5 to 4 times its deflection off** (issue 253; decision 3950), with a warning. It is now within it.
- **A closed solid whose mesh is open all the same now says so:** `mesh.open`, a warning of `Mesher.Mesh` and of the writers that
  mesh, with the number of open sides (`count`). The code was an error of `TriangleMesh` only; its new use is provisional.
- **Fixed: a face with internal edges meshed at a second try** (0.13.1, decision 3734) **was measured against the deflection its
  edges raise**, so one 0.055 off at 0.05 said nothing. It is measured against the deflection asked, like any other.
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; decision 3952), eight on each tried.
- **Results change:** parts with loose edges give a warning where they gave none. Meshes change only on faces that strayed
  from the deflection asked, at cone tips, on faces with internal edges, on faces whose outline runs along itself both ways (such as a sphere's face in OCCT's
  `bug32332_2.brep`), and on faces that came out open and those beside. A face that strayed has more
  triangles, at most four times as many and 1,000. Against 0.13.1, over 39 made parts, data/occ's 37 and half of OCCT's
  smaller test files at four settings each, 4,498,902 faces are the same to the bit and 173 differ. None of those is left with a hole or
  a fold it didn't have. Seven of those 3,169 meshes, of three files, now give `mesh.open`, and each is open; one file's meshes that were open are closed.
- **Cost:** 1.0 to 1.7 times as long on hollowed lofts with loose edges, up to 2.1 on parts with a face that is split (2.5 on
  one turned part, 32 ms against 13), and about the same elsewhere: over 693 cases the middle ratio is 1.04. Faces with internal edges whose
  inside was left out take 2.9 to 4.4 times (147 ms against 33 at most), as they are now meshed in full. **A part whose narrow step came out open can take much
  longer,** as it is meshed twice and has more triangles: of 2,201 meshes of such posts that are right, 229 take
  over twice as long, 46 over 5 times and 23 over 10 times, and all of those were open before. The longest of those, on one machine, took about 0.4 s against 30 ms for a step
  of 0.00005, and about 1.4 s for one of 0.000012. Where nothing is gained the work is bounded by a count: about 0.3 s more was seen on those posts, 0.8 s on
  other parts, where the first mesh takes 1.4 s, and 1.7 s (3.7 on a busy machine) where the step is so narrow, 0.00005 or less as a rule, that its mending isn't finished. Where the large faces beside it aren't finished,
  as on very fine meshes, or where one shape holds several such parts, it can take up to about four first meshes more (10.6 s where that takes 3.0). Such fine meshes that come right take long too: 14.6 s against 5.5 at most. Many equal narrow steps on one part can use that
  count up, so that none is mended: 10 round posts in a row with a cap 0.0001 smaller are, 16 aren't. They were open before, and are now warned of. **A part with loose edges, meshed again to the deflection
  asked, takes longer:** 1.8 to 6.1 times on hollowed three-circle lofts, 1.1 to 1.4 where the loose walls are cones or cylinders, up to 6.6 on an imported part (21 ms against 3).

#### Fixed: faces the mesher left out or open

- **Fixed: a flat face with internal edges a hair inside its outline was left out of the mesh,** with `mesh.faces-not-meshed`, though its
  triangles were sound (decision 3955). Two prisms fused end to end, one 4.9e-5 narrower than the other, had one such face.
- **Fixed: the ring between a post and a cap a hair smaller was left out at many deflections,** with `mesh.faces-not-meshed` (issue 237;
  decision 3956). The issue's oval post with a cap 0.0005 to 0.05 smaller is now written closed at all 36 settings tried (22 before). A slot and
  an oval that touch their round foot's outline are written closed at all 14 each (issues 245 and 251).
- **Fixed: a round post touching the side of its round foot was open there at most deflections,** 3 or 6 sides, with `mesh.open` (issue 251;
  decision 3956). Posts of 5 and 9 on a foot of 10, and of 6 on one of 25, are written closed at all 14 settings tried each.
- **Fixed: an oval or a round post that touches its foot's outline was still open at some settings,** with `mesh.open` (issues 245 and 251;
  decision 3957). Of 917 meshes of the parts of issues 237, 245 and 251 and others like them 2 are now open, and say so (214 before).
- **Fixed: a narrow ring that can't be meshed kept every other in the shape open** (decision 3959). It is now left as the first mesh has it, said,
  and the others are mended, where the work allowed is enough.
- **Changed: a face whose mesh folds about its internal edges and can't be made again keeps the folded triangles where it would have none
  without them,** if their area is within 2% of the face's own (decision 3958). It is always said with `mesh.faces-not-meshed`.
- **Changed: a narrow ring that can't be meshed whole is less often filled as the disc it goes round** (decision 3960). Two parts of several tiers, each a
  hair narrower than the last, had meshes of 1.5 and 2.2 times their volume, with `mesh.open`; at three of the four settings tried they are now
  within 0.1%, still open and said.

#### Fixed: a corner where only an outside edge and an inside edge are blended is the right shape, or said not to be

- **Where an outside and an inside edge end at one corner and another edge there is left sharp, the inside edge is blended over
  the outside one** (decision 3962), for fillets and chamfers, as the same two calls make it. The corner was filled with a smooth patch
  that wasn't the exact shape, and nothing said so: a bracket's inner corner and one front edge rounded 2 took 7.929, and now take
  8.207. A round runs on along the short edge the outside round leaves, which is tangent to it; a chamfer stops at the outside
  chamfer's plane, as the short edge there turns a corner. **Results change** at such corners, and some calls that failed there now build. A call with several such corners can take up to
  twice as long.
- **New warning where such a corner is still a patch** (`fillet.corner-patched`, now of chamfers too; decision 3961): where the
  blend would run on along an edge that wasn't asked for, as from a boss's upright and one side of its foot to the other side, where
  a radius varies, or where the two steps can't be built. The message names the corner and says how to have the exact one.

#### Fixed: the history of fillets and chamfers on edges in one line

- `Generated` gave an edge the rounds or chamfers of other edges in one line with it, or on one circle, as those faces
  lie on one surface: on the top of two crossed bars, a round 14 mm away. Each edge now has its own faces only (decision
  3973). The solids are unchanged.
- Where edges run on smoothly into one another, `Generated` gave the last one no face and the one before it both, as OCCT
  does. Each now has its own (decision 3976).

#### Fixed: the history of an offset cone's tip

- `Generated` of a cone's tip now gives the sphere a rounded offset or shell puts there, as it does for any other corner
  (decision 3978). OCCT leaves it out. The solids are unchanged.

#### Fixed: an earlier fillet recorded of a later edge

- `Generated` of an edge filleted in line with one filleted before, at the same radius, as on opposite arms of a cross, gave the
  earlier round as well (decision 3979). The solids are unchanged.

#### Fixed: Gordon surfaces were creased between their curves

- **Fixed: `Surfaces.Gordon` left a crease along every inner curve** where curves cross the others at different fractions
  of their lengths (decision 3981; issues 151, 152). Every curve was met, but between them the surface's normal jumped: by
  0.112° on the guide's network of splines, 1.12° on a car's nose. An offset of such a face was refused
  (`offset.c0-geometry`), and a fillet beside it held to a smaller radius. Where the turn would be 0.003° or more the
  surface is now smooth, as exactly through its curves, at twice their degree (6 for cubics).
- **Results change, and there is no switch back:** such surfaces change between their curves: by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm; over 527 networks drawn as a user might, by 0.07% of the size at the median, 0.36% for 95 in 100, and 0.74%
  at most (0.94% over 398 more).
  They have 1.6 to 4 times the poles, so take longer to mesh, and up to 3.4 times as long
  to make (9 to 32 ms, 5 x 5 Bezier curves). Where the smooth surface is made and given up (reason 2), up to 4.2 times (20 to 84 ms).
- **Left creased, as before, with a new warning, `construction.gordon-creased`** (provisional: it may change), whose value
  `reason` says why: 1 the smooth surface would take over four times the poles (every uneven network of about 8 x 8 curves
  or more), 2 it would bend much more sharply somewhere, or fold (the less even ones; decision 3987), 3 it couldn't be made, or failed a check of the
  caller's, 4 curves made in
  pieces, as arcs of 150° or more are, join there, 5 a curve given turns a corner on the same line, and the surface turns there by
  more than the corner does, 6 the surface is closed.
  It also gives the largest turn (`angle`, degrees), the point and the line (`u` or `v`).
- **Networks of polylines alone:** most now warn (reason 5) where their crossings are uneven: 208 of 285 tried, and 2 of 99 with
  even crossings. Between the curves their surfaces turn by more than 1.5 times the corners given. The surfaces are as they were, to the bit.
- **A small edit can switch a network** between the smooth surface and the creased one, and at the very limit so can
  rounding, so between platforms: it then moves between its curves by up to 1.46 mm on a car-like body of 200 mm, 0.87 mm on a
  nose-like shape of 120 mm, and 1.6% of the size of a strongly curved patch (the largest found).
- **Unchanged, to the bit:** networks creased by less than 0.003°, or not at all.
- **New, provisional: `GordonSurface.Creased()`** gives the creased surface that a smooth one took the place of, or null, for a caller
  whose own checks the smooth one fails (decision 3990).

#### Fixed: `OffsetFaces` changed parts the move doesn't reach, and refused many it could make

- **Fixed: `OffsetFaces` could lose the edge where two bores cross off centre, though neither was moved** (issue 231, decision
  3991). The solid was valid, its volume wrong (13.1947 too small in the issue's example) and nothing was said. The faces moved, and
  the edges and corners on them, are now moved in place, and all else in the solid is left as it was.
- **Fixed: a flat face with a ball's dimple or dome in it, or with a bore broken out of it, moved past the round's middle** carried the round
  face on straight. It now runs on round, as does a groove's: an O-ring's groove in a plate, its top moved 1, was 7.63 too small. Where a
  round face would still be carried on straight, the move is refused.
- **Fixed: the underside of a box couldn't be moved once three or four of its top edges were rounded** (issue 240).
- **Fixed: a ring, cylinder, cone or ball cut through its seam** mostly couldn't have a face moved, and some moves came out wrong with no
  warning. Nearly all are now right.
- **Many moves that were refused are made:** any face of a block with a boss or notch over its edge, of a solid with a shut cavity, or of a D-shaped
  bar, and a block's outside with a thread in its bore.
- **A flat face moved exactly level with the next that looks the same way becomes one with it** (decision 3992): a step brought
  up to the next, a pocket's floor to the top, a boss's top down to the plate. It was refused.
- **Refusals say where the move stopped,** naming the faces at the edge or corner, and why each way of making it failed.
- **Whether a moved face meets another is settled faster** where one is a torus, or a slanting bore is inside a round wall (decision
  3994): often in under a second where it took 4 to 20, and with no warning that it couldn't be told.
- **Results change:** a moved edge or corner is *modified* in the history, where it was *generated*. Faces that aren't reached are the input's
  own shapes. An edge between two curved surfaces may be a different spline of the same curve.
- **Figures:** of 6,361 random moves held to the same part drawn afresh, 3,706 are now right where 1,712 were, and 2,537 are refused where
  4,582 were. On 3,216 more, on parts mirrored, scaled, or with tori and round grooves, 1,471 are right where 510 were. 32 of them all were
  wrong with no warning, and none is now. No move that was right is lost; those took a third as long or less.
- **Known misses:** two in three of the random moves on parts with tori are still refused (19 in 20 before), as are a wall of a stepped bore or shaft
  moved level with the next, some free-form sides and some roofs with a valley. `Fillet` beside another round it overlaps is
  treated under "rounds that overlap a neighbouring round".

#### Fixed: offsets past the radius of a hollow bend folded over themselves

- **Fixed: `Offset`, `ThickSolid` and `Hollow` of a solid by more than the radius of a hollow bend in a freeform face gave a
  valid solid that folded over itself**, with points nearer the input than asked and no word of it (decisions 3995 and
  3996). The fold is now cut away along its crease, for extruded, revolved and doubly curved faces, also where it runs on into
  the round join beside the face. The result is at the distance asked everywhere, with a sharp crease where the sides meet.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius (values
  `radius`, `distance`, `nearest`): a dish round both ways alike, two folds that run into each other, most mitred joins. An amount
  under the radius doesn't fold.
- **Fixed: a block with a boss, moved in by a little to half as much again more than the boss's radius with round joins, could come out too large in
  silence**, by 0.004 to 2.4 in volume, where the join along the boss's foot went past the boss's axis. It is refused with
  `offset.too-large`; a distance under the boss's radius doesn't fold. Where the piece holds next to nothing (5e-6 of the distance cubed, or less) the
  part is made with that code as a warning, which says how much. A boss with a rounded foot can still be up to 0.2 too large.
  A result the modelling layer repaired isn't asked for such pieces, and with bosses that overlap can still be up to 5.5 too large, as in 0.13.1.
- **No bend is too narrow to be seen:** each face is bounded, not sampled. Where a face's bends can't be bounded the result
  carries the warning `offset.unverified`, naming it.
- **A face or shell offset past a bend in it** has its fold cut away too, so a face can come back as two faces that meet at the
  crease. Where the fold can't be cut away it is still made, with the warning `offset.too-large`.
- **Fixed: some faces cut at a crease had no area** (`measurement` said it couldn't be confirmed), where one finer integration
  missed its precision by a few parts in a hundred (decision 3997).
- **An offset that fails outright** where a face bends tighter than the distance says so, as a note after the failure.
- **Cost:** an offset with no fold takes as long as before (0.98 times at the median of 270, 1.22 at the 95th percentile). One whose
  fold is cut away takes 1.8 times at the median of 74 and 9 at the 95th percentile: mostly 0.3 to 1.5 s, the longest 4.7 s from 1.4 s.

#### Fixed: a wall that covered part of its opening

- **Fixed: a thin wall outside a part whose opening runs on smoothly into a round could cover a strip of the opening**, valid and
  with no diagnostic (decisions 3999 and 4000; GitHub issue 232). Outside a box with a top edge rounded by 4, its top open, a wall
  of 0.2 covered a strip 1.28 wide. 0.13.1 made these where 0.13.0 refused them; a few with the intersection join were silent before that too. Now most are made right, with either join.
- **A wall that still covers part of an opening, inwards or outwards, is refused** with `offset.failed`, which names the opening and
  a place on it. Some openings beneath a rounded edge are, with the intersection join, as are some at the side of a slot with round ends.
- **So is a wall made outwards that runs on past the plane of its opening**, which with the intersection join could happen beside a slot as
  deep as a rounded edge's radius, with nothing said.

#### Fixed: a face turned inside out passed after a repair

- **`OffsetVolumes.CheckFaces` finds a face moved past its centre of curvature** and gives `offset.too-large` (decision 4001; GitHub
  issue 238). It has no history to go by, and passed one.
- **Fixed: a thick solid that moved a hole a hair more than twice its radius could take five minutes to be refused** (decision
  4002), since 0.13.1. It is refused at once.

#### Fixed: fillets and chamfers that lost a pin, boss or pocket they reached (GitHub issue 219)

- **Fixed: a fillet or chamfer of every edge round a face could remove a pin standing on it** (decisions 4048 to
  4057), valid and without a word, where the blend reached the pin's foot. The same went for all kinds (one radius or
  length, two lengths, variable, constant throat, rolling ball), on flat and round faces. It now fails with the new
  `fillet.reaches-feature`, which names the feature and, where the faces are flat or square to one another, the size
  under which the blend keeps clear of it (its `limit`). A fillet over that size still builds where its ball can rest
  against the foot of a boss and leave it whole, as before; a chamfer that climbed a rounded foot, leaving most of its
  own cut undone, is refused.
- **Fixed: pockets and holes a blend reaches are cut through it.** Many were refused and a few came out filled in or
  with the ball resting on their rim. On convex edges the answer is now the part's blend without them, less them, as if
  they were drilled after it; posts on a floor stand in the floor's own round the same way, and so does a post in a pocket
  whose floor edge is filled: the fill goes round its foot, and the result is the filled pocket with the post joined to
  it. On 1,674 blends of the test corpus 51 that failed are built, and 11 that built changed.
- **Fixed: a fillet between two pins that run into each other, or by a square post beside a round rim, could leave
  material standing over the top**, where its ball came to rest against each foot in turn. It's refused now (4053), across a cylinder's seam too, and where a
  round reaches a post by a hundredth or less (4057).
- **Upgrade note: some blends that succeeded now fail with `fillet.reaches-feature`**: those that had lost a feature,
  chamfers that had come to rest against a boss and cut into it, and fillets that left material standing beside one. Use a size under the `limit`, or add
  the pin after the blend. `FindMaximumFilletRadius` and `FindMaximumChamferDistance` now stop where a pin would be
  reached, and go on past a hole.
- **Cost:** none measurable for a fillet with no feature in reach, up to 0.7 ms for a chamfer. A fillet that
  reaches a feature and was right takes about as long as before on most parts, and 1.6 times as long at most on the three files measured where the part has to be blended again
  without the feature (its ball rests on a hole's rim, or it's a chamfer; decision 4056); one that was wrong or failed, and is now built or refused properly, 5 to 30 ms
  more on small parts. A few
  that fail either way take seconds more (6 of 350 on the corpus), as the part without the feature is tried too.

#### Fixed: the curve of a wire that starts with a closed edge

- **Fixed: `Wire.ToCurve()` of a wire whose first edge is closed and reversed ran every edge backwards**, so it jumped at
  each joint (decision 4058): the outline of a cylinder's side, a torus, or a circle and a line from its seam. So did a
  wire whose first two edges meet at both ends, there and back along a seam. OCCT's `BRepAdaptor_CompCurve` does the same.
  A sweep along such a wire, or guided by one, reads this curve.
- **Fixed: `Wire.OrderedEdges()` and `ToCurve()` of a line up to a loop, reversed, left the loop out** (decision 4060): a
  line and a circle, or any wire with several edges leaving one vertex, where the first of them comes to an end. Every
  edge is walked now where one walk can take them all. OCCT's `BRepTools_WireExplorer` leaves them out.

#### Fixed: rounds and chamfers beside a boss as wide as the bar it stands on

- **Fixed: edges that end where a face runs smoothly into a round wall now build** (decisions 4061 to 4065). On a bar
  with a round boss as wide as the bar, the bar's top edges, the boss's foot, and the two together were refused, or in
  a few cases built wrong. Now each builds, as a round or a chamfer, and is right against a volume worked out by slices
  (640 of 670 bars and sizes tried, none wrong; 30 are refused, where the boss's seam splits its foot close to the
  bar's side). A boss in the middle of the bar builds too, at one side of its
  foot or both, at its top edges, or at one side's top edges and foot together. All of its level edges at once are refused.
- **Rounds on a top edge and on the foot asked for together** give what they give one after the other, the convex edge
  first, with one radius or a radius each. **Results change:** both top edges and the foot rounded together built valid and wrong (on a bar 40 x 16 x 10,
  9404.378 for 9403.289 at radius 1 and 9139.193 for 9086.539 at 5).
- **Results change: some rounds and chamfers that built wrong there are refused** (`fillet.tangent-end`):
  a convex and a concave edge that end together on a leaning side, beside a bore, or where a boss in the middle of a bar touches the
  bar's sides (all level edges chamfered 2 there gave 14544.537 for 14506.828, without a warning; decision 4070).
- **Where another boss, a rib or a groove is nearer the boss's foot than the radius** the foot is built if it can be shown right and
  refused otherwise (`fillet.off-round`, decision 4069).
- **Chamfers of a convex and a concave edge that end together there are refused** (`fillet.tangent-end`), and where
  chamfering the convex edge first builds, the message says so: the two orders give different solids.

#### Fixed: the foot of a square boss, and a top edge that runs on along a foot's round

- **Fixed: the foot of a boss with sharp uprights is rounded all the way round** (issue 211; decision 4067). Two foot edges that meet at a
  sharp upright were refused at every radius. Now the round turns about the upright, a part of a ring, as the ball does: a 30 x 20 boss on a
  plate gains 21.761369 at radius 1, which is the figure by hand. For walls square to the face they stand on and one radius, whatever the
  outline, and for all of the edges or some (174 tried, all right).
- **Where walls lean or the radii differ it is still refused, and the message now names the corner and says what Kerf can build there** (decision 4068).
- **Fixed: a top edge that ends on the round at a boss's foot now builds where the body came from a file or was cleaned** (decision 4066).
  The same body as first built was already right.
- **Results change: a fillet or chamfer that runs into a face with no edge near is refused** (`fillet.self-intersecting`, decision 4071). A
  rod passing just over the flat at a boss's foot was run into, valid and without a warning: a chamfer of 2 on a wide plate added 108.909 for
  106.767.
- **Fixed: a boss's foot and the edge of its plate rounded together, nearer than the two rounds reach** (decision 4072). The two were built as if
  each were alone: at radius 5, 6 apart, 140.759 was added for 91.104, valid and without a warning. **Results change:** a convex and a
  concave edge whose blends overlap on a face are now rounded one kind after the other, the convex first, or refused (`fillet.off-round`).
  Chamfers there are refused. Rounded one kind after the other in the same way: a convex edge whose round runs over a hole, asked for with any concave
  edge (part of the hole's mouth was closed over), and two edges on flats that meet at a few degrees.
- **Results change: a fillet or chamfer that swallows a rod running along inside it is refused** (`fillet.self-intersecting`, decision 4071). The rod
  was counted twice.
- **Fixed: two radii at the corner of a block whose walls are split into several faces** (decision 4073). Both edges got the first radius:
  1 and 2 on a block of 40 took off 17.07 for 42.67, valid and without a warning. Where nothing else builds it, it is refused.

#### Fixed: rounds that go past a face's end, at rounded openings, and at a boss that touches its block's side

- **Fillets past the end of a face beside the edge now build in more cases**, with the warning `fillet.past-face-end`, as single straight
  edges already did: past both faces beside an edge, on the rim of a hole or an arc through a plate thinner than the radius, on
  a whole outline that passes a notch, and on lofted walls (decision 4074). They were refused as too large. The part's other
  features mustn't be in the way: then it is still refused. A radius equal to a rib's or a wall's thickness builds too, without a
  warning; from just over it to about 0.05% over is refused on a rib. **Results change:** a round past
  both faces beside its edge at one place was refused as too large in 0.13.1 (a cube of 10 by 11) and is now built, with the warning saying BOTH and carrying what fits,
  unless less than a hundredth of the narrower face would be left across the corner. `OffsetFaces` puts such a round back the same way (decision 4074). Chamfers and `FindMaximumFilletRadius` are as they were.
  In 0.15.0 the default will change: the face's far edge will stay where it is, and today's way will be an option.
- **Inside edges of a pocket in a block with rounded edges now build** where the pocket's corner ends at the rounding: flush with the
  opening (decision 4075).
- **The foot of a boss that just touches the side of the block it stands on builds** whichever way the boss's seam is turned, as a fillet
  or a chamfer, flush with the side (decision 4076). Where it touches a wall that stands on the same flat it is refused, as before.
- **Fixed: faces and edges you have split stay split, with their tags**, where a fillet or chamfer adds material at a foot or a limit
  (decision 4077). Two tagged faces on one plane could become one with both tags, away from the edges rounded.
- **Fixed: an edge given twice to `Fillet` is warned of** as when given once (decision 4077).
- **Results change: a fillet at the foot of a round boss with a wall nearer than its radius is refused** (`fillet.off-round`, decision 4078). It was
  7% too small beside one wall, 13% between two, valid and without a warning: 69.996 for 75.569 at radius 3, half a unit from the wall.

#### Fixed: the root of a twisted blade, and failures without a reason

- **Fixed: fillets along the root of a loft whose strips meet at a corner that hardly turns build again** (GitHub issue 275, decision 4080).
  They built in 0.13.1 and were refused in 0.14.0-preview.1. The corner is filled with a patch that is held to the rolling ball, and the
  result has the warning `fillet.corner-patched` with how far off it is: about 0.0001 of the radius on the blade reported.
- **Fixed: a fillet or chamfer that fails at a corner says which corner and why** (decision 4081). The message could be
  "on 0 of 8 edges (error: )", or name a seam that had nothing to do with it.
- **Results change: a fillet whose corner of three edges can't be made exactly builds where its patch is within a tenth of the radius**
  (decision 4082), with the warning `fillet.corner-patched` saying how far off it is, as corners of four edges or more did. It was refused past a
  twentieth. The root of a lofted post on a slab tilted by 15 degrees now builds, as in 0.13.1, which said nothing. Where anything exact can be
  built, it still is. Such a patch can fold slightly near its tip, as in 0.13.1; the warning says so.
  A refusal for such a corner no longer advises a smaller radius where that can't help.
- **Fixed: a round's end that nothing closes is refused with its place** (decision 4083). It was `engine.program-error`, "the operation failed".

#### Fixed: a rib's other foot could be rounded unasked

- **Fixed: a fillet of a rib's foot, the upright at its end and the rim of a hole near the foot also rounded the rib's other foot, without a word** (new since
  0.13; decisions 4084 and 4085). It now rounds what was asked, or is refused with `fillet.off-round`. A rib as long as its plate, which was refused, is built again.
- `fillet.tangent-end` says that two calls may build the fillet or chamfer where the edges asked, convex and concave, form two runs or more (decision 4086).

#### Fixed: rooms filled in by an offset or hollow, with nothing said

- **Results change: an offset or hollow proved to have a room filled in is refused**, `offset.face-left-out`, saying where (decision 4088). A
  turned shaft with a cross hole through its disc, hollowed with mitred joins, came out valid with much of the disc's room filled in. Some are now made right instead, by the ways Kerf already tried after a failure: a flat bar of 20 x 60 x 6.06 with a hole of radius 1.8 across it, walls of 3, keeps both of its rooms.
- **A result that couldn't be checked for this carries the warning `offset.unverified`**, saying why. It is otherwise as it was.
- **Not every lost room is found**: a pass is no proof. A room filled in just beneath a flat opening with rounded edges isn't seen, with either join.

#### Fixed: a moved side could round edges that weren't rounded

- **`OffsetFaces` on a block with rounded top edges, one side moved, also rounded the two sharp uprights at that side**, with only
  `offset.unverified` said: the round put back ran on down them. It's now refused (decision 4091).
- **`OffsetFaces` on a block notched in one end, its top edges rounded and the top moved, lost one of the end's two rounds**, with nothing said
  (9,463.93 for 9,459.91; 0.13.1 too). It's now refused, as is any move after which a round beside the moved faces doesn't come back (decision 4091).

#### Fixed: Booleans on long threads and thin rings took minutes

- **Faster: Booleans with long spline edges near the points their check places** (decision 4093). A box joined over a modelled
  thread of 250 faces took 138 to 153 s and takes 57 to 90 s, on a machine 73 to 100% busy.
- **Faster: Booleans made again because their first result had gaps** (decisions 4094 and 4095). Crossings already walked
  and face volumes already integrated are read back by the next way. A notch in a ring of radius
  500 with rounded edges took 109 to 122 s and takes 83 to 87 s, likewise.
- The results of these are the same to the bit.
- **Faster and closer: the area and volume of long spline faces, and of faces whose boundary has very many knot spans**
  (decisions 4097 and 4098). A long face is integrated across, in work that grows with its spans and not their square; a
  boundary curve fitted with hundreds to tens of thousands of spans, as a Boolean's is, is taken in runs. The notch above then takes 37 to 42 s. Their figures
  move: on 2,467 real parts by at most 6.4e-8 of themselves at the default 1e-6, on made-up faces by more, mostly
  where the old figure was the one out. Others are the same to the bit.
- **A cancel or time limit is heard sooner** while faces are united, edges measured, curves fitted and points placed
  (decision 4096). Over the two Booleans above the longest stretch without a look is 1.0 s of processor time (1.2 s before).

#### Fixed: simplifying a drilled or joined ring lost its seams

- **Fixed: `Simplify`, alone or in a Boolean, could turn a ring inside out** (decisions 4099 to 4101). Merging the faces
  or edges of a solid with a torus, or another surface closed both ways, could shift its seams or drop them: a ring drilled
  clear of its seams came back with a volume of -834.02 for 809.27. With `CheckResult` off nothing said so. The seams are
  now kept, or made again where the merged face needs them.
- **Fixed: a simplified solid is always compared with the one it was made from** (decision 4102), by the area its changed
  faces cover of each surface, then by volume.
- **Fixed: faces that can't be merged rightly are left unmerged, and the rest is merged** (decision 4103), such as three
  quarters of a ring joined across its seam. That was a success with faces that didn't close, or an invalid solid of the
  right volume. `Simplify` warns with `healing.simplify-failed`, a Boolean with `boolean.not-simplified`. Only where that
  doesn't mend it does `Simplify` fail, or a Boolean return its result unsimplified.

#### Fixed: Booleans refused, or wrong, by where a seam lay (issues 233, 234, 236, 241, 242, 244 and 248)

- **Fixed: many cuts, unions and commons of curved solids were refused (`boolean.section-edge-lost`, `kerf.invalid-result`)
  because a seam or a pole ran by the crossing** (decision 4116): a ball on an oval bar's end or half in a bar's side, a ring
  and a shank as thick as its tube, a ball by a cone's rim. Where every other way of making one again fails, it is now made
  with the seams of the inputs' curved faces moved away from where they cross, and given only where points in both inputs prove
  it right. **New warning `boolean.retried-with-seams-turned`** (`BooleanDiagnostics.RetriedWithSeamsTurned`): such a result's
  curved faces have their seams elsewhere.
- **Fixed: four ball feet joined to a drum together were refused, where one after another they were right** (issue 244;
  decision 4117). A cut or union of several tools that comes out wrong is made with half of them, then with the rest. **New
  warning `boolean.retried-one-after-another`** (`BooleanDiagnostics.RetriedOneAfterAnother`).
- **Fixed: a cut could lose part or all of its tool with nothing said, under an edge or a vertex of very large tolerance**
  (decision 4118): 8% of a small ball cut from a tube (now right), and all of a cone's tip on a
  ring's side (now refused). How loose is too loose is by the size of the smallest input
  or of the faces beside the edge, so a small tool on a large body is looked at too (decision 4122). Where points say such a
  result is wrong it is made again as above, and the better one given; or it fails (`kerf.invalid-result`). One wrong by very little beside what
  the operation changes is given with the warning `boolean.tolerance-grown`, which says by about how much.
- **Fixed: a union could lose whole solids with nothing said where one side held several** (decision 4121): a plate with a
  ball touching it, joined to a rod through the ball, lost the ball. Crossings between a union's tools are now looked at too,
  and unions, cuts and commons of several solids are checked at points on those solids' faces.
  Of 21,000 sums and cuts of 3 to 5 ordinary solids that often touch, 304 were silently wrong and 1,058 refused; now none
  is wrong and 22 are refused.
- **A Boolean whose solids couldn't be built, or that met a point it couldn't place, is made again** as other failed ones are
  (decision 4120), called from Kerf.Modeling too.
- **A Boolean that is refused after all takes longer to say so**, since more is tried first. One that is right as made
  costs what it did.
- **Fixed: `Distance` could say a point or an edge was off a round face it lies on**, by up to 0.56 on a hole's wall
  (decision 4123): where a face joined by a clean is more than one turn wide in its surface's parameters, as a hole from
  a tube's bore has.
- **Fixed: `Solid.Classify` could say a point in an open hole was inside the part** (decision 4124): up to 2.9% of the points about
  a hole's mouth, where the hole ran from a tube's bore along its x axis and the wall had been joined by a clean.

#### Fixed: sound sweeps round corners that were refused

- **Fixed: a sweep round a closed path begun at a corner was made in one place and refused in another** ("the profile's
  sides merged into one vertex"; decision 4137, issue 200). Round-off chose whether the section stood on the path's first
  side or its last. It now stands on the side it is squarest to, and on the first where they are equal.
- **Fixed: a sweep round a closed path begun along a side was refused for most sections with several edges** (decision
  4138, issue 203): rectangles, for one, where a circle or a hexagon was made.
- **Fixed: a rounded corner was made one way and refused the other** for a half-round gutter, its mirror image (decision
  4139, issue 204), and for a half disc or gutter whose flat side lies on the corner's axis, all of it on the outside
  (decision 4141).
- **Fixed: a rounded corner beside an arc was refused where a circle's seam lay on the outside of the corner** (decision
  4140, issue 197: "Unorientable shape", or "command not done").
- **Fixed: a corner was refused in one place and not in another where the section ends on the corner's axis** (decision
  4144): gutters and half discs with their flat side there, circles with their seam there ("input vector has zero norm",
  ":U1==U2", "Not closed", "Unorientable shape").
- **Refused instead of filled wrongly:** a rounded corner whose legs weren't cut on the inside of the turn (decision 4145), as `construction.sweep-failed`;
  what was made is kept to look at (`TryGetInvalid`). With `CheckResult = false` it is given with a warning.
- **Fixed: a mitred corner between two curved legs that turn very little could run on, taking all the memory there is**
  (decision 4143). It is refused at the corner now, saying how little of the cut was found.
- **Fixed: a mitred ellipse or closed spline could come out wrong with nothing said** (decision 4143): up to 9% too small, and passed as valid,
  where the cut between two straight legs ran along their sides. It is refused now, as `construction.sweep-failed`.
- **Fixed: a sweep whose rounded corner, or the tip of whose mitred one, runs into another part of it, or whose path runs back along itself, was given as valid** (decision 4146).
  It is refused as `construction.sweep-folds`.
- **A corner inside an edge of the path that is swept through is said** (decision 4142): where the sweep strays from its legs by
  more than its tolerance there, `geometry.conversion-inexact` gives the place, the turn and the distance.
- **A sliver left on the inside of a slight rounded corner is said** (decision 4145), as `geometry.conversion-inexact`, where it is
  wider than the sweep's tolerance.
- **With `CheckResult = false` a corner that wasn't cut is said to leave the shape and its volume wrong there**, even where the shape is found valid (decision 4143).

#### Fixed: a slight bend in a thickened sheet was closed by a tolerance

- **Fixed: `Thicken` of a shell mitres bends of under 5.7° beside curved faces** (decision 4151). They were taken for smooth and the gap
  between the offset faces covered by the edge's tolerance (0.092 for a flat and a cylinder of 10 bent by 5°, 1 thick). Where a bend runs
  out to nothing along its edge that is still so.
- **Fixed: a thickening could come back inside out,** with a negative volume and valid: a capped cylinder cut askew, thickened outwards. It
  is refused now (4156).
- **Fixed: `Thicken`, `Offset` and `Hollow` could throw `NullObjectException`** where the result has a face that comes to a pole or a
  tip (4158).
- **Fixed: a shell could be thickened to a solid whose end folds flat over a wall beside it,** valid and of the right volume. `Thicken` refuses it
  now, `offset.faces-meet` (4155).
- **`Thicken` of a shell can carry `offset.tolerance-grown`,** as `Offset` and `Hollow` do.

#### Fixed: a fillet or chamfer takes away only what lies in its way

- **A boss that stands across an edge of the face at a chain's end, or on a ledge beside the edge, was deleted without a word** by a
  fillet or chamfer in the cases found. Now refused (`fillet.reaches-feature`; decision 4176). With a foot wholly inside a face it was put
  right by decisions 4048 to 4057.
- **A radius to an end radius says when something beside its edges is gone** (warning `fillet.reaches-feature`), or when it goes on past the end of an
  edge, over a step lower than it is deep or a lug flush with a wall or, in an inside edge, with the floor (warning `fillet.past-edge-end`, which laws
  have too; decisions 4181 and 4184). The result is as it was.
- **A corner where rounds of varying radii meet, which OCCT fills with a patch only near them, says how far off it is** (warning
  `fillet.corner-patched`) where that is more than a hundredth of the radius. One that came apart, an edge more than a tenth of the radius off its
  faces, is refused (`kerf.invalid-result`); it was given as valid (decision 4183).
- The warning that a corner's filling is off its edges, or couldn't be confirmed, names the corner (decision 4183).
- **A fillet by a law, or with an end radius, that reaches a pocket or a hole is cut through by it,** as one of a constant radius is
  (decision 4179). Beside a boss it is refused with the scale at which it fits.
- `fillet.radius-changes-at-a-corner` says that it is also the answer for a law of many steep spans or a long chain with no
  corner of its own.

#### Fixed: an offset inwards that leaves nothing

- **A solid moved inwards by more than it is deep could come back as made, with a volume of 0**: two of its faces laid on each other, alone or beside another solid.
  Such a result is now refused with `kerf.invalid-result`, "it holds nothing" or, of several solids, "one of its 2 solids holds nothing",
  or with why it can't be made where that is found, as `offset.faces-meet` (decision 4186; 0.13.1 too).

#### Faster: healing and reading STEP, with the same results

- **`ShapeFixer`'s healing takes about half the time**, winning back much of what 0.13.0's measure of every edge against
  its curves on faces cost (decision 3912). Over 289 STEP files of OCCT's test data the healing of the shapes read takes
  0.51 times as long in total (a typical file 0.67 times) and allocates a third less; `Step.Read` as a whole takes 0.82
  times as long (a typical file 0.88). More than half of the measures repeated one already made: each is now made once in
  a healing or a read, and once for a part however often an assembly places it. Nothing is kept after the call.
- An edge that isn't yet SameParameter is no longer measured on curves its fix doesn't take (decision 3913).
- The shapes, tolerances, warnings and refusals are the same to the bit: compared on the 289 files, read and healed, one
  at a time and side by side, and on 2,560 BREP files healed.

#### Faster: distances, sections, projections and measures of curved faces, with the same answers

- **Fixed: a distance to a wall that a round hole crosses took seconds and couldn't be proved** (issue 229; decision
  4110). A pin in a bore with a small hole across it: 5.4 to 9.9 s, now 0.09 to 0.26 s, and the warning `measurement.distance-unproven`, which
  said the distance could be as low as 0, is gone. **Results change:** the distance and its solutions are the same to the
  bit; its uncertainty is smaller (3.0e-4 to 7.3e-5 and 8.7e-5 for two pins 0.3 from their bores, 2.0e-4 to 5.3e-7 for one
  0.2 from it). This holds for two cylinders whose axes cross and whose distance wasn't proved before,
  but for axes within 1e-4 of parallel and faces that wind more than one turn; one that was
  proved is as it was. A few such pairs stay unproved, where a hole's rim is a spline.
- **Faster, the same results to the bit:**
  - `Distance` from a cylinder or torus that other faces pierce (issue 153; decision 4106): 4.9 s, now 0.05 s.
  - A curve's or line's points projected onto a B-spline or Bézier surface, one after another (issue 168; decision
    4107), and lines crossed with one shape, one after another (issue 169; decision 4108). The last few surfaces' and
    shapes' tools are kept between calls, at most 8 of each and 32 MiB, and only for shapes that can't change.
  - Points of surfaces of degree 15 and up, or of degree 6 and up with widely spread weights (issue 196; decision 4112):
    about half the time at degree 25.
  - Their area and volume, which run along one parameter with the other fixed (issue 196; decision 4113): a sixth of the
    time a point there at degree 25.

#### Faster: Booleans on parts with narrow curved faces

- **Faster, the same results to the bit: `ClassifyPoint`, and the check of a Boolean's result, on a part with narrow faces
  between spline edges** (decision 4114). To choose where to aim a line, the classifier tries points of a face. It now
  drops those outside the face before it measures how far they are from the part's edges, which is the slow step. A handle joined
  to a shelled and rounded cup takes 4.2 s; 0.13.1 took 1.9, checking fewer points.
- **Faster, the same results to the bit: a smooth network surface is proved free of folds once, not twice** (decision 4115),
  where `Surfaces.Folds` is asked of the very surface `Surfaces.Gordon` gave. A small uneven network: 0.49 s, now 0.37 s.

#### Documentation: the diagnostic for a tag that can't be followed

- `modeling.tag-unknown` replaces `modeling.tag-not-carried` in the list of diagnostics (decision 3969).

## 0.13.1

0.13.1 is 0.13.0 with fixes, and nothing new: STEP and BREP reading, sweeps along long paths, shells whose opening came
out shut, faces moved through one another, and the mesh of a face with a line inside it. Most were wrong with nothing
said. The API is unchanged; `offset.unverified` can now come from `OffsetFaces` too.

Everything under 0.13.0's "Known faults" still holds. Found since, silent, and not fixed here: a union or a cut of two
tori can miss their crossing (GitHub issue 207), and a sweep with `SweepFrame.Frenet` along a path whose curvature jumps
can come out short, by 7.6% in one case. Also silent: blending every edge round a flat face can take away a boss standing
on it (issue 219), and a thick solid with a slot in a rounded top, its wall wider than the round, can keep an opening shut
or a wall too thick.

### Fixed: a part of a sphere read from STEP as the rest of the sphere

- **Fixed: a face on a sphere whose boundary passes both poles could be read from a STEP file as the rest of the
  sphere**, valid and with no diagnostic (decision 3730). It happened where the boundary doesn't run along the sphere's
  own seam twice and has several edges between the poles. Three files of OCCT's corpus had it: a hollow half ball of
  volume 23,631 was read as 881,147, and points well outside it classified as inside. Of 356 STEP files compared
  before and after with `Step.Read`, only those three read differently; read into a document, `trj4_s1-ai-214.stp` now
  has its 8 solids where it had 10. Read a STEP file again if a part made of spheres came in too large.

### Fixed: BREP data that mirrors inside a solid

- **Fixed: `Brep.Read` of a solid whose shell or faces the file places by a mirror gave a negative volume** with
  `IsValid` true and the warning `exchange.mirror-inside` (issue 155; decision 3731). Where the solid was mirrored too,
  which cancels it, 0.12.1 read it right and 0.13.0 didn't. A mirror at any level (compound, solid, shell, face), any
  number deep, is now made part of the geometry, as `Moved` and `Located` do, and faces and edges that were shared stay
  shared. A closed solid with a mirror inside it is read facing out, whether or not its writer had allowed for the mirror.
- **Fixed: `Moved` and `Located` by a mirror left meshes stored on the faces inside out** (a BREP file's triangles, or an
  STL's joined to surfaces; decision 3732). The solid itself was right. **As before**, a face mirrored alone, in no
  shell, keeps its orientation while its surface turns over, so a new mesh of it faces the other way from the one stored
  on it. Mirror the shell or the solid.
- **Results change:** `exchange.mirror-inside` now says one of two things. Nothing tells which side of a shell's
  mirrored faces is outside: a shell of the solid isn't closed, or is inside a void, or its faces don't all join, or
  their edges say both ways, or the solid wouldn't be valid so turned; that shell is read as the data holds it, as
  before, and every other mirror is settled. Or the file places a whole solid by a mirror and reverses it to allow for
  that: it is read inside out, as in 0.13.0, which said nothing. Reverse it.
- **Fixed: The check of a solid threw a `NullReferenceException`** for some solids with two shells facing out and more after
  them, as a box, two voids and a lump beside it (decision 3733). Such a solid isn't valid, and the check now says so.

### Fixed: a face lost from a mesh where a boss is flush with a block

- **Fixed: a face with an internal edge could be left out of the mesh** (`mesh.faces-not-meshed`), as where a round boss
  flush with a block's side is fused through a tube's wall (issue 150; decision 3734). The solid was right: the lone
  line in the face is where the boss touches it, joined to the outline at a vertex. Such a face could also have a hole in
  its mesh with nothing said. The hole is mended where joining the line to the outline does it, and else the face is
  named in `mesh.faces-not-meshed`.
- **Fixed: `mesh.volume-short` was never given for a solid with a line inside one of its faces**, however much of its volume a
  coarse mesh lost (decision 3736).

### Fixed: faces moved through what is in their way

- **`OffsetFaces` no longer gives a solid that passes through itself** (issue 192, decision 3737). A pocket's floor moved through the
  bottom of its plate, or onto it, or one solid's face moved into another, came back valid with a wrong volume and no word. It is now
  refused, `offset.faces-meet`, naming the face reached and, where it is proved, how far the faces can go (`limit`). It makes no hole.
- **`OffsetFaces` no longer leaves out a boss or a pocket without a word:** a face gone from the result that the moved faces didn't
  sweep over is refused, as is a small face that a round put back covers. Where Kerf can't tell whether they did, the result has the
  warning `offset.unverified`.
- **`offset.unverified` is new on `OffsetFaces`:** a warning naming two faces it couldn't tell to be apart, or that already met, or a round
  put back that runs into another's.

### Fixed: right results of `OffsetFaces` refused

- **Faces can be moved to leave a step, slot or floor under 0.001** (decision 3739): corners that near were joined, whatever the part's
  size, which left them loose by as much, or made no valid solid beside a round face.
- **A face whose area grows and then shrinks on the way can be moved** (issue 183, decision 3738): a block's top between a side leaning
  out and one leaning in was refused for a volume its own check bounded wrongly.
- **So can a flat face with a spline for its outline** (issue 199): the check measured its area up to 1.3e-4 out.

### Fixed: shells opened beside a concave edge came out shut, without a word

- **Fixed: a thick or hollow solid opened at a face with a concave edge could be a closed solid with a face of no
  thickness over the opening** (decision 3740): a side of a pad standing on a box, the floor or a wall of a pocket, the
  inside of an L. It was valid, its volume was right and no diagnostic said anything; 0.12.1 and 0.13.0 do it as often.
  The opening is now open, with the wall's rim round it.
- **Results change: some offsets that were refused are made**, for the same reason (the crossed boundaries made a solid
  the validity check refused).
- **Fixed: a rim whose two boundaries cross at corners they share** was one malformed face, valid to the checker, its area
  the difference of its parts; it is now a proper face each side. Shells without either fault are unchanged, bit for bit.
- **A shell whose opening comes out covered whole, where no wall can reach across it, is refused** (`offset.failed`, naming
  the opening; decision 3741), with either join. The engine had left a cavity or walls out, so the volume was wrong too: with
  the intersection join on the side of a pad, with the arc join outwards where two pads have sides in one plane. The other
  join sometimes makes such a shell, but often doesn't. Not told still, with either join: a shut opening all of which lies within the
  wall's thickness of the surfaces of the faces that meet it (a pad's side over a tilted pocket); with the intersection join,
  also one in line with a nearby face that has a sharp edge.
- **A shell opened at a flat face whose edges are rounded, moved inwards, is refused** (`offset.failed`, decision 3741) where
  it came out shut in silence: a box, a slab or a pot with its top edges rounded and its flat top open, the wall thinner than
  the round. The opening isn't made yet. A way round: offset the solid inwards with nothing open, and take that and the flat
  face extruded inwards by the wall's thickness away from the solid.
- **Known:** a few shells come out with
  a tolerance of 1e-3, with the warning `offset.tolerance-grown`.
- **Known, not new:** a fillet along the edges of such a rim often fails, with an error (6 of 10 edges at a radius of 0.05,
  where an ordinary rim took 8 of 8).

### Fixed: parts turned from an arc that ends on the axis, through STEP

- **Fixed: a domed face turned from an arc that ends on the axis, its centre off the axis, was read from STEP with no
  area and no diagnostic** (decision 3742; GitHub issue 148). A part of 276.3 came back as 188.5; only `IsValid` said
  so. It was the reader: the file was right. The same held for an ellipse, a hyperbola or a parabola turned so, cut or
  whole, through a full turn or less. Read such a file again: files written before are right for one pole.
- **Fixed: a face turned from an arc that starts and ends on the axis was written to STEP as the whole of its circle
  turned** (decision 3743). A lemon of 170.9 and an apple of 2,302.7 both came back as 2,131.8, valid, with no diagnostic.
  The file didn't say which part of the circle was meant: write such a part again.
- **Fixed: a turned face bounded by its rim alone**, with no seam in the file, as some systems write it, is read as the
  dome (decision 3742); it had no area, with a warning in most cases. So is one with a hole whose edge touches the
  axis, where many were wrong, a blind hole at one pole of a lemon or an apple included. Still wrong as before: a cone so
  drilled, with only `IsValid` to say so; a face turned from a parabola or a hyperbola and bounded by its rim alone, with a
  warning; and some parts with a hole or a cut a hair from the axis, a few of them valid and with no diagnostic.
- **A turned face that reads wrongly is reported more often**, with `exchange.invalid-face`: every face turned from a curve that
  goes on through the axis is checked (decision 3742).
- **Fixed: `Step.Read` never returned** on a hyperboloid with a hole 1E-6 from its pole (decision 3744).
- **Fixed: `Step.Read` threw** where a tolerance came out infinite, on part of a ring turned from a hyperbola with 3D curves only;
  it is reported now (decision 3745).
- Of 358 STEP files read before and after, through `Step.Read`, the plain reader and the document reader, none reads differently.
- Known: a hole whose edge is within about a thousandth of the axis, in a file as loose as that, may now be reported where it
  was read right (6 of 10,251 files made to test this).

### Fixed: sweeps got worse with a finer tolerance

- **Fixed: a sweep along a long or wavy path could come out worse the finer its tolerance** (GitHub issue 181; decision
  3746). The swept surface was allowed 100 spans, cut from the start of the path on, and where they ran out the rest of
  the path was one span, up to 0.26 off for a rail of radius 1.2. It is now given as many as it needs (up to 1,600, or
  sixteen to each span of the path), the worst first, so a finer tolerance no longer misses by more
  than a looser one, except where the path's frame jumps: no number of spans follows a jump, and nothing changes there. Sweeps that met their tolerance are unchanged, to the last bit.
- **Fixed: an edge along an offset surface could come out loose where the surface has many spans** (decision 3747), up to
  0.27 for the seam of an offset sweep. Where 30 segments miss its tolerance it is made again with up to 480. Edges that met
  their tolerance are unchanged, to the last bit.
- A thickened spline face whose edges were loose may now be refused where 0.13.0 gave it with `offset.unverified` and a wrong shape
  (one of 59 tried), and a few such refusals take longer; they can be cancelled.

### Fixed: threads and ridges of many turns refused as crossing themselves (GitHub issue 158)

- **Fixed: a screw's ridge or thread with level sides was refused from about six turns up**, however far apart its turns
  (`construction.sweep-folds`, "face 1 crosses face 5"; decision 3748; GitHub issue 158, new in 0.13.0). So were
  some long round springs, square springs facing their axis, and threads with turns less than about 1e-5 apart. Those
  of the issue build now, with the right volumes. Some clear ridges of about 13 turns and more are still refused, as
  before: "its path couldn't be shown clear of itself".
- **Results change:** many sweeps and some lofts winding several turns that were refused, though clear of themselves,
  build.

## 0.13.0

0.13.0 makes the kernel say what it knows. Edges state the distance they really lie from their faces, figures say
whether they are proved or only measured, and an edge's distance and a surface's folds can be proved. Many results that
were wrong and said nothing are now right or fail: lofts and sweeps that cross themselves, shells, Booleans of a ball
and a cylinder, distances, mirrored solids and STEP files among them. Nothing is stopped by the clock any more.

To upgrade, rebuild; the only removals are `ChamferOptions.Timeout` and `FilletDiagnostics.TimedOut`. Expect volumes to
move in their last places where a part has fitted rounds or sweeps. Then read "Known faults": several are silent. Each
entry under "In detail" names its decision.

### Breaking changes

- **`ChamferOptions.Timeout` is gone**, and `fillet.timed-out` is `fillet.work-limit-reached`
  (`FilletDiagnostics.WorkLimitReached`): the work is counted, not timed, and `ChamferOptions.WorkLimitScale` raises
  the limit. To bound the time, use `Cancellation.Within`, which throws `TimeLimitExceededException`.
- **`ChamferMode` has a fourth value, `RollingBall`:** a `switch` over it needs the case.
- **Classifying a point** that is NaN, infinite or past 2e100, or with a NaN tolerance, throws an argument exception
  for every kind of shape.

### Results that change

- **Fillets, sweeps and helices are fitted to 1e-5 by default**, from 1e-4, and swept faces state the tolerance their
  fit reached, not 1e-7.
- **Edges made by Booleans, sweeps, healing and STEP reading state larger tolerances** where the old ones were less
  than the distance measured. STEP reads say so with `exchange.tolerance-raised`.
- **`Moved` and `Located` with a placement that mirrors** give a sound solid of positive volume, its faces mirrored and
  its geometry its own. Remove any `Reversed()` that worked round the old one. BREP and STEP files that place parts by
  a mirror read so too.
- **A solid whose openings face each other**, a pipe without its ends, has no volume, center or moments: measuring it
  fails.
- **A Boolean made again another way** is kept only where a second Boolean agrees with it, so some that passed while
  wrong now fail (`boolean.solid-builder-failed`), and those made again take about 1.5 times as long.
- **`Shell.FromSurface` with bounds on a periodic surface** is the piece asked for; bounds wider than a period are
  refused.
- **`ReadLimits.MaxTriangles`** counts a glTF mesh at every place it stands.
- **`Step.Write`** keeps a point nested in a compound with a face or a curve.

### New

- **Figures with their basis:** `Figure` and `FigureBasis` (exact, proved, measured, at least, estimate).
- **`EdgeFigures.Of`:** an edge's distance from its faces, proved where it can be and measured where not.
- **`Surfaces.Folds`:** a proof that a face neither folds nor crosses itself, or where it does.
- **`Surfaces.Gordon`:** the surface through a network of curves. Kerf.Modeling's `NetworkSurface` checks more.
- **`BooleanOperations.SectionCurves`:** where two faces meet, as curves and points, without building a shape.
- **`OffsetFaces`:** some of a solid's faces moved along their normals, the rounds beside them kept.
- **`ChamferMode.RollingBall`:** a chamfer by the radius of a ball rolled along the edge. More chamfers and fillets
  past a face's end, or over a notch, are built where they were refused.
- **`Cancellation.Within(TimeSpan)`**, and cancellation heard inside classification, proofs and the solid builder.
- **Sweeps:** `SweepOptions.TurnCircles`; `SweepMeasure.Through` and `RailPass`, what a sweep does between and past its
  sections.
- **`HealingOperations.RaiseTolerances`**, and `ChamferOptions.Tolerance`.
- **Warnings:** `exchange.solid-not-closed`, `exchange.surface-not-closed`, `exchange.curve-off-edge`,
  `exchange.curve-on-face-missing`, `exchange.tolerance-understated`; the note `offset.scaled`.

### Fixed

Each of these was wrong with nothing said, unless it says otherwise.

- **Lofts and sweeps** that cross themselves or pass through their own caps, depending on size and place, are refused,
  but for the known faults below; sweeps wrongly refused as crossing build. A sweep whose section just reaches a bend's
  center builds.
- **Booleans:** a ball and a cylinder or cone passing near the ball's pole, a ball resting on a cylinder, faces the
  solid builder dropped, and a vertex's tolerance that a parallel run could leave too small.
- **Shells and offsets** that came back as the input, inside out or many times too thick are right or refused; one that
  fails is tried again scaled, so many small and large parts now build. Planar offsets keep every side.
- **Distances** from points and curves to B-spline and offset faces, and to trimmed faces, could be too long.
- **Classifying a point** near a cleaned loft's faces could give the wrong side, or take seconds.
- **Lengths** on B-splines with crowded knots, of high degree, or over a range outside the period.
- **STEP:** cut balls, closed rational surfaces and a point in a compound came back as another shape.
- **Far from the origin**, intersections with planes, cylinders, cones and spheres lost accuracy, and fillets failed.
- **`FindMeetings`** gave a crossing at a closed edge's start half-way round, and could take two crossings for one.
- **A fillet** could lose a boss where two rounds touch; it is refused.
- **A cut that never ended and couldn't be cancelled**, and two exceptions from deep in fillets and sweeps.

### Performance

- Faster: edges against rational B-spline faces (640 ms to 15 ms for a box and a loft through ellipses), fillets with
  three-edge corners, and Booleans on parts of many faces.
- Slower: thin sweeps along a closed spline (a median 1.28 times); measuring splines of degree 5 and up, now taken on
  every span; the distance to a moved closed spline (up to 3.7 times, 0.1 ms); the volume of a solid never sewn;
  healing a STEP file's shapes (2.6 times over 289 files, for edge tolerances that are true; reading with it, 1.3 times).

### Known faults

Silent. All but the rod tips and an assembly's false clashes were so in 0.12.1 too.

- **`Sweeps.Loft` between two circles whose seams are turned** is thinner between them: two discs of radius 5, 30
  apart, with seams 30° apart, give 2250.97 for a cylinder of 2356.19. Turn the seams together, or use Kerf.Modeling's
  `Loft`, which is right.
- **Shells and thick solids can have walls that pass through each other** where two walls grow into a gap too narrow
  for both, as a pocket's sharp ridge 1.5 below the top of a rounded box, hollowed by 1.
- **A fillet or chamfer can remove a small boss or pin** that stands where the round goes.
- **Offsetting a swept part** can leave edges further from their faces than their tolerance says.
- **Lofts and sweeps along a hairpin** can pass through themselves by a little ("In detail" gives the figures).
- **A planar offset inwards can lose a piece** that a hole closes round, and one with mitered corners can be wrong
  where two arcs' circles don't meet.
- **STEP files in which a closed surface has no seam edge** are often read wrong, mostly ellipsoids and turned parts,
  and so are rod tips whose boundary loop runs backwards (633.5 for 632.4 in one case, read right by 0.12.1).
- **`Fix`** gives some valid cut tori the wrong volume.
- **A cut by a very thin cylinder**, of radius about 2e-5 to 3e-4, through a torus or a B-spline face can be wrong or
  missing.
- **A mesh can stray past the deflection asked for beside a corner of a curved face:** 0.32 for 0.2 in one case.
- **The mesh of part of a cone has triangles of no width** along each straight edge that ends at its tip (issue 131). The mesh
  is closed and its volume right, but another program may take them for faults. A whole cone has none.
- **A point inside a solid whose faces touch but aren't joined** is given its distance to the faces, not 0, where a compound
  holds the solid. Sew the faces first.
- **A point outside a few valid imported solids can read as inside**, and an assembly that holds one can show a false clash.
  The clash is new in 0.13.0: 0.12.1 never looked inside an assembly's solids.

Wrong, with something to see:

- **A Boolean of an ellipsoid and a ball** can leave the cut out (886.53 for 891.38 in one case), with only the warning
  `boolean.not-splittable-edge`.
- **A solid never sewn that holds one face twice** counts it twice in its volume (837.76 for 502.65); it isn't valid.

### In detail

- **The check that a chamfer is on its distance costs far less round a rim with rounded corners; no result changes**
  (decision 3727). Chamfering the 20 edges round a housing's end took 5.2 ms and 6.4 MB in 0.12.1, 16.8 ms and 52 MB with
  the check, and takes 6.5 ms and 6.9 MB now.
- **Results change: fillets, sweeps and helices are fitted to 1e-5 by default, from 1e-4** (decision 3427):
  `FilletTolerances.Approximation3D`, `SweepOptions.Tolerance` and `HelixOptions.Tolerance`. A cylinder-to-cylinder
  round comes 1.5e-6 from its true surface instead of 1.0e-5, a tube along a helix 9e-7 instead of 2.2e-5, at no
  measured cost; fitted surfaces have somewhat more poles (the round 531 → 669, the tube 132 → 204), and volumes and
  pinned hashes of such results move accordingly.
- **Fixed: a swept face stated a tolerance of 1e-7 however far its fitted surface was from the true sweep** (decision
  3428): it now states the error its fit reached, as do its edges and vertices. A fillet's surface states its fit's error
  plus the tolerance its sections were solved to, which OCCT left out: a round fitted to 1e-6 stated 6.3e-7 at 1.1e-6
  off.

#### New: an edge's distance from its faces, proved or measured

- **`EdgeFigures.Of(edge, faces)`** gives a `Result<EdgeFigure>` (decisions 3434, 3435, 3432, 3436 to 3441): the
  largest distance between the edge's 3D curve and its curves on its faces, the distance its tolerance claims, as a
  `Figure`. It is `Proved` within the edge's tolerance by Taylor models, every operation rounded outward, for lines,
  conics, B-splines and offset curves on planes, quadrics, tori, B-spline surfaces and surfaces of extrusion, revolution
  and offset; `AtLeast`, at a distance proved reached, where the tolerance understates it (`IsUnderstated`); otherwise
  `Measured` on every knot span with every peak refined, with the reason it wasn't proved. Computed only when asked: it
  costs about the operation that made the edge. An edge with nothing to audit (degenerated, no 3D curve, no curve on one
  of its faces, a range that reaches infinity) gives a figure that states nothing, with the reason (3494).
- **`EdgeFigures.Of(edges, faces, budget)`** (decision 3497): many edges' figures at once, worked out side by side, the
  same on any number of threads. Cancellable at every edge, face and piece.
- **Fixed: UnifySameDomain could glue spline edges into an edge whose curve on a face ran out of step with its curve in
  space, its tolerance raised up to 1,220 times to hide it** (decision 3449). OCCT's C1 glue rescales each piece's
  parameter by speed ratios, and where a piece isn't C1 in parameter (a reparametrised rational circle) the curves on
  the faces could no longer be made to follow it: a tube's cap came out at tolerance 0.0917 from 1e-7, and
  `bcut_complex/Q1`'s clean an edge at 0.22 from 1.8e-4. Such chains are now glued exactly (each piece's curves in
  space and on the faces shifted alike, joined C0), keeping their tolerances; chains OCCT's glue handles are unchanged.
  GeomConvert's concatenations of rational pieces were measured exact and are unchanged (decision 3450).
  The glued edge's end vertices keep their tolerances (decision 3453). A rescued edge now carries its pieces' own
  parametrisation, C0 at their joints, so an operation that needs it C1 refuses loudly where it used to work on the
  C1 curve: a chamfer of 1.5 on the tube's cap at c = 0.7 was valid on the base (459.7087) and now refuses with
  "Unorientable shape", as the input's own cap edge, never glued, refuses on the base.
- **Fixed: distances to a face with a corner line inside it, or to an edge with a corner inside it, could be silently
  too long** (decision 3454). It concerned faces extruded or turned from one spline with corners, B-spline faces with a
  knot as deep as their degree, and spline edges with corners, against points, edges and faces. About 5% of the points
  and 13% of the edges and faces tried on such shapes were too long, by up to 1.3 on shapes about 100 across, and stated
  as proved. Shapes without such corners give the same distances as before, to the bit. `ClassifyPoint` on a face that
  isn't part of a solid uses the same search: within the tolerance of such a corner it could say `Out` for `On`, and no
  longer does.
- **Results change: a chamfer along an edge whose curve isn't C2 is the same however the curve is parametrized, and on
  its distance** (decisions 3455-3456). ChFi3d keeps a chamfer's distance from its guide, which it made C2 by moving
  it off the edge by up to a tenth of the edge's length: a tube's rational cap ellipse chamfered by 0.3 had its contacts
  0.297 to 0.300 (weights as usual) or 0.297 to 0.315 (weights scaled) from the edge, and its volume 0.014 wrong either
  way. The public chamfer now measures every stripe's contacts on every knot span with each peak refined; one off by
  more than 0.2% of its length and the edge's tolerance is built again along guides kept to their edges, and refused at
  once with the new `fillet.off-distance` if that fails, is off too, or isn't valid (decision 3459). The tube's chamfer
  is now within 1e-5 of the volume worked out apart at every parametrization, and one that was refused ("Unorientable
  shape") is built.

#### Fixed: a point could be classified on the wrong side through a cleaned loft's faces

- **The solid classifier's proof of its ray's crossings (decision 2941) now covers a B-spline face across its periodic
  surface's seam** (decision 3464). The clean (`UnifySameDomain`) merges the pieces of a loft's periodic B-spline face
  either side of its seam onto a trimmed surface reaching past the period (0.62 to 1.38 of a period 1 in the jacket of
  Kerf.Modeling's `BooleanVolumeTests`). Such a face had no proof, and where the ray left and re-entered it at a shallow
  angle, the face's intersector found only the re-entry: a point 1.87 inside the jacket's cut read OUT along that ray,
  unsaid. Its patches are now cut at the turns and placed back by the period.
- **Faces whose parameters pass a non-periodic surface's range** (by their pcurves' rounding or a little more) are now
  covered by the surface's end patches carried on as far (decision 3465); before, they had no proof either.
- **A B-spline or Bézier face the proof still can't cut into patches** (a zero weight, an edge with no pcurve) **leaves
  the ray unproved instead of proved**: the classifier tries other rays, and where none can be proved the point is
  UNKNOWN (`measurement.classification-unknown`), not silently IN or OUT (decision 3464).
- **The classifier's winding-number fallback no longer reads a point ON where a face's distance search didn't settle**
  (decision 3466); the point is undecided instead. A point 1.87 inside the jacket's cut read ON there.
- **How common:** on the cleaned jacket cut and three variants of it (the core moved or turned), 300 random points by 64
  random rays each, against the winding number of a fine mesh: 11 rays of 76,800 read the wrong side before, none now; the
  full classifier read 1 point of 1,200 wrong before, none now. The corpus's other B-spline solids and Kerf.Modeling's
  cleaned loft Booleans had none wrong either way. Classification costs the same within noise.
- **What it changes for users:** Booleans' volume checks (which classify points) on results with such faces,
  `ClassifyPoint` and picking on them, and the Boolean's section cones (decision 3359), which read the same patches: a
  face past its surface's range, one piece "may touch anything" before, now has a cone per patch (which starts run can
  change, never a refusal).

#### Fixed: classifying a point could take seconds where no line could be proved

- **`ClassifyPoint` says UNKNOWN at once where one face leaves every line from the point unproved** (decision 3467). A
  B-spline face whose pcurves run far past its surface's range (in `trj7_b1-ec-214.stp` of OCCT's corpus, 2,400 widths
  past a 3.7e-7-wide last knot span, where the surface lands a million millimetres off) can't be proved against, and
  every line from a point inside its box may reach it. The classifier tried all of its 415 lines first, 0.5 to 2.4 s a
  point (15 s in a debug run), before saying UNKNOWN; now it says UNKNOWN after the first, in under 0.15 s once its
  classifier is made (0.4 to 0.7 s for the first point), with why. The answer is the same: over 14,400 points of 240
  corpus solids, no point's answer changed, and the slowest point fell from 1.2 s to 0.2 s.
- **Classification honours the token in force** (`Cancellation.Use`) in every loop that does real work: the faces of a
  line's walk, the explorer's next line, the proof's faces and patches, the fallback's lines and the winding number's
  distances. A viewer that classifies on every pick can bound it by a token cancelled after its limit, and gets
  `OperationCanceledException`.

#### Fixed

- **`Distance` finds one shape inside a solid that the other holds** (issue 146, decision 3471). Against a compound, at any
  depth, a shape wholly inside one of its solids was given its distance to that solid's skin, `IsInside` false, and nothing said
  so; now it is 0 and inside, as against the solid itself. In a composite solid only some of the solids had an inside; now
  each has. **Such results change**, and so does the `Uncertainty` of a distance from a compound that holds a solid: at least 2e-7,
  as from a solid. A solid held that bounds no finite region (one turned inside out, one whose shell isn't closed, a
  half-space) has no inside, so against it the distance is to its faces, as it was; such a solid by itself still holds what is
  outside it. Where a point can't be classified in a solid held the distance is the one to the faces, with a
  `measurement.distance-unproven` warning whose `lower` is 0.

#### Known limits

- **A point outside a few valid imported solids can still read as inside** (decision 3471): the classifier's fault, as for the
  solid by itself, but `Distance` now asks it of every solid held, so an assembly holding one can show a false clash.
- **Fixed: a distance to a face no longer takes a foot on one side of the face's boundary for the other** (decisions
  3472, 3474 and 3475). `Distance` could be silently wrong, too long or too short, where the line from the foot to
  one of the face's edges passed within about 2e-5 of a corner: at any size, on ordinary parts too. 1 mm over an
  L-shaped plate 100 mm across, a few points read 18.028, 12.042 or 10.05. Also where edges meet with a gap or an
  overlap within their vertex's tolerance, where one edge has a sharp corner inside it, on surfaces whose two parameters
  differ in size by a million times, on curved faces from about 65 m across, and where an edge crosses an infinite
  plane. Where the side can't be told, the distance is the boundary's and the uncertainty, or the warning
  `measurement.distance-unproven`, says so.
- **Fixed: a distance to a face with a loose tolerance, or to a large sphere, cylinder, cone or torus, no longer reads too
  long near the face's boundary** (decision 3473). A point on a sphere of radius 30 with a face tolerance of 0.01 read
  0.27 from it. Where the side of the boundary can't be told finely enough, the stated uncertainty covers it. Results
  change: a distance may list one more nearest pair, at the same value, where the nearest point lies by an edge.
- **Fixed: a Boolean whose solid builder dropped faces returned what was left as success** (decision 3476): OCCT's
  bug25983_1 knurl fused with its mirror came out empty with its faces stating their fit's error, and a knurl and a
  piece (32.8 of 54.04) with OCCT's tolerances, with no alert. The engine now fails with `boolean.solid-builder-failed`
  where a face that bounds the result is in none of its solids and lies outside them (with a fuzzy value, a warning,
  `boolean.solid-builder-unused-faces`), and `BooleanOperations` makes such a Boolean again the ways it makes one proved
  wrong. The knurl with OCCT's understated tolerances, which passed as 54.029 by a fuzzy retry, about 0.01 short, now
  fails.
- **Fixed: a Boolean made again the other way round or with a fuzzy value could be wrong by a piece of the crossing**
  (decision 3477): the knurl's fuse made the other way round was 54.0208 for about 54.04. Such a result is now kept
  only where the common (for a common, the cut) made the same way agrees with it by volume; the knurl's fuse is 54.0371.
  A Boolean made again costs 1.36 to 1.55 times what it did; one right first time costs the same.

#### Fixed: a point's nearest point on a B-spline, Bézier or offset surface could be a far one

- **The point/surface extrema now add the nearest point where every extremum OCCT's search found is further than a
  point of the surface already sampled** (decision 3479). OCCT refines each sampled minimum by looking for a zero of the
  distance's gradient, which from a sample near a minimum on the surface's parameter boundary can climb to a saddle or
  stop at the boundary short of the minimum. The nearest point was then a far one: on a fillet's corner filling, 1.7e-3
  away where the surface passes within 1.5e-11; on the oracle's random surfaces up to 9 units further than the nearest.
  Every caller that takes the nearest extremum gains: `Surface.Project`/`TryProjectNearest`, `Face.NormalAt(point)` and
  `PlacementAt(point)` in Kerf.Modeling, the Boolean's vertex-on-face and point-in-face tests and tolerances, face
  classification by a point's foot, and the measures of fillings and offsets.
- **Nothing else changes.** Where OCCT's nearest extremum was right, the extrema are OCCT's, bit for bit; where a nearer
  point is found it is added after OCCT's, so their order and the ones a caller reads by index are kept. The oracle
  compares every value as before and checks each added point apart from native (on the surface, in the range, nearer than
  native's nearest): 227 of 2,186 random projections through `ExtPS`, 201 through `ProjectPointOnSurf`, and 3 of 18,678
  points on the corpus's faces.
- **A fillet corner's end projected onto an extended face reads the nearest projection, and fails loudly where there is
  none** (decision 3480). OCCT read the first extremum, unchecked, and kept stale parameters where the search wasn't
  done. On the fillet corpus the path runs three times, each with one extremum: statuses are unchanged. A corner
  OCCT would build from those unverified parameters now fails (`NotDone`) instead.
- **How common the far foot was:** for points just outside a face's parameter box, near its boundary, native's nearest
  was the far one in most cases tested (23,009 of 24,060 on one Bézier patch, e.g. 1.905e-4 for a point 1e-4 from the
  corner), so tolerance tests near a face's edges (`IsValidPointForFace` among them) could answer wrongly before.
- **ShapeAnalysis's `ValueOfUV` keeps native's answer unless the nearer foot's is nearer** (decision 3481): it refines
  from OCCT's nearest extremum as well as from the added one, so it is never further than before (at 3 corpus points it
  is nearer, by up to 2.7e-6; elsewhere native's).

#### New: figures that say how sure they are

- **`Kerf.Figure(Value, FigureBasis Basis)`: a stated figure and how it was obtained** (decision 3483). `FigureBasis`
  is `Exact`, `Proved` (an upper bound, rounding counted), `Measured` (the largest a dense, every-span measure found,
  every peak that could reach the largest refined: checked, not a guarantee), `AtLeast` (a coarser search; the true
  largest may be larger) or `Estimate`. `IsBound` is true only for `Exact` and `Proved`; `Max` keeps the less sure
  basis; `default(Figure)` states nothing. `AssuranceClass` (`Exact`, `Proved`, `Measured`, `Unverified`) is
  Kerf.Modeling's, for a whole shape.
- **`Figure.Measured(largest, scale)` states a densely measured figure with its rounding allowance**, and
  `Figure.RoundingAllowance(largest, scale)` is the allowance alone (decision 3515): `RoundingUnits` (32) machine
  epsilons of the scale, the largest coordinate of what was measured, plus `RoundingRelative` (8) of the figure.

#### Fixed: a fillet that threw instead of returning a result

- **A fillet whose corner filling couldn't be bounded no longer throws** (decision 3485). On a capped tube on rational
  circles with extreme weights, a fillet of a cap edge threw "the value 'largest' must be a finite number" from its
  corner warning. A corner whose distance from its edges has no finite proved bound is now said as unmeasured, with its
  tolerance, as other unproved approximations are. The same guard now covers a bridge curve's continuity failure at an
  end where the curve has no direction (it threw the wrong exception) and a sweep's measure against its sections.

#### Fixed: a curve's least distance to a B-spline, Bézier or other sampled surface could be too great

- **The curve/surface extrema now add the nearest pair where every extremum OCCT's search found is further than a pair
  already in hand** (decision 3495). OCCT refines its particle swarm's least sampled pair by looking for a zero of the
  distance's gradient, which from a start near a minimum at an end of the curve or a side of the surface can climb to a
  saddle or stop at the bound short of the minimum; and the swarm follows one basin. On random cubic curves against
  bicubic patches, 21 of 150 least distances were too great, by up to 2.37, two of them curves crossing the patch reported
  0.39 and 0.16 apart. Now none of them is. Callers that take the nearest extremum gain: `ExtremaCurveSurface`'s
  `LowerDistance` and nearest points, `DistanceShapeShape` on an edge and a face, the Booleans' edge/face intersector
  (touches and common parts it missed), and a curve's projection onto a surface (`CompProjectedCurve`), which gave up as
  "too far" from the wrong least distance.
- **Nothing else changes where OCCT was right:** its extrema are kept bit for bit and in order; a nearer pair is added
  after them.

#### Results change: stated tolerances cover the distance measured

- **The measure of an edge's distance from its faces finds peaks beside and between a surface's knot lines** (decision
  3496), and never reads less than before: a smooth top just before a knot line, a top beside a kink, a narrow span of
  the surface and a periodic surface's seam were passed by. The healing, the STEP reader, the Booleans' fitted edges and
  `EdgeFigures` use it. Over the STEP corpus's 338 files, 158 of 149,484 stated tolerances move, every one up, by 5% at
  most.
- **Past its bound the measure refuses rather than thins** (decision 3496): an edge whose curve on a face crosses about
  15,600 to 110,000 knot lines (hundreds of turns round a surface of many spans) is given an infinite distance, which is
  never stored as a tolerance: the edge is left not SameParameter, and the STEP reader says so.
- **Cost** (decision 3498): about 1.15 times the measure before over the STEP corpus's edges; 2.0 to 3.3 times on a
  single edge on a rational, offset, extruded or revolved surface (by up to a few milliseconds), and up to 6.6 times
  where a cubic curve runs many turns past a periodic seam.
- **SameParameter never states a tolerance under the distance it leaves** (decisions 3633, 3634): in the Booleans,
  `Simplify`, sewing and wherever it is called, by up to ×4.5 in the Booleans' corpus. Where one fit is off by more than
  the tolerance asked, the curve on the face is fitted again in pieces cut at the kinks, and kept if closer; such a
  curve can now be C0 at those points.

#### Results change

- **Edges made by Booleans, sweeps and faces on found planes no longer state less than their distance from their faces**
  (decisions 3499, 3500): the Booleans' section-edge tolerance (an optimizer's figure), the sweep's and the pipe's
  (even samples) and `BRepLib_MakeFace` on the plane fitted through a wire (the edges' old tolerances) are covered by the
  every-span measure, which is stated, with a margin of a part in a thousand, where it finds more. A sweep goes on
  stating twice what its samples find, as OCCT does, and the measure only where that falls short of it. Tolerances move
  by up to 0.8% in the Booleans of OCCT's corpus (cells_test, bug31850); by more in sweeps and pipes, whose samples can
  miss a peak (bug32444's edge 8.01e-6 to 9.79e-6; edges of pipe3 OCCT states 1e-7, up to 1.7e-4); and from 1e-7 to 3.9e-7
  on offset/H3's face, whose check reports two faults where OCCT's script expects ten. A vertex a Boolean places by those
  tolerances can move within its own: volumemaker/G8's by 1e-11, and one of volumemaker/E4's by 0.0042, to the other of
  the two crossings its tolerance of 0.0042 covers (decision 3506).
- **The curve on a plane of an edge placed with a scale runs at the edge's parameter** (decision 3499): it ran at the
  placement's scale times it (OCCT's `BRep_Tool::CurveOnPlane`), 1.26e-3 off a 1.26e-3 edge of bug26330's loft; the
  every-span measures read such edges point by point, as the proof does.
- **Sweeps state their edges by the every-span measure whatever their faces' statement, and `BRepLib::BuildCurve3d`
  states what its fit reached** (decisions 3500, 3502): Draw-lite's `buildsweep`, which keeps OCCT's face tolerances,
  left bug32444's edge between two fitted faces at 8.01e-6, 9.78e-6 from the second; a 3D curve fitted to a curve on a
  surface was stated at the tolerance asked however far the fit ended.
- **A sweep along a path that comes to rest at its end keeps its frame there** (decision 3503): the Frenet law's side
  probe at a singular end stepped past the curve's end on the short pieces the sweep's approximation cuts, and the
  tangent came out reversed. bug23706_3's pipe had faces folding within 1e-5 of the end (area 57.69, an edge 0.23 off a
  section 0.22 wide, stated 0.079); its faces are now within 4.7e-4 and their area is 1.678, OCCT's script's.
- **A modified edge on a closed surface no longer keeps a placeholder curve** (decision 3504): `BRepTools_Modifier`
  paired the new curve of an edge that had two curves on a surface with the line along U at V = 0 until the edge's second
  use replaced it, and a piece of a seam used once (a Boolean cut its other side away) kept it: draft/angle/J9's
  drafted edge carried a curve 31.6 from it at a tolerance of 1e-7. The first curve is stored alone; seams end as before.
  Drafts of a flat face lying along a seam, refused until now for that curve, build (a cylinder cut in half at its seam).
- **Sweeps whose fitted faces end in very narrow knot spans no longer throw an ArgumentException** (decision 3505): the
  crossing check's grid doubled back on itself there. They are refused as before where the faces cross, and build where
  only the doubled grid did.

#### Fixed

- **Smooth B-splines (degree 5 and up with simple knots) are sampled on every knot span** (decisions 3507, 3508).
  Their adaptors call them CN whole, as OCCT's do, and give one interval however many spans they have, so code that
  samples each interval looked at a curve of 200 spans in a few places. The measure of an edge's distance from its faces
  read 0 where the two were 0.0055 apart, and `SameParameter` stated a tolerance under it; a fillet could take an edge's
  bend, and the tangency of its faces, from too few places; and a bumped surface could be taken for a plane. The
  adaptors' answers about continuity are unchanged. Splines of degree 4 and less, and single-span ones, give the same
  results at the same cost.
- **A loft between sections with such a spline, cut on one and whole on the other, matches them where they are cut**
  (decision 3510). It could cut a corner far from its place and give a wall 0.07 off and a volume 0.1% out, or an extra
  face, valid and with no warning: the edge's length and a wire's centre were taken from too few points.
- **Cost**: the measure on a smooth spline of many spans takes at degree 5 about what a degree 4 spline
  of as many spans always took, 0.22 ms rather than 0.007 for a curve of 200 spans, and up to about 8 times that at
  degree 25. Reading or sewing a part with such edges takes 2 to 4 times as long, by some milliseconds a part. Whether a
  spline surface is a plane is settled from its poles where they prove it (decision 3509), in about 2 ms at 600 by 600
  spans; one a little over the tolerance, or an offset of one, takes up to seconds, as at degree 4.
- **Known limits**: the lengths some of the kernel's own algorithms take of such a spline (fillet spines, sewing; no
  longer lofts) can be up to 2% out at 200 spans, as before; the public lengths are right. `TangentialDeflection` and
  `QuasiUniformDeflection` can still pass by a bump a few spans wide on an otherwise straight spline, of any degree.
- **Results change: were wrong, unflagged. `FindMeetings` on a freeform face no longer reads a crossing next to a notch
  in the face's natural (untrimmed) boundary as a `Touch`** (decision 3528; the known limit decision 3583 left). Where
  the surface near a piece of the edge reaches a natural edge of the face that is neither a seam nor a pole, the piece is
  read as continuous only where the surface there is shown to lie inside every tangent of that edge (straight edges
  pass; a notch, a re-entrant corner at a knot or at a pole, and a curved edge don't; nor does an offset's).
  Elsewhere the edge is halved on, and answered where its parts come away from the natural edge, or refused
  (`measurement.intersection-unsettled` or `-undecided`). Over about 10,000 calls every answer is
  unchanged but in the polyline ramp tables at a 2.5T gap, where 31 wrong answers and 10 answers the referee counts right
  are now refused.
  Crossings within a few T of a curved natural edge are still answered (none refused in 2,160 tried) but cost about
  1.6× there (1.2× with JIT); elsewhere the cost is unchanged.

#### New: `Surfaces.Gordon`

- **`Surfaces.Gordon`** (decision 3529): the Gordon surface through a network of profiles and guides (OCCT's
  `GeomFill_Gordon`), with `GordonSurface` (the surface, whether it was approximated, the contact gap, where each curve
  lies on it, and `Deviation`, a `Figure`) and `construction.gordon-failed`. The surface is measured against its curves
  on every knot span (3521): an exact one farther than the tolerance is refused, or with `allowApproximate` returned as
  approximate. It checks nothing more than that: a curve meeting another twice, near misses within the tolerance, and
  folds pass through. Use Kerf.Modeling's `NetworkSurface`, which refuses them.
- **Intended differences from native OCCT:** a network of polynomial curves is built at the curves' own degree (3526),
  not rational at three times it, and one of arcs of one kind at about a third of native's degree (3549), each the same
  surface with far fewer poles; and a network whose two families' weights disagree, which native builds up to about 2%
  of its size off one family and calls exact, holds both to rounding (3520).

#### Fixed: offsets, shells and thick solids

- **A thick solid that came out as its input is no longer a success** (decision 3551). OCCT's 3D offset took a thick
  solid with as many faces as its input for a null offset and gave the input back: on OCCT's CHE900 part it returned the
  part itself, and 38 thick solids of its offset corpus did so. It is refused (`offset.failed`). One made outwards with
  as many faces as its input is no longer inside out (a box's bottom made a wall by +3 was volume -300; it is +300).
- **OCCT's CHE900 part is hollowed wherever it is and whatever its size** (decision 3553). The round join's 3D offset
  made a vertex of a point found, by the noise of their fits, on a stretch where two section edges are one curve fitted
  twice. Shown for that part at thirty sizes and places. A known difference from OCCT, which still turns on the noise.
- **A failed offset is made again on a scaled copy** (decisions 3631, 3554; the info `offset.scaled`, values
  `exponent` and `factor`): where `Offset`, `ThickSolid` or `Hollow` fails for a reason of accuracy, the part is scaled
  by a power of two to between 400 and 800 across, offset, scaled back and checked at its own size. The engine's
  tolerances are absolute, so a small part was worked on far more coarsely than a large one. A failure costs one more
  run: 2.0 to 2.25 times.
- **An offset or shell many times too thick or half as thick as asked is refused** (decisions 3557, 3693;
  `kerf.invalid-result`): the added or removed material is held to the distance times the area of the faces bounding it,
  from above, and from below for round joins and planar faces. A result with faces in no solid of it is refused too. Not
  bounded from below: mitred joins, and results with no planar face. Faces of a wall none of whose points can be tried
  are named in `offset.unverified`.
- **A solid whose side is one closed B-spline face with a seam shells** as the same shape cut in two does (decision
  3689), where its surface doesn't read closed: it failed with "The thick solid isn't valid: Intersecting wires".
- **A thick solid's failure says which offset faces were left without a boundary** (decision 3555): how many, whether
  faces' offsets or round joins, and where the first is; value `faces-without-loops`.
- **The arc join's pipes are fitted to the offset's tolerance where it is tighter than OCCT's 1e-4** (decision 3710).
- **Known fault, not new, and silent: walls that don't fit a gap can pass through each other, or through themselves.**
  Two walls that grow into a gap too narrow for both can do so.
- **Known fault, not new, and silent:** offsetting a sweep whose path comes to rest in its middle can leave edges further
  from their faces than their tolerance says (0.1 off at a distance of 0.05).

#### Faster

- **A fillet's three-edge corners prove their fillings within their edges with feet found locally** (decision 3561);
  the global projection is kept for when that fails. A pyramid's 8 edges filleted took about 4,000 global projections,
  and now 57. Some corner warnings came from a global projection that had missed the nearest point (figures up to 0.007
  mm where the filling is proved within 7.5e-5), and are no longer given.
- **Edges against rational B-spline faces** (decision 3433): pairs of samples proved apart by the convex hull of the
  face's poles are dropped. Twelve box edges against a loft through ellipses took 640 ms and now take 15 ms. Results are
  the same.
- **Booleans on many-faced parts** (decisions 3567, 3568): a volume proof finds a result's planes parallel to a face
  once for each normal, and the validity check no longer searches a planar face's edges for seams once per wire. The
  results are the same, bit for bit.
- **Fixed: a distance to an edge on a closed (periodic) B-spline is no longer too long where the edge starts elsewhere
  than the spline does** (decisions 3569 and 3570). Where such an edge's range ran past the spline's last knot, or lay
  in another period, `Distance` could be silently too long: mostly for splines of degree 1, by up to the size of the
  curve, and now and then at the others. STEP files can hold such edges. `ProjectPointOnCurve`, in space and in the
  plane, had it too. A distance from such an edge to another edge or a face no longer warns
  `measurement.distance-unproven` without cause.
- **Fixed: the end point of a 2D periodic B-spline over a range that ends a whole number of periods up** (decision 3571)
  was far off the curve in the adaptor that searches along the curve use.
- **Fixed: a periodic B-spline evaluated at its seam, two or more periods away, could give a point far off the curve or
  surface** (decision 3572). It takes one exact parameter value, which searches for a distance use.
- **Slower: the distance from a point to a small closed spline's edge whose range leaves the spline's first period**
  takes up to 3.7 times as long (0.12 ms for 0.03 ms), as it is now proved like any other edge's. Other distances cost
  what they did.

#### Fixed

- **Fixed: a Boolean run in parallel could, rarely, leave a vertex's tolerance below the serial result** (decision
  3574). The parallel solvers that build pcurves share vertices, and one of them raised a vertex's tolerance without a
  lock (as OCCT does): a larger value could be lost to a concurrent smaller one, so the result could depend on the
  threads' timing. Raising a tolerance is now an atomic maximum, so every order gives the serial result. Not seen in a
  Boolean in any test; a stress of the raise itself lost the larger value in 41 of 3,000 rounds before. A raise costs a
  few nanoseconds more.
- **Fixed: giving a new edge the pcurves of a seam it lies along gave it only one** (decision 3575), from two OCCT bugs:
  the check that the old edge is a seam of the face always said no, and the transfer dropped a seam's second pcurve.
  Booleans never reach this case and are unchanged.
- **Fixed: a cut that never ended and couldn't be cancelled** (decision 3577). A notch of radius 0.05 cut into the
  rounded rim of a thin ring of radius 500 was still running after 330 s, and went on after its cancellation. Against a
  cylinder, a long narrow face is stepped across its narrow way by the share its long way sets (decision 2653): 1.2
  million points on each of two lines for a section 0.11 long, most of them nearer each other than the confusion, and
  OCCT removes such points one at a time, moving the rest of the line each time. The removal is now one pass that keeps
  the same points, and every loop of the walking against a quadric checks for cancellation (as now do the proved bounds
  of pcurves and the integration of a volume over a face, which the same cut showed deaf for seconds; and the least gap
  between a spline's knots, read for every volume measured, no longer copies the knots at each one): the cut ends (14 to
  95 s: the price of walking every point, see decision 3576), with the right volume, and a cancelled cut ends within a
  fraction of a second. No result changes: the walking and the points it keeps are what they were, and only the time is
  different. (A step for each parameter, which would spare the points, was tried and withdrawn: decision 3576. It made
  cuts of ordinary long parts with curved tops loose or wrong.)
- **Fixed: a boss lost in silence where two rounds touch** (decision 3578). A pocket's floor
  loop and the foot of a boss on that floor, rounded together where the two rounds touch at one point, came back valid
  with the boss gone and 242 of volume less. The face builder took a hole for outside its face because the middle of the
  hole's edge was on the face's boundary; a point on the boundary now decides nothing and other points are asked. That
  fillet is now refused (`fillet.failed`); a thousandth apart it builds, as before. This is in the face builder all
  Booleans use, and it changes a result only where a hole's edge has its middle on the boundary of the face it lies in:
  no case of the Boolean, intersection, fillet, chamfer or feature corpora does.
- **Changed: a fillet's result is held to the way its edges can move the volume** (decision 3579). A round on a concave
  edge only adds material, on a convex edge only takes it; a result that lost volume under edges that can only add, or
  gained under edges that can only take, by more than 1e-4 of the part, is refused `kerf.invalid-result` ("can only add
  to it"). Before, one loose bound served both ways and a lost boss passed it. A chamfer is held the same way only on
  edges between two planes: between curved faces its flat cut can rightly take material on a concave edge, and there
  the bound is the one it was.
- **Results change: were wrong, unflagged. `FindMeetings` on a freeform face no longer reads a crossing as a touch, or two
  crossings as one, where the surface winds round an axis within a few T of the edge** (decision 3583;
  0.12.0's known limit). A piece of the edge is read as continuous only where the surface near it is shown one sheet
  over a plane, as well as one piece in parameters. A ramp's turns lie over each other, so there the edge is halved on,
  and answered where its parts come to lie near one turn, or refused (`measurement.intersection-unsettled` or
  `-undecided`). On a grid of ramps (144 calls) the result went from 51 wrong, 38 right and 55 refused to 52 right
  and 92 refused; none that was right before is refused now. Near a pole of an offset surface the same check refuses
  where the walk needs it. A crossing next to a notch in a face's natural boundary: decision 3528.

#### New: a proof that a face neither folds nor crosses itself

- **`Surfaces.Folds(Face)` and `Surfaces.Folds(Surface, bounds)`** (decision 3624) prove a face's surface over its
  parameter box. The result, `SurfaceFoldProof`, is `Proved`, `Folds`, `CrossesItself` or `NotProved`, with where and why.
  It never says `Proved` wrongly: a fold or a crossing anywhere, however small or near the boundary, keeps it from being
  proved, and its rounding is bounded rigorously (3587, 3593). Seams of closed faces and poles are proved across; a box
  wider than a period, or outside the surface, is not proved. The work is bounded, and a cancel throws
  `OperationCanceledException` (3695). A 900-patch surface of degree 9 is proved in about 20 ms.

#### Changed: proofs count their own rounding rigorously

- **The ray proof behind point classification and the cones behind the Booleans' tangential-contact check bound their
  rounding** (decision 3584), where they used margins chosen as many times a typical rounding: extreme rational
  weights, knots very close together and lines far from the origin are covered. A ray that grazes such a face is said
  unproved and another is tried, never a wrong side. `kernel/docs/proof-inventory.md` lists every proof, what it claims
  and how it treats rounding.
- **Results change: were refused. A chamfer whose length is exactly the radius of a convex arc beside its edges is built,
  the arc's edge on that face closing to a point** (decision 3596). A cube with its upright edges rounded 5, its bottom
  loop chamfered 5, builds 25094.395102, the closed form; it failed "can't be built yet: try
  a slightly smaller length". At the radius the corner collapsed is the only answer, so this needs no
  `TightCorners.Collapse`; past the radius the default still refuses, saying what fits. `FindMaximumChamferDistance` gives
  the limit itself there (1.7 for a prism with corners of 1.7, where it gave 1.6999998). Chamfers that built before are
  the same to the bit.
- **Results change: were refused. A chamfer by distances on a straight edge between a plane and a hollow cylinder along
  it (or two cylinders along it), its ends square, is built where OCCT's chamfer fails: above all the knife edge where a
  round wall runs out tangent into a flat face** (decision 3597). OCCT's chamfer can't start there at any length, so
  Kerf cuts the section's prism and checks it against the section's closed form. Chamfers that built before are the same
  to the bit. The guide now says how a chamfer's distances are measured, and how a ball-radius chamfer converts (leg = r
  · tan(θ / 2) between planes; the two contacts at a knife edge). It builds the same whichever of the edge's two faces
  comes first in the part: where the wall came first, OCCT's chamfer made a broken shape and the chamfer (and a
  `RollingBall` one) was refused.
- **New: `ChamferMode.RollingBall`, a chamfer by the radius of a ball rolled along the edge** (decision 3598). The
  chamfer's face goes through the ball's two contacts, as some other CAD systems' chamfers do. Where
  every section of the edge is the same (two planes, a rim about its faces' axis, a straight edge between a plane and a
  cylinder along it) it's the chamfer by the contacts' distances, found in closed form: r · tan(θ / 2) on both faces
  between planes, and the knife edge's two contacts. Elsewhere it's built from Kerf's fillet of that radius, each
  section's arc replaced by its chord, and checked against the segments' volume, integrated. A second distance or an
  angle is refused; fillet faces that meet one another (a chain, a corner) fail, saying so, unless every edge converts
  in closed form.
- **New: `shape.OffsetFaces(faces, distance)`, some of a solid's faces moved along their normals** (decision 3599). The
  faces beside them extend or trim along their own surfaces to meet them; a round beside a moved face (a cylinder, torus
  or sphere tangent to it and one other face) is taken off, and put back at its radius once the faces have moved. Each
  moved face is checked at the distance from where it was, and the volume against the moved faces' areas; a tangent face
  that isn't a round, a face moved through the solid, and a round the fillet can't put back (past both faces' ends) are
  refused, saying which. A round past one face's end is put back as the fillet builds it there, with its warning,
  `fillet.past-face-end`. A boss's wall moved out 1 with the round at its foot following builds 27863.065452, the closed
  form. A `RollingBall` chamfer's failures give limits as the ball's radius, and say where the ball's contact is past a
  face's end. `OffsetFaces` records each new round as generated by its own old round, moves one solid of a shape of
  several and keeps the others (faces on several solids are refused, not thrown), and says when a round runs on into
  others. The knife-edge chamfer's cutting tool stands out only by the chamfer's own size, so a long edge's chamfer no
  longer reaches other features.
- **Fixed: intersections with planes, cylinders, cones and spheres far from the origin lost their accuracy** (decision
  3600): the quadric's equation is now made in a local system from its surface, not rewritten from its global
  coefficients. 1e6 from the origin a line met a sphere of radius 10 about 1e-4 off it, and 1e8 away no digits were
  left. This fixes hollows refused `offset.face-left-out` 3e6 and 1e8 from the origin (the result was right; the wall
  check's rays missed the sphere), and the section and projection results below. Near the origin (within 1024 in every
  coordinate) OCCT's computation is kept as it was.
- **Fixed: fillets and sweeps far from the origin** (decision 3602) are worked out on a copy moved near the origin, then
  moved back, when the part's furthest coordinate is more than 1024 times its size. A fillet of radius 0.5 1e8 from the
  origin failed on every edge at every tolerance; it now builds, the origin's result moved. The history and the
  diagnostics' shapes refer to the given shape; a diagnostic's message says where it was worked out and what to add to a
  point in it. The result moved back is checked again; where it isn't valid with the tolerances it had near the origin,
  they are raised to the numeric floor where it is (50 times the double precision of its largest coordinate) with the new
  warning `construction.tolerance-grown`, or it is given as not valid. Only a failure of accuracy near the origin is tried
  again where the part is; a refusal of principle (`fillet.too-large`) stands.
- **Changed: a swept face whose stored tolerance grew past the tolerance asked says so** (`geometry.conversion-inexact`,
  decision 3603), not only past ten times it: 1e8 from the origin a sweep asked for 1e-7 stored 4.8e-7 silently.
- **Results change: were refused. A chamfer by a distance and an angle whose distance runs past its reference face's end
  onto a round tangent to it is built, the angle measured from the reference face** (decision 3604). On a straight edge
  between planes whose flat reference face ends at a straight edge along it, onto a convex round: the contact is on the
  round at the distance (a chord, decision 3199), and the chamfer's face goes through it at the angle from the flat's
  plane. A fin 2 thick whose far top edge is rounded 1, its near top edge chamfered 1.5 at 45° from the top, meets the
  round at (1.4943, 9.8693) and the side 1.625 down. It failed `fillet.too-large`; a whole circle's rim, a slanted far
  edge and a concave round still do. Chamfers that built before are the same to the bit.
- **A rolling-ball chamfer (`ChamferMode.RollingBall`) whose ball runs past a flat
  onto a round tangent to it rolls on** (decision 3605). Its contacts are where the ball touches the round and the other
  face, as other CAD systems measure: on a wall 4 thick whose far top edge is rounded 3, a ball of 1.5
  gives 1454.709780. A ball no smaller than the round, contacts past both
  faces onto rounds, or a foot past the round's end fail `fillet.too-large`, saying why.
- **Results change: were refused. A fillet or chamfer past both faces' ends beside a straight edge between planes is
  built, warned `fillet.past-face-end` saying it runs past BOTH** (decision 3607). Past both is now where the two faces
  are past their ends at the same place along the edge, not each somewhere: a block whose top is past its end over a
  back notch and whose front is past its end over a slot elsewhere, rounded or chamfered 2, is the round as if each face
  went on there, exact, with the past-face-end warning (it was refused "too large … 1.5"). Where both are past at one
  place, the result is the round as if both went on, cut where the part is; it's refused where that can't be proved,
  where it would take the whole of the part's section beside the corner at an end of the edge (the double taper C2.5;
  decision 3609), and before the algorithm where both faces are past along the whole edge, as before. **Results change:
  were silently wrong (on 0.12.0 too).** Past one face's end, a round or chamfer that took the whole of the section
  beside the corner at an end of the edge (a tapered fin's tail), warned only as past a face's end, is refused the same
  way. A chamfer the algorithm builds past a face's end where the length is above the face's width is now warned
  `fillet.past-face-end` too, as the round there.
- **Results change: were refused. A fillet or chamfer whose contact crosses a notch with a shelf or a floor under it,
  within the corner's depth, is the round of the plain faces less the notch** (decision 3608: no
  warning, as a hole's, except `fillet.through-wall` where the round cuts into the notch's floor). It failed
  `fillet.off-round`. Where material stands proud of a face beside the edge there, it still fails.
- **Rolling-ball chamfer refusals: no `DiagnosticValue.Limit` where it isn't proved; concave edges keep the plain
  refusal** (decision 3606). A ball that folds, or one past both flats, gave a limit
  below balls that build; it now gives none. On a concave edge the ball isn't rolled onto a round and a distance and
  angle onto one keeps 3200's `fillet.too-large`.

#### Fixed: lofts and sweeps that cross themselves

- **A loft or a sweep crossing itself could build valid, depending on its size and place** (`construction.loft-folds`,
  `construction.sweep-folds`; decisions 3610, 3622): through circles along a helix reaching its next coil, refused at
  the origin and built 1e6 from it and at 1e3 times the size; through many sections; two strands crossing by a
  thousandth of their tubes; and along a hairpin whose legs overlap along the closed face's seam. Those tried are now
  refused at 1e-3 to 1e3 times the size and up to 1e6 from the origin, and their clear neighbors build.
- **A sweep or a loft of a thin section along a bent path is no longer refused as crossing itself where it doesn't**
  (decision 3688): a crossing found on the faces' coarse grids is now confirmed on the surfaces. The check stops at a
  cancel or a time limit.
- **Known fault, not new, and silent: a ruled loft's overlapping legs can still build valid** (decision 3622). An
  example: a ruled loft through circles along a hairpin 20 long, its legs 2 apart, the circles turned 37° so that the
  seam is off the line where the legs touch, builds with its legs overlapping by up to 2.9e-3, and is refused at 9.9e-3.
  A smooth loft can miss too where the parts touch along a corner of its section or at its end ring (up to 2.9e-2), or
  where it closes on itself in a crease of 120° or more and crosses itself beside it.
- **Slower:** sweeps of thin sections along a closed spline take a median 1.28 times as long as in 0.12.1 (the worst
  single sweep 3.2 times), for the check (3623).

#### Results change

- **The healing's edge fix no longer states curves closer than they are** (decision 3627): ShapeFix_Edge's
  FixSameParameter kept the edge's curves on faces at ShapeAnalysis's 23-even-point deviation, so a feature between the
  points (a tooth, a kink, a curve the healing itself had moved) was flagged SameParameter at the edge's old tolerance.
  It keeps the curves OCCT keeps and states them by their distance measured on every knot span with every peak
  refined; curves straying further than ten times the edge's size and than 1 are left not SameParameter instead (the STEP
  reader projects such a curve again, as OCCT does one stated past its precision, and the healing's own uses of the fix
  take such an edge as failed, never as fixed at the tolerance it had), and said, `exchange.curve-off-edge`. In the
  STEP corpus read with its healing, 10,848 edges in 161 of 319 files stated less than their curves lie apart (by up to
  3.15e6 times, 0.315 mm stated 1e-7); now none does. Tolerances grow accordingly (an edge's, by up to 0.3 mm), and in
  a few files past the read's largest, said by `exchange.tolerance-grown`.
- **Reads that move with the honest statement** (decision 3627): r0901_ec.stp reads with one degenerated edge fewer (its
  faces and vertices unchanged, all valid); 98 of the STEP corpus's writes after a read carry other tolerances (mostly
  only the uncertainty written) or, in about twenty, other curves the healing kept or fitted at them; bug30790.step's
  read reports 224 invalid faces where it reported 82: 142 faces whose short edge's curve on the face the healing
  fitted 479.7 off are no longer stated valid at that tolerance.

#### Added

- **`exchange.tolerance-raised` and `exchange.tolerance-understated`** (`ExchangeDiagnostics.ToleranceRaised`,
  `ExchangeDiagnostics.ToleranceUnderstated`, decision 3628): `Step.Read` measures every edge flagged SameParameter
  (its curves on faces, and its projection on a plane holding none) on every knot span, raises the tolerance of each it
  finds understated to 5% over its measure within the read's largest tolerance, and says so, naming the parts and edges,
  the count and the largest ratio; past the read's largest it leaves the edge and says that instead. With the healing on
  the corpus has nothing left to raise; with `Heal` off, 297 edges in 24 of 319 files are raised. The edges are measured
  side by side on several threads (the same figures on any number).
- **`exchange.curve-off-edge` and `exchange.curve-on-face-missing`** (`ExchangeDiagnostics.CurveOffEdge`,
  `ExchangeDiagnostics.CurveOnFaceMissing`, decision 3630): `Step.Read` says which edges bounding faces it leaves not
  SameParameter (their tolerance no figure for their curves on faces: a read with `Heal` off, or a curve the healing
  leaves straying past ten times its edge's size and 1), with the furthest measured at the same parameter, and which
  edges have no curve on a face that isn't a plane (a read with `Heal` off of a file giving only 3D curves). Both shapes
  check invalid; before, such reads said nothing (trj9_c2-pe-203 with `Heal` off: four edges 6.2e4 to 1.24e5 mm off
  their face at the same parameter, stated 1e-7).

#### New: the section of two faces as geometry

- **`BooleanOperations.SectionCurves(Face first, Face second, options, cancellationToken)`** (decisions 3636, 3719):
  `Result<SectionCurves>`, without building a shape. Each `SectionPiece` (in `Curves`) has its 3D curve and range, its
  curves in both faces' parameters (`OnFirst`, `OnSecond`) and a `Tolerance` that covers all three; each `SectionTouch`
  (in `Touches`) is a point where the faces only touch, with its parameters on both. Pairs of planes, cylinders, cones,
  spheres and tori bounded by their own parameter ranges are intersected in closed form where the curves are lines and
  conics, about twice as fast as `Section` (a plane and a sphere 0.33 ms against 0.73). Other faces go the section's
  way, at its cost. `Section`'s checks apply, with its codes. On the surface/surface corpus it passes 87 of 119 against
  `Section`'s 83.

#### Fixed: a cut ball read back wrong from STEP

- **A ball with a corner, a box, a hole or another ball cut out of it could come back from STEP as the rest of the
  sphere**, valid and with no diagnostic: 1,696.5 for 791.7, in about half of all orientations (decisions 3639 to 3642).
  So could any face of a sphere, a turned surface or a closed spline surface whose boundary runs through a pole along the
  seam, and such faces in files from other systems that hold only 3D curves. The files Kerf wrote were right: read again,
  they give the right part. OCCT 8.0.1 has the same code.
- **A hole that doesn't touch the seam, in a part turned from a spline or in a stretched sphere, came back from STEP as
  the solid inside the hole**: 2.1 for 631.0, valid and with no diagnostic (decision 3642). Kerf's own files gave it.
- **A face with a vertex loop on a sphere, a turned or a spline surface whose boundary the file winds backwards** is
  now read by its neighbors in the shell where they can tell (decision 3642).
- **`FixFace` on a face read with `Heal = false`** gives a dent's face, where it refused some or gave the rest of the
  sphere, and refuses a face with a vertex loop and holes, where it could give the inside of a hole (decision 3642).
- **Known limits.** Files from other systems in which a closed surface has no seam edge can still be read wrong,
  mostly on turned and closed spline surfaces, some with no diagnostic. So can a few cuts in a ball's wedge or a part
  turned through less than a full turn, where a file holds 3D curves only or 2D ones for some of its edges (6 of 701
  random cuts, each wrong before too). A part with a hole that touches the seam at a single point, or whose file has
  2D curves for only some of its edges, can come back with the right volume but `IsValid` false. A very small part cut
  along its seam (0.03 of the size of the others) can come back with a wrong volume (0.0140 for 0.0169) and `IsValid`
  false, with no diagnostic. A spline surface whose ends miss each other at the seam or a pole by 1E-7 to 1E-3 isn't
  taken as closed, and with a hole in it can be read as the inside of the hole with no diagnostic, as before. So can a
  patch of a closed surface whose file also has vertex loops at poles it doesn't reach. A face at the tip of a turned
  part cut by a thin rod, whose boundary the file winds backwards, now gives a wrong volume (633.5 for 632.4) with no
  diagnostic; it read right before.

#### Fixed: closed rational B-spline surfaces whose end weights differ

- **A STEP file of such a surface or curve read back as another shape, silently** (decisions 3645, 3643, 3594): a loft
  joined round its loop (its closing edge weighted 1 to 3.06) read as 6583.89 where it is 6470.58, and a sphere
  reparametrised the same way as an open shell of volume 0. The reader makes closed curves and surfaces periodic, as
  OCCT's does, by dropping the last pole or row; it now does so only where that is the same geometry, and gives a whole
  closed face its seam where a proved bound shows its ends meet.
- **`Simplify`, and the simplify after a Boolean, give the right face across such a surface's seam** (decisions 3646,
  3718): a fuse of such a loft's two halves was the wrong solid; it is now the loft, its side one face with its seam.
- **New warning `exchange.solid-not-closed`** (`ExchangeDiagnostics.SolidNotClosed`, decision 3644) of `Step.Read`, for
  solids of the data that read back with a shell that isn't closed, naming their STEP entities.

#### Fixed

- **Fixed: a smooth loft whose surface pinches or folds exactly on a row of the fold check's samples was made, valid, with
  no diagnostic** (decision 3647). An example is a square lofted to the same square turned 180° with
  `CheckCompatibility = false`: a double pyramid pinched at mid-height. Another is a loft side that is a flat bow-tie. Its
  ruled twin was already refused. Each is now refused with `construction.loft-folds`. The check is shared with sweeps
  (not where corners were transformed, which warn as before, decision 3385). It runs last, so results refused for another
  reason keep it.
- **Fixed: a loft or sweep whose side passes through one of its own planar caps was made, valid, with no diagnostic**
  (decision 3648). A smooth loft through closely spaced uneven rings, coaxial ones included, dipped below its first
  ring and came back up through the cap. A side crossing a planar face of the result inside its outline (clear of its
  rim by a thousandth of the shape's size) is now refused with `construction.loft-folds` or `construction.sweep-folds`,
  saying what to do: space the sections near that end further apart, use fewer, or join them with straight (ruled)
  sides. Ordinary lofts and sweeps cost 1.03x to 1.07x, a disc swept along a helix 1.04x to 1.07x. A side that crosses
  itself without passing through a cap is still not seen.
- **Fixed: a sweep through a closed section and a point (a vertex section at its start or end) returned an open shell
  as a success**, with half the cone's volume and no cap, though a solid was asked (decision 3650). It is now the solid
  cone. `MakeSolid = false` still gives the shell.

#### Fixed: crossings at a closed edge's start, and offset surfaces' derivatives

- **`Edge.FindMeetings` gave a crossing at a closed edge's own start half-way round the edge**, off the face (decision
  3653). It is now where the edge crosses.
- **`OffsetSurface.Derivative` with more orders in u than in v left out part or all of the offset** (decision 3655),
  through the surface and its adaptor. `Derivatives` and `Evaluate` were right and haven't changed.

#### Fixed: wrong results given as successes

- **`Shell.FromSurface` with bounds on a periodic surface is the piece asked for** (issue 108, decision 3656; this is
  what `ShapeFactory.FromSurface(surface, bounds)` calls). Part of a torus, sphere, cylinder, cone or surface of
  revolution had its two ends made one edge: 44.0 for a torus patch of 104.9, invalid, and a success. OCCT's
  `BRepLib_MakeShell` does it.
- **It checks what it made, and bounds wider than a period are refused** (decision 3657), by `Face.FromSurface` too,
  which gave 0 to 7 about an axis as 0 to 0.717, valid and a success: `construction.shell-parameters-out-of-range` and
  `construction.parameters-out-of-range`.
- **A solid whose openings face each other has no volume** (issue 109, decision 3658): a cylinder without its side, a
  pipe without its ends or a box without two opposite faces measured a figure with nothing said, as the openings
  cancelled in the test of decision 3409. `IntegrateVolume` and `Measure(Dimension.Volume)` now fail
  `measurement.accuracy-unconfirmed`. Faces that meet without sharing their edges still close, and so do faces a slit
  apart that is too narrow to matter to the `MassOptions.Tolerance` asked for.
- **`Moved` and `Located` with a placement that mirrors make a sound solid** (issue 110, decision 3659): a mirrored box
  measured -6000 where its mesh measured 6000. The mirror now goes into the geometry of a shape with faces, as OCCT's
  `BRepBuilderAPI_Transform` puts it, so **such a copy no longer shares geometry with the original**
  (`SharesGeometryWith`, `IsSame`). Edges, wires and vertices, and placements that don't mirror, are as before; so is
  `throwOnInvalid`. **Upgrade notes.** These change without an error or a warning in code that mirrors with `Moved`,
  `Located` or `placement * shape`:
  - **`mirroredByPlacement.Reversed()` now turns the solid inside out.** It was the way round the fault. The volume is
    negative, `IsValid` is still true, and a later Boolean gives a wrong result with nothing said. Remove the
    `Reversed()`, and any `Math.Abs` on the volume.
  - **`Located(Placement.Identity)` no longer undoes a mirror.** The mirror is in the geometry. Keep the original, or
    mirror again.
  - **`shape.Placement` no longer holds the mirror**, so `other.Moved(shape.Placement)`, or a placement relative to it,
    doesn't mirror. Keep the mirroring placement in a variable of its own and use that.
  - **`Located(p)` after a mirror puts the part somewhere else.** It moves the part by the difference from the placement
    it has, and that no longer holds the mirror: after `Moved(mirror)` it is the one from before the mirror, and after
    `Located(mirror)` the identity (Kerf.Modeling's objects keep the one from before in both). A part at (30, 0, 0),
    mirrored across x = 0 by `Moved` and then `Located` at the identity, was at (0, 0, 0) and is at (-60, 0, 0). The old
    `part.Moved(mirror).Located(p)` gave the part at `p` *not* mirrored: write `part.Located(p)` for that. For a
    mirrored copy at `p` write `part.Located(Placement.Identity).Moved(mirror).Located(p)`.
    `part.Located(p).Moved(mirror)` mirrors `p` too.
  - **Two `Moved` by one mirror aren't equal** (`IsSame`, or as a key), and a face or edge of the original, moved, isn't
    found in the mirrored solid. Mirror once and reuse the result, and take faces from the mirrored solid itself.
  - **Each mirrored copy costs a copy.** 200 mirrored `Moved` of a 406-face plate took 0.1 ms and take 2.9 s and 202 MB;
    a STEP file of 50 of them went from 1.6 MB to 110 MB. Mirror the part once, then move that copy to each place: those
    share.
  - **`Moved` and `Located` refuse a mirror they can't make exactly** with an `ArgumentException`: a face with an offset
    curve whose range isn't its edge's, which only an approximation past its tolerance could carry. Use `Transformed`,
    which warns.
  - A lone `Face` faces the way it did, but a mirrored solid's faces now face out, and a face in a compound turns with it.
- **BREP, STEP and model trees that place a part by a mirror read as sound solids**; a face mirrored inside a shell, which
  can't be parted from its neighbours, is read as it is with the new warning `exchange.mirror-inside`.

#### Fixed: sweeps through several circles thinner between them; what a sweep does between and past its sections measured

- **Fixed (results change): a sweep through several circles whose seams the frame, or their own placement, turned apart
  by up to 36° came out thinner between them** (decision 3660; issue 118): two discs of radius 5 under a rail turning
  30° made 2251.0 for a cylinder of 2356.2. The circles' seams are now lined up before the sections are paired. Sections
  that aren't full circles, a circle beside one, and two circles whose seams already meet or lie further off sweep as
  before. Three or more circles in a row are lined up however far apart their seams are: some of those were wrong too,
  or refused, and they may have fewer faces.
- **New: `SweepOptions.TurnCircles`**: whether circles are so turned; by default they are, and swept as given where that
  fails (decision 3660).
- **New: `SweepMeasure.Through`** (`SweepThrough`): how far a sweep through several sections runs on past the first and
  the last (decision 3661; issue 116).
- **New: `SweepMeasure.RailPass`** (`SweepRailPass`): where an auxiliary spine passes so near the spine that the sections
  turn over (decision 3663; issue 117).
- **New: `SweepThrough.Spans`** (`SweepSpan`, `SweepStray`, `SweepSize`): how far it swells, narrows and turns between
  each two sections, and `SweepThrough.LargestLean`, how far it leans between them (decision 3662; issue 115).
- **New: `SweepThrough.WallsTo`** (`SweepWalls`, `SweepWall`): the wall between two sweeps along one spine, an outline
  and a hole or two holes: its thinnest, what it is proved to keep, and where one runs through the other (decision
  3664; issue 114).
- **New: `SweepThrough.Crease`** (`SweepCrease`): the crease a sweep through several sections makes where its closed spine
  starts and ends (decision 3665; issue 121).

#### Fixed

- **A planar offset of a profile with curves is whole, whatever order its edges are given in** (decision 3671). Where a
  curve met a straight side, `Offset2D` (and `Operations.Offset` of a sketch) could leave a side out, or leave a gap as
  wide as the distance between two sides, and call it valid. **Such results change**: a curve's parallel and its
  neighbour's now meet at the corner; with `JoinKind.Intersection` a curve is carried on along its tangent to the mitre,
  by a straight edge. Offsets of a few hundredths, of text for one, no longer have gaps of up to 0.1 µm between a curve
  and its neighbour.
- **A planar offset with a gap or a side missing is refused, `offset.incomplete`**, with where (decision 3672).
  `IsValid` passed them, as the corner's tolerance had grown over the gap.
- **STL and 3MF exports warn of faces that enclose nothing, `exchange.surface-not-closed`** (decision 3670). The files
  are as before.
- **glTF exports draw open faces from both sides** (decision 3670): their material is `doubleSided`. Closed parts'
  files are byte for byte as before. Read back, a material that says `doubleSided` and nothing else is no color; it was
  read as white.

#### Fixed: a point lost by STEP, and glTF contents passed over in silence

- **`Step.Write` lost a point nested in a compound with a face or a curve**, with nothing said (GitHub issue 129,
  decision 3674). It is now written. A piece with no STEP form, such as an edge with no curve, is still left out, and
  now said with the warning `exchange.part-not-written`. The points are written as a set of their own, as they are where
  they aren't nested, so a shape read back with one is an assembly of its curves or faces and its points, which carry no
  colour.
- **`Gltf.Read` says what it passes over** with the new warning `exchange.content-skipped`: copies placed by
  `EXT_mesh_gpu_instancing`, skins, morph targets in use, hidden nodes, and extensions it doesn't know (GitHub issue 126,
  decision 3679).
- **`ReadLimits.MaxTriangles` counts a glTF mesh at every place it stands**, not once. **A file whose copies pass the
  limit is now refused**, where it was read; the default is 50 million. Raise `GltfReadOptions.Limits`'s `MaxTriangles`
  to read such a file (GitHub issue 126, decision 3679).

#### Fixed: a sweep whose section reaches a bend's center

- **`Sweeps.Measure` tells a section reaching a bend's centre from one past it** (decision 3684): within
  `Precision.Confusion` of the centre, either side, is a touch (`SweepBend.Touches`, ratio 1), judged on the sections'
  exact support, not on their polygons, which stood up to a millionth of the reach above it. A section a millionth inside
  the centre now measures under 1.
- **The sweep's fold check takes a torus whose tube reaches its axis to within the tolerance as a horn torus** (decision
  3684), not a spindle: the three-point arc's radius 1e-15 short of the disc's had failed it.
- **A sweep of a line section starting on the sweep's axis** (a corner on a bend's centre) makes a cone with its apex
  there, where it failed on a direction of zero length, as OCCT does (decision 3684).
- **A sweep whose section has a corner within a hair of the sweep's axis builds** (decision 3684), where the second face
  read the degenerate edge of the corner's tiny path and failed as `engine.null-object`. The corner's vertex holds the
  path whole (its tolerance 1.1 times the path's chord, or round a closed bend its diameter), up to 1e-4; past that the
  sweep fails with `construction.sweep-failed`.
- **Fixed: the length of a B-spline with knot spans only a few units in the last place wide was wrong, silently**
  (decision 3685): a degree-9 wave on knots crowded toward 1 measured 1.2% long, and every point by length past such
  spans moved with it. Such spans are now evaluated from their start knot, and lengths, points and placements by length
  are right to 1e-9 (points to the nearest parameter the curve has), on periodic B-splines and offsets of B-splines too,
  and at large knot values. Points by length on a periodic B-spline with such spans were 2e-3 off and are now right. An
  edge with no 3D curve whose 2D B-spline has such a span (a line 13 long measured 8) is refused with
  `measurement.accuracy-unconfirmed`, as is an offset whose direction is undefined in one; the curve evaluators'
  `Length` throws that refusal as a `ResultFailureException` carrying its diagnostic. A rail sweep's guide and a sweep
  path's placement of its sections on such a spline are measured the same way.
- **Changed: the point classification queries refuse a NaN or infinite point (or one past 2e100) and a NaN tolerance**
  (a face's parameters no face can have stay `Out`) with an `ArgumentException` naming the argument, on every kind of
  shape (decision 3686). A NaN tolerance threw only on a shape with a loose face, and a point at 1e300 threw a
  zero-norm direction from inside the classifier.
- **Results change: were wrong. The length along a periodic curve over a range outside its period**
  (`Curve3D.LengthBetween`, the curve evaluators' `LengthBetween`) is now measured turn by turn (decision 3687). A
  periodic B-spline measured 0 for a whole turn over [1.5, 2.5], half a turn over [0.5, 1.5], and 4% short on knots
  crowded toward 1; ranges within the period are unchanged.

#### Fixed: classifying a point of a solid damaged to 1e300 threw out of the classifier

- **The classifier says UNKNOWN where the solid's box reaches past the kernel's infinity, 2e100, on a side where it
  isn't open** (decision 3691): a face damaged out of proportion (a pole at 1e300) can't have a line's crossings with
  it computed in doubles. Before, `ClassifyPoint` on the repository's damaged lofts (`1822-loft`, `78-loft`,
  `846-loft`) threw a zero-norm `ArgumentException` from inside the classifier (from a line's intersection with the
  damaged face, from the fallback lines, or from the point at infinity's classification for a point outside the box),
  which read as the caller's misuse. A point on a vertex or edge of such a solid is still ON.
- **The point/surface extrema no longer throw from a point whose square distance to the surface overflows** (decision
  3690; past about 1.3e154). The nearest-point recovery added in this release (decision 3479) read the nearest extremum
  by an index none could set where every extremum was infinitely far, and threw `OutOfRangeException`
  ("NCollection_Sequence::Value") out of `ExtPS` (so `Surface.Project` answered no point). It now adds nothing there, and
  the extrema are OCCT's.
- **A point's classification never lets an unexpected exception out** (decision 3692): `ClassifyPoint` and `Classify`
  answer `Containment.Unknown` with the warning `measurement.classification-failed`, which names the exception's type,
  message and where it was thrown. Cancellation and the caller's misuse (a point past 2e100, a NaN tolerance) still throw.

#### New

- **`Cancellation.Within(TimeSpan)`** (decision 3694): a scope like `Cancellation.Use` that cancels after the span.
  Past it the operation running throws **`TimeLimitExceededException`**, an `OperationCanceledException` naming the
  limit (`Limit`), so a limit reached is loud and told apart from a user's cancel. Scopes nest; the earliest limit stops
  the work. `Cancellation.ThrowIfRequested()` and `ThrowIfRequested(token)` are public, for a host's own loops.
- **`ChamferOptions.WorkLimitScale`** (1 by default; decision 3697): Kerf's own chamfer construction (where ChFi3d fails,
  and the rolling-ball chamfer from its fillet) has a counted budget of 100,000 steps; a budget spent fails
  `fillet.work-limit-reached`, values `steps` and `work-limit`.

#### Breaking changes

- **`ChamferOptions.Timeout` is gone, and `fillet.timed-out` is `fillet.work-limit-reached`**
  (`FilletDiagnostics.TimedOut` is `WorkLimitReached`; decision 3695): Kerf has no time limits of its own. Bound the time
  with a token or `Cancellation.Within`.
- **`Surfaces.Folds` throws on cancel** (`OperationCanceledException`, or `TimeLimitExceededException`), where it returned
  "not proved": a cancelled proof is never a result a host would keep.

#### Changed: Kerf.Modeling's tolerance policy

- **`ChamferOptions.Tolerance`** (new, decision 3709): how near its edges a chamfer's guide is kept where the chamfer is
  built again along its edges; null keeps 1e-7. Kept to 1e-9 of the edges' size, the tube a hundred and a thousand times
  the size is built right where 1e-7 refused it (`fillet.off-distance`).
- **The 3D offset's arc-join pipes are fitted to the offset's tolerance where it is tighter than OCCT's 1e-4** (decision
  3710), so a shell can be checked to its own tolerance. A caller asking less than 1e-4 gets the closer pipes too:
  OCCT's `offset/shape/A1`, whose `offsetshape` returned the solid unchanged, now builds its 5 mm thick solid (decision
  3711).
- Otherwise Kerf.Modeling's defaults now follow one size rule per operation type (decisions 3700 to 3708);
  the kernel's own defaults (`FilletTolerances`, `OffsetOptions.Tolerance` 1e-4, `SweepOptions.Tolerance`) are unchanged
  and are what a kernel caller gets.

#### New

- **`HealingOperations.RaiseTolerances(shape, raises)`** (decision 3712): the shape with the tolerances of the vertices,
  edges and faces given raised to the values given, never lowered; an edge's vertices go up with it and a face's edges
  and vertices with the face. The input isn't changed: the result shares every sub-shape that didn't change, and its
  history maps each one that did. For callers that measured how far a part lies from where its tolerance says and state
  it. A larger tolerance is a wider fuzz for Booleans and checks near the part.

#### Fixed: touch points and curves near a sphere's pole

- **A sphere resting on a cylinder now touches it at a point.** `Section` and `SectionCurves` gave nothing for a sphere
  touching a cylinder from outside: the point was dropped, silently (decision 3715).
- **A sphere and a cylinder whose curve passes near the sphere's pole meet in the right curves** (decision 3716).
  Near Viviani's curve (a cylinder r = 0.5 whose axis is 0.4999, 0.50001, 0.5001 or 0.5005 off a ball r = 1), the
  section was a success with no curves and only their end points. Nearby (0.497 to 0.4995, 0.501), the curves were up to
  2% long. At 0.49999 the section is now refused (`kerf.invalid-result`), not short.
- **Booleans of a ball and a cylinder near Viviani's curve are right.** At an offset of 0.5005, the cut and the fuse were
  silently wrong (a cut of 5e-7 for a true 2.98395, a fuse of 3.14159 for 6.12555); at 0.499, 0.4995, 0.5001 and 0.501
  they were refused. All are now right, to 1e-8 of the closed form's volume (decision 3716).
- **A sphere and a cone passing near the sphere's pole meet in the right curves** (decision 3716). A cone passing
  1e-4 from a ball's pole gave a success with no curves; nearby offsets were 2e-3 to 46% long. Booleans of a ball and a
  cone there, refused before, are right.
- **`SectionCurves` of two elementary faces is checked against the surfaces' equations** (decision 3717). A section
  missing a piece is refused as `boolean.section-contact-missed`; a curve off the faces' intersection (a ball sunk 1e-8
  into a cylinder gave its loop 35% long, every point within tolerance of both faces) as `boolean.section-curve-off`
  (new).

## 0.12.1

0.12.1 is 0.12.0 with fixes to two false refusals a user hit, each a failure where the result was right. A cut by tools
that touch each other face to face is made again (a 0.12.0 regression), and is no slower with many such tools; the loft
fix is in Kerf.Modeling. Nothing else changes: every other result is 0.12.0's.

### Fixed: false refusals

- **A cut by several tools that touch each other face to face is made again** (decisions 3424, 3425): a cut whose
  tools touch where they cross the object, as a groove and a joint running from its side, failed
  `boolean.section-edge-lost` in 0.12.0 though its result was right, as the check read a piece of the section the
  tools' touching faces share at the wrong place. The check now reads such a piece where it lies; it still finds a
  section edge lost where tools touch. With many tools, it classifies a crossing only against the solids near it: a slab
  cut by 400 touching boxes spent 8.3 s in the check, now 0.3 s.

## 0.12.0

0.12.0 is the release for Swarf, the CAD app over Kerf, and for lofts. More results that came back as a success while
wrong are now right or fail: fillets and chamfers that run into the rest of the part, Booleans of loose inputs or near a
seam, sections that miss a contact, B-splines with crowded knots or of high degree, trimmed faces' boxes, points on a
loose face, and measures of parts whose edges' tolerances grew. Where an edge meets a face is certified, a sweep is
measured before it is built, and a diagnostic says whose a failure is. To upgrade, read the breaking changes (the
minimal-twist frame by default and its new name, `Surfaces.Fill`'s new refusals, `Severity`'s numbers), then the new
codes and warnings. Each entry under "In detail" names its decision.

### New

- **Where an edge meets a face:** `edge.FindMeetings(face, MeetingOptions)` gives every crossing, touch and stretch
  within the tolerance, certified by subdivision on the tolerance band, on elementary, B-spline, Bézier, extrusion,
  revolution and offset faces and offset curves; where it can't settle one it fails
  `measurement.intersection-unsettled`, never a missed meeting.
- **A sweep measured before it is built:** `Sweeps.Measure` (`SweepMeasure`, `SweepBend`) gives the tightest bend
  against the sections' reach, proved or found, the largest tilt and twist; `SweepOptions.CornerAngle`;
  `EdgeCurve.LargestCurvature` and `EdgeCurve.FrameLaw` (`CurveFrameLaw`).
- **Surfaces:** `Surfaces.Coons`, the Coons patch of two, three or four sides, its edges on them exactly.
- **Booleans:** `BooleanOperations.CheckSplit(arguments, tools, split)`, the split's proof for a caller that splits
  unchecked; `SimplifyOptions.KeptShapes`, the vertices and edges `Simplify` must keep.
- **Whose a failure is, for an app:** `Severity.Info` and `Diagnostic.Info`, below a warning; `Whose.Caller` for an
  argument Kerf refused, and `Whose.Bug` for an index past the end of the kernel's own collections, a broken invariant
  or a check of data only Kerf makes; reading a failed result's `Value` throws a `ResultFailureException` carrying its
  diagnostics.
- **New codes:** the errors `fillet.off-round`, `boolean.section-edge-lost`, `boolean.section-contact-missed`,
  `construction.sweep-folds`, `construction.sweep-closed-corners-turned`, `construction.fill-not-tangent` and
  `construction.fill-undetermined`; the warnings `fillet.through-wall`, `fillet.past-face-end`,
  `offset.tolerance-grown`, `boolean.loose-input`, `exchange.tolerance-grown`, `construction.sweep-transformed-corner`
  and `construction.fill-unmeasured`; `boolean.made-again-closed`'s value `gaps-left-within-tolerance`.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- **Fillets and chamfers that run into the rest of the part:** a round on a straight edge wider than a wall beside it
  ran through the wall (a box shelled 2 thick and rounded 7): it is the round cut through the wall, warned
  `fillet.through-wall`. A round over a hole beside its edge rested on the hole's rim; a fillet past the end of a face,
  over a shallow notch, over a blind pocket, or a chamfer measured from a curved face beside a plane (179.5 for
  9411.9), or by a distance and an angle onto a tangent round (25.7 mm³ off), is right, warned
  `fillet.past-face-end`, or refused (`fillet.off-round`, `fillet.too-large`); a made face passing through another
  part of the result fails `fillet.self-intersecting`. A face kept whole whose vertex a fillet wrote into was in the
  history as deleted.
- **Booleans:** of an outward offset, shell or thick solid of a face turned or extruded from a Bézier or a conic arc
  (since 0.10.0); of loose inputs whose result only the loose tolerance excused, or holding a solid inside out (a solid
  of -0.0316), now `kerf.invalid-result`; a result that lost an edge where two faces cross fails
  `boolean.section-edge-lost`; a cut, common or fuse with a plane face a few tolerances from a torus's, cone's or
  revolved seam lost the sliver between them, and is right; a split near a seam is right, and a split proves its pieces
  sum to the solid; a section of a face that isn't elementary that misses a tangential contact (16 cases of an SSI
  corpus: a tangent line returned as its two ends) fails `boolean.section-contact-missed`.
- **B-splines:** on knots crowded closer than 1e-12, lengths (80.36 for 80.65), positions, areas (1.9% short), volumes,
  distances (0.042 too long) and `Segment` (a span dropped, 1.3 off) are right; derivatives of spans of degree 15 and
  up, and of rational spans of degree 6 to 14 whose weights spread past 4, by the geometry and through adaptors, were
  wrong by about 3^degree of the rounding and are right; a Bézier piece of degree 25 was 0.41 off, now 1e-12.
- **Boxes:** a trimmed face's optimal box took extremes lying in a hole or cut away; a part whose faces are revolutions
  with extremes on their edges (OCCT's bug30790.step) was boxed up to 2.5e-4 over and called known: it is now
  `Enclosure` or measured.
- **A point on a loose face:** `IsOnFace` and `ClassifyPoint` on a face no shell holds called anything more than 1e-12
  off it out, whatever the tolerance asked.
- **Measures:** the volume, area, center and moments of a shape whose edges' tolerances grew (after a Boolean or a
  split) were wrong and depended on the point taken about; a solid beside loose faces (NIST's CTC-05, 1.06% of the
  part) fails `measurement.accuracy-unconfirmed`.
- **Sweeps:** the corrected Frenet frame twisted where a path isn't planar (14.46° too far over two turns of a helix);
  sweeps that cross themselves were built; a thin tube fitted closely came back inside out; the transformed corner
  turned the section, unsaid. Each is right, refused (`construction.sweep-folds`) or warned.
- **Fills:** `Surfaces.Fill` returned a face missing its G1 or G2 edges, or over a plate its boundary doesn't determine
  or that is singular: each now fails, saying what it misses.
- **Files:** a face turned or extruded from a trimmed curve whose face reaches past the trim was written to STEP cut
  short.
- **Platforms:** whether a Boolean's clean was valid where it glues spline edges hung on the last bit of a cosine
  (Windows x64 against macOS arm64).
- **Hangs and crashes:** the Frenet and corrected Frenet laws looped forever, or overflowed the stack, on a curve that
  stands still over a span or whose knots crowd at its end; a torus from 0° to 720° made an empty solid.

### Breaking changes

These no longer compile; each says what to do instead.

- **`CurveFrameMode.CorrectedFrenet` is `CurveFrameMode.MinimalTwist`**, rotation-minimizing off a plane too.

These compile but behave differently; each says what to do.

- **Sweeps' defaults:** `SweepOptions` defaults to the minimal-twist frame and right corners, where it was OCCT's
  corrected Frenet frame and transformed corners: for the old results write `Frame = SweepFrame.CorrectedFrenet` and
  `Transition = TransitionMode.Transformed`. A sweep that crosses itself, or round a closed path with corners whose
  frame comes back turned, now fails.
- **`Severity`:** `enum Severity { Info, Warning, Error }`, so `Warning` and `Error` are now 1 and 2; convert stored
  numbers by name. `boolean.made-again-closed` is an info where `exact` is 1 or every gap left is within tolerance.
- **`Surfaces.Fill`** fails where its face misses a G1 or G2 edge (`construction.fill-not-tangent`), where its boundary
  doesn't determine its plate (`construction.fill-undetermined`), and where a singular plate misses its constraints;
  its plate, and the corners where three or more fillets meet, no longer depend on how the parameter plane is turned:
  fillet corners move slightly, long or narrow fills most, and no longer match native OCCT's to the bit.
- **`IsOnFace` and `ClassifyPoint` on a loose face** read the point's distance against the tolerance asked.
- **Refusals and figures:** a torus whose minor arc doesn't run forward by more than nothing and at most a turn throws
  `ArgumentOutOfRangeException`; an empty common of solids overlapping past ten times their tolerances fails; OCCT
  #344's fuse and common fail `boolean.section-edge-lost`; volumes of offsets and shells of turned faces move by parts
  in 1e7 to 1e6; some edges' tolerances grow slightly after a Boolean; reading a failed result's value says its error
  once.

### Performance

- **Quicker, with the same results:** `IsOnFace` and `ClassifyPoint` on a face of many holes, thousands of times at
  40,000 holes, and 3 to 8 times on single faces; `DistanceTo` a B-spline of many poles about 18 times (pole bounds
  kept with a frozen shape); a point by length on a stiff spline in milliseconds, not up to a second; high-degree
  curves and faces 0.1 to 0.3 of the old time.
- **Slower, for right answers (the owner's rulings):**
  - Fillets: the face check, where an edge is within reach of a face the fillet made: a shell's top edge about 5%
    slower; ordinary fillets within the noise. A chamfer's distance stays OCCT's chord in 0.12.0 (a rolling-ball
    measure is planned for 0.13.0), and a chamfer by a distance and an angle onto a tangent round is refused.
  - Sections: proving the contacts of faces that aren't elementary, 1.3 to 1.6 times on sections of a part against
    a moved copy of itself, about 1.3 times for a crank arm against a plane, and 1.4 to 1.6 times for faces of high
    degree with weights against a plane; sections of elementary faces cost nothing more.
  - Boxes: OCCT's bug30790.step, whose faces are revolutions with extremes on their edges, `Bounds()` 3.2 times
    (322 to 1,037 ms), as those faces are measured.
  - Sweeps, measured and checked: ordinary sweeps 0.55 to 1.4 times the old time and 1.04 to 1.8 times the
    allocation; a straight sweep of a rectangle about 1 ms more; springs whose coils clear 40 to 140 ms more.
  - B-splines: spans up to 1.33 times, through an adaptor curves 1.0 to 1.5 times and surfaces 1.0 to 1.7 times;
    the section-edge check on every Boolean about 0.6% of the builder's time on an ordinary Boolean and 1% to 2% on
    large ones (a plate with 900 holes).
- **Against 0.11.0, whole models** (the release bench on a quiet machine, `docs/benchmarks/2026-12-16-f5d4cccb5.md`):
  times are level or better. Bento's examples recalculate in 348 ms where they took 353, allocating 142 MB where they
  took 141, the bottle 153 ms where it took 157, and 225 ms under a host's settings where they took 294; opening is the
  same (944 ms against 937). Allocation is 2% to 9% higher on the users' cases (chamfer-housing +9.4%, collapse-housing
  +6.6%, fuse-detent +5.7%, the enclosures +3.0%), the loft of three circles allocates 12.5% more (922 KB against 820)
  and the complex Booleans' clean 9.2% more. Two figures that move between runs, the longest collector's pause with the
  parallel rounds (21.8 to 30.9 ms) and the host's parallel speed-up (11.5 to 8.87), are the machine's: timed again
  side by side the same morning, 0.11.0 gave 32 and 21 ms and 8.79 and 8.75, 0.12.0 27 and 26 ms and 8.89 and 8.83. The full
  corpus differs from 0.11.0's in one case of 17,872 (bugs/filling/bug23380, decision 3421).

### In detail

- **Results change: were wrong. A Boolean with an outward offset, shell, hollow or thick solid of a face turned (or
  extruded) from a Bézier or a conic arc is right, and the result keeps the tolerance asked** (decision 3145; since
  0.10.0). The offset carried each face's surface on past its edges with its parameters moved (the exact B-spline
  conversion of a surface of revolution, taken since 0.10.0 where the parameter-keeping approximation missed 1e-7), and
  the shell's edges grew to 0.83 to cover that where 1e-4 was asked. A box placed on such a shell's floor lost the
  floor's slab: a common of -71.37 where the shell (7126.21) is the answer, an arc side's -200.69, a shell 2 thick short
  by 298 with no warning, one 0.1 thick an empty common, all successes. Such surfaces are now carried on exactly,
  keeping their parameters (`GeomLib.ExtendSurfByLength`: a cone, sphere, torus or surface of revolution retrimmed along
  its angle, a meridian or an extrusion's curve carried on), and every extension is checked at a grid of the surface's
  parameters: past 1e-7 it warns `geometry.conversion-inexact`. An offset of a face whose surface is the offset of a
  B-spline, carried on by a conversion that moves its parameters as before, now warns `geometry.conversion-inexact`
  where it was silent.
- **Results change: convention.** The volumes of those offsets, shells, hollow and thick solids move by parts in 1e7 to
  1e6, as the wall past the rim is carried on exactly (the Bézier bowl's shell 0.5 thick, 7126.2128 to 7126.2147); they
  were right before to within that. The tea cup's bowl shelled 3 against the bowl moved up by the size check's allowance
  and half a unit more passes where it was refused, as the shell's loose box no longer reaches twice its radius out; it
  is refused once it leaves the bowl's box grown by a quarter of its diagonal (decision 3145).
- **`offset.tolerance-grown`** (decision 3146): a warning from `Offset`, `ThickSolid` and `Hollow` where the result's
  edges or vertices have a tolerance more than 100 times the larger of the tolerance asked and the input's; its values
  `largest` and `asked`.
- **`boolean.loose-input`** (decision 3147): a warning from `Fuse`, `Cut`, `Common` and `Section`, checked or not (not
  `Split` or `Partition`), where an input's tolerance is loose beside the smallest input solid (ten times it past a
  thousandth of the cube root of the solid's box), so the result may be wrong anywhere within ten times that tolerance
  of the inputs' surfaces and the check can't see it; its values `tolerance` and `size`.
- **Results change: were wrong. A Boolean of loose inputs whose result only the loose tolerance could excuse fails with
  `kerf.invalid-result`** (decision 3148), where it passed unproved: a result past a rule of volume by more than the
  tolerance's reach, the volume of the zones the sub-shapes' own tolerances span (the check's margin grew with the
  tolerance, 62 to 60,394 for a shell 0.83 loose, and asked nothing more), or within that reach with a point proving it
  wrong at a sound input's depth; a block of 100 with one far vertex 0.05 loose passed a common grown 0.2 on every face
  and a fuse missing a cube of 14 at the opposite corner, and a box of 10 with its vertices 0.05 loose a common 5 larger
  than the box (its vertices' balls reach 0.004); an empty common with points of both inputs inside each other, and a
  common within the rules missing a point deep in both. A cylinder shelled with its top and side open, its seam 10.5
  loose, had an empty common with a box over half of it where 314.16 is right, a success. A fuzzy value still excuses
  what it was asked to.
- **Results change: were wrong. A Boolean whose result holds a solid turned inside out fails with `kerf.invalid-result`,
  however small** (decision 3148): a shell less a box whose top was 1e-5 below its rim made a solid of -0.0316, a
  success.
- **Results change: convention. An empty common of solids overlapping past ten times their tolerances fails**, as the
  matching cut that removed nothing did (decision 3148): two boxes of 10 overlapping by 1e-3 had an empty common
  passed.
- **Results change: were wrong. On a B-spline whose knots crowd closer than 1e-12 (knots k⁸ toward one end), `Length`,
  `PositionAt`, `TangentAt`, `PlacementAt` and `ParameterAt` are right** (decision 3149). The length straddled the
  crowded spans: 80.36 for 80.65 on a degree-9 wave, and its start point given at the fifth pole. Every point was on the
  curve, so nothing said so. Curves whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `Segment` and the Bézier conversion keep every span on knots closer than 1e-9**
  (decision 3150). They dropped the first span, 1.3 off the curve, and the loft's proved bend was bounded on that copy.
- **Results change: were wrong. On a B-spline with a span under 1e-4 of its range, a point at a length found by OCCT's
  search is checked by the length to it and, where that is off, found by walking the spans** (decision 3151). Knots k⁴
  on 97 spans put the point at 0.005 of the length 4.3e-3 from the right one. Curves without such a span are untouched.
- **Results change: were wrong. On a B-spline face whose knots crowd closer than 1e-12, `Area`, `Volume`, the center
  and the moments are right** (decision 3152). A face with u knots k⁸ over 100 spans measured 1.9% short, and a prism
  under it 1.3% short in volume. Faces whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `BSplineSurface.Segment` and the law's `Segment` keep every span on crowded knots**
  (decision 3153). They dropped a span and were up to 0.29 off the surface.
- **Results change: were wrong. The distance from a point to a B-spline curve is right where its knots crowd within
  1e-9 of the range's ends** (decision 3154). It was up to 0.042 too long on knots k⁸.
- **Results change: were wrong or refused. `Segment` on B-spline curves (3D and 2D), surfaces and laws takes a bound a
  hair outside the knot range as the end knot, and moves a bound onto a knot only where that moves the end by less than
  1e-7** (decision 3155, replacing the least-gap caps of 3150 and 3153). Bounds ±1e-12 or ±1e-10 outside the range
  threw "The geometry can't be constructed" once any two knots were closer than the tolerance (even 1e-13 apart in the
  middle), and a bound within half a crowded gap of a knot started the segment up to 0.33 off. Segments whose bounds have
  no knot within the tolerance but the one they stand on are the same to the bit.
- **Results change: were wrong. `Area`, `Volume` and the moments of a B-spline face whose knots crowd in V, or at both
  ends, are right** (decision 3156): -0.97% (area) and -0.33% (volume) on k⁸ V knots, and -1.0% with V knots crowded at
  both ends.
- `Segment` of a B-spline curve, surface or law merges a bound with a knot within OCCT's tolerance as OCCT does, except where the knots about the bound are crowded (decision 3157). This restores parity with OCCT on ordinary files.
- **Results change: were wrong. Derivatives of Bezier and B-spline curves and surfaces of span degree 15 and up, and
  of rational spans of degree 6 to 14 whose weights spread past 4, by the geometry and through an adaptor (its cache,
  the point included), are right** (decisions 3158 to 3162). OCCT's algorithm loses about 3^degree of the rounding,
  more with spread weights: a degree-20 face with weights 1 .. 10^4 .. 1 had S_uu 1e-4 and S_uv 1.2e-3 off and its
  cached point 2.3e-6 off, so lofts built G2 to it, projections, meshes and normals read a wrongly evaluated face.
  Non-rational spans of degree 14 and under, and weights within 4, are OCCT's to the bit, as before (OCCT's error
  stays there: up to about 1e-10 non-rational at degree 14, 4e-9 with weights within 4). The adaptors' cache holds such
  spans in Bernstein form, and the geometry evaluates Bezier spans in it directly (decision 3164): by the geometry, Bezier
  curves and faces of high degree take 0.1 to 0.3 of the old time and B-spline spans up to 1.33 times it; through an
  adaptor, curves take 1.0 to 1.5 times the old time and surfaces 1.0 to 1.7 times it. Accuracy (decision 3166),
  relative to the largest derivative of the same or lower order: the geometry and the adaptors' D0 to D2 within about
  1e-12 inside the domain; the adaptors' third derivative up to about 1e-11 (1e-10 on periodic curves with spread
  weights); extrapolated, the geometry about 3e-11 and the adaptors about 1e-11 (off a span held in Bernstein form,
  an adaptor evaluates the curve or surface itself, decision 3168). Rational spans of degree 6 to 14 with any weight
  at zero or below (a `Segment` reaching past a pole of the curve makes them) take the stable path too (decision
  3165).
- **Results change: were wrong. `Segment` of a Bezier curve or surface on the same spans is right** (decision 3163):
  OCCT's power basis put a degree-25 piece 0.41 off; blossoming keeps it to 1e-12.
- **Results change: were wrong. Through an adaptor or a grid evaluator, the second and third derivatives of high-degree
  and steeply weighted B-splines on spans much shorter than their neighbors are right** (decision 3169). The cache
  differenced the span's Bezier poles, which a short span holds close together: up to 1.6e-4 off (D3, degree 12, spans
  1000 times apart), where OCCT's own path was right. It now takes each order from the exact poles, within about 5e-12.
  The surface cache's points near a large parameter on a short span were up to 1.2e-10 off in D2 (the span's middle
  rounded); now within 1.4e-12. Off the domain, grid evaluators evaluate such spans by the geometry, as the adaptors do.
  Only spans with a knot interval more than 3 times their length take the exact poles (their cache builds cost up to about
  3 times more); a curve's third derivative always does. Elsewhere evaluation costs what it did.
- **Results change: were wrong. A trimmed face's optimal box is its own, or said not to be** (decision 3170). A side
  whose surface's extreme lies in the face's parameter range but outside the face (in a hole, or cut away by a trim) was
  the untrimmed surface's, reported as known: a 40 mm cube intersected with a sphere of radius 25 was ±25 where it is
  ±20, a spline revolved and cut by a slab 2 mm over, a lofted bulge 10. Such a side is now cut to the face's extreme
  where that is proved (a sphere's or a torus's critical points, a B-spline's, Bézier's or planar revolution's, classified
  in the trim); where it isn't, `CheckedBounds` is no longer `Known` (`measurement.box-fallback`). A face whose first
  four edges are its seam and poles but which has more (a sphere with a hole along y) is no longer taken as an untrimmed
  surface: `new Sphere(25) - Ry(new Cylinder(5, 60))` was ±25 in y where it is ±24.49. Faces on closed, non-periodic
  B-spline surfaces (common in STEP files) read their seam as boundary, so their boxes are never cut short. Every other
  box is the same to the bit.
- **Results change: were measured. A torus face that wraps round both its periods** (a torus with a hole through its tube) **has a known, tight box** (decision 3170, round 3): it was reported and measured from a mesh, about 140 times slower. A sphere octant's box, whose extremes lie at its corners, is known too.
- **Results change: were loose, called known. A part whose faces are revolutions with extremes on their edges** (STEP from other systems, OCCT's bug30790.step) **is now `Enclosure` or measured, and its `Bounds()` slower** (decision 3170): base boxed such faces up to 2.5·10⁻⁴ over and called them known; nothing cheap proves them tight, so `CheckedBounds` says so and `Bounds()` measures them, 3.2 times slower on that part (322 to 1,037 ms).
- **Breaking: a torus whose minor arc doesn't run forward by more than nothing and at most a turn is refused** with an
  `ArgumentOutOfRangeException` (decision 3171). A start of 360° with the end left at 360° made an empty solid, silently;
  0° to 720° twice the torus.
- A point by length on a stiff spline (one with a span whose speed has a kink or comes near zero: a curve that doubles back, a
  control point next to its end, an edge onto a face of extreme weight) is found
  span by span over the subintervals its length settled on, not by OCCT's search: milliseconds a call, not up to a
  second, and closer to the true point (decision 3172). Other curves' answers are unchanged, bit for bit.
- A frozen shape's pole bounds are kept with it, so a distance to a B-spline of many poles no longer cuts it into its
  patches at every call (decision 3173).
- A frozen curve keeps its stiffness verdict, so a point by length on an ordinary spline no longer integrates its spans
  at every call (decision 3174). A length however small, other than zero, is now walked to on a stiff curve.
- **Results change: were wrong. A fillet or chamfer on a straight convex edge between planes, wider than a wall beside it,
  is the edge's round (or chamfer) cut through the wall, with a warning, `fillet.through-wall`** (decisions 3175,
  3178, 3179). A box 104 x 64 x 42 shelled 2 thick, rounded 7 on an outer top edge, was a quarter cylinder running
  through the cavity: valid, 0.507 low, without a word (9 gave 83.8 low; a wall of 1 at 7, 244.4 low; chamfers 12.5 to
  1275 low). It is now 38458.896, the exact body broken through. The most that keeps a wall of t closed is (2 + √2) t.
- **Results change: were wrong. A fillet on a straight convex edge between planes whose round runs over a hole in a face
  beside the edge is the round, the hole cutting through it** (decision 3177). ChFi3d rested its ball on the hole's rim,
  a B-spline patch that kept the rim and a lip under it: a block's R4 over a hole of radius 3 was 2.237 high (1.6 % of
  the round), others 0.095 to 0.761 high. Every face of such a fillet is now its cylinder; one that isn't, where the round
  can't be cut and checked in its place, fails `fillet.off-round`.
- **Results change: were wrong. A fillet or chamfer whose face passes through another part of the result fails
  `fillet.self-intersecting`**, naming the face and an edge it crosses, where the edges' check (decision 2123) found no
  two edges crossing (decision 3175). It is asked where an edge the operation left alone, off the faces it changed (a
  cavity's edge, a hole's rim), is within reach of a face it made; otherwise it costs two walks over the result.
- **`fillet.off-round`** (an error) and **`fillet.through-wall`** (a warning) are new in `FilletDiagnostics` (decision 3180).
- **Results change: were refused. A fillet or chamfer on a straight convex edge between planes, or on a whole circle's rim,
  that runs past the end of one face beside the edge, where the next face turns away, is built: the edge's round (or
  chamfer) as if the face went on, cut where the part is, with a warning, `fillet.past-face-end`** (decisions 3183,
  3187, superseding 1898 there). A fin 2 thick rounded 4 on its top edge, a pocket's rim chamfered 6, a disc 2 high
  rounded 2.5 on its rim were refused with what fits; each is now exact, checked by a second Boolean, a test that what's
  taken lies inside the corner, the volume identity and validity. The warning carries the size that fits
  (`DiagnosticValue.Limit`). Past both faces beside the edge (a cube's edge above its side), or where the next face
  doesn't turn away, it's still refused with what fits.
- **Results change: were failures. A chamfer or fillet ChFi3d fails, or makes invalid, on edges the cut of 3178 takes is
  built as that cut** (decision 3188): a bar's chamfer whose contact touches or crosses a pin's hole is (bar chamfered)
  ∪ (pin), as the operations commute.
- **Results change: were wrong. A fillet or chamfer that ChFi3d builds by deleting a hole or bore beside the edge (one
  the round doesn't wholly take) is built as the round cut through, or fails `fillet.off-round`** (decision 3189); a
  disc's rim round whose reseamed surface leaves the round over a hole (+0.633, silent) is caught the same way.
- **Results change: were wrong. A boss beside the edge no longer turns a right fillet into a `fillet.off-round` failure**
  (decision 3186): where the cut finds material standing proud of the faces, ChFi3d's result stands.
- **`fillet.past-face-end`** (a warning) is new in `FilletDiagnostics` (decision 3187).
- **Results change: were wrong. A fillet on a straight edge whose contact crosses a hole breaking out through the end of a
  face beside it is the round, the hole cutting through it** (decision 3194): a 10 cube less a hole r3 breaking out
  through an end, rounded 2.5, was 0.1868 high, silent; it's 734.8319 now. **A contact tangent to a hole no longer warns
  `fillet.through-wall`** on a right result (decision 3194). **A chamfer by two lengths, or a length and an angle,
  past one face's end is built as one length's is, with `fillet.past-face-end`** (decision 3183).
- **The face check costs less where a made face is an exact cylinder:** a straight or circular edge is settled by a bound
  before the intersector (decision 3195), a straight edge exactly, and the check reuses the edges' check's boxes
  (decision 3198).
- **Results change: were wrong. A chamfer by two lengths measured from a curved face beside a plane is measured from the
  plane** (decision 3196): on a knife edge, 5 on its cylindrical wall and 62 on its flat gave 179.5, the piece taken,
  for 9411.9, silent.
- **Results change: were wrong. A fillet over a shallow notch beside the edge (a blind hole breaking out through the end
  face, its floor within the corner's depth) fails `fillet.off-round`** (decision 3197): a 10 cube's edge rounded 2.5 over
  such a notch was 0.1868 high, silent. A notch as deep as the corner's region is still the round less the hole, exact.
- **Results change: were wrong. A chamfer by a distance and an angle whose distance runs off its reference face onto a
  face tangent to it (a round beyond a flat) fails `fillet.too-large`, with how far from the edge the face meets it as
  `DiagnosticValue.Limit`** (decision 3200): its angle was measured from the round, a 45° chamfer of 1.5 on a fin
  25.7 mm³ off, without a word. Exact along a straight edge or a whole circle (a tube's inner rim beside its rounded outer
  rim, 1.5 at 45° set back 0.542; a slanted rounded far edge leaving between points); other edges are refused where a
  tangent edge comes within the length. A face with no tangent neighbour costs nothing more.
- **Results change: were wrong or silent. A fillet or chamfer past the end of a face whose far edge isn't straight along
  the edge (tapered in plan, an arc) is built as if the face went on, with `fillet.past-face-end`, or refused past both
  faces** (decision 3197): a contact is over a notch only where the face's outline comes back round beyond it. A fin
  whose far edge is a concave arc rounded 2 and 2.5 was 0.67 and 3.22 high, silent; a hole in a tapered fin's top under a
  chamfer of 2 past its far edge was deleted (base, 2.11 of symmetric difference, silent): now the chamfer less the hole.
- **A chamfer's distance is documented as a chord** (decision 3199): the straight-line distance from the edge, which
  past a flat onto a tangent round follows the round.
- **Results change: were wrong. A chamfer by a distance and an angle over a blind pocket or hole beside its edge keeps
  it** (decision 3189): ChFi3d filled it in, valid and silent (a block's 2 @ 45° over a blind slot 3920.0 for 3860.6);
  the angle is its two lengths on two planes for the lost-feature check and the cut, which builds the chamfer less the
  pocket. Where ChFi3d fails, such a chamfer is cut in its place, as one by two lengths is.
- **`fillet.past-face-end` gives `DiagnosticValue.Limit` only where it's what fits** (decision 3197): past a far edge
  that isn't straight along the edge, the least width found is in the message, not a limit.
- **Results change: were wrong. A fillet or chamfer whose contact leaves its face only between the points checked is
  seen** (decision 3197): where the contact line leaves its face is found exactly, and onto a tangent face the cut never
  stands in (a chamfer by an angle onto a rounded notch's rim was built as if the face went on, silent); past a V notch's
  tip it's warned `fillet.past-face-end`, past both faces refused.
- **Results change: were wrong. A face away from the edges that the fillet or chamfer deleted, where its cut isn't known
  (a curved, concave or unsquare-ended edge), fails `fillet.off-round` unless no part of it lies in the result** (decision 3189),
  not taken as kept; a shallow dimple wholly inside the round or chamfer is built as before.
- **Results change: were wrong. A contact that is off its face partly over a notch and partly past the face's end is warned
  `fillet.past-face-end`, or refused where it runs past both faces' ends** (decision 3197); it was built silent.
- A fillet or chamfer refused for running past both faces' ends now says so, not that it ran into a feature (decision 3189).
- **History fixed: a face a fillet or chamfer keeps whole, but whose vertex tolerance it raises, is now reported as
  modified into its copy, not deleted** (decision 3201). This happens on parts whose edges are looser than their
  vertices. It also ends a false refusal of a right fillet on a loft pinched near its top, which was read as having
  removed a feature beside the edge.
- `CorrectedFrenet` (and `CurveFrameMode.MinimalTwist`, which uses it) ends on a curve whose tangent turns sharply within
  one unit in the last place, where OCCT's sampling looped forever; it is also capped, failing loudly (decision 3203).
- `Frenet` (and `CorrectedFrenet`, `CurveFrameMode.MinimalTwist`) no longer overflows the stack on a curve that stands
  still over a span, such as a polyline with a repeated point: the frame there is the one where the curve last moved,
  and the recursion that looked for it is bounded (decision 3204).
- `Frenet`'s singular branch no longer overflows the stack where a singular point's neighborhood is narrower than an ulp
  (knots crowded at the end of the range): its side probe steps to the next parameter that differs and counts towards
  the same depth cap as 3204 (decision 3205).
- **Where an edge meets a face, certified** (decisions 3223 to 3228): `edge.FindMeetings(face, new MeetingOptions { Tolerance, StretchLength, WorkLimit, CountEdgeTolerances })`
  gives every place the edge comes within the tolerance T of the face as trimmed: each a `Crossing`, `Touch` or `Stretch`
  (`EdgeFaceMeeting`) with its start, end and point (`MeetingEnd`: the curve's parameter, the point and its distance
  from the face), its `FaceSide` and `MeetingFlags` (`NearTolerance`, `OnBoundary`, `AtEdgeEnd`, `MayBeTwoCrossings`).
  Nothing within T is missed and nothing beyond 1.1T is reported (an edge's or vertex's own larger tolerance counts as
  face by default, flagged `OnBoundary`; `CountEdgeTolerances = false` keeps strictly to T). `Tolerance` left unset is
  the caller's default (1e-7 here). Named apart from the Boolean `Intersect`. Found by subdivision on the tolerance band
  with rounding bounded, not by sampling or OCCT's curve–surface intersection. Lines, conics, Bézier and B-spline edges
  (a periodic one's range past its period included) against planes, cylinders, spheres, cones and ring tori, whatever
  their edges (an edge with only a curve on a plane by that curve), and far from the origin; other kinds fail
  `measurement.intersection-unsupported`. Failures are never partial answers: `measurement.intersection-unsettled` (the
  work limit, at most 2,000,000 steps by default, or the depth limit, each named), `measurement.intersection-undecided`
  (the face's point classifier couldn't decide); a touch that may be two crossings warns
  `measurement.intersection-may-be-two`. Where the tolerance is too fine for the coordinates' size or an edge's length
  in double precision and the depth limit is reached, the message names the cause, with values `tolerance` and
  `needed`. Every step is counted, the face's reading and its classifier calls included,
  so the work limit bounds the time on faces with many holes too, and a call of the classifier counts what it looked
  at, a few dozen edges and polygon points however many holes: a 4,000-span wobble over a plate of 40,000 holes answers in
  about a second. A call that reaches the limit fails, and raising `WorkLimit` may let it answer.
- **Freeform faces and offset curves in `FindMeetings`** (decisions 3230 and 3231): B-spline, Bézier, extrusion and
  revolution faces (seams and poles included) and offset faces over any of them, trimmed or not, and offset curves as
  edges, are now certified the same way (no longer `measurement.intersection-unsupported`). The surface is taken as exact
  rational Bézier patches with second-order bounds; an offset curve as approximations whose certified distance bound
  shrinks with each halving. A curve lying along a freeform surface (an iso curve, say) is a `Stretch` where longer than
  the stretch length, else a `Touch` with `MayBeTwoCrossings` and the warning, rather than running to the work limit. On a
  trimmed freeform face, a run near a place where the surface folds back, creases or comes to a point within about the
  tolerance fails `measurement.intersection-undecided` with its own message, as does any face where a side would be read
  from a part of the surface not shown to be one sheet (the tip of a fold, or a part lying over itself), and any freeform
  face, natural or trimmed, where the curve passes between two sheets of a surface lying over itself within about 2T (a
  ramp's turns). **A known limit:** a surface that winds round an axis within a few T of the curve (a feature about 1T to
  3.5T across) can give a wrong answer and is not refused: one crossing reported as a `Touch`, or two as one `Crossing`,
  with no flag (decision 3230; the fix is planned for 0.13.0). A `Crossing`
  away from the face's bounding edges is never `NearTolerance`. A freeform face's default work limit starts from 200,000 rather than 20,000
  (its steps counted at what they cost, about a quarter of a second), and a call at the default ends within a few
  seconds (a curve along a face of 120 × 120 or 200 × 200 patches is refused in 2 to 3 s, rather than answered after
  minutes); a limit of 2,000,000 set by the caller can take about 20 s, so a UI thread should keep the default.
  Elementary faces' answers are unchanged.
- `EdgeCurve.LargestCurvature(first, last)`: the largest curvature of an edge's curve between two parameters, the
  sweep's own measure (decision 3235): exact on lines, conics, B-splines and Béziers, a bound on parabolas and
  hyperbolas, sampled elsewhere.
- `EdgeCurve.FrameLaw(law)` and `CurveFrameLaw`: a frame law set up once on an edge's curve, to evaluate at many
  parameters in turn; its frames are those of `EdgeCurve.Frames`, to the bit (decision 3237).
- `CorrectedFrenet` (and `CurveFrameMode.MinimalTwist` where it keeps it) answers for a parameter before the start of
  its angle law, where OCCT's bisection, and Kerf's until now, looped forever (decision 3291).
- **Raising a B-spline's knots to a multiplicity keeps knots a few ulps apart apart** (decision 3305).
  `BSplineCurve3D` and `BSplineCurve2D`'s `IncreaseMultiplicity` matched two distinct knots a few ulps apart below 0.25 as
  one (OCCT's absolute `Epsilon(1.0)`), so the Bézier conversion of such a curve read past its poles and threw
  (`Geom_BSplineCurve::Pole`). Each knot is now raised at itself.
- **A B-spline surface (and a B-spline law) whose knots lie a few ulps apart converts to Bézier patches correctly**
  (decision 3305): raising their own knots' multiplicities no longer merges two such knots, as for curves.
- **Breaking: `Surfaces.Fill` says what its face misses** (decision 3311): a G1 or G2 edge the face meets more than
  `FillOptions.AngularTolerance` off now fails, `construction.fill-not-tangent` (values `angle`, `tolerance`, `edge`),
  carrying the face (`TryGetInvalid`), where it was a success, with any error the engine gave (an invalid face) beside
  it; a bounding edge the face strays from past `FillOptions.Tolerance3D` is the warning `construction.fill-inexact`
  (values `deviation`, `tolerance`, `edge`), where the edge's tolerance was raised without a word. A cylinder's cap
  asked tangent to its side was returned flat, 90° off. A caller that took such fills as done now gets a failure.
- **`Surfaces.Coons`**: the Coons patch of two, three or four sides, its edges on them exactly, over OCCT's
  `GeomFill_BSplineCurves` (Stretch style) (decision 3312).
- **Breaking (a silent result made loud):** `Surfaces.Fill` fails `construction.fill-undetermined`, carrying the face,
  where its boundary doesn't determine its plate: on or near a circle or other conic at the default degree 3 (on or
  near a line at degree 2), the plate's free polynomial is left to rounding, and the face fails where it leans on it by
  more than ten times `Tolerance3D` across itself. OCCT returned such faces as done; a saddle ring over a circle had its
  middle 12.7 below the ring, where symmetry puts it at 0. A flat circle, or a symmetric ring, which doesn't pull the
  plate that way, still fills. The failure's values are `realized` (how far the face lies along the free polynomial),
  `spread` (how far another surface as good lies from it, at least), `tolerance` and `allowed`. To fill such a boundary, set `FillOptions.Degree = 2`, or add a tangency along an edge or a point
  inside (decisions 3329, 3330).
- **Breaking (results change, now rotation-invariant):** the plate behind `Surfaces.Fill` and fillet corners where
  three or more edges meet takes its radial kernel over one length in u and v, where OCCT stretched each axis to the
  points' box, so a plate no longer depends on how its parameter plane is turned. Fillet corners move slightly; long
  or narrow fills change shape most (an ellipse's degree-2 saddle middle moved from 0 to -2.03, the rotation-invariant
  plate's). Results no longer match native OCCT's to the bit (decision 3333).
- **Breaking (a silent result made loud):** a fill whose plate is singular to working precision, and whose
  regularised solution misses its constraints past `Tolerance3D`, fails `construction.fill-ill-conditioned` (values
  `residual`, `tolerance`); OCCT returned it. A fillet corner whose plate misses past the tolerance it widens to fails
  as a corner the fillet couldn't build (decision 3334).
- **Breaking (a silent result made loud):** a plate of degree 3 or more refuses a joint of two C0 boundary edges
  that goes on straight in the plate's parameters (on the initial surface, given or computed) within tolerance while
  the edges bend apart there: a smooth plate has no finite-energy answer. `Surfaces.Fill` fails
  `construction.fill-slope-kink` (values `bend`, `turn`, `spacing`, `tolerance`); the engine's `MakeFilling`, DrawLite
  and ChFi3d corners with sharp G0 sides report not done. Fill it at degree 2, give the edges a tangency, or smooth the
  joint. The check is narrow: a joint that turns a little more passes, however steep the surface it forces
  (decision 3335).
- `Surfaces.Fill` warns `construction.fill-unmeasured`, and fills, where its plate can't be measured for how well the
  boundary determines it; a diagnostic's `spread` is left out when unbounded (decision 3330).
- **Breaking: a silent result made right. `IsOnFace` and `ClassifyPoint` on a face no shell holds (a face alone, or a
  compound's loose faces) now read the point's distance from the face against the tolerance asked** (decision 3336).
  OCCT's solid classifier, which they used, walks only the faces of shells, so for a loose face it called a point on the
  face only within an edge's or vertex's own tolerance or within 1e-12 of the surface, whatever tolerance was asked: a
  point 1e-9 off a cylindrical face was off it at a tolerance of 1e-3, and at sizes of 1e4 and more a face's own points
  (`PositionAt`, its centre) could be off it from rounding alone. Now a point within the tolerance of the face, its
  boundary included, is on it (`ClassifyPoint` gives `On`), and any other point is `Out` (a face bounds nothing). A
  point within an edge's or vertex's own tolerance of that edge or vertex is still on, even where that is wider than the
  tolerance asked (a face made by `ToSplines` at 1e-3 has edges of tolerance 3.5e-4). A compound of solids and loose
  faces is classified as before, with a point on a loose face `On`; solids and shells are classified as before, and so
  is a face wrapped in a shell of its own: `IsOnFace` on a one-face shell keeps the old test, so it and the same face
  alone can differ by up to the tolerance. Where the test can't settle a point the result is the usual
  `measurement.classification-unknown` (a failed result, `ClassifyPoint`'s `Unknown`), never a guess: the distance from
  the point to the face isn't asked, as it misses a point of the face next to its boundary (decision 3339). An infinite
  tolerance holds every point at a finite distance, a negative one is taken as none, and NaN throws
  `ArgumentException`. A tolerance finer than four units in the last place of the point's coordinates (1e-7 at 3e9)
  leaves a point by the face undecided rather than off, as rounding there can't tell its distance from the tolerance.
  An INTERNAL edge has the face on both sides and an EXTERNAL one bounds nothing. On a face whose boundary isn't an iso line of its surface (a cylinder or loft cut slanted, a
  hole), or by a seam, a point near the boundary is placed by the side of the nearest edge, where OCCT's 2D classifier
  is wrong across its polygons' sag and unsure across a band as wide as 1e-2 on a large cylinder (decision 3338).
  Costs per point on a face already met, interior points: a plane, cylinder or torus about 1 to 3 µs (3 to 6 times
  faster than before), a holed plane or holed cylinder about the same or faster, a B-spline loft about 20 µs (8 times
  faster: a sampled surface's extrema now refine only the minimum from the nearest point of a tree of its grid). Points
  by the edges of trimmed faces: their totals fall (to a tenth or less on most, the base's worst calls of 0.1 to 0.4 s
  gone), but the median rises where the base was quickest and wrong: a cylinder cut slanted from about 1.6 to 2.7 µs to
  4 to 10 µs, a cone by its apex from about 1 µs to 6 µs, a loft cut slanted at 1 from about 30 to 150 µs with
  tolerance 1e-7 (it is searched, where the base asked the distance). Solids and shells are unchanged.
- An inward offset or shell of a solid with flat faces now says `offset.faces-meet` where two of its faces facing each
  other meet, far from the origin as near it (decision 3337). Its check carried a face's centre across to the face
  facing it and asked whether it landed on that face alone, which, by the fault above, was off it wherever rounding put
  the point more than 1e-12 off: a 10 × 10 × 1 plate turned and placed at (2e5, 1e5, 5e4), offset by -0.6, failed
  `modeling.offset-failed` ("Another kind of join may work"), and now fails `offset.faces-meet` saying they meet at 0.5.
- **`IsOnFace` and `ClassifyPoint` on a face of many holes are much quicker (thousands of times at 40,000 holes), with
  the same answers** (decision 3340). A point inside a plate of 40,000 holes took 23 ms (0.4 s asked with two
  tolerances in turn), as every step of the loose-face classifier visited every edge, vertex and hole, and its 2D
  classifier was made again whenever the tolerance changed; it now takes 3 to 10 µs, the edges, vertices and holes near
  the point found in trees of their boxes and one 2D classifier serving every tolerance. The first call on such a face,
  which makes what the face needs, falls from 3.9 s to about 0.9 s at 40,000 holes, and is unchanged on smaller faces.
  Every answer is the one a visit of every edge gives: 5,963,055 points of the classifier's sweeps, with the trees used
  on every face, gave the old answers. The Boolean component's face classifier is the same 2D classifier and finds a
  face's holes the same way.
- **`FindMeetings` answers on faces of many holes where it was unsettled** (decision 3341). Each call of the point
  classifier counted a third of the face's edges, so a call failed, `measurement.intersection-unsettled`, once its
  runs inside the face × the face's edges passed about 6 million; it now counts what the classifier looked at, and
  wobbles of 2,000 to 4,000 spans over plates of 4,900 to 40,000 holes answer with the default `WorkLimit` in 0.3 to
  1.3 s (each unsettled in 2 to 7 s before), as do lines along a row of holes or across a plate of 20,000 or 40,000.
  A face bounded by one wire of many edges still counts each of its polygon's points a call, and fails as early as
  before.
- Results change: silent wrong results now fail. A common, cut or fuse of closed solids whose result lost an edge where a
  face of an object crosses a face of a tool at an angle, inside both, now fails with the new error
  `boolean.section-edge-lost` (`BooleanDiagnostics.SectionEdgeLost`), naming the two faces and where they cross, where it
  was a success with a piece missing. The case found: a thin bowl's rim cut by a box whose top lies in the rim's plane,
  tilted 0.001 degree across the rim's seam, lost the sliver above the rim, a quarter to a half of the cut, saying only
  `boolean.empty-result` or `boolean.made-again-closed` (BOOLFLOOR review, S1). A checked Boolean is first made again the
  usual ways, and one of those that keeps its edges is the result: the swept tubes' fuse that failed `kerf.invalid-result`
  is now made right. Breaking: `CheckResult = false` no longer means a Boolean never fails for a wrong result. The check
  runs there too, as such a result is wrong, not merely unproven, and the Boolean fails with `boolean.section-edge-lost`,
  carrying the result as made for `TryGetInvalid`. It costs about 0.6% of the builder's time on an ordinary
  Boolean and 1% to 2% on large ones, such as a plate with 900 holes (decision 3342).
- Results change: OCCT #344's fuse and common, made right before by swapping their inputs (their volumes right to 1e-6),
  now fail `boolean.section-edge-lost` both ways round: each lacks a side of a sliver up to 5e-4 thick where two nearly
  tangent faces of the plates cross (decision 3342).
- Not seen by that check: material thinner than about ten tolerances where the faces cross, as a crossing with another
  face of the same solid that near isn't looked at. A plate 2e-7 to 5e-7 thick under a tilted box, or a tube with a wall
  of 5e-7, whose common is wrongly empty, is still a silent success when unchecked; checked Booleans and Kerf.Modeling's
  still fail it with `kerf.invalid-result` (decision 3342).
- Results change: splits near a seam are made right. `BooleanOperations.Split` first moves each periodic face's seam
  that runs within a hundred tolerances of the other side (and doesn't cross it) away from it: the face on the same
  surface, its seam elsewhere, the new seam the old one's image in the history. A cylinder, cone, sphere, torus or surface of
  revolution is turned about its axis; a periodic B-spline's origin is moved; a torus's outer equator (its v seam)
  and a revolved periodic profile's start are moved along v; a sphere whose poles lie on the other side is turned,
  poles and seam both away (decision 2820's turning). The splits that decisions 3344 to 3348 made fail (a plane
  through a torus's, cone's, sphere's or revolved spline's axis 1e-9 to 1e-3 rad from its seam), and the sphere
  split through its poles by a planar B-spline square, which was still silently wrong, now give the analytic halves, as do
  most splits by a large cylinder's side through a torus's or sphere's axis near its seam (decision 3349 made them fail).
  A split where no seam comes near the tools is made as before. The pieces of a face given a new seam are its
  images in the history, through the new face; edges the new seam crosses come back split there, and a closed edge
  it crosses (a circle) comes back one edge starting there (decisions 3346 and 3350 to 3353).
  Single-face periodic bodies only: where two periodic faces sharing an edge both have their seam near the tools (a
  cylinder with a filleted or chamfered rim, a stepped shaft revolved from a profile), nothing is moved for any body of
  the operation (one filleted pin among its inputs stops the turning of a plain cylinder beside it), and the split
  is made as before: at scale 1e-3, 1e-4 rad from the seams, a piece keeps an edge grown to 6e-7 over the sliver
  between the plane and the old seam, and measured closed (decision 3407) its volume is right; read from its faces alone
  it seemed a part in 1e5 off (decision 3350's known limit).
- Results change: `BooleanOperations.Cut`, `Intersect` and `Fuse` move a seam that runs within a hundred tolerances along a
  plane face of the other inputs away from it first, as the split does. A torus, half torus, cone or revolved spline at
  scale 1e-3 cut, commoned or fused with a box whose face passes through its axis 1e-4 rad from its seam lost the sliver
  between them, silently (φ/2π of the solid, within the check's band); at scale 1e4 and 1e-8 rad they failed. Both are
  now right. Near curved faces nothing changes: the turning made again (decision 2820) still judges (decision 3351). Each moved vertex and seam is the image of its own old one in the history: a seam end's on that end's
  circle, a new seam piece of the old pieces beside it; a vertex where the new seam splits an open edge is new
  (decision 3354). A fault of Kerf's own met while seams or spheres are turned fails the operation with
  `kerf.engine-fault`, `BooleanOperations.RetryWithSpheresTurned` included (it gave null, "no retry", so a caller kept
  its first result); an engine failure there still leaves the operation as given. Kerf's own Boolean after a feature's
  draft prism failed, and the split of a cone's faces at its apex in a thickening, give such a fault rather than trying
  another way. The fault carries the value `turning` = 1 (`Diagnostic.TryGetValue("turning", ...)`); only it changes
  those routes: a `kerf.engine-fault` met in the Boolean or split itself, which carries none, is handled as before.
- Results change: silent wrong results now fail. `BooleanOperations.Split` proves its pieces are the solids it was
  given, divided: each solid's pieces, as they lie in the result, must sum to its volume (to 2e-6 of it) with none
  inside out, and they must close where the split changed them (a piece missing a face fails); every solid of the
  result must be a piece of one given, held once; no piece may lie on both sides of a plane face of the tools that
  covers it (an unbounded plane, or a face of a plane or of a flat B-spline surface, of any outline, that holds the
  piece's shadow with no edge in it); and no other face of the tools may pass through a piece uncut (inside it as an
  internal face that reaches past it all round, or with points either side of it inside the piece). A split that breaks one fails with
  `kerf.invalid-result`, carrying the pieces for `TryGetInvalid`. The case found: a plane through a torus's axis
  within a few tolerances of its seam gave one valid solid of half the torus, or a half torus back whole with the
  plane's half discs inside it, each a success. The same happened to cones, spheres and revolved splines a few
  tolerances from their seams, and to a large cylinder's side through a torus's or a sphere's axis near its seam,
  which left the solid whole. These fail now where the seams moved first (below) don't make them right (decisions 3344, 3346, 3347, 3348 and 3349).
  Not judged: the plane rule samples the piece's boundary, and a curved splitting face, or a plane face that doesn't
  cover the piece, is tried at nine points of it; elsewhere such a face is judged by the volumes only.
- New: `BooleanOperations.CheckSplit(arguments, tools, split)`, that check, for a caller that splits with
  `CheckResult = false` (decision 3344).
- A Boolean of solids with an open argument, such as a half-space (`Primitives.HalfSpace`), no longer warns
  `boolean.solid-builder-unused-faces` for that open solid's faces: OCCT's warning is what sends the Boolean to build its
  result from the split faces, and that result doesn't use the open solid's splits it was about. The same warning about
  a closed solid, or where the result is built the usual way, is given as before (decision 3355).
- **A section that misses a tangential contact on a B-spline face is refused** (decisions 3359 to 3362):
  `BooleanOperations.Section` of faces one of which isn't elementary (B-spline, Bezier, offset, extruded or revolved)
  now fails as `boolean.section-contact-missed` (new, `BooleanDiagnostics.SectionContactMissed`), carrying the section
  for `TryGetInvalid`, where the faces are proved to touch, inside both and clear of their edges, at a point no edge or
  vertex of the section comes near. Before, such a section was a success: a tangent line as its two ends, a touch point
  as nothing (16 cases of jyviko's SSI corpus). The message names the point; the value `contacts` counts the pairs of faces that touch so. A section
  of elementary faces only costs nothing more. Booleans are unchanged: on the same contacts they keep the right volume and
  solid count but lack the shared contact edge or vertex (0.13.0, with tracing the contacts).
- **A Boolean's clean no longer depends on the platform's last bit where it glues spline edges** (the clean only: the Boolean engine itself can still differ by platform, see below) (decisions 3363 and
  3364; Swarf's request 77). UnifySameDomain, joining a chain of B-spline edges into one, gave the joined edge only a
  curve in space, and the face fix projected it onto its faces, on a hole's sliver of wall 5e-5 off at a tolerance of
  1e-7; whether the cleaned result was valid then hung on the last bit of a cosine, so a cut cleaned on Windows x64 and
  warned `modeling.not-cleaned` on macOS arm64. The joined edge now takes its curves on its faces from its chain's, where
  they come within the chain's tolerance; and decision 2654's raising of a glued edge's tolerance to its distance from
  its faces now finds the edge after the face fix has copied it (it missed it in safe input mode, as Kerf.Modeling's
  clean runs).
- `boolean.made-again-closed` has a new value, `gaps-left-within-tolerance`: equal to `gaps-left` where the way kept leaves
  gaps each within a tenth of its vertex's tolerance and is valid to the exact check (decision 3365; Swarf's request 75,
  the leaning bowl's shell cut by a box). `exact` keeps its meaning (no gap at all).
- **Some edges' tolerances grow slightly after a Boolean** (decision 3366): an edge given a coincident edge's curve on a
  face, as where a fuse joins a part's pieces, now has a tolerance covering that curve as the exact check measures it,
  where OCCT set it from sample points and could leave it under the distance (a spline prism's pieces fused again: 7.665e-7
  at 8.158e-7, invalid to the exact check). Glued spline edges kept with their chain's curves (3364) likewise.
- Not fixed, for 0.13.0: under a ±1-ulp stand-in for the platform's libm, the Boolean engine still turns some results the
  other way (decision 3022's made-again path): a hole's sliver into a bore at 30°, 90° or 180° says `boolean.made-again-closed`
  (8 gaps, none fewer by any way, so the first result stands) under seeds 1, 2, 3, 5, 6 and 8 of 0 to 8 and nothing
  under seed 0, with the same, right volume, valid to the exact check; and six radius-50000 cases of the suites built
  on OCCT's tolerance edges flip. The clean of 3364 no longer flips.
- **`Diagnostic.Whose` says `Whose.Caller` of an argument exception Kerf threw** (decision 3368; Swarf's requests 70
  and 80): a precondition the caller broke (`new Color(2, 0, 0)`, `new Direction3D(0, 0, 0)`, a size out of range),
  told apart from the same .NET types thrown by anyone else, which stay `Whose.NotKerfs`. Trim-safe: no reflection,
  the same answer ahead of time. The value is added last, so `NotKerfs`, `Refusal` and `Bug` keep theirs.
- **An index past the end of one of the kernel's own collections is `Whose.Bug`** (decision 3369; request 80): the same
  `ArgumentOutOfRangeException`, type and words, now marked as Kerf's fault, so it isn't read as the caller's.
- **The kernel's expected failures are `Whose.Refusal`** should one ever leave a public member (decision 3367; request
  71): `measurement.accuracy-unconfirmed`, `geometry.conversion-inexact`, `measurement.classification-unknown`,
  `measurement.length-past-end`. None is known to escape.
- **Reading a failed `Result<T>.Value` throws an exception carrying the result's diagnostics** (decision 3370; request
  79): still an `InvalidOperationException` with the same message, now a `ResultFailureException` (`Error`,
  `Diagnostics`), which `Whose` reads as its error says: `Refusal`, or `Bug` for `kerf.engine-fault`. A test of the exact
  type (`Assert.Throws<InvalidOperationException>`) needs `ThrowsAny`. A default result's is as before, `NotKerfs`.
- **`Severity.Info`, below a warning** (decision 3371; request 76, the owner's decision): worth knowing, needing no
  attention; `Diagnostic.Info(code, message)`; printed `info code: …`. `enum Severity { Info, Warning, Error }`, so
  `Warning` and `Error` are now 1 and 2, and `severity >= Severity.Warning` asks for attention.
  `boolean.made-again-closed` with `exact` 1 (the result as sure as a Boolean never made again) is now an info, and so
  is one whose gaps left are all within tolerance (`gaps-left` more than 0 and `gaps-left-within-tolerance` equal to it:
  each within a tenth of its vertex's tolerance and the result valid to the exact check; decision 3373, the owner's
  ruling on Swarf's request 75, the leaning bowl). Otherwise it is still a warning. The exact check reads the kernel's
  result before Kerf.Modeling's clean, so it errs toward a warning.
- **A check of data only Kerf makes is `Whose.Bug`** (decision 3369, corrected by review 1): 32 more sites (a fit's
  deviation and sources, a Bernstein patch's coefficients, a box Kerf measured, a box index's corners, the diagnostics
  Kerf translates, the mesher's extraction) throw the same exception, marked as Kerf's fault, not the caller's.
- **A layer's broken internal invariant is `Whose.Bug`** (decision 3375), where it was `NotKerfs`.
- **`Whose.Caller` is documented as it is**: an argument Kerf refused, the caller's input, usually checkable without the
  geometry, sometimes decided by it (decision 3374 lists those).
- **Reading a failed result's value says its error once**: its message no longer ends the error's sentence with two
  periods ("…a failure.. Check IsSuccess").
- Results change: were wrong. A face turned or extruded from a trimmed B-spline or Bézier whose face reaches past the
  curve's trim is written to STEP whole (decision 3379; Swarf's request 67). The writer cut the curve to its trim, so the
  surface read back stopped short of the face: Swarf's turned bowl came back with edges 3.57 mm off its surface
  (tolerances of 6.78), valid, its loose box 2.98 mm short at each end and, trimmed narrower, its volume 2.1% large, all
  unsaid. A trimmed Bézier basis was also put on [0, 1] again, moving every pcurve written on it. Other files are written
  as before.
- New warning `exchange.tolerance-grown` (`ExchangeDiagnostics.ToleranceGrown`, decision 3380): a STEP read whose edges
  or vertices came out with tolerances above the read's largest (1 mm), as where the file's edges lie that far off its
  surfaces, names the parts and the largest tolerance, with `count`, `largest` and `limit`.
- **Breaking: `CurveFrameMode.CorrectedFrenet` is now `CurveFrameMode.MinimalTwist`, rotation-minimizing off a plane too**
  (decision 3381). The corrected Frenet law twisted where a path isn't planar: 14.46° too far over two turns of a helix,
  1.52° along a 3D spline, 3.94° round a closed 3D loop. Planar curves give exactly what they gave. `SweepFrame.MinimalTwist`
  sweeps in it; round a closed path its closing turn is spread evenly, so the sweep closes on itself (decision 3382).
- `Sweeps.Measure`: what a sweep will meet, measured on its own laws without building it (decision 3384): its tightest
  bend against the sections' reach towards the centre of curvature, proved below 1 or found at or past it
  (`SweepBend.Proven` false for a bound that could be neither), the joins and the sections' reach into each, the edges'
  lengths and the frames' twist. `Sweeps.PathFrames`: the frames a sweep places its sections in.
- `SweepOptions.CornerAngle`: the smallest turn treated as a corner (OCCT's `angmin`; the surfaces' angular fitting
  tolerance is left as it was); null keeps OCCT's 0.57°, under which a turn is smoothed by tilting the section
  (decision 3385).
- The cause of OCCT #1630 is found: on some planar curves the corrected Frenet law turns its binormal over near the
  ends, and the sweep fails. The minimal-twist frame checks for it (at 256 points: a check, not a proof) and carries
  the frame itself there (decision 3381).
- A sweep that crosses itself where its path comes back within twice its sections' reach is refused,
  `construction.sweep-folds`: the clearance is proved on the spine, and where it can't be, the swept faces are intersected
  (decision 3386). Springs whose coils clear each other cost 40 to 140 ms more; where coils cross, about 1 s.
- A failed sweep round a closed path, in a frame other than the minimal-twist one, says the angle its frame comes back
  turned by (value `closing-turn`), where OCCT blamed sharp corners (decision 3382).
- A sweep whose stored edge, face or vertex tolerances grew past ten times the tolerance asked (the corners' fillings
  stored 0.3 to 0.85 where 1e-4 was asked) reports it as an inexact fit (decision 3388).
- **Breaking: `SweepOptions`' defaults are now the minimal-twist frame and right corners** (decisions 3381, 3385),
  where they were OCCT's corrected Frenet frame and transformed corners. Transformed corners turn the section round a
  corner, so the volume near it is wrong, silently: a disc round a corner of 30° came out 6.7% short there, 90° 50%,
  150° 93%; right corners hold the section's area times the path's length exactly between straight edges. The corrected
  Frenet frame turns the section where a path's curvature changes direction off a plane. **Migration:** to keep the old
  results, write `Frame = SweepFrame.CorrectedFrenet` and `Transition = TransitionMode.Transformed`; the fallback to the
  Frenet and discrete frames (`TryOtherFrames`) still applies only to the corrected Frenet frame. A right corner too tight
  for a thin profile fails where transformed built it (OCCT #639's T profiles), saying so.
- A sweep made with `TransitionMode.Transformed` whose path has a corner warns, `construction.sweep-transformed-corner`,
  with how many (`corners`) and the sharpest turn (`degrees`), naming where it is and the volume risk.
- The Bernstein curvature roots that the measure and the fillets' bend limits share no longer allocate as they halve,
  and the binomial table is read without a lock. Ordinary sweeps, checks and all, take 0.55× to 1.4× the base's time
  (best of 11, two runs each), and 1.04× to 1.8× its allocation; a straight sweep of a rectangle, 1 ms in the base,
  takes about 1 ms more (1.6× to 2.3×), the measure's and checks' fixed cost.
- **Fixed: a thin swept tube fitted closely came back inside out and was refused** (decision 3389): a disc of radius 0.01
  along a steep helix, fitted to 1e-5, measured −0.0403624 and failed `construction.sweep-folds`. The solid is now
  oriented by its first cap, which must face back along the path, and OCCT's ray from infinity only where the cap can't say.
- A minimal-twist sweep round a closed path with corners whose frame comes back turned, which OCCT can't build, fails as
  `construction.sweep-closed-corners-turned`, with the turn (`closing-turn`) and the corners (`corners`), advising to
  fillet the corners (decision 3390). It failed before as crossing itself or invalid: review 1's closed 3D pentagon
  under every rule.
- **Fixed: a failed sweep round a closed path in a frame other than the minimal-twist one threw** where it should have
  said its closing turn, its value named `closingTurn`, which a value's name can't be (decision 3382).
- **Fixed: false refusals of sweeps as crossing or folding:** a rib reaching nearly to its arc's centre (its exact
  planar and cylindrical faces met at their shared edge; decision 3391), and a square offset from a twisting loop (its
  faces' sample cells crossed where the surfaces don't; decision 3392). Real crossings between planar and cylindrical
  faces are still found.
- `SweepMeasure.LargestTilt` and `TiltPoint`: the section's largest tilt from square, and where; `UpClearance`: under
  a constant binormal, a proved least angle of the path from it. A tilted section's bend is proved with its tilt.
  `LargestTwist` is unwrapped, so a twist past half a turn (448° on a steep helix under an up direction) is all reported
  (decision 3393).
- **Fixed: the minimal-twist frame's normal on a straight piece could turn 90° with the size of the path**, the
  tangent's rounding picking a different axis: an L section along filleted straight runs measured a tightest ratio of
  0.2319 at size 1 and 0.2748 at 1000; now 0.274768 at every size (decision 3394). OCCT's Frenet law itself, and an
  explicit Frenet frame, are unchanged.
- **Fixed: a constant-binormal sweep refused right sweeps along ordinary 3D splines** (decision 3395): the bounds
  between the points checked are refined where they are loose, and widened by the frame's own turn rate; a failed bound
  says the direction couldn't be shown clear, not that it came within 0°. `UpClearance` is 0 where nothing was shown.
- A sweep along straight edges skips the frame sampling, a single straight edge the crossing proof, and the
  minimal-twist frame is carried only past the curve's start (decision 3396).
- **Fixed: a thin swept tube round a closed path could come back inside out and be refused**; with no cap, the sign of
  its volume orients it (decision 3398).
- The transformed-corner warning's threshold is documented: the corner angle, or OCCT's 0.57° where none is given.
- `SimplifyOptions.KeptShapes`: vertices and edges `Simplify` must keep, as OCCT's `UnifySameDomain.KeepShape`; empty
  by default, which changes nothing (decision 3406).
- **Results change: were wrong. The volume, area, centre and moments of a shape whose edges' tolerances grew are right,
  and the same whatever point they're taken about** (decisions 3407 and 3408). A face is integrated within its curves
  on its surface; where a Boolean or split grew an edge's tolerance, the two faces' boundaries along it part by up to that
  tolerance, the faces don't close, and the figure moved with the point it was taken about. A plate of 20 by 20 holes at a
  scale of 1e-3, split, cut or intersected by a tilted plane (edges 1.85e-5), gave pieces 5e-4 to 9e-4 low, its area
  2.6e-5 high and its centre 7.6e-5 of its size out, all successes. Each edge use above 1e-7 is now closed by the strip
  from the face's boundary to the edge's curve, integrated to the tolerance asked. Shapes whose edges are within 1e-7
  measure as before, to the bit; the Boolean check's figures and cost are unchanged.
- **Results change: were wrong. `IntegrateVolume` (and `Measure`/`MassProperties` of volume) of a shape holding a solid
  or a closed shell beside faces that don't close fails `measurement.accuracy-unconfirmed`** (decision 3409). NIST's
  CTC-05 imports as its solid and a loose face; the face's cone about the origin was counted, 1.06% of the part
  (12,828,983.9 for 12,694,908.9). A shape of open faces or shells alone keeps OCCT's convention, as before.
- **Results change: were wrong.** In a shape under 1 across, a face's curves on its surface that end apart at a vertex by
  more than 1e-7 of the shape's size are joined, at any vertex, as decision 2257 joins them past 1e-7 at a vertex whose
  tolerance grew (decision 3407): at a scale of 1e-3 a common of two cylinders, its curves ending 4.8e-8 apart, measured
  2.9e-6 off. Shapes from 1 across measure as before, to the bit.

## 0.11.0

0.11.0 is the API release, the one rename before 1.0. The public names follow one set of rules, every public angle is
an `Angle`, and no public member throws an expected failure: it returns a `Result`. The full list of names, old to new,
is `docs/name-map/renames/0.11.0.tsv`; nothing that is persisted changes. Beside the names, more results that came back
as a success while wrong are now right or fail, and many checks are quicker with the same results. To upgrade, rebuild
against the new names (an old call fails to compile rather than run with a wrong number; `kernel/tools/kerf-rename`
rewrites much of it), read the results that were throws, and read the new codes and warnings. Each entry under "In
detail" names its decision.

### New

- **Angles:** `Kerf.Geometry.Angle`, made by `Angle.FromDegrees` and `FromRadians` and read by `.Degrees` and
  `.Radians`, with no conversion to or from a number; it reads back exactly in the unit it was made in, and prints its
  own unit. Every public angle in the kernel is one.
- **Placements a script writes:** `Placement.Identity`, `Translation`, `Rotation` (Euler angles, or about an axis),
  `At`, `FromFrame` and `FromTransform`, with `Origin`, `Frame`, `WithOrigin`, `ToEulerAngles`, `WithEulerAngles` and
  `Mirrored`; the frame presets `Frame3D.XY`, `YZ`, `ZX`, `XZ`, `YX`, `ZY`, `Back`, `Left`, `Bottom` and `Isometric`;
  `Axis3D`, `Frame3D` and `Placement` are `IGeometry`. With `using static Kerf.Topology.Placement;` a script writes
  `Translation(0, 0, 7) * part`.
- **The rotation from one direction to another:** `Transform3D.Rotation(from, to)` and `Placement.Rotation(from, to)`,
  to about an ulp at every angle (worst measured 9.0e-16, where OCCT's quaternion loses up to 2e-8 near opposite).
- **Whose an exception is:** `Diagnostic.Whose(exception)` gives `Whose.Refusal`, `Whose.Bug` or `Whose.NotKerfs`;
  `Diagnostic.Count` says how many times a warning was met.
- **Typed shapes keep their type when moved:** `Moved`, `Located`, `Oriented` and `WithComplementedOrientation()`
  return a `Face` from a `Face`, and so on; `kerf-rename strip-casts` removes the casts written for them.
- **Construction:** `ShapeFactory.FromWires(…, fix: true)` and `FromWire(…, fix: true)` for faces with holes;
  `ShapeFactory.Arc` with `counterclockwise` and for ellipses, hyperbolas and parabolas; `Ellipse3D.FromRadii`;
  `EdgeChamfer.Symmetric`, `Distances` and `DistanceAngle`; `Face.Chamfer2D` by a corner's vertex and its first edge.
- **More:** `face.ParameterClassifier(tolerance)` for many points of one face; `BooleanChecks.Use()`, a scope in which
  Booleans' checks hand each other their faces' work; `StepWriteOptions.Timestamp`, `OrientedBox.Size`,
  `LengthUnits.Symbol`.
- **New warnings:** `boolean.made-again-closed` (a Boolean made again to close its faces' gaps, with `exact` 1 where
  the result is as sure as one never made again), `geometry.walk-at-bound`, `construction.loft-knots-merged`,
  `mesh.volume-short` and `measurement.accuracy-unchecked`.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- **Booleans and features:** an `ExtrudeUntil` boss tapered 4 degrees from under a halved torus came back as the torus
  and the whole prism (889.82 to 890.13 where 889.77 is right); `ExtrudeUntil` through all, to the end or up to a face
  from a profile off the shape's box cut short or nothing, a taper left a skin across the hole's bottom, and pockets
  whose cut took nothing away were valid. They are right, or fail `kerf.invalid-result`; of 630 draft prisms swept near
  the torus, 47 were wrong (20 silently) or refused, and all are right.
- **Fillets, chamfers and drafts wrong by volume** fail `kerf.invalid-result`: a hollow sphere's window rim rounded at
  1.6 came back valid with a fifth of the body's volume; a draft, an `ExtrudeUntil` or a face split is checked the same
  way. A fillet on an edge ending on a sphere's or cylinder's seam is right, or, for a chamfer, refused. The
  tight-corner check of a chamfer by an angle took the faces as square; `Face.Chamfer2D` chamfered whichever end OCCT
  found first where two edges meet at both ends, not the vertex given.
- **Histories:** a sweep through two or more sections gave a reversed edge's vertices each other's edge; a ruled loft
  of three circles named a section's circle as a lateral edge.
- **Offset surfaces:** an offset of an extruded offset hyperbola was evaluated 0.4 off its surface, on the other side of
  its basis, where the basis's normal is singular.
- **Measures:** from a tolerance of 1e-3 up, planes, cylinders, cones, spheres and tori went unconfirmed (a torus's
  volume at 0.1 12.7% out, an extruded ellipse's area 20.6% out); they are confirmed now. A measure at tolerance 0 warns
  `measurement.accuracy-unchecked` where its fixed points can't be trusted.
- **Boxes:** `Bounds` gave the whole space (±1e100) where the box wasn't known; it fails `measurement.box-unknown`.
- **Meshes:** a closed solid's mesh short of its volume by more than 5% warns `mesh.volume-short` (a ruled loft of
  ellipses meshed at 0.15, 7.86% short). Smooth ellipse lofts on a ring are right; their mesh says it misses.
- **Files:** a STEP face whose bound refers to an entity not in the file was read as its whole surface (a plane face of
  area 2E+100), its hole, or too large; it is left out and named in `exchange.entity-skipped`. Curves, points and
  surfaces placed straight in a product's shape are named as not read. A BRep reference without its location was read
  at the identity.
- **Placements:** the identity, a zero translation and a zero rotation weren't all equal, and equal ones hashed apart,
  so a `HashSet<Placement>` could hold the identity twice.
- **Drawings:** hidden-line drawings of B-spline faces sampled them 10 by 10 and never asked if they were seen edge-on;
  21 of the public test data's 1,272 drawings change, lines once visible behind faces now hidden or the reverse.

### Breaking changes

These no longer compile or link; each says what to do instead.

- **The names:** types, members, parameters and enum members are renamed; `docs/name-map/renames/0.11.0.tsv` has every
  one, old to new. Diagnostic codes moved to one holder per area (`BooleanDiagnostics`, `MeasurementDiagnostics`, …;
  the general ones on `DiagnosticCode`), and 46 strings changed (`input.invalid` is `kerf.invalid-input`,
  `meshing.failed` `mesh.failed`): a program that matches code strings must update them. `Shape.IsNull` is `IsDefault`.
- **Angles:** every public angle is an `Angle`. Write `Angle.FromRadians(r)` where a number of radians went, and read
  `.Radians` where one came back; `kerf-rename wrap-angles` rewrites the call sites.
- **Results where there were throws:** 31 members that threw an expected failure return a `Result` under the same name
  (`IntegrateVolume`, `IntegrateArea`, `Bounds`, `OrientedBounds`, `Classify`, `ClassifyPoint`, `ParameterAtLength`,
  `Face.ToSurface`, `Wire.ToCurve`, `FilletRadiusBound`, `ModelNode.ToShape`, …); `Face.OuterWire` and `UVBounds` are
  methods returning a result; `Edge.TryGetCurveOnFace` and `TryGetCurveOnPlane` are `CurveOnFace` and `CurveOnPlane`.
  **A caller that caught `ArithmeticException` catches nothing now:** read the result.
- **`Diagnostic.Whose`** replaces `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and
  `IsKernelBug`.
- **`Kerf.Engine.Foundation.Transient` is internal**, and `Geometry3D` and `Geometry2D` derive from `object`: hold
  geometry as one of them, or as `object` where it mixes the two. No engine type is public.
- **`Scaled` takes the factor first, then the center**, on geometry and on shapes.
- **Vectors and directions no longer multiply with `*` or `^`:** write `Dot` and `Cross`.
- **`EdgeChamfer` is made by its factories**, which refuse a bad distance or angle when the spec is made.
- **Removed, one member per job:** `Circle2D.Axis` (`Frame`), `FilletLimit` and `ChamferLimit` (`FilletRadiusBound`,
  `ChamferDistanceBound`), `Matrix3x3.WithIdentity` (`Identity`), `MeasureOperations.MassProperties` (`Measure`),
  `StepUncertainty.Session`, `Frame3D.World` (`Frame3D.XY`) and `EulerSequence`'s aliases `EulerAngles` and
  `YawPitchRoll` (`IntrinsicZXZ`, `IntrinsicZYX`).

These compile but behave differently; each says what to do.

- **Boxes:** `Bounds`, `CheckedBounds` and `OrientedBounds` are tight by default; pass `optimal: false` for the loose,
  fast box. `Bounds` gives the box as far as it is known (with `measurement.box-measured` or `measurement.box-fallback`)
  and fails `measurement.box-unknown` where none is; it may mesh a face to measure it, so it can take time and throw
  `OperationCanceledException` under the ambient cancellation.
- **Unset fields:** `MeshOptions`' deflections and the STL, glTF and 3MF writers' deflections, `Producer` and glTF's
  `Binary` are nullable, null meaning the caller's default (the kernel's as before). A `Producer` of `""` writes no
  mark; `new MeshOptions()` no longer equals one with 0.001 and 0.5 set.
- **Defaults made deterministic:** a chamfer has no time limit (set `Timeout = TimeSpan.FromSeconds(20)` for the old
  one, or cancel); a STEP file is written with a fixed time stamp, so a shape written twice is the same bytes (set
  `Timestamp` for the time of writing).
- **Euler sequences:** `default(EulerSequence)` is `IntrinsicXYZ`, as every sequence parameter defaults to, where it was
  ZXZ; the members' numbers aren't OCCT's, so convert by name. `Placement`'s `==` compares what it does to a point.
- **Failures in place of throws:** operations that returned a result and could still throw now fail with it; a fit kept
  past its tolerance is the warning `geometry.conversion-inexact` where it threw.
- **Refusals:** fillets, chamfers, drafts, `ExtrudeUntil` and face splits wrong by volume fail `kerf.invalid-result`; a
  STEP face that loses a bound is left out, so a read left with nothing fails `exchange.nothing-done`; a BRep reference
  without its location is a format error; `Face.Chamfer2D` by a pair of edges that meet at both ends throws
  `ArgumentException` (give the corner's vertex); an `ExtrudeUntil` taper within 0.06 degrees of a right angle throws
  `ArgumentOutOfRangeException`. A Boolean check's refusal may name another point, or say the result can't be shown
  right, with the same code.
- **Figures that move:** smooth lofts are polynomial where OCCT's fit left noise weights (each pole moved under 1e-8
  mm, a volume by at most the area × 1e-8); measures at tolerances of 1e-3 and above are the adaptive figures, and
  others move within their tolerance (up to 2e-7 relative at 1e-6); a moved solid's volume in the Boolean check is its
  shape's at home, which can differ by rounding.
- **Drawings and warnings:** some hidden-line drawings of B-spline faces change; Booleans no longer warn "Unable to
  orient the shape correctly" where an argument touches a degenerated edge; a chamfer by an angle that fails no longer
  says to try a smaller length.

### Performance

- **Quicker, with the same results:** the Boolean check shares each face's work between its classifiers and proofs,
  hands it on within an operation (21–31% of the checks' 2D classifiers and 38–41% of their polyhedra were built
  again), keeps a solid's volume in its own frame, integrates about its second corner in about 40% less time (the
  jacket less its shaft 3.0 s to 2.0 s), and works out a face's box without two copies (about 12% of a check's time);
  a loft's zero-volume check is exact where it can be (a loft of 28 sections 1.22 s to 0.31 s, on chord-length
  sections 19.2 s to 2.1 s); measuring rational B-spline faces (a jacket's volume 1.3 s to 0.7 s), B-spline faces
  without rebuilding the span cache (a model rebuilt 16% faster), and a face whose boundary arc lies along an isoline
  (a lofted cup's volume 72–95 ms to 8 ms); `FilletRadiusBound` beside a trimmed wall 3 to 11 times faster (4.2 s to
  0.41 s); a fillet with filled corners about 4.5 times; `ExtrudeUntil`'s fallback 40% less allocation (1.7 GB to
  1.0 GB); freezing geometry allocates 1.4% less on a filleted box.
- **No longer hangs:** a Boolean whose intersection walked round a closed line again and again (418 s) returns in about
  7 s, still refused, with `geometry.walk-at-bound`. A hidden-line drawing past 300 s a file takes 6 to 11 s a view,
  and every drawing of 200 ms or more together takes 0.7 times as long.
- **Slower, for right answers:** measures at tolerances from 0.01 up 2.2 to 2.9 times (a jacket's volume at 0.01,
  350 ms to 1024 ms); some hidden-line drawings of B-spline faces up to 2.4 times (the 39 slowed most, 1.4 times); an
  `ExtrudeUntil` made right by its fallback 0.3 to 2.7 s where about 30 ms is usual, and one that fails after every try
  about 1.9 s; `Bounds` of a face whose box falls back meshes it, a fraction of a second to seconds.
- **Against 0.10.0, whole models** (the release bench on a quiet machine, `docs/benchmarks/2026-12-10-ac53fcf53.md`):
  Bento's examples recalculate in 353 ms where they took 423, allocating 141 MB where they took 152, the bottle 157 ms
  where it took 259 (0.10.0's known slowdown, now fixed); opening is the same (937 ms against 966). The small examples
  each take 13% to 40% longer, 1 to 4 ms; the fillets and chamfers among them about 1.2 to 1.3 times, each now checked
  by its volume (decision 3085). Kept span caches add up to 60 KB to a loft or a projection (decision 3069); a ruled
  face of two edges takes about 8 µs (15%) longer.

### In detail

- **Breaking: no public member throws an expected failure; the 31 that did return a `Result` under the same name**
  (batch A1b's kernel half, decisions 3008 to 3010). A measure that couldn't be confirmed, a point the classifier
  couldn't decide, a fit kept past its tolerance where nothing watched and a point by length that can't be given were
  thrown as `ArithmeticException` or `InvalidOperationException`; they are now the result's error, with the same code,
  message and values. `IntegrateVolume`, `IntegrateArea`, `IntegrateLength` and `CenterOfArea` return `Result<double>`
  and `Result<Point3D>`; `Bounds`, `OrientedBounds`, `Intersect` (a line), `Classify`, `ClassifyPoint`,
  `FaceParameterClassifier.Classify`, `ParameterAtLength` (on `Curve3D`, `EdgeCurve` and `WireCurve`), `Face.ToSurface`,
  `Wire.OrderedEdges`, `Wire.ToCurve`, `FilletRadiusBound`, `ChamferDistanceBound`, `OpenBoundaries`, `ConnectEdges` and
  `ModelNode.ToShape` return a result of what they returned. Read `.Value` for the old behavior, now an
  `InvalidOperationException` carrying the failure's code: **a caller that caught `ArithmeticException` (an unconfirmed
  measure) catches nothing now and must read the result.** `python kernel/tools/kerf-rename/a1bk-lane.py <solution>`
  brings code up to them where the build flags it.
- **Breaking: `Face.OuterWire` and `Face.UVBounds` are methods returning a result, and `Edge.TryGetCurveOnFace` and
  `TryGetCurveOnPlane` are `CurveOnFace` and `CurveOnPlane`**, returning `Result<(Curve2D Curve, Interval Range)?>`, null
  where the edge has none (decision 3009).
- **A fit kept past its tolerance in these members is their result's warning `geometry.conversion-inexact`**, where it
  threw (decision 2990): each opens the scope every public operation opens (decision 2797). `CheckedBounds` gives an
  `Unknown` box with that warning as its reason; `BooleanVolumes.Check`, `CheckToleranceGrowth` and `OffsetVolumes.Check`
  and `CheckFaces` return it as their error.
- **Operations that returned a result and could still throw one now fail with it** (decision 3010): a Boolean whose
  spheres were turned and whose volume couldn't be confirmed; an offset, thickening or hollow whose check met a face's
  center or a point it couldn't have; `Fillet2D` and `Chamfer2D` an edge's length; `Measure`, `IsOnFace`, `Extrude`,
  `Sweep`, `Partition`, a mesh made a solid, and the STL, glTF, 3MF and OBJ writers and glTF's reader, a fit kept past its
  tolerance (now a warning); so too the Booleans' check of their result's tolerance, `RetryWithSpheresTurned` and
  `Step.Write`'s assembly tree, which ran outside their scopes. `InexactFits.Watched` and the operations' boundaries catch
  all four.
- `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug` stay public and hidden
  (`[EditorBrowsable(Never)]`) until Kerf.Modeling checks its own arguments; nothing in the kernel uses them. (ERR then
  removed them for `Diagnostic.Whose`: see below.)
- **A tapered boss on a torus overlaps it** (decision 3017): an `ExtrudeUntil` boss tapered 4 degrees from under a
  halved torus came back as the torus and the whole prism at every height (889.82 to 890.13 where 889.77 is right),
  valid and unrefused (decision 3139's known issue). Where a cone or a sphere met a surface, the line's first point
  could be given its neighbor's parameter on the quadric (OCCT's `ToSmooth`, meant for the apex or pole), and the
  curves were made that far off (0.035 here). The boss is right at every height, and of 2,307 Booleans of cones
  and spheres against a torus or a sphere swept, 97 that were refused (`kerf.invalid-result`) are right; none is
  wrong. Kerf differs from OCCT 8.0.1 here.
- **`ExtrudeUntil`'s fallback and check use the prism whole** (decision 3018): the prism they ran Kerf's own Booleans
  with was read half written by the feature's Boolean, an open shell, so they took it and the shape as apart. The cuts
  through all and to the end under the halved torus, refused before, are right, and so are seven pockets to the end
  that failed `feature.no-parts`. Of 630 draft prisms swept near the torus's spot, 47 were wrong (20 silently) or
  refused; all are right.
- **A Boolean whose intersection walked round a closed line again and again returns, and says so** (decision 3019):
  the cut of two lofts of 12 sections ran 418 s, as the walk went round the line where their sides cross 47.7 times,
  to 250,000 points, and every later step measured the curve made of it at a resolution of 1e-18 (another pair of
  lofts, 125 s). Where the walk is retracing its own start it is cut to its first round and closed; the cuts fail
  `kerf.invalid-result` as before, in about 7 s. Any operation whose walk reaches that bound now carries the warning
  `geometry.walk-at-bound` (`GeometryDiagnostics.WalkAtBound`), with the walks cut and kept as its values `cut` and
  `kept`. Kerf differs from OCCT 8.0.1 here.
- **New warning `boolean.made-again-closed`** (`BooleanDiagnostics.MadeAgainClosed`, decision 3022): a Boolean whose first
  result's faces had gaps in their boundaries inside a vertex's tolerance, which its inputs' hadn't, is made again with its
  crossings held apart, up to four ways, which is slow; the result now says so, with how many gaps and whether that
  closed them. A face crossed almost tangentially is the usual cause. The comparison of the results stays at 1e-8.
- The Boolean check keeps a solid's volume in its own frame (decision 3020), so a solid moved or turned and used again is
  measured once, not at each placement; a mirrored placement is measured as placed. `IntegrateVolume` with the default
  options on a shape at no placement reads and keeps the same figure, so a volume the check measured (a Boolean's result,
  a loft or offset that checked itself) isn't integrated again, and the next Boolean doesn't measure what was measured
  before it. The same bits wherever `IntegrateVolume` reads a figure back. A moved copy's figure in the check is its
  shape's at home, which differs from integrating it in place by rounding (measured up to about 2e-14 relative at a
  1.6e4 mm move; in principle up to the integration's tolerance, 1e-6, where an adaptive step falls differently), far
  inside the check's margins. An explicit `ParallelVolumes`, or a parallel scope, integrates as asked.
- The check's volumes about two corners of a result's box (the proof that its faces close) integrate each face about the
  second corner with the surface evaluations of the first given back, the same bits, about 40% less time (decision
  3021); a check of the perf repros' jacket less its shaft, 3.0 s to 2.0 s. It holds at most 64 MiB for this across all
  threads while checks run, and at most 1 MiB a thread, held weakly, between them.
- Solid classifiers kept with their shapes keep point-surface extrema only within half of the process's budget, so the
  Boolean check's own always have room, and the check gives its classifiers' extrema back when it's done (decision
  3023). Results are unchanged.
- **`face.ParameterClassifier(tolerance)`** (decision 3025): a `FaceParameterClassifier` that classifies many points of a
  face by their parameters, each as `Face.Classify(Point2D)` would, with the face's wires sampled once for them all. Only
  its holder keeps it; it is safe to share between threads. New public API.
- **Quicker, with the same results:** a distance to a face on a plane keeps its edges' proved gaps (decision 3024), where
  it proved them again at every call; a face's box keeps whether the face has an edge it can't read (decision 3026). Each
  result is the same, bit for bit.
- **An offset surface is evaluated on its own side through the whole band where its basis's normal is singular**
  (decision 3027): decision 3080 took the normal's side by continuity only where one of the basis's first derivatives
  was itself under the tolerance, not where the normal was singular because a derivative was merely short or the two
  nearly parallel. Beside it, an offset of an extruded offset hyperbola was still evaluated 0.4 off its surface, on the
  other side of its basis, with no word (the box sweep found it). The normal now takes its side from its neighbours
  wherever it is read from higher derivatives and the basis has no osculating surface there, except where both first
  derivatives are under the tolerance or no regular point lies within the search along either parameter, which keep
  OCCT's normal. Where the basis's range ends inside the band, so that the only neighbour may lie across a fold, the
  point keeps the side of its own normal. Points in the band now search for their neighbours: about 64 evaluations a
  point at most, lost in the about 10 µs CSLib's path already costs there. OCCT 8.0.1 does as Kerf did; Kerf differs
  from it here.
- **The Boolean check is quicker, with the same results** (decisions 3028 and 3029): its classifiers of the inputs and
  of the result share the work for each face they have in common (its intersector, polyhedron and boxes), and its proofs
  share one 2D classifier for each face, each made once a check instead of once for each classifier or proof that asked.
  Nothing is kept after the check, so a held result keeps no more memory. Every verdict, diagnostic and volume is the same,
  bit for bit.
- **The Boolean check no longer takes a distance as exact** (decision 3030): to tell a point well inside a shape from one
  within its tolerances, the check measured the point's distance from the shape and read the value the search found,
  which the truth may be below by the search's own uncertainty (up to a thousandth of it, or a face's edge gap) or
  further where the search says it couldn't prove it (`measurement.distance-unproven`). A point now counts against a
  result only where the least its distance is proved to be is deep enough. Where only distances not proved so would
  refuse a result, it is still refused, `kerf.invalid-result`, but the message says the result can't be shown right
  rather than that it is wrong. No result changes in lane volchk's sweeps (24,316 drafts and draft prisms, 16,847
  tapered prisms), the Boolean sweeps or the test suites: where such distances occurred, each refusal rested on proved
  points or on the result's grown tolerance too. **A refusal's message can change**, with the result and the code
  the same: it may name a different point, or say the result can't be shown right where it said it was wrong (the
  common of two spheres a millionth apart does). One new refusal is possible, none seen: a point the classifier holds
  on the result's boundary was let off where its distance from that boundary was found deep, and is now let off only
  where that is proved, or the result is refused as not shown right.
- **`ExtrudeUntil`'s fallback is quicker, with the same results** (decision 3046): where the draft prism's own Boolean is
  refused and its result is made again (Kerf's own Boolean of the prism, their common part, the prism run further past
  the shape), each check of those tries asked the same points of the same inputs how deep they lie, and searched for
  each distance afresh. Once the first try is refused, the distances to frozen shells are kept until the last try and
  read back; a right first try keeps nothing. The hollow sphere's pockets made right by a longer prism allocate about
  40% less (1.7 GB to 1.0 GB). Nothing is kept after the extrusion, nor for a shell that isn't frozen, nor where a
  search reported anything. Every verdict, diagnostic, volume and BRep is the same, bit for bit (lane volchk's sweep of 24,312
  drafts and draft prisms, and its 16,847 tapered prisms against their cone references).
- **Hidden-line drawings of parts with B-spline faces get a few more lines right** (decisions 3064, 3065, 3067):
  the exact hidden-line method took a B-spline face for a surface of no known type, sampled it 10 by 10, never asked
  whether it was seen edge-on, and over part of its range sampled it 5 by 5 whatever its size (a sign wrong in OCCT
  8.0.1). B-spline faces now keep their type, are sampled by their knots and degree (a part of the range by its share)
  and are known when seen edge-on, as in OCCT after 8.0.1 (upstream `ec0167b409` and `8f817f5da5`). Drawings of
  B-spline faces, and of other faces sampled more than 10 times in a direction (larger Bezier patches, surfaces of
  revolution and extrusion along their profile), can change: of the 1,272 drawings of the public test data's STEP
  files, 21 look different, each with lines once drawn visible behind faces now hidden or lines once hidden where
  nothing covers them now visible; none looks worse. Unlike OCCT, an edge between a face seen edge-on and a face that
  turns both ways without an outline isn't hidden before the hiding runs: OCCT dashes the sides of thin tabs seen
  edge-on there, where nothing covers them.
  The finer sampling costs time on some parts: with the hiding's B-spline evaluations made cheaper to the same bits
  (decision 3068), the drawing of the public test data it slows most, `ec_turbine-A.stp` from the front, takes 2.4
  times as long as before these changes, the next 1.7 times, and the 39 it slows most together 1.4 times; others are much
  faster (`bug32239.STEP`, past 300 s a file, takes 6 to 11 s a view), and every drawing of 200 ms or more together
  takes 0.7 times as long. Measured on a machine shared with other work.
- **The point-to-curve extrema package `ExtremaPC` is gone** (decision 3066): OCCT 8's new extrema package, internal
  in Kerf, had no caller in OCCT 8.0.1 or in Kerf, and its port had defects upstream has since reworked. Nothing public
  changes; point-to-curve distances go through `Extrema_ExtPC`'s port, as before.
- **Faster, with every result the same bit for bit** (lane PERF-HOTSPOTS, decisions 3069 to 3074):
  - Volumes, areas and the Boolean check's measurements of B-spline faces no longer rebuild a surface's span cache at every
    knot span the integration crosses (3069): the rowing-sensor model rebuilds 16% faster.
  - A fillet whose corners are filled (`ConstrainedFilling`) proves its boundaries with one projector instead of one per
    point (3071): OCCT's bug 828 prism, about 4.5 times faster.
  - Distances share a face's extrema and an edge's screw between the pairs of one computation (3072), and a distance to a
    B-spline edge stops proving it a helix as soon as it can't be one (3073).
  - The classifier's box sorter no longer allocates its marks for every comparison (3070).
  - Working out a face's box no longer copies the execution context twice (3074): about 12% of a Boolean check's time.
- **An offset surface is evaluated on its own side where its basis's normal is singular** (decision 3080): beside a
  line where the basis's speed is zero, the offset's normal came from higher derivatives with a sign that didn't follow
  the side, and an offset of an extruded offset hyperbola was evaluated 0.4 off its surface, on the other side of its
  basis, with no word. The normal now takes its side from its neighbours on that side, as the owner ruled (decision 8),
  and its derivatives turn with it. (Nearby, where the normal was singular for other reasons, that offset was still 0.4
  off; decision 3027, above, fixed the rest.) OCCT 8.0.1 does the same as Kerf did; Kerf differs from it here.
- **A sweep's history names the right edge for each section's vertex** (decision 3081): through two or more sections,
  a section's reversed edge gave its two vertices each other's edge along the path in `Sweeps.Sweep`'s history
  (`Generated`), silently (decision 2996). Each vertex now generates the edge through it. OCCT 8.0.1 has the same fault;
  Kerf differs from it here.
- **New warning `construction.loft-knots-merged`** (`ConstructionDiagnostics.LoftKnotsMerged`, decision 3082): a loft whose surface has
  far more knots than its sections' edges (sections interpolated with different parameters, whose knots the loft merged)
  says so, with `surface-knots` and `section-knots`; everything done with such a loft is ten to twenty times slower.
- **A loft's noise weights are dropped** (decision 3083): a smooth loft of sections without weights came back rational,
  its weights 1 ± 1e-11 from OCCT's fit; `Sweeps.Loft` now makes those faces and edges polynomial, the same poles and knots,
  each moved by under 1e-8 mm (proved), and the tolerances of the edges on them grown by the moves, so the shape passes the
  validity check wherever it did; the loft and everything done with it evaluate faster (the jacket's volume and area
  about 40% quicker). A volume changes by at most the solid's area × 1e-8 (proved): about 1e-12 relative on the lane's
  sweep, 2e-10 relative on a loft 1e6 from the origin. The ported `ThruSections` is unchanged.
- **The loft's zero-volume check is exact where it can be** (decision 3084): a loft whose faces are polynomial B-spline
  patches over their whole parameter box and planes of polynomial sides is integrated exactly, per knot span, and decided
  by that when it's clear of the line; otherwise it's measured as before. The verdict the true volume gives: the same as
  before wherever the confirmed figure wasn't within its own error of the line. The perf repros' jacket, a loft of 28
  sections, 1.22 s to 0.31 s, and on chord-length sections 19.2 s to 2.1 s.
- **A fillet or chamfer that comes back wrong by volume fails, `kerf.invalid-result`** (decision 3085): with its check on, a
  result whose volume changed by far more than a loose estimate of what rounding or cutting its edges can change (a tube
  of the ball's or the chamfer's reach along every edge it rounds, the whole tangent chain) is refused, however valid it
  is. A hollow sphere's window rim rounded at 1.6 came back valid with a fifth of the body's volume. The estimate is
  loose: it catches what is wrong by a large part of the body, not a small error.
- **A fillet on an edge that ends on a sphere's or a cylinder's seam is right where ChFi3d's was wrong, or failed**
  (decision 3086): the seam is moved and the result proved where ChFi3d's own fails or is refused, and the proof no
  longer refuses a fillet that ends square on a face across it, nor a ball that reaches through a face beyond its
  contacts. The hollow sphere's window rims, alone, are right from 0.5 up to where the floor runs out (51/26 = 1.9615 on
  the outer floor rim; `FilletRadiusBound` still says 3.5 there, an upper bound). A chamfer there, which ChFi3d gets wrong too,
  is refused, and its failure says the edge ends on a seam.
- **`boolean.made-again-closed` says whether the result is exact** (decision 3088): the warning carries the value
  `exact`, 1 where one of the ways made again is the result and its faces have no gap at all (made from the inputs as
  given, or with their spheres turned where `boolean.retried-with-spheres-turned` says so, valid, checked, with the
  first's volume and area to 1e-6: as sure as a Boolean never made again), 0 where the first result stands or gaps
  remain; and `gaps`, `input-gaps` and `gaps-left`, the counts its message gives. The value describes the Boolean as
  the kernel made it: a caller that makes it again may carry more than one such warning, and should trust `exact` 1
  only where none says 0. The code and the message are unchanged, so a program that read only the code still can; one
  that took every such warning as doubt can now trust those with `exact` 1.
- **Measuring rational B-spline faces is faster, every figure the same bit for bit** (lane MEAS, decision 3089): a
  rational surface's first derivatives through its span cache no longer work out the mixed derivative nobody reads, and
  wide polynomial columns are evaluated a vector at a time, each multiply and add apart as before. A trimmed B-spline
  jacket's volume at 1e-6 takes about 0.7 s where it took 1.3 s.
- **A face whose first boundary arc lies along an isoline is no longer refined to the limit** (decision 3091): an arc is
  held to no less than the face's own size at the precision asked, worked out only where an arc would be split, and kept
  only where the face's figure bears it out. A mitred shell of a lofted cup measures its volume in 8 ms where it took 72
  to 95 ms. Figures move within the tolerance wherever an arc's target is raised: about 0.7% of the figures of OCCT's
  test shapes, up to 2e-7 relative at 1e-6, not nearer the true figure more often than not; the cup's volume
  1010.18617537736 is 1010.1861753774537 (Pappus: 1010.1861797). No measure that succeeded fails.
- **A measure at `MassOptions.Tolerance` 0 says it is unchecked** (decision 3092): an area, volume or centre asked for at 0
  (OCCT's fixed Gauss points) carries the warning `measurement.accuracy-unchecked`
  (`MeasurementDiagnostics.AccuracyUnchecked`) where a face isn't a plane, cylinder, cone, sphere or torus or is bounded by
  a B-spline or Bézier edge, with the values `faces` and `tolerance` and the faces. The figure is unchanged. A tolerance
  of 1 or more is the same fixed points and warns the same way (decision 3094).
- **No silent miss at a large tolerance** (decision 3094): from 1e-3 up OCCT's integration isn't adaptive, and planes,
  cylinders, cones, spheres and tori went unconfirmed there; they are now confirmed as every other face is, by an
  adaptive pass (at 9e-4 at the coarsest), whose figure is kept where the two agree. A torus's volume at 0.1 was 12.7%
  out, a plane bounded by a Bézier's area at 0.1 nought and an extruded ellipse's area from 0.05 up 20.6% out, all
  silently; every measure in the reviewers' corpora and the sweep now meets its tolerance or says it can't. Figures move
  only at tolerances of 1e-3 and above, where they are now the adaptive figures. A measure from 0.01 up costs 2.2 to 2.9
  times what it would confirmed by fixed points (the jacket's volume at 0.01, 350 ms to 1024 ms). Below 1 nothing is
  warned: `measurement.accuracy-unchecked` is raised only at a tolerance of 0 and of 1 or more.
- **A closed solid's mesh short of the solid by more than 5% of its volume warns, `mesh.volume-short`** (decisions
  3095, 3096): the deflection bounds a distance, not a volume, so a deflection coarse against a part's thin features
  kept every point within it and still lost volume in silence (a ruled loft of ellipses 5 × 0.5, meshed at 0.15, 7.86%
  short). `Mesher.Mesh`, `ToScene`, `Render` and the STL, glTF, 3MF and OBJ writers now compare each closed solid's mesh with its
  volume (the one kept for it, or measured coarsely, and finely and kept only where the coarse figure can't decide), and warn naming the solid (and the part), the shortfall, the
  deflection and a finer one to try; the value `bound` and the message say whether a mesh within its deflection could
  lose that much (the deflection is coarse) or not (the mesh is off its surface). Ordinary parts and the gallery's models
  lose at most 1.4% at every default and don't warn. Open shells, solids with a face not meshed and meshes larger than
  their solid aren't warned of (the owner's rulings: 5%, and shortfall only). The mesh is unchanged.
- Kerf.Modeling's `Volume` of a moved or turned copy now reads the volume kept for its shape in its own frame, as the Boolean check does, so it may differ by a few ulps from 0.10.0's (decision 3097; the kernel's `IntegrateVolume` is unchanged).
- **Booleans no longer warn "Unable to orient the shape correctly" where an argument touches a degenerated edge**
  (decision 3101): a sphere's pole, a cone's apex or a revolved profile's end on its axis touching the other argument
  (a box less the sphere touching its faces, TooTallToby's LightCap). The warning came from OCCT's orientation check,
  which can't compare degenerated edges; a split of such an edge now takes the edge's orientation in the wire's image,
  where it was the wrong way before wherever the edge is reversed in its wire (one of a sphere's two poles,
  for one). Results are unchanged to the byte; only the warning goes.
- **Breaking: `EdgeChamfer` is made by its factories** (decision 3103): `EdgeChamfer.Symmetric(edge, d)`,
  `EdgeChamfer.Distances(edge, d1, d2, referenceFace?)` and `EdgeChamfer.DistanceAngle(edge, d, angle, referenceFace?)`
  replace `new EdgeChamfer(edge, d, secondDistance?, angle?, referenceFace?)`. A spec can't hold both a second distance
  and an angle any more. A distance that isn't finite and more than zero, or an angle outside (0°, 90°), is refused when
  the spec is made (`ArgumentOutOfRangeException`), not when the chamfer runs. The properties are read-only outside the
  kernel, so `with` no longer recombines them. `SecondDistance` is null for a symmetric chamfer and for one by an angle.
- **Changed: a broken chamfer at an angle doesn't say to try a smaller length** (decision 3104). OCCT's chamfer by an
  angle built some lengths and not smaller ones, so the advice wasn't true; a chamfer by distances keeps it.
- **Fixed: the tight-corner check of a chamfer by an angle takes the faces' angle** (decision 3104). It took the other
  side as `distance·tan(angle)`, right only where the faces are square; elsewhere it is the law of sines with the
  faces' opening, and an angle that can't close isn't collapsed but left to the chamfer to refuse.
- **Fixed: a 2D chamfer is made at the corner asked** (decision 3113). Where a face's two edges meet at both their
  ends (an arc and its chord), `Face.Chamfer2D(vertices, …)` chamfered whichever end OCCT's builder found first, not
  always the vertex given. It now chamfers the vertex given.
- **Added: `Face.Chamfer2D(IEnumerable<(Vertex Corner, Edge First)>, distance, secondDistance?)`** (decision 3113): a
  corner by its vertex and the edge the first distance runs along.
- **Breaking: `Face.Chamfer2D` by pairs of edges refuses a pair that meets at both ends** (decision 3113) with
  `ArgumentException`, as which corner is meant isn't known; give the corner's vertex with the form above.
- **Booleans made again, or checked several times, are quicker, with the same results** (decision 3124): within one
  operation, each check of a Boolean's result hands the next the work it built for each face (its intersector,
  polyhedron and boxes, its 2D classifier), so a Boolean remade after its check failed, retried another way or checked
  as made after its clean doesn't build the same faces' work again. In the Boolean tests, 21–31% of the checks' 2D
  classifiers and 38–41% of their polyhedra were built again this way. A single Boolean checked once is unchanged.
  Nothing is kept after the operation returns, so a held result keeps no more memory; every verdict, diagnostic and
  volume is the same, bit for bit.
- **New: `BooleanChecks.Use()`** (namespace `Kerf.Booleans`; decisions 3124–3126): a scope inside which the checks of
  Booleans' results hand each other their faces' work, dropped when it's disposed. It changes speed only, never results.
  Like `ParallelVolumes.Use()` and `Cancellation.Use(token)`, it flows into the tasks and parallel loops started inside it
  (`await Task.Run(…)` included) and ends everywhere when disposed. The checked Booleans, `RetryWithVolumeCheck`,
  `RetryWithSpheresTurned` and every Kerf.Modeling operation open one of their own; a scope opened inside another is part
  of it. A client may open one round a whole rebuild, with `using`, so that consecutive operations hand on their checks'
  work; never hold one open between rebuilds, as it keeps the last check's work alive (about 6 MB on a 57-Boolean part).
  See `booleans.md`.
- **A ruled loft of four or more circles or ellipses is built** (decision 3129): `Sweeps.Loft` with `Ruled` through
  sections of one closed edge each failed `engine.no-such-object` from four sections on, and with three gave a history
  whose second lateral edge was a section's circle, silently. Its history now chains the lateral edges section by
  section. OCCT 8.0.1's `BRepOffsetAPI_ThruSections::Generated` has the same walk (it throws there only when asked);
  Kerf differs from it here.
- **The smooth ellipse lofts on a ring that decision 2989 left as a known silent wrong are right** (decision 3128):
  their volume is their surface's, measured apart from Kerf; their mesh is what misses 13% to 22%, and it says so
  (`mesh.deflection-exceeded`). The mesher's defect is queued for its own lane.
- **A STEP face that loses a bound is left out and named, not read as its whole surface** (decision 3135). A face whose
  bound or loop refers to an entity that isn't in the file (or is of the wrong type) was made of its other bounds: with
  none left, its surface's whole extent (a plane face of area 2E+100 and no edges; a sphere or a B-spline patch whole),
  with only a hole, the hole; without a hole, too large. An edge loop missing an edge made an open loop, and a round hole,
  disc or cap whose one closed edge's curve is missing made no hole, or the whole plane. Each such face is
  now left out and named in `exchange.entity-skipped` with why, so a read left with nothing fails (`exchange.nothing-done`,
  decision 3001). A face with no bound on a plane, cylinder or other surface of infinite extent is left out the same way;
  a sphere's with no bound keeps its natural bounds, as in OCCT. OCCT's `bug33665.step` now reads as five faces where one
  of six was a whole plane, and `bug32314_corrupted.stp` loses the one face whose loop is missing an edge. A `SUBEDGE` in
  a loop, which OCCT doesn't read either, now loses its face loudly where it made an invalid face silently.
- **`exchange.entity-skipped` names the entities the translation refused first, and whose its reason is** ("The first
  (#393024) says: …", where it said "The first says"; decision 3135), so a face left out is found among many unresolved
  references. A face that the healing leaves with no edge on an infinite surface (a disc whose circle has a radius
  of 0), its plane's whole extent, is left out and named the same way.
- **A curve, point or surface placed straight in a product's shape representation is named as not read** (decision
  3136): as in OCCT they aren't read (only in a geometric set), and went missing without a word; `exchange.entity-skipped`
  names them now. Placements, and the geometry of property representations (validation properties, datums, shape
  aspects), aren't named.
- **Breaking: `Kerf.Engine.Foundation.Transient` is internal, and the geometry's two roots, `Geometry3D` and
  `Geometry2D`, derive from `object`** (decisions 3005 and 3137; this replaces the rename table's bare "internal" row
  for it). A caller that held geometry as a `Transient` holds it as a `Geometry3D` (curves and surfaces in space) or a
  `Geometry2D` (curves in a surface's parameter plane), or as `object` where it mixes the two. `Transient` had no public
  members, so nothing else changes. No common public base of 2D and 3D geometry is added.
- Freezing geometry (as it is attached to a shape, or shared) no longer allocates when the geometry is already frozen:
  a box of 10 x 20 x 30 filleted on all edges allocates 71,168 bytes (1.4%) less; results are identical.
- **`ExtrudeUntil` through all, to the end and up to a face goes through, from a profile anywhere and with a taper**
  (decision 3138): the prism ran the shape's largest box extent from the profile, along its tapered side. A profile
  off the shape's box (a null sketch face) cut short or nothing (from 14 above a box of 10, 6 deep; from 25 above,
  nothing; through the hollow sphere from above, one wall and most of the other), and a taper left a skin across the
  hole's bottom (0.038 thick through a box of 10 at 5 degrees); each result was valid. It now reaches past the shape and
  the profile each way, whichever way the profile's face is turned or mirrored. The engine's draft prism keeps OCCT's
  height for the DRAW commands.
- **A draft's, an extrusion's (`ExtrudeUntil`) or a face split's result that is wrong by volume fails
  `kerf.invalid-result`** (decision 3139), as a fillet's does (decision 3085): a draft changes the solid only between
  each drafted face's surface and its new one (the tangent faces it drafts with them counted), an extrusion only within
  its tool, and splitting faces not at all (nor, for faces alone, their area). The bounds are loose: they catch a result
  wrong by a large part of the body, not a small error. A result with no solid from a shape with one is checked as
  holding none, for fillets and chamfers too.
- **An `ExtrudeUntil` pocket whose cut took nothing away is made right, or fails `kerf.invalid-result`** (decision
  3139): where the result is a plain Boolean of the shape and its prism (through all, to the end, or a height with no
  face glued), it is checked as that Boolean's result is, and where it is wrong, Kerf's own Boolean of the same prism is
  the result (with the warning `feature.history-incomplete`, as its history lacks the profile's generated faces), or the
  prism is run a little further past the shape. Cuts through the hollow sphere and a halved torus at some places took
  nothing, valid (most so with OCCT's height too): of the twelve known, eleven are now right (two since decision
  3018) and one fails. A result made right so costs far more than one the engine gets right (0.3 to 2.7 s where about
  30 ms is usual), and one that fails after every try about 1.9 s.
- **A taper within 0.06 degrees of a right angle is refused** (`ArgumentOutOfRangeException`, decision 3138): it fell
  back to the shape's height and an unchecked short cut.

### The public rename (unit R1)

The public names follow one set of rules (the rename specification, `docs/name-map/`): American spelling, one name per
concept, no OCCT protocol or abbreviation, `Minimum`/`Maximum` for a value's extremes, `…Kind` for classifying enums,
participles for copies, and one holder per area for the diagnostic codes, each code's string its holder's prefix and its
name in kebab case. **Nothing that is persisted changes:** no file format holds a Kerf name; Swarf's files hold its own keys.
The full list, old to new, is `docs/name-map/renames/0.11.0.tsv` (parameters included); the table below has this package's
types, members, enum members and codes. Every public name is in `docs/name-map/public.tsv`, with OCCT's and build123d's.

What changes behavior, not only a name:

- **`Bounds` (was `BoundingBox()`) is tight by default** (`optimal: true`); pass `optimal: false` for the loose, fast box
  the default gave before. Kerf's own calls that relied on the loose box say so.
- **`Shape.IsNull` is `IsDefault`** (as `ImmutableArray.IsDefault`): a shape with nothing in it. Kerf.Modeling's `IsEmpty`
  is another thing (also an empty compound).
- **Diagnostic codes moved to one holder per area** (`BooleanDiagnostics`, `ConstructionDiagnostics`, `ExchangeDiagnostics`,
  `FilletDiagnostics`, `GeometryDiagnostics`, `MeasurementDiagnostics`, `OffsetDiagnostics`, …; the general ones on
  `DiagnosticCode`, prefixed `kerf.`), and 46 strings changed (`input.invalid` is `kerf.invalid-input`, `meshing.failed`
  `mesh.failed`, …). The codes that reached callers only from internal classes, or were built inline, now have properties.
- `Kerf.Engine.Foundation.Transient` is internal: no engine type is public.
- `StepWriteOptions` gains `Timestamp`; `StepUncertainty` (was `StepPrecision`) loses `Session`; `OrientedBox` gains `Size`;
  `LengthUnits` gains `Symbol`.
- Merged enums have explicit values: `TransitionMode`, `Continuity`, `LengthUnit`, `CurveFrameMode`.
- **A field left unset is the caller's default.** `MeshOptions`' `LinearDeflection` and `AngularDeflection`, and the
  STL, glTF and 3MF write options' `LinearDeflection`, `AngularDeflection` and `Producer` and glTF's `Binary`, are
  nullable, null (the default) meaning not set: the kernel fills in its own, as before (0.001, 0.5 rad, "Kerf", GLB), and
  Kerf.Modeling its own (the records are shared with it since the merge). A `Producer` of `""` writes no mark (before,
  null did), in `ObjWriteOptions` too, which writes no empty `# ` line. `new MeshOptions()` no longer equals one with 0.001 and 0.5 set.
- **`CheckedBounds` and `OrientedBounds` are tight by default too** (`optimal: true`), as `Bounds` is: before 0.11 both
  gave the loose box by default. Kerf's own calls that relied on it pass `optimal: false`.
- **`Scaled` takes the factor first, then the center**, as Kerf.Modeling's does: `Scaled(double factor, in Point3D
  center)` on every geometry value and `Scaled(factor, center)` on a shape (before, `Scaled(point, factor)` and
  `Scaled(center, factor)`). The types differ, so an old call doesn't compile.
- A `CoordinateSystem` parameter is `coordinateSystem` throughout (the constructors' `position`,
  `ChangeOfCoordinates`' `toSystem`); `Transform2D.ChangeOfCoordinates(toSystem)` is `axis`, as its `With` twin.
- `ThickSolid` keeps its name beside `Hollow`: on a solid with no openings it makes the offset turned inside out, where
  `Hollow` makes a wall.
- Removed, one member per job: `Circle2D.Axis` (`Frame`), `FilletLimit`/`ChamferLimit`
  (`FilletRadiusBound(…).Value?.Value`, `ChamferDistanceBound(…).Value?.Value`, a `Result` since A1b),
  `Matrix3x3.WithIdentity` (`Identity`), `MeasureOperations.MassProperties` (`Measure`).

Migration, old to new:

| Kind | Old | New |
|---|---|---|
| Type | `Kerf.Booleans.BooleanVolumeRule` | `Kerf.Booleans.BooleanKind` |
| Type | `Kerf.Booleans.GlueMode` | `Kerf.Booleans.CoincidentFaces` |
| Type | `Kerf.Built<TShape>` | `Kerf.ShapeWithHistory<TShape>` |
| Type | `Kerf.Construction.FillBoundary` | `Kerf.Construction.FillConstraint` |
| Type | `Kerf.Exchange.BrepCount` | `Kerf.Exchange.BrepCountKind` |
| Type | `Kerf.Exchange.StepPrecision` | `Kerf.Exchange.StepUncertainty` |
| Type | `Kerf.Features.ExtrudeLimit` | `Kerf.Features.ExtrudeExtent` |
| Type | `Kerf.Fillets.ChamferSpec` | `Kerf.Fillets.EdgeChamfer` |
| Type | `Kerf.Fillets.FilletShape` | `Kerf.Fillets.FilletSurfaceForm` |
| Type | `Kerf.Fillets.FilletSpec` | `Kerf.Fillets.EdgeFillet` |
| Type | `Kerf.Fillets.SizeLimit` | `Kerf.Fillets.SizeBound` |
| Type | `Kerf.Geometry.FrameLaw` | `Kerf.Geometry.CurveFrameMode` |
| Type | `Kerf.Geometry.ParametrizationType` | `Kerf.Geometry.ParametrizationKind` |
| Type | `Kerf.Healing.UnifyOptions` | `Kerf.Healing.SimplifyOptions` |
| Type | `Kerf.Measurement.SupportKind` | `Kerf.Measurement.ClosestFeatureKind` |
| Type | `Kerf.Meshing.Triangle` | `Kerf.Meshing.MeshTriangle` |
| Type | `Kerf.Topology.CompSolid` | `Kerf.Topology.CompositeSolid` |
| Type | `Kerf.Topology.ShapeType` | `Kerf.Topology.ShapeKind` |
| Member | `Kerf.Booleans.BooleanOperations.Common` | `Intersect` |
| Member | `Kerf.Booleans.BooleanOperations.Retry` | `RetryWithVolumeCheck` |
| Member | `Kerf.Booleans.BooleanOperations.ToleranceGrowth` | `CheckToleranceGrowth` |
| Member | `Kerf.Booleans.BooleanOperations.Turned` | `RetryWithSpheresTurned` |
| Member | `Kerf.Booleans.BooleanOptions.CheckInverted` | `CheckInsideOutInputs` |
| Member | `Kerf.Booleans.BooleanOptions.FuzzyValue` | `FuzzyTolerance` |
| Member | `Kerf.Booleans.BooleanOptions.Glue` | `CoincidentFaces` |
| Member | `Kerf.Booleans.BooleanOptions.UseObb` | `UseOrientedBoxes` |
| Member | `Kerf.Construction.ExtrudeOptions.Canonize` | `UseAnalyticSurfaces` |
| Member | `Kerf.Construction.FillBoundary.Support` | `AdjacentFace` |
| Member | `Kerf.Construction.FillOptions.Anisotropy` | `Anisotropic` |
| Member | `Kerf.Construction.FillOptions.PointsOnCurve` | `SamplesPerCurve` |
| Member | `Kerf.Construction.ShapeFactory.At` | `VertexAt` |
| Member | `Kerf.Construction.ShapeFactory.Connect` | `FromEdgesInAnyOrder` |
| Member | `Kerf.Construction.SphereOptions.Angle` | `SweepAngle` |
| Member | `Kerf.Construction.SweepOptions.AuxiliarySpine` | `AuxiliaryPath` |
| Member | `Kerf.Construction.SweepOptions.CurvilinearEquivalence` | `MatchAuxiliaryPathByLength` |
| Member | `Kerf.Construction.SweepOptions.WithContact` | `MoveProfileToPath` |
| Member | `Kerf.Construction.SweepOptions.WithCorrection` | `TurnProfileNormalToPath` |
| Member | `Kerf.Construction.TorusOptions.Angle` | `MajorAngle` |
| Member | `Kerf.Construction.TorusOptions.MinorEnd` | `MinorEndAngle` |
| Member | `Kerf.Construction.TorusOptions.MinorStart` | `MinorStartAngle` |
| Member | `Kerf.Construction.WedgeOptions.TopLength` | `TopLengthX` |
| Member | `Kerf.Construction.WedgeOptions.TopMax` | `TopMaximum` |
| Member | `Kerf.Construction.WedgeOptions.TopMin` | `TopMinimum` |
| Member | `Kerf.DiagnosticCode.Cancelled` | `Canceled` |
| Member | `Kerf.Drawing.LineDrawing.GetBounds` | `Bounds` |
| Member | `Kerf.Drawing.LineDrawing.Of` | `EdgesOf` |
| Member | `Kerf.Drawing.NoteStyle.Horizontal` | `HorizontalAlignment` |
| Member | `Kerf.Drawing.NoteStyle.Vertical` | `VerticalAlignment` |
| Member | `Kerf.Drawing.RenderOptions.Ambient` | `AmbientLight` |
| Member | `Kerf.Drawing.RgbaImage.GetPixel` | `PixelAt` |
| Member | `Kerf.Drawing.Sheet.Frame` | `Border` |
| Member | `Kerf.Drawing.Sheet.PageOptions` | `ToSvgOptions` |
| Member | `Kerf.Drawing.Sheet.ScaleText` | `FormatScale` |
| Member | `Kerf.Exchange.BrepBudget.WalkStepsUsed` | `TraversalStepsUsed` |
| Member | `Kerf.Exchange.BrepBudget.WalkSteps` | `TraversalSteps` |
| Member | `Kerf.Exchange.GltfWriteOptions.Angle` | `AngularDeflection` |
| Member | `Kerf.Exchange.GltfWriteOptions.Tolerance` | `LinearDeflection` |
| Member | `Kerf.Exchange.LengthUnits.Millimetres` | `MillimetersPerUnit` |
| Member | `Kerf.Exchange.ObjWriteOptions.Angle` | `AngularDeflection` |
| Member | `Kerf.Exchange.ObjWriteOptions.Tolerance` | `LinearDeflection` |
| Member | `Kerf.Exchange.ReadLimits.MaxWalkSteps` | `MaxTraversalSteps` |
| Member | `Kerf.Exchange.StepReadOptions.ExternalReferences` | `ReadExternalReferences` |
| Member | `Kerf.Exchange.StepReadOptions.ProductNames` | `ReadProductNames` |
| Member | `Kerf.Exchange.StepWriteOptions.Precision` | `Uncertainty` |
| Member | `Kerf.Exchange.StepWriteOptions.WritePcurves` | `WriteParametricCurves` |
| Member | `Kerf.Exchange.StlWriteOptions.Angle` | `AngularDeflection` |
| Member | `Kerf.Exchange.StlWriteOptions.Tolerance` | `LinearDeflection` |
| Member | `Kerf.Exchange.ThreeMfWriteOptions.Angle` | `AngularDeflection` |
| Member | `Kerf.Exchange.ThreeMfWriteOptions.Tolerance` | `LinearDeflection` |
| Member | `Kerf.Features.ExtrudeUntilOptions.Fuse` | `AddMaterial` |
| Member | `Kerf.Fillets.ChamferOptions.TimeLimit` | `Timeout` |
| Member | `Kerf.Fillets.ChamferSpec.Distance2` | `SecondDistance` |
| Member | `Kerf.Fillets.FilletOperations.ChamferSizeLimit` | `ChamferDistanceBound` |
| Member | `Kerf.Fillets.FilletOperations.FilletSizeLimit` | `FilletRadiusBound` |
| Member | `Kerf.Fillets.FilletOptions.Shape` | `SurfaceForm` |
| Member | `Kerf.Fillets.FilletTolerances.Spine` | `EdgeChain` |
| Member | `Kerf.Fillets.SizeLimit.JustBelow` | `SafeMaximum` |
| Member | `Kerf.Fonts.Font.GlyphOf` | `GlyphIndex` |
| Member | `Kerf.Fonts.TextOptions.Horizontal` | `HorizontalAlignment` |
| Member | `Kerf.Fonts.TextOptions.Vertical` | `VerticalAlignment` |
| Member | `Kerf.Geometry.Axis2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Axis2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Axis3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Axis3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.BSplineCurve2D.DegreeIncreased` | `WithDegree` |
| Member | `Kerf.Geometry.BSplineCurve2D.PoleCount` | `ControlPointCount` |
| Member | `Kerf.Geometry.BSplineCurve2D.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BSplineCurve2D.WithNotPeriodic` | `WithNonPeriodic` |
| Member | `Kerf.Geometry.BSplineCurve2D.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BSplineCurve3D.DegreeIncreased` | `WithDegree` |
| Member | `Kerf.Geometry.BSplineCurve3D.PoleCount` | `ControlPointCount` |
| Member | `Kerf.Geometry.BSplineCurve3D.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BSplineCurve3D.WithNotPeriodic` | `WithNonPeriodic` |
| Member | `Kerf.Geometry.BSplineCurve3D.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BSplineSurface.DegreeIncreased` | `WithDegree` |
| Member | `Kerf.Geometry.BSplineSurface.ExchangedUV` | `SwappedUV` |
| Member | `Kerf.Geometry.BSplineSurface.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BSplineSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.BSplineSurface.UPoleCount` | `UControlPointCount` |
| Member | `Kerf.Geometry.BSplineSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.BSplineSurface.VPoleCount` | `VControlPointCount` |
| Member | `Kerf.Geometry.BSplineSurface.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BSplineSurface.WithUNotPeriodic` | `WithUNonPeriodic` |
| Member | `Kerf.Geometry.BSplineSurface.WithVNotPeriodic` | `WithVNonPeriodic` |
| Member | `Kerf.Geometry.BezierCurve2D.Increased` | `WithDegree` |
| Member | `Kerf.Geometry.BezierCurve2D.PoleCount` | `ControlPointCount` |
| Member | `Kerf.Geometry.BezierCurve2D.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BezierCurve2D.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BezierCurve3D.Increased` | `WithDegree` |
| Member | `Kerf.Geometry.BezierCurve3D.PoleCount` | `ControlPointCount` |
| Member | `Kerf.Geometry.BezierCurve3D.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BezierCurve3D.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BezierSurface.ExchangedUV` | `SwappedUV` |
| Member | `Kerf.Geometry.BezierSurface.Increased` | `WithDegree` |
| Member | `Kerf.Geometry.BezierSurface.Poles` | `ControlPoints` |
| Member | `Kerf.Geometry.BezierSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.BezierSurface.UPoleCount` | `UControlPointCount` |
| Member | `Kerf.Geometry.BezierSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.BezierSurface.VPoleCount` | `VControlPointCount` |
| Member | `Kerf.Geometry.BezierSurface.WithPole` | `WithControlPoint` |
| Member | `Kerf.Geometry.BoundingBox.Centre` | `Center` |
| Member | `Kerf.Geometry.BoundingBox.Max` | `Maximum` |
| Member | `Kerf.Geometry.BoundingBox.Min` | `Minimum` |
| Member | `Kerf.Geometry.Circle2D.IsDirect` | `IsCounterclockwise` |
| Member | `Kerf.Geometry.Circle2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Circle2D.Position` | `Frame` |
| Member | `Kerf.Geometry.Circle2D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Circle2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.Circle2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Circle3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Circle3D.Position` | `Frame` |
| Member | `Kerf.Geometry.Circle3D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Circle3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Circle3D.WithPosition` | `WithFrame` |
| Member | `Kerf.Geometry.Cone3D.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.Cone3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Cone3D.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.Cone3D.RefRadius` | `ReferenceRadius` |
| Member | `Kerf.Geometry.Cone3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Cone3D.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.ConicCurve2D.Location` | `Origin` |
| Member | `Kerf.Geometry.ConicCurve2D.Position` | `Frame` |
| Member | `Kerf.Geometry.ConicCurve2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.ConicCurve2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.ConicCurve3D.Location` | `Origin` |
| Member | `Kerf.Geometry.ConicCurve3D.Position` | `Frame` |
| Member | `Kerf.Geometry.ConicCurve3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.ConicCurve3D.WithPosition` | `WithFrame` |
| Member | `Kerf.Geometry.ConicalSurface.RefRadius` | `ReferenceRadius` |
| Member | `Kerf.Geometry.ConicalSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.ConicalSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.CoordinateSystem.Direction` | `ZDirection` |
| Member | `Kerf.Geometry.CoordinateSystem.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.CoordinateSystem.Location` | `Origin` |
| Member | `Kerf.Geometry.CoordinateSystem.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Curve2D.DerivativeN` | `Derivative` |
| Member | `Kerf.Geometry.Curve3D.DerivativeN` | `Derivative` |
| Member | `Kerf.Geometry.CurveDerivatives.D1` | `FirstDerivative` |
| Member | `Kerf.Geometry.CurveDerivatives.D2` | `SecondDerivative` |
| Member | `Kerf.Geometry.CurveDerivatives.D3` | `ThirdDerivative` |
| Member | `Kerf.Geometry.CurveDerivatives2D.D1` | `FirstDerivative` |
| Member | `Kerf.Geometry.CurveDerivatives2D.D2` | `SecondDerivative` |
| Member | `Kerf.Geometry.CurveDerivatives2D.D3` | `ThirdDerivative` |
| Member | `Kerf.Geometry.Cylinder3D.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.Cylinder3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Cylinder3D.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.Cylinder3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Cylinder3D.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.CylindricalSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.CylindricalSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Direction2D.Crossed` | `Cross` |
| Member | `Kerf.Geometry.Direction3D.AngleWithRef` | `SignedAngleTo` |
| Member | `Kerf.Geometry.Direction3D.CrossCrossed` | `CrossOfCross` |
| Member | `Kerf.Geometry.Direction3D.Crossed` | `Cross` |
| Member | `Kerf.Geometry.Direction3D.DotCross` | `ScalarTripleProduct` |
| Member | `Kerf.Geometry.ElementarySurface.Location` | `Origin` |
| Member | `Kerf.Geometry.ElementarySurface.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.ElementarySurface.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.ElementarySurface.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.Ellipse2D.Axis` | `Frame` |
| Member | `Kerf.Geometry.Ellipse2D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.Ellipse2D.IsDirect` | `IsCounterclockwise` |
| Member | `Kerf.Geometry.Ellipse2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Ellipse2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Ellipse2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.Ellipse2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Ellipse3D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.Ellipse3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Ellipse3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Ellipse3D.Position` | `Frame` |
| Member | `Kerf.Geometry.Ellipse3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Ellipse3D.WithPosition` | `WithFrame` |
| Member | `Kerf.Geometry.EllipseCurve2D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.EllipseCurve2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.EllipseCurve3D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.EllipseCurve3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.ExtrusionSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.ExtrusionSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Frame2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Frame2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.Frame2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Frame3D.Direction` | `ZDirection` |
| Member | `Kerf.Geometry.Frame3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Frame3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.GeneralTransform2D.Affinity` | `ScaleAlong` |
| Member | `Kerf.Geometry.GeneralTransform2D.Powered` | `Power` |
| Member | `Kerf.Geometry.GeneralTransform2D.WithAffinity` | `WithScaleAlong` |
| Member | `Kerf.Geometry.GeneralTransform3D.Affinity` | `ScaleAlong` |
| Member | `Kerf.Geometry.GeneralTransform3D.GetMat4` | `CopyMatrix4x4To` |
| Member | `Kerf.Geometry.GeneralTransform3D.Mat4` | `FromMatrix4x4` |
| Member | `Kerf.Geometry.GeneralTransform3D.Powered` | `Power` |
| Member | `Kerf.Geometry.GeneralTransform3D.VectorialPart` | `LinearPart` |
| Member | `Kerf.Geometry.GeneralTransform3D.WithAffinity` | `WithScaleAlong` |
| Member | `Kerf.Geometry.GeneralTransform3D.WithMat4` | `WithMatrix4x4` |
| Member | `Kerf.Geometry.GeneralTransform3D.WithVectorialPart` | `WithLinearPart` |
| Member | `Kerf.Geometry.GeometryOperations.ArcTangent` | `ArcFromTangent` |
| Member | `Kerf.Geometry.Hyperbola2D.Axis` | `Frame` |
| Member | `Kerf.Geometry.Hyperbola2D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.Hyperbola2D.IsDirect` | `IsCounterclockwise` |
| Member | `Kerf.Geometry.Hyperbola2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Hyperbola2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Hyperbola2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.Hyperbola2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Hyperbola3D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.Hyperbola3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Hyperbola3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Hyperbola3D.Position` | `Frame` |
| Member | `Kerf.Geometry.Hyperbola3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Hyperbola3D.WithPosition` | `WithFrame` |
| Member | `Kerf.Geometry.HyperbolaCurve2D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.HyperbolaCurve2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.HyperbolaCurve3D.Focal` | `FocalDistance` |
| Member | `Kerf.Geometry.HyperbolaCurve3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Interval.Max` | `Maximum` |
| Member | `Kerf.Geometry.Interval.Min` | `Minimum` |
| Member | `Kerf.Geometry.Line2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Line2D.Normal` | `PerpendicularThrough` |
| Member | `Kerf.Geometry.Line2D.Position` | `Axis` |
| Member | `Kerf.Geometry.Line2D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Line2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Line2D.WithPosition` | `WithAxis` |
| Member | `Kerf.Geometry.Line3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Line3D.Normal` | `PerpendicularThrough` |
| Member | `Kerf.Geometry.Line3D.Position` | `Axis` |
| Member | `Kerf.Geometry.Line3D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Line3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Line3D.WithPosition` | `WithAxis` |
| Member | `Kerf.Geometry.LineCurve2D.Location` | `Origin` |
| Member | `Kerf.Geometry.LineCurve2D.Position` | `Axis` |
| Member | `Kerf.Geometry.LineCurve2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.LineCurve2D.WithPosition` | `WithAxis` |
| Member | `Kerf.Geometry.LineCurve3D.Position` | `Axis` |
| Member | `Kerf.Geometry.LineCurve3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.LineCurve3D.WithPosition` | `WithAxis` |
| Member | `Kerf.Geometry.Matrix3x3.Powered` | `Power` |
| Member | `Kerf.Geometry.OffsetCurve2D.WithOffsetValue` | `WithOffset` |
| Member | `Kerf.Geometry.OffsetCurve3D.WithOffsetValue` | `WithOffset` |
| Member | `Kerf.Geometry.OffsetSurface.Surface` | `EquivalentSurface` |
| Member | `Kerf.Geometry.OffsetSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.OffsetSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.OffsetSurface.WithOffsetValue` | `WithOffset` |
| Member | `Kerf.Geometry.OrientedBox.Centre` | `Center` |
| Member | `Kerf.Geometry.OrientedBox.XAxis` | `XDirection` |
| Member | `Kerf.Geometry.OrientedBox.YAxis` | `YDirection` |
| Member | `Kerf.Geometry.OrientedBox.ZAxis` | `ZDirection` |
| Member | `Kerf.Geometry.Parabola2D.Axis` | `Frame` |
| Member | `Kerf.Geometry.Parabola2D.Focal` | `FocalLength` |
| Member | `Kerf.Geometry.Parabola2D.IsDirect` | `IsCounterclockwise` |
| Member | `Kerf.Geometry.Parabola2D.Location` | `Origin` |
| Member | `Kerf.Geometry.Parabola2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Parabola2D.WithAxis(in Frame2D)` | `WithFrame` |
| Member | `Kerf.Geometry.Parabola2D.WithFocal` | `WithFocalLength` |
| Member | `Kerf.Geometry.Parabola2D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Parabola3D.Focal` | `FocalLength` |
| Member | `Kerf.Geometry.Parabola3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Parabola3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.Parabola3D.Position` | `Frame` |
| Member | `Kerf.Geometry.Parabola3D.WithFocal` | `WithFocalLength` |
| Member | `Kerf.Geometry.Parabola3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Parabola3D.WithPosition` | `WithFrame` |
| Member | `Kerf.Geometry.ParabolaCurve2D.Focal` | `FocalLength` |
| Member | `Kerf.Geometry.ParabolaCurve2D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.ParabolaCurve2D.WithFocal` | `WithFocalLength` |
| Member | `Kerf.Geometry.ParabolaCurve3D.Focal` | `FocalLength` |
| Member | `Kerf.Geometry.ParabolaCurve3D.Parameter` | `SemiLatusRectum` |
| Member | `Kerf.Geometry.ParabolaCurve3D.WithFocal` | `WithFocalLength` |
| Member | `Kerf.Geometry.Plane3D.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.Plane3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Plane3D.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.Plane3D.SignedDistance` | `SignedDistanceTo` |
| Member | `Kerf.Geometry.Plane3D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Plane3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Plane3D.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.PlaneSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.PlaneSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Point2D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.Point3D.BaryCentered` | `WeightedAverage` |
| Member | `Kerf.Geometry.Point3D.SquareDistanceTo` | `DistanceSquaredTo` |
| Member | `Kerf.Geometry.RevolutionSurface.Location` | `Origin` |
| Member | `Kerf.Geometry.RevolutionSurface.ReferencePlane` | `ReferenceFrame` |
| Member | `Kerf.Geometry.RevolutionSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.RevolutionSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.RevolutionSurface.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Sphere3D.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.Sphere3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Sphere3D.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.Sphere3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Sphere3D.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.SphericalSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.SphericalSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Surface.DerivativeN` | `Derivative` |
| Member | `Kerf.Geometry.Surface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.Surface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DUUU` | `DerivativeUUU` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DUUV` | `DerivativeUUV` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DUU` | `DerivativeUU` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DUVV` | `DerivativeUVV` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DUV` | `DerivativeUV` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DU` | `DerivativeU` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DVVV` | `DerivativeVVV` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DVV` | `DerivativeVV` |
| Member | `Kerf.Geometry.SurfaceDerivatives.DV` | `DerivativeV` |
| Member | `Kerf.Geometry.Tangents2D.CirclesCentredAt` | `CirclesCenteredAt` |
| Member | `Kerf.Geometry.Tangents2D.CirclesCentredOn` | `CirclesCenteredOn` |
| Member | `Kerf.Geometry.Tolerances.Confusion` | `Linear` |
| Member | `Kerf.Geometry.ToroidalSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.ToroidalSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Torus3D.IsDirect` | `IsRightHanded` |
| Member | `Kerf.Geometry.Torus3D.Location` | `Origin` |
| Member | `Kerf.Geometry.Torus3D.Position` | `CoordinateSystem` |
| Member | `Kerf.Geometry.Torus3D.WithLocation` | `WithOrigin` |
| Member | `Kerf.Geometry.Torus3D.WithPosition` | `WithCoordinateSystem` |
| Member | `Kerf.Geometry.Transform2D.Powered` | `Power` |
| Member | `Kerf.Geometry.Transform2D.Transformation` | `ChangeOfCoordinates` |
| Member | `Kerf.Geometry.Transform2D.Values` | `FromValues` |
| Member | `Kerf.Geometry.Transform2D.WithTransformation` | `WithChangeOfCoordinates` |
| Member | `Kerf.Geometry.Transform3D.Displacement` | `MoveBetween` |
| Member | `Kerf.Geometry.Transform3D.GetEulerAngles` | `ToEulerAngles` |
| Member | `Kerf.Geometry.Transform3D.GetQuaternion` | `ToQuaternion` |
| Member | `Kerf.Geometry.Transform3D.Powered` | `Power` |
| Member | `Kerf.Geometry.Transform3D.Transformation` | `ChangeOfCoordinates` |
| Member | `Kerf.Geometry.Transform3D.Values` | `FromValues` |
| Member | `Kerf.Geometry.Transform3D.VectorialPart` | `LinearPart` |
| Member | `Kerf.Geometry.Transform3D.WithDisplacement` | `WithMoveBetween` |
| Member | `Kerf.Geometry.Transform3D.WithTransformation` | `WithChangeOfCoordinates` |
| Member | `Kerf.Geometry.TrimmedSurface.UIso` | `UIsoCurve` |
| Member | `Kerf.Geometry.TrimmedSurface.VIso` | `VIsoCurve` |
| Member | `Kerf.Geometry.Vector2D.CrossSquareMagnitude` | `CrossMagnitudeSquared` |
| Member | `Kerf.Geometry.Vector2D.Crossed` | `Cross` |
| Member | `Kerf.Geometry.Vector2D.GetNormal` | `Perpendicular` |
| Member | `Kerf.Geometry.Vector2D.LinearForm` | `LinearCombination` |
| Member | `Kerf.Geometry.Vector2D.SquareMagnitude` | `MagnitudeSquared` |
| Member | `Kerf.Geometry.Vector3D.AngleWithRef` | `SignedAngleTo` |
| Member | `Kerf.Geometry.Vector3D.CrossCrossed` | `CrossOfCross` |
| Member | `Kerf.Geometry.Vector3D.CrossSquareMagnitude` | `CrossMagnitudeSquared` |
| Member | `Kerf.Geometry.Vector3D.Crossed` | `Cross` |
| Member | `Kerf.Geometry.Vector3D.DotCross` | `ScalarTripleProduct` |
| Member | `Kerf.Geometry.Vector3D.LinearForm` | `LinearCombination` |
| Member | `Kerf.Geometry.Vector3D.SquareMagnitude` | `MagnitudeSquared` |
| Member | `Kerf.Healing.BSplineApproximationOptions.PreferDegree` | `LimitDegreeFirst` |
| Member | `Kerf.Healing.BSplineConversionOptions.Extrusions` | `ConvertExtrusions` |
| Member | `Kerf.Healing.BSplineConversionOptions.Offsets` | `ConvertOffsets` |
| Member | `Kerf.Healing.BSplineConversionOptions.Planes` | `ConvertPlanes` |
| Member | `Kerf.Healing.BSplineConversionOptions.Revolutions` | `ConvertRevolutions` |
| Member | `Kerf.Healing.FixOptions.FixSameParameter` | `FixEdgeCurveAgreement` |
| Member | `Kerf.Healing.FixOptions.Precision` | `Tolerance` |
| Member | `Kerf.Healing.HealingOperations.FreeBoundaries` | `OpenBoundaries` |
| Member | `Kerf.Healing.HealingOperations.Unify` | `Simplify` |
| Member | `Kerf.Healing.UnifyOptions.Edges` | `MergeEdges` |
| Member | `Kerf.Healing.UnifyOptions.Faces` | `MergeFaces` |
| Member | `Kerf.Healing.ValidationOptions.Geometry` | `CheckGeometry` |
| Member | `Kerf.Measurement.DistanceResult.Allowance` | `Uncertainty` |
| Member | `Kerf.Measurement.DistanceResult.IsInnerSolution` | `IsInside` |
| Member | `Kerf.Measurement.DistanceSolution.OnA` | `PointOnA` |
| Member | `Kerf.Measurement.DistanceSolution.OnB` | `PointOnB` |
| Member | `Kerf.Measurement.DistanceSolution.SupportA` | `FeatureKindA` |
| Member | `Kerf.Measurement.DistanceSolution.SupportB` | `FeatureKindB` |
| Member | `Kerf.Measurement.DistanceSolution.SupportShapeA` | `FeatureA` |
| Member | `Kerf.Measurement.DistanceSolution.SupportShapeB` | `FeatureB` |
| Member | `Kerf.Measurement.LineHit.State` | `Containment` |
| Member | `Kerf.Measurement.MassOptions.OnlyClosed` | `ClosedShellsOnly` |
| Member | `Kerf.Measurement.MassOptions.SkipShared` | `CountSharedSubShapesOnce` |
| Member | `Kerf.Measurement.MassProperties.CentreOfMass` | `CenterOfMass` |
| Member | `Kerf.Measurement.MassProperties.Error` | `EstimatedError` |
| Member | `Kerf.Measurement.MassProperties.PrincipalAxes` | `PrincipalAxes` |
| Member | `Kerf.Measurement.MeasureOperations.BoundingBox` | `Bounds` |
| Member | `Kerf.Measurement.MeasureOperations.CentreOfArea` | `CenterOfArea` |
| Member | `Kerf.Measurement.MeasureOperations.CheckedBoundingBox` | `CheckedBounds` |
| Member | `Kerf.Measurement.MeasureOperations.OrientedBox` | `OrientedBounds` |
| Member | `Kerf.Meshing.EdgePolyline.Points` | `Positions` |
| Member | `Kerf.Meshing.FaceMesh.GetNodes` | `ToNodeArray` |
| Member | `Kerf.Meshing.FaceMesh.GetSurfaceParameters` | `ToSurfaceParameterArray` |
| Member | `Kerf.Meshing.FaceMesh.GetTriangles` | `ToTriangleArray` |
| Member | `Kerf.Meshing.FaceMesh.Positions` | `NodePositions` |
| Member | `Kerf.Meshing.MeshOptions.InternalVertices` | `IncludeInternalVertices` |
| Member | `Kerf.Meshing.MeshOptions.Relative` | `IsRelative` |
| Member | `Kerf.Meshing.MeshParts.Rest` | `Remainder` |
| Member | `Kerf.Meshing.MeshSolid.RaisedFaces` | `FacesWithRaisedTolerance` |
| Member | `Kerf.Meshing.MeshSolidOptions.MemoryLimit` | `MaxMemoryBytes` |
| Member | `Kerf.Meshing.ShapeMesh.EdgePoints` | `EdgePositions` |
| Member | `Kerf.Meshing.ShapeMesh.GetPointTriangles` | `ToPointTriangleArray` |
| Member | `Kerf.Meshing.ShapeMesh.GetPoints` | `ToPointArray` |
| Member | `Kerf.Meshing.ShapeMesh.GetTriangles` | `ToTriangleArray` |
| Member | `Kerf.Meshing.ShapeMesh.NodePoints` | `NodePointIndices` |
| Member | `Kerf.Meshing.ShapeMesh.Points` | `PointPositions` |
| Member | `Kerf.Meshing.ShapeMesh.Positions` | `NodePositions` |
| Member | `Kerf.Meshing.TriangleMesh.Corners` | `Triangles` |
| Member | `Kerf.Meshing.TriangleMesh.GetPoint` | `PointAt` |
| Member | `Kerf.Meshing.TriangleMesh.Positions` | `PointPositions` |
| Member | `Kerf.Offsets.Offset2DOptions.Open` | `OneSided` |
| Member | `Kerf.Offsets.OffsetOperations.MitreNotStraight` | `MiterNotStraight` |
| Member | `Kerf.Offsets.OffsetOptions.Intersection` | `IntersectAllFaces` |
| Member | `Kerf.Topology.CompSolid.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.CompSolid.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.CompSolid.Explore` | `SubShapes` |
| Member | `Kerf.Topology.CompSolid.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.CompSolid.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.CompSolid.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.Compound.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Compound.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Compound.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Compound.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Compound.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Compound.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.Edge.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Edge.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Edge.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Edge.IsDegenerated` | `IsDegenerate` |
| Member | `Kerf.Topology.Edge.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Edge.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Edge.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.EdgeCurve.DerivativeN` | `Derivative` |
| Member | `Kerf.Topology.Face.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Face.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Face.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Face.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Face.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Face.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.FaceSurface.DerivativeN` | `Derivative` |
| Member | `Kerf.Topology.Placement.Powered` | `Power` |
| Member | `Kerf.Topology.Placement.Predivided` | `LeftDivided` |
| Member | `Kerf.Topology.Placement.Transformation` | `Transform` |
| Member | `Kerf.Topology.Shape.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Shape.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Shape.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Shape.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Shape.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Shape.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.ShapeGraph.All` | `OfType` |
| Member | `Kerf.Topology.ShapeGraph.Build` | `Of` |
| Member | `Kerf.Topology.Shell.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Shell.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Shell.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Shell.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Shell.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Shell.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.Solid.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Solid.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Solid.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Solid.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Solid.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Solid.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.SurfaceCurvature.Max` | `Maximum` |
| Member | `Kerf.Topology.SurfaceCurvature.Min` | `Minimum` |
| Member | `Kerf.Topology.Vertex.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Vertex.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Vertex.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Vertex.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Vertex.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Vertex.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.Wire.Complemented` | `WithComplementedOrientation` |
| Member | `Kerf.Topology.Wire.Composed` | `WithComposedOrientation` |
| Member | `Kerf.Topology.Wire.Explore` | `SubShapes` |
| Member | `Kerf.Topology.Wire.IsEqual` | `IsSameAndOriented` |
| Member | `Kerf.Topology.Wire.IsNull` | `IsDefault` |
| Member | `Kerf.Topology.Wire.IsPartner` | `SharesGeometryWith` |
| Member | `Kerf.Topology.WireCurve.DerivativeN` | `Derivative` |
| Enum member | `Kerf.Booleans.BooleanVolumeRule.Common` | `Intersect` |
| Enum member | `Kerf.Booleans.GlueMode.Off` | `None` |
| Enum member | `Kerf.Booleans.GlueMode.Shift` | `Partial` |
| Enum member | `Kerf.Drawing.LineKind.Sewn` | `Seam` |
| Enum member | `Kerf.Drawing.SvgUnit.Centimetre` | `Centimeter` |
| Enum member | `Kerf.Drawing.SvgUnit.Millimetre` | `Millimeter` |
| Enum member | `Kerf.Exchange.BrepCount.WalkSteps` | `TraversalSteps` |
| Enum member | `Kerf.Exchange.LengthUnit.Centimetre` | `Centimeter` |
| Enum member | `Kerf.Exchange.LengthUnit.Metre` | `Meter` |
| Enum member | `Kerf.Exchange.LengthUnit.Micrometre` | `Micrometer` |
| Enum member | `Kerf.Exchange.LengthUnit.Millimetre` | `Millimeter` |
| Enum member | `Kerf.Exchange.StepPrecision.Session` | (removed) |
| Enum member | `Kerf.Fillets.ChamferMode.Classic` | `ByDistances` |
| Enum member | `Kerf.Geometry.Tangency.Unqualified` | `Any` |
| Enum member | `Kerf.Topology.ShapeType.CompSolid` | `CompositeSolid` |
| Code property | `BoxFallbacks.Code` | `Kerf.Measurement.MeasurementDiagnostics.BoxFallback` |
| Code property | `ExchangeTree.EntitySkipped` | `Kerf.Exchange.ExchangeDiagnostics.EntitySkipped` |
| Code property | `ExchangeTree.ExternalReferences` | `Kerf.Exchange.ExchangeDiagnostics.ExternalReferencesNotRead` |
| Code property | `ExchangeTree.InvalidFace` | `Kerf.Exchange.ExchangeDiagnostics.InvalidFace` |
| Code property | `ExchangeTree.LimitExceeded` | `Kerf.Exchange.ExchangeDiagnostics.LimitExceeded` |
| Code property | `ExchangeTree.Malformed` | `Kerf.Exchange.ExchangeDiagnostics.Malformed` |
| Code property | `ExchangeTree.PartNotWritten` | `Kerf.Exchange.ExchangeDiagnostics.PartNotWritten` |
| Code property | `ExchangeTree.WriteFailed` | `Kerf.Exchange.ExchangeDiagnostics.WriteFailed` |
| Code property | `Extras.Malformed` | `Kerf.Exchange.ExchangeDiagnostics.Malformed` |
| Code property | `FailureDiagnostics.Fault` | `Kerf.DiagnosticCode.EngineFault` |
| Code property | `InexactFits.Code` | `Kerf.Geometry.GeometryDiagnostics.ConversionInexact` |
| Code property | `Kerf.Booleans.BooleanOperations.BuiltOtherWayRound` | `Kerf.Booleans.BooleanDiagnostics.RetriedWithInputsSwapped` |
| Code property | `Kerf.Booleans.BooleanOperations.BuiltWithCrossingsApart` | `Kerf.Booleans.BooleanDiagnostics.RetriedWithSeparateCrossingVertices` |
| Code property | `Kerf.Booleans.BooleanOperations.BuiltWithFuzzyValue` | `Kerf.Booleans.BooleanDiagnostics.RetriedWithFuzzyTolerance` |
| Code property | `Kerf.Booleans.BooleanOperations.BuiltWithSpheresTurned` | `Kerf.Booleans.BooleanDiagnostics.RetriedWithSpheresTurned` |
| Code property | `Kerf.Booleans.BooleanOperations.EmptyResult` | `Kerf.Booleans.BooleanDiagnostics.EmptyResult` |
| Code property | `Kerf.Booleans.BooleanOperations.Failed` | `Kerf.Booleans.BooleanDiagnostics.Failed` |
| Code property | `Kerf.Booleans.BooleanOperations.NotSimplified` | `Kerf.Booleans.BooleanDiagnostics.NotSimplified` |
| Code property | `Kerf.Booleans.BooleanOperations.ToleranceGrown` | `Kerf.Booleans.BooleanDiagnostics.ToleranceGrown` |
| Code property | `Kerf.Construction.Primitives.Failed` | `Kerf.Construction.ConstructionDiagnostics.Failed` |
| Code property | `Kerf.Construction.ShapeFactory.Curves3DIncomplete` | `Kerf.Construction.ConstructionDiagnostics.Curves3DIncomplete` |
| Code property | `Kerf.Construction.ShapeFactory.CurvesApart` | `Kerf.Construction.ConstructionDiagnostics.CurvesApart` |
| Code property | `Kerf.Construction.ShapeFactory.PieceTooShort` | `Kerf.Construction.ConstructionDiagnostics.PieceTooShort` |
| Code property | `Kerf.Construction.ShapeProjections.ProjectionEmpty` | `Kerf.Construction.ConstructionDiagnostics.ProjectionEmpty` |
| Code property | `Kerf.Construction.ShapeTransforms.TransformFailed` | `Kerf.Construction.ConstructionDiagnostics.TransformFailed` |
| Code property | `Kerf.Construction.Surfaces.FillFailed` | `Kerf.Construction.ConstructionDiagnostics.FillFailed` |
| Code property | `Kerf.Construction.Sweeps.HelixFailed` | `Kerf.Construction.ConstructionDiagnostics.HelixFailed` |
| Code property | `Kerf.Construction.Sweeps.HelixTolerance` | `Kerf.Construction.ConstructionDiagnostics.HelixToleranceExceeded` |
| Code property | `Kerf.Construction.Sweeps.LoftFolds` | `Kerf.Construction.ConstructionDiagnostics.LoftFolds` |
| Code property | `Kerf.Construction.Sweeps.LoftSectionsDiffer` | `Kerf.Construction.ConstructionDiagnostics.LoftSectionsDiffer` |
| Code property | `Kerf.Construction.Sweeps.NoVolume` | `Kerf.Construction.ConstructionDiagnostics.NoVolume` |
| Code property | `Kerf.Construction.Sweeps.NotSolid` | `Kerf.Construction.ConstructionDiagnostics.NotSolid` |
| Code property | `Kerf.Construction.Sweeps.SweepFailed` | `Kerf.Construction.ConstructionDiagnostics.SweepFailed` |
| Code property | `Kerf.Construction.Sweeps.SweepFolds` | `Kerf.Construction.ConstructionDiagnostics.SweepFolds` |
| Code property | `Kerf.Construction.Sweeps.SweepMissesSection` | `Kerf.Construction.ConstructionDiagnostics.SweepMissesSection` |
| Code property | `Kerf.Construction.Sweeps.SweptWithDiscrete` | `Kerf.Construction.ConstructionDiagnostics.SweptWithDiscrete` |
| Code property | `Kerf.Construction.Sweeps.SweptWithFrenet` | `Kerf.Construction.ConstructionDiagnostics.SweptWithFrenet` |
| Code property | `Kerf.DiagnosticCode.Cancelled` | `Kerf.DiagnosticCode.Canceled` |
| Code property | `Kerf.DiagnosticCode.DefaultResult` | `Kerf.DiagnosticCode.UninitializedResult` |
| Code property | `Kerf.Drawing.DrawingOperations.FacesNotMeshed` | `Kerf.Drawing.DrawingDiagnostics.FacesNotMeshed` |
| Code property | `Kerf.Drawing.DrawingOperations.ProjectionFailed` | `Kerf.Drawing.DrawingDiagnostics.ProjectionFailed` |
| Code property | `Kerf.Drawing.DrawingOperations.VisibilityWrong` | `Kerf.Drawing.DrawingDiagnostics.VisibilityWrong` |
| Code property | `Kerf.Drawing.Png.WriteFailed` | `Kerf.Drawing.DrawingDiagnostics.PngWriteFailed` |
| Code property | `Kerf.Drawing.Renderer.RenderFailed` | `Kerf.Drawing.DrawingDiagnostics.RenderFailed` |
| Code property | `Kerf.Drawing.Sheet.Overflow` | `Kerf.Drawing.DrawingDiagnostics.SheetOverflow` |
| Code property | `Kerf.Drawing.Svg.WriteFailed` | `Kerf.Drawing.DrawingDiagnostics.SvgWriteFailed` |
| Code property | `Kerf.Exchange.Brep.RootScaled` | `Kerf.Exchange.ExchangeDiagnostics.RootScaled` |
| Code property | `Kerf.Exchange.Gltf.ExtensionIgnored` | `Kerf.Exchange.ExchangeDiagnostics.ExtensionIgnored` |
| Code property | `Kerf.Exchange.Gltf.PrimitiveSkipped` | `Kerf.Exchange.ExchangeDiagnostics.PrimitiveSkipped` |
| Code property | `Kerf.Exchange.Step.EntitySkipped` | `Kerf.Exchange.ExchangeDiagnostics.EntitySkipped` |
| Code property | `Kerf.Exchange.Step.InvalidFace` | `Kerf.Exchange.ExchangeDiagnostics.InvalidFace` |
| Code property | `Kerf.Exchange.Step.NothingDone` | `Kerf.Exchange.ExchangeDiagnostics.NothingDone` |
| Code property | `Kerf.Exchange.Step.UnitMissing` | `Kerf.Exchange.ExchangeDiagnostics.UnitMissing` |
| Code property | `Kerf.Exchange.Step.UnitUnnamed` | `Kerf.Exchange.ExchangeDiagnostics.UnitUnnamed` |
| Code property | `Kerf.Exchange.Step.UnitsMixed` | `Kerf.Exchange.ExchangeDiagnostics.UnitsMixed` |
| Code property | `Kerf.Exchange.Stl.NotFinite` | `Kerf.Exchange.ExchangeDiagnostics.NotFinite` |
| Code property | `Kerf.Exchange.Stl.OutOfRange` | `Kerf.Exchange.ExchangeDiagnostics.OutOfRange` |
| Code property | `Kerf.Exchange.Stl.TrailingData` | `Kerf.Exchange.ExchangeDiagnostics.TrailingData` |
| Code property | `Kerf.Exchange.Stl.TrianglesDropped` | `Kerf.Exchange.ExchangeDiagnostics.TrianglesDropped` |
| Code property | `Kerf.Exchange.Stl.Unterminated` | `Kerf.Exchange.ExchangeDiagnostics.Unterminated` |
| Code property | `Kerf.Features.FeatureOperations.DraftFaceFailed` | `Kerf.Features.FeatureDiagnostics.DraftFaceFailed` |
| Code property | `Kerf.Features.FeatureOperations.Failed` | `Kerf.Features.FeatureDiagnostics.Failed` |
| Code property | `Kerf.Fillets.FilletOperations.ComputationError` | `Kerf.Fillets.FilletDiagnostics.SizeNotComputed` |
| Code property | `Kerf.Fillets.FilletOperations.Failed` | `Kerf.Fillets.FilletDiagnostics.Failed` |
| Code property | `Kerf.Fillets.FilletOperations.FaultInterrupted` | `Kerf.Fillets.FilletDiagnostics.InterruptedByFault` |
| Code property | `Kerf.Fillets.FilletOperations.LeavesSliver` | `Kerf.Fillets.FilletDiagnostics.LeavesSliver` |
| Code property | `Kerf.Fillets.FilletOperations.NotRounded` | `Kerf.Fillets.FilletDiagnostics.NotRounded` |
| Code property | `Kerf.Fillets.FilletOperations.ResultInvalid` | `Kerf.DiagnosticCode.InvalidResult` |
| Code property | `Kerf.Fillets.FilletOperations.SelfIntersecting` | `Kerf.Fillets.FilletDiagnostics.SelfIntersecting` |
| Code property | `Kerf.Fillets.FilletOperations.TangentEnd` | `Kerf.Fillets.FilletDiagnostics.TangentEnd` |
| Code property | `Kerf.Fillets.FilletOperations.TimeLimit` | `Kerf.Fillets.FilletDiagnostics.TimedOut` |
| Code property | `Kerf.Fillets.FilletOperations.TooLarge` | `Kerf.Fillets.FilletDiagnostics.TooLarge` |
| Code property | `Kerf.Fillets.FilletOperations.TooSmall` | `Kerf.Fillets.FilletDiagnostics.TooSmall` |
| Code property | `Kerf.Fonts.Font.LimitExceeded` | `Kerf.Fonts.FontDiagnostics.LimitExceeded` |
| Code property | `Kerf.Fonts.Font.Malformed` | `Kerf.Fonts.FontDiagnostics.Malformed` |
| Code property | `Kerf.Fonts.Font.Unsupported` | `Kerf.Fonts.FontDiagnostics.Unsupported` |
| Code property | `Kerf.Fonts.FontLibrary.Substituted` | `Kerf.Fonts.FontDiagnostics.Substituted` |
| Code property | `Kerf.Fonts.TextShapes.Empty` | `Kerf.Fonts.FontDiagnostics.TextEmpty` |
| Code property | `Kerf.Fonts.TextShapes.MissingGlyph` | `Kerf.Fonts.FontDiagnostics.MissingGlyph` |
| Code property | `Kerf.Geometry.GeometryOperations.ApproximationFailed` | `Kerf.Geometry.GeometryDiagnostics.ApproximationFailed` |
| Code property | `Kerf.Geometry.GeometryOperations.ConstructionFailed` | `Kerf.Geometry.GeometryDiagnostics.ConstructionFailed` |
| Code property | `Kerf.Geometry.GeometryOperations.ConversionFailed` | `Kerf.Geometry.GeometryDiagnostics.ConversionFailed` |
| Code property | `Kerf.Geometry.GeometryOperations.ConversionInexact` | `Kerf.Geometry.GeometryDiagnostics.ConversionInexact` |
| Code property | `Kerf.Geometry.GeometryOperations.InterpolationFailed` | `Kerf.Geometry.GeometryDiagnostics.InterpolationFailed` |
| Code property | `Kerf.Geometry.GeometryOperations.IntersectionFailed` | `Kerf.Geometry.GeometryDiagnostics.IntersectionFailed` |
| Code property | `Kerf.Geometry.GeometryOperations.NotConnected` | `Kerf.Geometry.GeometryDiagnostics.NotConnected` |
| Code property | `Kerf.Geometry.ShapeBox.MeasuredCode` | `Kerf.Measurement.MeasurementDiagnostics.BoxMeasured` |
| Code property | `Kerf.Geometry.ShapeBox.UnknownCode` | `Kerf.Measurement.MeasurementDiagnostics.BoxUnknown` |
| Code property | `Kerf.Geometry.Tangents2D.TangentsFailed` | `Kerf.Geometry.GeometryDiagnostics.TangentsFailed` |
| Code property | `Kerf.Healing.HealingOperations.ConversionFailed` | `Kerf.Healing.HealingDiagnostics.ConversionFailed` |
| Code property | `Kerf.Healing.HealingOperations.FixFailed` | `Kerf.Healing.HealingDiagnostics.FixFailed` |
| Code property | `Kerf.Healing.HealingOperations.NotAClosedShell` | `Kerf.Healing.HealingDiagnostics.ShellNotClosed` |
| Code property | `Kerf.Healing.HealingOperations.SewingFailed` | `Kerf.Healing.HealingDiagnostics.SewingFailed` |
| Code property | `Kerf.Healing.HealingOperations.UnifyFailed` | `Kerf.Healing.HealingDiagnostics.SimplifyFailed` |
| Code property | `Kerf.Measurement.MeasureOperations.BoxFallback` | `Kerf.Measurement.MeasurementDiagnostics.BoxFallback` |
| Code property | `Kerf.Measurement.MeasureOperations.BoxMeasured` | `Kerf.Measurement.MeasurementDiagnostics.BoxMeasured` |
| Code property | `Kerf.Measurement.MeasureOperations.BoxUnknown` | `Kerf.Measurement.MeasurementDiagnostics.BoxUnknown` |
| Code property | `Kerf.Measurement.MeasureOperations.ClassificationUnknown` | `Kerf.Measurement.MeasurementDiagnostics.ClassificationUnknown` |
| Code property | `Kerf.Measurement.MeasureOperations.DistanceFailed` | `Kerf.Measurement.MeasurementDiagnostics.DistanceFailed` |
| Code property | `Kerf.Measurement.MeasureOperations.DistanceUnproven` | `Kerf.Measurement.MeasurementDiagnostics.DistanceUnproven` |
| Code property | `Kerf.Measurement.MeasureOperations.LengthPastEnd` | `Kerf.Measurement.MeasurementDiagnostics.LengthPastEnd` |
| Code property | `Kerf.Measurement.MeasureOperations.Unconfirmed` | `Kerf.Measurement.MeasurementDiagnostics.AccuracyUnconfirmed` |
| Code property | `Kerf.Meshing.MeshParts.Mixed` | `Kerf.Meshing.MeshDiagnostics.MixedWithFaces` |
| Code property | `Kerf.Meshing.Mesher.DeflectionEstimated` | `Kerf.Meshing.MeshDiagnostics.DeflectionEstimated` |
| Code property | `Kerf.Meshing.Mesher.DeflectionExceeded` | `Kerf.Meshing.MeshDiagnostics.DeflectionExceeded` |
| Code property | `Kerf.Meshing.Mesher.DeflectionUnknown` | `Kerf.Meshing.MeshDiagnostics.DeflectionUnknown` |
| Code property | `Kerf.Meshing.Mesher.FacesNotMeshed` | `Kerf.Meshing.MeshDiagnostics.FacesNotMeshed` |
| Code property | `Kerf.Meshing.Mesher.FacesRefused` | `Kerf.Meshing.MeshDiagnostics.FacesRefused` |
| Code property | `Kerf.Meshing.Mesher.MeshFailed` | `Kerf.Meshing.MeshDiagnostics.Failed` |
| Code property | `Kerf.Meshing.Mesher.PointsUnshared` | `Kerf.Meshing.MeshDiagnostics.PointsUnshared` |
| Code property | `Kerf.Meshing.Mesher.TooLarge` | `Kerf.Meshing.MeshDiagnostics.TooLarge` |
| Code property | `Kerf.Meshing.TriangleMesh.Malformed` | `Kerf.Exchange.ExchangeDiagnostics.Malformed` |
| Code property | `Kerf.Meshing.TriangleMesh.NotFinite` | `Kerf.Exchange.ExchangeDiagnostics.NotFinite` |
| Code property | `Kerf.Meshing.TriangleMesh.OutOfRange` | `Kerf.Exchange.ExchangeDiagnostics.OutOfRange` |
| Code property | `Kerf.Meshing.TriangleMesh.TrianglesDropped` | `Kerf.Exchange.ExchangeDiagnostics.TrianglesDropped` |
| Code property | `Kerf.Offsets.OffsetOperations.Approximate` | `Kerf.Offsets.OffsetDiagnostics.Approximated` |
| Code property | `Kerf.Offsets.OffsetOperations.ConeApex` | `Kerf.Offsets.OffsetDiagnostics.ConeApex` |
| Code property | `Kerf.Offsets.OffsetOperations.FaceLeftOut` | `Kerf.Offsets.OffsetDiagnostics.FaceLeftOut` |
| Code property | `Kerf.Offsets.OffsetOperations.FacesMeet` | `Kerf.Offsets.OffsetDiagnostics.FacesMeet` |
| Code property | `Kerf.Offsets.OffsetOperations.Failed` | `Kerf.Offsets.OffsetDiagnostics.Failed` |
| Code property | `Kerf.Offsets.OffsetOperations.JoinChanged` | `Kerf.Offsets.OffsetDiagnostics.JoinChanged` |
| Code property | `Kerf.Offsets.OffsetOperations.JoinRefused` | `Kerf.Offsets.OffsetDiagnostics.JoinRefused` |
| Code property | `Kerf.Offsets.OffsetOperations.MitreNotStraight` | `Kerf.Offsets.OffsetDiagnostics.MiterNotStraight` |
| Code property | `Kerf.Offsets.OffsetOperations.ShellOpen` | `Kerf.Offsets.OffsetDiagnostics.ShellOpen` |
| Code property | `Kerf.Offsets.OffsetOperations.TooLarge` | `Kerf.Offsets.OffsetDiagnostics.TooLarge` |
| Code property | `Kerf.Offsets.OffsetOperations.Unverified` | `Kerf.Offsets.OffsetDiagnostics.Unverified` |
| Code property | `LengthPastEndException.Code` | `Kerf.Measurement.MeasurementDiagnostics.LengthPastEnd` |
| Code property | `MeshAnalysis.NotFinite` | `Kerf.Exchange.ExchangeDiagnostics.NotFinite` |
| Code property | `MeshAnalysis.OutOfRange` | `Kerf.Exchange.ExchangeDiagnostics.OutOfRange` |
| Code property | `OperationDiagnostics.BooleanFailed` | `Kerf.Booleans.BooleanDiagnostics.Failed` |
| Code property | `WireFillet.DisconnectedWire` | `Kerf.Construction.ConstructionDiagnostics.WireNotConnected` |
| Code property | `WireFillet.Fault` | `Kerf.DiagnosticCode.EngineFault` |
| Code string | `boolean.crossings-apart` | `boolean.retried-with-separate-crossing-vertices` |
| Code string | `boolean.fuzzy-value` | `boolean.retried-with-fuzzy-tolerance` |
| Code string | `boolean.other-way-round` | `boolean.retried-with-inputs-swapped` |
| Code string | `boolean.spheres-turned` | `boolean.retried-with-spheres-turned` |
| Code string | `construction.disconnected-wire` | `construction.wire-not-connected` |
| Code string | `construction.helix-tolerance` | `construction.helix-tolerance-exceeded` |
| Code string | `draft.face-failed` | `feature.draft-face-failed` |
| Code string | `drawing.failed` | `drawing.projection-failed` |
| Code string | `engine.fault` | `kerf.engine-fault` |
| Code string | `exchange.external-references` | `exchange.external-references-not-read` |
| Code string | `fillet.computation-error` | `fillet.size-not-computed` |
| Code string | `fillet.connexion-error` | `fillet.connection-error` |
| Code string | `fillet.interrupted` | `fillet.interrupted-by-fault` |
| Code string | `fillet.time-limit` | `fillet.timed-out` |
| Code string | `healing.not-a-closed-shell` | `healing.shell-not-closed` |
| Code string | `healing.unify-failed` | `healing.simplify-failed` |
| Code string | `input.invalid` | `kerf.invalid-input` |
| Code string | `measurement.unconfirmed` | `measurement.accuracy-unconfirmed` |
| Code string | `mesh.mixed` | `mesh.mixed-with-faces` |
| Code string | `meshing.deflection-estimated` | `mesh.deflection-estimated` |
| Code string | `meshing.deflection-exceeded` | `mesh.deflection-exceeded` |
| Code string | `meshing.deflection-unknown` | `mesh.deflection-unknown` |
| Code string | `meshing.faces-not-meshed` | `mesh.faces-not-meshed` |
| Code string | `meshing.faces-refused` | `mesh.faces-refused` |
| Code string | `meshing.failed` | `mesh.failed` |
| Code string | `meshing.points-unshared` | `mesh.points-unshared` |
| Code string | `meshing.too-large` | `mesh.too-large` |
| Code string | `numerics.not-converged` | `kerf.not-converged` |
| Code string | `offset.approximate` | `offset.approximated` |
| Code string | `offset.mitre-not-straight` | `offset.miter-not-straight` |
| Code string | `operation.cancelled` | `kerf.canceled` |
| Code string | `png.write-failed` | `drawing.png-write-failed` |
| Code string | `render.failed` | `drawing.render-failed` |
| Code string | `result.default` | `kerf.uninitialized-result` |
| Code string | `result.invalid` | `kerf.invalid-result` |
| Code string | `svg.write-failed` | `drawing.svg-write-failed` |
| Code string | `text.empty` | `font.text-empty` |
| Code string | `text.missing-glyph` | `font.missing-glyph` |
| Removed | `Kerf.Fillets.FilletOperations.ChamferLimit` | `Kerf.Fillets.FilletOperations.ChamferDistanceBound(…).Value?.Value` |
| Removed | `Kerf.Fillets.FilletOperations.FilletLimit` | `Kerf.Fillets.FilletOperations.FilletRadiusBound(…).Value?.Value` |
| Removed | `Kerf.Geometry.Circle2D.Axis` | `Kerf.Geometry.Circle2D.Frame (was Position)` |
| Removed | `Kerf.Geometry.Matrix3x3.WithIdentity` | `Kerf.Geometry.Matrix3x3.Identity` |
| Removed | `Kerf.Measurement.MeasureOperations.MassProperties` | `Kerf.Measurement.MeasureOperations.Measure` |
| Internal | `Kerf.Engine.Foundation.Transient` | internal |
| New code property | `"boolean.passed"` built inline | `Kerf.Booleans.BooleanDiagnostics.Passed` |
| New code property | `"construction.curve-projection-failed"` built inline | `Kerf.Construction.ConstructionDiagnostics.CurveProjectionFailed` |
| New code property | `"construction.degenerate-polygon"` built inline | `Kerf.Construction.ConstructionDiagnostics.DegeneratePolygon` |
| New code property | `"construction.different-points-on-closed-curve"` built inline | `Kerf.Construction.ConstructionDiagnostics.DifferentPointsOnClosedCurve` |
| New code property | `"construction.disconnected-shell"` built inline | `Kerf.Construction.ConstructionDiagnostics.DisconnectedShell` |
| New code property | `"construction.empty-shell"` built inline | `Kerf.Construction.ConstructionDiagnostics.EmptyShell` |
| New code property | `"construction.empty-wire"` built inline | `Kerf.Construction.ConstructionDiagnostics.EmptyWire` |
| New code property | `"construction.impossible-contact"` built inline | `Kerf.Construction.ConstructionDiagnostics.ImpossibleContact` |
| New code property | `"construction.line-through-identical-points"` built inline | `Kerf.Construction.ConstructionDiagnostics.LineThroughIdenticalPoints` |
| New code property | `"construction.loft-failed"` built inline | `Kerf.Construction.ConstructionDiagnostics.LoftFailed` |
| New code property | `"construction.loft-not-done"` built inline | `Kerf.Construction.ConstructionDiagnostics.LoftNotDone` |
| New code property | `"construction.loft-null-curve"` built inline | `Kerf.Construction.ConstructionDiagnostics.LoftNullCurve` |
| New code property | `"construction.loft-sections-inconsistent"` built inline | `Kerf.Construction.ConstructionDiagnostics.LoftSectionsInconsistent` |
| New code property | `"construction.loft-wrong-usage"` built inline | `Kerf.Construction.ConstructionDiagnostics.LoftWrongUsage` |
| New code property | `"construction.no-face"` built inline | `Kerf.Construction.ConstructionDiagnostics.NoFace` |
| New code property | `"construction.non-manifold-wire"` built inline | `Kerf.Construction.ConstructionDiagnostics.NonManifoldWire` |
| New code property | `"construction.not-planar"` built inline | `Kerf.Construction.ConstructionDiagnostics.NotPlanar` |
| New code property | `"construction.parameter-out-of-range"` built inline | `Kerf.Construction.ConstructionDiagnostics.ParameterOutOfRange` |
| New code property | `"construction.parameters-out-of-range"` built inline | `Kerf.Construction.ConstructionDiagnostics.ParametersOutOfRange` |
| New code property | `"construction.pipe-not-done"` built inline | `Kerf.Construction.ConstructionDiagnostics.PipeNotDone` |
| New code property | `"construction.plane-not-intersecting-guide"` built inline | `Kerf.Construction.ConstructionDiagnostics.PlaneNotIntersectingGuide` |
| New code property | `"construction.point-and-parameter-differ"` built inline | `Kerf.Construction.ConstructionDiagnostics.PointAndParameterDiffer` |
| New code property | `"construction.point-projection-failed"` built inline | `Kerf.Construction.ConstructionDiagnostics.PointProjectionFailed` |
| New code property | `"construction.point-with-infinite-parameter"` built inline | `Kerf.Construction.ConstructionDiagnostics.PointWithInfiniteParameter` |
| New code property | `"construction.shell-parameters-out-of-range"` built inline | `Kerf.Construction.ConstructionDiagnostics.ShellParametersOutOfRange` |
| New code property | `"exchange.failed"` built inline | `Kerf.Exchange.ExchangeDiagnostics.Failed` |
| New code property | `"exchange.invalid-data"` built inline | `Kerf.Exchange.ExchangeDiagnostics.InvalidData` |
| New code property | `"exchange.nothing-done"` built inline | `Kerf.Exchange.ExchangeDiagnostics.NothingDone` |
| New code property | `"exchange.stopped"` built inline | `Kerf.Exchange.ExchangeDiagnostics.Stopped` |
| New code property | `"fillet.connexion-error"` built inline | `Kerf.Fillets.FilletDiagnostics.ConnectionError` |
| New code property | `"fillet.no-face"` built from a 2D status | `Kerf.Fillets.FilletDiagnostics.NoFace` |
| New code property | `"fillet.not-authorized"` built from a 2D status, now `"fillet.unsupported-edge"` | `Kerf.Fillets.FilletDiagnostics.UnsupportedEdge` |
| New code property | `"fillet.not-planar"` built from a 2D status | `Kerf.Fillets.FilletDiagnostics.NotPlanar` |
| New code property | `"fillet.tangency-error"` built from a 2D status | `Kerf.Fillets.FilletDiagnostics.TangencyError` |
| New code property | `"fillet.creased"` built inline | `Kerf.Fillets.FilletDiagnostics.Creased` |
| New code property | `"fillet.no-starting-solution"` built inline | `Kerf.Fillets.FilletDiagnostics.NoStartingSolution` |
| New code property | `"fillet.radius-changes-at-a-corner"` built inline | `Kerf.Fillets.FilletDiagnostics.RadiusChangesAtACorner` |
| New code property | `"fillet.twisted-surface"` built inline | `Kerf.Fillets.FilletDiagnostics.TwistedSurface` |
| New code property | `"fillet.walking-failed"` built inline | `Kerf.Fillets.FilletDiagnostics.WalkingFailed` |
| New code property | `"geometry.curve-in-surface"` built inline | `Kerf.Geometry.GeometryDiagnostics.CurveInSurface` |
| New code property | `"geometry.curves-overlap"` built inline | `Kerf.Geometry.GeometryDiagnostics.CurvesOverlap` |
| New code property | `"offset.bad-normals"` built inline | `Kerf.Offsets.OffsetDiagnostics.BadNormals` |
| New code property | `"offset.c0-geometry"` built inline | `Kerf.Offsets.OffsetDiagnostics.C0Geometry` |
| New code property | `"offset.cannot-extend-edge"` built inline | `Kerf.Offsets.OffsetDiagnostics.CannotExtendEdge` |
| New code property | `"offset.cannot-fuse-vertices"` built inline | `Kerf.Offsets.OffsetDiagnostics.CannotFuseVertices` |
| New code property | `"offset.cannot-trim-edges"` built inline | `Kerf.Offsets.OffsetDiagnostics.CannotTrimEdges` |
| New code property | `"offset.computation-failed"` built inline | `Kerf.Offsets.OffsetDiagnostics.ComputationFailed` |
| New code property | `"offset.invalid-shell-count"` built inline | `Kerf.Offsets.OffsetDiagnostics.InvalidShellCount` |
| New code property | `"offset.mixed-connectivity"` built inline | `Kerf.Offsets.OffsetDiagnostics.MixedConnectivity` |
| New code property | `"offset.non-closed-shell"` built inline | `Kerf.Offsets.OffsetDiagnostics.NonClosedShell` |
| New code property | `"offset.not-connected-shell"` built inline | `Kerf.Offsets.OffsetDiagnostics.NotConnectedShell` |
| New code property | `"offset.not-planar"` built inline | `Kerf.Offsets.OffsetDiagnostics.NotPlanar` |
| New code property | `"offset.null-input"` built inline | `Kerf.Offsets.OffsetDiagnostics.NullInput` |
| New code property | `"offset.null-offset"` built inline | `Kerf.Offsets.OffsetDiagnostics.NullOffset` |
| New code property | `"offset.user-break"` built inline | `Kerf.Offsets.OffsetDiagnostics.UserBreak` |
| New code property | `"offset.wall-face-failed"` built inline | `Kerf.Offsets.OffsetDiagnostics.WallFaceFailed` |

### Every public angle is an `Angle` (unit ANG)

**`Kerf.Geometry.Angle`** is new: an angle held as the number it was made from, with its unit (decision 3011). It is
made only by `Angle.FromDegrees(d)` and `Angle.FromRadians(r)`, and read only by `.Degrees` and `.Radians`; there is no
conversion to or from a number. It reads back exactly in the unit it was made in, equality and order go by radians, and
`ToString()` prints its own unit ("30°", "0.5 rad"). `Zero`, `RightAngle`, `HalfTurn` and `FullTurn`; `+`, `-`, `*`,
`/` (a result that isn't finite throws); `Wrapped()` and `WrappedSigned()`. `Zero` (and `default(Angle)`) is a
zero with no unit, which takes the unit of what it is added to or subtracted from, so `Zero + Angle.FromDegrees(30)` is
exactly 30°; it prints "0".

**Every public angle in the kernel is an `Angle`**, so a number can't be read in the wrong unit (decision 3012). Every
old call fails to compile rather than run with a wrong number: write `Angle.FromRadians(r)` where a radian number went,
and read `.Radians` where one came back. The numbers the kernel computes with are the same, to the bit:

- rotations: `Rotated(axis, angle)` on every point, vector, direction, axis, frame, coordinate system, conic, surface
  and `Geometry2D`/`Geometry3D`; `Transform3D.Rotation`/`WithRotation`, `Transform2D.Rotation`/`WithRotation`, the
  Euler form `Transform3D.Rotation(sequence, α, β, γ)`;
- measured angles: `AngleTo` on vectors, directions, axes, frames, coordinate systems and lines, `SignedAngleTo`
  (vectors and directions), `Transform2D.RotationAngle`, `ToEulerAngles` (a tuple of `Angle`), `Cone3D.SemiAngle` and
  `ConicalSurface.SemiAngle` (with their constructors and `WithSemiAngle`);
- angular tolerances: `IsParallel`, `IsNormal`, `IsOpposite`, `IsNear` (the directions' `IsEqual` until NEAR),
  `IsCoaxial`, `IsCoplanar`, `Plane3D.Contains`, `EdgeCurve.ContinuityWith`, `Tangents2D.Lines`/`LinesAtAngle` (null for
  `Tolerances.Angular`), `Tolerances.Angular` itself, `FilletTolerances.Angular`, `FilletOptions.AngularTolerance`,
  `FillOptions.AngularTolerance`, `SimplifyOptions.AngularTolerance`;
- the mesh and the writers: `MeshOptions.AngularDeflection` and the `AngularDeflection` of `StlWriteOptions`,
  `ThreeMfWriteOptions`, `GltfWriteOptions` (`Angle?`, null for the caller's default, as R1 made them) and
  `ObjWriteOptions` (`Angle`);
- construction: `Primitives.Cone`/`Cylinder`'s `sweepAngle` and `Revolve`'s `angle` (`Angle?`, null for a full turn),
  `SphereOptions` and `TorusOptions`, `ShapeFactory.Arc` and `GeometryOperations.Arc`'s start and end, `Draft` (and its
  `(Face, Angle)` pairs), `ExtrudeUntil`'s taper, `EdgeChamfer.Angle`;
- held in degrees, as before: `Font.ItalicAngle`, `TextOptions.Slant`, `NoteStyle.Rotation` and
  `RenderOptions.FeatureAngle` (`.Degrees` reads the number given).

| Kind | Old | New |
|---|---|---|
| Type | — | `Kerf.Geometry.Angle` |
| Member | `Kerf.Geometry.Tolerances.Angular` (`const double`) | `Tolerances.Angular` (`static Angle`) |
| Retype | every member above, a `double` of radians (or degrees, the last four) | the same member, an `Angle` |

The full list is `docs/name-map/renames/0.11.0.tsv` (`retype` rows); the call sites were rewritten by
`kerf-rename wrap-angles` with `docs/name-map/renames/0.11.0-angles.tsv`, which a program using Kerf can run too.

### The typed shapes keep their type when moved (unit D3)

`Face.Moved(p)`, `Located(p)`, `Oriented(o)` and `WithComplementedOrientation()` return a `Face` (and so for `Vertex`,
`Edge`, `Wire`, `Shell`, `Solid`, `CompositeSolid` and `Compound`), as `Reversed()` already did; they returned `Shape`
(decision 3042). A cast written for them (`(Face)face.Moved(p)`) is redundant, and `kerf-rename strip-casts` removes it;
`var m = face.Moved(p)` is a `Face` now.

The kernel's construction calls are the public routes of the modeling layer's deleted topology factories (decision
3039): `ShapeFactory.Line`, `VertexAt`, `Circle`, `FromCurve`, `FromEdgesInAnyOrder`, `Polygon`, `FromWire`,
`FromSurface`, `FromPlane`, `Primitives.Box`/`Cylinder`/`Cone`/`Sphere`/`Torus`/`Wedge`, and `Sweeps`.

New public routes (decision 3045): `ShapeFactory.FromWires(…, fix: true)` and `FromWire(…, fix: true)` fix the wires and
the face as Kerf.Modeling makes its faces, which a face with holes needs; `ShapeFactory.Arc` takes `counterclockwise` and
has overloads for `Ellipse3D`, `Hyperbola3D` and `Parabola3D`, each the edge of `TrimmedCurve3D.Arc` with the same arguments
(so `counterclockwise: false` means there what it means for the curve: the arc from start to end, reversed); `Ellipse3D.FromRadii(frame, xRadius, yRadius)` takes its
radii in either order. `ShapeFactory.FromEdgesInAnyOrder`'s `construction.wire-not-connected` carries the edges.

### One `Bounds`; `Diagnostic.Whose`; `Diagnostic.Count` (unit ERR)

- **`Diagnostic.Count`**: how many times a warning was met, 1 unless Kerf.Modeling merged alike warnings one step met
  (the same severity, code, words, ids and values); compared by `Equals`, and said by `ToString` ("(3 times)").

- **Breaking: `MeasureOperations.Bounds` (`shape.Bounds()`) gives the box as far as it is known, and fails where none
  is** (decision 3036): known, the box to the bit; measured from a fine mesh, the box with `measurement.box-measured`;
  only an enclosure, the enclosure with `measurement.box-fallback`; not known (a face on a whole plane, a spline past a
  zero of its weight, a fit kept past its tolerance, a curve whose geometry won't load), a failure,
  `measurement.box-unknown`, saying why. It gave the whole space (±1e100) where the box wasn't known. Kerf.Modeling's
  `Bounds` forwards to it: one method for one concept. `CheckedBounds` gives a box whose geometry won't load as unknown,
  where it threw. Where a face's box fell back, `Bounds` now meshes it to measure the box, as Kerf.Modeling's did (a
  fraction of a second a face, up to seconds for one whose mesh is then refused), so it can take that long and can be
  canceled by the ambient cancellation (`Cancellation.Use`): it then throws `OperationCanceledException`, which it never
  did. It no longer runs inside the kernel's expected-failure wrapper.
- **Breaking: `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug` are gone**
  (decision 3035, decision 2830's second half). **`Diagnostic.Whose(exception)`** is the one way to ask whose an
  exception is: `Whose.Refusal` (Kerf.Modeling's `ModelingException`, by its exact type, thrown where a result couldn't
  be returned, not `kerf.engine-fault`; a type of another assembly deriving from `ResultFailureException` is not Kerf's), `Whose.Bug` (a fault Kerf met and said, an exception it marked as its own, or one of its own
  failures let out of a public member) or `Whose.NotKerfs` (everything else: an argument exception, the caller's broken
  precondition, a callback's exception, cancellation).
  An exception .NET wraps round another (`TargetInvocationException`, an `AggregateException` of one) is read as what
  it wraps; an aggregate of several is Kerf's bug if any of them is, else not Kerf's if any isn't, else a refusal.

### Small follow-ups (unit FOLLOWUPS)

- **`Wire.FromEdges`' failure reads better** (`construction.wire-not-connected`): a closed edge that meets the wire
  nowhere has its one end said once ("both its ends, at (25, 0, 0), are 18 from …"), where it gave the same point and
  distance twice, and three or more open ends are listed "A, B and C", not "A and B and C".
- **`FilletRadiusBound` beside a trimmed wall is 3 to 11 times faster** (decision
  3052), with the same limits and verdicts bit for bit: a torus cut 2° off square, 4.2 s to 0.41 s; an S-shaped wall of
  revolution cut at 5°, 4.1 s to 0.41 s.

### One name for a tolerant comparison (unit NEAR)

- **Breaking: `Point3D`, `Point2D`, `Direction3D` and `Direction2D` `.IsEqual(other, tolerance)` are
  `IsNear(other, tolerance)`** (decision 3098), the same tests, now refusing a negative or NaN tolerance
  (`ArgumentOutOfRangeException`); a direction's tolerance is an `Angle`. The vectors' `IsEqual(other, linear, angle)`
  (OCCT's lengths-and-directions test) goes: `Vector3D` and `Vector2D` `.IsNear(other, tolerance)` is the length of the
  difference. `==` stays exact. Kerf.Modeling's `IsNear(other)` is the default form of each.

### Named products, a rotation between directions, deterministic defaults (unit OPS-B)

- **Breaking: two vectors or directions no longer multiply with `*` or `^`** (decision 3114). `v1 * v2` is
  `v1.Dot(v2)` and `v1 ^ v2` is `v1.Cross(v2)`, on `Vector2D`, `Vector3D`, `Direction2D` and `Direction3D`; scaling by a
  number (`v * 2`) and `Transform3D * v` are unchanged. Every result is the same to the bit.
- **Breaking: a chamfer has no time limit by default** (decision 3116). `ChamferOptions.Timeout` was 20 s and is now
  `Timeout.InfiniteTimeSpan`, so a chamfer's result no longer depends on how busy the machine is. What bounds it now is
  the caller's cancellation: the `cancellationToken` of the kernel's `Chamfer`, or for Kerf.Modeling's `Chamfer`,
  `Operations.Chamfer` and `FindMaximumChamferDistance`, which take no token, a `Kerf.Cancellation.Use(token)` scope
  around the call. To keep the old limit, set `Timeout = TimeSpan.FromSeconds(20)` where the options are given.
  `fillet.timed-out` and the refusals are unchanged.
- **Breaking: STEP files have a fixed time stamp by default** (decision 3117). `StepWriteOptions.Timestamp` is a
  non-null `string`, by default `StepWriteOptions.FixedTimestamp` (`"2000-01-01T00:00:00"`), so a shape written twice is
  the same bytes. It was null for the time of writing; to write that, set
  `Timestamp = DateTime.UtcNow.ToString("s", CultureInfo.InvariantCulture)`. Setting it to null throws
  `ArgumentNullException`.
- **New: the rotation from one direction to another** (decision 3115). `Transform3D.Rotation(from, to)` and
  `Placement.Rotation(from, to)` are the shortest arc that turns `from` onto `to`, to about an ulp at every angle: the
  worst `|R·from − to|` measured is 9.0e-16, down to directions whose sum is subnormal (OCCT's quaternion loses up to
  2e-8 near opposite). Exactly opposite directions turn half a turn about OCCT's axis (`from × X` when `from.Z² > from.X²`, else
  `from × Z`); `Transform3D.Rotation(from, to, aboutIfOpposite)` names the axis for that case and refuses one parallel
  to `from`; all three refuse a `default(Direction3D)`.

### One set of frames: the placement a script writes (unit R2)

Kerf.Modeling's `Location`, `Plane`, `Axis` and `RotationOrder` merge into the kernel's `Placement`, `Frame3D`, `Axis3D`
and `EulerSequence`; the kernel gains what a script needs from them (decision 3053).

- **`Placement`'s factories:** `Placement.Identity`, `Translation(x, y, z)` (and of a `Vector3D`), `Rotation(x, y, z,
  sequence)` (Euler angles, by default intrinsic XYZ) and `Rotation(Axis3D, Angle)`, `At(origin[, x, y, z, sequence])`,
  `FromFrame(Frame3D)` and `FromTransform(Transform3D)`; with `using static Kerf.Topology.Placement;` a script writes
  `Translation(0, 0, 7) * part`. Each is a new datum, so shapes moved by one placement are the same shape (`IsSame`).
- **`Placement`'s members:** `Origin`, `Frame` (the world frame placed), `WithOrigin`, `ToEulerAngles(sequence)` (three
  `Angle`s), `WithEulerAngles` and `Mirrored(Frame3D)` (a mirrored placement, kept right-handed).
- **`EulerSequence` lists the intrinsic sequences first:** `default(EulerSequence)` is `IntrinsicXYZ`, as every sequence
  parameter defaults to; it was `EulerAngles`, that is ZXZ (decision 3054). The aliases `EulerAngles` and `YawPitchRoll`
  go: write `IntrinsicZXZ` and `IntrinsicZYX`. The members' numbers aren't OCCT's: convert by name. A number that is no
  sequence is refused where it was read as ZXZ.
- **Frame presets:** `Frame3D.XY`, `YZ`, `ZX`, `XZ`, `YX`, `ZY`, `Back`, `Left`, `Bottom` and `Isometric`, each one name
  for one frame (decision 3055). `Frame3D.World` goes: write `Frame3D.XY`. Their components are exact, +0 for a zero.
- `Axis3D`, `Frame3D` and `Placement` are `IGeometry` (decision 3056). `==` on them stays exact.
- **`Placement`'s `==` and hash compare what it does to a point, however it was built** (decision 3063): the identity, a
  zero translation and a zero rotation are equal and hash alike (they weren't all equal, and equal ones hashed apart, so a
  `HashSet<Placement>` could hold the identity twice). Still exact, and still not the same datum (`IsSame`).
- **A BRep reference without its location is refused** (decision 3062): text data ending after a shape's orientation and
  index, before its location, read the shape at the identity, misplacing it where its location wasn't; it is a format
  error now.

## 0.10.0

0.10.0 is mostly about right answers. Many results that came back as a success while wrong are now right, or fail
with a code saying why, and many new warnings say where a figure is only approximate. A program that took every
success as right should read the new codes and warnings. Each entry under "In detail" names its decision.

### New

- **Closed meshes are solids** (Swarf's request 38): `TriangleMesh` holds a mesh file's triangles exactly (`Stl.Read`
  gives one); `TriangleMesh.ToSolid` and `MakeSolid` make a solid of flat faces from closed meshes; `MeshParts` finds
  the meshes in any shape, so Booleans, `MassProperties`, boxes, `Distance`, `ClassifyPoint` and `Step.Write` take an
  STL's faces as their solid, or fail with a `mesh.*` code (`MeshDiagnostics`).
- **Diagnostics carry data:** `Diagnostic.Values` with `TryGetValue` and `WithValue` (`DiagnosticValue.Limit`, `Bound`
  and `Step` among the names), `Diagnostic.Ids` and `WithIds`, and `Diagnostic.IsKernelBug`.
- **Boxes say what they know:** `CheckedBoundingBox()` gives a `ShapeBox` whose `Kind` is `Known`, `Measured` (a size
  to within its `Tolerance`), `Enclosure` or `Unknown`, with its `Reason`.
- **Distances say how sure they are:** `DistanceResult.Allowance`, and the warning `measurement.distance-unproven`
  where the least distance isn't proved. A bolt's distance to its tapped hole is proved in closed form.
- **Bounded file reads:** `ReadLimits.MaxPlacementItems`, `MaxWalkSteps`, `MaxSubShapes` and `MaxExpandedShapes`;
  `MaxNodes` now bounds STEP too; `BrepBudget` bounds several BREP reads together. Cancel is heard throughout BREP and
  STEP reads.
- **Mesh writers:** `Tolerance` and `Angle` in the model's units, a `Producer` mark, `Stl.Write(ModelNode)`,
  `ThreeMf.Write(IReadOnlyList<ModelNode>)`; `StepWriteOptions.FileUnit` and `ThreeMfWriteOptions.FileUnit` write in
  another unit, and `ModelNode.FileUnits` names a STEP file's units.
- **Construction and geometry:** `Edge.FromCurves`, `Edge.Degenerate`, `Edge.LengthAlong`,
  `ConversionOptions.Parametrization` (`ConicParametrization`), `WeakShape`, `BooleanOperations.Turned` and
  `ToleranceGrowth`, `OffsetVolumes.CheckFaces`.
- **New codes**, among them `offset.face-left-out`, `offset.faces-meet`, `offset.cone-apex`,
  `offset.mitre-not-straight`, `offset.join-refused`, `offset.shell-open`, `offset.approximate`, `offset.unverified`;
  `construction.loft-folds`, `construction.sweep-folds`, `construction.sweep-misses-section`,
  `construction.piece-too-short`, `construction.curves-apart`; `fillet.not-rounded`, `fillet.too-small`,
  `fillet.leaves-sliver`, `fillet.interrupted`; `boolean.tolerance-grown`, `boolean.spheres-turned`,
  `boolean.not-simplified`; `geometry.conversion-inexact`; `measurement.classification-unknown`,
  `measurement.length-past-end`, `measurement.box-fallback`, `measurement.box-measured`, `measurement.box-unknown`;
  `meshing.deflection-estimated`, `meshing.deflection-unknown`, `meshing.points-unshared`; and for files
  `exchange.not-finite`, `exchange.out-of-range`, `exchange.root-scaled`, `exchange.unit-missing`,
  `exchange.units-mixed`, `exchange.unit-unnamed`, `exchange.triangles-dropped`, `exchange.unterminated`,
  `exchange.trailing-data`, `exchange.part-not-written`, `exchange.primitive-skipped` and `exchange.extension-ignored`.
  `docs/api/diagnostics.md` lists each code with its values.
- **For hosts:** set `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>` in your program
  until .NET fixes its JIT: .NET 10.0.11's on-stack replacement on arm64 can miscompile a long loop without an error.
  The kernel README's "Runtime settings for a host" says why.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- **Booleans:** a cut that kept a piece of its object inside a tool, or kept faces it couldn't use as a shell of their
  own (threads cut with their core); Booleans of spheres crossing near their poles (OCCT #1766), which cut to nothing
  or gave the whole first sphere as the common; results whose edges' tolerance grew past a tenth of their size.
  Threads cut as Swarf cuts them no longer fail "Unorientable shape".
- **Point classification:** a line grazing a thin B-spline face (a thread's flank) put the point on the wrong side; a
  point on a cone's axis below its apex was outside.
- **Offsets and thickening:** a pointed cone thickened outward reached the whole space; moved or turned cones and
  spheres were refused or offset wrong at the apex; faces whose normals point toward a cone's axis were offset the
  wrong way; offsets that left a face out (a box shrunk past its hole kept no hole); a rounded taper's offset 0.4% too
  big; mitred offsets of splines with C1 knots off by parts in a thousand; a pointed face a hair off its axis.
- **Lofts and sweeps:** lofts that fold back on themselves, or whose sections were matched mirror-wise, came back
  valid with a fraction of their volume; a sweep through its own axis was valid; multi-section sweeps along splines
  missed their middle sections; a closed loft whose last section is its first ended the process (stack overflow).
- **Fillets and chamfers:** a fillet past a convex arc beside its contour came back valid and up to 1,363 mm³ low, and
  `FilletLimit` overstated it; corners shallower than 0.1 rad were left sharp; `Face.Chamfer2D` longer than its edge
  built the wrong face.
- **Measures:** areas, volumes, centers, inertia and lengths over splines with short spans or extreme weights (up to
  79% off); a point's distance to a rational surface of revolution (2.14 for 0.00046); distances between spline faces
  that OCCT only sampled (0.12 for touching).
- **Boxes:** loose and optimal boxes that fell short of a face past its knots, across a periodic seam, of a tilted
  torus, of an offset cone past its apex, of a face with an edge it can't read, or of a trimmed analytic face. A box
  is now never short: it is coarser and says so where it can't be had.
- **Meshes:** a mesh further from its surface than asked on any surface but a sphere or torus now warns; a bent
  degree-1 edge was meshed five times past its deflection; a face meshed to nothing was passed over; a placed shape's
  mesh, and every mesh file of it, was open along its edges.
- **Approximations:** `ToBSpline` and the engine kept approximations far past their tolerance (0.2 mm for 1e-7); now
  within it, or warned or refused with `geometry.conversion-inexact`.
- **Files:** STEP B-splines with knots going down read as solids of the wrong volume; a STEP face whose outer loop
  failed became the whole plane; text STL with a bad vertex line was read in part; a binary STL with a header of zeros
  read as nothing; BREP placements that aren't rigid were squared up.
- **Wires:** `Wire.FromEdges` left out an edge that didn't meet the wire built so far, so a square's four edges given
  out of order made an open wire of three.
- **Empty reads:** a STEP read that gave no shape at all was a success, a model of empty parts.
- **2D:** `Curve2D.Intersect` skipped crossings after a failed solve (4 of 9); `Offset2D` of a circle on a plane facing
  −Z went to the wrong side.

### Breaking changes

These no longer compile or link; each says what to do instead.

- `OffsetOptions.Mode`, `OffsetOptions.SelfIntersection` and `Kerf.Offsets.OffsetMode` are removed: only the skin
  offset was ever built. Delete them; for both sides, thicken each way and fuse.
- `IsOnFace` returns `Result<bool>`, a failure with `measurement.classification-unknown` where it threw. Read the
  result.
- `Stl.Read` and `ReadAsync` give a `Result<TriangleMesh>`, `Stl.Write` and `WriteAsync` take a `TriangleMesh`,
  `ModelNode.Mesh` is a `TriangleMesh` and `ModelNode.Part` takes one, and `ShapeMesh.TriangulatedShape` is gone. Write
  `mesh.ToTriangleMesh()!` for a `ShapeMesh`, and `read.Value.ToFace()` for `TriangulatedShape`.
- `StlWriteOptions`, `ThreeMfWriteOptions`, `ObjWriteOptions` and `GltfWriteOptions` lose `Mesh` for `Tolerance` and
  `Angle`; `GltfWriteOptions.Generator` is `Producer`. Write `{ Tolerance = 0.01, Angle = 0.2 }`.
- `Renderer.DefaultMeshOptions` returns a `Result<MeshOptions>`. Read `.Value`, or pass on its warning.

These compile but behave differently; each says what to do.

- **Undecided points:** `ClassifyPoint` and `Classify` can return `Containment.Unknown`, and operations that classify
  fail with `measurement.classification-unknown`. Treat `Unknown` as undecided, never as `Out`.
- **Offsets:** `JoinKind.Tangent` is refused (`offset.join-refused`): use `Intersection` or `Arc`. A mitred offset of a
  curved face is the straight mitre, so results move by up to a few parts in a thousand and such analytic faces come
  back as B-splines or surfaces of revolution; one that can't be exact fails `offset.mitre-not-straight`: use round joins. Offsets, shells and
  thickenings that were wrong fail with `offset.face-left-out`, `offset.faces-meet`, `offset.cone-apex`,
  `offset.shell-open` or `result.invalid`. A face placed by a reflection inside a shell or solid is refused
  (`input.invalid`): mirror it with `ShapeTransforms.Mirrored` first. `Offset2D` warns `offset.approximate` where a
  polyline stood in for a tight curve.
- **Lofts and sweeps:** a loft that folds, or whose sections are matched mirror-wise, fails `construction.loft-folds`;
  a sweep that folds or crosses itself fails `construction.sweep-folds`. Read the code; `CheckResult = false` builds
  unchecked. Multi-section and guided sweeps along paths not parametrized by length change shape, now passing through
  each section: recheck stored figures.
- **Fillets and chamfers:** a fillet past a convex arc fails `fillet.too-large`, and `FilletLimit` is smaller; an edge
  a fillet or chamfer would leave as it is fails `fillet.not-rounded`; `Face.Chamfer2D` longer than its edge fails
  `fillet.too-large`; 2D sizes too small fail `fillet.too-small` or `fillet.leaves-sliver`. Use the `limit` value.
- **Meshes:** `meshing.deflection-exceeded` comes on faces of any kind; a shape none of whose faces meshes fails
  `meshing.failed` in `Mesh`, `ToScene` and every writer, and faces left unmeshed are named in
  `meshing.faces-not-meshed`. A placed shape's mesh positions change in their last digits. STL is written by Kerf (the
  header is the `Producer` mark, numbers the shortest that read back, no triangles of no area at a pole); 3MF writes
  single-precision vertices and OBJ shares a part's vertices.
- **Approximations:** `ToBSpline` fails `geometry.conversion-inexact` where it can't reach the tolerance; operations
  warn with it; where nothing watches, it is thrown as an `ArithmeticException`, where an `InvalidOperationException`
  was.
- **Distances:** a point within 0.001 inside a solid is 0 away (`IsInnerSolution`); `DistanceResult.Allowance` is what
  the method proves, often far less than a thousandth of the distance.
- **Wires:** `Wire.FromEdges` fails with `construction.disconnected-wire` (values `edge` and `gap`, the edge as its
  shape) at an edge that doesn't meet the wire built so far, where it left the edge out. Give the edges in order, or
  use `Wire.Connect`, which takes them in any order.
- **Empty STEP reads:** `Step.Read` and `ReadAsync` of data that parses but gives no shape fail with
  `exchange.nothing-done` (`Step.NothingDone`), saying why, where an empty model was a success. Treat it as any failed
  read; a test for an empty model after a successful read can go.
- **Short pieces:** `Edge.FromCurve`, `Edge.Arc` and `Face.FromSurface` refuse a piece of a periodic curve or surface
  shorter than 1e-9 of its parameter (`construction.piece-too-short`), where it was the whole curve.
- **Reads:** BREP data past the new limits, with a placement that isn't rigid, a reference of an unknown orientation,
  or a complaint from its reader is refused; a scaled BREP root warns `exchange.root-scaled`. A STEP model of more than
  1,000,000 nodes is refused: raise `MaxNodes`. A STEP shared assembly is one `ModelNode` in every place it's placed:
  key by path, not by identity or in a `HashSet`. A STEP part with bad spline data is read as the faces that could be
  made, with `exchange.entity-skipped`; reads warn of missing, mixed or unnamed units. Malformed or truncated STL, and
  coordinates that aren't finite or lie past 1e9, are refused, and the writers refuse such coordinates.
- **Smaller ones:** `Placement.Powered` past what an item holds throws `ArgumentException`; `HealingOperations.Unify`
  that would move a boundary on near-coincident spheres fails `healing.unify-failed`; diagnostics compare their values,
  ids and shapes (by `IsSame`); a Boolean made again on turned spheres has new seams and poles, so edges there can come
  back split.

Lines under "In detail" marked breaking for `MeshParts`, `CheckedBoundingBox` and `ShapeBox`, new in 0.10.0,
break nothing from 0.9.0.

### Performance

- **Quicker:** a point classified in a solid of many faces asks only the faces its line can reach, so a checked cut of
  a polyhedral sphere of 100,000 faces takes about 22 s, where it took 345 s, and a point in it under 1 ms; solids with
  B-spline faces keep each face's extrema, so classifying points takes about half the time; a STEP assembly of a
  million nodes reads in 0.25 s and 3 MB (1 s and 359 MB), and a shared representation is read once; a BREP read's
  sub-shape references allocate 60% less.
- **Slower, for right answers:** meshing 5% to 10% (each face's distance bounded); a checked loft up to 1.75 times; a
  distance between hard rational faces up to 4 times; classifying points on B-spline solids up to 27% more bytes; the
  check of a cut by several tools 27% to 53% more bytes and 30% to 60% more time; the check of offsets for left-out
  faces 1.3% to 11.8% of the operation's time and up to 55% more allocation; a box that falls back is measured from a
  mesh on its first read (0.13 to 0.26 s for a thickened cone's tip).
- **Slower than 0.9.0 on whole models, with the same results:** a part made of many Booleans with several tools each
  takes 25% to 40% longer and allocates about 30% more (the checks of cuts by several tools, history kept through the
  chain, and faces' measured boxes). Kerf.Modeling's hollowing and offsets with openings are slower still (below).

### In detail

- **Breaking: a shape's checked box says whether it is known** (decision 2679). `CheckedBoundingBox()` returns a
  `ShapeBox` where it returned a `Result<BoundingBox>`: `Kind` is `Known` (the box), `Enclosure` (a finite box that holds
  the shape but may be larger by an amount not known: a face held by its loose box, or a tight box that isn't finite where
  the loose one is) or `Unknown` (no finite box is known to hold it: a damaged face, a spline continued through a zero of
  its weight, a face on a whole plane); `Reason` says why, with the code `measurement.box-fallback` (its value `faces` 0
  where no face fell back and the geometry itself reaches infinity). `Box` throws `measurement.box-unknown`
  (`MeasureOperations.BoxUnknown`, through `Diagnostic.FromException`) where the box isn't known, and `Enclosure` where
  no finite box is: an unknown box is never a figure. **What a caller does:** read `.Box` (or `TryGetBox`) where it read
  `.Value` as a size, `.Enclosure` (or `TryGetEnclosure`) where it needs only a box that holds the shape, and `.Reason`
  where it read `.Diagnostics`. The box is worked out once for a frozen shape at each placement and kept with its
  geometry, safely between threads, and reading it reports nothing to any scope open round it, so its reason reaches
  every reader, not the first. Where it is known it is `BoundingBox()`'s box to the bit.
- **Breaking: `Renderer.DefaultMeshOptions` returns a `Result<MeshOptions>`, and Kerf's mesh defaults cope with a box
  that isn't known** (decision 2680; Swarf's request 66). It took a thousandth of the shape's loose box's diagonal,
  so 3.5e97 for a damaged face whose box is the whole space, meshed with six triangles without a word. Where the box is
  known the figure is today's to the bit; where it is only an enclosure, a thousandth of that; where no finite box is
  known, a thousandth of the extent of the shape's edges, each by its tight box (a rational edge's loose box is its
  control polygon's, which may be far larger), leaving out any edge with no finite box (an infinite line beside a part),
  counted by the warning's `unbounded-edges`; each of the last two with the new warning `meshing.deflection-estimated`
  giving the figure and why, and carrying the box's reason's `faces`; and where no edge has a finite box either, a
  failure with the new `meshing.deflection-unknown`. `shape.Render(camera)` and `ModelNode.ToScene()` carry the warning and the failure.
  `Mesher.EstimatedDeflection` is the rule. **What a caller does:** read `.Value` of `DefaultMeshOptions`, or pass on its
  warning. **Meshes that move:** only those made with the defaults of a shape whose box isn't known; every other mesh is
  as it was.
- **A mesh export judges a part whose box isn't known by its mesh, and says what it wrote** (decision 2682). 3MF, glTF
  and OBJ refused a part whose box is the whole space (a damaged face) as reaching infinity from the origin, though its
  mesh fits; STL, which judges by the mesh, wrote it. Such a part is now judged by its points meshed as the writer meshes
  it, and written, with the box's reason (`measurement.box-fallback`, naming the part); a part that can't be meshed (a
  face on a whole plane) fails with its meshing's error rather than being refused as out of range. And the glTF, 3MF and
  OBJ writers now say a part's faces the mesher reports it couldn't mesh, `meshing.faces-not-meshed`, as STL's did: they
  wrote such a part with a face missing without a word, whatever its box. A face the mesher left without triangles
  without reporting it (the revolved offset of a cusp) is said since decision 2742. The triangles written are unchanged.
- **Every reader of an evaluated grid refuses an empty one** (decision 2681). A grid evaluator gives an empty grid where a
  point can't be evaluated (an offset whose normal isn't defined there); the extrema of a curve and a surface
  (`GenExtCS`), of two surfaces (`GenExtSS`) and of a point and a curve, the intersections' polyhedra and Gordon's
  fallback indexed past it, an index fault reported as a bug (`engine.fault`). Each now refuses with an undefined value,
  as the boxes and the projection of a point on a surface did (decision 2977).
- **A box holds a face whose range reaches past its B-spline or Bézier surface's knots** (decisions 2683 to 2685; the
  owner's "wrong must be loud"). A face's range comes from its pcurves, which in files often reach past the surface's
  knots, by a rounding or by 1e-8. Past the knots the surface is its end span continued, which is what evaluating it
  there gives, but each box took the range its own way: the loose box (`BoundingBox()`) took the poles alone within 1e-9
  past the knots and sampled a grid beyond, the optimal box (`BoundingBox(optimal: true)`) clamped the range to the
  knots, the proved core of K-40b lost the range's side past the knots, and `BRepTools.UVBounds` clips a pcurve that
  crosses the knots back to them. Each fell short: NASA CRM-HL's body01 face 6 (u from −2.9e-8 on knots from 0) by 0.063
  loose, a CRM-HL wing face by 0.003 of its own pcurves, the proved core by 1.436 mm on NASA nlgr01's face 1 (2.5e-13
  past) with every side said tight. Every box now bounds the continuation by the hull of its own poles, cut out by
  blossoming, whatever the overhang, over the range the face's pcurves reach; B-spline and Bézier curves' boxes (3D and
  2D), surfaces of revolution and extrusion of them, and the offset size check's enclosure (decision 2826) alike.
  Unclamped knots are read from the surface's bounds, a Bézier part from below 0 is cut from below (a thin one gave
  1e17), surfaces of revolution and extrusion of spline curves and offsets of splines are continued at the face too, and
  the distance's pole bounds carry their end patches on (decision 2685). **What a caller sees:** a face inside its
  surface's bounds is bounded as before, to rounding; past them its box holds it, a little larger than before. A rational surface
  whose continuation runs through a zero of its weight has no finite bound there: its loose and optimal boxes are then
  the whole space, never short.
- **A loose box over a range past its knots by no more than the parameter's rounding is OCCT's, where its growth is
  proved to hold the sliver** (decision 2686). A range written to a file and read back often ends a unit or two of the
  last place past a knot; where the overhang is within 64 of them and every pole of its continuation lies within half
  the box's growth, the box is taken as on the knot, bit for bit as OCCT's, so shapes read from files keep the boxes
  they had. Anything further, or a sliver the growth can't be proved to hold, is continued as before. A
  pcurve's own box, grown by nothing, takes such an overhang as on the knot as OCCT does, so `UVBounds` is OCCT's
  again; Kerf's proofs over a face's range read one that holds the pcurve past its knots.
- **A BREP read counts the sub-shapes its table of shapes lists as it reads them, and refuses past
  `ReadLimits.MaxSubShapes`, 10,000,000 by default** (decision 2687, Swarf's FreeCAD requests). Each entry of the table
  lists the shapes it holds, and the read builds each as it reads it, so one entry could name millions, bounded only by
  the data's bytes: a shell naming one face 20,000,000 times, 683 KB zipped, held 4 GB before the read's walk refused it.
  Each name is now counted before it is built, in text and binary, in every entry whether the root uses it or not, and
  refused with `exchange.limit-exceeded`, its `count` and `limit`: that shell in 1.6 to 2.3 s at a peak of 1.2 GB (its
  117 MB of text, decoded, counts in it), and one of 40,000,000 names, which ran out of a 6 GB heap, in 3.6 s at 1.7 GB.
  OCCT's 2,376 BREP files list at most 9,723; 20,000 distinct boxes list 1.24 million. Reading a sub-shape's reference
  allocates 60% less than it did (one buffer for the table, cleared for each). **Breaking:** BREP data listing more than 10,000,000 sub-shapes, which was read, is
  refused: a caller reading so large a shape raises the limit.
- **New: `BrepBudget`, what several BREP reads may make and walk together, and what each counted** (decision 2688). A
  caller reading many shapes into one document passes one budget to each read (`Brep.Read(stream, limits, budget,
  token)`, and `ReadAsync`): each read is bounded by what is left of its placement items, walk steps and sub-shapes as
  well as by its own limits, and is charged what it counted, so the document is bounded as a whole in one read of each
  shape, by Kerf's own counts. `PlacementItemsUsed`, `WalkStepsUsed` and `SubShapesUsed` report them; a budget of
  `long.MaxValue` bounds nothing and reports. A read refused by its own limit charges only the work it did before the
  refusal, at most that limit. A read refused past what was left of the budget says so in its words
  (`BrepBudget.SubShapes`), its `limit` what was left, and `Exceeded` names the allowance (`BrepCount`). A budget is
  charged by one read at a time; a second read given it at once throws `InvalidOperationException` (`ReadAsync`'s task
  faults with it).
- **Cancel is heard within one entry of a BREP table** (decision 2689): every 4,096 sub-shapes an entry lists, as it is
  read (text and binary) and in the walks that count it after, where an entry of 4,000,000 names was read whole and deaf
  for up to 2.2 s: heard now within 5 ms.
- **`Brep.Read` writes nothing to the console** (decision 2690). Where OCCT's readers print a line to standard output
  ("Not a TShape table", "File was not written with this version of the topology", "Not a surface table" and the
  others), a read through `Brep.Read` keeps it and gives it in its failure ("The BREP data holds no shape. Its reader
  said: "Not a TShape table"."). Engine reads outside `Brep.Read` (Draw's) still print it, as OCCT does. **Breaking
  (loud):** a read that kept such a line and still made a shape (a box whose `Locations` header is misspelt), which was
  read, is refused, `exchange.malformed`, as the shape after a misplaced table may not be the data's.
- **A BREP shape whose root is placed with a scale is read with the warning `exchange.root-scaled`, giving the
  `scale`** (decision 2691; `Brep.RootScaled`). Kerf makes the scale part of the geometry (decision 2452), which it did
  without a word; a caller that places the shape as the data's unscaled one, or wants it refused, now knows. The
  refusal of its copy past `MaxExpandedShapes` gives the `scale` too. Two of OCCT's 2,376 BREP files have a scaled root,
  and read as before, with the warning. **Breaking (diagnostics):** such a read's `Diagnostics`, empty before, holds the
  warning; a caller taking an empty list as nothing to say sees it.
- **A BREP text reference whose orientation isn't one OCCT writes is refused** (decision 2692): OCCT reads `+`, `-`,
  `i` and `e`, and took any other character's reference as the shape the table holds, so `x25 0` read as a forward
  reference without a word; `exchange.malformed` now, as the binary reader already refused. **Breaking (loud):** such
  data, which was read, is refused.
- **A BREP read is bounded by what the data makes it do, and hears Cancel throughout** (decisions 2693 to 2697, Swarf's
  request 70). Data a few kilobytes long could make `Brep.Read` hold gigabytes or ignore Cancel for minutes: a table of
  placements whose products each keep a thousand items (953 KB ran out of memory at a 6 GB heap); sub-shapes placed by
  long chains, or listed many times over at each level (a wire listing an edge a thousand times in a face listing it a
  thousand times, and so up: a check that never ended, deaf to Cancel); thousands of curves on one edge (14 s); the
  faces of version-1 data, finished whether used or not (12 s from 217 KB); a scaled root over a million placed boxes
  (3.6 GB). Each is now counted before the work and refused past a limit, with `exchange.limit-exceeded`, its `count`
  and `limit`, in well under a second. **New: `ReadLimits.MaxPlacementItems`**, 2,000,000 by default: the items the
  table of placements makes. **New: `ReadLimits.MaxWalkSteps`**, 200,000,000 by default: the steps of the read's walks
  where the data's listings set their length (the check of every placement for a scale, each curve of an edge compared
  as another is added, each version-1 face's edge uses). **`ReadLimits.MaxExpandedShapes` now bounds BREP too**: the
  copy that makes a root's scale part of the geometry. Cancel is heard in each of these walks, and in reading a binary
  table of placements, within tens of milliseconds where it waited 12 to 117 s. OCCT's 2,376 BREP files read
  identically (shape, sub-shape counts, the BREP written back, text and binary, volume and area), with each limit at
  least five times what any of them needs. **Breaking:** BREP data past a limit, which was read, is refused: a caller
  reading a shape whose placements or listings are this large raises the limit. The engine's own guards met in a BREP
  read (compounds nested past 64, a compound walk past 100,000,000 shapes) are `exchange.limit-exceeded`, where they
  were `exchange.malformed`.
- **`Brep.Read` no longer throws on a root scaled past what the geometry holds** (decision 2697): a scale of 1e100,
  which threw `DomainErrorException`, is `exchange.malformed`, saying the scale, as is a root scale that composing
  scaling placements (a large power, or a product of tiny scales) takes past what a number holds or to zero (0.5 to the
  power 2,000 read as a shape folded to a point); any other fault of the reader's own is `engine.fault`, never an
  exception.
- **A BREP placement that isn't rigid is refused, not squared up** (decision 2698): a shear or a scale that differs along
  its axes, which OCCT and Kerf made orthogonal without a word (a shear turned a box 45°), is `exchange.malformed` with
  the placement's number in the table (`placement`) and how far it departs from a turn (`departure`), at the root or
  anywhere below it, used or not. Rigid placements and mirrors read as before, and a turn written to ten or more
  significant digits (OCCT writes fifteen) reads alike at the root and below it, squared up to the turn, where below the
  root one written to fewer than about fourteen was refused as "a scale". A uniform scale within 1e-9 of one can't be
  told from such a turn and is read as the turn too, its scale dropped: a point moves by at most 1e-9 of its distance
  from the placement's origin, under 1e-7 mm on a 100 mm part and under 1e-5 mm on a 10 m part, the size of the shear the
  check already squares up. Uniform scales further from one read as before (made part of the geometry at the root,
  refused below it, where one within 1e-6 of one is said to be perhaps a turn written short). **Breaking:** data with a
  placement that isn't rigid, which was read squared up, is refused.
- **A BREP read counts each placement item by its power's bits** (decision 2699): an item composed works out its
  turn to its power, a round for each bit, so 22 KB whose items held the power 2^30 + 1 walked for 35 to 48 s within
  `MaxWalkSteps`, which took each item as one step. Each item the table makes and each item the walks compose or invert,
  the walk's own compositions included, is now counted at its power's bit length (one for a power of one, so real data
  counts as before), and that file is refused by `MaxWalkSteps` before its walk. Any power an item holds is read: a
  shape moved a million times by one placement, which Kerf's own `Brep.Write` writes as one item to the power
  1,000,000, reads back alike. A power past the 2,147,483,647 either way an item holds (made by raising a placement to a
  power, or by a datum meeting itself) is `exchange.malformed`, with the `power` and, where the table makes it, the
  `placement`; OCCT wraps it without a word.
- **`Placement` refuses an item's power past what it holds rather than wrapping it** (decision 2699): `Powered`, and a
  composition where a datum meets itself, worked out the power in 32 bits as OCCT does, so a power past 2,147,483,647
  either way silently became another, and `Powered(int.MinValue)` of a placement of several items recursed until the
  stack ran out (of one item, it threw `OverflowException`). Both now throw `ArgumentException`
  (`ArgumentOutOfRangeException` for `Powered(int.MinValue)` of any placement but the identity, with the power as
  asked), holding the engine's `Standard_Overflow`, as a public type's guards do.
- **`ToBSpline` no longer returns an approximation further off than asked: it checks the approximation densely, makes it
  piece by piece where the whole misses, and otherwise fails with the new `geometry.conversion-inexact`** (decision
  2700; the owner's "wrong must be loud"). OCCT's approximation returned a result whether or not it reached its
  tolerance, and `ToBSpline` kept it: the offset of a closed cubic of 31 spans, asked for 1e-7, came back 0.2 mm off with
  no diagnostic. An approximation is now kept where a check at the ends of the curve's and the approximation's spans and
  eight points between each two finds it within the tolerance, at the same parameter. Otherwise
  the curve is approximated between its own breaks of continuity, halved up to four times where a piece still misses,
  and the pieces joined, keeping the parameter, each join as smooth as the options ask where the curve allows. The
  failure carries `largest` (the nearest found) and `tolerance`. A curve approximated well whole is as before.
  **Behaviour changes, each a silent miss that is now right or a failure:** a long offset curve is now within its
  tolerance (the spike's bumped circles); one that can't be approximated within it fails. **What a caller does:** read
  `geometry.conversion-inexact` where a conversion used to succeed.
- **Ported conversions of a conic keep its approximation only within its tolerance**, converting the conic exactly
  otherwise (`ShapeConstruct`'s, `ShapeCustom`'s B-spline restriction and `ShapeUpgrade`'s conversions to Béziers;
  decision 2700, occt-issues.md). No case is known where the approximation missed.
- Each point classified in a solid no longer clears a flag on every face's intersector first (decision 2701): each
  intersection now clears its own. The same states, by the same route, on 35,319 points of 93 solids. The offset check
  (`OffsetReach`) changes answer where a line it tried lay in a planar face's plane: a later line crossing that face is
  now judged there, where it went unjudged, so an offset it couldn't judge can now be found wrong.
- A point is classified in a solid of many faces by asking only the faces its line can reach, from trees of their boxes
  (decision 2702): the same states, by the same route, as asking them all. A Boolean check finds the result's planes
  parallel to an input's face from cells of their normals instead of a scan of them all (decision 2703). A checked cut of
  a polyhedral sphere of 100,000 faces took 345 s and now takes about 22 s, and of 20,000 faces 14.5 s and now 5.5 s,
  with the same results; a point classified in it, 35 ms and now under 1 ms in the median.
- **A closed solid's mesh is closed wherever it is placed, and every mesh file of it too** (Swarf's request 47;
  decision 2704). A Join or Cut of parts moved before the Boolean, then turned, meshed open: its faces gave an edge's
  points through their own placements, rounded apart by about 1e-15, and the STL, 3MF, OBJ and glTF written from it were
  open along those edges. The mesher now shares each vertex's and each edge's points between the faces meeting there, by
  the shape's topology (never by distance), and applies a shape's own rigid placement last, once, in double precision.
  New public API: `ShapeMesh.Points`, `NodePoints`, `PointCount`, `GetPoints()` and `GetPointTriangles()` (the
  triangles on the shared points, those of no area at a pole left out). **Breaking:** a placed shape's `Positions` and
  `FaceMesh.GetNodes()` change in the last digits, each node now its point's numbers, and a shape moved, turned or
  mirrored meshes as its as-drawn mesh moved, where it was meshed placed (a few such shapes get other diagonals);
  counts and layout are unchanged. A caller comparing a placed mesh with a stored one takes the new one. New warning:
  `meshing.points-unshared` (`Mesher.PointsUnshared`), from `Mesh` and the writers given a shape, naming edges whose
  points couldn't be shared (a face without the edge's polygon, or polygons of different lengths), where the mesh may be
  open.
- **The mesh writers mesh to a distance and an angle, and nothing else** (Swarf's request 16; decision 2705).
  **Breaking:** `StlWriteOptions`, `ThreeMfWriteOptions`, `ObjWriteOptions` and `GltfWriteOptions` lose `Mesh` (a
  `MeshOptions`, which could be relative) for `Tolerance`, the most a facet may stand off the surface in the model's
  units, and `Angle`, in radians, with `MeshOptions.Default`'s numbers (0.001 and 0.5). A caller writes
  `new ThreeMfWriteOptions { Tolerance = 0.01, Angle = 0.2 }` for `{ Mesh = new MeshOptions { LinearDeflection = 0.01,
  AngularDeflection = 0.2 } }`; one that meshed relative to each edge's size works out the distance it wants, or meshes
  itself with `Mesher.Mesh` and writes the mesh.
- **The writers write meshes already made, mark their files, and write STL themselves** (decision 2706). New:
  `Stl.Write(ModelNode)` (every part's triangles, shapes meshed, meshes as they are); `ThreeMf.Write(IReadOnlyList<ModelNode>)`,
  each node a build item and an object named by its name, a mesh's at no transform; `Producer` on each writer's
  options, "Kerf" by default, null for none: the binary STL's header, 3MF's `Application`, glTF's generator, OBJ's
  first comment. **Breaking:** `GltfWriteOptions.Generator` is `Producer`; `StlWriteOptions.Producer` refuses a mark
  longer than 80 characters, not printable ASCII, or beginning "solid". STL is written by Kerf, not OCCT's
  `StlAPI_Writer`: the same triangles but those of no area at a sphere's pole, its header the mark, and ASCII numbers
  the shortest that read back the same. A 3MF's vertices are in single precision and its numbers never have an
  exponent; a mesh part is one object whose triangles share its vertices (it was a face's nodes apart, open by index);
  OBJ shares a part's vertices between its faces (`f v//vn`).
- **A STEP or 3MF file in another unit holds its lengths converted** (Swarf's request 40; decision 2707). New:
  `StepWriteOptions.FileUnit` and `ThreeMfWriteOptions.FileUnit`, the file's unit (null: the shapes' own `Unit`).
  New: `ModelNode.FileUnits`, the length units a STEP file read declares for its parts and assemblies, by its names,
  on the model's root; and the warnings `exchange.unit-missing` (a part whose context declares none, named, read as
  millimetres; `Step.UnitMissing`) and `exchange.units-mixed` (parts in more than one unit; `Step.UnitsMixed`). **A
  behaviour change:** such a read now warns.
- **A binary STL is read as binary by its length; a corner that isn't finite is refused** (Swarf's request 39;
  decision 2708). A binary STL of 10,800 triangles of small coordinates under a header of zeros read as no triangles,
  taken for text; data whose length is 84 bytes and 50 for each triangle it counts is now binary, whatever its first
  bytes. **Breaking:** a corner holding NaN, an infinity or text such as `1e999` fails with `exchange.not-finite`
  (`Stl.NotFinite`), and one further than `Stl.MaxCoordinate` (1e9, a thousand kilometres in millimetres) from the
  origin with `exchange.out-of-range` (`Stl.OutOfRange`, carrying the `limit`), each with its `triangle` value, the
  first such triangle from 1; such data was read, or threw `ArgumentException` from the mesh's normals. A caller that
  wants such data repairs it first. A mesh's normals no longer overflow, whatever its size: a large triangle (5e9 and
  more) threw "input vector has zero norm".
- **Fixed: a pointed cone's side thickened outwards with mitred joins was a success reaching the whole space** (decision
  2709; Swarf's request 68). `Thicken` of a whole turn of a cone's side that comes to a point, outwards, with
  `JoinKind.Intersection` (as Kerf.Modeling thickens), gave a solid every check called valid whose outer cone ran on
  past its own tip: a box of ±1e100 and a volume of 3.7e102, with nothing said. It now gives the right solid, the outer
  cone carried on to its own tip (1671.27663 for `Cone(10, 0, 20)` thickened by 2): where the offset can't close the
  whole turn, the cone is split in two along its axis, the halves thickened together, and their history carried back to
  the face. A thickening's result is now checked for size, against a reach worked out from its geometry (the thickness
  with round joins; with mitred joins the sharpest of a cone's tip, the mitre between two faces and a corner of three,
  or a thousand times the thickness where four faces or more meet), which a face or shell, having no volume, didn't
  get; one past it fails with `result.invalid`, or across a cone's apex, where the halves fail too, with the new
  `offset.cone-apex` (`OffsetOperations.ConeApex`), naming the conical face and where its apex is, and carrying what was
  made. **What a caller does:** nothing.
- **An edge's or face's distance to an edge or face is searched to the end where OCCT samples it** (decisions 2719 to
  2734). OCCT's extrema refine only the nearest pair of a 20 by 20 grid on each face, so a ball touching an ordinary
  revolved spline was given 0.12 apart and a gap of 0.05 as 0.17, without a word, solid to solid as fit checks ask.
  Edge–edge, edge–face and face–face pairs with a spline (B-spline, Bézier, their sweeps, offsets) are now searched over
  both shapes' parameters with bounds from their poles; a sphere, a plane and two sweeps along one direction (a peg in
  its offset hole) are searched in fewer. Analytic pairs whose extrema OCCT samples (a tube against a torus, skew
  cylinders, a ball in a toroidal race, a tilted peg in its hole) are measured in closed form or along a core, each
  proved (decision 2726); a race's ball had been given 0.010 for 0.050. A pair is proved to within the deflection or a thousandth of the distance; where it can't
  be, the result carries `measurement.distance-unproven` with `found` and `lower`, as a point's does. Swarf's ordinary
  fits cost the same; hard rational faces up to 4 times the time, measured in decision 2724.
- A periodic B-spline face, or a sweep of a periodic spline, is now searched in a point's distance too (decision 2719),
  where its distance warned it couldn't be.
- **`DistanceResult.Allowance`**: what the distance is proved the least to, the deflection or a thousandth of it
  (decision 2727). The warning `measurement.distance-unproven` is given only where even that isn't proved.
- A point's distance to an edge near its end is the foot's, refined within the edge (decision 2733): OCCT took a foot
  within its parameter tolerance of an end to be the end, and lost one exactly the deflection nearer than a vertex. The
  solutions of a distance are given nearest first.
- **A point's distance to a face whose extrema OCCT samples is searched to the end** (decisions 2735 to 2739). OCCT's
  grid (`Extrema_GenExtPS`) stepped over narrow basins: a rational curve (weights 20) revolved about an axis it
  touches gave 2.1429 for a point 0.00046 from it, without a word; a sweep of 1,605 points found 18 such, on
  revolutions and extrusions of curves with weights of 20 or more, up to 2.34 too far. A vertex's distance to a
  B-spline or Bézier face, a revolution or extrusion of a spline, or an offset of one is now proved by branch and bound
  over the face's parameters with bounds from its poles, and a point nearer than OCCT's replaces it. Planes,
  cylinders, cones, spheres, tori and sweeps of lines and conics, solved in closed form, aren't searched. On ordinary
  parts it costs 0 to 3% bytes; on a lone rational or trimmed face measured from close by, up to 2.2 times the bytes.
- **New: `MeasureOperations.DistanceUnproven` (`measurement.distance-unproven`), a warning on a distance that isn't
  proved the least**, with the values `found` (the distance returned, which two real points are apart) and `lower` (the
  least it may be), where a face near enough to be nearer couldn't be searched to the end: a periodic B-spline, an
  offset seen from between it and its basis, a surface without poles to bound it, or a search that didn't settle.
  What a caller does: nothing, unless it needs the least rather than a bound; then it reads the warning.
- An edge's or face's distance to a face is still OCCT's, isn't proved and says nothing: a ball touching a revolved
  spline was given 0.12 apart (decisions 2737, 2739).
- **Breaking (behaviour): a face that meshes to nothing is never passed in silence** (decision 2742). A face left
  without triangles, or with triangles of no area though it is wider than the deflection asked (at a relative
  deflection, its share of the face's size, not the face's own, which the mesher raises to its edges' tolerances), now
  counts as not meshed whether or not a step of the mesher said so: the revolved offset of a cusp meshed to no
  triangles, and three torus faces of the OCCT corpus's `shading_170` (area up to 891) to strips of no area, without a
  word, at an absolute or a relative deflection. A face of no area, or a sliver no wider than the deflection, meshed to
  no area is meshed as it is. `Mesh`, `Render`, `ModelNode.ToScene()`, the polygonal drawing and the STL, glTF, 3MF and
  OBJ writers now say it,
  `meshing.faces-not-meshed`, which names the faces (`Shapes`, and their places among the shape's faces in the message;
  STL puts the part's name before it, as the other writers name it);
  beside a cube in one compound, every format wrote the cube's 12 triangles alone with no warning. A shape none of whose
  faces is meshed fails with `meshing.failed`, naming them, in `Mesh` and `ToScene` (an empty mesh, as
  a success, before) and in every mesh writer (3MF, glTF and OBJ wrote an empty file; STL refused it as
  `exchange.write-failed`). **What a caller does:** treat `meshing.failed` from such a part as the mesh it couldn't
  make (`TryGetInvalid` still carries the edges' polylines); give it another deflection or mend the face. **Meshes that
  move:** none; only what is said, and whether a shape none of whose faces is meshed succeeds. The winding-number
  classifier (a Boolean's last resort for a point it can't otherwise place) refuses a mesh with such a face, as it does
  one with faces the mesher reported.
- **A mesh writer says a part it writes nothing of** (decision 2743): a part with no faces (a line, an edge, a wire)
  carries the new warning `exchange.part-not-written`, naming it, where 3MF, glTF and OBJ wrote it as nothing, and beside
  other parts every format left it out, without a word. STL with nothing at all to write still refuses.
- **A glTF, 3MF or OBJ write that stops at a part keeps the warnings it had collected** for the parts before it
  (decision 2744), as its out-of-range failure did.
- **Faster point classification in solids with B-spline faces** (decisions 2745 and 2746): the solid classifier's explorer
  keeps each face's point-surface extrema, whose sample grid of the whole surface it rebuilt for every face and every
  point, for the face's next point (a frozen shape's, up to 2^19 grid nodes, about 32 MiB, an explorer, and 2^22, about
  256 MiB, across the process; past those, as before), and BRepExtrema's
  distance from a C0 edge to a face keeps one face extrema for all the edge's interval ends. Results are unchanged, bit
  for bit. The Boolean check's classification of points, `ClassifyPoint` and everything that classifies against such a
  solid gain: classifying 20,000 points in the perf repros' operands took about half the time, and a planar section of the
  repros' jacket, whose Boolean check classifies points, under two fifths of it.
- **A face's optimal box reads its boundary both ways, its pcurves on the surface as well as its edges' 3D curves**
  (decision 2747; Swarf's request 65). An edge's 3D curve may part from its pcurve on the surface by up to the edge's
  tolerance (more on a damaged shape), and the optimal box (`BoundingBox(optimal: true)`, modeling's `Bounds()`) read
  the 3D curves alone wherever it took a face's box from its edges (a face bounded by its edges, or a side cut back to
  them), and no pcurve of a face it took for its surface's whole range: NIST CTC-02's face 368 was 2.3e-5 short in y at
  tolerances of 7.4e-3, NIST FTC-07's sphere face 0.0013. Every face's optimal box now ends by joining its boundary, each
  edge's 3D curve and its pcurve's image on the surface, as far as OCCT's numerical search of each finds them (sampled,
  then refined; not a proved bound). A face is taken for its surface's whole range only where each pcurve is proved on a
  bound, and the loose box of a sphere's face whose pcurves run past a pole is the whole sphere's. **What a caller sees:**
  where a shape's 3D curves lie on their pcurves the box is as before, to rounding; where they part, the box holds the
  face and its 3D curves, larger than before by at most the gap.
- **A face with an edge it can't read is bounded by what holds it** (decision 2748). Such a face (on a surface other
  than a plane, in a damaged shape, which the shape check reports: an edge with no pcurve on the face, or a seam with
  one pcurve where it needs two) is bounded in part by that edge's 3D curve alone, but its range of parameters was read
  from its other pcurves, so its boxes fell short of it without a word: `BoundingBox()` by up to 19 on a spline face
  and 2.6 on a sphere's, `BoundingBox(optimal: true)` (and modeling's `Bounds()`) by up to 0.17; 0.024 on a spline
  face whose edge runs past its knots where the surface continued peaks, and 0.038 on a trimmed sphere's face that
  runs past its trim. Such a face is now bounded by its edges and the surface over the range its other pcurves reach
  where its surface is ruled (a cylinder, cone, extrusion, a ruled spline), and otherwise by its surface over its
  whole range (read through any trim) with its edges, which on an unbounded surface is an open box; on a spline
  continued past its knots the edge's 3D curve is projected on the surface to find its reach, and where that projection
  doesn't hold the box is the whole space. A damaged shape's 3D curves are trusted to lie within their tolerance of
  the face. The offset size check accepts such a face only where its box is an enclosure by its kind (a ruled surface,
  an untrimmed sphere, torus or offset sphere) and refuses it otherwise, and the ray classification proof gives way to
  its general path on any such face. **What a caller sees:** larger boxes for these faces only, as far as they were
  short, or the whole space.
- **A revolution's or extrusion's box reaches past its curve's trim** (decision 2748). It clamped its range to a trimmed
  meridian's or section's trim, as OCCT does, though the surface runs on past it, so a face whose pcurves overshoot the
  trim (as STEP files' often do) had a box cut short there. It now boxes the curve beneath the trim; a range within the
  trim is boxed as before. A range past an offset of a spline curve's knots is no longer clamped either, as a spline's
  is not.
- **A torus face's optimal box holds it far from zero** (decision 2748). Over angles more than a turn from zero it
  drifted as the loose boxes did before decision 2950 (0.39 short over u in [1e12, 1e12 + 0.5]); its range is now
  moved into a turn by the same rule, widened by the error that may make. A range given high to low, which gave the
  whole space, is the same patch as low to high.
- **A thread's distance is proved to the model's tolerance** (decision 2750): `MeasureOperations.Distance` between a bolt
  and its tapped hole (or any shapes whose faces are ruled helicoids of one screw, such as Swarf's threads, B-splines
  ruled between one-turn helices) proves the least in closed form at each angle between their faces and by a search in
  that angle, so `DistanceResult.Allowance` is 2e-7 where it was up to a thousandth of the gap, and the
  `measurement.distance-unproven` warning that M8 to M12 bolts in step gave is gone. Measured M3 to M12, coarse and fine,
  in step and out of step, either hand, and a two-start thread: within 2.6e-8 of a reference worked out from the thread form alone. With a lead-in
  and a chamfered tip the allowance is the proved distance of the Boolean's section edges from the flanks they lie on (up
  to 4.6e-6). The helicoid faces are recognised by a proof that they are within 1e-6 of the exact form; threads of
  another pitch, hand or axis are searched as before. The values are unchanged.
- **A distance from a solid is no longer given an allowance of twice the solids' largest edge tolerance where it is
  further than that** (decision 2751): that floor stands for a vertex inside the solid by less than the classifier's
  margin, which can't give a value further than the margin. A Boolean's result with section edges of tolerance 5e-6 had
  an allowance of at least 1e-5 at any distance; it is now 2e-7 where proved. Distances within twice the margin keep it.
- **`WeakShape` names a shape without keeping its data alive** (decision 2756): `new WeakShape(shape)`, and
  `TryGetShape(out shape)` gives the shape back, as it was named, while anything else holds its data, and nothing once
  nothing does. For a record that names shapes which may since have gone and is only compared with shapes its reader
  holds, as Kerf.Modeling's `Trace` is. New public API.
- **The records of `ThickSolid`, `Hollow`, `Thicken` and `Sweeps.Sweep` name what they keep** (Swarf's request 27(a);
  decision 2763). A thick solid's walls, a thickened face's own side and their edges and vertices are in the result
  as new shapes the kernel wrote into; each is now modified into what stands for it, where the record named it
  nowhere and so called it new. A sweep's first profile's edges and vertices are modified into their copies at the
  start of the result, and the last profile's generate their copies at the end. A face's offset still there past its
  centre is still found (`offset.too-large`), a face kept as a wall not mistaken for it.
- **A thick solid's record names the pieces of an edge between two openings** (decision 2765). With two faces side by
  side left open, the edge between them is cut where the walls meet it, and the pieces left under those walls are
  now named as it, modified, where the record called it removed.
- **A diagnostic names the things it concerns by the ids its caller gave them** (batch K4; decision 2775). New public
  API: `Diagnostic.Ids` (an `ImmutableArray<string>`, the most concerned first; empty means not known which) and
  `Diagnostic.WithIds(...)`, as `Values` carries numbers and `Shapes` sub-shapes. Kerf.Sketching's diagnostics carry a
  sketch's constraint and entity ids there, in place of its own `SketchIssue`. **A behaviour change:** two diagnostics
  are equal only if their ids are too, in order; diagnostics with no ids compare as before.
- **Breaking: every offset refuses the tangent join, `JoinKind.Tangent`, with the new `offset.join-refused`**
  (`OffsetOperations.JoinRefused`; decision 2789, the owner's ruling of 24 November 2026 on decision 1960). OCCT names the
  join but never built it: in the plane it gave the intersection join's result on 613 of 638 cases tried and nothing on
  22 (outwards from a triangle or a star), and in 3D neither join step ran. `Offset`, `Thicken`, `ThickSolid`, `Hollow`
  and both `Offset2D`s (an `OffsetOptions` or `Offset2DOptions` with `Join = JoinKind.Tangent`) now return a failed result
  with it before anything is made, where they gave a mitred offset, nothing, or a solid built with no join step;
  `OffsetVolumes.Check` and `CheckFaces` return it as their error. A value that isn't one of the enumeration's (`(JoinKind)7`)
  throws `ArgumentOutOfRangeException`, as misuse. The enumeration keeps `Tangent`, as OCCT's has it. **What a caller does:** join with
  `JoinKind.Intersection` where it passed `JoinKind.Tangent` (what the plane's offsets mostly gave), or `JoinKind.Arc`.
  Kerf.Modeling's `Kind` already had no tangent join (decision 1982), so nothing through it changes.
- **`meshing.deflection-exceeded` says whether the mesh is off or only may be, as a value** (decision 2791): `proven` is
  1 where a point is proven further from the surface than the deflection (the message's "is further") and 0 where only
  the bound couldn't confirm the mesh within it ("may be further"). The warning and its other values are unchanged.
- **Breaking: a point just inside a solid is no distance from it** (decision 2792). A vertex up to 0.001 inside a solid
  was given its distance to the boundary, up to 0.00099, as OCCT classifies with that tolerance; it is now 0, with
  `IsInnerSolution` true and the vertex as the solution (29 of 43 points just inside a rational revolution, and 4 of 6
  just inside a box, were given their depth). Where the classifier can't decide a vertex that near, the distance comes
  with `measurement.distance-unproven`, `lower` 0. **What a caller does:** nothing, unless it read a small distance or
  `IsInnerSolution` false as two shapes not overlapping: shapes overlapping by less than 0.001 are now inner at 0.
  Touching shapes are as before.
- **An approximation kept further off than its tolerance is said** (decision 2793): where the engine keeps an
  approximation past its tolerance with no exact form to fall back on (an offset curve converted to a B-spline in
  healing, the last approximation of a surface conversion, a swept surface past the sweep's `Tolerance`), the operation
  (any that runs on the kernel's engine, and `Step.Write`) succeeds with the warning `geometry.conversion-inexact`, the
  worst's distance as `largest` and its tolerance as `tolerance`. Where an exact form exists (a conic, a Bézier, a joined
  curve, the surface before smoothing), the routines that kept OCCT's approximation whatever its error now keep it only
  within its tolerance, by its own error, and the exact form otherwise: OCCT's "done" is given when it stops cutting,
  within or not (an offset curve "done" 0.24 off when asked for 1e-7), which decision 2700's conic fixes relied on. No
  ordinary case tried meets the warning; results are the same where approximations were within.
- Tests only: the reliability tests' scenarios and the corpus's cases, each run in a process of its own, end when the
  test process that started them has gone, so a case that spins isn't left running after a killed run (decision 2794).
- **Breaking: `DistanceResult.Allowance` is what the method that settled the distance proves** (decision 2795): the
  deflection (1e-7 by default), or twice the classifier's margin (2e-7) where a solid is measured, where the near pairs
  are settled in closed form (planes, lines and circles but skew circles, spheres, cylinders by their axes, coaxial
  cylinders and cones, a point against a face), and up to a thousandth of the value where a search or an iteration
  proves only that share (free-form faces, spline edges, most pairs with a cone, two skew circles). It was a thousandth of the value whatever
  settled it, so a pin 0.2 inside a hole, exactly, was 0.2 give or take 0.0002. **What a caller does:** nothing, unless
  it relied on the allowance being at least a thousandth: a clearance compared with the allowance is now decided where
  it is exact.
- **A point on a cone's axis below its apex is inside the cone** (decision 2796): the solid classifier read it as
  outside, at any tolerance, so `Solid.IsInside` was false there and a vertex there was its distance to the side from the
  cone, not 0. Where every line the classifier tries from a point fails, it now tries lines in 40 fixed and spiral
  directions, each read only where its crossings enter and leave the solid in turn; where those disagree, or none can
  be read and the winding number of a mesh near enough to the point would be past its budget, the point is undecided
  (`measurement.classification-unknown`, saying why). A point is no longer read as outside because every line from it
  failed. The mesher's budget (`MeshOptions.MaxTriangles`) now stops a B-spline face's refinement as it grows, not after.
- **Breaking: an approximation is within its tolerance only where that is proved** (decision 2797): the kernel's
  approximators bound their fit's distance from what it stands for, by the fit's and a B-spline source's polynomial
  pieces, or by bounds on an analytic or offset source's derivatives, and keep it only where that bound is within the
  tolerance, falling back to the exact form where there is one; where there is none, the operation warns
  `geometry.conversion-inexact` with the bound as `largest`, or, for a source whose derivatives can't be bounded (a
  projection), that the fit couldn't be proved within its tolerance, without `largest`. A narrow bump that the measure
  before sampled past (a degree-5 B-spline's) is found. `GeometryOperations.ToBSpline` with its default options
  approximated an offset curve within a fixed 1e-4 whatever the tolerance asked (6.4e-5 off for 1e-7); it now comes
  within the tolerance or fails. Every public operation watches for these, so the warning always reaches the result.
  A line, a conic or an elementary surface is proved by the linear equation it satisfies, in milliseconds.
  **What a caller does:** expect the warning where a loss of accuracy was silent; the suites meet none.
- **A fillet's corner filling further from its edges than their tolerance is said** (decision 2797): the corner of
  three or four edges filled by OCCT's constrained filling has its distance from its boundaries proved, and the fillet
  warns `geometry.conversion-inexact` where it is past their tolerance or can't be proved within it.
- **A surface approximation within its tolerance is said to be within** (decision 2797, amended): the approximators'
  `Deviation` is the proved bound alone, no longer the larger of it and AdvApp2Var's own figure, which overstated a fit
  0.00845 off as 0.021 against a tolerance of 0.01. A healing or conversion that kept such a fit as past its tolerance,
  or warned, now keeps it as within.
- **The classifier's winding number skips only meshes that can't fit** (decision 2796, amended): its estimate of the
  mesh's triangles is a lower bound from the mesher's own steps, within twice the real count on spheres, tori, cones and
  cylinders, where it was up to 35 times too high on a holed block; and it reads only a mesh whose every face is proved
  within its deflection.
- Of two `geometry.conversion-inexact` warnings an operation run inside another meets, the result keeps the worse.
- **A box that falls back is measured from a fine mesh** (decision 2798; the owner's ruling of 6 December 2026).
  `ShapeBox` has a fourth kind, `ShapeBoxKind.Measured`: where a face's box falls back (an offset whose apex isn't
  proved off the face, a surface that can't be evaluated where its box reads it), `CheckedBoundingBox` meshes the faces
  that fell back at a ten-thousandth of their size and gives the box of the mesh grown by the deflection the mesh is kept
  to, a size to within `ShapeBox.Tolerance` on each side of the tight box, holding the shape (a loose box may lie further
  past it on the large side, as a known loose box does, never short); its `Reason` is the new warning
  `measurement.box-measured` (`MeasureOperations.BoxMeasured`), saying the tolerance, the faces measured and whether
  the mesh's distance from the surface is proven, with the fallback's reason. Where the mesh fails, leaves a face without
  triangles, is or may be further from the surface than its deflection, or can't be kept to a hundredth of the face's
  size (the owner's ruling: a box looser than that is no usable size), the box stays an enclosure or unknown, as before.
  A face whose mesh's distance from its surface is bounded by sampling rather than proven (an offset) is measured, as the
  owner ruled, its note saying "not proven" (value `proven` 0). An offset of a cone, a whole turn from its apex (a thickened
  cone's tip), was an enclosure 2.58 by 2.58 by 2.29; it is now measured 1.415 by 1.415 by 0.292 to within 0.00043.
  **Known boxes don't change**, to the bit, and cost nothing more. **The cost where a box falls back:** measuring meshes
  each fallen face once or twice, once for the shape's geometry (kept, as the box is): about 0.13 to 0.26 s and 30 to 40 MB
  for the thickened tip the first time, nothing after; a face whose mesh is then refused can take 1 to 4 s first (rational
  domes in the review's probe), its refusal kept too. The read can now be cancelled by an ambient cancellation, which
  throws `OperationCanceledException` and keeps nothing.
  - **New:** `ShapeBoxKind.Measured` (appended), `ShapeBox.Tolerance` (0 where known, the measured box's, infinite for an
    enclosure or unknown box), `MeasureOperations.BoxMeasured`.
  - **Breaking (behaviour): `ShapeBox.Box` and `TryGetBox` give a measured box** (a size, to its tolerance), where they
    threw or gave nothing for an enclosure or unknown box. `IsKnown` is still only `Known`. **What a caller does:** one
    that needs an exact box reads `IsKnown`; one that takes a size reads `Box` and, where `Kind` is `Measured`, says the
    `Reason`; a `switch` on `Kind` adds `Measured`.
  - Kerf's meshing defaults (`Renderer.DefaultMeshOptions`, `Mesher.EstimatedDeflection`) take a thousandth of a measured
    box's diagonal, with `meshing.deflection-estimated` saying it was measured. The mesh writers judge a measured part by
    its box, as an enclosure within their limit.
- **In relative mode, a face whose box is open is asked a share of its mesh's extent** by the rule for faces meshed to no
  area (decision 2799; the empty-faces review's SHOULD 1): it was asked a share of the whole space, about 1e99, so the
  rule passed it whatever its mesh.
- **Draw-lite's `meminfo h`, in a corpus case's own process, is the collector's own count of what survived its full
  collection, where it was `GC.GetTotalMemory` read afterwards** (decision 2801). That read more than survived: on
  macOS twice the growth, and on Windows some readings 8 to 10 kB high, which once let a kept box pass a leak check
  (`DrawCaseProcessTests.A_cycle_that_holds_on_to_what_it_made_fails`). `checktrend` and the 1 kB resolution are
  unchanged, and the OCCT cases that read the heap pass as before. Draw-lite only: no public API changes.
- **A closed mesh is a solid Kerf's Booleans cut and join, and its measures are exact for its triangles** (Swarf's
  request 38; decisions 2802 to 2807). New: `TriangleMesh.ToSolid(MeshSolidOptions?)`, a `Result<Shape>`: the solid (a
  compound for several pieces, a piece inside another its cavity) of flat faces, the triangles in one plane to within
  `TriangleMesh.PlanarTolerance` (2^-22 of the mesh's size, at least 1e-7; for an STL at least 2^-22 of its largest
  coordinate, as its corners are single precision) merged into one face, its edges shared
  by index so nothing is sewn, its vertices' and edges' tolerances holding how far they are off their faces' planes, and
  checked valid and of the mesh's volume before it is returned. `MeshSolidOptions { PlanarTolerance, MemoryLimit }`
  (a gibibyte by default, about 500,000 faces). New: `TriangleMesh.Area`, `TriangleMesh.Bounds` (the points' box,
  exactly) and `TriangleMesh.Measure(Dimension)`, area or volume with centre and inertia in closed form, and
  `MassProperties.Error`, the bound on a mesh measure's rounding (null for an integrated one). New: `TriangleMesh.Of(Shape)`,
  the triangles of a shape of mesh-only faces (null for any other). New codes, `MeshDiagnostics`: errors `mesh.open`,
  `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate`, `mesh.self-intersecting` (checked exactly, every
  time), `mesh.nested` (a piece inside another facing the same way) and `mesh.limit-exceeded`; warnings `mesh.flipped`
  and `mesh.inside-out`, the triangles turned round to face out, and `mesh.faces-merged`, saying the planar tolerance
  where a merged face's tolerance is past 1e-7. A compound holding a mesh beside other shapes measures it by its
  triangles. **A behaviour change:** a mesh-only face's (an STL's) `IntegrateVolume`, `IntegrateArea`, `MassProperties` and
  `Measure` read its triangles: its volume is the one they enclose, or a failure (`mesh.open`, …) where they enclose
  none; its area the triangles'; and `BoundingBox` reads the triangles whether asked to or not.
- **A mesh anywhere in a shape is measured, bounded and cut by its triangles** (decision 2808). New: `MeshParts.Of(shape)`
  (`Mesh`, `Rest`, `Problem`, `HasMesh`, `ToSolid()`), the one resolver every measure, box and Boolean asks: an STL
  beside a part in a compound, one compound down, or a mesh split over several faces counts by its triangles, its box
  joins the rest's, and a Boolean takes it as its solid or fails with its own code. New error `mesh.mixed`
  (`MeshParts.Mixed`): a shell or solid holding both faces of triangles and faces with surfaces. An STL's precision
  floor is fixed when it is read, from the file's own coordinates, wherever it is placed after.
- **Each closed mesh in a shape is a solid of its own, and every consumer takes a mesh as its solid** (decision 2809).
  **Breaking:** `MeshParts.Mesh` is `MeshParts.Meshes`: each mesh-only face that closes alone, and one of those that
  don't. Two closed meshes side by side measure and cut as two solids do. `Distance`, `ClassifyPoint` (a point inside a
  mesh is `In`), `IsOnFace`, `Intersect` with a line and `ShapeProjections.Project` take a mesh as its solid, or fail with
  its code. `Step.Write` writes a mesh as its solid, or fails with its code (it wrote an empty part); `Brep.Write` refuses
  a mesh without its triangles; `ModelNode.ToShape` holds mesh parts as their faces (they were left out). A shell holding
  a mesh face beside faces with surfaces has an area. New: `TriangleMesh.MakeSolid`, the solid with what merging did
  (`MeshSolid`: `PlanarTolerance`, `LargestTolerance`, `RaisedFaces`); `MeshSolidOptions.MergeWarningThreshold` (0.001 by
  default), past which `mesh.faces-merged` is given.
- **Separate closed outward meshes are separate solids and their volumes sum; inward pieces are cavities of what they
  meet** (decision 2810). A closed face facing in is gathered with every closed face whose box meets or touches its own,
  so a cavity written as its own face or glTF primitive is the cavity of the mesh around it (a 10 mm box with a 4 mm
  cavity: 936), one poking out is `mesh.self-intersecting` and one touching at a point `mesh.non-manifold`; a lone
  inward mesh is turned round with its warning. A closed face facing out is never gathered.
  New: `MeshParts.SolidOf(shape)`, the shape with its meshes made solids, kept for the same shape placed the same way, so
  classifying, measuring the distance to or cutting the same shape again doesn't make its solid (or its classifier) again.
  `ClassifyPoint` and `Intersect` with a line document the `ArithmeticException` they throw for a mesh that bounds no
  solid.
- **A mesh's pieces are shells in a containment tree** (decision 2811). All of a shape's mesh faces are one mesh of units
  (each face that closes alone, and the faces open alone gathered), each unit one object; each closed piece a shell.
  Shells of one object are checked against each other and nested as one object's (a piece inside another facing the
  same way: `mesh.nested`); shells of different objects are judged together only where one faces in, so outward meshes
  of different objects are separate solids whose volumes sum. Each shell's parent is the smallest shell holding it; its
  facing should alternate with depth, and one facing the other way is turned round with `mesh.inside-out`. Each shell
  merges at its own planar tolerance. `MeshParts.Meshes` holds one mesh of all the shape's mesh faces.
- New warning `mesh.cavity-ambiguous` (`MeshDiagnostics.CavityAmbiguous`): a cavity inside several outward solids of
  other objects at once, which overlap there, made the cavity of the smallest alone (decision 2811).
- **A mesh file's triangles are a value of their own, `TriangleMesh`, and every mesh writer writes one exactly**
  (Swarf's request 48; decision 2812). New: `TriangleMesh` (`Kerf.Meshing`), points in double precision and three point
  indices a triangle, kept as given and in order: `new TriangleMesh(positions, corners)`, `Positions`, `Corners`,
  `PointCount`, `TriangleCount`, `GetPoint(i)`, and `ToFace()`, a face holding the triangles with no surface, whose mesh
  is those triangles on those points in that order; and `ShapeMesh.ToTriangleMesh()`, a shape's triangles on its shared
  points (null for none). The constructor refuses no triangle, a buffer whose length isn't a multiple of three, a
  coordinate that isn't finite, an index that isn't a point's and a triangle with two corners at one index
  (`ArgumentException`, naming it). **Breaking:** `Stl.Read` and `Stl.ReadAsync` give a `Result<TriangleMesh>` (was
  `ShapeMesh`); `Stl.Write` and `Stl.WriteAsync` take a `TriangleMesh`; `ModelNode.Mesh` is a `TriangleMesh` and
  `ModelNode.Part` takes one; `ShapeMesh.TriangulatedShape` is gone, and a `ShapeMesh` always has its shape. A caller
  writes `Stl.Write(mesh.ToTriangleMesh()!, stream)` for `Stl.Write(mesh, stream)` and `ModelNode.Part(mesh.ToTriangleMesh()!)`
  for `ModelNode.Part(mesh)`, which write the same triangles as before (STL, 3MF and OBJ); takes `read.Value.ToFace()`
  for `read.Value.TriangulatedShape`; reads `PointCount` and `Corners` for a read mesh's `NodeCount` and `Triangles`,
  and its normals from `Mesher.Mesh(read.Value.ToFace())`. A glTF of a mesh part is one primitive on its points (it was a
  primitive per face of a `ShapeMesh`); a part read from glTF is one `TriangleMesh` of its primitives, and one with no
  triangles is an empty assembly.
- **STL that can't be read is refused, naming the line, never read in part** (Swarf's request 50; decision 2813).
  **Breaking:** text STL with a vertex line that isn't `vertex` and three numbers (a word, a decimal comma such as
  `1,5`, a line cut short), a facet without its `outer loop`, `endloop` or `endfacet` (a fourth vertex among them), or
  text ending inside a facet fails with `exchange.malformed` and its `line` value, from 1; binary data ending before
  the triangles its header counts fails with the first missing `triangle`. Each was read as the triangles before it,
  with success, and `vertex 10 20 1,5` as the corner (10, 20, 1). Blank lines between facets are now passed over.
  New warning: `exchange.unterminated` (`Stl.Unterminated`), text ending without `endsolid`, its last `line`.
- **A triangle the STL reader leaves out is said** (decision 2814). New warning: `exchange.triangles-dropped`
  (`Stl.TrianglesDropped`), for triangles with two corners at one point, left out as before, its first `triangle` and
  the `count`; glTF's reader gives it too, for a triangle with an index repeated. **A behaviour change:** such a read now
  warns. A triangle with three corners in a line is kept, as before.
- **A STEP length unit with an empty name is a unit** (Swarf's request 51; decision 2815). `CONVERSION_BASED_UNIT('', …)`
  was left out of `ModelNode.FileUnits` and warned of as missing (`exchange.unit-missing`, "read as millimetres"),
  though its lengths were converted by its factor, rightly. **A behaviour change:** it is in `FileUnits` as `""`, and
  the new warning `exchange.unit-unnamed` (`Step.UnitUnnamed`) names its parts with its size as `millimetres`.
- **No mesh writer writes a coordinate Kerf wouldn't read back** (decision 2816). **Breaking:** STL, 3MF, OBJ and glTF
  writes fail with `exchange.out-of-range` (`Stl.OutOfRange`, with the mesh's `point` and the `limit`) for a coordinate
  further than `Stl.MaxCoordinate` (1e9) from the origin in the file's unit; such a coordinate was written (as
  `Infinity` past single precision), or threw from glTF's JSON writer. A caller with such a model moves or scales it.
- **`TriangleMesh.Make(positions, corners)`**, a `Result<TriangleMesh>` for data that may be wrong (a file's): triangles
  with a repeated index or two corners of equal numbers are left out with `exchange.triangles-dropped`; a coordinate
  that isn't finite or is past the limit, or a corner that isn't a point's, fails with the readers' codes.
- **More of what the STL and glTF readers pass over is said** (decision 2816). New warnings: `exchange.trailing-data`
  (`Stl.TrailingData`), bytes after a binary header's triangles that aren't another binary file (a count one short
  among them, whose last triangle isn't read); `exchange.primitive-skipped` (`Gltf.PrimitiveSkipped`), a glTF primitive
  of points or lines; `exchange.extension-ignored` (`Gltf.ExtensionIgnored`). `exchange.unit-unnamed` is one warning
  for each size of unnamed unit. **Breaking:** text STL cut after `endloop` fails with its `line`; a binary header
  counting none over triangles fails; STL past the limits fails with `exchange.limit-exceeded` (was
  `exchange.malformed`). `-0` and `0` are one point, and a Ctrl-Z after `endsolid` ends the text.
- **Fixed, a behaviour change: offsets and thickenings of moved or turned pointed cones, hemispheres and spheres are built,
  and exactly** (decision 2817). They were refused with `offset.bad-normals` ("A face's normal is undefined somewhere."),
  as OCCT's check of the input read each face's surface without its location; where the same shape unmoved built, it now
  builds moved the same. Mending that found three silent wrong answers, now fixed: a moved cone's offset met its apex
  where the unmoved cone's is (a valid solid of the wrong volume, `Solid.Cone(10, 0, 20)` moved and offset by −1 with
  mitred joins: 1221.59 for 1233.38); the round join's sphere at a whole cone's tip was turned by rounding wherever the
  cone's axis isn't along z (failing, or a valid solid of the wrong volume, 1664.08 for 1665.55, with or without a
  location); and a face placed by a reflection came out inside out. **Results change:** an offset or thickening of a
  moved, turned or tilted cone or sphere that failed now succeeds, and a tilted cone's round-joined tip that came out
  wrong now comes out right.
- **Fixed, a behaviour change: a shape placed by a reflection** (a mirroring `Placement` given to `Moved` or `Located`,
  its own or a compound's part's) **is offset as its mirror image** by `Offset`, `Thicken`, `ThickSolid` and `Hollow`,
  as `ShapeTransforms.Mirrored` would make it, with its history and the faces a diagnostic names its own (decision
  2817). It came out inside out (−2.3e102) or wrong. A face on its own placed so is thickened as that face mirrored on
  its own. **Breaking:** a face placed by a reflection inside a shell or solid (its own placement, as `Shell.Create` of
  such faces makes) is refused with `input.invalid`, naming it. **What a caller does:** mirror the faces or the shell
  with `ShapeTransforms.Mirrored` before building the shell.
- **Changed: a pointed cone's side thickened towards its axis is built, where it was refused** (decision 2818, amending
  2582). Split in two halves along the cone, as outwards (decision 2709), the thickening is the cone carried down its
  axis by the thickness over the sine of its half-angle (1168.6218053 for `Cone(10, 0, 20)` thickened by −2), with either
  join, checked as any thickening is; part of a turn is its part of that (half a cone's side by −2: 584.3109027). A
  thickening is the solid bounded by the face, its offset and the strips joining their edges, not every point its
  normals sweep (the owner's ruling): near the tip the normals cross the axis. Past the thickness where the wide end's
  rim reaches the axis (its radius over the cosine of the half-angle) it is refused with `offset.too-large`, saying the
  most that fits and carrying it as a `DiagnosticValue.Bound`; where the halves fail, with `offset.cone-apex`, naming
  the face, with no size. **What a caller does:** nothing; a caller that relied on the refusal gets the solid.
- **Fixed: a face whose normal points towards the axis of a cone it comes to was offset the wrong way at the apex**
  (decision 2819). OCCT's offset took a positive offset as away from every cone's axis, whatever the face's normal, so
  a shell or solid turned round or mirrored, a solid with a drill-pointed hole, or a solid turned inside out, offset or
  thickened with round joins, came out the mitred solid or otherwise wrong, nothing said: `Solid.Cone(10, 0, 20)`'s
  closed shell turned round and thickened by −2, 2579.50 for 2573.77; two half-cone faces sewn into a shell and
  thickened by 2, 1671.28 for 1665.55; a cylinder with a drill-pointed hole offset by 0.3, 3480.52174 for 3480.52241.
  Each face is now offset the way its own normal points, in any shell or solid: a shape turned round gives the same
  solid as the shape thickened the other way, and a pointed hole shrunk with round joins gets its spherical tip. Where
  such an offset can't be built (a pointed hole grown, or offset with mitred joins, where the hole's cone was made tip
  down; a cone made as a surface of revolution, towards its axis) it fails, as before or where it was wrong. **What a
  caller does:** nothing; results that were wrong are right or fail.
- **Fixed: a face that comes to a point on its axis other than a cone's apex (a surface of revolution's pole, a loft to a
  point) was offset the wrong way there, or cut short of the axis** (decision 2819, review 3). Its way at the point is
  now read at the point itself, from the limit of the face's normal there; a crater whose meridian rises from its apex and
  then falls (a revolved Bezier (0, 10), (3, 13), (10, 0) offset by 0.3 with round joins: 1894.5747 for 1894.5776,
  nothing said) is now refused, and the same crater turned inside out is exact again. Where the way can't be read soundly
  (the face turns over within the offset's reach of the point, leaves it along its axis, or has no single normal there)
  `Offset`, `ThickSolid`, `Hollow` and `Thicken` fail with `offset.cone-apex`, naming the face and where its point is,
  rather than guess. Where such a face's offset is cut at the axis, it is cut where the offset meets the axis, not where
  the tangent at the point does (a loft of a point and four circles offset by 0.3, round: 1910.98965 for 1910.98963; it
  was 1910.98383 with faces crossing). The check for faces crossing (decision 2817) now covers every face whose offset
  is cut at a point it comes to, not only cones; its failure there reads "… its faces cross each other near a point a
  face comes to.".
  **Results change:** such offsets that were wrong are right or fail; a few that built may now fail with
  `offset.cone-apex`. **What a caller does:** nothing; a refusal names the face, which can be offset in parts or made
  with its point's region rounded.
- **Changed, a behaviour change: an offset or thickening across a point other than a cone's apex is built only where that
  point is provably round** (decision 2819, review 4). OCCT caps or cuts such a point (a surface of revolution's pole, a
  loft to a point) as if its offset were a circle about the axis there, and offsets the face near it as it is: a ruled
  loft of a point and a 10 × 6 ellipse offset by 0.3 with round joins came out 1487.0831 for 1487.0102, an oblique cone
  and a revolved rational meridian with a weight near nought likewise, and a tip flaring outwards more tightly than the
  offset kept a fold, all valid, nothing said, and several refused before. `Offset`, `ThickSolid`, `Hollow` and `Thicken`
  now build across such a point only where the face is a cone, a surface of revolution about an axis through the point,
  or a B-spline or Bézier surface whose normals round the point all make one angle with an axis through it (a loft of
  coaxial circles), and, where the offset goes away from that axis, where the face bends nowhere across it more tightly
  than the offset (read at 64 points across, halving where the tangent turns by more than 0.02 rad between two of them:
  an S-shaped dimple narrower than that spacing can be missed, as decision 2580's sampling can miss one elsewhere).
  The rest fail with `offset.cone-apex` before the offset runs, naming the face: "… a face comes to a
  point at (x, y, z) that isn't round enough for an offset across it …". **Results change:** such offsets that were wrong
  fail; a few that were right fail too (a tip bending more tightly than the offset, whose fold the round join's cap
  swallowed). **What a caller does:** make the thick shape as one shape less another, or round or cut off the point first.
- **Fixed: a mitred offset or thickening across a point other than a cone's apex, where the offset goes away from the
  axis, could be a valid solid whose faces cross** (decision 2819, review 4): a loft of a point and coaxial circles offset
  by 0.3 came out 1767.06, faces crossing, on the base too. It is checked for faces crossing, as the other way is, and
  fails with `result.invalid`, carrying what was made. A thick solid's or hollow's openings, which aren't offset, are no
  longer checked so. **What a caller does:** nothing.
- **Changed: where an offset across a point is cut at the axis, every part of the cut lands on the face's side of the
  axis** (decision 2819, review 4), with the vertex there covering it. OCCT's check of that cut face for crossing itself
  still turns on rounding there: a loft crater's offset, exact, is refused in some placements and not others (moved, moved
  far from the origin, scaled by 1000), loud, never wrong.
- **Fixed: the history of `Offset`, and of `ThickSolid` with no openings, of a shape placed by a reflection named faces
  that weren't in the result** (decision 2817): every face was recorded as modified into its mirror copy. It now answers
  as the mirror image's history does. **What a caller does:** nothing.
- **Fixed: a pointed cone's side thickened towards its axis by exactly the most that fits failed** (decision 2818),
  with `offset.cone-apex`, where a billionth either side built: within the face's tolerance of the limit it builds.
- **Fixed: an offset of a solid with a cone's apex could be a valid solid whose faces cross** (decision 2817). A rounded
  taper (Kerf.Modeling's) offset whole with mitred joins came out 0.4% too big, its offset cones running on past the
  floor, and every check passed it; its shell thickened by 0.3 came out 148.82 for 145.95. `Offset`, `ThickSolid`,
  `Hollow` and `Thicken` of a shape with a cone closed at its apex now check the faces near the cone's offset for faces
  that cross, failing with `result.invalid` and carrying what was made. **What a caller does:**
  nothing; a result that was wrong now fails.
- **Booleans of spheres crossing near their poles are right** (decision 2820; OCCT #1766). Two spheres of radius 100,
  1e-3 to 1e-5 apart along x: the cut was refused (decision 2952) and the common and fuse right only to a tolerance grown
  5000 times; along y every Boolean was refused or, at 1e-4 and 1e-5, the common was the whole first sphere; along
  (1, 1, 0) the common was the whole first sphere, passed because a vertex grew to 1.2e-3. The poles and seam of a sphere
  are only where its parameters close, and near the crossing of near-coincident surfaces they lay on the other surface
  within its tolerance, which OCCT took as part of the section. Such a Boolean, wrong, invalid, or right only to a
  tolerance (an edge's or a vertex's) grown past ten times its inputs', where a pole lies on the other input within ten
  tolerances, is now made again with those spheres turned (the same solids, their poles and
  seam away from the crossing): right to the crescent's closed form, along x, y, (1, 1, 0) and posed, for whole spheres,
  caps and spheres cut by a plane, with the new warning `boolean.spheres-turned`
  (`BooleanOperations.BuiltWithSpheresTurned`) and the history from the inputs as given. `BooleanOperations.Turned` (new)
  does it for a result a caller made and checked itself. **What a caller sees:** the result's spherical faces lie on the
  turned spheres, so their seams and poles move: an edge on them may come back split where a new seam crosses it, and the
  old seams and poles are removed in the history. A result the check passes as made is returned untouched: ordinary
  Booleans, a ball inscribed in a box or a filleted box with its box among them, are made as before, at the same cost.
- **A Boolean's claim that one input lies inside the other, or that the inputs barely overlap, is judged by the inputs'
  tolerances where it's tested** (decision 2822): a retry's grown tolerance or fuzzy value, or one loose vertex far away,
  no longer excuses it, and near-coincident inputs are asked more finely. A filleted box moved 1e-5 along its diagonal,
  whose common was the whole box, a ball on its corner patch moved 1e-5 out, cut to nothing, and a common of two spheres a
  hair apart that was a sliver of 9e-10 are now refused or made right.
- **A result whose edges' tolerance the Boolean grew past a tenth of its size is refused** (decision 2821): a hemisphere fused
  with its copy 1e-4 along (1, 1, 1) succeeded with edges at 199, a third of it missing; a ball cut off a box's face 5e-6
  from it, right by volume with edges at two thirds of its size, took a hole that removed nothing. Each is made again or
  refused.
- **A Boolean's simplification never moves a valid result's boundary on near-coincident spheres** (decision 2823): where
  merging faces on a sphere made turned, or near-coincident with another of the shape's spheres, would, the result is returned as made, with the new warning `boolean.not-simplified`
  (`BooleanOperations.NotSimplified`); a cap fused with its copy 1e-3 along y was simplified 1.46 short. **Breaking,
  narrowly:** `HealingOperations.Unify` that would so move a shape's boundary fails `healing.unify-failed`, with what it
  made for `TryGetInvalid`. Other merges are not measured, and cost what they did.
- **A Boolean that ran for hours ends** (decision 2824): a hemisphere fused with its copy 1e-4 along (1, 1, 0) stepped
  the face classifier through 1.7e9 periods of its sphere, past any cancellation; it is now refused in 16 s, and the
  Boolean builder and the solid classifier look at the cancellation more often.
- **Breaking: `OffsetOptions.Mode`, `OffsetOptions.SelfIntersection` and the public enum `Kerf.Offsets.OffsetMode` are
  removed, as nothing but the skin was ever built** (decision 2825; the owner's "wrong must be loud"). OCCT's offset
  takes a mode and a flag to remove self-intersections and uses neither, so asking for a pipe (`OffsetMode.Pipe`), both
  sides (`OffsetMode.RectoVerso`) or self-intersections removed gave the skin offset, with success and no diagnostic, on
  every path that takes `OffsetOptions`: `Offset`, `ThickSolid`, `Hollow` and `Thicken`. **What a caller does:** delete
  `Mode = OffsetMode.Skin` and `SelfIntersection = false` where they are set, which changes nothing; code that set
  `Mode = OffsetMode.Pipe` or `OffsetMode.RectoVerso`, or `SelfIntersection = true`, was given the skin offset and kept
  no self-intersection out, and now doesn't compile, so it can be changed to ask for what is built. For both sides of a
  face or shell, thicken it each way (`Thicken(t)` and `Thicken(-t)`) and fuse the two, as Kerf.Modeling's
  `ThickenOptions.Both` does. Results are unchanged. `OffsetMode` is internal to the engine again
  (`Kerf.Engine.Offsets`), keeping OCCT's signatures. Kerf.Modeling never set anything but the skin, and its public API
  doesn't change.
- **An offset or shell of a solid is refused as too large only where a box that encloses it reaches past its input's**
  (decision 2826). The size check read loose boxes, which bound a face by its surface's poles: an inward shell of a
  solid turned from a spline, whose inner wall the offset makes a B-spline of three rational arcs about the axis, has a
  loose box twice its radius out on one side, so a right shell was refused `result.invalid` ("it reaches … past its
  input's box and more"): build123d's tea cup's bowl shelled 3 inwards, and other spline bowls shelled open at one or
  both ends. The loose boxes are still read first; where they fail, each face of the result past the limit is bounded
  again by its control hull, split by knot insertion until it fits (B-spline surfaces, surfaces of revolution of a
  B-spline or Bézier, planes by their edges, and offsets of these), and the result is refused where that enclosure reaches past the input's tight box
  grown by a hundredth of its diagonal. **What a caller sees:** those shells build, within 2.4e-8 of an independent
  figure; a refusal reads "it reaches past its input's box grown by" the allowance. The public API is unchanged.
- **Breaking: `IsOnFace` returns `Result<bool>`, a failure with `measurement.classification-unknown` where the
  classifier can't decide the point** (decision 2837; batch A1 of the 0.10 API review), naming the point and why, where
  it threw an `ArithmeticException` whose `Diagnostic.FromException` was that code. **What a caller does:** read the
  result (`shape.IsOnFace(p).TryGetValue(out bool on)`); `.Value` where the point is known not to graze a B-spline face.
- **The public API records (`docs/api/public-api.txt` and the modelling and sketching layers') print generic
  constraints, tuple element names and a type parameter's nullability exactly** (decision 2838): `Result<T>.Value` is
  `T`, not `T?`, as its annotation says. No API changed with it.
- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (decision 2844).
  .NET 10.0.11's JIT on arm64 (Apple silicon, found on macOS) miscompiles a method swapped for optimised code part way
  through a long loop (on-stack replacement): a struct whose last field is a `Vector3` is stored with a 16-byte store
  that overwrites the local beside it, so a value read afterwards is wrong, with no error. It was found in Swarf's code
  and reproduced in 70 lines with neither Swarf nor Kerf (`kernel/tools/jit-osr-repro`, with the disassembly and a bug
  report ready for dotnet/runtime). Kerf's own code holds `System.Numerics` vectors only in its renderer (`Drawing`'s `Renderer` and `Png`), and its tests
  give the same outcome for every one of 17,180 tests in eight projects with the setting and without it, on this Mac; but the fault's cause in the JIT isn't known to be confined to `Vector3`, so a program that runs Kerf on arm64
  should set, in its project, `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>`
  (or `System.Runtime.TieredCompilation.QuickJitForLoops` false in its `runtimeconfig.json`): methods with loops are then
  compiled optimised from their first call, with no on-stack replacement. A library can't set it for its callers, so
  Kerf's packages don't; Kerf's test, benchmark and sample projects now do. It costs some start-up (unit 11C measured
  opening Bento's examples 597 ms against 512, performance.md). `DOTNET_TC_OnStackReplacement=0` also avoids it, but only in the
  environment. WebAssembly (Mono, no tiered JIT) is not affected. The kernel README's "Runtime settings for a host" says
  the same.
- **A face's box holds the face across the seam of a periodic B-spline surface** (decision 2846; the owner's "wrong must
  be loud"). A face whose range crosses the seam (u from −0.5 to 0.5 on a surface periodic over [0, 8], kept as
  [7.5, 8.5]) or lies past the stored period was bounded by a grid of samples, which the surface bulges past: a
  rational one's box fell 0.015 short of a face 5 across. Such a range is now bounded by the hull of the poles acting
  over it, read by whole periods. The loose box feeds the distance between shapes' pruning, the Booleans and the offset
  size check, so each could have missed what lay outside it. **What a caller sees:** `BoundingBox()` of such a face
  holds it; boxes inside the period are unchanged.
- **A face on part of a Bézier surface is bounded by the hull of that part's own poles** (decision 2847), where it was
  a grid of samples that could miss the surface's extreme between them. Its box can be a little larger than before,
  and now holds it.
- **The offset size check refines a face across the seam of a periodic B-spline surface** (decision 2849), from the
  two parts of its range either side of the seam, where it kept the loose box and could refuse a right result.
- **The optimal box of a face on an offset of a ruled B-spline or Bézier surface is no longer the box of its edges**
  (decision 2850): the offset bulges past them (by 0.17 in one case). It is bounded as other curved faces are.
- **Known gaps:** a trimmed curved face's optimal box (`BoundingBox(optimal: true)`) can still fall short of the face
  where it is cut back to the box of the face's edges (decision 2848), and an optimal box's numerical search can fall
  short at extreme weights (decision 2851). Both are OCCT's behaviour, kept until unit K-40b makes the optimal box
  enclosing and tight.
- **A periodic B-spline's box over a range too many periods from its stored one to move exactly is the hull of every
  pole** (decision 2846): it holds the surface, where moving the range could round its way to the wrong poles. A
  range inside the stored period is read there, however large its parameters.
- **A distance's allowance is what its searches proved, for every pair, not a thousandth of the distance** (decisions 2852
  to 2854, before 1.0): each search over a pair of faces or edges now reports the least bound it proved, and
  `DistanceResult.Allowance` is read from it; a search settled to the share divides its nearest boxes on, to the
  tolerance, within a small budget. A whole sphere against a face, a point against a spline edge (now searched along
  the edge) and two skew circles (now searched) are credited too. Before, only pairs beside a thread's faces were
  (decision 2752); every other searched pair kept up to a thousandth of its distance. Values, solutions and warnings
  are unchanged; allowances only shrink. The share stays where a search shows no bound: where the other shape is a cone
  and the search runs along a core (its bound there is first order), the floor stays near the share.
- A credited allowance comes only from a search that proved its pair (decision 2856): a whole sphere's closed form
  that couldn't settle, combined with another search, no longer lends its unproved figure; and a search no longer
  leans on the distance found so far to take a box as outside a trimmed face, which it now reads from the face's
  pcurves. Values and warnings are unchanged.
- A trimmed face is taken as outside a box only where its pcurves' boxes are proved (as the bounds code itself says of each
  box: closed forms and poles' hulls, not samples); a face with any other kind of pcurve is divided by its bounds instead (decision
  2857).
- **Breaking: a piece of a periodic curve or surface too short to resolve is refused, not made whole** (decision 2859).
  `Edge.FromCurve`, `Edge.Arc` and `Face.FromSurface` took a range on a periodic curve or surface spanning less than
  `Tolerances.Parametric` (1e-9) of its parameter for the whole period, as OCCT does, so 5e-10 of a circle was the whole
  circle, with nothing said. They now fail with `construction.piece-too-short` (`ShapeFactory.PieceTooShort`, new). The span
  is judged as asked, before it is brought into the period: the same parameter twice is the whole curve, as is a turn or
  more, even one over by rounding; a piece just short of the whole turn was and is that piece; curves that
  aren't periodic are unchanged. A trimmed curve or surface keeps the span it was asked for where bringing large
  parameters into the period widened it to a whole period (3.5e-10 at 1e5·2π was the whole circle). `Step.Read` of a
  file with such an edge succeeds with the warning `construction.piece-too-short` naming it, the edge as the file gives
  it.
  **What a caller does:** nothing, unless it asked for pieces that short, which it now gets refused rather than whole.
- **Breaking: a mesh further from its surface than its deflection says so, whatever the surface** (decisions 2860,
  2868, 2869). Only spheres and tori were measured, so a B-spline extrusion meshed at 0.001 came out 0.0107 off (10.7
  times), a spline revolved at 0.01 1.037 times, a duct loft at 0.01 1.027 times, with no warning. Every face's mesh is
  now bounded once made: a plane's, a sphere's and a cylinder's triangles exactly, a cone's in closed form, any other
  surface's by its points' distances on a grid over each triangle plus the interpolation's error from the surface's
  second derivatives (in closed form on a torus, from the poles on B-splines, Béziers and their extrusions and
  revolutions, and sampled and doubled elsewhere, an offset surface among them, which the warning says isn't proven),
  and `meshing.deflection-exceeded` names the faces whose bound is past their deflection. New: the warning's values
  `largest` (the bound), `measured` (the furthest point measured) and `tolerance` (the deflection that face was kept to);
  its message gives the bound and the point, the point's distance exactly, as at least, or from its foot only, and a
  face "is" further only where a point is proven past its deflection, otherwise "may be". A guard's own figure for a
  sphere or a torus is no longer said: it was the mesh's before the guard's last pass. Meshes are the same, triangle for triangle. **What a caller does:** expect
  the warning on faces of any kind, and more faces in it (data/occ's Bottom at a relative 0.005: thirteen, where three
  tori were); a figure can rise where the bound finds a triangle further than a guard's points did (a fillet torus 1.005
  to about 1.02 times). Meshing takes longer: see decision 2868.
- **Breaking: a 2D offset that is near its distance, not exact, says so** (decision 2861). New: `OffsetOperations.Approximate`
  (`offset.approximate`), a warning from `Offset2D` where a polyline stood in for an edge (not a line or a circle) bending
  tighter than the distance on the side offset to (decision 1980): Liberation Sans's S offset by 0.705 is 7e-4 off.
  Its values: `largest`, the furthest a point of the offset was measured from its distance, `distance` and `deflection`
  (the polyline's: a thousandth of the distance, or a hundredth where that failed). The offset is the same. **What a
  caller does:** a caller that treated any warning as a problem, or showed none, now meets this one on text offset
  outwards and ellipses offset inwards.
- **Breaking: `Sweeps.Loft` fails, with the new `Sweeps.LoftFolds` (`construction.loft-folds`), where its surface folds
  back on itself** (decision 2862). A closed loft of three squares 9 wide at 120° on a radius of 30 was returned valid,
  holding 4,294.75 where its sections hold about 13,258. The check (`LoftOptions.CheckResult`, on by default) now samples
  each free-form face for normals that turn over, before validity and volume; the failure names the face and a point and
  carries the loft (`TryGetInvalid`). **What a caller does:** read the code; more sections, a ruled loft or sections
  turned alike may build such a loft. `CheckResult = false` builds it unchecked, as before. A checked loft takes up to
  about 1.75 times as long (closed lofts the most).
- **Breaking: `Sweeps.Sweep` fails, with the new `Sweeps.SweepFolds` (`construction.sweep-folds`), where its surface folds
  back on itself or crosses itself, or a solid's volume comes out below nothing** (decision 2866). A circle of radius 4.5
  swept round a bend of radius 3 was returned valid, of exactly the Pappus volume, passing through its own axis. The
  loft's check finds crossings and folds within short knot spans too, and refuses a solid of negative volume: a closed
  ring of five hexagons was valid at -2,670. **What a caller does:** read the code; a smaller profile or a gentler bend
  may build the sweep. `CheckResult = false` builds it unchecked. A checked loft through crossing wires now fails with
  `construction.loft-folds` where it failed with `result.invalid`, carrying the loft as before.
- **Breaking: `Face.Chamfer2D` refuses a chamfer longer than its edge with `fillet.too-large`, checked or not**
  (decision 2867), before it's built, naming the edge, with the most each chamfer could take of it as `limit`, where it built a valid face of the wrong shape (a 10
  by 2 rectangle chamfered 2.5 at both corners of a short side kept its area of 20) or failed with an internal error.
- **`Fillet2D` and `Chamfer2D` fail in plain words** (decision 2881). Each failure says what was asked, why it can't be
  done and which corner, by its point ("A fillet of radius 50 doesn't fit the corner at (10, 0, 3): nothing of that size
  touches both of its edges within their lengths, so the size is too large for them…"), where it said only "The edges
  at the corner are tangent." or, for a status without a message, its OCCT name ("The corner couldn't be built
  (FirstEdgeDegenerated)."). The codes a caller can meet are unchanged (`fillet.not-planar`, `fillet.computation-error`,
  `fillet.connexion-error`, `fillet.tangency-error`, `fillet.not-authorized`) and now listed one by one in
  diagnostics.md; the statuses these operations aren't expected to meet fail with `fillet.failed`, where each had a code
  of its own. **What a caller does:** nothing, unless it matched on the messages' words, or on a code it can't meet.
- **`FeatureOperations.Draft` fails in plain words** (decision 2883): "The draft failed (EdgeRecomputation).", OCCT's
  status name, met when a face is drafted so far that it reaches the face across from it, now says that the edge where a
  drafted face meets its neighbour couldn't be computed, what most often causes it, and that a smaller angle or a neutral
  plane about which the faces are drafted less far may build. The code, `draft.face-failed`, is unchanged.
- **`Fillet2D` and `Chamfer2D` refuse a size too small to build** (decision 2884), with `fillet.too-small`
  (`FilletOperations.TooSmall`, new), naming the corner by its point and, where one was built, a size shown to build
  there. The result is built and checked: an edge it makes or cuts back shorter than the tolerance (1e-7) is too small,
  as is OCCT's builder failing at the corner, or an invalid face, where a larger size then builds there. A fillet of
  1e-9 on a square's corner failed with `engine.not-done` ("command not done"); one of 1e-12 was built with an arc
  shorter than the tolerance; a chamfer of 1e-10 made an invalid face, and at sharp corners a chamfer whose distances
  were above the tolerance was built with its own edge below it. `Chamfer2D` at a closed edge's seam now fails with
  `fillet.connexion-error`, as `Fillet2D` does, where it threw `ArgumentException`.
- **`Fillet2D` at a closed edge's seam says it isn't a corner** (decision 2884): a disc's vertex failed with
  `fillet.computation-error` saying the radius was too large; it now fails with `fillet.connexion-error`, saying the
  vertex is a closed edge's seam. `fillet.computation-error`'s message no longer says as a fact that the size is too
  large, only that it may be, and a chamfer's says what a chamfer couldn't do.
- **`Fillet2D` and `Chamfer2D` say when a size all but uses an edge up** (decision 2884, round 4): a fillet of 0.99999999
  at both ends of a 10 by 2 rectangle's short side, or of 9.99999995 at a 10 square's corner, failed with
  `result.invalid`, "Unorientable shape (and 1 more kind of fault)". It now fails with `fillet.leaves-sliver` (new),
  naming the edge and how much would be left, the invalid face still carried; a cut-back edge under the tolerance is
  refused the same way. A size is called too small only where a larger one was shown to build; `engine.fault` is never
  taken as one.
- **A 2D chamfer past its edge by less than the tolerance says it overruns it** (decision 2884, round 5): it was said to
  "leave only" some of the edge. `FilletOperations.LeavesSliver` (`fillet.leaves-sliver`) is public, and its amounts are
  printed to six figures.
- **How much of an edge a 2D fillet or chamfer leaves, or overruns, is measured along it** (decision 2884, round 6): on
  an arc edge the straight line from the corner was used, so a semicircle chamfered from both ends all but to its middle
  was said to leave 1.57 of its 15.7. A chamfer within the tolerance of using an edge up is now refused before it is
  built. New: `Edge.LengthAlong(from, point)` (`MeasureOperations`), how far along an edge's curve a point lies.
- **`Fillet2D` and `Chamfer2D` no longer pass OCCT's "command not done" to the caller** (decision 2884, round 7): a
  failure of OCCT's builder that isn't judged too small or a sliver is `fillet.failed`, naming the corner and what was
  asked, saying the builder failed there without saying why; a fault's own diagnostic follows it.
- **A fault in the 2D fillet and chamfer builder is said to be one** (decision 2884, round 8): the plain `fillet.failed`
  says the builder failed through a fault in the kernel (a bug), its own diagnostic following.
- **A fault met while a 2D fillet or chamfer tries a larger size is reported as that** (decision 2884, round 9): the
  asked size's own failure first, then a notice of what was being tried and where, then the fault; it was reported as
  the asked size's own. A bug in reading an invalid face for a sliver is reported, where it was taken as no sliver.
- **The notice of a fault met after the size asked has its own code, `fillet.interrupted`** (`FilletOperations.FaultInterrupted`,
  decision 2884, round 10), the fault's `engine.fault` entries after it, so a fault is counted once; the asked size's own
  failure names no corner where nothing showed one. New: `Diagnostic.IsKernelBug(Exception)`, for layers over the kernel,
  the kernel's one list of the exceptions that are bugs in the port.
- **A STEP read is bounded by what the data makes it do, and hears Cancel throughout** (decisions 2885 to 2892, Swarf's
  request 70). Data of a few kilobytes placing a shared assembly in a shared assembly many deep (52 KB, 11 million
  nodes: 6.5 s and 4 GB; 25 KB of mapped items: 154 s and 14 GB) is refused in about 0.25 s and 3 MB, however its
  records are spelt (short names, subtypes of `MAPPED_ITEM`, padded entity numbers), as Kerf counts the nodes of the
  model it will build, over the shared structure, before building any. **`ReadLimits.MaxNodes` now bounds STEP too** (it
  was glTF's alone), 1,000,000 by default: the model's nodes, each shared assembly or part counted at every place it is
  placed; past it, `exchange.limit-exceeded` with the `count` and the `limit`. **New: `ReadLimits.MaxExpandedShapes`**,
  2,000,000 by default: the sub-shapes a read copies to give a mapped item or a placement a scale (each counted at every
  place it is used), counted before each copy; past it, the same failure (28 KB of scaled mapped items made 100,000
  boxes in 20 s and 7.5 GB; now refused at 2.6 s). Data past Kerf's own guards on a shape during the read (a compound
  whose walk would visit more than 100,000,000 shapes, compounds nested more than 64 deep), which read as "Nothing was
  read or written" or as a near-empty model (a part placed 100,000 times gave one node), is refused whole the same way,
  with what was counted and the limit, which no option raises. Files within the limits read as before to the bit (OCCT's
  336 STEP test files compared, every coordinate), faster where they share: a million-node assembly reads in 0.25 s and
  3 MB, not 1 s and 359 MB, and products given one shared representation read it once (6.2 s and 3.5 GB for six of them
  on 111,111 mapped boxes, now 0.24 s). Cancel is heard where it waited seconds: within 25 ms at nearly every point
  measured, and within 0.21 s at worst (the end of a copy of 1.7 million sub-shapes, and once in a 22 MB file's
  loading). **Breaking:** a STEP model of more than a million nodes, which was read, is refused: a caller reading larger
  assemblies raises `MaxNodes`; and the model holds one node for a shared assembly or part, in every place it is placed
  (the same in value; `ReferenceEquals` of two placings' children is now true, and, as `ModelNode` is a record whose
  children compare by identity, so is `Equals` of two subtrees equal in value reached through a shared product), so a
  caller that kept something by node identity, or in a `HashSet<ModelNode>` or through `Distinct()`, keys it by path
  instead.
- **`Step.Read` no longer throws on damaged data** (decision 2889): a colour, name, validation property or layer whose
  records refer to one missing, of the wrong kind or in a ring (about 1 in 50 of Swarf's mutations of OCCT's files threw
  a `NullReferenceException`, and an overriding style overriding itself overflowed the stack and ended the process) is
  passed over and named in `exchange.entity-skipped` (a record of an external file by its number in that file and the
  file's name), and the shapes are read; any other fault of the reader's own is a failed `Result` with `engine.fault`,
  never an exception.
- **Changed, a behaviour change: a mitred offset of a curved face is the straight mitre** (decision 2893, the owner's decision
  9). `Offset`, `ThickSolid`, `Hollow` and `Thicken` with `JoinKind.Intersection` carry each face on along its tangent past
  its edge until it meets its neighbour's offset, as flat faces are mitred; OCCT carried it on round its own curve. **Results
  change:** every mitred offset or thick solid of a curved face whose offset is carried on past an edge where it parts from
  its neighbour moves, by up to a few parts in a thousand: the revolved ogive (0, 10), (6, 6), (10, 0) offset +1 is
  2221.4875532 (was 2221.1773625), a hemisphere of radius 10 on its flat +1 is 3167.7725924 (was 3166.7253948: the band
  below its equator is now a straight cylinder), a quarter cylinder `Cylinder(10, 10, π/2)` +1 is 1416.3981333 (was
  1416.0340447). A face tangent to its neighbours (a fillet) keeps its own surface. Round joins build as before, but for a
  pointed face a hair off its axis (below), which they built wrong and is now refused.
- **New: `offset.mitre-not-straight` (`OffsetOperations.MitreNotStraight`)** (decision 2895). A mitred offset whose straight
  mitre can't be built exactly is refused before anything is made, naming the face and the edge: a face curved across an edge
  that isn't one of its own lines (a sphere cut by an oblique plane, a freeform face cut by a Boolean, a skewed spline's
  side). Round joins build them. **Breaking for callers that mitred such shapes:** use round joins. A face carried on
  towards its axis (a sphere above its equator, a domed button, a spline ring) is its tangent cone, built exactly: a dome r 15
  from its equator to 60° +1 is 9188.3985857 (was 9187.3413152, OCCT's curved mitre); a spline ring +0.3 3425.6024771, as
  before. Past an opening's edge (a bead above its equator hollowed inwards) a sphere or torus carried on towards its axis
  is still refused.
- **Fixed: a pointed face whose point is a hair off its axis** (a meridian starting 1e-9 or 1e-8 from the axis, closed by
  tolerance): offset with mitred joins it ran for minutes and said nothing, and with round joins it was built wrong,
  silently (+0.3: 1512.2828140 for 1511.9933346; +1: 2167.7989504 for 2166.1862450); with either join it is now refused at
  once (`offset.cone-apex`), as its offset isn't whole at the point (decision 2894). Cancel now reaches the curve and surface
  intersection's long loops.
- **Fixed: the bend rule reads each knot span of a spline** (decision 2896): a dimple between the 64 points it read, a turn
  one way and back tighter than the offset, was let through and built wrong, silently; it is now found, and the offset
  refused (`offset.cone-apex`).
- **Fixed: a cone whose reference radius is at its apex** (`Solid.Cone(0, r, h)`, tip down) is offset, hollowed and
  thickened as the upright cone is, exactly, where it failed (`result.invalid`) with mitred joins either way and inwards with
  round joins (decision 2897). **Results change:** those calls now succeed.
- **No longer faults: two cases became coded failures** (decision 2897): a cone made by revolving a line thickened either
  way with mitred joins, and a lemon (a face of revolution with two points) eroded or offset, failed with `engine.fault` (a null
  reference, an invalid cast); they now fail as `result.invalid`, carrying what was made.
- **Fixed: a mitred offset of a face whose curve has a C1 knot** (a degree-2 spline, or a degree-3 one with a double knot:
  a sketch's spline, or arcs and lines made one curve) came out wrong, silently, by up to a few parts in a thousand where the
  face is carried on straight (a prism of such a spline +1: 1370.6458574 for 1366.0332862); it is now exact, and a face
  carried on straight is built exactly, or within the offset's tolerance with the warning `geometry.conversion-inexact`
  where it has no exact form, or refused (`offset.mitre-not-straight`), never on an approximation past its tolerance
  unsaid (decision 2898). Revolved spline profiles, whole turns and sectors, mitred outwards, which came out wrong by up
  to 1e-4 on the base (OCCT's mitre) or by 5e-5 or failed on the branch before, are exact.
- **Fixed: thick solids and hollow solids with an opening** carried a wall that must reach the opening past its edge round
  its own curve with mitred joins, silently (a sphere from its pole to 60° hollowed −1 through its top: 2505.0673948 for the
  straight 2502.3466957); such a wall is now carried on straight or refused (`offset.mitre-not-straight`), and one whose
  offset reaches past the opening is built, exact (the same sphere thickened +1: 2775.1839254, its outer face still a
  sphere) where it was refused (decision 2899).
- **Fixed: Cancel reaches the checks after an offset**, and a mitred offset of a loft to a point that ran without end in its
  crossing check is refused at once (decision 2900).
- **Changed: an analytic face carried on straight is a B-spline** (decision 2893): a cylinder, cone, sphere or torus face of
  a mitred offset curved across an edge where it parts from its neighbour comes back as a B-spline (a sector) or a surface
  of revolution (a whole turn), as one face holds both the surface and its straight continuation; within the face's old
  bounds it is the analytic surface to 1e-12. A face that needs no continuation (a cup's wall, a sphere cut by an opening it
  reaches past, a fillet) keeps its type.
- **An offset, shell or thickening whose result is wrong in a way its volume and validity didn't show fails with the new
  `offset.face-left-out` (`OffsetOperations.FaceLeftOut`), naming the faces and edges of the input concerned**
  (decision 2901). **Behaviour changes, each a success that is now a failure carrying what was made:** a box
  40 × 30 × 20 with a hole of radius 1.5 along it, 4 below the middle, offset (`ThickSolid` with no openings, as
  Kerf.Modeling offsets) by −7.9, −8 or −9, gave the box shrunk without its hole (1344 at −8, 528 at −9), where nothing
  is left from about −7.88; it now fails, "The thick solid is wrong: it keeps material 4.5 from a cylindrical face of
  radius 1.5, nearer than the 9 it was moved inwards, so that face's offset was left out.", naming the hole's face. A
  plate with 50 fins shrunk by 2.6 (48 slivers where nothing is left), a box with a pocket shrunk until the pocket covers
  it, and a box with a boss shrunk until only a sliver under the boss is left (a lens 20 times too big) fail the same
  way, `offset.faces-meet` first where two flat faces have met. A plate 60 × 40 × 5 with four holes of 3.2 near its
  corners, shrunk by 2 with mitred joins, gave one corner sliver of 0.44 where 1866.1 in five solids is right; it now
  fails, "…it lacks material 2.08 in from 10 of the input's faces, …, so material an offset keeps is missing."
  **What is checked:** each face of the input is tried at up to nine points, and each edge between two faces of an
  offset at three, along the normal from just behind the face to 2% short of the distance. Moved inwards the result may
  have no face that near, nor hold the point just behind the face, and must hold a point a little past the distance
  wherever that point is shown to be further than the distance from every face (with mitred joins only on a solid with
  no concave edge, where a mitre rightly takes more); moved outwards it may have no face that near and must hold the
  point behind the face; a wall or a thickened face or shell must have faces along that way where the input has them and
  nowhere else, and not hold the point behind the face. Every point found on the wrong side is classified again first,
  so a failure is a proof; a pass is not: a feature between the points tried, material missing near a freeform face or
  within the distance of a face, and material kept further than the distance outside an offset outwards can still pass.
  A face that rightly goes (a rounded edge past its radius, a fin thinner than twice the distance) passes. It costs, on
  success in the cases measured, 1.3% to 11.8% of the operation's time and 0.8% to 54.7% more allocation (54.7% on a
  plate with 64 holes offset outwards by 1, a box's shell 11.8% of the time).
- **A result that couldn't be checked so says, with the new warning `offset.unverified` (`OffsetOperations.Unverified`)**
  (decision 2901): a distance no more than about 120 times the largest tolerance of the faces, or no point of any face
  that could be tried. The faces' tolerances are used, not the edges', which a repair can make far larger.
- **`OffsetVolumes.CheckFaces(input, distance, join, result, openings, what)`**, new public API: the same check of a
  result made another way, for Kerf.Modeling's repair of an invalid offset. It returns the error, null where nothing was
  found, or the `offset.unverified` warning where nothing could be tried (as for an input or result with no solid).
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 2902). **A behaviour change:** an
  L (an arm 2 high beside a block 20 high) offset by −11 named the arm's faces, 2 apart, with no size; it now names the
  block's faces 20 apart, which hold the whole L between them, carrying 10 as its `bound`.
- **A diagnostic carries the numbers a program needs by name** (Swarf's request 14; decision 2904). New public API:
  `Diagnostic.Values` (an `ImmutableArray<DiagnosticValue>`), `Diagnostic.TryGetValue(name, out double)`,
  `Diagnostic.WithValue(name, value)`, and the `DiagnosticValue` record struct (`Name`, `Value`, and the shared names
  `DiagnosticValue.Limit`, `DiagnosticValue.Bound` and `DiagnosticValue.Step`). Each code's entry in diagnostics.md
  says which values it carries, and a shared name makes one promise for every code: `limit`, a size a thousandth under
  it builds and none beyond it can; `bound`, none beyond it can, but less may still fail; `step`, a whole index from 0.
  Two diagnostics are equal only if their values are too, in order. **A behaviour change:** their shapes now compare one
  by one by `IsSame`, where the array was compared by reference, so two diagnostics naming the same edge, made apart,
  are equal; diagnostics with neither values nor shapes compare as before.
- **`fillet.too-large` carries the most that fits as its `limit` value** (decision 2905), where it was only in the
  message's words: `box.Fillet([edge], 11).Error!.TryGetValue(DiagnosticValue.Limit, out double most)` gives 10 for a
  10 mm cube. Fillets and chamfers against a face's width or inset, chamfers at a convex arc, and a chamfer of two
  lengths against the face it's measured on. `offset.too-large` on a face thickened carries it too, where the face's
  own geometry gives it (a cylinder's, cone's, sphere's or torus's radius), and carries `bound` where only a freeform
  face's samples do; on an offset or wall that kept a face past its centre it carries no size, as such a face can
  rightly go.
- **An offset, thick solid or hollow solid moved inwards whose faces meet, or come within a hundredth of it, fails
  with the new `offset.faces-meet` (`OffsetOperations.FacesMeet`), naming the two faces** (decision 2908). **A
  behaviour change:** a box 40 × 30 × 20 given `ThickSolid` or `Hollow` by −16 with its top open failed with
  `result.invalid` ("its volume is 24000 from 24000"); it now fails first with "The thick solid can't be made: moved
  inwards by 16, two faces facing each other 30 apart meet at 15, so no more than that can fit, and less may not
  either.", carrying 15 as its `bound`, the `result.invalid` error after it; from 14.99, which the check of a wall
  can't tell from full, it says they "come within 0.02 of each other". An `Offset` inwards that made nothing
  (`offset.failed`, "it made no shape") or wasn't valid fails first with it too where two planar faces meet; after any
  other status the kernel gave, which stays first. Where they meet is carried as `limit` for a solid offset (not a
  wall) of a convex solid of flat faces that holds a ball of that radius between them (`Offset` by −11 of that box:
  10), as `bound` where the whole solid lies between them otherwise, and not at all where the solid goes on past them.
  Only planar faces facing each other across the solid, or a face and an opening facing it, are looked for, and only
  once the result is known to be wrong or not made; the search obeys cancellation.
- **`fillet.too-large` at its limit names only the edges at it** (decision 2907). **A behaviour change:** where the
  size is the limit and the case can't be built yet, it named every edge given; it now names those whose size is at
  their limit (a box 40 × 30 × 20 filleted all round at 10: the eight horizontal edges, not the four upright ones).
  A diagnostic's `Shapes` holds only what Kerf named; empty means not known which (diagnostics.md).
- **`Sweeps.LoftSectionsDiffer`**, a new property for the existing code `construction.loft-sections-differ`, which
  Kerf.Modeling's `Loft` now also gives for sections with different numbers of holes (decision 2910).
- **Fixed: the section measure of a multi-section sweep could take a point off a face as on it** (decision 2913).
  Whether a face is the whole of its parameter box, which spares the classifier, was decided from nine samples of each
  edge's curve; it is now proved from the curves' bounds, and a face it can't be proved for is classified as any other.
  No sweep's figure changes. The documentation of `construction.sweep-misses-section` now says the measure's samples are
  evidence, not proof: a sweep that strays from a section only between them isn't seen.
- **Breaking: a sweep through several sections passes through each of them, and doesn't depend on how its path is
  parametrised** (decision 2917). `Sweeps.Sweep` with several profiles placed each at its arc length but ran through
  the sections in proportion to the path's parameter, so along a spline, an ellipse or a Bézier it missed the sections
  between the ends, with no warning: build123d's handle by 2.2e-3, 22 times the tolerance of 1e-4, and a sweep of mixed
  sections along a cubic spline by up to 0.29. The sweep now runs through the sections by length along the path, so it
  comes within its tolerance of every section, and the same path in space gives the same solid however it is
  parametrised (a cone of circles along a straight Bézier with uneven poles is the exact 28π, as along a line). The
  geometry and volume of multi-section sweeps along such paths change, two-section ones too (the handle's from 94.7809
  to 94.9431). Sweeps along lines and circular arcs (to 1e-14) and sweeps of a single profile (exactly) are unchanged.
  Guided sweeps (`SweepFrame.Auxiliary`) run by length too, so they change as well (one test's from 23.782 to 23.862).
- **New: `construction.sweep-misses-section`** (`Sweeps.SweepMissesSection`, decision 2917), a warning on a sweep
  through two or more profiles that passes further from one of them than its tolerance, measured after it is built at
  25 or more samples along each edge of each profile (at least 3 to each knot span of a B-spline); values `largest`,
  `tolerance` and `section` (its place, from 1). A sweep that couldn't be measured says so with the same code, without
  `largest`. The sweep is kept. The default tolerance of 1e-4 is large for sections a few thousandths across: give a
  smaller one there.
- **New: `Edge.Degenerate`, a degenerate edge: a point of space that is a line in a surface's parameters**, as a cone's
  apex or a sphere's pole is, starting and ending at one vertex and carrying only its curve on the surface (OCCT's
  `BRep_Builder::Degenerated`), so a face on such a surface whose boundary passes through the point can close its
  boundary in the surface's parameters (decision 2923: a tapered extrusion's rounded corners are cones from the profile's
  vertices). It fails with `construction.curves-apart` where its curve strays from its point past its tolerance.
- **New: `Edge.FromCurves`, an edge carrying its curve on several surfaces, so faces built on them share it with no
  sewing**, and its failure `construction.curves-apart` (`ShapeFactory.CurvesApart`) where a curve on a surface strays
  from the edge's curve past its tolerance (decision 2927). A surface given twice is a seam.
- **New: `ConversionOptions.Parametrization`** (`ConicParametrization`: `HalfAngleTangent`, the default and OCCT's;
  `QuasiAngular`, one span of degree 6 smooth throughout; `RationalC1`) for how `ToBSpline` converts a circle or an
  ellipse exactly (decision 2932). The default's spans meet at knots of full multiplicity, a curve only C0 as a B-spline,
  which a surface made from it carries into the kernel's offset as a refusal.
- **A point near a B-spline or Bézier face is classified on its side: the solid classifier can no longer miss where its
  line crosses such a face** (decision 2941; Swarf's request 43; the owner's "wrong must be loud"). The classifier reads
  the nearest crossing of a line from the point with the solid's faces, and found a free-form face's crossings from a
  polyhedron of it; a line grazing a thin face (a thread's flank, at 5°) passed between its facets, the crossing was
  missed, and the point was put on the wrong side. Each B-spline or Bézier face's crossings nearer than the one that
  decided, or along the whole line where none was found, are now proved from the surface's poles (Bézier patches halved
  until each is clear of the line or shown to cross it once, then Newton's method), with every rounding guard absolute,
  so the proof holds as well far from the origin as near it. **Behaviour changes, each a wrong answer that is now
  right:** on a plate tapped M5 (faces ruled between helices, as Swarf cuts a thread), `ClassifyPoint` of a point 0.01
  into the groove was IN and is OUT, and one exactly on a flank was OUT and is ON; `Common` of the plate and a bolt
  through it with a 0.1 gap failed ("The common's result is wrong: it's empty, but the point … and others are inside
  both inputs") and now succeeds, empty, and `Cut` likewise. **Cost,** measured: nothing on solids of planes and
  quadrics; on B-spline solids up to 27% more bytes per point classified (a helical thread of 174 faces), and up to 46%
  more time on a loaded machine; the Booleans of a tapped plate and its bolt within 6%, or, where they were refused,
  +38% bytes for the right result. Faces of other free-form kinds (offset, extrusion, revolution) are classified as
  before.
- **Breaking: `ClassifyPoint` and `Classify` can return `Containment.Unknown`** (decision 2942). Where every line the
  classifier tries touches a B-spline or Bézier face too closely to prove where it crosses (tangent to it, or lying in
  it), or proving it takes more than 200,000 patches for the point, they say so, where before they gave an answer that
  might be wrong; a point outside a solid's box is still `Out`. No test Kerf runs reaches it but by a test switch.
  **What a caller does:** treat `Unknown` as undecided, never as `Out`: classify another point that serves, or fail.
  Code that tests `state == Containment.In` alone reads `Unknown` as "not inside", which may be wrong.
- **Breaking: operations that classify points fail with the new `measurement.classification-unknown` where a point can't
  be decided, and `IsOnFace` throws** (decision 2942). No caller inside the kernel reads an undecided point as outside.
  Booleans and their checks, distances, offsets, thickening and shelling, fillets, chamfers, features and healing fail
  with the code, naming the point, after trying another point where they can (a face's state from another of its points;
  the Boolean check's points a hair beside). `IsOnFace` throws an `ArithmeticException` whose `Diagnostic.FromException`
  is the code, as an unconfirmed measure's does. `Validate` never throws for it: a point the solid check can't decide (a
  point of one shell against another) is a `ShapeProblem` with the code and the point, and the shape isn't valid, as the
  check can't vouch for it. A Boolean that fails so names its inputs that aren't valid, with the first of their
  problems, after the error. **A change Kerf's tests show:** `Cut` of a 20 mm box over-filleted at 11 (its broken faces
  reach some 1e20 out, made with `CheckResult = false`) by a cylinder failed with `result.invalid`, carrying the invalid
  result, and with `CheckResult = false` succeeded with it; it now fails with `measurement.classification-unknown`
  either way, as the builder must classify a point about 1e20 out, which no line can place near the box to better than
  about 1e4, and names the box as invalid. **What a caller does:** nothing, unless it relies on an operation never
  failing for this reason: such a failure means the result couldn't be shown right. New public API:
  `MeasureOperations.ClassificationUnknown`.
- **A split face whose surface meets itself along its boundary is rebuilt with closed wires, so threads cut as Swarf
  cuts them no longer fail "Unorientable shape"** (decision 2943; Swarf's request 44). The Booleans' face builder told a
  vertex apart by its place on the face only at a seam; a face ruled between a helix and the same helix a pitch higher
  (a thread's wall) has one vertex at two of its corners, and where the face was split the builder closed a loop there
  that was closed in 3D and open on the face. **Behaviour changes, each a failure that is now a right result:** a
  threaded hole's sleeve (a cylinder less a screw of faces ruled between one-turn helices, its core and a bore) failed
  `result.invalid` in 20 of 224 cases from M3 to M12, and in 28 of 224 with the lead-in cone in the same cut; all 448
  now succeed first time, valid, at the volume worked out independently. Faces of other kinds are rebuilt as before.
- **The Boolean check proves wrong results that kept faces its builders couldn't use, and a cut by several tools is
  checked at points as a cut by one is** (decision 2944; the review of decision 2943). Where a section passes within a
  few tolerances of a vertex, the builders can be left with edges shorter than the tolerance and faces they can't join,
  and keep those faces as a shell of their own or as faces internal to a solid, or grow a vertex over the gap: a valid
  result of the wrong volume, which the check passed, as its point proofs asked only Booleans of one object and one tool
  and measured depth by the result's own tolerances. Now a result whose solid has a shell bounding no volume, or faces
  internal where no input's are, is wrong; a cut of one solid by several tools has its object's and tools' faces asked
  against the tools together, and points through the object's box; and a point that disagrees, deep by the inputs'
  tolerances but not by a tolerance the result grew for itself, means the result can't be shown right. **Behaviour
  changes, each a wrong success that is now right or a failure:** a thread's sleeve with the screw 1e-6 to 5e-6 from
  touching the blank's top (112 cases at M5, M6 and M10) gave the blank whole or less only its core, valid; each is now
  made again (`boolean.fuzzy-value`) and right. A three-start M10 thread that removed nothing now fails with
  `result.invalid`, "The cut's result can't be shown right: … its tolerance, 10.850852, which its inputs' don't explain, is
  too large to tell". **What a caller does:** nothing, unless it relies on such a Boolean succeeding: a new failure says
  the result couldn't be shown right. A cut by several tools costs more to check: a thread's sleeve by its screw, core and bore 27% to 53% more bytes and 30% to 60% more time than on the base, and a plate less 25 cylinders and spheres 14% more bytes; a Boolean of one object and one tool costs what it did.
- **The Boolean check asks points of the inputs' faces that lie on the result's boundary, and faces the result kept
  whole, against the other input** (decision 2945). It passed such points as agreeing, so a result that kept a piece of
  material bounded by faces deep inside a tool passed: request 44's box with the screw and core moved 1e-6 or 2e-6 along
  the axis kept a column of the blank inside the core, a second solid of 11.1, valid and a success. A point on the
  result's boundary that belongs inside or outside it, deep in or out of the other input, now proves the result wrong.
  **Behaviour changes, each a wrong success that is now right:** those cuts are made again (`boolean.fuzzy-value`) and
  right. **What a caller does:** nothing. A check costs 0% to 5% more bytes on ordinary cuts by several tools.
- **A distance's allowance covers its faces' own boundaries where their edges are tolerant** (decision 2949): a face is
  the part of its surface its pcurves bound, but its boundary is measured as its edges' curves, which an edge's tolerance
  lets lie off the pcurves. `DistanceResult.Allowance` now adds the gap between the two (proved where it can be, whatever
  the edge's tolerance says, else the tolerance) for the edges near the nearest pair in pairs whose proof read the faces'
  boundaries as their edges' curves, both shapes' added, for any shapes with faces; before,
  only a solid's classifier margin was allowed for, so a face or shell with tolerant edges could be proved further than
  it is (a thread's flank against a sector whose edges' curves were 1.9e-4 off its pcurves: 5.33e-6 with an allowance of
  1e-7, where the truth is 3e-11; now an allowance of 1.9e-4). An exact edge counts its proved gap (1e-13 for a line on
  a plane, up to 5e-9 for a B-spline); a pair the thread's screw proves adds none, as its bound is the faces' own. Values
  are unchanged. Measuring costs about 1.2 to 1.3 times on a thread fit (the gaps' proofs, kept for each edge's geometry
  while it lives, so measuring the same shapes again pays nothing).
- **A solid's classifier margin is taken only from an edge or vertex near the other shape's vertices** (decision 2949,
  amending 2751): one sloppy edge away from the nearest pair no longer widens the allowance of a distance within twice
  its tolerance (two cubes 0.0015 apart, one with an edge of tolerance 1e-3 on its far side: 2e-3, now 2e-7).
- A bolt in its tapped hole at M12 has an allowance of 2.9e-7 where it was 2e-7, and with a lead-in and a chamfered tip
  8.0e-6 where it was 4.0e-6: their Boolean's section edges lie off their pcurves (1.4e-7 on the flanks; 4.0e-6 on the
  chamfer's cone, whose tolerance says 1e-7), measured and proved.
- **The loose boxes of tori, spheres past a pole and cones ending by their apex hold their surfaces** (decision 2950).
  A torus's loose box (`BoundingBox()` of a torus face or a shape holding one, and of an offset of a torus) took the
  tube's cross-section at its eight 45° points, on the circle, so it fell short of a tilted torus: 0.185 at radii 10 and
  3 tilted π/8 (0.212 the worst over twenty frames), 0.22 for a horn torus, and up to 2.0 for a spindle torus (major radius below the minor), which it
  bounded as if its axis were the world's z. It now encloses the tube's arc by a polygon circumscribed about it, cut to
  the arc's own box, and sweeps each corner round the axis as before, so it holds every torus, ring, horn or spindle,
  over any range. A sphere's box over a range of v past a pole read the parallel there the wrong way (0.15 short at
  radius 5); it is now the sphere the range covers, for every caller, an offset sphere's face's too. A cone's end
  circle within 1e-7 of its apex was taken for its centre (8.9e-8 short); it is now boxed as an arc. **What a caller
  sees:** a tilted or spindle torus face's loose box is larger, as far as it was short; an axis-aligned torus face's is
  unchanged where its range of v is whole, and otherwise tighter (OCCT also took eighths of the tube outside the range,
  the one past its end among them); a sphere face whose pcurves run past a pole has a loose box no larger than the sphere it
  covers, where it was the whole sphere's. The offset size check (decision 2826), which takes these boxes as
  enclosures, can no longer pass a tilted torus face that reaches past its limit, and a face's optimal box leaves out
  a torus's pcurve images, and a sphere's past its pole, wherever their proved bound shows they can't enlarge it.
  An arc's or an analytic patch's loose box over angles more than a turn from zero (circles, ellipses, cylinders, cones,
  spheres and tori, in 3D and 2D) reduced them by the double 2π and fell short there: a torus over u in
  [1e12, 1e12 + 0.5] by 1.9e-4, a 2D circle's arc by 0.051. Such a range is now moved exactly to within half a turn of
  zero and widened by the error that can make; boxes over angles within a turn of zero are unchanged. A face flagged a
  natural restriction is taken for its surface's whole range only where every edge has a pcurve proved within its
  bounds.
  **Figures that move:** meshes of tilted tori, and of shapes holding them, at a relative deflection (BRepMesh takes
  each edge's deflection from a box about it: MODERN_Sink_1_opened's by up to 3.2e-10 relative), and at an absolute
  one wherever a caller derives it from the loose box; OCCT's
  test bugs/step/bug32239, whose loose box is now 0.077 tighter in x and 0.054 looser in y than OCCT's, both holding
  the shape; edge/face intersections near tori report a different least distance where they find no common part,
  and B-spline edges on planes bounded by arcs past a turn cross them up to 4.2e-7 further along. No Boolean result
  in the corpus or the tests changed its verdict.
- **A loft whose last section is its first builds, where it killed the process** (decision 2951; OCCT #1783, upstream's
  f24a3e5ecc). `Sweeps.Loft` through sections of different edge counts, the last the first's own wire (a ring of a
  capsule, an upright circle and the capsule moved), overflowed the stack, which no caller can catch. It now builds,
  valid, with the first section's history (each of its edges generates faces); the matching of sections can no longer
  recurse, and a cycle in its history would fail the loft loudly. **What a caller does:** nothing.
- **A Boolean whose result says one input lies inside the other is checked at that input's faces** (decision 2952; OCCT
  #1766). Two spheres of radius 100, 1e-3, 1e-4 or 1e-5 apart along x: `BooleanOperations.Cut` succeeded empty (31.42,
  3.14 and 0.31 should be left) and `Common` with the whole first sphere, with warnings alone. `BooleanVolumes.Check`
  now proves such a result wrong (`result.invalid`) where a point of the input it says is inside lies outside the other
  by more than ten times their tolerances: an empty cut, a common or a fuse as large as one input. A right Boolean asks
  no more points than before (none of OCCT's corpus's 3803 is refused by it). The Boolean is then
  made again the ways a wrong result is: the common and fuse of those spheres come back made the other way round, the
  lens and the union to the result's tolerance; spheres of radius 1, 1e-4 apart, are made right with their crossings
  held apart; the cut of the large spheres fails, saying it is empty though the object reaches past the tool. Solids
  within ten times their tolerances of each other are one solid to the check, as before. **What a caller does:**
  nothing; a cut that came back empty there now fails.
- **A Boolean whose result's tolerance grew far past its inputs' says so** (decision 2955): the warning
  `boolean.tolerance-grown` (`BooleanOperations.ToleranceGrown`, new) on a checked `Cut`, `Common` or `Fuse` whose
  result's exact edges' (lines, circles, conics) tolerance is at least 300 times its inputs' and 1e-7 of its size, naming both ("5e-4, grown from its
  inputs' 1e-7"): its faces meet, and its volume and area are sure, only to within it. `BooleanOperations.ToleranceGrowth`
  (new) gives it for a result made otherwise. It is on none of the 3803 Booleans of OCCT's corpus; a T of two cylinders,
  whose crossings' vertex grows, and a hole widened from a tube's bore, whose B-spline sections are approximated to
  1.3e-4, say nothing. **What a caller does:**
  nothing; read it where a near-coincident Boolean's figures matter.
- **The wire correction after a Boolean measures the shorter edge at a vertex** (decision 2953; upstream's 3f3d32d9f3),
  so a wire that crosses itself near a vertex isn't hidden under a grown vertex tolerance.
- **A STEP B-spline whose data can't be a spline's is refused and named, not read as another shape** (decisions 2956 and
  2957; upstream `573b4be651`, extended to surfaces). Knots that go down, which OCCT merged into the knot before (a part
  read as a valid solid of 120.21 mm³ for 124.79, a loft as 333.26 for 344.19, without a word), knots past the
  multiplicities and weights past the poles (ignored), an infinite or huge knot, pole or weight (a free curve of length
  NaN), a multiplicity of 0 or less, multiplicities that overflow or don't fit the poles, and a degree out of range: each
  curve (3D or 2D, Bezier, uniform, quasi-uniform, rational or not), surface (in either direction) and polyline is
  refused, and `Step.Read` names it in `exchange.entity-skipped` with why ("The first says: The knots of a B-spline
  curve go down (9.472135955 then 5)."). A curve, point or surface of a geometric set that makes nothing, which went
  missing without a word, is named the same way, and a free point that isn't finite is no longer a vertex at infinity.
  OCCT's STEP files read as before. **Breaking (loud):** a part with such a curve or surface, which was read as a solid,
  is read as the faces that could be made, with the warning.
- **A STEP face one of whose loops couldn't be made is left out and named** (decision 2961): OCCT made it of the loops
  left, a plane's face without its outer loop being the whole plane (an area of 4E+100). The warning names the loop and
  the face.
- **Every external STEP reference is read, whatever format it names, and what isn't read is said** (decisions 2958 and
  2960; upstream `8f95c78c7c`; the owner's ruling). With `ExternalReferences`, a file that gave "STEP AP242" (or
  another format) in a `SHAPE_REPRESENTATION` read as an assembly of empty parts, without a word; every reference is
  now read, and its file decides by its content. The format is now only the document's item named `data format` (OCCT
  took its first descriptive item, which real files make 'creating system' or the authoring system); one other than
  STEP AP203, AP214 or AP242 is said as information (`exchange.external-references`, a warning). A referenced file
  that isn't STEP data, or gives no shape, and a reference that names no file or no part, which left their parts empty
  without a word, are named with why (`exchange.external-references`, a warning).
- **A real in BREP text is read whole, up to 4,096 characters** (decision 2959; upstream `d9518ceb77`): a number of
  more than 30 characters (another writer's, with more digits than a double holds) was read as two, and the read failed
  with `exchange.malformed`; it now reads. A word longer than 4,096 characters, or one that isn't wholly a number
  ("1.5abc", "one"), which was read as its numeric prefix or 0, is refused with `exchange.malformed`. OCCT's BREP files
  read as before.
- **A bent degree-1 B-spline edge is meshed within its deflection** (decision 2962; upstream's 4dbfdcc448). Its polyline
  was one chord wherever every sample's angle was under the angular deflection: a face bounded by one bent 0.05 over
  1000 was meshed 5 times past a deflection of 0.01, saying nothing. Each sample must now lie within the deflection of
  the chord too. A curve that kept its deflection is sampled exactly as before. **What a caller does:** nothing.
- **A rational weight must be positive and finite** (decision 2963). A Bézier curve or surface took a NaN weight and
  dropped its weights, a polynomial curve for the rational one asked; every rational type took an infinite weight and
  gave NaN points. The makers and copies of all six rational types (`BezierCurve3D`/`2D`, `BezierSurface`,
  `BSplineCurve3D`/`2D`, `BSplineSurface`, their `WithWeight` and `WithPole`) now refuse both. **What a caller does:**
  nothing, unless it passed such weights.
- **2D curve intersections find every crossing after a failed solve** (decision 2964; upstream's 3270746444). One failed
  solve made every later candidate point be skipped: two B-splines crossing 9 times gave 4, as a success. Reached by
  `Curve2D.Intersect`, face classification, 2D offsets and HLR. The chamfer by 0.05 of a loft from a square to a circle
  is now ChFi3d's own (valid, its contacts at the length), where ChFi3d failed for a missing crossing and Kerf's bands
  built it. **What a caller does:** nothing.
- **A cone whose seam's pcurves lean by 1e-8 or more meshes** (decision 2965; upstream's b98a5bf471). It failed with
  `meshing.failed` (`meshing.faces-not-meshed` in a solid). **What a caller does:** nothing.
- **Joined Béziers keep a cusp where their tangents reverse** (decision 2966; upstream's 3270746444): approximated
  section and projected curves no longer smooth it away.
- **`Offset2D` of one circle or arc goes to the side asked, and a wire offset on a plane face keeps its sign** (decision
  2967; #1760, upstream's da3425a05d). A circle on a plane facing −Z went to the wrong side, and `Offset2D(wire,
  distance, plane)` gave an open result on one side for both signs and refused a closed one for one sign
  (`offset.wrong-side`): 12 silent and 8 refused of upstream's matrix. The side is now stated in offsets-features.md:
  outwards for a positive distance on a closed wire, to the right as it runs on an open one. **What a caller does:**
  nothing; a caller that flipped the sign to get round it should stop.
- **SVD skips a zero Givens pair** (decision 2968; upstream's 88cc61507b), where it would divide by zero; no Kerf input is
  known to reach it.
- **A thick solid whose glued shell is open fails, saying where** (decision 2969; upstream's 88cc61507b): `ThickSolid`
  and `Hollow` fail with `offset.shell-open` (`OffsetOperations.ShellOpen`, new), naming how many free edges the shell
  has and near where one is, where OCCT made a solid marked closed that isn't one. A letter "h" tapered and shelled 0.1
  with round joins is one such: it came out in 2 solids, which Kerf.Modeling's shell check refused; the kernel now
  refuses it itself. **What a caller does:** nothing; read the new code where an offset's failure is read.
- **Breaking (loud): a fillet past a convex arc in a plane beside its contour is refused, and `FilletLimit` says so**
  (decision 2974). OCCT built a fillet whose ball can't roll round such an arc: upstream's trefoil slab, lobes of radius
  10, its top loop filleted 10 to 17.75, came back valid and 68 to 1,363 mm³ low, and `MaxFillet` found 17.75. A radius
  past the tightest such arc (or a convex ellipse's tightest curvature) on the contour, by more than the shape's
  tolerance, now fails with `fillet.too-large`, saying the most that fits, each contour judged by its own radius (a
  varying one by its largest); a constant radius within that tolerance above it is taken as the limit, where the fillet
  is right. `FilletLimit` and `FilletSizeLimit` include it, rounded down, so the trefoil's limit is 9.999999645, which
  builds right. A B-spline outline isn't judged yet.
- **A corner shallower than 0.1 radians is rounded or chamfered** (decision 2973; upstream `3f3d32d9f3`). OCCT took
  faces within 0.1 radians as tangent, so such a corner was never rounded, and with other edges the result left it
  sharp without a word. Only an edge stored G1 or more, or tangent within 1e-6 radians, is smooth now, and for a
  fillet of radius r, one within √(8e-7/r) radians, whose fillet would differ from it by under 1e-7, is left out too. A prism or
  revolution codes a profile's corner G1 only within 1e-12 radians (it was 0.1 degree), which changes the smooth edges
  of their meshes and drawings where a profile has such a corner.
- **Breaking (loud): an edge a fillet or chamfer would leave as it is fails it, named** (decision 2972), with the new
  code `fillet.not-rounded` (`FilletOperations.NotRounded`): one that bounds one face only. A smooth
  edge asked for is still left out without a word.
- **A closed fillet's surface no longer carries a C0 knot inside it** where its loop's ends meet G1 but not G2
  (decision 2975; upstream `f2929057ea`).
- Upstream's fixes for a collapsed fillet normal and section (decision 2971, `3f3d32d9f3`) and for the two-corner
  fillet's check of its edge (decision 2976, `9065615d8f`) are taken.
- **A valid face's boxes hold it on every kind of surface** (decision 2977). A face whose pcurves run past its
  surface's bounds is the surface there, but `BoundingBox()` stopped at the bounds unless the surface was a B-spline or
  Bézier patch or a sweep of a spline curve: a trimmed cylinder's or cone's face, an offset trimmed plane's, sphere's or
  torus's, an offset sphere's past a pole, and the faces of revolutions and extrusions of trimmed or offset curves were
  short by up to 1.5, and by up to 20.8 on an offset rational spline. Every kind now reads the range the face's pcurves
  reach; a face inside its bounds is bounded as before, to the bit.
- **A face's optimal box is cut back to its edges only where that is proved** (decision 2977).
  `BoundingBox(optimal: true)` (and modeling's `Bounds()`) cut a side back to the face's edges wherever a sampled search
  found no extremum of the surface beyond them, which proves nothing: an offset spline's face was 0.118 short. A side is
  now cut only where no interior critical point of that coordinate is proved to lie beyond the edges (B-spline and Bézier
  surfaces and offsets of them, spheres and tori); otherwise it is the surface's box over the face's range. **What a
  caller sees:** optimal boxes that held mostly stay as large or grow: of a sweep of 638 that held, 241
  grew, 99 by more than 0.5 and the most 4.7 (12% of the face's size), mostly faces of revolutions, for which no cut is
  proved yet, and 33 shrank a little, where the proof cuts a side the old search left, every one still holding its face; build123d's `box_and_sphere` box is now ±2.5 in x and y where the solid reaches ±2, and a filling
  surface's face with a hole is boxed down to −5.12766 where the face stops at −5.11339. A proof that classifies a
  face's region will tighten them.
- **A box query returns a box, and says when it is coarser** (decision 2977). A face of an offset surface whose normal
  isn't defined somewhere on it (an offset of a turned line or a cone across its apex, of a turned parabola or
  hyperbola) could throw from either box; its optimal box is now its loose box there, and its loose box the whole space
  where that can't be had. Each such face is reported by the warning `measurement.box-fallback`: on the new
  `CheckedBoundingBox()` (a `Result<BoundingBox>`, `MeasureOperations.BoxFallback` its code), on modeling's `Bounds()`,
  and on every engine operation's result. Only an undefined value or derivative falls back; any other failure throws.
  A box that is the whole space where its face is finite (a spline continued through a zero of its weight, a surface
  that can't be evaluated where its box is read) is reported the same way; it was silent. A box is never short of a
  face: it holds each, coarser where one falls back.
- **An offset cone's box holds it past its apex** (decision 2977). Past the apex an offset cone is evaluated two ways,
  2d apart: through its equivalent cone as made, and through its normal once reversed or transformed. Its boxes held
  only the first, and a reversed offset cone's face across its apex was 0.84 short; a range past the apex is now bounded
  by the basis grown by the offset, which holds both.
- **An offset of a turned line or a cone is bounded by its edges only where it is ruled** (decision 2977): where the
  line is parallel to the axis, or the face is proved off the apex (and, for a cone, on its reference nappe). An offset
  of a turned skew line (a hyperboloid) isn't ruled, and is now searched.
- **A seam with one pcurve is found through STEP's noise** (decision 2977). A face whose seam has one pcurve where it
  needs two was read as valid where its arcs' pcurves ended 1e-7 short of the period or ran past it; such a face is now
  bounded as decision 2748 bounds a face with an edge it can't read.
- **An area, volume, centre, inertia or length over a spline with a short span or an extreme weight is right, or fails
  saying so** (decisions 2978 to 2982). The adaptive integration put no point in a span short beside its neighbours, or
  near the end of a rational span whose weights differ widely, and its two Gauss orders, and the confirmation's finer
  integrations, agreed without it: a prism of a cubic with the span 0.995 to 1 measured 2.3% low, a revolved polyline with
  a span of 1e-5 79% low, a quintic's edge length 20% short, a conic of weight 1e8 12% low, each a success. It now breaks
  at every knot of a face's surface or its basis (an extrusion's, revolution's or offset's), at points graded towards the
  ends of such a rational span, and where a face's boundary crosses the surface's spans; an edge's length breaks at the
  curve's knots; a swept or offset face is integrated with as many points as its basis's degrees ask; a face's inertia is
  confirmed as its mass and centre are; and a measure whose faces' differences from the figures that confirmed them could
  add up to more than half its tolerance of the whole is measured again finer (a loft crater's offset was 2.1e-6 out at the
  default 1e-6), failing with `measurement.unconfirmed` where that doesn't settle it. `IntegrateVolume`, `IntegrateArea`,
  `CentreOfArea`, `MassProperties`, `Measure`, `IntegrateLength` and `Kerf.Modeling`'s measures move where they were out,
  and in their last bits on extrusion, revolution and offset faces of splines, rational ones and faces whose boundary
  crosses a B-spline surface's knots; the Booleans', offsets', sweeps', chamfers' and fillets' checks read the new figures.
  The weight-1e-8 revolved conic of offsets2's review (1807.46 for 1864.01) was the measure, not the solid.
- **`UseTriangulation` measures a face that carries no mesh as `Tolerance` says** (decision 2981): it took OCCT's fixed
  Gauss points for those faces, up to 76% out on a spline with an extreme weight, so with a tolerance it can now fail
  with `measurement.unconfirmed` as any confirmed measure can. A face with a mesh is still measured on it, and
  `Tolerance = 0` is still OCCT's fixed points, unchecked: it can be far out on such splines (decision 2983).
- **Lengths along a curve and points by length are right on such splines, and never past the curve's end** (decision
  2986): `EdgeCurve.Length`, `EdgeCurve.LengthBetween`, `WireCurve`'s, `Curve3D.LengthBetween` and `ParameterAtLength`
  were up to a fifth short on a quintic with a short span, and `ParameterAtLength` could return a parameter past the end,
  so Kerf.Modeling's positions by length and `TrimToLength` landed wrong. A length within the curve now always gives a
  parameter within its range, and a length past the end one past it, run on along the curve as before; where a spline's
  extension turns back and the search comes back within the curve, `ParameterAtLength` throws an
  `InvalidOperationException` with the new `measurement.length-past-end` (`MeasureOperations.LengthPastEnd`,
  `Diagnostic.FromException`; decision 2988), which Kerf.Modeling's positions and trims by length return as a failure. A
  walk from outside the curve's range, or along a periodic curve, is as it was. A spline's search may still be held at
  its end, as on the base, and then the end itself is returned: a length past the end isn't sure to land past it, so
  `Edge.PositionAt` past 1 and `TrimToLength` past the edge's length can give the end, shorter than asked.
- **Breaking: a loft whose consecutive sections are matched mirror-wise fails with `construction.loft-folds`, on every
  platform** (decision 2989). The loft matches each section's edges and starting point to the next one's; in a closed ring
  it can match a section to the next one turned over, so the surface between them turns inside out and crosses itself.
  A ruled ring of five hexagons was built and valid on Windows at 1,853 mm³ where its segments hold 9,266 (the Mac
  refused it, by the luck of its rounding), and so were ruled rings of five squares and four hexagons and smooth rings of
  three squares and three triangles. The check now reads the sections as matched, which no rounding decides. It runs
  after the loft's other checks, so a loft they refused fails as before, with the same code and message: two sections in
  one plane (half a ring apart, or a closed ring of two) still fail `construction.no-volume`. **What a caller does:** a
  loft built before and refused now fails `construction.loft-folds`, the code a folded loft already had; no loft refused
  before changes its code.
- **Breaking: an approximation kept past its tolerance where no operation watches for it is refused with
  `geometry.conversion-inexact` as an error, thrown as an `ArithmeticException`, where it threw `InvalidOperationException`**
  (decision 2990). `Diagnostic.FromException` gives the error, with `largest` and `tolerance`, and `IsKernelFailure` is true
  for it, as for an unconfirmed measure. Booleans now watch the whole of their work, so a fit past its tolerance in their
  volume check or retries is a warning on the result, as in the Boolean itself. **What a caller does:** where it caught
  `InvalidOperationException` from a kernel member for this, catch `ArithmeticException` or read the code; no route was
  found to throw it from the public API with a real input, but the call graph has them. Where the fit's distance couldn't
  be bounded, the message says so ("kept by an amount that couldn't be bounded within its tolerance").
- **Known gap: a sweep through two or more sections names the wrong edge along the path for two vertices of each
  section** (decision 2996). In the history `Construction.Sweeps.Sweep` returns, the two vertices of each section's first
  edge generate each other's edge along the path; the other vertices, every section's edges and the caps are named
  right, and through one section every vertex is right. A selection Kerf.Modeling builds on that history
  (`ModelHistory.FromHistory`) takes the same wrong edges for those vertices; its own sweep through sections keeps no
  history, so its selections don't meet it. **What a caller does:** where it needs the edge along the path from a
  section's vertex, find it from the geometry (the edge through the vertex) until the fix.
- **Breaking: `Wire.FromEdges` fails on an edge that doesn't meet the wire so far, where it left the edge out** (decision
  3000). It takes the edges in the order given, each meeting the wire the edges before it make, as OCCT's
  `BRepBuilderAPI_MakeWire` adds them one by one; but OCCT's builder leaves out an edge that doesn't and is done again
  once a later one does, so a square's four edges given out of order came back as a wire of three, open, with no
  diagnostic. It now fails with `construction.disconnected-wire` at the first such edge, never leaving one out. The
  message names the edge by its index (from 0) and says how far each of its ends is from the wire's open ends ("Edge 1
  doesn't meet the wire of edge 0: its ends, at (10, 10, 0) and (0, 10, 0), are 10 and 10 from the wire's open ends at
  (0, 0, 0) and (10, 0, 0)…"), and points to `Wire.Connect` for edges in any order. New: the failure's values `edge`
  (the index) and `gap` (the nearest of those distances), and the edge as its shape. Edges that meet in order make the
  same wire as before. **What a caller does:** nothing, if its edges meet in the order given; otherwise pass them to
  `Wire.Connect`, or put them in order.
- **Breaking: a STEP read that gives nothing fails, saying why** (decision 3001; the owner's ruling of 7 December 2026,
  amending decisions 2308 and 2315). `Step.Read` and `Step.ReadAsync` of data that parses but gives no shape (no face,
  edge or vertex in the model) fail with `exchange.nothing-done`, now also `Step.NothingDone`, where a model of empty
  parts was a success: an empty success looked like a valid model of nothing. The message says why: the data holds no
  product or shape representation to read (how many of its entities are of types the reader doesn't support, naming
  them), every entity is of such a type, or its roots for transfer, how many and of which STEP types, gave no shape, and
  how many failed, with the first failure's text; the values `entities` and `roots`. The read's warnings come with the
  error (`exchange.entity-skipped` naming what was left out). A read that gives some shapes and leaves others out is a
  success with its warnings, as before. A model of tessellated faces, which have no vertices, is no longer called empty
  in `exchange.entity-skipped`'s message. **What a caller does:** treat the failure as it treats any failed read; a
  caller that tested a model for emptiness after a successful read can drop the test.

## 0.9.0

- **Silent wrong answers fixed:** a public `Cut` of a long threaded part that left material behind as a success
  (OCCT #1671); a distance between edges that missed a second place of its minimum (#305); a curved face thickened past
  its centre, which gave a wrong solid (Swarf's request 11); hidden-line outlines that ran back on themselves (#1699),
  and edges drawn visible behind material (#575, a fillet's outline in a counterbore).
- **New:** `DrawingOptions.CheckVisibility`, off by default, checks a drawing by sight lines and fails one it finds
  wrong. Chamfers at their limit are built at non-square corners of three edges.
- **Quicker or leaner:** fillets round a re-entrant corner about a third quicker on 4 processors (their bytes up to
  14% more on 24); fillets and chamfers next to curved faces allocate less (the shaft gauge's chamfer 54% less). A
  Boolean's clean takes longer, about 6% of a complex Boolean, to give joined spline edges true tolerances.
- **Checked on Windows, Linux and macOS** on every pull request (`kernel/docs/ci.md`).


- **Fillets and chamfers next to curved faces allocate less,** with the same results: ChFi3d's test of tangency no
  longer makes new objects at every sample of an edge. A chamfer of 96 rims running into fillets (the shaft gauge's)
  allocates 54% less, and the whole gauge build 4% less. Booleans of solids allocate 1% to 2% less, no longer mapping
  their solids' vertices and edges for internal shapes when there are none, and a parallel Boolean's threads no
  longer queue on the progress indicator when nothing listens to it (kernel decisions 2570 to 2573).
- **Chamfers at their limit on a convex solid of flat faces are built at corners of three edges that aren't square,
  where OCCT fills the corner with a plane,** as below the limit: a hexagonal or pentagonal prism's corner of an upright
  and two top edges, and every edge at half its sides' width; a square pyramid's base corner, where OCCT made something
  not closed; a tapered box's top corner and every edge. Each is valid and carries on from OCCT's results below it. A
  corner OCCT fills with a curved surface (a triangular prism's, a rhombic prism's acute one) and a vertex of four
  chamfered edges still fail at the limit, saying the case can't be built yet. Of the limit sweep's 28 refused cases, 7
  are built and 21 still refused, each with its cause (kernel decisions 2628 to 2630).
- **Fillets round a re-entrant corner build about a third quicker on 4 processors,** with the same results to the bit:
  where two straight edges meet round the inner corner of a plane (an L's top loop), Kerf builds the fillet itself
  (decision 2559), and its two Booleans now run in parallel. An L's top loop at 1 took 79 ms and now 51 on 4
  processors, for 2% to 5% more bytes; on 1 processor nothing changes. The same holds where Kerf builds corners and
  slanted ends once ChFi3d has failed (kernel decisions 2639 to 2642).
- **An offset that OCCT's join leaves without a shape fails with a result, where it threw.** `Offset` of a prism over a
  periodic B-spline with a corner at its seam, inwards, threw `InvalidOperationException` ("Something needed is
  missing: the shape is null") out of the result's check, as did a cylinder offset inwards by its radius and a box with
  a hole offset outwards past the hole's radius. Now these, and a hollow solid the same way, fail with `offset.failed`: "The offset couldn't be built: it made no shape.", with the check on or off (kernel
  decision 2634).
- **`Curve2D.Intersect` gives a crossing once where it gave it twice** (OCCT #402). A straight degree-1 B-spline crossed
  by a line at one of its knots gave two hits 1.7e-11 apart, one from each span; now hits within the tolerance of each
  other, with each curve within it between them, are one. A curve that passes through the same point twice still gives
  both (kernel decision 2633).
- **A curved face thickened past the centre it curves about is refused, saying the most that fits, where it gave a
  wrong solid without a word** (Swarf's request 11). A cylinder's round face of radius 5 thickened inwards by 6 came out
  as the tube of 4 inwards, valid; now `Thicken` fails with the new `offset.too-large` (`OffsetOperations.TooLarge`):
  "The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where it
  closes up on its axis." Cylinders (a hole's wall into the hole too), spheres and a torus's tube are refused at their
  radius and past it; a cone's narrow end and a torus's inside (outwards, at R − r) only past it, as the limit builds;
  a freeform face past the tightest bend found at points across it. An `Offset`, `ThickSolid` or `Hollow` of a solid,
  or a shell of several faces thickened, that keeps a face moved past its centre fails with `offset.too-large`,
  carrying what was made: a cylinder hollowed inwards by more than its radius did; offsets that rightly lose such a
  face, as a rounded box's edges inwards past their radius, build as before. Within 1e-7 of a cylinder's, sphere's or
  tube's radius is now at it, and refused (kernel decisions 2578 to 2584).
- **A Cut of a long threaded part no longer leaves material behind as a success** (OCCT #1671). A rod with a ridge swept
  along 17 to 18 turns of a helix, its two flats cut along it: at one of twelve phases over a pitch the `Cut` was a
  success that left one flat's material in place (1963.408 for 1901.671) and the `Common` was half what it should be,
  so the two agreed and the volume check passed; at five more the cut failed with `result.invalid`. The section of the
  rod's cylinder with the ridge's flanks was walked with steps of a thousandth of the flank's range, 0.33 apart on a
  flank 330 long, and came out 1.1e-4 off its faces. Now, against a cylinder, a surface that isn't elementary is walked
  no further a step than a twentieth of the cylinder's radius along its longest isoline: the sections are within
  2.2e-7, and every phase's cut and common are successes, right to the volumes worked by hand. On a face of ordinary size
  OCCT's own step is the shorter, and is kept. The same step mends OCC27950: `Surface.Intersect` of a cylinder and a long offset surface gave 5 to 10 lines where 4 were right at five of eight trims, and now gives 4 at every trimmed one (kernel decision 2653).
- **A Boolean's or `Unify`'s result no longer has edges further from their faces than their tolerance where spline edges
  were joined.** Joining a chain of spline edges into one, as a Boolean's result is simplified and as `Unify` does with
  `ConcatBSplines`, gave the joined edge curves on its faces whose distance from its curve was measured at sample points
  only: on the threaded rod above, edges of tolerance 1e-7 were up to 1e-5 off a face, invalid to `Validate` with
  `Exact`. Each joined edge's tolerance is now raised to the distance measured as the exact check does, where that's more
  (kernel decision 2654).
- **A hidden-line outline no longer runs back on itself or leaves its face** (OCCT #1699). The exact method fitted each
  outline it walked on a curved face with a spline that could double back between the walked points and leave the
  surface, and kept it: on the issue's face seen along -X two outlines turned back and were 2.1e-2 off the silhouette.
  Now a fit that doesn't follow the walked points is the polyline through them, OCCT's own fallback; the corpus's
  drawings keep every fit they made (decision 2647).
- **`DrawingOptions.CheckVisibility` checks an exact drawing by sight lines; off by default.** With it on, the middle of
  each line is joined to the eye and intersected with the shapes' faces; a line drawn visible that a face covers, or
  hidden that none covers, by its sight line and the two beside it, makes the drawing a failure,
  `DrawingOperations.VisibilityWrong` (`drawing.visibility-wrong`), that carries the drawing (`TryGetInvalid`). It finds
  OCCT #575's part wrong along +X and a fillet in a counterbore drawn visible through its plate. It adds about a fifth
  to a drawing's time and two fifths to its allocations, so it is off until the owner decides (decisions 2648 to
  2652).
- **A distance between two edges gives each place the minimum is reached; fixes a silent incomplete answer** (OCCT
  #305). Two edges on offset ellipse arcs that cross twice gave 0 with one solution, the other crossing missing, as
  natively: the curve–curve search estimated its Lipschitz constant at a tenth of the curves' slope and stepped past
  it. Now, where that happens, the places the distance could still reach its minimum are found by a bound on the
  curves' speeds, and the minimum is looked for in each one the search didn't reach. `Distance`'s `Solutions` gain the
  places that were missing, after those given before, which are unchanged, as is `Value`: both crossings there, the
  two touches of a circle inside an ellipse, all four crossings of a circle and an ellipse. Only edges whose curves go
  to that search (an offset curve, an ellipse against anything but a line or circle, a B-spline) can change, and only
  where the search's constant was cut (kernel decision 2643).
- **A fillet's outline ending tangentially on a face's edge is hidden behind the face** (decision 2657). The exact
  hiding read the end of an outline fitted to a quarter circle, which overshoots the face's edge by a hair, as entering
  the face, and drew the outline visible with the face in front of it: Bento's example 10 (a plate whose hole's top
  edge is filleted) from the front, the right and four other side views showed the fillet through 30 to 40 of plate,
  natively too. Now, where an edge ends on a face's edge almost tangentially, the side of that edge it lies on just
  inside its end decides.
- **An edge under the boundary between two faces that both cover it is hidden** (OCCT #575, decision 2658). OCCT
  hides by one face at a time, and neither face hid an edge lying exactly under their common edge in the view: #575's
  part, symmetric about x = 0, drew its far edges visible behind 11 to 12.5 of the part, on top of their mirror images.
  Now the lines of sight either side of such an edge are tested against each face, and the edge is hidden once both
  sides are covered; the picture is the same, the visible and hidden lines right. Of native OCCT's recorded hlr
  drawings, one changes this way (bus1 from the front: the far axle's top under the near one's). #575's short outline
  stubs on its wavy faces are still drawn visible a little behind the part (decision 2659).
- **A chamfer's time limit holds with the thread pool busy** (decision 2662). `ChamferOptions.TimeLimit` was kept by a
  timer, whose callback needs a free thread-pool thread: with every one busy (other parallel work in the same process),
  the construction ran seconds past its limit, or finished and was returned as a success where the option says it fails
  with `fillet.time-limit`. Kerf's own construction now also reads the clock at each of its steps, and stops at the first
  past the limit. Chamfers that finish within their limit are unchanged.
## 0.8.0

- **Fillets and chamfers at their limiting sizes:** a size within tolerance of its limit is the limit, for chamfers as
  for fillets, and the limit a refusal states is the real one. Built at their limits where they failed before:
  chamfers whose faces close to a point or a line (a box's every edge, its top loop, a corner), fillets and chamfers on
  prisms whose faces aren't square, walls used up between two rims, convex and concave edges together, and a rim's
  chamfer, each checked by its volume. A sweep of 254 limit cases builds 226 and refuses 28 loudly, none wrong.
- **Wrong results fixed:** a fillet round a re-entrant corner (an L's inner top corner) was mitred, valid and wrong; it
  now rolls round the corner, or fails where it can't. A chamfer or fillet at a corner of two different face angles
  could grow with its size past a point; the chamfer is built right and the fillet fails.
- **Breaking:** the packages carry IL only: an application wanting faster startup sets `PublishReadyToRun`. Some
  fillets that returned a mitred corner now fail (OCCT #1430's part).


- `tools/pack-nuget.ps1` packs Kerf.Sketching, on its own version line, with the five packages or alone
  (`-Packages All`, `Kerf` or `Sketching`; `-SketchingSuffix`; `-SketchingDependsOn` and `-DependencySource` when it is
  packed alone), always depending on a Kerf.Modeling that exists, and checks every package's Kerf dependencies in its
  nuspec. Its smoke test also solves sketches with Kerf.Sketching, to the same bits in every build of the smoke test
  (decision 2497).
- **A chamfer's length within tolerance of its limit, either way, is the limit, as a fillet's radius is.** On a circular
  rim a chamfer built at its limit and failed a hair past it: a cylinder of 5 by 10, its top rim chamfered 5, is a cone
  on a cylinder, but 5 + 1e-9 failed. It now gives the same cone, and so do the cone's base, a truncated cone's rims, a
  blind hole's floor and a boss's top. On straight edges, a hair short of a face's width now gives what the width does:
  10 − 1e-9 on one edge of a 10 mm cube is half the cube, where it failed; where the width can't be built yet, a hair
  short of it now says so too, where it built a sliver face 1e-9 wide. **Changes results that worked:** those slivers,
  and a rounded outline's chamfer within 1e-7 short of its arcs' radius, now fail as at the limit (decision 2523).
- **What a chamfer that doesn't fit says fits is the real limit.** Past both an arc's radius and a face's width, it said
  the arc's: on a cylinder of 5 by 4, a chamfer of 20 on its top rim said 5, and at 5 it then said 4. It now says the
  less, 4 for the top rim and 2 for both rims, as a fillet does; three such cases said a limit at which the result was
  broken (decision 2524).
- **Breaking: the packages carry IL only,** in `lib/net10.0`, the same files on every platform, and no longer the
  ReadyToRun build for Windows x64 in `runtimes/win-x64/lib/net10.0` that 0.7.0 added. This is the third change to the
  packages' layout in three releases: 0.3.0 to 0.6.0 carried only that build, in `lib`, which didn't load elsewhere;
  0.7.0 carried it beside the IL; 0.8.0 carries the IL alone. No code changes. The packages are a quarter of their size
  (the five 34.2 MB to 8.9 MB), but a fresh process now compiles Kerf with the JIT as it goes, so on Windows x64 the
  first operations are slower, by about a third of the opening of Bento's examples. **An application that wants faster
  startup sets `PublishReadyToRun` when it publishes** (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`, or
  `<PublishReadyToRun>true</PublishReadyToRun>` with a `RuntimeIdentifier`), which compiles Kerf ahead of time with it,
  for whichever platform it publishes for; adding `--opt-cross-module:*;--Ot` as `PublishReadyToRunCrossgen2ExtraArgs`
  compiles Kerf as 0.7.0's build was. A host that copied `runtimes/win-x64` out of the packages itself takes `lib` now
  (decisions 2537 and 2539).
- `tools/pack-nuget.ps1` packs IL only, and `-NoReadyToRun` has gone. It checks each package holds exactly the files
  expected, runs its smoke test's linux-x64 and osx-arm64 builds too (on Windows x64's runtime), and publishes the smoke
  test with `PublishReadyToRun` to check an application still compiles Kerf ahead of time, solving Kerf.Sketching's
  sketches to the same bits in every run. `tools/release-check.ps1` compares the last release and the candidate JIT
  against JIT, as their packages' layouts differ, or with `-ReadyToRun` both published ReadyToRun (decisions 2539 and
  2540).
- **Chamfers at their limit where faces close to a point or a line are built,** on a convex solid of flat faces with
  one length on both faces: a 10 mm cube with every edge chamfered 5 is the octahedron of its faces' centres, its top
  loop at 5 a pyramid on a 10 × 10 × 5 box, two or three edges at a corner at 10 what's left past those planes, a box's
  top that isn't square a hip roof, a prism's or a pyramid's loop a pyramid. All failed, saying the chamfer couldn't be
  built yet or wasn't valid. They're cut by the chamfers' planes in one Boolean and proved by the volume and area of the
  planes' polytope, worked out apart from it; within the tolerance either way they give the same. A corner of three
  chamfered edges that aren't square to each other, which ChFi3d fills another way, still fails at the limit, saying it
  can't be built yet (decision 2554).
- **A chamfer's limit on a flat face whose edges it steps in is where they close up,** not only a four-sided face's
  width: a regular hexagon's top at its apothem, a triangle's at its inradius, a triangle's one edge at its height over
  it. `ChamferLimit` and `ChamferSizeLimit` give it, and past it `Chamfer` refuses before ChFi3d, as past an arc, saying
  "the most that fits is 4.330127019, where its edge on a face beside them closes to a point". A hexagonal prism's top
  loop said 8, its sides' height, and every length past the apothem failed; eight of the limit sweep's were wrong. **Changes what
  failures say:** past those limits the chamfer failed already, saying only that it failed (decision 2555).
- **Fillets and chamfers at their limits on prisms whose faces don't meet at right angles.** A face that's a convex polygon
  (a triangle's or a hexagon's top) now limits a fillet or chamfer where the contact lines of the edges on it leave nothing
  of it: a hexagonal prism's top loop at its apothem, a triangle's at its inradius, one top edge at the top's furthest
  corner from it. The limit said was the sides' height or another face's width, and wrong: a hexagon of radius 5, 8 high,
  said 8 for its top, which is used up at 4.330127019. `FilletLimit`, `ChamferLimit` and the refusals say the real one.
  **Changes a result that worked:** that top at 4.4, which ChFi3d built with no top face left for the fillet to be tangent
  to, is refused, saying 4.330127019 fits (decision 2560; with units 18C and 18E, one rule: decision 2557).
- **At those limits they're built**, each checked by its volume and area from the planes: a triangular prism's every edge
  to a capsule, its top loop to a point, three edges at a corner, one top edge whose fillet runs out through two faces at
  each end, and chamfers on straight edges apart on a convex solid, which are plane cuts (also below a limit, where ChFi3d
  fails, as on an obtuse triangle's top edge from 3.99). A corner's ball now reaches a sharp corner, where it left the tip
  as a separate solid. Only failures change; chamfers whose faces meet at a point are still refused at their limits
  (decision 2561).
- **Two fillets or chamfers that meet at a corner at different angles are checked, and a wrong result fails.** On a
  hexagonal prism, an upright edge and a top edge at one corner, chamfered 4.4, gave a valid result with more left than a
  chamfer of 4.3 (and a fillet the same). The chamfer is now built from its planes (unit 18C's construction), and the
  fillet fails, saying the result is wrong there and giving both volumes. Where it's
  right, nothing changes (decision 2562).
- **A rim's chamfer at its limit is built, as its fillet is, by a turned tool checked by Pappus.** Where a chamfer uses up
  the wall between two rims or a disc to its centre, ChFi3d can't build it: a cylinder of 5 by 4 with its top rim
  chamfered 4, or both rims at 2, failed saying it couldn't be built yet. It now builds (a cone down to the bottom rim on
  a disc of 1; two chamfers sharing the wall), as do both rims of a cylinder of 5 by 10 at 5 (two cones base to base, of
  volume 2·π·25·5/3), of 8 by 10 at 5, a hole's two rims at half its wall and its top rim at the wall's height, a blind
  hole's top rim at its depth, and a boss's root at its height (decision 2556).
- **Convex and concave edges at a limit together are built,** the concave ones' tools added and then the convex ones'
  cut, checked together: a blind hole's top rim and floor sharing its wall, a boss's top and root, fillets or chamfers,
  and an L's or a T's upright edges where they use up its arms' ends. **Rims mixed with other edges,** where the fillet as
  one fails, are rounded rims first, then the rest: every edge of a plate with a hole, at half its thickness (decision
  2556).
- **A flat face that turns back into itself limits a fillet or a chamfer by its arms,** between an edge and a parallel
  edge facing it: an L's top loop, its arms 6 wide, fits 3, where it said 8, the height of its sides, and the fillet
  builds at 3. With 18C's insets this is one rule: a four-sided face has its width, a convex face its inset (now for
  fillets too: a hexagonal prism's top loop fillet fits its apothem, and builds there), and any other face of straight
  edges its arms. At such a limit ChFi3d isn't asked for a fillet, only Kerf's own constructions; a chamfer at an arm
  can't be built yet (decision 2557).
- **A chamfer past a face's width that ChFi3d builds broken says what fits,** "the most that fits is 5, …", first, where
  it said only that the result wasn't valid (decision 2558).
- **Fixes a wrong result: round a re-entrant corner, as an L's top loop at its inner corner, a fillet was valid and wrong
  in 0.7.0,** ChFi3d mitring the two fillets where the ball pivots: an L 20 by 20, arms 6 wide, 8 tall, its top loop at 1
  was 1615.215334 and is now 1615.235908, the plan inset by the radius layer by layer, with a torus at the corner. Kerf's
  construction is taken in ChFi3d's place there; it costs some twenty times the bytes on such a corner (2.56 MB to
  53.3 MB on that L), the owner's choice, and is to be made cheaper. Fillets with no such corner don't pay it. Where it can't build every edge asked, the edges at
  such corners are built by it and the rest then as usual, as an open box's rim, round its pocket and its outside. **Where
  Kerf's construction can't build such a corner** (radii that differ there, or arcs beside it, as OCCT #1430's part), the
  fillet now fails, naming the corner, where it returned ChFi3d's mitre: **changes results that worked, which were
  wrong.** Every edge of an L or a T, whose concave upright edge rounds the corner, was right and is unchanged (decision
  2559).
## 0.7.0

- **Kerf runs wherever Swarf does:** the packages load on Linux, macOS and Windows on Arm (IL in `lib`, the Windows x64
  ReadyToRun build in `runtimes/win-x64`), and in the browser under WebAssembly AOT, 4 to 7 times quicker than
  interpreted, and with threads where the browser has them (found at run time; at most four for now).
- **Fixes:** a chamfer that ran on to a vertex where its faces meet smoothly threw from an empty `Max`, or said "try a
  smaller length" where no length helps; it now fails with `fillet.tangent-end`, and no stripe is dropped silently.
  `BooleanOperations.Split` and `Partition` simplified their pieces back together by default and so could return the
  input unsplit; they now keep the pieces.
- **Speed is level with 0.6.0:** Bento's examples recalculate in 259 ms (0.38x native) and open in 538 ms (0.58x); the
  release check against 0.6.0's packages finds no case more than 7% slower (the enclosures 1 to 3%).
- **Breaking:** `Split` and `Partition` no longer simplify; the kernel's locks are plain objects, not
  `System.Threading.Lock` (internal); the packages' layout changed (a host that copies assemblies out of the packages
  itself takes `runtimes/win-x64` on Windows x64, or gets the IL).

- **The packages load on Linux and macOS.** From 0.3.0 to 0.6.0 each package's only assembly was compiled ahead of
  time (ReadyToRun) for Windows x64, and .NET refuses such an image anywhere else: on Linux and macOS, and by the same
  checks on Windows on Arm, the first use of Kerf threw `BadImageFormatException`. Each package now carries plain IL,
  for every platform, in `lib/net10.0`, and the Windows x64 build in `runtimes/win-x64/lib/net10.0`, which .NET picks
  on Windows x64 with nothing to set, in an app built for no runtime (`dotnet run app.cs` included) as in one built for
  `win-x64`. A host that copies the assemblies out of the packages itself, rather than through NuGet's restore, gets
  `lib`'s IL unless it takes the `runtimes/win-x64` copy on Windows x64: Kerf runs either way, more slowly at first on
  IL (decision 2466).
- **A chamfer that runs on to where its faces meet smoothly fails saying so, and no longer throws** (decision 2467; Swarf's requests 4 and 5): a chamfer carried along edges tangent to its own to a vertex whose other edges are all between faces tangent to each other, as a box's vertical edges after its top was filleted, fails with the new `FilletOperations.TangentEnd` (`fillet.tangent-end`), naming the vertex and how many more, saying another length is unlikely to help and that chamfering before filleting does, with the edges as its `Shapes` and ChFi3d's failure after it, where it said only that the chamfer couldn't be built. At some lengths (0.2 on a box of 30 by 20 by 10 with fillets of 2) Kerf's own construction set aside every stripe and threw `InvalidOperationException` from an empty `Max`; it now gives up on any stripe it sets aside and can't build its own way, so the chamfer fails. Where it builds (0.5 and 0.6 there) it's unchanged.
- **Kerf runs under WebAssembly AOT** (`RunAOTCompilation=true` on browser-wasm): 0.6.0 failed there at the first
  Boolean or fillet with "function signature mismatch". Fillets, chamfers, Booleans, lofts, sweeps, shells, meshing,
  STEP and hidden-line drawings run, with the desktop's results, about 4 to 7 times quicker than under the interpreter
  (measured in node). The vectors, matrices, boxes and small fixed arrays inside the engine keep their numbers in plain
  fields rather than `[InlineArray]`, which Mono's AOT compiler mishandles ([dotnet/runtime#137577](https://github.com/dotnet/runtime/issues/137577)); results and
  desktop speed are unchanged (decisions 2468 to 2470).
- **Fixed:** `BooleanOperations.Split` and `Partition` returned their pieces joined again by default (a face split by
  edges in it came back whole, a success), as `BooleanOptions.Simplify` unified them; they now never simplify (decision
  2473).
- **Threads in the browser:** Kerf's parallel loops (meshing, the Booleans' intersections) use threads in a WebAssembly
  application built with `WasmEnableThreads`, found at run time (.NET 11's `RuntimeFeature.IsMultithreadingSupported`,
  or a thread started once on .NET 10), and stay serial in a single-threaded build, as before. A thread that may not
  block (one serving a synchronous `[JSExport]` call with `jsThreadBlockingMode` `ThrowWhenBlockingWait` or
  `WarnWhenBlockingWait`) runs the loop itself. The results are the same to the bit either way. Measured in headless
  Chrome, interpreted: a mesh about twice as quick on threads; a Boolean level after its first run. In a browser the
  loops run on at most four threads for now, where a thread for each processor slowed the Boolean; the cap is to be tuned
  once AOT with threads is measured. The kernel's locks are plain objects again, as `System.Threading.Lock` fails under
  contention in .NET 10's multithreaded browser runtime (decisions 2474 to 2478).

## 0.6.0

- **A correctness release: no silent wrong result Kerf knows of.** Every result OCCT's issue list, its test corpus and
  upstream's fixes since 8.0.1 showed wrong but returned as a success is now right, or fails saying why (decision 1742).
  A Boolean is checked at points of its inputs' faces and by volume; one proved wrong is made again (the other way round,
  then with fuzzy values up to a thousand tolerances, `boolean.fuzzy-value`) and fails if nothing makes it right, as does
  one whose faces don't close. Areas, volumes, centres and inertia are right to the precision asked on swept, offset and
  B-spline faces, or throw `measurement.unconfirmed`. A 2D offset that crosses itself, is left open, isn't at its
  distance or lies on the wrong side is refused. `Step.Read` warns of invalid faces and of entities it couldn't read.
- **More fillets and chamfers build, each proved:** fillets whose radius changes along the edge, on the rolling ball's
  surface; fillets at seams, a cone's apex, crossing cylinders and equal tees; chamfers on B-spline faces, at corners of
  mixed edges and at the corners of open shells, where OCCT fails. A chamfer Kerf builds itself is proved by its volume
  and refused where the proof would be too weak; `ChamferOptions.TimeLimit` sets its limit per call.
- **Parallel volumes, as a caller chooses:** `ParallelVolumes` on the options or as a scope, the figures the same to
  the bit.
- **Speed, against 0.5.1's code:** filleting and chamfering every edge about a third quicker with 37% fewer bytes;
  complex Booleans 8% quicker with 10% fewer bytes; 24 copies of Bento's examples built side by side 9% quicker. Bento's examples
  recalculate in 266 ms (native OCCT 8.0.1: 685 ms) with 105 MB, from 117, at
  [the release's run](docs/benchmarks/2026-11-14-e789c8546.md). Against 0.5.0's packages: the shaft gauges 36% quicker
  with half the bytes, the detent fuse 16% quicker, the boss fuse 10.9 ms (native: 11 ms); the checks cost the users'
  enclosures 14% (2.2 to 2.5 s).
- **Breaking:** `Moved` and `Located` refuse a placement with a scale (`ArgumentException`); data that brings one has it
  made part of the geometry. A measure that can't be confirmed throws `ArithmeticException` with
  `measurement.unconfirmed`. Some operations that returned a wrong result as a success now fail, each listed below; new
  codes include `offset.crosses-itself`, `offset.not-at-distance`, `offset.wrong-side` and `boolean.fuzzy-value`.

- **A 2D offset left open, or on the wrong side of its wire, is refused** (decisions 2442, 2443; upstream OCCT's `8f817f5da5`): `Offset2D` of a closed wire inwards could give a wire stopping at a vertex with one edge, marked closed, as a success (OCCT's `offset_wire_018.brep` at 1% to 7.5% of its length: a wire open by 3.1 in a shape 5 across); it now isn't done, as upstream's. And a closed wire whose edges aren't in order could give the parallel on the other side, done (a thin triangle offset inwards past its width gave a loop round it); each loop of a closed offset of wires none of which lies inside another is now checked to lie on the side asked for, and one that doesn't is refused with `offset.wrong-side`, saying where. The check costs about 0.1% of an offset's time.
- **A 2D offset that crosses itself is refused, saying where; a refused 2D offset says why** (decisions 2422, 2423): `Offset2D` gave a parallel at its distance from the wire that crossed itself, or one of whose loops crossed another, as a success (four of OCCT's test offsets, its known problem OCC23068); it now fails with `offset.crosses-itself` and the point where it crosses, and one refused for not being at its distance (decisions 2279, 2281) fails with `offset.not-at-distance`, where both said `offset.not-planar`. The check costs about 3% more time and 8% more memory over OCCT's wire offsets, at most about 1.6 times on a few small offsets of curves (decision 2428). A wire is now cut for the medial axis at its true inflections (upstream OCCT's `8f817f5da5` and `71658f6c8f`): nearly straight stretches of a spline no longer read as runs of inflections, and a smooth join where the curvature changes side is one; three offsets that crossed themselves are right, the rest the same but for their numbers of edges.
- **A STEP read reports invalid slivers** (decision 2427): faces bounded by two edges or fewer are now among those the read checks, so a file's invalid slivers (82 faces of OCCT's `bug30790.step`, which no read reported) come with the `exchange.invalid-face` warning. Reads cost about 1% more memory and 2% more time.
- **Healing at a surface's pole follows the curve** (decisions 2424, 2425; upstream OCCT's `ec0167b409`): a curve's points followed onto a surface keep a parameter already within `Precision::Confusion` of the point, where at a pole the parameter jumped along the pole's edge; and a curve's projection is no longer taken as a straight line in the surface's parameters through a pole, where that line could leave the surface by 0.006. STEP files healed near poles read a little differently: of the 338 in OCCT's test data 107 change, in a few faces' curves or last digits, five faces of `bug30790.step` whose curves were 480 from their edges come right, a face of `trj3_s1-db-214.stp` that was the rest of its sphere is its twin's mirror image, and two of OCCT's STEP tests now read upstream's newer figures, one face fewer.
- **A cut that removed nothing, where its tool reaches well into its object, is proved wrong whatever its result's tolerance** (decision 2433): `BooleanVolumes.Check` asked for a point deep inside both inputs, deeper by ten times the largest tolerance of the inputs and the result, so a result with a vertex of 0.25 needed 2.5 in walls 3 thick and nothing could be asked: OCCT #1496's tubes bent at 24 and 24.5 had cuts that removed nothing, a success after the retry. The depth in the inputs now counts their own tolerances, and the point must be deep in the result past its tolerance; those cuts now fail, saying so. Commons and fuses are checked as before.
- **An intersection that reaches a face's border where the surfaces are tangent ends there, not round the tangent circle** (decision 2429): a walking line between an implicit and a parametric surface (a cylinder and a torus, say) that stopped on the border took the point its solver had last evaluated, which where the surfaces are tangent along that border could be far from where it stopped: on OCCT #1496's swept tubes a curve 17 off both surfaces, and a common larger than either tube, a success. The point is now made where the line stopped, wherever the two differ by more than `Precision.Confusion()`; elsewhere results are unchanged to the bit.
- **An offset curve across a corner at a periodic B-spline's seam is refused, a trimmed curve's copy keeps a range over more than one period, and a B-spline's weight that isn't a number is refused** (decisions 2434 to 2436): `new OffsetCurve3D` and `new OffsetCurve2D` of a range across the seam of a periodic B-spline whose seam knot's multiplicity is its degree, which reads C1 though it has a corner there, were made over the corner, a success; they now fail with `Offset on C0 curve` unless the curve is G1 at its seam, as a C0 curve's offset does (over the whole period they are made as before), and a periodic B-spline's G1 check (upstream OCCT's `71658f6c8f`) now looks at its seam and at ranges translated by periods. A `TrimmedCurve3D` or `TrimmedCurve2D` made with `adjustPeriodic: false` over more than one period of a circle came back shorter from `Copy`, `Transformed` and `Reversed`; such a range is now kept as made. A B-spline curve or surface made with a weight that is NaN was a polynomial one, its weights dropped; it is now refused as a weight of 0 is.
- **A point outside a solid's helical thread is outside it, and a placement with a scale is refused or made part of the geometry** (decisions 2452, 2453): the classifier sampled a B-spline face with two rows of poles as nearly flat along its length, so `Classify` read a point outside a thread IN (OCCT #1703); such a face is now sampled by its boundary rows, and a long face that asks for more samples gets up to 60 a side. Under a placement with a scale the kernel's operations weren't the geometry's (a point inside a scaled box classified OUT, distances up to 20% off): **`Moved` and `Located` now refuse a placement with a scale** with an `ArgumentException` (scale with `Transformed` instead); `Step.Read`'s mapped items, `ModelNode.ToShape` and `ToScene` make a scale part of the geometry, and `Brep.Read` does for the root's own scale and refuses data that scales a shape inside it.
- **A STEP patch on a sphere or a torus, a distance between disjoint solids and a loft's exact outline, each wrong and a success, are right** (decisions 2446 to 2448): `Step.Read` of a `CURVE_BOUNDED_SURFACE` whose outer boundary runs clockwise on a sphere or a torus gave a valid face of the rest of the surface, 4928.3 for a patch of 98.3 (OCCT #1652), and now gives the patch; a point outside a solid's box could read IN, so `Distance` between disjoint solids was 0, an inner solution, and `Classify` said IN (OCCT #1700), and a point outside a finite solid's box is now OUT; `ProjectLines` with `HiddenLineMethod.Exact` of a smooth loft through splines of many points drew one silhouette of two, or none (OCCT #1561), and now draws both.
- **An area or volume is right to its tolerance on swept, offset and B-spline faces, or fails saying so** (decisions 2455 to 2461): the adaptive integration's estimate isn't a bound, and OCCT integrated an offset, extrusion or revolution face across its basis's knots, so `IntegrateVolume`, `IntegrateArea`, `CentreOfArea` and `MassProperties` could be off by more than their `Tolerance` with no sign: an offset's volume 1.5e-3 out (the corpus's `offset/faces_type_i/M2`), a thick sweep's area 3e-5 (bug5805_21). The integration now breaks at the basis's spans, and each face that isn't a plane, cylinder, cone, sphere or torus is integrated again ten times finer and the finer kept where they differ; where nothing confirms a face, or a face's boundary can't be read, `IntegrateVolume`, `IntegrateArea`, `CentreOfArea` and `MassProperties` throw an `ArithmeticException` whose `Diagnostic.FromException` is the new `MeasureOperations.Unconfirmed` (`measurement.unconfirmed`), naming the face, the new `Measure` returns it as a failed result, and the Booleans', offsets', sweeps', chamfers' and fillets' checks fail with it rather than pass. Figures move where they were out, and in the last bits on some offset, extrusion and revolution faces. A measure of swept and B-spline faces costs up to about 2.75 times what it did (the users' parts about 1.7 times), accepted by the owner (decision 2458). `Tolerance = 0` still asks for OCCT's fixed points, unchecked.
- **Fixes from upstream OCCT's `ec0167b409`: a curve's distance from its face no longer leaves out a part it couldn't measure, and a projection onto a closed surface from beyond its range is found** (decisions 2408, 2409): the check of a curve against its curve on a surface, which gives a Boolean's edges their tolerance on a face, gave the other knot intervals' maximum as the curve's where one interval's search failed or its curve wasn't finite, a success; it now fails, and its callers fall back as they do on any failure (the tolerance kept, or the curve sampled). A point's projection onto a closed but not periodic B-spline surface (as a STEP file gives a cylinder) from a start beyond the end of its range was found up to the seam, 0.35 from the point on upstream's case, a success; the start is now brought round the seam first.
- **Fixes from upstream OCCT's commits since 8.0.1: a STEP file that ended the process, the root finder's failed evaluations and a seam's tolerance** (decisions 2390, 2392, 2395): `Step.Read` of a file whose oriented edge refers to itself, or two that refer to each other, overflowed the stack and ended the process; it reads now, what the ring leaves of the shape being the file's fault. The root finder under extrema, projections and intersections took a near-zero extremum for a root of any target, and gave a success with no roots where the function or its derivative failed or gave NaN; such a search is now not done, which its callers already test. The check of an edge on a face (the Booleans' edge tolerances) gave a seam the nearer of its two pcurves' distances, and could check an open edge against the last seam's pcurve.
- **A conical helix whose radius changes little is conical** (decision 2353): `Sweeps.Helix` took a taper under 1e-4 radians for none, so a helix from radius 10 to 10.005 over a height of 100 ended at radius 10, a success. Every taper is now the helix's, as in upstream OCCT's `3f3d32d9f3`.
- **A sweep says why it can't be made where OCCT threw** (decisions 2357, 2358): a profile or spine whose tolerance is larger than itself (OCCT #304 and #302, a FreeCAD file whose vertex had a tolerance of 2e8) is refused with `input.invalid` naming the tolerance, where the sweep threw from `BRepFill_Sweep::BuildEdge`; the same profile with a sane tolerance sweeps. A right or round corner whose trim merges a thin profile's sides into one vertex (#639) fails with the corner, the tolerance and the transition that can sweep it, where it said "command not done".
- **Fixes from upstream OCCT's commits since 8.0.1** (decisions 2352, 2354 to 2356): a draft prism asked for the separate feature (mode 2) no longer fuses it with the basis shape, and `PerformUntilHeight` with no Until or a height of 0 does the simpler form (`3f3d32d9f3`); a curve crossing a surface whose parameters run over a long range for its size is in or out, not a tangency the solid classifier skipped (`53706f78a8`); a curve-surface intersection no longer throws on a curve that turns back on itself at a sample, and a BREP written with normals keeps every face's (`71658f6c8f`).
- **A Boolean no longer spends seconds where an edge lies beside a periodic spline face that runs across its seam, with the same results** (decisions 2403 to 2405): the exact edge/face intersection sampled the whole surface for the part of such a face past its seam, and searched from tens of thousands of points that found nothing. It now passes over a part of the surface that the edge is proved to lie clear of. The fuse inside a loft's chamfer at 0.72 and 0.75 takes half the time and bytes, the same to the byte, and those chamfers, which stopped at the 20 s limit, build.
- **Kerf's own chamfer construction, where OCCT's chamfer fails or is invalid, takes about half the bytes and a quarter less time, with the same results; and a loft's chamfers that failed at 0.0163 to 0.0167 build** (decisions 2398 to 2402): each projection of a point onto a chamfer's band or a face built the surface's grid of samples again; it's now built once a call. A chamfer whose construction failed the operation's checks is no longer built a second time to fail the same way. On a loft from a square to a circle, OCCT's chamfer stripe along a side edge was off its length between the sections it was checked at, so what was built wasn't the chamfer asked and was refused; a stripe is now checked at four times as many sections and replaced by Kerf's own where it's off. That loft's largest chamfers (about 0.6 to 0.8, where OCCT fails) can still pass the default limit of 20 s in the general fuse, and fail saying so.
- **A chamfer Kerf builds where OCCT fails is proved by its volume to what the integrals achieve, and refused, saying so, where that would prove too little** (decisions 2370 to 2376): the check of a chamfered solid's volume allowed a part in a million of the whole solid, which on a large solid with small chamfers was a sixth of what they take off. It now allows only the integrals' own measured errors and the faces' tolerance, 3.5% of what is taken off on the loft at 0.01 where it was 19%, and a solid whose allowance would be more than a twentieth fails with `fillet.failed`, its message giving both. Every chamfer that built still builds, the same; the check is refined only as far as it needs to decide, and costs up to a sixth more bytes, and about the same time, where Kerf's construction runs on a solid.
- **Booleans allocate a little less, the same results to the bit** (decisions 2379, 2380, 2386): a solid's classifier boxes its edges and vertices without making two adaptors for each, and makes a face's 2D tool only when a line meets the face; the check of a Boolean's result works out each face's bounds once. The blade bumper's enclosure 3.5% fewer bytes, Bento's `extrude until` 7.9% and its examples 2.8% in all.
- **With `ParallelVolumes` on, a Boolean's check classifies the points of its inputs' faces on several threads** (decision 2387), each thread with classifiers of its own, then judges them in order: the same answers, the enclosure about 6% quicker on two processors for 3% more bytes. Off, the default, nothing changes.
- **A fillet whose radius is changing where its rolling ball's path has a corner is now built there, where it failed with `fillet.radius-changes-at-a-corner`** (decisions 2413 to 2418; the owner's ruling). At such a corner (where the ball comes to rest on an edge or leaves it, or passes from a flat face to a curved one tangent to it) the ball has two circles, one for each side. Where they leave a gap, the surface the ball sweeps is the ball itself between them, and the fillet now has that piece as a face of its own: a small spherical face, a rational B-spline of degree 2, with the two contacts for corners (two of its four edges are degenerated). Where the two sides' surfaces cross instead, the fillet's faces now end on the curve they cross in: an edge inside the fillet that its faces aren't tangent across, as the swept surface has a crease there (0.3 to 3.7 degrees on the corpus's cases, each the angle between the two balls the crease's points are on). A corner is built so wherever its two circles are more than a thousandth of the ball's radius apart: ending the later surface on the earlier's circle, as before, left the two faces 0.1 to 0.6 degrees off tangent, and is kept only for narrower corners and a closed contour's own ends. 18 of the corpus's 20 `blend/buildevol` cases that failed are built, valid, each within 3e-5 of the union of its balls at every point read (one 6.3e-5) and with OCCT's area; the fillets that were built before have their corners built too, with a few more faces, and are nearer the swept surface (`H9`: 9.6e-5 off, now 4.4e-6). Two still fail with that code: `K5`, where two such corners are closer together than they are wide, and `K3`, where the ball turns about a vertex between two edges with its radius changing: there ChFi3d joins two surfaces that don't meet (0.088 apart), which an edge's tolerance covered, and an evolving fillet whose neighbouring surfaces don't end on one line now fails with the same code. At a closed contour's seam a fillet of changing radius is no longer made from the far side's section (the corpus's `K6`: its normals were up to 5.9 degrees out along the seam, its points right). A fillet with such a crease is returned as a success with a warning, `fillet.creased`, for each crease whose faces are more than the fillet's angular tolerance apart (`FilletOptions.AngularTolerance`, 0.573 degrees by default): its message gives the angle and where the crease is, and its shape is the crease's edge in the result (the owner's choice, decision 2421). Building the corners costs no more time than the tilted surfaces did and fewer bytes. Fillets of constant radius are unchanged.
- **A chamfer along an edge that isn't smooth is at the distance asked, on small shapes too; chamfers round a small solid with curved edges are built where OCCT fails; and a chamfer that has lost a contact is refused** (decisions 2318 to 2326): OCCT walks a chamfer along a smoothed copy of an edge that isn't C2, kept to 1e-3 whatever the shape's size, so on a solid 0.3 across a chamfer of 0.01 came out 0.0104 to 0.0147 from its edge, valid and returned as a success, and where such chamfers met at a corner it failed. Kerf now holds what OCCT's chamfer built to its distances and, where it is off, has it built again along the edge itself; if that is off too, the chamfer fails with `fillet.failed` and says so. Where OCCT fails at the corner, Kerf's construction asks the chamfer's faces along the edges, carries them on until they meet, and proves the solid by its volume (`chamfer/dist_dist_complex/C1` and `dist_angle_complex/C1`, in 11 to 15 s). The proof of a chamfer built this way now asks contacts on both sides of every chamfered contour, so a result in which chamfers have taken one of each other's contacts away is a failure, not a success. `chamfer/dist_dist_sequence/B8`'s third step still fails with `fillet.failed`. With `CheckResult` off, a chamfer is OCCT's as before.
- **A fillet whose radius is still changing where its rolling ball comes to rest on an edge, or leaves one, is built so that its surfaces meet there, and fails with `fillet.radius-changes-at-a-corner` where that can't be done within the fillet's tolerance** (decisions 2335 to 2343). The path of the ball's centre has a corner there, as it has between a flat face and a curved one tangent to it, and the ball has two circles, one for each side. Each of the fillet's surfaces ended on its own, so the two didn't meet: the edge between them carried the distance as its tolerance, 0.002 to 0.02 on six of the corpus's fillets that were built (up to 220 times the tolerance asked), in shapes that were valid. Now the later surface ends on the earlier's circle, its sections beside the corner turned over to it; they remain circles of its balls through its contacts, so it still touches the faces where it did, and it is inside its own balls beside the corner by an amount that is worked out and checked against the union of the balls. Past the fillet's tolerance (1e-4) the fillet fails. 20 of the corpus's `blend/buildevol` cases, all of which OCCT builds, fail so, each shown off the union of its balls by more than the tolerance; the six built ones are within it and their edges' tolerances are down to 5e-5 (one 5e-4). Between faces the rule is the same and its results as before. The two blend functions that roll the ball on an edge (`BRepBlend_SurfRstEvolRad`, `BRepBlend_RstRstEvolRad`) take the second derivative of its centre from their equations, where they took it by differences that were wrong beside a corner between two edges. Areas move a little where surfaces now meet (the corpus's `K8`: 766.9269 to 766.9996). Fillets of constant radius are unchanged.
- **A Boolean that lost part of an input, valid and inside every rule of volume, is now proved wrong and made again** (decisions 2345 to 2351): `BooleanVolumes.Check` now asks each face of each input, where both are one solid, at up to four points, whether it lies where the operation puts it against the result: on a fuse's boundary where it's outside the other input and inside the fuse where it's inside it, and likewise for a common and a cut. OCCT #344's fuse of two plates, 62,320 for 66,604 and a success, is now proved wrong and made the other way round, right, with `boolean.other-way-round`; the corpus's `bug25983_1` fuse of a sweep and its mirror image, 32.8 for 54.0, is made with a small fuzzy value, within 2e-4 of OCCT's figure, with `boolean.fuzzy-value`. Nothing right was refused over the users' cases, the end-plane sweep, the suites or the corpus's Booleans. Its cost, in bytes: about an eighth of a Boolean of the users' cases at the median and never more than three fifths of one; the enclosure built whole allocates a seventh more. An empty cut of `bcut_complex/F2`, where OCCT has 2,643, is proved wrong too. A Boolean given a cancellation token of its own now runs its check and any attempt made again under that token too, not the one in force around it.
- **A Boolean near a touch that was wrong or invalid as first made is made again more ways, and more of them come out closed** (decisions 2361 to 2369): a common, cut or fuse proved wrong, after the other way round and the fuzzy values, is made with each crossing near a vertex given a vertex of its own, and kept where two ways of that agree in volume and area and pass every check (warning `boolean.crossings-apart`, `BooleanOperations.BuiltWithCrossingsApart`); an invalid result is made again the same ways instead of failing at once, and fails as before if none mends it. A result made again the other way round is closed the other way round, and keeps its warning. Over the end-plane sweep of equal cylinders (2,034 Booleans through `Kerf.Modeling`): 12 failures to none, each now right to 4e-11; results open inside a vertex 48 to 33, of which 31 are decision 1941's ellipses; none wrong. A result open only inside a vertex that is valid and right is a success, as decision 2258 had it (the owner, 12 November 2026).
- **Unifying a shape no longer opens a face's boundary inside a wide vertex** (decisions 2362, 2363): a merged line or circle ends where its chain did, where that is nearer than the vertex's own point to where the other edges at the vertex end, and a merged edge's curve on a face ends where its chain's did, where OCCT's end at the vertices' own points or where the first piece's line carried on arrives. A shape whose edges end at their vertices is merged as before.
- **A chamfer between two planes of a solid, ending where an earlier chamfer's face rises out of one of them, is built where OCCT fails** (decisions 2235 to 2237): ChFi3d makes such a chamfer a plane, which the faces-carried-on construction didn't read, and fails at the corner; it's now built there from the corner's faces, and proved by its contacts and the solid's volume, which is now worked out at a corner of convex and concave edges and for chamfers of two distances or a distance and an angle. The corpus's `chamfer/dist_dist_sequence/A5` step builds so, in about a second. Chamfers that built before are the same.
- **A solid's classifier asks far fewer of its slowest questions, with the same answers** (decisions 2241, 2242): where a point's line passed near a spline edge's poles but not its curve, each classification searched the spline for the nearest point; such a span is now halved until its pieces show the curve clear, so the same edges are kept and every point gets the same state. The checks of the corpus's Booleans asked at points take 57% less processor time (30.3 to 13.0 s), the dearest cut's check 7.6 to 1.5 s; the Booleans themselves classify with it too, not measured apart.
- **A fillet on a rim whose arcs end on a plane, beside a hole or on a cone is built where ChFi3d fails or gets it wrong** (decisions 2243 to 2245): the rim-first stage of decisions 2193 to 2195 took only a branch's cylinder across the rim. It now takes a rib's plane, a bore (a cylinder or a cone with the material outside it) and a cone, and rounds each arc whole whatever it spans, more than half a turn included, leaving alone any arc that wasn't asked for. And ChFi3d's own result at such a corner is no longer trusted where its faces aren't tangent to one another: on a rib set aside across a cylinder's top `Fillet` returned a valid shape 8% of the radius off the ball; it now returns the proved one. Each made case is on the ball within 3.1e-5 and its volume the convention's to 4e-5, by an integral along the ball's centres.
- **A fillet whose edges end on a seam that runs to a cone's apex, on a sphere, or on a cylinder cut through its end is built where it failed** (decision 2247): the seam move of decision 2209 took only a face between two whole circles. A hollow cone or sphere with a window through its wall, and a tube with a quarter cut from its end, every edge of the cut rounded, now build, proved as bug26655 is.
- **A fillet that fails with an edge ending on a seam says so** (decision 2248): where neither ChFi3d nor the seam move builds it, the failure's first message names the seam and says that making the body with its seam turned away from the edges builds it; ChFi3d's own messages follow.
- **A 2D offset that isn't at the distance asked for from its wire now fails, where it was a success** (decisions 2279 to 2281): the parallel is checked against the wire itself, three points an edge, and one with a point more than 2% nearer than the offset, or more than 2% further where corners are rounded, is refused ("Offset is not done"), whatever went wrong in making it (an open result, one side of an open wire, isn't checked). Five of the corpus's 552 wire offsets were such successes, crossing or cutting inside their own offset: `offset/wire_unclosed_outside_0_025/B4` (2.35 from the wire for 11.24) and `B3` there (10.08), `offset/wire_closed_inside_0_005/B7` (0.10 for 0.93) the third wire of `bug6768` (0.003 for 1) and `offset/wire_unclosed_outside_0_075/A9` (2,299 for 2,357, a part of it missing); two of them passed OCCT's own scripts. Every other offset is as it was.
- **2D offsets past rounded corners are right where OCCT's cross themselves or can't be built** (decisions 2265 to 2267): where a curve is offset past its radius, its polyline is a fan of chords whose bisectors meet almost at one point, and the medial axis could go round that point for ever, removing and putting back the same pieces. OCCT's patch breaks such a map off unfinished, and the offset built from it can cross itself or come nearer the wire than the distance, as a success: the corpus's `offset/wire_closed_inside_0_025/G4` (OCCT's known problem OCC24255) came within 5.96 of a wire it should be 9.73 from, and a rectangle with corners a millionth off round, offset by 7, within 5.34. A map seen to go round such a node now takes it as one node and finishes: both are right, `offset/wire_closed_inside_0_075/G4` (OCCT's OCC23748, "Offset is not done") is built, and `C8` there is within 0.06% of the distance, not 0.9%. Other offsets and evolved shapes are the same to the byte. A medial axis that still loops now fails after twice its elements and 16 passes, not the square of its elements: a failure costs about what a success of its size does.
- **2D offsets and evolved shapes allocate less, the same results to the bit** (decisions 2251 to 2256): a sixth fewer bytes over the corpus's 621 wire offsets, and up to a third fewer for the largest (`offset/wire_closed_inside_0_075/D1`, 392 to 249 MB). A point of a bisector between two curves no longer makes two objects, a trimmed curve keeps a frozen basis curve instead of copying it, the root finder that samples a function keeps its samples on the stack, and the polygon interference reuses its working tangent zone. A trimmed curve's `BasisCurve` may now be the very (frozen) curve it was made from.
- **Booleans of solids that nearly touch come out closed far more often** (decisions 2285 to 2291; the owner's decision 2231): what decision 2276 began. `BooleanOperations`' common, cut and fuse make a result whose faces are open inside a vertex again, now three ways, and return the one with the fewest gaps that is valid, passes the check of volumes and has the first one's volume and area (decision 2291; the five results that decision took for wrong ones passing the check were right, decision 2345); otherwise the first, as before. Made again, each section edge's curves end exactly at its vertices, in space and on each face; an edge's touch of a face that hides two crossings gets a vertex at each; a section's curve that stops short of a boundary inside such a touch is carried on to it; and a piece of an edge that OCCT drops inside a vertex is taken into the piece next to it. Over 2,034 Booleans of equal cylinders at six radii, results with a gap went from 1,000 to 48, and those whose volume as OCCT's `BRepGProp` reads it is more than 1e-7 out from 501 to 3; nine that failed as invalid now succeed, closed and right; none is wrong. The cut of radius 0.1 that decision 2228 failed is closed. The engine's own Booleans are unchanged: `SetCrossingsApart` is off by default. A result with gaps costs one to three more Booleans (none of the users' cases' 912 Booleans has one).
- **A Boolean whose faces are open inside a vertex is made again, closed, where that can be done** (decisions 2276 to 2278; the owner's decision 2231): where an edge crosses a face or another edge near one of its vertices, OCCT grows that vertex over the crossing and drops the pieces between, which leaves the faces' boundaries open there in their parameters: valid, and read as area missing by anything that integrates round the boundary as OCCT's own `BRepGProp` does (decision 2257 reads across them). `BooleanOperations`' common, cut and fuse now make such a result again with each crossing as a vertex of its own, and return that one if it's closed, valid, passes the check of volumes and has the first one's volume; otherwise the first, as before. Equal cylinders of radius 500 with the tool's axis in the other's end plane, 3e-7 and 1e-8 short of crossing: no vertex wider than 7e-5 where one was 0.017 wide, and the volume right to 1e-9 however it's read. Over 2,034 such Booleans at six radii, results with a gap went from 1,226 to 1,000; the rest are as they were. A result with gaps costs a second Boolean.
- **`Unify` merges the halves of a spherical cap made from a sphere and the same sphere turned about its axis** (decision 2262; OCCT #1573): OCCT's unify gave the turned half's pole edge no curve on the other's surface, so the merged face was invalid and the faces were left apart (decision 1816). The pole edge's curve is now moved with the others, such a face's curves are brought into the surface's one period where the faces hold its seam, and an edge that is a seam only on the turned sphere is no longer taken for one on the other: one valid face at every angle of turn tried, 10 to 359 degrees, as at 0.
- **Very large cylinders crossing a few units in the last place inside a touch fail less often** (decisions 2260, 2261): two of radius 5000, the tool's axis in the other's end plane and 1e-11 short of its axis, gave an invalid cut, common and fuse, each a failure: the vertex grown over the end circle's crossings of the tool stopped just short of where the section's curve ends, which got a vertex of its own and two faces thinner than a tolerance beside it. A section's curve that ends within twice the tolerance of the last vertex put on it, where that vertex was grown over such a crossing and the end is within the stretch the edge touches the face over, now ends at that vertex, and all three are right. The steps still failing there, at 2e-11 and 3e-11 past the touch, are explained in decision 2261.
- **Volumes and areas are read across a gap that a vertex covers** (decisions 2257, 2258): where two surfaces nearly touch, a Boolean grows one vertex over the two points where an edge crosses a face, and the faces' curves end at those points, so each face's boundary has a gap in its parameters as long as the vertex is wide. That's valid, but `IntegrateVolume`, `IntegrateArea` and `MassProperties` read the gap as part of the face missing: two equal cylinders crossing 3e-7 from a touch gave a cut 1e-5 out at radius 500, 2e-4 at radius 5 and 6e-4 at radius 0.5, each a success. The gap is now closed where they read it, straight in the face's parameters, as the mesher takes it. Over 2,034 such cuts, commons and fuses at radii 0.5 to 50,000, none is now more than 8.2e-8 from the geometry's volume, where 666 were more than 1e-7 out and 36 more than 1e-4. The Booleans' test of faces that don't close reads them the same way, so a result open only inside a vertex's tolerance no longer fails with `result.invalid`: 25 of those did, each of them right. A shape with no vertex past the default tolerance is read exactly as before.
- **Fewer bytes for Booleans, and for sweeps with corners, the same results to the bit** (decisions 2263, 2264): the surface/surface intersection no longer makes 10,000 tangent zones and 1,000 section lines it doesn't use for each pair of surfaces, a thread keeps its grids for projecting onto a B-spline surface, and the curve/surface root finder's line search makes no temporaries. OCCT's `bug32444`, a pipe shell with corners, allocates 31% less (2,318 to 1,589 MB); the corpus's Booleans 2% to 5% less, some cases up to 40%.
- **A fillet whose radius changes along the edge (`FilletSpec`'s `EndRadius`) is the surface its rolling ball sweeps** (decisions 2268 to 2275): the envelope of the balls, which meets each ball in a circle square to the path of its centre, smaller than the great circle its sections were (decision 2215) and tilted from it. It touches the faces along the same curves as before, tangent there; between them the surface moves, and volumes and areas with it: a radius growing evenly from 1 to 3 along a box's edge of 10 now removes 9.179, the cone it should, where it removed 9.299; the corpus's evolving fillets' areas move by up to 0.12%, most by less than their scripts' tolerance. Where the radius bends differently on two edges of a contour the fillet's surface has a C0 knot line between them, tangent across it. **A fillet whose swept surface can't be built fails with `fillet.radius-changes-at-a-corner`,** where it gave a surface that wasn't the swept one: a radius still changing where the fillet passes from a flat face to a curved one tangent to it (round a contour's arc), once that would be off by more than the fillet's tolerance, and a radius changing so sharply that the surface would fold back on itself (the corpus's `blend/buildevol/B4`, which OCCT builds). Such a fillet takes up to about a quarter more processor time to build on curved faces, more where it runs onto an edge. Fillets of constant radius are unchanged.
- **A Boolean no longer spends its time where an edge runs beside a spline face, or ends at the tip of one** (decisions 2282 to 2284). The edge/face intersection narrows down where to look by boxing samples of the edge and the face, and boxes lie along the axes: an edge beside a narrow face askew to them was paired with it sample for sample, a search the entry below cuts short at 2,000 pairs. The samples are now told apart along their own directions, by a bound that's proved (what a piece of a curve or surface can bulge, from its second derivative), so such an edge lists no pairs at all: reliability.md's loft, chamfered near 0.01, fuses in about 7 s and 1,130 MB where it took 10 s and 1,380 MB, and an edge 0.007 from a strip takes 0.6 MB where it took 44 MB (1.6 GB before the limit). An edge that ends at the tip of a cone or any patch with a side that's a point was found there 729 times over, once for each sample of the face that holds the tip, and is now found once: a fuse with a cone as a Bezier surface and its axis takes 0.2 s where it took 0.7 s or more. Results are the same: of the 1,024 such searches in 12,684 corpus cases, 1,015 give the same answer to the last digit and the rest within 5e-11 of the edge's parameter. This holds for straight, circular, elliptical and polynomial spline edges on polynomial spline faces; on rational (NURBS) and offset faces the search is as it was, limit and all.
- **`Step.Read` checks the faces it changed, and warns of invalid ones** (`exchange.invalid-face`, decisions 2313, 2314; the owner's ruling on decision 2307): the faces the healing reported on (a seam added, a wire reversed, an edge fixed) and the faces with a vertex the reader found off its edge's curve by more than the file's uncertainty are checked as `Validate` checks them. Where one is invalid the read still succeeds, with a warning giving how many faces and the STEP faces they were read from; faces that read as invalid with no diagnostic (OCCT #382's band of a cylinder and #349's strips before decisions 2305 and 2306) are found. `Step.InvalidFace` and `Step.EntitySkipped` are the warnings' codes, for a caller who won't take such a model. The check costs 0.5% and 4.7% of the reads of #382's and #349's files (0.2% and 4.8% of their bytes) and 3% of the bench's STEP reads (2% of their bytes). Faces neither flagged are not checked: `Validate` checks every face, at about a fifth of a read.
- **A STEP read that loses everything to entities it couldn't read says the model is empty** (decision 2315): `exchange.entity-skipped`'s message ends "Nothing else was read: the model is empty." where nothing is left; a box whose one vertex refers to a point that isn't in the file is such a model, the solid going with the vertex. Still a success with the warning.
- **`Step.Read` warns of entities it couldn't read** (`exchange.entity-skipped`, decision 2308; OCCT #1578): a STEP file with a reference to an entity that isn't in it, or an entity whose translation failed, read as a success with whatever depended on it silently left out, an empty model at worst. The result now carries a warning with how many entities, their identifiers (the first eight) and the first failure's text; docs/api/exchange.md has always promised it. And a reference to an identifier the file doesn't have is unresolved: OCCT bound it to whatever entity sits at the record of that number, usually one of the wrong type, sometimes silently one of the right type.
- **A STEP face of a cylinder or cone whose bound has a step in it reads as one valid face** (decision 2305; OCCT #382): a band between a circle and a loop with a step came back as two invalid faces, a success, where the arc after the step started a few billionths of a radian before the step's line: the seam the reader adds was never made. Any healing that adds a missing seam (`Fix`) has the same correction.
- **A thin strip written in STEP as two lines between the same two vertices keeps its width** (decision 2306; OCCT #349): the reader moved each line onto the vertices, so both became one line and the strip a face of no area with a wire lying on itself, a success. Neither is moved now; the vertices' tolerance covers the distance.
- **STEP triangle strips and fans are read the right way round, and a fan with a repeated index no longer gives triangles without nodes** (decision 2309; OCCT #1579): the triangles of a complex triangulated face were wound against their lists' order, so their normals pointed inwards; normals that match neither one for all nodes nor one each are left out, not left unset.
- **A Boolean's result far outside what its inputs allow fails whatever its own tolerances are** (decision 2311; OCCT #344): the check of a result's volume widens its margin by the largest tolerance, the result's included, so a fuse that came out as scraps with tolerances of 7 was excused and returned as a success, 0.45 for inputs of 55,931 and 51,101. The margin is now at most half the larger input. Known and not fixed: the same issue's fuse without a fuzzy value is 6% short and still a success (decision 2311).
- **A partition whose faces weren't split where they cross is made again, and fails if it's still wrong** (decision 2300; OCCT #905): where a crossing of two faces stops short of the edge it should end on, the faces are left whole and a partition that should give two solids gave one, as a success. `BooleanOperations.Partition` now counts the ends of edges that go nowhere; where the result has more than its shapes had, it's made again with a fuzzy value (`boolean.fuzzy-value`), and if that has them too it fails with `result.invalid`, carrying the shape. `CheckResult` off leaves the check out.
- **A section with a piece of its curve missing fails** (decision 2301; OCCT #1124): a section made with `ApproximateSection` or `SectionCurvesOnFaces` off could keep a fraction of its curve, 0.004 of 40.53 in the worst seen, and be a success. A section's end that isn't on an edge only one face of an input has is a curve cut short, and `BooleanOperations.Section` now fails with `result.invalid`, carrying the shape, and says so. With both options on, the default, the sections seen are whole. `CheckResult` off leaves the check out.
- **Unify merges faces of one curved surface whose shared edge has curves on them a little apart** (decision 2292; OCCT #666): before asking whether two faces lie on one surface, the unify compared their normals across the edge between them at the angular tolerance alone, each normal taken through the edge's own curve on that face. Where those curves are apart, inside the edge's tolerance, the normals differ by what the surface turns over that distance, and the faces were left apart: three faces of one cone stayed three, and merged after a STEP round trip. The normals are now allowed that angle. Planes are compared as before.
- **`Fix` no longer fails on an offset of a surface with no bound along one parameter** (decision 2293; OCCT #1365), as the offset of a line turned about an axis: the healing looked for singular bounds by evaluating the surface at its bounds' ends, 2e100 there, where that offset surface has no normal. Such a surface now has no singular bound.
- **A 2D offset whose medial axis goes round in circles no longer takes seconds and gigabytes to say so** (decisions 2220 to 2222): an offset inwards past a curve's bends tries a finer polyline first (decision 1980), and where that polyline's medial axis removed and put back the same pieces of its contour, OCCT's loop went on for the square of the number of elements in passes before failing over to OCCT's polyline: 7.4 s and 22.4 GB for the corpus's `offset/wire_closed_inside_0_025/G4`, now 0.05 s and 46 MB. A medial axis (2D offsets, evolved shapes) whose state comes back now ends there, as the failure it would have been; every result is the same.
- **Kerf's parallel loops no longer wait for a busy thread pool** (decisions 2201 to 2203): a Boolean, a mesh, a check or a distance called from a thread that isn't the pool's (a program's main thread, or one it started) while the pool's threads were all busy could take a hundred times as long, each inner loop waiting for the pool to start a task that had nothing left to do. OCCT's `evolved/voluved/AGT009`, 1.3 s of processor time, took 25 to 98 s so, and now takes 0.3 to 1.8 s. The loops are Kerf's own in place of `Parallel.For`: the caller does the work with whichever pool threads are free and waits only for work a helper has started. The same results; with the pool free, the same bytes and processor time to within the spread of repeats.
- **Very large cylinders crossing near the end of one have their whole common:** two of radius 5000, the tool's axis on the other's end plane and 3e-3 or 5e-3 across, gave a common 1.4e-4 and 1.8e-4 short of its volume, valid and a success, as the walk's first point was put on the end from an angle found to 1e-9, 1.9e-6 off at that radius. It's now found to the precision of the length along the axis (decision 2204). Nearby results move toward the exact volume: over the sweep of radii 0.5 to 50000, 68 of 79 changed answers came nearer, the rest by at most 7e-6 of their volume, and two failures at radius 50000 became right answers.
- **A fillet whose edges end at a vertex on a cylinder's or a cone's seam is built where it failed** (decisions 2209, 2210): ChFi3d fails there (OCCT #26655: the corpus's bug26655, a tube with a window through its wall, all its edges rounded). Where it has failed, the seam of each such face bounded by two whole circles is moved round, clear of the face's other edges, and ChFi3d is asked again on the same solid; the result is returned only if the ball, put back on every new face, touches the faces it was built on, the new faces are tangent to their neighbours and it's valid.
- **A fillet Kerf builds where two cylinders turn tangent is no longer refused beside a face held reversed in its shell** (decision 2208): its new faces came out the wrong way round there, and the result was refused; the same tee mirrored, say, now builds as the tee does.
- **A common or a cut whose surfaces nearly touched is checked at points of its inputs' faces, and a result whose faces don't close fails** (decisions 2223 to 2226, 2228): where a result's tolerance says surfaces nearly touched, points of each input's faces where a common's or a cut's boundary must be are asked, as a fuse's are, and a result proved wrong fails with `result.invalid`, carrying the shape (`TryGetInvalid`). A result whose faces don't close, so that its volume depends on where it's measured from, is made again (the other way round, then with a fuzzy value), and fails with `result.invalid` if nothing closes it; `BooleanVolumes.Check` returns that error: two cylinders of radius 5000 crossing just past a touch gave a common 1.4e-4 short, valid and a success. `Kerf.Modeling`'s Booleans do the same after their clean. Only where the point check already ran: a tolerance over 1e-5 and 64 faces or fewer.
- **A Boolean made again with a fuzzy value is checked at the fuzzy value asked for** (decision 2229): `BooleanOperations`' Booleans and `Retry` checked a result made again with a fuzzy value at that value, which widens the check's depth by ten of it, so a cut that removed nothing of a tool partly inside its object passed when made again at 0.0112 and was a success with `boolean.fuzzy-value`. It's now checked as the first attempt was, and fails, carrying what it made.
- **A chamfer's time limit is set per call: `ChamferOptions.TimeLimit`** (decisions 2185, 2186): the time Kerf's own construction may take where ChFi3d fails or is invalid, a `TimeSpan`, 20 s by default as before; any positive time up to 49 days raises or lowers it, and `Timeout.InfiniteTimeSpan` turns it off, leaving only the caller's token. Zero, a negative time or one over 49 days is refused (`ArgumentOutOfRangeException`). The limit is wall-clock time, so the same chamfer can build on a quiet machine and fail at the limit on a busy one; `fillet.time-limit`'s message now names the limit used and says how to change it. The caller's own cancellation still stops the chamfer first, as a cancellation.
- **A fillet on a rim whose arcs end where a branch's concave edges meet it, as on two crossing cylinders with every edge rounded, is built where it failed** (decisions 2193 to 2195): where ChFi3d's one step fails at those corners, the rim is rounded all round, leaving the branch whole, and ChFi3d asked for the rest, whose concave blend then runs on over the rim's torus, as ChFi3d's own corner does on planes. The result is returned only if the ball on each face ChFi3d made touches the faces it was built on and enters none, and each such face is tangent to its neighbours. reliability.md's crossing cylinders, which failed at 401 of 401 branch radii, now build at all of them.
- **Very large cylinders crossing just inside a touch fail less often:** two of radius 5000, the tool 2e-11 to 2e-10 inside the other's end, failed 9 of the sweep's 339 cuts, commons and fuses there, invalid or an empty common, as the trigonometric solver's quartic found one of the end circle's two crossings and put the other at the touch, or both there. Both are found now, and every root right in the 190 such quartics measured; 8 failures are left at that radius, all loud. Results nearby can move by up to 1.3e-7 of their volume, as they now carry crossings that were taken for the touch (decision 2197).
- **A chamfer at a corner whose other edges are both convex and concave is built where OCCT fails** (decisions 2198, 2199): where a chamfer along a wall's foot runs on to the walls' convex edge, past which the other wall's foot was chamfered before, the chamfer now ends against the other wall and its chamfer, carried on to meet it; five of the corpus's chamfers on open shells that failed now build, valid and checked at their distances (natively they're invalid).
- **A fillet that crosses a cylinder of exactly its radius, the ball inside it, is built with a piece of a sphere there** (decisions 2166 to 2168): a block's rounded corner with its foot or top filleted at the corner's radius, a pocket's, or a rounded edge with the end face beside it filleted at its radius. The ball can't roll there, so the right fillet is a piece of the ball itself, which ChFi3d can't build (these failed since the fillets went on to the ball, and before were off it by up to a sixth of the radius). Kerf builds it, with its own rolling-ball sections either side, out to ends square to the fillet or slanted to it, and checks each result by the ball and its volume apart from how it's built, failing it if they don't hold. The corpus's `blend/complex/C1`, `C5`, `F1` and `F2` now build. Only where ChFi3d has failed, so nothing that worked changes; where the corner's axis is square to the face, ChFi3d builds the sphere itself, as it did.
- **Chamfers OCCT can't build on B-spline faces are now built, in about 14 s, with a limit of 20 s** (decisions 2175 to 2179): where ChFi3d fails at a corner, or makes something invalid, the chamfer faces are built Kerf's own way (decision 2172), carried on until they meet, and a solid returned only once its volume matches the input's less the chamfers' exact sections and their corners'. reliability.md's loft, every edge chamfered, now builds at 544 of the 1,006 lengths it failed at (12.3 s on average); 227, all those below about 0.016 among them, stop at the limit. Past 20 s the chamfer fails with the new `fillet.time-limit`, ChFi3d's failure after it among the diagnostics; a caller's own cancellation still stops it, as a cancellation. Only chamfers ChFi3d fails on, with the check on, reach it; what ChFi3d builds is unchanged.
- **A chamfer Kerf builds its own way near a length of 0.01 now builds, in about 11 s, where it ran to the 20 s limit and failed** (decisions 2182, 2183): reliability.md's loft, every edge chamfered, at 0.01 to 0.014 (before the limit, 36 to 82 s to a failure). Two causes: OCCT's chamfer surfaces were carried on with their parameter across running 0 to 10 over a width of 0.02, and the fuse's curves on them came out up to 0.5 off their surfaces; it now runs by the width. And where OCCT can't walk one of the chamfer's stripes, that stripe is built Kerf's own way too. **An edge that runs close beside a B-spline face without touching it no longer takes a Boolean seconds or minutes:** the edge/face intersection listed a pair of samples for every sample down to the size of the gap, 491,684 pairs, 72 s and 11.8 GB for one straight edge 0.002 from a narrow strip (natively 55 s); past 2,000 pairs it now takes the exact intersection instead, 0.2 s and 7 MB for the same answer. The rig's Booleans and the users' cases list at most 4 pairs, and of 12,684 corpus cases three intersections pass 2,000, their cases' results as they were.
- **A chamfer carried on to meet at a corner of an open shell (decision 2146) also takes chamfers whose edges run on, tangent, through a vertex, as one face of Kerf's own, and replaces a ChFi3d stripe that is off the chamfer's length with one solved on the faces** (decision 2172). A face reversed in the shape no longer makes its convex edges read as concave there. Solids are built too: see the chamfers OCCT can't build on B-spline faces, above.

- **A chamfer that ChFi3d fails at a corner of an open shell is built with its faces carried on until they meet** (decision 2146): where two chamfers wrap round a corner, or one runs on over the faces at its end, each chamfer face is carried past the corner and across its edges, fused with the shape's faces, and the pieces kept that bound the chamfered shape; the result is checked from itself alone, its chamfer faces at their distances and angles from the chamfered edges and its free edges the shape's own, then valid and without crossing edges like any chamfer. The corpus's 8_J1 corner (seven of its chamfer cases, by one or two lengths or a length and an angle) and `chamfer/equal_dist_sequence/B4`'s third step now build. Only where ChFi3d has failed, or made something invalid, and only with the check on, so nothing that worked changes. Not yet: solids, corners whose other edges are both convex and concave, and chamfers ChFi3d makes as planes.
- **Fewer bytes for Booleans on parts with text or other curved extrusions, and for points classified against them,** the same results to the bit: a solid's classifier builds a face's surface polyhedron, and its triangles' boxes, only when its line can reach the face; curves on planes are no longer copied for callers that only read them; and the root finder of surface intersections keeps its solvers as a search turns along a bound. Renegade's engraved shaft gauges build in 38% fewer bytes, the rig's complex Booleans 3% and STEP healing 2% to 5% (decisions 2150 to 2153).
- **Walked fillets whose radius changes along the edge (`FilletSpec`'s `EndRadius`) are on the rolling ball too,** each section on the ball of its radius there, where OCCT's sections, square to the edge, put them off it, by up to 5.5e-3 at radii of 0.4 to 1 (decisions 2215, 2216): between two faces, a face and another's edge, and two edges. Volumes and areas move slightly (the corpus's evolving fillets by up to 0.03%). An evolving fillet whose ball would pivot about a point of an edge (the corpus's `blend/buildevol/K2`, whose result was invalid natively and before) now fails. **A fillet resting on a face's edge where that face narrows to nothing is built,** where it failed since the fillets went on to the ball: the walk goes on through the point where the fillet has no width (decision 2213; the corpus's `blend/complex/A6` at its five scales).
- **Walked fillets of constant radius are on the rolling ball's surface,** where OCCT's sections, square to the edge, put them off it by up to 2.4% of the radius (decisions 2141, 2156, 2158, 2162): between two faces, a face and another's edge, and two edges. Volumes and areas move slightly towards the right value (most by under 1e-4; fillets on a cone's sector by about 1.4%). A few fillets whose results were far off the ball now fail rather than return them: where no ball of the radius fits (a concave face of smaller radius); where a face is a cylinder of the fillet's own radius (the ball can't roll there), the right fillet, a piece of a sphere, is now built (above).
- **A chamfer whose stripe ends, on one face, at a vertex of the corner's other edge is built,** where it failed for a lost face (natively it's invalid): OCCT's one-stripe corner took the vertex's parameter on the wrong edge and left the corner's curve on that face out (decision 2143). The corpus's `chamfer/dist_angle_sequence/B6` is now valid. Where the stripe ends further up that face's other edge it still fails, and `chamfer/equal_dist_sequence/B4`'s third step, invalid before, now fails without the invalid shape.
- **A fillet between two cylinders whose faces turn tangent at both ends of its edge is built where it failed** (decision 2133): reliability.md's equal tee, a branch of the same radius through a cylinder, filleted where they meet, failed at 514 of 2,508 radii and now builds at all of them. ChFi3d's walk fails going towards the points where the cylinders turn tangent; Kerf solves each section of the rolling ball where it lies, and each result is checked by the ball itself, apart from how it was built, and fails if the ball doesn't fit. Only where ChFi3d has failed, so nothing that worked changes. Corners, as on crossing cylinders with every edge filleted, still fail.
- **A solid offset outwards with round joins is no longer invalid where two of its faces are tangent at a corner,** though not along their edge, as a loft from a square to a circle's are at the circle: OCCT made a sphere of no area there, which the check failed, so such an offset failed at every distance (natively it's invalid too). The sphere is left out and the tubes sewn; the loft's offset is now made at all 555 distances of reliability.md's sweep, of the volume Steiner's formula gives (decision 2129).
- **A fillet whose face narrows to a point between two of its edges is built,** with a vertex there and the face in two (decision 2131), where the edge-crossing check failed it: a fillet whose line just reaches a notch's deepest point (the corpus's `blend/simple/X4`, right by its section to 2.4e-9), and a fillet along an edge whose faces are tangent at a point, which has no width there at any radius (`tolblend_simple/B7`, which built at some radii and failed at others, and now builds at all). Edges that cross still fail, as where a fillet would have to turn from concave to convex (`C2`).
- **A fillet or chamfer whose edges meet, or run along each other, fails** with `fillet.self-intersecting`, carrying the result (`TryGetInvalid`) and naming the edges (decision 2125): OCCT #1570's fillet at 5.5, valid by the shape's own check with two pairs of its edges running along each other, now fails saying so; at 5 it's clean. The check asks only what the operation could have made meet, the edges of the faces it made or trimmed, boxes first, and settles pairs that share a vertex by their tangents and curvatures: about 3% to 8% of a fillet's or chamfer's bytes and time on the rig's examples and the users' parts, 5% over the corpus's fillets, and under 0.02% of the enclosure's build. `FilletOptions { CheckResult = false }` leaves it out with the other checks. Four of the corpus's results at their geometric limit, whose rails touch an edge or each other at a point, now fail too (decision 2126).
- **Large cylinders crossing just inside a touch no longer fail:** two of radius 500, the tool 2e-10 to 5e-10 inside the other's end, failed every cut, common and fuse with an invalid sliver of face, as the trigonometric solver's quartic lost the two crossings 5e-4 either side of the touch to cancellation, and found only the touch. A crossing is now found; the radius-500 sweep's last cut and common failures go (decision 2127).
- **A fillet no longer depends on the order of the shell's faces:** OCCT #1639's two fillets meeting at a corner gave a volume of 10596 for 29800 in one order, which decision 1833 then failed; both orders now give 29799.8675. An intersection's walking line that starts on the seam of a surface trimmed to less than a period is no longer approximated with a jump of a whole period (decision 2119).
- **`BooleanOperations.Retry`** makes again a common, cut or fuse that a caller running with `CheckResult = false` proved wrong, in the ways the checked Booleans do (the other way round, then with fuzzy values), so `Kerf.Modeling`'s Booleans now have them (decision 2115).
- **A Boolean still wrong at a fuzzy value of ten tolerances is tried at a thousand:** OCCT #245's cut, which removed nothing, and its empty common, of a sphere whose seam lies in a flat face, are now right, with `boolean.fuzzy-value` (decision 2117); so is decision 1924's fuse of two cylinders of radius 5000, which lost their common part. **A section that isn't approximated no longer ends the process** with a stack overflow on a curve of many intervals, as #245's did (decision 2116).
- **A Boolean still proved wrong is made once more with a small fuzzy value, and that result returned, with the warning `boolean.fuzzy-value`, if it's right:** OCCT #1629's thread cut, which made a solid inside out, its empty common and its fuse with an extra groove are now right (decision 2103). `BooleanOperations.BuiltWithFuzzyValue` is the new code. **An empty common, or a cut that removed nothing, is also looked for just inside the inputs' faces,** as a grid of points can miss a thin overlap: #1629's empty common was a success (decision 2104).
- **Fewer bytes for chamfers, fillets and parts read from STEP files,** the same results to the bit: a chamfer or fillet between planar faces about 20% fewer, a small part fused onto a large one read from STEP about 13% to 20%, and Bento's examples about 5% (decisions 2106 to 2108).
- **Points asked one at a time of a shape share its classifier:** `ClassifyPoint`, `Solid.Classify` and `IsOnFace` keep
  a frozen shape's classifier with the shape for the next point, each point getting what a new classifier gives it;
  a solid's classifier no longer measures its point or line against line and circle edges its geometry keeps clear of;
  and shape healing no longer fills a classifier's tree to ask only the point at infinity. The same answers, less
  memory and time where points are classified (decisions 2110 to 2113). **A classifier asked several points, in a
  Boolean or its check, gives each what a new one would,** where OCCT's carries the last point's line over and can call a
  point near a face ON (decision 2121).
- **A volume's integration no longer zeroes its whole work set for every face,** and a shape's validity check builds its shell's edge map once: the same results to the bit, a little less time and memory on long chains of Booleans (decisions 2095 to 2097).
- **Parallel volumes, as a caller chooses** (decision 2092): `BooleanOptions.ParallelVolumes` and
  `MassOptions.ParallelVolumes` integrate a volume of 16 faces or more on several threads, the figures and the check's
  verdict the same to the bit; `using (ParallelVolumes.Use()) { … }` (namespace `Kerf`) does it for the code inside, as
  `Cancellation.Use` does, and an option overrides it either way. Off by default: for one large part on an idle
  processor (about 20% less wall time for 40% to 65% more processor time), not for parts built side by side.
- **A torus's mesh is measured inside its triangles too,** at their medians' midpoints, where a skewed triangle is
  furthest from the surface: 25 small fillet-torus faces of OCCT's dataset at relative deflections were 1.002 to 1.035
  times their deflection there, with no warning, as the mesher measured only each triangle's centre and links. Now a
  face over there is refined within it, or named by `meshing.deflection-exceeded` where it can't be, so no face is over
  its deflection without the warning. Only meshes that were over change; a mesh within its deflection is the same
  (decision 2102).

## 0.5.1

- **3MF meshes of closed solids are closed** (decision 2191). `ThreeMf.Write` wrote each face's triangles with its own
  copies of the vertices on the face's edges, sharing none with the neighbouring faces; where a face had been placed by a
  move and a turn (a pocket cut by a moved, turned shape, say), some copies differed from the neighbour's in the last
  digits, about 1e-14 mm. Slicers join only identical vertices, so they read the mesh as open along those edges, and
  Bambu Studio and PrusaSlicer sliced it with stray fill, though the part was valid. Now each node of a part's mesh is
  one vertex: faces meeting at an edge share the edge's nodes, taken from the mesher's one discretisation of the edge, so
  every edge of a closed solid's mesh is used by two triangles, once each way. A seam's two sides, a cone's apex and a
  sphere's poles are one vertex each, and the triangles of no area there are left out; otherwise the triangles are the
  same, and the files smaller (a plate with a lettered pocket, 12,009 vertices to 9,217).
- **glTF:** `Gltf.Write` gives a node one position in every face it is in, so its copies at a crease are the same
  floats, and shares it within a primitive where the faces' normals agree (seams, smooth edges); a crease still has a
  vertex per face, for its normals.
- **STL:** `Stl.Write`, which has no indices, writes a node's copies as one point where the faces are placed apart, so
  they can't round to different floats: native OCCT's STL of its own `CrankArm.brep` has a
  node whose copies rounded apart, leaving it open there.

## 0.5.0

- **Text and drawing sheets:** a managed font reader (TrueType, OpenType, collections) with Liberation Sans shipped, text
  as faces, notes on drawings and sheets with a border and title block, written to SVG and DXF as outlines or text.
- **0.4.0's slowdowns gone, and quicker throughout:** a small part fused onto a large one 3 to 9 times quicker than 0.4.0,
  a collapsing chamfer about 40 times; Boolean checks cheaper with the same verdicts; rendering 18% less processor time.
  A user's enclosure builds in 2.2 s where 0.4.0 took 3.2. Bento's examples recalculate in 264 ms (native OCCT 8.0.1: 685
  ms), at [the release's run](docs/benchmarks/2026-11-10-33b1e7dc7.md).
- **Fewer silent wrong answers:** a Boolean whose result nearly touched is checked at points; spheres and tori keep to a
  relative deflection, and a mesh still over its deflection says so; primitives too small to be valid fail.
- **Async reading and writing, a thread-safety guarantee, and the public API on record** with an immutability guard.
- **Breaking:** the kernel's argument exceptions are types of its own (derived from .NET's); `FillOptions.Points` is an
  `ImmutableArray`; history and inertia results are immutable arrays.
- **A solid's classifier allocates about a quarter less a point**, which every Boolean's check and builder use: a small
  part fused onto a large one 5% to 10% fewer bytes (decision 2070).
- **A mesh further from its surfaces than the deflection says so,** with the warning `meshing.deflection-exceeded`
  (`Mesher.DeflectionExceeded`): where a sphere's or a torus's face can't be refined to the deflection, the mesh
  succeeds as before, the same to the byte, and the warning names the faces (`Shapes`, and their indices in the message)
  and gives the furthest one's distance from its surface in model units and as a share of its deflection. It is met at
  relative deflections, on small fillet tori beside a long boundary edge, up to 1.14 times out, where the mesh said
  nothing; it finds every face over by more than 3.5% and some nearer it. `Gltf.Write`, `ThreeMf.Write` and `Obj.Write`
  give it for each part, naming the part, and `Render` and `ModelNode.ToScene` pass it on (decision 2071).
- **Rendering is quicker** (unit 14E): the renderer draws opaque triangles, edges over them and its 2 × 2 supersampling
  four pixels at a time where the processor has AVX2, in 35% to 45% less time on one thread, with the same pixels;
  elsewhere it draws as before (decisions 2072 and 2075).
- **Parallel runs allocate fewer large objects** (unit 14F): the adaptive integration's work vectors are sized by the
  face (a third of a parallel run's large objects, 3.4% of its bytes), with the same values to the bit (decision 2077).
  Integrating a volume's faces on several threads is written and tested but off: it cost callers that already run
  operations side by side more than it saved (decisions 2081 and 2088). The README's runtime settings now say to keep the
  workstation collector on a machine shared with other busy processes, where the server collector's pauses ran to
  seconds (decision 2078).
- **`Cancellation.Use`'s scope lasts until it is disposed, wherever that happens** (unit 14F): disposed in another task,
  it ends on the flow that opened it too, where it stayed in force; and a task that outlives the scope goes back to
  the token outside it, where it kept the scope's. Within one flow, nested and disposed with `using`, nothing changes
  (decision 2076).
- **`TightCorners.Collapse` builds a tight arc beside a convex arc** (the arc's end beside it runs to the corner's point
  too, a cone of its own) **and corners of several arcs together**, such as an arc an import split in two, where it
  refused them; beside a concave arc it still refuses, saying why (decision 2048).
- **`TightCorners.Collapse` builds on drafted sides** (planes and cones, as a draft or a tapered extrusion makes them), all
  drafted by one angle, the length down a side measured along its slope as ChFi3d measures it, where it refused any side
  not square to the face (decision 2049).
- **`TightCorners.Collapse` builds corners that are B-splines, ellipses or Béziers** where the corner collapsing swallows
  them whole, exactly, as a cone from its point; one it would only swallow in part, or that bends less tightly than the
  chamfer is long, is refused, saying why, as its inset isn't a B-spline (decision 2050).
- **`FilletSizeLimit` and `ChamferSizeLimit`** give a fillet's or chamfer's proved limit with the shape's tolerance about
  it, as a `SizeLimit`; `FilletLimit` and `ChamferLimit` are its value, as before (decision 2047).
- **Rendering and PNG writing are lighter** (unit 14A): a render keeps only a band of its supersampled samples at a
  time (an 1800 × 1100 picture supersampled twice allocated 63 MB, now about 8), and `Png.Encode` filters and
  compresses sixteen bytes at a time, in about 40% of the time. The same pixels and the same PNG bytes (decisions 2051
  and 2052).
- **A sphere's and a torus's meshes keep to the deflection at a relative deflection too** (`MeshOptions.Relative`): they kept OCCT's meshes, up to 5.5 times out on small fillet tori and twice on whole spheres, silently. Now within the deflection relative mode works out for each face, with 3.5% more triangles over the survey, all on spheres and tori, but for some small fillet tori, up to 1.14 times out beside a long boundary edge (decision 2057); meshes at an absolute deflection, and other kinds of surface, are the same to the byte (decision 2056).
- **A mesh of a face whose surface is damaged far from its edges fails at once:** `Mesh` returns
  `meshing.faces-refused`, carrying the other faces, as soon as an edge finds the face's surface more than ten thousand
  times the edge's size away from it, where two lofts with a surface pole of 1e300 took 2 to 5 minutes and a gigabyte
  before they were refused (under a second and 23 MB now). Sound shapes mesh as before (decision 2060).
- **Async reading and writing** (unit 14G): `Brep`, `Step`, `Stl` and `Gltf` have `ReadAsync` and `WriteAsync`,
  `ThreeMf` and `Obj` `WriteAsync`, `Svg` and `Png` `WriteAsync`, and `Font` `ReadAsync` and `ReadCollectionAsync`,
  each with a `CancellationToken`, returning a `Task<Result>` or `Task<Result<T>>`. Only the I/O is asynchronous: a
  reader reads its stream (or `Step.ReadAsync(path)` its file) into memory, up to the limit, then parses it on the
  thread the read finished on; a writer builds its output in memory on the calling thread, then writes and flushes it,
  and writes nothing on a failure. The same results and bytes as the synchronous forms, for the price of holding the
  file's bytes in memory (22 to 26 MB more allocated reading a 22 MB STEP file, beside 2.3 GB). Arguments are checked
  before the task (decision 2061).
- **A Boolean whose result nearly touched is checked at points, on by default** (decision 1924, unit 13K): within the rules
  of volume, a result with a tolerance over 1e-5 and at most 64 faces is classified at 64 points against its inputs, and
  two that disagree, well inside or outside all three, make it a failure with `result.invalid`, carrying the shape. A fuse
  of cylinders of radius 5000 nearly crossing, 16.5% short and valid, was a success and now fails. It isn't asked on
  ordinary parts (decision 2066).
- **Checking Boolean results costs less, with the same verdicts:** a check skips the frozen faces a whole check found
  clean at the same placement (most of a chain's results' faces), one check's questions share their classifiers, and
  a solid's classifier skips the extrema of spline edges whose poles keep away from its ray. Ordinary parts' Booleans
  allocate 10% less, a user's enclosure 12%, and the corpus's dearest check went from 10.9 to 0.8 s (decisions 2063 to
  2068).
- **Breaking: `FillOptions.Points` is an `ImmutableArray<Point3D>`,** where it was an `IReadOnlyList<Point3D>` that kept
  the caller's own list, so changing the list after making the options changed them. A collection expression
  (`Points = [p1, p2]`) works as before; a list is passed as `[.. list]` (unit 13P, decision 2044).
- **The public API is on record:** kernel/docs/api/public-api.txt lists every public type and member of the four
  assemblies, and modeling/docs/public-api.txt the modelling layer's, one line each; a test fails until the file
  matches, so the file's history shows what each change added, removed or changed. A second test fails on anything
  public that could change a value once made (design-rules.md, section 3; decision 2043).
- **Notes and sheets in drawings** (unit 13F2): `DrawingNote` puts text on a `LineDrawing` (`WithNotes`), in any font,
  at a size, alignment and rotation; `Svg` writes notes as filled outlines by default or as `<text>` with
  `SvgOptions.TextOutput`. `Sheet` lays views of a part out on ISO A0 to A10, US or ANSI C to E paper with a border and a
  title block the caller fills, as one drawing in millimetres; `SvgOptions.Area` places a page on the view plane, and
  `Sheet.PageOptions` gives the paper's. Drawings without notes are written as before (decisions 2030 to 2033).
- **Fonts and text** (unit 13D): `Kerf.Fonts` reads TrueType and OpenType fonts (`.ttf`, `.otf`, `.ttc`) with a managed
  reader of Kerf's own, giving FreeType's outlines (to 4.4e-7 of the em over half a million glyphs of 376 fonts), pair
  kerning from GPOS or `kern`, and FreeType's metrics; finds installed fonts by family and style on Windows, macOS and
  Linux; ships Liberation Sans as the default font (SIL Open Font Licence 1.1, in THIRD-PARTY-NOTICES.md); and draws
  text as faces with `TextShapes.Make`, holes in letters as holes: on a TrueType font of 2,048 units to the em the same
  faces, areas and boxes as build123d's `Text` on native OCCT to 1e-13, and within FreeType's rounding (2e-6) on others. A damaged or hostile font fails with `font.malformed` or `font.limit-exceeded`; a character the
  font hasn't fails with `text.missing-glyph`, naming it (decisions 2018 to 2023).
- **`TightCorners.Collapse` is about 10 times quicker on the guide's box and on a user's housing end, allocating about a 40th,** with the same faces, edges and history: where nothing else of the part comes near the chamfer it's built from its faces, not by a Boolean, and its edges are exact lines and circles where they were B-splines (decisions 2025 to 2027). The faces over arcs that don't collapse are OCCT's cones, where they were B-splines.
- **The kernel's argument exceptions are types of its own,** each derived from .NET's of the same name
  (`ArgumentException`, `ArgumentOutOfRangeException`, `ArgumentNullException`) with the same message, and recognised
  by the new `Diagnostic.IsKernelArgumentError`, so a caller can tell the kernel's refusal of a value from its own
  errors however the runtime compiled the call. `catch (ArgumentException)` catches them as before; a check of the
  exact type sees the subclass (decision 2028).
- **A primitive too small to be valid fails, carrying the shape,** where it was a success: a cylinder, sphere or torus
  of a radius under 1e-7, an arc of a nanometre, a wedge's top as narrow, and a face on a surface's bounds as narrow
  (decision 2029).
- **A small part fused onto a large one is checked at few points again:** 0.4.0's proof that a fuse lost nothing (decision 1937) classified points of the small part's faces that were already on the result, and measured their distances. A detent bump's fuse onto a user's door was 351 MB and about 4 times 0.3.0's time; it is now 24 MB and quicker than 0.3.0. A screw boss's fuse is 85 to 17 MB, at 1.3 to 1.4 times 0.3.0's time. The verdicts are the same (decisions 2034 to 2038). **A solid's classifier no longer intersects its ray with the planes, cylinders, cones and spheres it passes well clear of,** with the same states, so the Booleans' checks over the corpus take about a third less time.

## 0.4.0

- **Silent wrong answers found and fixed,** in line with phase 12's aim of trustworthy results first: Cuts of crossing
  cylinders, torus and sphere meshes outside the deflection asked, 2D offsets inwards up to 1% off, length-and-angle
  chamfers that came back valid and wrong, and an offset that reported a volume of 3.7e101. Each is now right, or a
  failure that carries the shape and says why (`docs/phase12-plan.md`).
- **Bento's examples recalculate in 263 ms (native OCCT 8.0.1: 685 ms) with 120 MB allocated,** from 265 ms and 126 MB
  at 0.3.0, and open in 530 ms (native 921 ms), at [the release's run](docs/benchmarks/2026-11-09-2a330b9b7.md) on a
  quiet machine. Booleans on ordinary extrude-and-cut parts take 0.56 times native's time, and 0.94 times with Kerf's
  checks of each result (decisions 2000 and 2001).
- **Breaking:** `MeshOptions.ControlAllSurfaces` has gone, as every surface now keeps to the deflection without it.
- **A chamfer longer than the tightest convex arc or ellipse in a plane beside its edges is refused at once, saying what fits** (`fillet.too-large`), where it was built and then failed as broken, after up to a few hundred milliseconds; and **a chamfer by a length and an angle past it, which came back valid but wrong, now fails too.** Below the limit nothing changes (decision 1985). **A broken chamfer's `result.invalid` says it couldn't be built at that length** (1986). **`ChamferLimit(edges)`**, as `FilletLimit`, gives the most one chamfer length can be (1987).
- **`ChamferOptions.TightCorners = TightCorners.Collapse` chamfers past corners tighter than the chamfer:** on a whole loop of a planar face of lines and arcs, its sides square to it, a convex arc whose radius is no more than the length on that face collapses to the point where the straight insets beside it meet, and the chamfer over it is the oblique cone from there, tangent to its neighbours; checked against the volume and area the outline gives (decision 1988, `docs/chamfer-corners.md`). Off by default, and then nothing changes; other cases with such a corner are refused, saying why.
- **The renderer draws see-through items:** a `SceneItem` or face colour with an opacity under 1 is see-through, its edges too, laid over what's behind it in depth order at each sample, so the order of the items doesn't matter. Scenes with nothing see-through give the same pixels as before (decision 1998).
- **`Shell.FromPolygons`** builds a shell of planar polygons that share their corners and edges, with nothing sewn (decision 1995).
- **Fusing a second boss or rib onto a part allocates about a third less,** with the same result: classifying many points in one frozen solid maps its edges' faces once, not once a point (decision 2001).
- **A Boolean's check of its result's volume is about twice as quick on parts built by many cuts and fuses,** with the same verdicts: it keeps the volume it measured of a result, which the next Boolean measures again as its object (decision 2000).
- **Meshing allocates 5% less over `data/occ`, and up to 11% less on shapes with tori and spheres, and its angular check estimates each node's normal once,** with the same meshes: the checks of deviation no longer grow a set of node pairs (decisions 1977, 1978).
- **A 2D offset inwards past a curve's sharpest bend is within 0.1% of the distance,** where it was up to 1% too far in, silently, as in OCCT: the polyline that stands in for such an edge is drawn to 0.001 of the distance, with about 3 times its edges, and to OCCT's 0.01 where the finer one fails (decision 1980). Nothing else changes.
- **Large `mkvolume`-style Booleans allocate up to a third less** (19% over the corpus's cases), with the same shapes: a frozen 2D B-spline keeps the boxes of the arcs it was bounded over (decision 1975).
- **A STEP file past the reader's limits fails as `exchange.limit-exceeded`,** as documented, where it was `exchange.failed` (decision 1965).
- **A STEP solid written as a faceted B-rep with voids is read with its voids,** from any file; they were lost (decision 1963).
- **The box of a half-infinite parabola or hyperbola, or of a ray not along an axis, holds it:** it was open on the wrong sides (decision 1964).
- **A STEP spline with fewer poles than its degree needs, or a surface of a degree out of range, is an entity not translated,** where reading it threw (decision 1966).
- **A validity check of a placed, meshed shape allocates about half as much,** with the same verdicts: it no longer composes placements it doesn't read (decision 1971).
- **Shape healing allocates 6% less in `ShapeFix` and 3% less on a STEP import,** with the same shapes: a wire's 2D intersections make only the intersector they use, and orienting a shell builds no tree of its edges (decisions 1973 and 1974).
- **A Boolean's check that searches on B-spline edges is about a third cheaper** (decision 1950): a curve keeps its values at the ends of its range, the same values as before.
- **`ThickSolid` is checked and retried as `Offset` and `Hollow` are:** a cone with its apex, inwards with round joins, is made with mitres and says so, and an offset that comes out nonsense fails, holding the shape (decision 1947). `OffsetVolumes.Check` is public, as `BooleanVolumes.Check` is. **A hollow solid made outwards that fills the solid it was made around fails** (decision 1948).
- **Meshing allocates less on large faces:** 28% less over `data/occ`, 36% on `terrain.brep` and three quarters on a fine sphere, with the same meshes (decision 1955).
- **`MeshOptions.ControlAllSurfaces` has gone** (a breaking change): the mesh now keeps to the deflection on every kind of surface without it, at an absolute deflection, with no more triangles, where the option added up to 81% and made cones 2.6 times out (decision 1954). Remove it from an initialiser; nothing else changes.
- **A sphere's mesh keeps to the deflection asked,** at an absolute deflection: it could be twice out, silently, and now keeps within it with the same triangles, or a few more where grid nodes beside the seam were lost (decision 1953). A relative deflection keeps OCCT's mesh.
- **A mesh in which no face could be meshed fails,** `meshing.failed`, carrying the mesh with its edges' polylines from `TryGetInvalid`, where it reported success with a warning (decision 1952). Some faces left unmeshed is still a success with `meshing.faces-not-meshed`.
- **A cone offset or hollowed inwards with round joins now works,** where it failed: it's made with mitres, which give the same solid there, and the result carries the warning `offset.join-changed` (decision 1938). A hollow solid made inwards that takes nothing out fails, where it reported success (decision 1939).
- **A mesh of a damaged face fails, carrying the rest, instead of taking all the memory:** `meshing.faces-refused`, with the other faces' mesh from `TryGetInvalid`; glTF, 3MF and OBJ writes fail with `exchange.write-failed`. Six damaged files that ran out of 1.5 GB now fail in under a second, and a loft whose mesh couldn't be cancelled for hours can be (decisions 1942 and 1944). OBJ no longer lets a mesh past `MaxTriangles` out as an internal exception.
- **Running out of memory, or a cancel, is no longer turned into an ordinary failure** in a mesh, a loft's recovery or a fillet's message (decision 1943).
- **More loops a damaged parameter could keep going for ever now fail** (decision 1945).

- **An offset that comes out nonsense now fails, holding the shape:** a cone with its apex offset inwards reported success with a volume of 3.7e101 (decision 1918). With `Join = JoinKind.Intersection` an upright cone gives the right answer.
- **`Face.FromSurface` with bounds off the surface fails,** where it reported success (decision 1919).
- **STEP names that aren't ASCII are written as the format's directives,** not raw UTF-8, and read back the same (OCCT #1686, decision 1920).
- **A damaged file can't hang a read or a mesh that's cancelled:** a parameter too far from its range to reach, a file of 2^40 shapes in 20 kB, and a BREP with `nan` or `inf` in it are failures (decisions 1913, 1914, 1916); more of a mesh and of a STEP read can be cancelled (decision 1915).
- **A Common, Cut or Fuse that comes out wrong is tried with its inputs the other way round, and that result returned, with a warning, if it's right:** #1643's lofts now give the right answers (decision 1937). **A Fuse that lost part of an input now fails,** carrying the shape.
- **A general transform of a shape holding a mesh keeps its triangles facing outwards and its normals square to them,** and doesn't move a located mesh twice (decision 1936).
- **A Cut, Common or Fuse no longer goes wrong where a section curve stops just short of another:** on #1659's loft and cylinder the Cut removed nothing, which had become a failure, and now it's right (decision 1935).
- **A closed section curve between surfaces that cross at a shallow angle is no longer lost as a tangency,** which gave a Common with an edge missing and the wrong area (decision 1934).
- **A chamfer that fails says which edges failed and why,** and a 2D chamfer given the same corner twice says so, where it was an internal fault (decision 1933).
- **A Common or Cut of faces with a solid fails, carrying the shape, if it kept the wrong side of the solid at points it can prove it:** a lost section edge used to pass with 24% too much area (decision 1932).
- **`GeneralTransform3D.ToTransform` accepts a rotation and a uniform scale given as a matrix,** which it refused (decision 1931).
- **A cone from a STEP file whose seam leans by a rounding error now meshes:** it had no triangles (decision 1930).
- **A thin torus's mesh keeps to the deflection asked:** it could be three times out, and say nothing (decision 1929).
- **An extrusion along its own plane, a loft of sections in one plane and a sweep along the section's plane now fail,** carrying the empty solid, where they reported success (decision 1927).
- **A minimum distance between parts that intersect is zero:** where their faces cross inside both, with no edge or vertex involved, it used to report the nearest vertex (decision 1926).
- **A parallel operation's progress never runs backwards,** and a progress callback gets its reports one at a time (decision 1903).
- **A cube rounded all over is a sphere, a bar is a capsule, and a plate is a pillow, at the radius that just fits:** fillets where edges meet at a limit now work, with corners on exact spheres, as do slanted ends, a chain round a top, an L's top with its re-entrant corner, and convex and concave edges that touch. `MaxFillet` gives that radius itself. What the fillet algorithm makes invalid is now also tried by this path before it's reported.

- **A disc's rim rounded to its full height, full rounds, hemispheres and a sphere from a short cylinder work,** as does a hole's rim or a boss's foot rounded to its wall's height: circular edges between a plane, cylinder or cone, with the result checked by Pappus, on exact tori and spheres.

- **A fillet too large for a circular edge between a plane, cylinder or cone now says what fits:** `FilletLimit` gives the radius, and `Fillet` refuses above it at once, with a radius within tolerance of it taken as it.
- **Crossing cylinders of equal radius are right more often, and at more sizes:** a Cut 0.8% out at a radius of 0.5, Cuts up to 16% out and Fuses up to 16.5% out, each valid and reported as a success, are right now, and failures over radii from 0.01 to 10,000 fall from 576 to 329 of 18,306 (`docs/reliability.md`). **A result that nearly touched is checked at points too:** it can fail with `result.invalid` where it passed.
- **`CentreOfArea()`** gives the centre of a shape's faces' area without its moments, exact for a planar face bounded by lines and circles.
- **A fillet that can't fit fails at once and says what does,** where it could take seconds; a radius within the shape's tolerance of the limit is the limit, the same in every figure, on either side (decisions 1898, 1899). All of a cube's edges past half its side used to fail with `result.invalid`, carrying what it made; now with `fillet.too-large`. A fillet just below a limit, by under the tolerance, no longer leaves faces narrower than that.
- **`FilletLimit` no longer claims a limit where the next face is within 0.1 radians,** as the fillet rolls on to that face, rightly.

## 0.3.0

- **Bento's examples recalculate about 4.6 times as fast as at 0.2.0, with 72% fewer bytes:** 265 ms from 1,211 ms, where native OCCT 8.0.1 takes 685 ms, and 126 MB from 450 MB, measured on a quiet machine with ReadyToRun (`docs/performance.md`). Opening them, cold, takes 518 ms from 1,764 ms (native 921 ms). A host's settings, as in `docs/performance.md`, give a recalculation of 166 ms and 24 copies in parallel in 530 ms, a speed-up of 7.5×. A host that loads Kerf collectibly or from bytes gets none of the ReadyToRun figures: the runtime compiles it all, and the first operation takes much longer (`docs/performance.md`, "Where it stands").
- **Recalculation and a parallel round are about a fifth quicker, with about a fifth fewer bytes,** on Bento's examples, with the same shapes and meshes (a loaded machine). `IntegrateVolume` and `IntegrateArea` with a tolerance give planar faces exactly, so a result can differ from before in its last digits.
- **Equal cylinders that nearly cross are right:** a round notch, offset by rounding or an imported file, could remove nothing or fail; now Cut, Common and Fuse are right at the offsets measured, for radii of 0.5 and 5 (`docs/reliability.md`). A radius of 500 can still fail.
- **`IntegrateVolume()` and `IntegrateArea()` are precise by default,** to 1e-6: they could be 18% out on faces bounded by a walked intersection. `MassOptions { Tolerance = 0 }` asks for the fixed points.
- **A fillet that can't be made fails sooner:** 0.2 to 0.6 s where it took 4 to 7 s. **`Face.Classify` with a NaN or infinite parameter** answers `Out`; it never returned.
- **A fuse as large as both its inputs, with points inside both, fails.**
- **Kept shapes take less memory, and importing large STEP files peaks lower:** a patterned shape up to 55% less and a STEP import with many B-splines 35% less, as equal data is now shared, and about 20% less otherwise; `bug30790`'s largest live data during its import fell from 178 to 110 MB. Every shape, mesh and record reads the same.
- **Fillets and chamfers that just fit work:** a radius equal to a face's width on a straight edge between planes, two fillets that meet on a face (a plate's end fully rounded), four edges that make a cylinder, and a chamfer of a face's whole width are built exactly, where they used to fail although a hair less worked. Only what used to fail changes. Corners and circular edges at a limit still fail. A size that doesn't fit fails with `FilletOperations.TooLarge`, saying what fits, and `FilletLimit` gives it (decisions 1847 to 1849).
- **Nothing a user or a file controls should end the process now** (`docs/reliability.md`). Compounds and `ModelNode` trees nest at most 64 levels, and past that `Compound.Create` and `ModelNode.Assembly` throw `ArgumentException`, and a STEP, glTF or BREP file fails: a STEP file of assemblies 990 levels deep used to end it with a stack overflow, as did composite curves 3,000 deep, which now fail like it (deep trimmed curves and offset surfaces, which used to go missing silently, fail too), as did about 3,000 moves of a shape, or `Transformed` on 300 levels. A compound whose walk would visit more than 100 million shapes is refused too (decision 1857).
- **`Kerf.Cancellation`:** `using (Cancellation.Use(token))` stops every Kerf operation inside it, which take no token or can't, such as the operators. Fillets and chamfers, which ignored their token until the end (24 s on a large one), hidden lines, and the long searches inside Booleans now stop within milliseconds to a few hundred.
- **A mesh too large to be meant fails at once:** `MeshOptions.MaxTriangles`, 10 million by default, `meshing.too-large`, where a tiny deflection used to take all the memory. Results below it are unchanged.
- **A Boolean whose result is proved wrong fails, carrying the shape:** a common larger than the smaller input, a cut outside A − B to A, a fuse outside the larger input to A + B, a solid inside out in the result, and an empty common or a cut that removed nothing where points lie well inside both inputs. `result.invalid`, leaving it out with `BooleanOptions.CheckResult = false`; `BooleanVolumes.Check` is the check itself. For solids only (decisions 1860 to 1868; OCCT #1629, #1643, #1659, #245).
- **The validity check is cheaper on small shapes:** about half the bytes and a third less time on a box, a prism or many small solids (from a loaded machine), and about 8% fewer bytes over a recalculation of Bento's examples. No verdict or status changes: compared with the old check, on every sub-shape, over the corpus's Boolean, blend, chamfer and healing groups.
- A fuse with a compound of reversed solids no longer drops them (#1613), and a cut by a helical tube no longer removes nothing depending on where it leaves (#1543).
- A fillet or chamfer whose tolerance passes its size fails with `result.invalid`, carrying the shape, rather than succeeding with a wrong volume (#1639).
- `BooleanOptions.ApproximateSection` is true by default: without it a section can lose most of a curve (#1124).
- `UnifySameDomain` no longer makes a box cut by a sphere invalid, or a closed pipe unmeshable (#1541, #1340, #1310).
- A STEP offset surface whose basis is only C0 keeps its face on reading (#994).
- A reused solid classifier's answer no longer depends on the points it classified before (#1692).

- **A partial torus is a slice of the tube (a bug fix; results change):** `Solid.Torus` with `MinorStart` and `MinorEnd` closes the arc of the section with a straight line across its ends, not OCCT's flat discs to the axis: 53.5 and not 210.6 for the outer half with R = 5, r = 1. The engine's `MakeTorus` is unchanged.
- **A default sweep that fails tries another frame:** `Sweeps.Sweep` with the corrected Frenet frame tries the Frenet and then the discrete frame, takes the first valid result, and says so in a warning (`Sweeps.SweptWithFrenet`, `Sweeps.SweptWithDiscrete`). `SweepOptions.TryOtherFrames = false` keeps the failure. OCCT #1630.
- **Threads keep less memory between operations:** after Bento's examples in parallel, 72 MB on 51 threads became 20 MB on 53 threads, by lower limits on each thread's work sets and weak references for anything larger (decisions 1761 to 1763). Fillet sections, over-determined root searches and intersecting edges in healing allocate up to a third less on the cases that use them (decisions 1764 to 1766). Results are unchanged.
- **Public lengths are true (a bug fix; results change):** `EdgeCurve`, `WireCurve` and `Curve3D`'s `Length`, `LengthBetween` and `ParameterAtLength`, `IntegrateLength` and `MassProperties(Dimension.Length)` were up to 1.5% out on uneven curves, as OCCT's are. The engine's own callers are unchanged (decision 1768). `Solid.Torus` refuses a minor circle reaching its axis (decision 1773). `LengthBetween`'s documents said a reversed range was negative: it never was, and they now say so.
- **Large meshes are quicker, and meshing makes less garbage,** with the same triangles: about a tenth less processor time on large meshes, and 8% fewer bytes on Bento's examples with three quarters fewer full collections (decisions 1756, 1757 and 1759). `MaxFillet` takes about 20% less, and 2D offsets of B-splines about 8% (decisions 1755 and 1758).
- **Fixes for OCCT's own defects (`docs/occt-defects.md`):** Booleans of cylinders about a degree from parallel no longer come out
  empty. An optimal bounding box always holds its shape. Revolving an arc that ends on the axis gives a valid solid. A sweep
  with a parallel guide stays exact. Areas and volumes asked for with a precision are right on periodic and swept faces, so a
  few differ from before. A ring of concentric circles can be offset inward. Mirroring through a point now inverts correctly.
  NaN is refused as a radius or an angle.
- **More of OCCT's defects fixed (a bug fix; results change where it was wrong):** `Unify` and a simplified Boolean no longer spoil a good result, where OCCT's clean gives an
  invalid shape up to 17% out in volume. A sphere touching a torus along a circle fuses, cuts and commons correctly, where OCCT's fuse was empty; a fuse that comes out empty from
  shapes with something in them fails. An offset surface on a mirrored plane is on the right side. `ApproximateBSplines` keeps a cylinder and a sphere valid. A direction refuses NaN and
  infinity. A torus within tolerance of horn is written to STEP as a torus.
- **No operation reports success for an invalid result (breaking).** Booleans, fillets, chamfers, offsets, sweeps, lofts, features and healing now
  check what they made and fail with `result.invalid`, saying what's wrong and naming the sub-shapes. `Result<T>.TryGetInvalid` gives the shape to a
  caller who wants to look at it; `Value` still throws. `CheckResult = false` on the options, or `checkResult: false`, leaves the check out. `Fix`'s
  warning `healing.not-fixed` is gone: it's this failure. `Validate` runs serially on small shapes. See `docs/api/README.md`, section 2.2 (decisions
  1742, 1791 to 1796).
- **STEP export uses about a third less CPU and half the memory, and import with healing about 10% to 15% less CPU,** with the same output (measured on a loaded machine; decisions 1727 to 1731).
- **Every public member of the kernel has XML docs,** including `Kerf.Geometry`'s value types, saying units, handedness and what
  throws; a new one without docs fails the build (CS1591). The docs of `Kerf.Geometry` name the exception you actually catch.
- **Tangent circles and root finders, fixes that change results:** a circle tangent to a curve through a point, with its
  centre on a curve, is now solved rather than failing by chance, and one tangent to a circle and a curve with its centre
  on a circle no longer throws. Bisection takes an end of its bracket that is already a root, where it returned the other
  end. A distance field built in parallel gives the serial result (decisions 1749 to 1752).
- **Fillets and chamfers, three fixes that change results:** the edges between a fillet and its faces are coded tangent,
  as in OCCT, so a draft can follow a fillet, and saved BRep files gain those lines. A fillet that runs past a Bezier or
  B-spline face puts the face on the surface it extended, where the result used to be invalid. A closed edge filleted
  with no radius at its one vertex no longer leaves the old face behind as well (`docs/corpus-failures.md`; decisions
  1719 to 1721).
- **A fillet or chamfer that would silently lose a face of an open shell now fails:** a chamfer whose curves don't close on a face used to
  drop that face and the one beside it and look valid. OCCT gives an invalid shape there. Two other results change, to OCCT's: a
  fillet's boundary running along an edge no longer leaves that edge in the face beside it, and a stub of an edge is no longer kept
  (decisions 1735, 1736).
- **A projected pcurve is checked on a spline with very uneven speed:** where OCCT's standard projector misses a fast stretch, by 10
  on a cylinder of radius 5 with the status "done", the projection uses points spread by knot span, or fails (decision 1737).

- **Names, cleaned up (no results change):** the geometry's `With…` methods that kept OCCT's abbreviations now say what they set
  (`WithCirc`, `WithCirc2d` → `WithCircle`; `WithElips` → `WithEllipse`; `WithHypr` → `WithHyperbola`; `WithLin` → `WithLine`; `WithParab` →
  `WithParabola`; `WithPln` → `WithPlane`; `WithTrsf` → `WithTransform`). `EulerSequence`'s members lose their underscore (`ExtrinsicXYZ`), and
  `TransformForm`'s are `PointMirror`, `AxisMirror`, `PlaneMirror` and `Composite`. `Direction2D.D`, `Direction3D.D` and the constructors that
  take them are gone from the API: use `UnitX` and the like. About 750 parameters of public members have full names (`a1` → `axis`, `ang` →
  `angle`, `p` → `point`, `raiseExc` → `throwOnInvalid`), which matters only to a call that names its arguments.
- **The corpus's memory and time checks give one answer:** cases that read their process's own figures run in a process of their own, and a heap reading holds only what the case keeps, so they no longer pass or fail by what else is running. Nothing in the library changed.
- **Much less memory churned:** exploring a shape allocates nothing, and a curve on a plane is no longer projected again for each question. A
  recalculation of Bento's examples allocates 17% less, STEP import with healing 29%, and `ShapeFix` 39%. Results are unchanged.
- **Some long operations are far lighter:** edges against free-form faces in a Boolean, area and volume to a precision, curve fitting in face-face intersections, and healing allocate half or less on the cases measured (one Boolean 5.2 GB to 1.1 GB; a volume maker with its checks 37 GB to 13 GB; ShapeFixer on 289 STEP files by a third). STEP export allocates a fifth less, and PNG's filter takes a fifth of the time. Every result is the same.
- **Quicker to open:** the first use of Kerf in a process, as a workbook opening, takes about a third less time (745 ms to 509 on Bento's examples), and early recalculations about a quarter less. The packages are compiled with more of the framework's code and generics in them, and are about 20% larger (19.5 MB to 23.4 MB). Results don't change, and there's nothing to set.
- **Runtime settings for a host, measured:** the README lists them. A parallel round of Bento's examples takes 620 ms against 2,700 ms under the runtime's defaults, and a recalculation 180 ms against 360. `Placement.Inverted` keeps its result, for 2% less allocation. All of the kernel's locks stay, because a trace found no time lost on any of them.
- **STEP's header names Kerf:** organisation `Kerf`, processor `Kerf STEP processor 0.3.0`, product `Kerf STEP translator N`, and
  a description saying Kerf derives from Open CASCADE Technology. Files naming Open CASCADE read as before. STL's default
  header is `STL Exported by Kerf`.
- **Messages in Kerf's terms:** exceptions and diagnostics no longer name OCCT's types (`gp_Dir`, `TopoDS_Face`). Codes don't change.
- **`MeshOptions.ControlAllSurfaces`,** off by default: also checks surface deflection on elementary surfaces, for long fillets that otherwise stray from it.
- **StepTidy:** `StepWriteOptions.CleanDuplicates` merges exactly equal entities when writing STEP, 17.9% smaller over the
  dataset's files. Off by default.
- **Joining edges on part of a Bezier curve:** the joined curve now follows that part. OCCT trimmed it twice, so it came back shorter and on the wrong parameters.
- **Faster optimal boxes:** a torus patch's is worked out rather than searched for, and `AddOptimal` skips faces that can't enlarge the box.
  The results differ by 1e-7 at most.
- **Unifying (and so a simplified Boolean) no longer fails on two kinds of valid shape:** edges meeting where one has a
  zero-length tangent, as a B-spline with its end pole repeated, are left unmerged, and infinite lines, which have no
  vertices, pass through. In OCCT both raise (`docs/occt-issues.md`; decisions 1652 and 1653).

## 0.2.0

The first release as Kerf.Kernel, replacing `OcctNet.Foundation`, `OcctNet.ModelingData`, `OcctNet.ModelingAlgorithms`
and `OcctNet.DataExchange`. Every name and most signatures changed from the `OcctNet.*` and `Build123d` packages, and there's no compatibility
layer. Before 1.0 a minor version may break the API again.

- **A public API for .NET** (`docs/api`): namespaces by area (`Kerf.Geometry`, `Kerf.Topology`, `Kerf.Booleans`,
  `Kerf.Exchange`…), .NET names and 0-based indexing. The engine is internal, in `Kerf.Engine.*`.
- **Immutable, with no copy at entry:** public values never change, and algorithms never write into their inputs, so
  results share the faces they don't change.
- **Results:** expected failures come back as `Result` and `Result<T>` with diagnostics. No engine exception reaches a
  public caller; misuse throws .NET's own exceptions.
- **OCCT's bugs:** triaged, and the ones on the fix list fixed; each is recorded in `docs/occt-issues.md`.
- **Images:** hidden-line drawings as SVG, and shaded pictures as PNG, in managed code.
- **No dependencies beyond .NET:** Schematiq.Collections and native OCCT are gone. Native OCCT's results stay as frozen
  recordings for the tests.
- **Files say who wrote them:** glTF, 3MF and OBJ files name Kerf as their generator. STEP output is unchanged, so its
  header still says Open CASCADE.
- **Not done yet:** the coverage floor, and the rest of `docs/phase11-plan.md`.

The units, oldest first:

Phase 10 (part): one repository, Kerf (unit 10R).
- OCCT.NET and build123d.NET move, with their histories, into one repository: `kernel/` and `modeling/`. The packages
  keep their names until 0.2.0, when they become Kerf.Kernel and Kerf.Modeling.

Phase 10 (part): conventions and tooling (unit 10C).
- `tools/kerf-rename`: the renamer that unit 10E uses to move the kernel and the modelling layer to .NET names, from a
  reviewed name map (types and namespaces, members, methods that become properties, and the systematic rules for
  parameters, fields, locals and methods), reporting every rename it drops rather than guessing. It drafts the
  systematic part of a map from the code, and applies a map to another repository (Bento) as well.
- `docs/design-rules.md`: the rules for new and redesigned code (names, values and references, immutability,
  operations, results and errors, collections, spans, nullability, modern C#, state); translation-rules.md stays as the
  rules the port followed.
- A root `.editorconfig` with .NET's naming rules, inert until 10E turns them on folder by folder.
- No change to the libraries: the pilot rename of gp and math stays on an unmerged branch.

Phase 10 (part): OCCT's bugs triaged (unit 10K's first half).
- Every bug in docs/occt-issues.md that the port reproduced to match native OCCT now has a verdict: 134 to fix, 572 to
  fix when their code is next rewritten, 313 to leave, 135 already settled by the port. The ones to fix are those a
  user would see: wrong Boolean or bounding-box results, hangs and failures in healing, sweeps, lofts, 2D offsets,
  drafts and fillets, wrong 2D fillets and chamfers, the 2D tangent-circle solvers, wrong properties and continuity,
  and STEP and STL files read or written wrong. docs/occt-issues-triage.md lists them in eight batches by impact,
  with each bug's site and the tests that will change. No change to the libraries yet.
Phase 10 (part): the public API design (unit 10D).
- `docs/api`: the design of Kerf.Kernel's public API, for review: an overview of results and diagnostics, options,
  cancellation, values, shapes and collections, and an API review for each area (geometry, topology, construction,
  Booleans, fillets, offsets and features, healing, measurement, meshing, exchange), each mapped from today's types.
- Every public type classified as public API, engine or removed (`docs/api/classification.tsv`, from rules by package
  with `tools/api-classify.cs`), and the draft name map for the rename (`docs/api/kerf.map`).
- No change to the libraries.
Phase 10 (part): test independence (unit 10A).
- The oracle tests no longer need native OCCT: native's results are recorded (`tests/OcctNet.Oracle.Tests/Recordings`,
  109 MB) and replayed through a generated facade, the port compared with them exactly as before; they can be recorded
  again while native OCCT exists. They join Kerf.slnx. The largest corpora and random runs are sampled in the
  recordings (run in full live).
- The differential run compares build123d.NET's suite on OCCT.NET with native's log as recorded (digests, properties,
  and the texts that differed).
- `tools/coverage.ps1` measures line coverage per OCCT package (`docs/coverage.md`).
Phase 10 (part): build123d.NET on OCCT.NET alone (unit 10B).
- Native OCCT is gone from the repository: build123d.NET's native backend (its bindings, shim, generator and native
  build), and with it the oracle tests' recording and live modes. The oracle replays native's results as recorded in
  unit 10A, frozen; `tools/oracle-facade.cs` and `b3d-differential.ps1 -Record` went. The benchmarks time the port
  alone, and build without native OCCT again.
- Public for the modelling layer, which reached them with `UnsafeAccessor`: `TopoDS_Builder`'s constructor, `Make*`,
  `Add` and `Remove`; `BRep_Builder` and its `MakeFace` of a triangulation; `TopoDS_TShape.FreezeGraph`. Engine API,
  internal again once 10L's public API replaces them.
- `tools/pack-nuget.ps1` packs `Build123d` from the repository, without `Build123d.OcctNet`, which is gone.
Phase 10 (part): the rename (unit 10E). **Breaking: every name changes.**
- The packages are `Kerf.Kernel.Foundation`, `Kerf.Kernel.ModelingData`, `Kerf.Kernel.ModelingAlgorithms` and
  `Kerf.Kernel.DataExchange`, at 0.2.0 (the `OcctNet.*` packages end at 0.1.0).
- Types are in namespaces by area without OCCT's package prefixes: the public values and curves in `Kerf.Geometry`
  (`gp_Pnt` is `Point3D`, `gp_Cylinder` is `Cylinder`, `Geom_BSplineCurve` is `BSplineCurve3D`), the shapes in
  `Kerf.Topology` (`TopoDS_Edge` is `Edge`, `TopLoc_Location` is `Placement`), everything else in `Kerf.Engine.<Area>`
  (`BOPAlgo_PaveFiller` is `Kerf.Engine.Booleans.PaveFiller`). Members, parameters and fields follow .NET's naming
  (`theX` is `x`, `myX` is `_x`; `NbPoles()` is the property `PoleCount`). `docs/api/kerf.map` says what each OCCT name
  became; the types 10J replaces (NCollection, TCollection) keep their names in `Occt`.
- Exceptions end in `Exception` (`Standard_DomainError` is `DomainErrorException`); their `OcctType`, messages, STEP's
  signatures and every other text OCCT prints keep OCCT's names (`OcctTypeNames`).
- The analyzers are `Kerf.Analyzers`, with ids `KERF0001` and `KERF0002`; .NET naming (IDE1006) is an error in the
  build where the code obeys it.
- No behaviour changes: every test passes as before.
Phase 10 (part): the working overlay (unit 10H1).
- An operation can now run OCCT's in-place code on a caller's frozen shape without copying it: its writes go to working
  copies of the TShapes it changes, which it reads back, and its result shares every sub-shape it didn't change, with a
  direct history (`WorkingOverlay`, internal; docs/overlay-survey.md lists the 110 copy-at-entry sites 10H2 to 10H6
  convert). Without an open overlay nothing changes.
- ShapeFix_Edge's and ShapeFix_ShapeTolerance's twins (`AddPCurveFixed`, `VertexToleranceFixed`, `ToleranceLimited`, …)
  run on it instead of a copy of their input: the same results, faster.

Phase 10 (part): errors (unit 10F).
- `Kerf.Result<T>`, `Result`, `Diagnostic` (a severity, a stable string code, a plain message and, from ModelingData,
  the sub-shapes concerned), `DiagnosticCode`, `Severity` and `KerfException`, in Foundation; `Built<T>` in
  ModelingData. Nothing public returns them yet: unit 10L's operations will.
- Bridges from OCCT's error models to diagnostics: `FailureDiagnostics` (exceptions), `AlertDiagnostics` (a report's
  alerts), `StatusDiagnostics` and `OperationDiagnostics` (the status enums; a failed operation), `ExchangeDiagnostics`
  (`IFSelect_ReturnStatus`). docs/api/diagnostics.md lists the codes.
- `Resource_Manager.TryGetInteger`; ShapeProcess reads its parameters without catching an exception for each one that
  isn't set (results unchanged).
Phase 10 (part): immutability (unit 10G). **Breaking for code that changed values in place.**
- gp's values are `readonly struct`s: `Point3D`, `Vector3D`, `Direction3D`, `Axis3D`, `Frame3D`, `CoordinateSystem`,
  `Transform3D`, `GeneralTransform3D`, `Matrix3x3`, the conics and quadrics and their 2D twins, and `Placement`. Their
  in-place mutators (internal since phase 5) are gone; `Transformed`, `WithX`, `Normalized` and the other returning forms
  give changed values. New: `Vector3D.LinearForm`, `Vector2D.LinearForm`, `Matrix3x3.PreMultiplied`.
- The B-spline and Bézier curves' and surfaces' `Poles()`, `Knots()`, `Weights()` and the like return
  `IReadOnlyList<T>` in place of `PackedList<T>`.
- KERF0003, a build error: a public type of Kerf's public namespaces can't gain a setter, a mutable field or an in-place
  method.
- No behaviour changes: every result is the same to the bit, and every test passes as before.
Phase 10 (part): no copy at entry in the Booleans (unit 10H2).
- The Booleans no longer copy their inputs anywhere: the self-check (`BOPAlgo_CheckerSI`, `BRepAlgoAPI_Check`,
  `bopargcheck`), the wire tools (`BOPAlgo_Tools::WiresToFaces`, `BRepAlgo::ConcatenateWireC0`,
  `BRepAlgo_FaceRestrictor`, `TopOpeBRepBuild_WireToFace`), the cells builder, defeaturing's removal of internal wires,
  and the periodicity's trim and repetitions (`BOPAlgo_MakePeriodic`, `BOPAlgo_MakeConnected`) run OCCT's in-place code
  in a working overlay. Results are as before; the periodic and connected shapes' histories now record a sub-shape as
  modified only when it changed.
- The general fuse and `BRepAlgoAPI_*` keep OCCT's non-destructive mode on frozen arguments; a Boolean run inside
  another operation's overlay is destructive, as OCCT's on an unlocked shape.

Phase 10 (part): state (unit 10I).
- No process-wide settings: what OCCT kept in statics (the message table's additions, ShapeProcess's registered
  operators, the parallel defaults of the Booleans and the mesher, the meshing algorithm's name, BRepLib's precision and
  plane, `Quantity_Color`'s epsilon, the default messenger and report, GeomTools' handler, ShapeAlgo's container, debug
  flags) are settings of `OperationContext` (Foundation): immutable defaults, overridden for a scope
  (`OperationContext.Begin`) or a flow of execution, which flow into the tasks an operation starts and never reach
  another operation, thread or test. OCCT's setters now change the current flow only.
- `ProcessContext.ResourceOverridesSetting`: an operation can run shape processing (the STEP and IGES readers' too)
  with its own resources beside others on the defaults. The resource files compiled in are parsed once; OCCT's cache of
  the last file goes, and `ClearResourceCache` with it.
- `MsgFile.Msg` of an unknown keyword no longer stores the surrogate text, so `HasMsg` stays false for it.
- Removed: `STEPConstruct_Assembly.MakeRelationship()`, which numbered occurrences from a process-wide counter (the form
  taking the caller's counter stays).
- 32 locks go: the registries are built once and published whole, the caches publish without locks, and
  `XSControl_WorkSession`'s process-wide mutex is its controller's, so STEP readers and writers no longer wait for each
  other. docs/state.md lists every static, thread static and lock that remains, and why.
- Concurrency tests run Booleans, fillets, offsets, healing, shape processing, STEP reading and writing, meshing and
  the modelling layer's parts on many threads, each giving its serial BRep text.

Phase 10 (part): no copy at entry in healing (unit 10H4).
- ShapeFix (every fixer and the statics' twins), ShapeBuild's and ShapeConstruct's twins, ShapeUpgrade's dividers and
  `UnifySameDomain`, ShapeProcess's operators and sewing no longer copy a frozen input: they run OCCT's in-place code on
  the caller's shape in a working overlay, and a tool called by another (ShapeFix_Wire by ShapeFix_Face, ShapeFix by
  ShapeProcess) writes into the outer one's, as in OCCT. Results are as before and share more of the input; the input is
  never written, and a twin no longer writes into a caller's unfrozen compound either.
- Tools fixed over several calls (ShapeFix_Face, _Wire, _WireVertex, _Wireframe, _FixSmallFace, _ComposeShell) keep
  their overlay between calls without leaving it open: the shapes they hold show the fixes only in their result.
- The overlay maps its input before assembling the result, which corrects the history of an operation on an unfrozen
  input whose sub-shapes it changed (a Boolean's simplified result). BRepLib's SameParameter and the frozen-shape checks
  write where OCCT does inside an overlay.
- `HealingInputsUnchangedTests` and a STEP import healing test check the inputs untouched; the benchmarks gain
  `healing` (STEP import, ShapeFix_Shape and UnifySameDomain on the dataset's STEP files).


Phase 10 (part): heap and collections (unit 10J).
- `Grid<T>` (`Kerf.Geometry`): a read-only 2D grid, 0-based. `BSplineSurface` and `BezierSurface` return their poles
  and weights as grids (`Poles()`, `Weights()`, `WeightsArray()`); the copy-into overloads `Poles(array)` and
  `Weights(array)` are internal.
- `NCollection_Map` is gone: the engine uses `HashSet<T>` (with the same comparers, and the same iteration order).
- Faster without changing results: a shape's hash is drawn once when its TShape is made; the mesher no longer moves
  its candidate circles when it deletes one; the elementary extrema hold their solutions in fixed-size fields;
  `math_NewtonMinimum` reuses its eigenvalue and LU solvers between iterations; STEP AP214's type tables and MoniTool's
  typed-value library are frozen dictionaries.
- KERF0002 (a map of shapes needs an explicit comparer) works again on Kerf's shape types.
- docs/collections-plan.md: what is left of plan 2.6's collections, type by type.

Phase 10 (part): no copy at entry in construction (unit 10H3).
- Prisms, revolutions, pipes, lofts (`BRepOffsetAPI_ThruSections`, `BRepFill_Generator`), ruled faces and shells,
  evolved shapes, BRepLib's functional twins, the face of a planar wire and the wire maker's merges no longer copy their
  inputs: they run OCCT's in-place code on the caller's shapes in a working overlay, which copies only what they write
  into. Results, and what they share with their inputs, are as before: the prism of a polygon face holds the caller's
  face, its edges and vertices; of a circle face, a new face (the circle takes the cylinder's pcurve, decision 1102).
- Histories answer for the caller's sub-shapes directly. `BRepLib_MakeWire`'s `Modified` records only the edges and
  vertices a merge changed (it recorded every sub-shape of the wire built so far). `BRepPrimAPI_MakeRevol.Degenerated()`
  gives a generating shape's degenerated edge as it stands in the result.
- An algorithm another operation runs (a sweep inside an evolved shape, a loft's generator) writes into that
  operation's overlay, as OCCT writes in place (`WorkingOverlay.BeginUnlessInside`).
- Removed (internal): `BRep_Builder.UpdateVertexOfFrozen`, BRepLib's `UnfreezeResult`, MakeWire's copies for write.
- A construction benchmark (`Kerf.Kernel.Benchmarks -- construction`): allocation falls by up to a third where an input
  was copied whole; Bento's benchmark is unchanged.
- Seven oracle replays whose wires MakeWire builds compare at plan 3.2's second level (`Tape.AcceptOtherArguments`): the
  wires differ from the recordings' only in the Free flag of the caller's edges they now keep.
Phase 10 (part): no copy at entry in offsets, fillets and features (unit 10H5).
- The 3D offset and the thick solid, BRepOffset_Offset's pipes and spheres, BiTgte's rolling ball, the fillet and
  chamfer builder (and FilletSurf's), the 2D fillet, the draft angle, BRepFeat's features and LocOpe's local operations
  no longer copy a frozen input: they run OCCT's in-place code on the caller's shape in a working overlay, and the
  result holds new TShapes only for what changed. Their histories answer for the caller's shapes directly.
- Builders called over several calls (the fillet builder, LocOpe's split and wires on a shape, BRepFeat's makers) keep
  a detached overlay, entered by each call that writes, so nothing stays open between the calls; a second computation
  on one fillet builder starts again from the caller's shape.
- OC5805's thick solid, whose offset surface OCCT enlarges in place, is built as before, the caller's face keeping its
  surface. A second `BRepOffset_MakeOffset` run after `Initialize` no longer fails on the same shapes (OCCT's analysis
  kept the last run's data).
- The simple offset's solid and the offset's thickening mode stay on their copies until construction runs in an overlay:
  their walls are made by BRepLib_MakeFace, which copies frozen edges itself.
- `OffsetInputsUnchangedTests`, `FilletInputsUnchangedTests` and `FeatureInputsUnchangedTests` check the inputs
  untouched; the benchmarks gain `features` (offsets, thick solids, fillets, chamfers, drafts and a boss on frozen
  parts).
Phase 10 (part): OCCT's bugs in Booleans, boxes and distances, and hangs and spurious failures (unit 10K1, batches K1
and K2 of the triage).
- Booleans, boxes, distances: a fuse merges solids whose only shared face OCCT never checked; the boxes of parabola
  and hyperbola arcs contain the arc (they could miss its coordinate extrema, so Booleans and distances could skip a
  touching pair); a distance between a short edge and a face reports the point on the edge, not the origin.
- Hangs: healing's overlap check on a zero-length edge, the B-spline conversion of a surface whose approximation
  always fails, and the corrected Frenet trihedron on offset curves (seconds to minutes; now well under a second) all
  return.
- Spurious failures: a fillet whose radius follows a law (`MakeFillet.Add(law, edge)`); MakeFilling with G2 or C2
  constraints, and C1 now meaning G1 rather than G2; a pipe of a vertex's history; a pipe between two sections on a
  3D path; SweptToElementary on shapes with degenerated edges (most revolved shapes); a loft through closed B-spline
  sections with different knots. The medial axis of a single closed edge reports failure instead of crashing.
- Left for later, with reasons (decision 1441): the 2D offset's two medial-axis failures and some multi-face drafts.
- Recordings these fixes move compare at plan 3.2's third level, each with its reason; occt-issues.md marks the rows
  fixed.

Phase 10 (part): the end of copy at entry (unit 10H6).
- No algorithm copies its input at the entry any more. The offset's thickening mode and the simple offset's solid run
  in working overlays, their walls sharing the caller's edges; the mesher meshes a frozen shape in an overlay of its own
  and returns a result sharing every face it left alone; HLR's outliner works on the caller's shape, so
  `HLRBRep_HLRToShape` finds a caller's sub-shapes in its data as themselves; the reflect lines' SameParameter no
  longer writes into the caller's vertices.
- `BRepTools_CopyAtEntry`, `ExactCopyForWrite`, `HoldsFrozen`, `KeepUnchanged`, `KeepUnchangedIn` and
  `CopyFrozenForWrite` are gone (about 1,000 lines). `CopyData`, `CopyFlags` and `IsSameData` stay for the overlay.
  BRep_Builder's mesher forms `UpdateFaceUnfrozen`/`UpdateEdgeUnfrozen` are `UpdateFaceMesh`/`UpdateEdgeMesh`.
- `WorkingOverlay` has one way to join an operation's overlay, `BeginUnlessWriting` (`BeginUnlessInside` was the same
  rule), and one rule protecting published shapes, `IsReadOnly`, which BRep_Builder's refusals ask through `IsLocked`.
- Copying a mesh out (`MeshExtraction`) writes the normals straight into its buffer instead of computing them on a copy
  of each triangulation: 2.7 MB allocated for a 100,000-triangle sphere instead of 6.5 MB. Its timing test, which failed
  on loaded machines, measures allocation and the best of five runs.

Phase 10 (part): heap and collections, the rest (unit 10J2).
- `NCollection_DataMap` is gone: the engine uses `Dictionary<TKey, TValue>`, with `DictionaryExtensions` (in
  `Kerf.Engine.Collections`) for what the wrapper added: `GetValue` and `GetValueRef` fail with OCCT's
  `NoSuchObjectException` for a missing key, and `SetValueRef`/`GetOrAddValueRef` return the stored value by reference.
- `NCollection_DynamicArray` and `NCollection_Vector` are gone: `List<T>`, with `ListExtensions.SetAt` for OCCT's
  growing `SetValue`.
- `NCollection_IndexedMap` and `NCollection_IndexedDataMap` are gone: `IndexedSet<T>` and `IndexedMap<TKey, TValue>`
  (in `Kerf.Engine.Collections`), numbered from 0; removing an item moves the last one into its place, as in OCCT.
- KERF0002 checks the two indexed collections.
- `tools/collections-rewrite`: the Roslyn rewrite that made these changes, for the types still to go
  (docs/collections-plan.md). Results are unchanged.

Phase 10 (part): OCCT's bugs in construction, properties, extrema and projection (unit 10K2, batches K3, K5 and K6 of
the triage).
- Projection: the pcurve of a helix of more than a turn on a cylinder (a thread), a spiral on a cone or a coil on a
  torus follows the curve (it was off by up to the diameter); a projection's free part after an isoparametric one gets
  its own pcurve; a parabola projected on a plane gets the right focal.
- Extrema: curve-curve extrema run twice report the second run's solutions only; GeomAPI's total curve-curve distance
  keeps the nearest end pair and, on ranges, stays on the ranges; 2D circle intersections give an indirect circle's
  own parameters.
- Properties: BRepGProp's volume by a plane (Vinert) reports its volume and centre; natural faces' adaptive
  integration splits V at the V bounds; curvatures asked before IsCurvatureDefined are the point's; GeomLProp's
  continuity at a B-spline knot is the knot's; a continuous approximation with free ends is done; GProp's elementary
  curves, surfaces and solids (lines, circles, cylinders, cones, spheres, tori) have right centres and inertia.
- Construction: 2D fillets and chamfers keep a face's holes as their own wires, fillet a moved arc the right way and
  trim a reversed neighbour correctly; a distance-angle chamfer between a plane and a cylinder no longer depends on the
  axis direction; NurbsConvert and GTransform keep a meshed face's surface; rational Coons fillings keep their
  boundaries; a revolved feature up to a face at an angle chooses as Perform(Until) does; the sweep section generator
  moves its sections along the path; ExtendFace no longer extends an infinite side.
- Left, with reasons: AdvApp2Var's error estimate (decision 1482), and the row about ExtendFace losing a location,
  which wasn't a bug (1477).
- Recordings these fixes move compare at plan 3.2's third level, each with its reason; occt-issues.md marks the rows.
Phase 10 (part): OCCT's bugs, curve and surface evaluation, conversion, gp and data exchange (unit 10K3, batches K7
and K8).
- Raising the degree of a periodic B-spline keeps the curve (lofts' and fillets' periodic sections and spines).
- Offset curves' third derivatives are right, through the curves and their adaptors, and so the Frenet and corrected
  Frenet frames' derivatives on offset spines; a curve on a surface has the chain rule's third derivative; a torus's
  mixed derivatives have the right signs; a rational bilinear patch's cached second derivatives are right.
- gp: a direction mirrored about an axis, 2D and 3D transformation powers, 2D rotation products, 2D hyperbolas'
  asymptotes and second directrix, and affinities' negative powers are right.
- An offset surface transforms its parameters once; a B-spline surface split in V is reversed in V; a surface's knot
  splitting keeps its U splits when V needs none; canonical recognition finds ellipses at any angle; a cone's implicit
  equation holds away from the origin; an indirect 2D parabola's grid follows its frame; an extrusion adaptor trims
  the direction it is asked to.
- STL: a stream is recognised as a file is (binary files whose header starts "solid" read), and every domain of a
  multi-domain ASCII file is read.
- STEP: rendering methods read as written; styled representations, two complex record kinds and booleans written
  validly; two reflectance styles and TESSELLATED_ITEM read and written; XSControl_Reader reads STEP; 2D trimmed
  curves and rational 2D Bezier curves written; angles written in the file's unit; strings of any length read, and a
  tab ends a string as a space does.
- Binary BRep: a point on a surface keeps its parameters; the files are unchanged, and old ones read right.
- Two rows reclassified to leave (decisions 1493, 1509). The oracle and native comparisons these fixes move compare
  at plan 3.2's third level, each with its reason; occt-issues.md marks the rows fixed.

Phase 10 (part): the public API, part 1: the shared types, geometry and topology (unit 10L1).
- Kerf.Geometry's values read as .NET: `X`, `Y`, `Z`, `Direction`, `Location`, `Radius`… are properties;
  `DistanceTo`, `SquareDistanceTo` and `AngleTo` replace `Distance`, `SquareDistance` and `Angle`; gp's constants are
  static properties (`Point3D.Origin`, `Direction3D.UnitZ`, `Axis3D.ZAxis`, `Frame3D.World`, `Transform3D.Identity`);
  points, vectors and transforms combine with operators (`b - a`, `p + v`, `t * p`); `ToVector3()` and `ToMatrix4x4()`
  convert to System.Numerics.
- Curves and surfaces: `Evaluate`, `Derivatives(u, order)`, `Range`, `Kind` and the surface's `Bounds` replace OCCT's
  `D0`…`DN`, `Value` and out-parameter bounds; `Poles`, `Knots`, `Weights` and the other getters are properties indexed
  from 0; the B-splines and Béziers are built from spans and grids. The concrete classes are sealed.
- Kerf.Topology: `Type`, `Placement` and `Orientation` properties; `IShape<T>`, `TryAs`, `As` and explicit casts;
  `Explore<T>()`, `Children`, `Faces()`, `Edges()`… for every shape type; raw assembly (`Compound.Create`,
  `Wire.Create`…, `WithChildren`, `WithoutChild`); vertices', edges' and faces' data (`Vertex.Point`, `Edge.Range`,
  `TryGetCurve`, `Face.TryGetSurface`, `OuterWire`…); `EdgeCurve` and `FaceSurface`; `ShapeComparer`; `ShapeGraph`.
- New shared types: `Interval`, `Tolerances`, `BoundingBox`, `CurveDerivatives`, `SurfaceDerivatives`, `CurvePoint`,
  `SurfacePoint`, and `ShapeHistory`, which `Built<T>` now carries.
- `Placement` compares by value (its transformation); shapes still compare their placements by identity, as OCCT.
- OCCT-shaped members (`D1(u, out …)`, 1-based `Pole(i)`, members taking `Xyz`) and 277 geometry and topology engine
  types are internal; the kernel's assemblies, its tests, Draw-lite, the benchmarks and, until unit 10M, the modelling
  layer still reach them. `BRepOffset_Interval` is `OffsetInterval`.
- `docs/api/kerf-10l1.map` holds the renames, for kerf-rename to apply to other code (Bento).

Phase 10 (part): the public API, part 2: geometry's operations, construction, Booleans, fillets, offsets and features
(unit 10L2).
- `Kerf.Geometry.GeometryOperations`: arcs and segments (`TrimmedCurve3D.ArcThrough`, `Arc`, `Segment`), fitting
  (`BSplineCurve3D.Interpolate`, `Approximate`, `Join`; `BSplineSurface.Approximate`), conversion (`ToBSpline`,
  `ToCurve2D`, `ToCurve3D`), projection (`Project`, `TryProjectNearest`), intersection (`Intersect`) and
  `surface.TryGetPlane`, each returning a `Result` where it can fail. The splines' `WithPole`, `WithWeight` and
  `WithKnot` are indexed from 0.
- `Kerf.Construction`: `Solid.Box`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Wedge`, `HalfSpace`; `shape.Extrude`,
  `Revolve`, `Sweeps.Sweep`, `Loft`, `Ruled`; `Edge.Line`, `Wire.FromEdges`, `Wire.Polygon`, `Face.FromWire` and the
  other shapes from geometry; `Transformed`, `Mirrored`, `Scaled`; `ShapeProjections.Project`.
- `Kerf.Booleans`: `a.Fuse(b)`, `Cut`, `Common`, `Section`, and `BooleanOperations.FuseAll`, `Split`, `Partition`, with
  `BooleanOptions`; never changing their inputs, simplified by default.
- `Kerf.Fillets`: `Fillet`, `Chamfer`, `Fillet2D`, `Chamfer2D`; a failure names the edges that failed.
- `Kerf.Offsets` and `Kerf.Features`: `Offset`, `Thicken`, `Offset2D`, `solid.Hollow`; `Draft`, `ExtrudeUntil`,
  `SplitFaces`.
- Every operation returns its shape with its history (`Built<T>`), the engine's statuses and alerts as diagnostics, and
  throws `OperationCanceledException` when cancelled.
- `GlueMode` (members `Off`, `Shift`, `Full`), `FilletShape`, `OffsetMode`, `TransitionMode` and `ParametrizationType`
  moved into the public namespaces; 686 more engine types (construction, Booleans, fillets, offsets, features) are
  internal. `docs/api/kerf-10l2.map` holds the renames.
Phase 10 (part): the public API, part 3: measurement, healing, meshing and exchange (unit 10L3).
- `Kerf.Measurement`: `part.Volume()`, `Area()`, `Length()`, `MassProperties(Dimension)`, `BoundingBox()`,
  `OrientedBox()`, `Distance(other)` (a `Result` with the closest points and their supports), `Intersect(line)` and
  `solid.Classify(point)`. `Kerf.Geometry.OrientedBox` is a value.
- `Kerf.Healing`: `Validate()` (a report of every fault, coded `check.not-closed`…), `Fix()`, `Unify()`, `Sew(faces)`,
  `shell.MakeSolid()`, `FixWireframe`, `ConvertToBSpline`, `ConnectEdges`, `FreeBoundaries`, with options records.
- `Kerf.Meshing`: `part.Mesh(options)` gives a `ShapeMesh` of flat buffers (positions, normals, triangles per face,
  edge polylines) and leaves the shape alone: no triangles are stored on its faces. A big mesh copies out with little
  more than its buffers.
- `Kerf.Exchange`: `Step`, `Stl`, `Gltf`, `ThreeMf`, `Obj` and `Brep` read and write streams with `ReadLimits` and
  cancellation, and return `Result`s; assemblies, names and colours travel as `ModelNode`; `Kerf.Color` is sRGB. Files
  are byte for byte what the engine wrote before. Meshes read from STL and glTF are `ShapeMesh`es.
- Engine types renamed so the public names are free: `LinearColor` (Quantity_Color), `Obb` (Bnd_OBB),
  `GltfReadLimits`, `GltfWriterOptions`, `ObjWriterOptions`, `StepLengthUnit`. 1,229 engine types of these areas are
  internal; the kernel, its tests, Draw-lite, the benchmarks and, until 10M, the modelling layer still reach them.

Phase 10 (part): OCCT's bugs in the 2D constraint solvers (unit 10K4, batch K4).
- GccAna's circle solvers (three tangents; two tangents centred on a line or circle; two tangents and a radius; a
  tangent, a centre locus and a radius) return only circles tangent to their arguments with the qualifiers asked,
  find the ones OCCT lost, report the qualifiers the solutions have, the points where they touch, and the centre as
  CenterOn3; none throws where OCCT's range checks did.
- GccAna's line solvers: tangents oriented from tangency to tangency, each pair of qualifiers picking one; each
  solution's own intersection, IsParallel for a parallel one; lines perpendicular to a circle pass through its centre.
- Geom2dGcc: a free-form curve and a point with a centre locus solve instead of throwing; the iterative solvers give
  their parameters, centres and third tangency; a free-form curve centred on a free-form curve finds its circles; a
  line at an angle parallel to the reference no longer throws.
Phase 10 (part): images, line drawings in SVG and shaded pictures in PNG (unit 10L4).
- `Kerf.Drawing`: `part.ProjectLines(camera)` removes hidden lines (OCCT's exact algorithm, or its polygonal one on a
  mesh) and gives a `LineDrawing`: 2D curves (lines, arcs, ellipses, splines, polylines), visible or hidden, sharp,
  smooth, sewn, outline or isoline, each with the edge or face it comes from. `Camera` is orthographic or perspective.
- `Svg.Write` writes a drawing: visible and hidden layers, true arcs and Bézier curves, page size, margins, scale or fit,
  stroke styles; the same drawing gives the same bytes.
- `Renderer.Render` (and `part.Render`, `mesh.Render`, `ModelNode.ToScene`) draws meshes in managed code: depth buffer,
  flat or smooth shading, colours per part or face, feature edges, supersampling, transparent backgrounds. `Png.Encode`
  writes the picture with Kerf's own deflate, so the bytes are the same on every machine. A part at 800 × 600 takes
  under 100 ms, meshing included.
Phase 10 (part): the public API's leftovers (unit 10L5).
- `Kerf.Geometry.Tangents2D`: lines and circles tangent to 2D curves and through points (`Lines`, `Circles`,
  `CirclesCentredAt`), with each solution's points of contact; `Tangency` is a public enum.
- `Kerf.Construction`: `Surfaces.Fill` (an n-sided filling through boundary edges and points) and `Sweeps.Helix`.
  `Revolve` no longer copies its profile: its result shares the profile, as `Extrude`'s does, and its history answers
  for every edge. Both sweeps' histories now hold their caps: the top one generated, the bottom one modified where
  the sweep rebuilt the profile.
- `Kerf.Exchange`: `StepReadOptions.Heal` and `StepWriteOptions.Schema` (AP214, AP203, AP242). `Kerf.Meshing.Triangle`,
  with `GetTriangles()` on a mesh and its faces. `Fix` warns `healing.not-fixed` when its result is still invalid.
- The mesher finishes each triangulation before attaching it, so meshes are frozen as soon as they are attached; the
  results are unchanged.
- 1,161 more engine types are internal: 184 remain public, all but 26 shown by the modelling layer's public API.
Phase 10 (part): the modelling layer on the public API (unit 10M1).
- The modelling layer calls the public API alone, and `Kerf.Modeling` no longer has `InternalsVisibleTo`. What it
  needed was added where it belongs: `Tangents2D.CirclesCentredOn` (two targets or a radius, centre on a locus) and
  `LinesAtAngle`, a target's range; `Curve2D.Project`, `Curve3D.IsPlanar`, `LengthBetween` and `ParameterAtLength`;
  `WireCurve` (a wire as one curve), and on `EdgeCurve` lengths, discretisation, continuity with another edge, frames
  (`Frames`, Frenet or corrected Frenet); `FaceSurface.TryGetCurvature`; `Wire.Connect`, `Face.FromWires`, holes on
  `FromSurface` and `WithHoles`, `WithCurves3D`, `Solid.HalfSpace` of a shell, `Transformed` with copied geometry,
  `Revolve` with a copied profile, edges projected onto shapes; `Face.Classify`, `ParametersOf`, `IsOnFace`,
  `ClassifyPoint` for any shape; `FixFace`, `FixWireframe`, `MisorientedEdges`, `ApproximateBSplines`; `Chamfer2D` by
  corner, `Draft` with an angle per face, `SplitAlong`, `ThickSolid` of any shape, `Offset2D` in a face;
  `Color.TryFromName` and `NearestName`, `OrientedBox.Contains` and `Diagonal`, a transform's quaternion and rotation,
  `Diagnostic.FromException` and `IsKernelFailure`.
- Options where the modelling layer's calls differed from a public default: `BooleanOptions.SectionCurvesOnFaces`,
  `FixOptions.CheckResult`, `WireframeFixOptions`, `ExtrudeUntilOptions.ModifySketchFace`,
  `SweepOptions.CurvilinearEquivalence`, `ConversionOptions.ForceApproximation`, `ApproximationOptions.Smoothing`,
  periodic interpolation's closing parameter and free tangents, and `Edge.FromCurve(curve2d, surface, computeCurve3D:
  false)`. `Sew`'s history records the edges and vertices it merges. A face's `WithHoles` adds its holes (it failed).
- A mesh read from STL or glTF keeps the shape read, faces holding only triangles (`ShapeMesh.TriangulatedShape`).
- The engine types public only for the modelling layer are internal, but for 17 the WebAssembly sample also shows: 44
  public engine types remain (by reflection, top-level), none for the modelling layer.

Phase 10 (part): Kerf.Modeling's .NET API (unit 10M2). No kernel change.
- The modelling layer's public API is redesigned for .NET (decisions 1575 to 1585): LINQ-friendly typed selections,
  typed results for Part, Sketch and Curve, options records, `Try` forms returning `Result<T>` with modelling codes
  beside the kernel's (`modeling.fillet-failed`…; api/diagnostics.md), no `Mode`, tuple conversions or Python operators,
  Python's emulation rewritten as .NET with the same results. Bento's benchmark builds on the new API.
Phase 10 (part): expected failures are results (unit 10M3).
- `KerfException` is gone, with `Result<T>.GetValueOrThrow` and `Result.ThrowIfFailed`: Kerf has no exception type of
  its own. Reading `Value` of a failed result is a programmer's error and throws `InvalidOperationException`, naming the
  first error's code and message. `Match` gives one value either way, and `Select` and `SelectMany` let a chain of
  operations read as a LINQ query that stops at the first failure.

Phase 10 (part): no Schematiq.Collections; the engine internal (unit 10P1).
- The kernel no longer depends on Schematiq.Collections: lists are returned as `IReadOnlyList<T>`, over `ImmutableArray<T>`,
  and `PackedList<T>` is gone. Bento's benchmark and the Booleans are unchanged.
- Every public type of `Occt` and `Kerf.Engine.*` is internal but `Transient`, which stays public as the base of the public
  geometry, with no public or protected members.
- `PublicSurfaceTests` read every public type, and fail on a public type left in the engine that isn't listed with its reason.
- The WebAssembly sample is on the public API alone. `Kerf.Kernel.Bento.Benchmarks` no longer sees the kernel's internals.
- Kerf's unit 10P2: no exception of the engine reaches a public caller. The public values, geometry and shapes refuse
  misuse with `ArgumentException`, `ArgumentOutOfRangeException`, `InvalidOperationException` or `NotSupportedException`,
  with messages free of OCCT's names; the engine still reads each as the failure it was, so results, codes and recordings
  are unchanged. `LockedShapeException` and `FrozenShapeException` went. A trimmed curve or surface given a NaN
  parameter is refused, where it overflowed the stack and killed the process. KERF0003 covers `Kerf.Modeling`.
**State and the coverage floor (unit 10P3).** BlendFunc's scratch is per instance, Contap's and the legacy classifier's per-thread state is gone, the Booleans' vertices lock is per operation: 5 `[ThreadStatic]`s remain, from 19, each justified in `docs/state.md`. `docs/coverage.md` is measured again, with a reason for each of the 81 packages under the floor; `tools/public-members.cs` writes `docs/public-members.md`, and every public member now runs in a test.

**One set of shapes (unit 10Q).** `IShape`, the non-generic base of `IShape<T>`, and the markers `IShape1D`, `IShape2D` and `IShape3D`, for extension members over kinds of shape, as the modelling layer's now are. `ShapeComparer<T>`. A typed shape's `Reversed()` keeps its type. `tools/b3d-differential.ps1` went, with the modelling layer's log it read.

**One set of values (unit 10Q2).** `Direction3D` converts implicitly to `Vector3D` and scales to one; `IGeometry` is new, and `Point3D` implements it. `IsClosed` means closed, on any shape, replacing `CheckClosed()`; OCCT's stored flags are internal (`ClosedFlag`, `InfiniteFlag`, `OrientableFlag`, `ConvexFlag`). The traversal is `AllVertices()` to `AllSolids()`, the measurements `IntegrateVolume()`, `IntegrateArea()` and `IntegrateLength()`, and the analytic surfaces `Cylinder3D`, `Cone3D`, `Sphere3D` and `Torus3D`, so that the modelling layer's plain names mean one thing in a file importing both. Results are unchanged.

## 0.1.0

Phase 0: groundwork, ported from OCCT V8_0_1 (b8f597c6).

- Licensed under LGPL 2.1 with the Open CASCADE exception, as OCCT.
- `OcctNet.Foundation`:
  - Standard: OCCT's exception hierarchy and its real and integer functions; Precision.
  - The gp package: points, vectors, directions, axes, coordinate systems, matrices, transformations,
    quaternions, conics and elementary surfaces, in 3D and 2D. Values are immutable to callers; each OCCT
    `Set` method has a `With` counterpart that returns a copy, and transformations have static factories
    (`gp_Trsf.Rotation(axis, angle)`).
  - `PackedList<T>`: an `IBentoList<T>` over one contiguous array, readable as a span.
- `OcctNet.Analyzers`: OCCTNET0001 reports a mutating call that would change a defensive copy.
- Tests: OCCT's gp GTests ported; oracle tests against native OCCT; Draw-lite, which parses all 17,237 cases
  of OCCT's Draw test corpus and lists the commands they need.
- `tools/port-status.cs` writes `docs/port-status.md`.

Phase 1 (part): bounding boxes and bounding volume hierarchies.

- `OcctNet.Foundation`: NCollection_Vec2/3/4 and NCollection_Mat3/4 (generic structs), NCollection_LinearVector;
  the Bnd package (Bnd_Box, Bnd_Box2d, Bnd_B2d/f, Bnd_B3d/f, Bnd_OBB, Bnd_Range, Bnd_Sphere, Bnd_BoundSortBox,
  Bnd_Tools); the BVH package (boxes, trees, binned/linear/sweep-plane/spatial-median builders, sorters,
  traversals, box sets, triangulations, distance fields), generic over the element and vector type.
- Tests: the Bnd, BVH and NCollection_Vec4 GTests; oracle tests of Bnd_Box and Bnd_OBB against native OCCT.

Phase 1 (part): meshes.

- `OcctNet.Foundation`: the Poly package (Poly_Triangulation with run-time single or double precision nodes and
  span access for bulk reads, Poly_Triangle, polygons in 2D, 3D and on triangulations, Poly_Connect,
  Poly_MergeNodesTool, Poly_CoherentTriangulation, Poly_MakeLoops, Poly's reading, writing and intersection
  tools); NCollection_AliasedArray, NCollection_PackedMapOfInteger, NCollection_Primes.
- Tests: unit tests of the Poly package (OCCT has no Poly GTests); oracle tests of Poly_Triangulation and
  Poly_Triangle against native OCCT.

Phase 1 (part): B-spline surfaces and conversions.

- `OcctNet.Foundation`: the BSplSLib package (B-spline and Bezier surface evaluation, knot insertion and removal,
  degree elevation, interpolation, BSplSLib_Cache); the Convert package (conics and quadrics to B-splines,
  composite Bezier curves and polynomial curves and grids to B-splines). Converters return copies of their results.
- Tests: the BSplSLib and Convert GTests; oracle tests of BSplCLib, BSplSLib, BSplSLib_Cache and Convert against
  native OCCT, all bit-identical.

Phase 2 (part): approximation leaves.

- `OcctNet.ModelingData`: AdvApprox (approximation of a function by B-splines, with cutting strategies); FEmTool
  (finite elements for AppDef's variational approximation); GProp (global properties of points, curves, surfaces
  and solids, principal properties, point-cloud equations); AppParCurves (MultiPoint, MultiCurve, MultiBSpCurve, and
  its least-squares, constraint and gradient algorithms as generic classes over a MultiLine and its tool,
  `IAppParCurves_LineTool<MultiLine>`).
- Tests: the GProp GTests; unit tests of AdvApprox, FEmTool and AppParCurves on known approximations; oracle tests
  of GProp_GProps and GProp_PrincipalProps against native OCCT (through BRepGProp), all bit-identical.

Phase 2 (part): constructions and sampling.

- `OcctNet.ModelingData`: GC (the makers of Geom and Geom2d curves, surfaces and transformations: arcs of conics,
  segments, lines, circles, ellipses, hyperbolas, parabolas, planes, cylinders, cones, trimmed cylinders and cones,
  mirrors, rotations, scales, translations), whose `Value()` returns its result frozen; CPnts and GCPnts (curve
  lengths, points at a curvilinear distance, uniform-abscissa, uniform-deflection, quasi-uniform and tangential
  deflection samplings), for 3D and 2D adaptors. GCE2d's deprecated aliases are not ported: use the GC 2D makers.
- Tests: the GC and GCPnts GTests; oracle tests of the GC arc makers and of GCPnts_AbscissaPoint,
  GCPnts_UniformDeflection and GCPnts_QuasiUniformDeflection against native OCCT, all bit-identical; test stand-ins
  for GeomAdaptor_Curve and Geom2dAdaptor_Curve, bit-identical to the native adaptors.
Phase 2 (part): surface approximation.

- `OcctNet.ModelingData`: AdvApp2Var (approximation of a function F(U, V) by B-spline surfaces,
  `AdvApp2Var_ApproxAFunc2Var`, with its evaluator, criterion and working classes). Results are frozen surfaces and
  copies of the error tables; approximations run in parallel.
- Tests: the AdvApp2Var GTests; unit tests reproducing planes and polynomial surfaces and approximating a sphere and
  sin(u)cos(v) under each continuity and criterion, in parallel too. Checked against native OCCT on 15,100 random
  approximations (not committed): bit-identical.
Phase 2 (part): discrete approximation.

- `OcctNet.ModelingData`: AppCont (least-squares approximation of a continuous function, with its constant tables
  generated by `tools/gen-appcont-matrices.cs`); AppDef (MultiLine and MultiPointConstraint, BSplineCompute and
  Compute, Variational with its smoothing criteria, and OCCT's instantiation classes); Approx_ComputeLine and
  Approx_BSplComputeLine as generic classes over a MultiLine and its tool (`IApprox_LineTool<MultiLine>`),
  Approx_MCurvesToBSpCurve, Approx_ParametrizationType and Approx_Status.
- Tests: the AppCont GTests; unit tests of AppCont, AppDef and Approx on sampled polynomials, circles and sines;
  oracle tests of AppDef_BSplineCompute and AppDef_Variational against native OCCT (through
  GeomAPI_PointsToBSpline), all bit-identical.

Phase 2 (part): curve extrema.

- `OcctNet.ModelingData`: the curve extrema of Extrema: point/curve (`Extrema_ExtPC`, `Extrema_LocateExtPC` and
  their root-search classes) and curve/curve (`Extrema_ExtCC`, `Extrema_ECC`, `Extrema_LocateExtCC`), in 3D and
  2D, with `Extrema_CurveTool`, `Extrema_Curve2dTool` and `Extrema_GlobOptFuncCCC0/C1/C2`.
- Tests: the Extrema_ExtPC GTest; unit tests on known answers and dense sampling, and 2D against 3D; oracle tests of
  Extrema_ExtPC (directly and through GeomAPI_ProjectPointOnCurve), Extrema_ExtPC2d (through
  Geom2dAPI_ProjectPointOnCurve) and Extrema_ExtCC (through BRepExtrema_DistShapeShape) against native OCCT,
  bit-identical but for last-bit differences on offset curves (test adaptor) and one line/circle pair.
Phase 2 (part): grid evaluation.

- `OcctNet.ModelingData`: GeomGridEval and Geom2dGridEval, OCCT 8's batch evaluators of curves and surfaces on
  parameter lists and grids (points and derivatives up to D3 and DN): one evaluator per curve and surface kind
  (conics, Bezier and B-spline on span caches, offsets, revolutions, extrusions, any other through its adaptor),
  and the dispatchers `GeomGridEval_Curve`, `GeomGridEval_Surface` (trimmed surfaces, the GeomAdaptor and
  transformed-surface adaptors) and `Geom2dGridEval_Curve`. Every evaluator implements
  `GeomGridEval.ICurveEvaluator`, `GeomGridEval.ISurfaceEvaluator` or `Geom2dGridEval.ICurveEvaluator`.
- Tests: the GeomGridEval and Geom2dGridEval GTests (and GeomAdaptor_TransformedSurface's grid test); consistency
  tests of every evaluator against point evaluation on random geometry, bit-identical where OCCT's grid uses the
  same algorithm, and OCCT's grid errors pinned.

Phase 2 (part): surface extrema.

- `OcctNet.ModelingData`: the surface extrema of Extrema: point/surface (`Extrema_ExtPS`, with `Extrema_GenExtPS` on
  a grid or a sphere tree, `Extrema_ExtPExtS`, `Extrema_ExtPRevS`, `Extrema_GenLocateExtPS`), curve/surface
  (`Extrema_GenExtCS`, `Extrema_GenLocateExtCS`, the `Extrema_GlobOptFuncCS/ConicS/CQuadric` functions) and
  surface/surface (`Extrema_ExtSS`, `Extrema_GenExtSS`, `Extrema_GenLocateExtSS`), with `Extrema_ExtFlag`,
  `Extrema_ExtAlgo` and `Extrema_POnSurfParams`; OCCT 8's ExtremaPC package (point/curve extrema per curve kind,
  `ExtremaPC_Curve`).
- `OcctNet.Foundation`: `NCollection_UBTree` and `NCollection_UBTreeFiller` (Bnd_Box and Bnd_Sphere implement
  `INCollection_UBTreeBnd<T>`), and `std_mt19937`.
- Tests: the ExtremaPC and NCollection_UBTree GTests; unit tests of the surface extrema; oracle tests of
  Extrema_ExtPS (through GeomAPI_ProjectPointOnSurf and BRepExtrema_DistShapeShape), Extrema_GenExtCS and
  Extrema_ExtSS (through BRepExtrema_DistShapeShape) against native OCCT, all bit-identical.
Phase 2 (part): bounding boxes.

- `OcctNet.ModelingData`: BndLib (boxes of gp lines, conics and elementary surfaces), BndLib_Add3dCurve,
  BndLib_Add2dCurve and BndLib_AddSurface, and OCCT 8's GeomBndLib: one evaluator per curve and surface kind
  (analytic boxes for conics and quadrics, pole hulls with sampled deflection for Bezier and B-spline geometry,
  offsets, revolutions, extrusions, any other through its adaptor) with `Box` and `BoxOptimal` (PSO + Brent/Powell
  refinement), and the dispatchers `GeomBndLib_Curve`, `GeomBndLib_Curve2d` and `GeomBndLib_Surface`.
  Extrema_ExtCS (curve/surface extrema); its generic paths wait for unit 4A's Extrema_ExtPS and Extrema_GenExtCS.
- Tests: the BndLib and GeomBndLib GTests; OCCT's box errors pinned; oracle tests of the boxes through native
  BRepBndLib (Add, AddOptimal, AddOBB on edges and faces) and of Extrema_ExtCS's analytic cases through
  BRepExtrema_DistShapeShape.

Phase 2 (part): GeomLib and Approx.

- `OcctNet.ModelingData`: GeomLib (the statics: 3D curves from 2D curves and from curves on surfaces, range changes,
  curve and surface extensions, inertia axes, closure and normal estimation; `GeomLib_CheckCurveOnSurface`,
  `GeomLib_Tool`, `GeomLib_IsPlanarSurface`, `GeomLib_Interpolate`, the tangent checks and the small classes); the
  rest of Approx (`Approx_SameParameter`, `Approx_CurveOnSurface`, `Approx_Curve2d`, `Approx_Curve3d`,
  `Approx_FitAndDivide` and `Approx_FitAndDivide2d`, `Approx_CurvlinFunc`, `Approx_CurvilinearParameter`,
  `Approx_SweepFunction`, `Approx_SweepApproximation`); `GeomConvert_SurfToAnaSurf`. GeomLib's functions never change
  the caller's geometry: where OCCT changes it in place, the port changes a copy.
- Tests: the GeomLib_CheckCurveOnSurface GTest; unit tests of every class; oracle tests of GeomLib_IsPlanarSurface,
  and, through BRepLib and BRepTools, of Approx_SameParameter, GeomLib::BuildCurve3d, GeomLib::SameRange and
  GeomLib_CheckCurveOnSurface against native OCCT, all bit-identical.

Phase 2 (part): projection.

- `OcctNet.ModelingData`: the rest of ProjLib (`ProjLib_ProjectedCurve`, `ProjLib_CompProjectedCurve`,
  `ProjLib_ComputeApprox`, `ProjLib_ComputeApproxOnPolarSurface`, `ProjLib_ProjectOnPlane`,
  `ProjLib_ProjectOnSurface`, `ProjLib_PrjFunc`, `ProjLib_PrjResolve`, `ProjLib.MakePCurveOfType`) and GeomProjLib:
  the 2D curves of 3D curves on surfaces (pcurves), normal projections on surfaces and projections on planes. The
  curves a projection keeps are frozen when handed out; GeomProjLib returns curves the caller owns.
- Tests: the ProjLib_ComputeApproxOnPolarSurface GTest; unit tests of every class; oracle tests of
  ProjLib_ProjectedCurve, ProjLib_ProjectOnPlane and GeomProjLib::ProjectOnPlane through GeomAPI::To2d and
  BRep_Tool::CurveOnSurface against native OCCT, all bit-identical.
Phase 3 (part): curve-surface intersection.

- `OcctNet.ModelingAlgorithms`: IntCurveSurface_HInter (curve/surface intersection: analytic for conics on
  quadrics, by the quadric's equation for other curves on quadrics, by polygon/polyhedron interference refined by
  Newton otherwise), generic over its curve, surface and tools as OCCT's templates are;
  Intf_InterferencePolygonPolyhedron, IntImp_IntCS, IntImp_ZerCSParFunc, IntImp_ComputeTangence; IntSurf_Quadric and
  IntSurf_QuadricTool; GeomAPI: To3d, ProjectPointOnCurve, ProjectPointOnSurf, ExtremaCurveCurve, ExtremaCurveSurface,
  ExtremaSurfaceSurface, Interpolate, PointsToBSpline and IntCS.
- Tests: the IntCurveSurface, IntSurf_Quadric and GeomAPI GTests; unit tests on known intersections; oracle tests of
  GeomAPI_IntCS on every kind of curve and surface, and of the GeomAPI projections, Interpolate and PointsToBSpline.
Phase 3 (part): global properties.

- `OcctNet.ModelingAlgorithms`: BRepGProp (length, area, volume, centre of mass and inertia of shapes: the exact,
  adaptive, Gauss-Kronrod and mesh-based forms, with functional overloads returning a new `GProp_GProps`, and the
  integration classes); BRepCheck's statics, `BRepCheck_Status`, `BRepCheck_Result` and `BRepCheck_Shell`;
  `BRepLib_ValidateEdge` and `BRepLib_CheckCurveOnSurface`.
- Tests: the BRepGProp GTests (with BRep_Builder shapes until the primitives are ported); known-answer tests; oracle
  tests of every BRepGProp form and of BRepGProp_Face against native OCCT, all bit-identical, and of BRepCheck_Shell
  and BRepLib_ValidateEdge through BRepCheck_Analyzer.
Phase 3 (part): cross-unit integration.

- `OcctNet.ModelingData`: `BRepTools_NurbsConvertModification` projects pcurves again (ProjLib_ComputeApprox on
  planes, ProjLib_ComputeApproxOnPolarSurface elsewhere and on seams), so shapes with faces convert to NURBS.
- `OcctNet.ModelingAlgorithms`: BRepGProp and `BRepLib_CheckCurveOnSurface` use `BRepAdaptor_Curve`;
  `BRepGProp_Cinert` and `BRepGProp_EdgeTool` take a `BRepAdaptor_Curve`, as in OCCT.
- `OcctNet.Foundation`: `NCollection_DataMap.Bound` replaces the value of a bound key, as OCCT's does; `TryBind` and
  `TryBound` keep it.
- Tests: NCollection_DataMap GTests; NURBS conversion unit tests; oracle tests of the NURBS conversion through
  BRepBuilderAPI_GTransform, and of BRepBuilderAPI_Transform now with faces on planes, all bit-identical.
Phase 3 (part): BRep input and output.

- `OcctNet.ModelingData`: OCCT's text format of shapes (`TopTools_ShapeSet`, `TopTools_LocationSet`,
  `BRepTools_ShapeSet`, `BRepTools.Read`, `Write` and `Dump`, `TopTools.Dump`), versions 1 to 3, with or without
  triangulations and normals, and the binary format (`BinTools`: `BinTools.Read`/`Write`, the shape, location,
  curve and surface sets, `BinTools_ShapeReader`/`ShapeWriter`, `BinTools_IStream`/`OStream`). Shapes read are frozen.
  Untrusted input is read safely: counts are checked against the input's length, nesting is capped, and malformed
  input throws `Storage_StreamFormatError` instead of hanging, overflowing the stack or allocating without bound.
- `OcctNet.Foundation`: `Storage_StreamFormatError`; `Standard_Stream`'s C buffers, getline and atoi, and its input
  length (`SetInputLength`, `InputLength`) and count checks.
- Tests: unit and fuzz tests of both formats; oracle tests against native `BRepTools::Write` and `Read`: random
  native shapes, shapes built identically on both sides, the port's files read natively, the 37 `.brep` files of
  OCCT's data and 2,327 files of its test dataset, all byte-identical.
Phase 3 (part): classification and boxes.

- `OcctNet.ModelingAlgorithms`: BRepClass (`BRepClass_FaceClassifier`: points in, out and on faces, in 2D or
  projected from 3D, with its explorer, intersector and edge), BRepTopAdaptor (`BRepTopAdaptor_FClass2d`, the fast
  polygon classifier of a face, and the topological tool), IntCurvesFace (line and curve against a face or a shape),
  BRepClass3d (`BRepClass3d_SolidClassifier`: points in, out and on solids, the infinite point, the outer shell),
  BRepIntCurveSurface (`BRepIntCurveSurface_Inter`: ray/shape intersection) and BRepBndLib (`Add`, `AddClose`,
  `AddOptimal`, `AddOBB`, with functional forms `Box`, `BoxClose`, `BoxOptimal` and `OBB` returning a new box).
  They only read their inputs.
- Tests: the BRepClass3d_SolidClassifier GTests (with BRep_Builder shapes until the primitives are ported);
  known-answer tests of every package; oracle tests of BRepClass3d_SolidClassifier, BRepIntCurveSurface_Inter and
  every BRepBndLib form against native OCCT on random boxes, cylinders (also as surfaces of extrusion and
  revolution), holed faces, natural and B-spline faces, compounds and meshed shapes, all bit-identical.
Phase 3 (part): Draw-lite shape commands.

- Draw-lite (tests, not packaged): Draw variables held by Tcl variables (`DrawInterpreter.SetDrawable`, `GetShape`,
  Draw::Atof), and Draw's shape commands with Draw's output: `brestore`/`restore`, `bsave`, `readbrep`, `writebrep`,
  `binsave`, `binrestore` (shapes, numbers, DrawTrSurf geometry files), `isdraw`, `dtyp`, `dname`, `whatis`, `copy`,
  `renamevar`, `dump`, `dset`, `dval`, `nbshapes`, `numshapes`, `explode`, `nexplode`, `exwire`, `compound`, `add`,
  `emptycopy`, `orientation`, `treverse`, `complement`, `invert`, `tolerance`, `maxtolerance`, `lprops`, `sprops`,
  `vprops`, `vpropsgk`, `purgeloc`, `checkloc`, `setflags`, `ttranslate`, `trotate`, `tmove`, `reset`, `tscale`,
  `tmirror`, `tcopy`, and the display settings without a viewer. OCCT's `checknbshapes`, `checkprops` and
  `checkmaxtol` run on them. `DrawCorpus.RunAndCheck` runs a corpus case and judges its log with OCCT's `_check_log`.
- Tests: every command's text against Draw's source; oracle tests of the commands on OCCT's 42 data/occ files and of
  the transformation and copy commands against BRepBuilderAPI_Transform and BRepBuilderAPI_Copy, all bit-identical.
Phase 3 (part): BRepLib.

- `OcctNet.ModelingAlgorithms`: the BRepLib makers (`BRepLib_MakeVertex`, `MakeEdge`, `MakeEdge2d`, `MakeWire`,
  `MakePolygon`, `MakeFace`, `MakeShell`, `MakeSolid`), whose results are frozen; `BRepLib_FindSurface`;
  `BRepLib_FuseEdges`; `BRepLib_PointCloudShape` and `BRepLib_ToolTriangulatedShape`; BRepLib's queries
  (`CheckSameRange`, `ContinuityOfFaces`, `SortFaces`, `FindValidRange`, `BoundingVertex`, `ExtendFace`, ...), OCCT's
  non-destructive `SameParameter` and `UpdateTolerances` with a `BRepTools_ReShape`, and functional twins of the
  in-place statics (`SameParametered`, `TolerancesUpdated`, `InnerTolerancesUpdated`, `Curves3dBuilt`,
  `RegularityEncoded`, `DeflectionUpdated`, `NormalConsistencyEnsured`, `ClosedSolidOriented`) that return a new frozen
  shape sharing every sub-shape they leave unchanged. A face made from a frozen wire keeps the wire's edges, so faces
  built on shared edges share them.
- `OcctNet.ModelingData`: an exact copy for write and its counterpart that gives back the original's unchanged
  sub-shapes (internal).
- Tests: the BRepLib_MakeWire GTest; known-answer tests of every class; oracle tests of the makers against
  native BRepBuilderAPI makers, of FindSurface, of the statics and their twins against native in-place statics, and
  of regularity, face extension and mesh statics on random native shapes, byte-identical (apart from the Free flag of
  reused frozen inputs).

Phase 3 (part): shape checking.

- `OcctNet.ModelingAlgorithms`: BRepCheck (`BRepCheck_Analyzer`: validity of a shape and each of its sub-shapes, on
  its own and in context, with OCCT's statuses; topology-only, exact and parallel modes; the vertex, edge, wire,
  face and solid checks; `BRepCheck.SelfIntersection`). The parallel mode gives the serial mode's statuses. Checking
  only reads the shape.
- Tests: the BRepCheck_Face GTests (with BRep_Builder shapes until the makers are ported); known-answer tests on
  valid and deliberately broken shapes in both modes; oracle tests of the analyzer's verdict on every sub-shape
  against native OCCT on random native shapes, natively broken edges, vertices, wires, faces, shells and solids, the
  37 `.brep` files of OCCT's data and 2,320 files of its test dataset: all 396,118 verdicts agree.

Phase 3 (part): Draw-lite checking commands.

- Draw-lite (tests, not packaged): `checkshape` (contextual and structural dumps, `-top`, `-short`, `-parallel`,
  `-exact`, the faulty shapes bound as Draw binds them), `checksection`, `computetolerance`, `bounding` (every option
  but `-shape`, which needs the primitives, and `-dumpJson`), `isbbinterf`, `gbounding`, `getcoords`, `bclassify`,
  `b2dclassify`, `point`, `dchrono`/`chrono` and `dlog`. Corpus runs log each command's words and result as DRAWEXE
  does, so OCCT's log rules judge checkshape's verdicts.
- Tests: every command's text against Draw's source; oracle tests of checkshape's verdicts, bounding's boxes
  (bit-identical) and bclassify's states against native OCCT on OCCT's data files and test dataset. The corpus has
  380 runnable cases (23 before), most of them waiting for data files that aren't public.
Phase 3 (part): distances and makers.

- `OcctNet.ModelingAlgorithms`: BRepExtrema (`BRepExtrema_DistShapeShape` with its supports, parameters and inner
  solutions, single- or multi-threaded; `BRepExtrema_DistanceSS`, the Ext tools, `BRepExtrema_Poly`; the mesh tools
  `BRepExtrema_ShapeProximity`, `ProximityValueTool`, `ProximityDistTool`, `OverlapTool`, `SelfIntersection`,
  `TriangleSet`); BRepBuilderAPI's makers (`BRepBuilderAPI_MakeVertex`, `MakeEdge`, `MakeEdge2d`, `MakePolygon`,
  `MakeWire`, `MakeFace`, `MakeShell`, `MakeSolid`), the public way to build shapes, whose results are frozen, with
  `Modified` answering the copies a maker made of frozen inputs; the modifications `BRepBuilderAPI_Transform`,
  `GTransform`, `Copy` and `NurbsConvert`; `BRepBuilderAPI_Collect` and `BRepBuilderAPI_FindPlane`. Every
  `BRepBuilderAPI_MakeShape` is a `BRepTools_History.IAlgorithm`. Inputs are never changed.
- `OcctNet.ModelingData`: `BRepTools_Modifier` reused on a shape it modified before no longer throws on the
  published result's edges.
- Tests: the BRepExtrema_DistShapeShape and BRepBuilderAPI (Copy, MakeEdge, MakeFace, MakeWire, Transform) GTests, and
  the TopoDS, BRep_Tool, BRepTools_ReShape, BRepAdaptor_CompCurve and BRepGProp GTests on the real makers; Draw-lite's
  t-commands and `tcopy` run the real makers; known-answer tests; oracle tests of BRepExtrema_DistShapeShape on twin
  scenes and native shapes (bit-identical), of the makers through BRep text (byte-identical apart from the Free flag of
  reused frozen inputs) and of Transform, Copy and GTransform on twin scenes and native shapes (bit-identical).

Phase 3 (part): primitives and sweeps.

- `OcctNet.ModelingAlgorithms`: TKPrim. The makers `BRepPrimAPI_MakeBox`, `MakeWedge`, `MakeCylinder`, `MakeCone`,
  `MakeSphere`, `MakeTorus`, `MakeRevolution` (whole and partial, with their faces, shells and solids),
  `MakeHalfSpace`, `MakePrism` (finite, semi-infinite and infinite) and `MakeRevol`, with `Generated`, `IsDeleted`,
  `FirstShape` and `LastShape`; `BRepPreviewAPI_MakeBox`. Results are frozen; BRepPrim, BRepSweep and Sweep are
  internal. Sweeping a frozen profile works on a copy and shares what the sweep didn't change with the profile, which
  is never changed; histories answer for the caller's sub-shapes.
- `OcctNet.ModelingData`: `BRepTools.KeepUnchangedIn` (internal), for operations that build on a copy for write.
- Draw-lite (tests, not packaged): `box` (every form, `-preview`), `wedge`, `pcylinder`, `pcone`, `psphere`, `ptorus`,
  `halfspace`, `prism`, `revol`, and `bounding -shape`.
- Tests: TKPrim's GTests; the phase 3 GTests that used stand-ins now use the real makers, and BRepTools_Test and the
  shape cases of the Bnd_BoundSortBox and Bnd_OBB GTests are ported; known-answer tests; oracle tests of every maker,
  their histories and the Draw commands against native OCCT through BRep text (byte-identical apart from the Free flag
  of frozen inputs). The corpus has 395 runnable cases (28 OK).
Phase 3 (part): Draw-lite construction, distance and modification commands.

- Draw-lite (tests, not packaged): GeomliteTest's curves and surfaces (line, circle, ellipse, parabola, hyperbola,
  Bezier and B-spline curves and surfaces in 3D and 2D, extsurf, revsurf, offset, trim, isos, reverse, segment,
  setorigin, cvalue, svalue, bounds, parameters, length), GeometryTest's `gcarc` and `extrema`, DrawTrSurf's
  transformations, `distmini`, `dist`, `proximity`, `selfintersect`, the topology constructions (`vertex`, `edge`,
  `mkedge`, `wire`, `polyline`, `polyvertex`, `mkcurve`, `mkpoint`, `mk2dcurve`, `uisoedge`, `visoedge`, `profile`,
  `mkface`, `mkshell`, `mksurface`, `mkplane`, `pcurve`) and modifications (`nurbsconvert`, `deform`, `scalexyz`,
  `sameparameter`, `updatetolerance`, `encoderegularity`, `solidorientation`, `mkedgecurve`, `findplane`, `compare`,
  `issubshape`, `wexplo`, `getedgeregularity`, `projponf`), and `getsourcefile`'s `Draw_Files`. Geometry is frozen when
  bound; in-place commands work on a copy of the shape's graph and bind it.
- Tests: unit tests of every command; oracle tests against native OCCT of the geometry (131,947 values), distmini
  (values and solution shapes), the constructions and `profile` (BRep text) and the modifications, all identical but
  for vertex tolerances OCCT's in-place UpdateTolerances writes in address order. The corpus has 714 runnable cases
  (380 before) and 327 OK (13 before); `lappend` no longer formats a whole list again on each call.

Phase 4 (part): Draw-lite mesh readers.

- Draw-lite (tests, not packaged): `tclean`, `trinfo` (with `-lods`), `triepoints`, `trmergenodes`, `correctnormals`,
  `triarea`, `tricheck` (MeshTest_CheckTopology) and `mpparallel`; DrawResources' `checktrinfo` runs. In-place commands
  work on a copy of the shape's graph and bind it. DrawCorpus reads the grids that list their cases' directory in a
  `cases.list` (mesh, heal, chamfer, opengl, xml): 21,068 cases where it saw 17,237. `dgetenv` of an unset variable
  returns an empty result, as Draw's.
- Tests: unit tests of every command; oracle tests against native OCCT on 525 meshed shapes (5,769 values of trinfo,
  triarea and tricheck bit-identical, 974 BRep texts after correctnormals and tclean byte-identical). The corpus has
  961 runnable cases (734 before) and 452 OK (347 before).
Phase 4 (part): ShapeAnalysis's wire analysis.

- `OcctNet.ModelingAlgorithms`: from TKShHealing, ShapeExtend (`ShapeExtend`, `ShapeExtend_Status`,
  `ShapeExtend_WireData`, `ShapeExtend_ComplexCurve`), ShapeAnalysis (`ShapeAnalysis`'s statics including `OuterWire`,
  `IsOuterBound`, `TotCross2D` and `GetFaceUVBounds`; `ShapeAnalysis_Wire`, `WireOrder`, `Edge`, `Curve`, `Surface`,
  `TransferParameters`, `TransferParametersProj`) and ShapeBuild (`ShapeBuild`, `ShapeBuild_Edge`,
  `ShapeBuild_Vertex`). The analyses only read their shapes and work on frozen ones; the shapes and curves they hand
  out are frozen. ShapeBuild_Edge's writers are internal, with functional twins (`RangesCopied`, `PCurveReplaced`,
  `Curve3dBuilt`, ...) that return a new edge sharing what didn't change.
- Tests: OCCT's ShapeAnalysis_Edge GTest; known-answer tests (wire order of shuffled and reversed edges, outer wires of
  faces with holes, every wire check, projections, UV on every surface kind including singular ones); oracle tests of
  ShapeAnalysis_Curve, Surface and Edge against native OCCT, 907,014 values, all bit-identical.
Phase 4 (part): mesh foundations and data model (unit 4A).

- `OcctNet.Foundation`: Message_Algorithm with its statuses (Message_ExecStatus, Message_Status), Message_Msg,
  Message_Messenger and printers, and the `Message` statics, whose default messenger sends nothing;
  NCollection_EBTree and NCollection_MapAlgo; an internal `OSD_Parallel` that every parallel loop of the port now uses,
  with a sequential fallback where there are no threads (WebAssembly).
- `OcctNet.ModelingAlgorithms`: IMeshData, IMeshTools (with `IMeshTools_Parameters`, an equatable value) and
  BRepMeshData; BRepMesh_GeomTool, DefaultRangeSplitter, ShapeTool, Deflection, EdgeParameterProvider, DiscretRoot;
  `BRepMesh_IncrementalMesh`'s copy-for-write shell: a frozen shape is meshed on a copy, `Shape()` returns the frozen
  result with a `History()`, and `Meshed` is the functional form (the meshing algorithms themselves come in later
  units).
- `OcctNet.ModelingData`: the mesher's non-freezing attach of triangulations and polygons, frozen with the shape when
  it is published.
- Tests: the GTests of BRepMesh_GeomTool, Message_Messenger, OSD_Parallel and NCollection_UBTree's EBTree cases; unit
  tests of the data model, the parameters, the shape tools and the copy for write; an oracle of GeomTool and Deflection
  against native OCCT's free-edge polygons (300 edges, 6,126 points, every count equal, values within 5e-15 through
  BRep text).

Phase 4 (part): the discrete model and edge discretisation (unit 4C).

- `OcctNet.ModelingAlgorithms`: BRepMesh_ShapeVisitor and BRepMesh_ModelBuilder (the discrete model of a shape, each
  face's wires ordered by ShapeAnalysis_Wire, the outer one first), BRepMesh_CurveTessellator and
  BRepMesh_EdgeTessellationExtractor, BRepMesh_EdgeDiscret (edges tessellated, or read back from polygons that fit),
  BRepMesh_FaceChecker and BRepMesh_ModelHealer (gaps closed, self-intersecting edges refined), BRepMesh_ModelPreProcessor
  (meshes reused or outdated, cone seams split) and BRepMesh_ModelPostProcessor (polygons, deflections and parameters
  stored); BRepMesh_ConeRangeSplitter, which the pre-processor uses. Their parallel loops give the serial result bit for
  bit; they write into a shape only through BRepMesh_ShapeTool, and never into a frozen one (the mesher copies first).
- Tests: unit tests of the model (faces, wires, edges, pcurves and orientations on primitives and data/occ shapes), the
  edges' polygons (reused from meshes the shapes carry, outdated ones removed from a copy), the healer, the cone seams,
  the post-processor through BRepMesh_IncrementalMesh with a stub face mesher, and parallel against serial; an oracle
  against native BRepMesh_IncrementalMesh's edge polygons on data/occ, random primitives and re-meshed shapes: every
  polygon has the port's points, 47,851 inner nodes bit for bit, parameters within the 15 digits of BRep text.
Phase 4 (part): the Delaunay core (unit 4B).

- `OcctNet.ModelingAlgorithms`: BRepMesh's plain types (`BRepMesh_Vertex`, `Edge`, `OrientedEdge`, `Triangle`,
  `PairOfIndex`, `Circle`, `DegreeOfFreedom`), the cell-filter inspectors and the circle and vertex tools,
  `BRepMesh_DataStructureOfDelaun` and its selector, `BRepMesh_Delaun` (Watson's algorithm with constraint insertion and
  frontier adjustment), `BRepMesh_MeshTool`, `BRepMesh_Classifier` and `BRepMesh_Triangulator`; Delabella, the MIT
  Delaunay library inside OCCT (`IDelaBella`), with its notice kept and listed in THIRD-PARTY-NOTICES.md.
- `OcctNet.Foundation`: `std_heap`, C++'s heap algorithms as MSVC implements them, so that ties sort in native OCCT's
  order; `NCollection_IntDataMap`, OCCT's data map of integer keys iterating in OCCT's order.
- Tests: OCCT's BRepMesh_CircleTool GTest and BRepMesh_Delaun GTests (three of the six wait for unit 4D's face
  meshing); property tests of Watson's triangulation on random points, grids, collinear runs, duplicates and
  near-cocircular points (empty circumcircles, Euler's formula, orientation, frontier and internal links kept, the same
  result on every run and in parallel); Watson against Delabella on the same constrained point sets; the heap order
  against orders recorded from an MSVC-built program; Delabella against output recorded from OCCT's own delabella.cpp
  built with MSVC.

Phase 4 (part): face meshing and the incremental mesh (unit 4D). Shapes now mesh as native OCCT meshes them.

- `OcctNet.ModelingAlgorithms`: the face algorithms (`BRepMesh_BaseMeshAlgo`, `ConstrainedBaseMeshAlgo`,
  `DelaunayBaseMeshAlgo`, `CustomBaseMeshAlgo`, `DelabellaBaseMeshAlgo`; the node-insertion, Delaunay node-insertion and
  deflection-control algorithms as generics over the range splitter, for Watson and, as `...OfDelabella`, for
  Delabella); the range splitters of every surface type (UVParam, NURBS, Cylinder, Sphere, Torus, Extrusion, Undefined,
  BoundaryParams); `BRepMesh_MeshAlgoFactory` and `BRepMesh_DelabellaMeshAlgoFactory`; `BRepMesh_FaceDiscret`;
  `BRepMesh_Context`; the plugin registry (`BRepMesh_DiscretAlgoFactory` with "FastDiscret" and `XBRepMesh_Factory`'s
  "XBRepMesh", `BRepMesh_DiscretFactory`). `BRepMesh_IncrementalMesh` now meshes: a frozen shape on a copy, whose
  frozen result is `Shape()` with a `History()`, or functionally with `BRepMesh_IncrementalMesh.Meshed(shape,
  parameters)`. Parallel meshing gives the serial result bit for bit.
- Tests: OCCT's BRepMesh_BaseMeshAlgo, BRepMesh_DiscretAlgoFactory and BRepMesh_IncrementalMesh GTests (the Fuse case
  waits for phase 6) and the three BRepMesh_Delaun GTests that waited for face meshing; unit tests of the range
  splitters, of Watson and Delabella on every surface type, of the parameters native OCCT's binding can't set, and of
  Delabella in parallel. Oracle milestone 1 against native BRepMesh_IncrementalMesh on the same input, with several
  deflections and angles, relative and absolute, serial and parallel: data/occ, the mesh group's 82 public data
  files, the public dataset's .brep files, random native shapes (primitives, fillets, Booleans, sweeps) and
  re-meshed shapes. Every compared face is bit-identical to native (nodes, UV nodes, triangles, deflection), every
  BRep text is byte-identical but for the Checked flag of faces the mesher keeps (decision 551), the status flags
  agree, and BRepGProp and BRepBndLib on the meshes are bit-identical; the port's parallel runs equal its serial run.

Phase 4 (part): Draw-lite incmesh and the corpus milestone (unit 4L2).

- `OcctNet.ModelingAlgorithms`: meshing for display as OCCT's presentations do it: `Prs3d_Drawer` (its deflection
  settings: type of deflection, deviation coefficient and angle, maximal chordial deviation, automatic
  triangulation, links), `Prs3d.GetDeflection`, `StdPrs_ToolTriangulatedShape` (`GetDeflection`, `IsTessellated`,
  `Tessellate`, with a twin returning the meshed copy and its history), `Aspect_TypeOfDeflection`.
- Draw-lite (tests, not packaged): `incmesh` with all its options (`-a`, `-min`, `-relative`, `-parallel`, `-algo`,
  `-di`, `-ai`, `-prs`, `-surf_def_all`, `-surf_def_off`, `-int_vert_off`, `-force_face_def`, `-decrease`,
  `-adjust_min`), `tessellate`, `mpnames`, `mpsetdefaultname`, `mpgetdefaultname`, `mpincmesh`; `mpparallel` sets the
  mesher's process-wide default. Commands that change a shape in place in OCCT (incmesh, mpincmesh, tclean,
  trmergenodes, correctnormals, and the viewer's meshing) now rebind every variable that shares the changed
  sub-shapes, as in DRAWEXE. `vdisplay`, `vsetdispmode`, `vdefaults`, `vinit`, `vclose`, `verase`, `vremove`, `vclear`
  and `vdisplayall` mesh what they display as AIS does (selection and shaded presentation); `vglinfo` is ignored.
  The corpus scan knows the mesh group's STEP-only branch. Tcl's `time` returns an integer for one iteration.
- Tests: unit tests of every command and of the StdPrs port; oracle tests of incmesh (deflection, `-relative`, `-a`,
  `-parallel`) and of vdisplay's meshing against native OCCT on 72 shapes: 288 runs, every BRep text byte-identical
  (4 but for the Checked flag of decision 551), every exploded face rebound to native's mesh, 1,656 values equal.
  **The corpus milestone**: 21,068 cases, 1,834 runnable (961 before), 841 OK, 28 BAD (OCCT's own TODOs),
  1 IMPROVEMENT, 947 SKIPPED (data files the public dataset lacks), 17 FAILED (later commands, viewer queries,
  plugin loading, an OCCT test bug; none on a port bug). The mesh group: 684 of its 699 cases runnable, 233 OK,
  16 BAD (OCCT's TODOs), 435 SKIPPED, none FAILED.
Phase 4 (part): the viewer's mesh extraction, benchmarks and the WebAssembly spike (unit 4W).

- `OcctNet.ModelingAlgorithms`: `OcctNet.MeshExtraction` (an OCCT.NET addition, namespace `OcctNet`): a meshed
  shape's faces as located nodes, outward normals and outward-wound triangles, and its edges as polylines, in flat
  `MeshBuffers` laid out as build123d.NET's native `Extras.ExtractMesh`, in the order of build123d.NET's
  `Shape.Faces()` and `Edges()` (`MeshExtraction.Faces`, `Edges`) or of given sub-shapes. It only reads the shape
  (normals are computed on a copy), so it is safe from any thread on a shared shape.
- `benchmarks/OcctNet.Benchmarks`: mesh-and-extract against native OCCT through build123d.NET (BenchmarkDotNet in
  process, a Stopwatch table, allocation sampling). Serially the port is 0.9–1.5× native; in parallel it is
  allocation-bound (1.4–4.5× native under workstation GC). Typical models mesh and extract in 7–65 ms.
- `samples/OcctNet.WasmDemo`: reads a .brep, meshes it, extracts the buffers and draws them with WebGL 2 in the
  browser, built as Bento.Web is (plain WebAssembly, interpreter, single-threaded, trimmed, no workload);
  `run-headless.ps1` runs it over a folder in headless Chrome and compares with win-x64. OcctNet's trimmed
  assemblies are 2.39 MB (1.08 MB Brotli); typical models take 0.24–0.7 s in the browser; 92.5% of faces and every
  edge are bit-identical to win-x64 (the rest come from the browser's sin and cos).
- Tests: unit tests of the extraction (counts, order, normals on planar and curved faces, located, mirrored and
  reversed shapes, edges from polygons on triangulation, 3D polygons and GCPnts, thread safety); the extraction
  oracle against native `Extras.ExtractMesh`: every face and edge float-identical, on native's own meshes read back
  (1,738 faces, 9,724 edges), end to end on data/occ, the mesh group's 82 public files and native shapes (1,448 faces,
  6,509 edges), and on unmeshed shapes (4,786 edges by GCPnts_TangentialDeflection).
Phase 5 (part): intersection of triangulated surfaces (unit 5E).

- `OcctNet.ModelingAlgorithms`: the IntPolyh package, all of it. `IntPolyh_Intersection` intersects two surfaces
  through their triangulations (a 10 x 10 or given sampling, refinement by deflection, the interfering triangles by a
  BVH of their boxes, the four shifted intersections when the standard one finds too few) and gives section lines
  and tangent zones, the start points of IntPatch's parametric intersections. `IntPolyh_MaillageAffinage` (the
  algorithm), `IntPolyh_Triangle`, `Point`, `Edge`, `Couple`, `StartPoint`, `SectionLine`, `Tools` and
  `IntPolyh_Array`, whose items never move as it grows. Serial, and the same every run.
- Tests: OCCT's IntPolyh_Point and IntPolyh_Intersection GTests; unit tests on B-spline pairs (couples are real
  contacts of refined triangles in BVH order, start points lie on both surfaces, every bit the same over repeated,
  fresh and serial runs; the advanced intersection on tangent surfaces; the enlarged-zone retry and the other OCCT
  bugs reproduced); the array, section line, couple hasher and dumps.
Phase 6 (part): sewing (unit 6S).

- `OcctNet.ModelingAlgorithms`: BRepBuilderAPI_Sewing (free, contiguous, multiple and degenerated edges, cutting of
  bounds, non-manifold mode, `Modified`/`ModifiedSubShape`, the context), BRepBuilderAPI_FastSewing,
  BRepBuilderAPI_VertexInspector and BRepBuilderAPI_BndBoxTreeSelector. What sewing hands out is frozen; given frozen
  shapes it sews an exact copy and gives back the caller's own sub-shapes wherever it changed nothing, so the inputs
  are never written.
- Tests: OCCT's BRepBuilderAPI_Sewing GTests; unit tests of sewing and fast sewing; oracle tests against native
  sewing, as Draw's `sewing` sets it up, on the exploded faces of 35 data/occ shapes at 1e-6, 1e-2, 1 and 100 (140
  sewings) and on the sewing group's 501 public cases at their grids' tolerances and their 499 inputs at 1e-6:
  every sewn shape, edge list, `Modified` and `ModifiedSubShape` equal through BRep text (5,261 of 5,807 texts
  byte-identical, the rest but for the Free flag), every count equal; where native OCCT varies from run to run (2
  sewings) the port gives one of its results.
Phase 5 (part): intersection foundations (unit 5A).

- `OcctNet.ModelingAlgorithms`: the rest of IntSurf (IntSurf_PntOn2S, IntSurf_LineOn2S, path and interior points
  and their tools, transitions, the package's MakeTransition and SetPeriod); IntImp's surface/surface generics
  (`IntImp_Int2S`, `IntImp_ZerParFunc`, `IntImp_ZerImpFunc`) and IntStart's (`IntStart_SearchOnBoundaries`,
  `IntStart_SearchInside`), each one generic class over struct tools with static abstract members, which sets the
  pattern for IntPatch, IntWalk, GeomInt and BRepApprox; IntPatch's data model and tools: IntPatch_Point, the lines
  (Line, PointLine, GLine, ALine, WLine, RLine), HInterTool, HCurve2dTool, ArcFunction, CSFunction, CurvIntSurf,
  TheSOnBounds with its path point and segment, TheSearchInside, TheSurfFunction, the polygons (Polygo, PolyArc,
  PolyLine) and RstInt. Lines are working objects with OCCT's mutators; points are values.
- Tests: OCCT's IntSurf_LineOn2S GTest; unit tests of the walking-line containers (insertion, splitting, the lazy
  boxes, WLine's and RLine's vertex parameters), of the boundary search on cylinders and spheres cut by planes
  (points, segments, transitions), the interior search, Int2S and CurvIntSurf, GLine and ALine, the polygons and
  RstInt; the oracle's comparison of intersection lines with native OCCT (decision 578), checked on native
  GeomAPI_IntSS results.
Phase 6 (part): BOP data and reports, the phase 6 pilot (unit 6A).

- `OcctNet.Foundation`:
  - Message's reports and alerts: Message_Report, Alert, AlertExtended, CompositeAlerts, Attribute,
    AttributeMeter, AttributeObject, AttributeStream, Level, PrinterToReport and MetricType.
  - `std_sort`, which gives MSVC's `std::sort` order on ties.
  - `OSD_Parallel.MaxDegreeOfParallelismScope`, a test hook.
- `OcctNet.ModelingData`: TopoDS_AlertWithShape and TopoDS_AlertAttribute. An alert's `GetShape()` publishes the
  shape (frozen).
- `OcctNet.ModelingAlgorithms`:
  - BOPDS, the Boolean data structure, all of it.
  - IntTools' data classes: Range, Root, CommonPrt, Curve, PntOnFace, PntOn2Faces, MarkedRangeSet, ShrunkRange,
    the range samples and localize data, and the package statics.
  - BOPAlgo_Options, Algo, the alerts (41 classes, checked by type), GlueEnum, Operation, CheckStatus,
    SectionAttribute, BuilderShape and ToolsProvider.
  - From BOPTools: Parallel (each thread gets its own IntTools_Context), the box trees and selectors, and three
    AlgoTools statics. The IntTools_Context shell.
  - **The public Boolean API**: BRepAlgoAPI_Cut, Fuse, Common, Section and Splitter, with BuilderAlgo,
    BooleanOperation and Algo.
    - They keep OCCT's classes and calls, and publish frozen results, histories and section edges.
    - The functional twins `BRepAlgoAPI.Fuse/Common/Cut/Section/Split(args, tools, in BRepAlgoAPI_Options, out
      history)` take an equatable options struct with OCCT's defaults.
    - Until units 6E and 6F port the pave filler and the builders, a stub builder gives OCCT's result for
      arguments that don't interfere, and reports `BOPAlgo_AlertIntersectionFailed` for arguments that do.
- Tests:
  - reports and alerts (gravities, type checks, merging, levels, printers, DumpErrors and DumpWarnings);
  - BOPDS built by hand (paves, pave blocks, common blocks, interference tables, face infos, the iterators'
    sorted pairs, serial against parallel);
  - IntTools' data classes;
  - the API shell (frozen inputs never written, frozen `Shape()`, histories, errors, the options struct, the
    twins);
  - the per-thread context;
  - the harnesses later units compare Booleans with:
    - BRep bytes with the Free flag masked;
    - a canonical match of sub-shapes by geometry, tested on shapes renumbered at random;
    - serial against parallel at several degrees of parallelism;
    - histories through the canonical match.
- OCCT bugs found:
  - Message_Report deletes alerts that merge;
  - Message_CompositeAlerts::Clear(type) never ends (fixed);
  - IntTools_Curve::D0 accepts any parameter;
  - IntTools_CommonPrt's copy loses its flag, and its assignment accumulates ranges;
  - IntTools::RemoveIdenticalRoots skips roots;
  - BOPDS_FaceInfo::Clear and BOPDS_DS::Paves;
  - BOPAlgo_Builder::SetArguments.

Phase 6 (part): healing foundations (unit 6H1).

- `OcctNet.ModelingAlgorithms`:
  - ShapeExtend's rest: `ShapeExtend_CompositeSurface` (a geometry with `With*` twins), `Explorer`,
    `MsgRegistrator`, `BasicMsgRegistrator`, `Parametrisation`.
  - `ShapeBuild_ReShape`, Shape Healing's context.
  - ShapeConstruct: the package statics, `Curve`, `ProjectCurveOnSurface` and `MakeTriangulation`, each with twins of
    its in-place methods.
  - ShapeAnalysis's rest: `FreeBounds`, `FreeBoundData`, `FreeBoundsProperties`, `Shell`, `ShapeContents`,
    `ShapeTolerance`, `CheckSmallFace`, `WireVertex`, `Geom`, `BoxBndTree`, `CanonicalRecognition`.
  - `Geom2dAPI_Interpolate` and `Geom2dAPI_PointsToBSpline`.
  - What these classes hand out is frozen; they only read the shapes they are given, or copy before writing.
- `OcctNet.ModelingData`: the copy at the entry of in-place healing, sewing and clean-up (internal; decision 583).
  - It works on an exact copy of a frozen input and gives back the caller's sub-shapes wherever nothing changed.
  - It re-keys the algorithm's reshaping context and histories onto the caller's shapes.
- Draw-lite's `tolerance` command runs the ported ShapeAnalysis_ShapeTolerance.
- Tests:
  - OCCT's GTests: ShapeBuild_ReShape, ShapeConstruct_ProjectCurveOnSurface, ShapeAnalysis_FreeBounds,
    ShapeAnalysis_CanonicalRecognition, Geom2dAPI_Interpolate and Geom2dAPI_PointsToBSpline. One (ShapeFix_Shape's stability)
    waits for unit 6H3.
  - Unit tests of every class, most on frozen inputs checked unchanged; the copy-at-entry pattern on a toy healing
    algorithm.
  - Oracle tests of ShapeAnalysis_Shell and ShapeAnalysis_FreeBounds against native OCCT on the corpus's shells.
    On 1,570 shapes, 89,646 values and shapes are all identical.
Phase 5 (part): hatching and the API remainder (unit 5H).

- `OcctNet.ModelingAlgorithms`: the Hatch package (Hatch_Hatcher: lines trimmed by oriented 2D segments and lines,
  read back as parameter intervals); HatchGen (points on hatchings and elements, domains, statuses); Geom2dHatch
  (Geom2dHatch_Hatcher, which trims 2D curves by a boundary of 2D curves and computes their domains inside it, with
  its intersector, elements, hatchings and classifier), the hatcher that IntTools_Context and BOPTools use;
  GeomAPI_PointsToBSplineSurface (least squares with each parametrisation, interpolation, periodic forms, the
  variational method, Z grids), whose surface is handed out frozen. GCE2d's deprecated aliases are listed in the GC
  makers they name.
- Tests: OCCT's Geom2dHatch_Elements, Geom2dHatch_Intersector and GeomAPI_PointsToBSplineSurface GTests; unit tests of
  both hatchers on squares, holes, vertices and circles, of the classifier, of HatchGen's points and domains and of
  the surface approximation's forms; oracle tests of GeomAPI_PointsToBSplineSurface against native OCCT on 700
  random grids, every method and continuity: 653 surfaces, all 378,088 values bit-identical.
Phase 5 (part): analytic intersections (unit 5B).

- `OcctNet.ModelingAlgorithms`: IntPatch_ImpImpIntersection, the intersection of two bounded planes, cylinders, cones,
  spheres or tori: conics (IntPatch_GLine), analytic curves (IntPatch_ALine), restrictions lying on the other surface
  (IntPatch_RLine), isolated points and tangent faces, with the coaxial, parallel, tangent and through-the-apex cases
  and OCCT 7.x's cylinder/cylinder walking lines; the points of the domains' boundaries are put on the lines with
  their transitions. `GetStatus` tells a failure from an intersection curve too long to compute
  (`IntStatus_InfiniteSectionCurve`).
- Tests: unit tests of every quadric pair it treats apart and of OCCT's lowalgos/intss bug cases (buc60815, bug20766,
  bug21750, bug23163, bug23177, bug23178, bug24648, bug25782, bug26894, bug28222, bug29807), each line checked to lie
  on both surfaces; an oracle against native GeomAPI_IntSS on 504 random analytic pairs: all 375 conic lines are
  bit-identical to the port's.
Phase 5 (part): approximating intersection lines (unit 5F).

- `OcctNet.ModelingAlgorithms`: ApproxInt, the approximation of a walking line by a B-spline curve in 3D and on the
  surfaces' parameter spaces (`ApproxInt_Approx`, the SvSurfaces that add points on quadric/parametric and
  parametric/parametric pairs, the MultiLine and its tool, `ApproxInt_KnotTools`), as generic classes over the
  surface, its tool and the line; `GeomInt_WLApprox`, its instantiation over surface adaptors and `IntPatch_WLine`,
  used by GeomInt_IntSS and IntTools_FaceFace; BRepApprox (`BRepApprox_Approx` over faces, `BRepApprox_ApproxLine`,
  `BRepApprox_SurfaceTool`); and both packages' instantiations of AppParCurves', Approx's, ApproxInt's and IntImp's
  generics under OCCT's names.
- Tests: GeomInt_WLApprox, BRepApprox_Approx and ApproxInt_KnotTools on walking lines recorded from native
  IntPatch_Intersection on nine surface pairs, against native OCCT's approximations of the same lines: all 128 (degree,
  knots, multiplicities, poles, tolerances reached) bit-identical; the MultiLine, ApproxLine and the OCCT issues
  reproduced natively.
Phase 5 (part): walking (unit 5C).

- `OcctNet.ModelingAlgorithms`: IntWalk, all of it: `IntWalk_IWalking` (the implicit/parametric walking, one generic
  class over the function and the line it builds), `IntWalk_PWalking` (the parametric/parametric walking),
  `IntWalk_TheInt2S`, the walking data and the deflection status; IntPatch's instantiations `IntPatch_TheIWalking`
  and `IntPatch_TheIWLineOfTheIWalking`; `IntPatch_ImpPrmIntersection`, the intersection of a quadric (plane,
  cylinder, sphere, cone) with any parametric surface, and `IntPatch_SpecialPoints`, which it uses at seams and poles.
  Serial, and the same line every run.
- Tests: the walking step by step against native OCCT: every step's status and point and the resulting lines, bit for
  bit, recorded by `tools/walkrec` (OCCT's own walking sources built with MSVC against build123d.NET's native OCCT) for
  nine cases: a cylinder, a sphere, a cone and planes against B-spline patches and a plane against a torus through
  IntPatch_ImpPrmIntersection, and a cylinder, a torus and a patch against a patch through IntWalk_PWalking; the same
  lines serially and in parallel on every run. Unit tests of PWalking (planes, plane and cylinder, boundaries),
  ImpPrmIntersection (every quadric against patches and an extrusion: points on both surfaces, vertices) and
  SpecialPoints (poles, apexes, isolines, periods).

Phase 6 (part): ShapeFix, edges and wires (unit 6H2).

- `OcctNet.ModelingAlgorithms`:
  - `ShapeFix_Root`; `ShapeFix_Wire` (every fix: reorder, small edges, connection, edge curves, degenerated edges,
    self-intersection, lacking edges, closure, gaps in 3D and 2D, seams, shifted pcurves, notches, tails), with
    `ShapeFix_IntersectionTool` and `ShapeFix_SplitTool`; `ShapeFix_Edge`, `ShapeFix_EdgeProjAux`;
    `ShapeFix_ShapeTolerance`; ShapeFix's package statics (`SameParameter`, `EncodeRegularity`, `FixVertexPosition`,
    `LeastEdgeSize`); `ShapeFix_WireVertex`, `ShapeFix_WireSegment`, `ShapeFix_SplitCommonVertex`,
    `ShapeFix_EdgeConnect`.
  - ShapeFix_Wire and ShapeFix_WireVertex given a frozen wire fix a copy of it: their public results give back the
    caller's own edges and vertices wherever nothing changed, and the context answers for the caller's shapes.
  - The in-place tools have public functional twins: `ShapeFix_Edge.AddPCurveFixed` and the other `...Fixed`,
    `ShapeFix_ShapeTolerance.ToleranceLimited`/`WithTolerance`, `ShapeFix.SameParametered`/`RegularityEncoded`/
    `VertexPositionFixed`, `ShapeFix_EdgeConnect.Built`.
- Tests:
  - Unit tests of every class, ShapeFix_Wire's fixes one by one on frozen wires, and ShapeFix_Wire on the wires of the
    heal group's inputs with their faces.
  - Oracle tests of native `ShapeFix_Shape` on wires and edges (the way build123d.NET's `MakeFace` fixes its wires):
    random sketch wires with gaps, tiny, shuffled and reversed edges, and the wires and edges of the heal group's and
    data/occ's shapes. All 14,346 results are byte-identical to native OCCT's.
Phase 5 (part): parametric intersections (unit 5D).

- `OcctNet.ModelingAlgorithms`: `IntPatch_PrmPrmIntersection`, the intersection of two parametric surfaces (B-spline,
  Bézier, offset, swept and the rest): start points from the interference of the surfaces' polyhedra, from
  IntPolyh's triangulations, from a voxel search on dense surfaces, from given points or a start point, then walking
  lines (IntWalk_PWalking) with their vertices on the restrictions; also the self-intersection of a surface. With
  `IntPatch_Polyhedron`, `IntPatch_PolyhedronTool`, `IntPatch_PolyhedronBVH`, `IntPatch_BVHTraversal`,
  `IntPatch_InterferencePolyhedron` and `IntPatch_PrmPrmIntersection_T3Bits`. Serial, and the same lines every run.
- Tests: OCCT's GTests IntPatch_Polyhedron and IntPatch_PolyhedronBVH; seven intersections step by step against
  native OCCT, recorded by `tools/walkrec` with OCCT's own IntPatch_PrmPrmIntersection.cxx (B-spline pairs through
  IntPolyh, polyhedra and the voxel search, an offset surface, a start point, a list of points on a closed surface,
  a self-intersection): every walking step, interference point and line bit-identical; lines on both surfaces, the
  same serially and in parallel.

Phase 6 (part): context and BOP tools (unit 6B).

- `OcctNet.ModelingAlgorithms`:
  - `IntTools_Context` complete: the per-face and per-edge caches of point classifiers, projectors, solid
    classifiers, hatchers, surface adaptors and localization data, and the computations on them (`ComputePE`,
    `ComputeVE`, `ComputeVF`, `IsPointInFace`, `IsValidPointForFace`, `IsValidBlockForFace(s)`, `IsVertexOnLine`,
    ...). Its cached tools were audited for state carried between calls.
  - `IntTools_FClass2d` (the 2D point classifier of a face), `IntTools_TopolTool`, the rest of `IntTools_Tools`;
    `GeomInt.AdjustPeriodic`.
  - BOPTools: `BOPTools_AlgoTools` (states, orientation of splits, faces off an edge, connexity blocks, pcurves,
    edges and vertices, tolerance corrections, dimensions), `AlgoTools2D` (pcurves on faces and their periodic
    adjustment), `AlgoTools3D` (points in faces through the hatcher, normals, seams), `Set`, `ConnexityBlock`,
    `CoupleOfShape`.
  - BOPTools' tolerance corrections run serially whatever their parallel flag says, because native's parallel result
    depends on thread timing.
- Tests:
  - Unit tests of every class: known answers on primitives and data/occ shapes, a reused context answering as fresh
    ones, writes into frozen shapes throwing, and serial = parallel through BOPTools_Parallel.
  - Oracle tests against native OCCT:
    - IntTools_FClass2d on 3,072 faces: 338,880 comparisons, all identical.
    - `ComputeState` against BRepClass3d_SolidClassifier: 4,968 points, all identical.
    - The context's surface and curve projectors: 66,160 values, all bit-identical.

Phase 6 (part): ShapeFix, faces to shapes (unit 6H3).

- `OcctNet.ModelingAlgorithms`:
  - `ShapeFix_Face` (wires, orientation, natural bounds, missing seams, small-area wires, loop and intersecting wires,
    split faces, periodic degenerated edges) with `ShapeFix_ComposeShell`; `ShapeFix_Shell`, `ShapeFix_Solid`
    (`SolidFromShell`), `ShapeFix_Shape`, `ShapeFix_Wireframe` (wire gaps, small edges); `ShapeFix_FixSmallFace`,
    `ShapeFix_FixSmallSolid`, `ShapeFix_FaceConnect`, `ShapeFix_FreeBounds`; `ShapeFix.RemoveSmallEdges`.
  - Given frozen shapes, each fixes a copy: the public results give back the caller's own sub-shapes wherever nothing
    changed (a shape needing nothing is the input itself), are frozen, and the context answers for the caller's shapes.
- Tests:
  - OCCT's ShapeFix_Face and ShapeFix_Shape GTests and ShapeBuild_ReShape's ShapeFix_Shape stability test; unit tests
    of every class on frozen inputs, with the heal group's `drop_small_solids` cases against their reference files.
  - Oracle tests of native `ShapeFix_Shape`, `ShapeFix_Solid::SolidFromShell`, `ShapeFix_Face` and
    `ShapeFix_Wireframe` on the heal group's and data/occ's shapes and on faces and wires as build123d.NET makes them:
    all 26,975 results equal native OCCT's, 26,577 byte-identical and the rest with only the Free and Checked cache
    columns masked.
Phase 5 (part): surface/surface intersection, the milestone (unit 5G).

- `OcctNet.ModelingAlgorithms`: `GeomAPI_IntSS` and `GeomInt_IntSS`, the intersection of two surfaces of any kind as
  approximated curves (conics where exact) with their pcurves; `IntPatch_Intersection`, which dispatches to the
  analytic, quadric/parametric and parametric intersections, with `IntPatch_ALineToWLine`, `IntPatch_WLineTool` (purging,
  joining and extending walking lines) and `IntPatch_LineConstructor`; `GeomInt_LineConstructor`, `GeomInt_LineTool`,
  `GeomInt_ParameterAndOrientation`. Returned curves are frozen. Serial, and the same lines every run.
- Draw-lite: `intersect` (surfaces, and curve/surface), `xdistcs`, `checkoverlapedges`; 56 corpus cases that use
  `intersect` become runnable (31 OK, 8 BAD on OCCT's TODOs, 16 lacking data, 1 IMPROVEMENT from Tcl's variable order).
- Tests: OCCT's GTest GeomAPI_IntSS; unit tests of every class. Oracle: native GeomAPI_IntSS on 1,023 pairs (analytic
  at random and special placements, every kind against revolution, extrusion, Bezier, B-spline, offset and trimmed
  surfaces, the lowalgos/intss corpus' surfaces, data/occ faces): 2,038 lines, every value bit-identical; serial =
  parallel = repeat.
Phase 6 (part): edge intersectors (unit 6C).

- `OcctNet.ModelingAlgorithms`:
  - `IntTools_EdgeEdge` (common parts of two edges: line/line in closed form, otherwise by box refinement and
    coincidence checks), `IntTools_EdgeFace` (common parts of an edge and a face: vertices with touch detection, or the
    whole edge) and `IntTools_BeanFaceIntersector` (the parameter ranges of a curve on a surface, with the sample-box
    localisation on B-spline and Bezier surfaces).
  - The intersector's surface boxes cached in `IntTools_Context` are keyed by what they are computed from, so an
    edge/face run gives the same result whatever its context computed before, and parallel runs give the serial result.
- Tests:
  - Native recordings (tools/edgerec, a C++ recorder built against native OCCT): 2,013 edge/edge and 3,375 edge/face
    runs on data/occ shapes and probe edges, compared bit for bit; all identical but 47 runs on arcs of arbitrary axis,
    which agree within 5.2e-9 (sine and cosine).
  - A reused context gives fresh-context results in any order; serial = parallel through BOPTools_Parallel with edges
    of different tolerances on the same faces; known answers for lines, circles, planes, cylinders and spheres.

Phase 6 (part): face/face intersection (unit 6D).

- `OcctNet.ModelingAlgorithms`: `IntTools_FaceFace`, the intersection of two faces as the Boolean operations need it
  (curves with their 2D curves on both faces, their tolerances and tangential tolerances, isolated points, tangent
  faces), with its own criteria (the faces' tolerances and the fuzzy value), the plane/plane shortcut and the
  approximation flags; `IntTools_WLineTool` (degenerated zones, the decomposition of walking lines at periodic
  boundaries). `Lines()` hands out frozen curves; the faces are only read.
- `tools/ffrec`: records native IntTools_FaceFace (linked against build123d.NET's OCCT) on face pairs.
- Tests: OCCT's GTest IntTools_FaceFace; unit tests of the API and of OCCT's behaviours the port keeps. Against native
  IntTools_FaceFace (recorded): 531 face pairs of primitives, free-form sheets, special placements and data/occ shapes
  with the Boolean operations' and other parameters, 580 lines and 2 points, every value bit-identical; serial =
  parallel = repeat. Oracle: the analytic lines against native GeomAPI_IntSS where the parameters agree, 170 lines
  bit-identical.

Phase 6 (part): UnifySameDomain (unit 6U).

- `OcctNet.ModelingAlgorithms`: `ShapeUpgrade_UnifySameDomain` (build123d.NET's `Clean`): unification of faces on the
  same surface (planes, elementary surfaces through IntPatch_ImpImpIntersection, cylinders made as swept surfaces),
  with seams and periodic surfaces, internal and kept edges and vertices, and of edges on the same line, circle or
  (ConcatBSplines) C1 B-splines; `AllowInternalEdges`, `KeepShape(s)`, `SetSafeInputMode`, the tolerances and the
  history.
  - Given a frozen shape it works on a copy, as native OCCT works on its input even in the safe input mode: the result
    gives back the caller's own sub-shapes wherever nothing changed (a shape needing nothing is the input itself), is
    frozen, and the history answers for the caller's sub-shapes. `InternalShape()` and `InternalHistory()` serve
    ported callers.
- Draw-lite (tests, not packaged): `unifysamedom` with all its options.
- Tests:
  - OCCT's ShapeUpgrade_UnifySameDomain GTests; unit tests on frozen and unfrozen inputs.
  - Oracle tests against native OCCT on native Boolean results (boxes, cylinders, cones, spheres and tori, coplanar,
    coaxial and at random), as build123d.NET's Clean and with eight other option sets, and on the heal group's and
    data/occ's shapes: all 3,455 results equal native OCCT's, 3,410 byte-identical and 33 with the Free column masked
    (12 the same exception); histories equal through the canonical match.
  - The corpus: 51 cases that use `unifysamedom` are now runnable (none before): OK 14, SKIPPED 37 for data files.
Phase 5 (part): analytic constraints (unit 5K1).

- `OcctNet.ModelingAlgorithms`:
  - GccEnt: qualified lines and circles (`GccEnt_QualifiedLin`, `GccEnt_QualifiedCirc`, immutable values), the
    qualifiers and their names.
  - GccInt: the bisecting curves (`GccInt_Bisec` and its line, circle, ellipse, hyperbola, parabola and point kinds).
  - GccAna: circles tangent to three lines, circles or points (`GccAna_Circ2d3Tan`), to two with the centre on a line
    or circle (`Circ2d2TanOn`), to two with a given radius (`Circ2d2TanRad`), to one with the centre on a curve and a
    given radius (`Circ2dTanOnRad`), with a given centre (`Circ2dTanCen`); lines tangent to two circles or points
    (`Lin2d2Tan`), at an angle to a line (`Lin2dTanObl`), parallel (`Lin2dTanPar`) or perpendicular (`Lin2dTanPer`);
    the bisectors of points, lines and circles. Computed by their constructors, with OCCT's accessors.
- Tests: unit tests of every solver and bisector on OCCT's documented configurations (solution counts, qualifier
  filtering, tangency and pass-through of every solution). Native recordings (tools/gccrec, a C++ recorder built
  against native OCCT): every constructor of every GccAna class on 6,618 random and hand-picked configurations, every
  result bit-identical to native, exceptions included, except the results OCCT leaves uninitialised.
Phase 6 (part): the pave filler (unit 6E).

- `OcctNet.ModelingAlgorithms`: `BOPAlgo_PaveFiller`, the intersection part of the Boolean operations: the
  vertex/vertex, vertex/edge, edge/edge, vertex/face, edge/face and face/face interferences with their parallel loops,
  the pave blocks, common blocks and same-domain vertices, the section curves and edges, the split edges, the p-curves,
  the degenerated edges and the self-interference warnings, filling `BOPDS_DS`. Locked (so frozen) arguments make it
  non-destructive by OCCT's own check: published shapes are never written. The members of `BOPAlgo_Tools` it uses.
  The Boolean API's stub builders now report `BOPAlgo_AlertBuilderFailed` for interfering arguments until unit 6F.
- `OcctNet.Foundation`: `NCollection_IntMap`, OCCT's `NCollection_Map<int>` iterating in OCCT's bucket order;
  `NCollection_IntDataMap` gains `Bound`, `TryBound`, `Keys` and an enumerator. BOPDS's and the filler's integer maps
  use them, which native parity needs.
- `tools/pfrec`: records native BOPAlgo_PaveFiller (linked against build123d.NET's OCCT) as a dump of the data
  structure.
- Tests: OCCT's GTests of BOPAlgo_PaveFiller (the filler's part; the Fuse's own checks wait for unit 6F). Against
  native (recorded): 457 cases (the boolean group's simple scripts, some with a fuzzy value; primitives at random
  placements; data/occ shapes), each destructive and non-destructive, 914 of 914 runs bit-identical. Serial =
  parallel on every case; frozen and non-destructive arguments are never written.

Phase 5 (part): faces from wires (unit 5O1).

- `OcctNet.ModelingAlgorithms`:
  - BRepAlgo: `BRepAlgo_FaceRestrictor` (the faces closed wires bound on a face's surface, with or without orientation
    correction), `BRepAlgo_Loop`, `BRepAlgo_Image`, `BRepAlgo_AsDes`, and `BRepAlgo`'s ConvertWire, ConvertFace,
    ConcatenateWire, ConcatenateWireC0, IsValid and IsTopologicallyValid.
  - The face maker the restrictor uses, `TopOpeBRepBuild_WireToFace`, with the part of the legacy Booleans it runs:
    TopOpeBRepBuild's area and loop builders, classifiers, shape sets and face builder; `Builder.MakeFaces`; the
    TopOpeBRepDS_BuildTool and TopOpeBRepTool members they reach (pcurves, shape classifiers, tangents). The Boolean
    algorithm itself is not ported.
  - Given frozen wires, the restrictor and WireToFace work on copies where OCCT writes into them (closed flags,
    pcurves) and give the caller's own wires back where nothing changed; the faces they hand out are frozen.
- Tools: `tools/frrec`, the native recorder of the tests.
- Tests: against native OCCT (recorded): 602 face restrictor and WireToFace cases (nested, disjoint, crossing and
  wrongly oriented wires of lines, arcs, circles and B-splines on three planes, four modes, random sets) and 30 cases of
  the other BRepAlgo tools, all byte-identical; repeatable, serial = parallel, the caller's wires unchanged.

Phase 5 (part): geometric constraints (unit 5K2).

- `OcctNet.ModelingAlgorithms`: Geom2dGcc, all of it. Qualified curves (`Geom2dGcc_QualifiedCurve`, an immutable
  value over its own copy of the adaptor) and the seven solvers: circles tangent to three curves or points
  (`Geom2dGcc_Circ2d3Tan`), to two with the centre on a curve (`Circ2d2TanOn`), to two with a given radius
  (`Circ2d2TanRad`), to one with the centre on a curve and a given radius (`Circ2dTanOnRad`), with a given centre
  (`Circ2dTanCen`); lines tangent to two curves or a curve and a point (`Lin2d2Tan`), at an angle to a line
  (`Lin2dTanObl`). Lines and circles go to GccAna; other curves to the Geo and Iter solvers, which are public too,
  with CurveTool, QCurve and the tangency functions.
- Draw-lite: `cirtang` and `lintan`.
- Tests: OCCT's Geom2dGcc GTests (Circ2d2TanRad, Circ2d3Tan, Lin2d2Tan) and unit tests of every solver; oracle tests
  of the seven solvers against native OCCT on lines, circles, ellipses, B-splines, offset and trimmed curves (36,288 of
  38,000 cases identical token for token, the rest where native reads uninitialised memory or its build skips a range
  check); the corpus's 2dgcc cases (11 runnable, 10 OK, 1 missing its data).
Phase 5 (part): laws and trihedrons (unit 5L1).

- `OcctNet.ModelingAlgorithms`:
  - The Law package: evolution laws (`Law_Constant`, `Law_Linear`, `Law_S`, `Law_Interpol`, `Law_BSpFunc`,
    `Law_Composite`), `Law_BSpline` (a one-dimensional B-spline, immutable to callers with `With`/past-participle
    twins), `Law_Interpolate`, `Law_BSplineKnotSplitting` and the package functions (`Law.MixBnd`, `MixTgt`,
    `Reparametrize`, `Scale`, `ScaleCub`, `BSpline`).
  - GeomFill's trihedron laws for sweeping: `GeomFill_Frenet`, `CorrectedFrenet` (with `EvaluateBestMode`), `Darboux`,
    `ConstantBiNormal`, `Fixed`, `DiscreteTrihedron`, `DraftTrihedron`, `GuideTrihedronAC`, `GuideTrihedronPlan`; the
    location laws `GeomFill_CurveAndTrihedron`, `LocationGuide` and `LocationDraft` with their functions; the section
    law base with `GeomFill_UniformSection` and `GeomFill_SectionPlacement`; `GeomFill_TgtField`.
  - Laws are working objects, as the adaptors: they keep the caller's curves and laws and never change them; a
    `Law_BSpline` a law keeps is frozen.
- Tests: OCCT's GTests GeomFill_CorrectedFrenet and GeomFill_GuideTrihedronAC; unit tests of every law. Oracle: native
  GeomFill_Frenet and GeomFill_CorrectedFrenet on random spines of every curve kind and on planar and twisted B-splines
  (frames and their first and second derivatives, intervals, sub-intervals, copies, the best mode): 2,082,140 values,
  all bit-identical (offsets of free-form curves left out of CorrectedFrenet's runs: OCCT's own sampling is very slow on
  them).

Phase 5 (part): the medial axis (unit 5M).

- `OcctNet.ModelingAlgorithms`:
  - Bisector: the bisecting curves of two lines, circles, conics, B-splines or points (`Bisector_Bisec`, with the
    analytic `Bisector_BisecAna`, point/curve `Bisector_BisecPC` and curve/curve `Bisector_BisecCC` kinds), their
    intersections (`Bisector_Inter`) and the functions and polygons behind them.
  - MAT: the bisecting locus's graph (`MAT_Graph`, arcs, nodes, basic elements), MAT's lists, edges, zones.
  - MAT2d: the locus computation (`MAT2d_Mat2d`, `Tool2d`, `Circuit`, `MiniPath`, `Connexion`, `CutCurve`, `BiInt`).
  - BRepMAT2d: the bisecting locus of a planar face or open wire (`BRepMAT2d_BisectingLocus`, `Explorer`,
    `LinkTopoBilo`), which the 2D wire offset will use. The caller's face is never written.
- `OcctNet.ModelingData`: `Geom2d_TrimmedCurve.ChangeBasisCurve` (internal).
- Tests: native recordings (tools/bisrec, tools/matrec, C++ recorders built against native OCCT): 1,123 bisector and
  bisector-intersection cases and 420 bisecting loci of polygons, arcs, Bézier sides, circles, holed faces and open
  wires (both sides, both join types, open result on and off), every result bit-identical to native, exceptions
  included (16,523 and 5,432 cases checked locally); unit tests on the bisectors, the loci's graphs and MAT's lists.
- Draw-lite: `bisec`; `topoload`, `drawcont`, `side`, `mat`, `result`, `zone`. No corpus case uses `bisec`; the 8
  that use `topoload` still need phase 7's offset commands.
Phase 6 (part): builders and Booleans (unit 6F).

- `OcctNet.ModelingAlgorithms`: the building part of the Boolean operations: `BOPAlgo_Builder` (the General Fuse:
  images of vertices, edges, faces, solids and containers, same-domain faces, internal parts, the history),
  `BOPAlgo_BuilderFace` and `BOPAlgo_WireSplitter` (faces from split edges), `BOPAlgo_BuilderSolid` and
  `BOPAlgo_ShellSplitter` (solids from split faces), `BOPAlgo_BuilderArea`, `BOPAlgo_WireEdgeSet`, `BOPAlgo_BOP`
  (FUSE, COMMON, CUT, CUT21), `BOPAlgo_Section`, `BOPAlgo_Splitter`, and the rest of `BOPAlgo_Tools` (EdgesToWires,
  WiresToFaces, ClassifyFaces, FillInternals). They replace unit 6A's stub builders: `BRepAlgoAPI_Fuse`, `Cut`,
  `Common`, `Section`, `Splitter`, `BuilderAlgo` and the functional twins now give real results, frozen, with
  histories; frozen arguments are never written.
- Tests: OCCT's GTests of BOPAlgo_BOP, and the PaveFiller GTests' result checks; unit tests of every builder. Against
  native OCCT (live, through build123d.NET's bindings): Fuse, Cut, Cut21, Common, Section, Splitter and the General
  Fuse on the boolean group's simple grids, data/occ's shapes, random primitive pairs and triples (with glue, OBB and
  fuzzy values) and near-coincident primitives over a sweep of fuzzy values: 1,853 of 1,853 results byte-identical
  to native, histories equal, serial = parallel on every case.
Phase 5 (part): sections and sweep surfaces (unit 5L2).

- `OcctNet.ModelingAlgorithms`:
  - GeomFill's sweeps: `GeomFill_Sweep` (elementary surfaces where it can, else a B-spline surface approximated by
    `Approx_SweepApproximation`) over `GeomFill_SweepFunction`; the section laws `GeomFill_EvolvedSection` and
    `GeomFill_NSections`; `GeomFill_Pipe` (pipes of constant radius, of a constant section with each trihedron, with a
    fixed binormal, along a curve on a surface, with guides, through two or N sections, and pipes on edges);
    `GeomFill_CircularBlendFunc`, `GeomFill_QuasiAngularConvertor`, `GeomFill_PolynomialConvertor`,
    `GeomFill_SweepSectionGenerator` and `GeomFill_AppSweep`; the package functions of `GeomFill` (ruled surfaces,
    circular sections for blends).
  - Surfaces and curves the sweeps hand out are frozen; GeomFill_NSections leaves the caller's sections unchanged
    (OCCT reparametrises them in place).
- Draw-lite: `sweep` and `tuyau`.
- Tests: OCCT's GTest GeomFill_NSections; unit tests of every class, with frozen inputs. Native recordings
  (tools/sweeprec, a C++ recorder built against native OCCT): 710 cases of pipes, sweeps, section laws, blend functions,
  section generators and package functions, 109,805 doubles and the poles of 474 surfaces, all bit-identical.
Phase 5 (part): surfaces from curves (unit 5L3).

- `OcctNet.ModelingAlgorithms`:
  - Surfaces through sections: `GeomFill_Profiler` (a common B-spline profile), `GeomFill_Generator` (the ruled
    surface through the sections), `GeomFill_SectionGenerator`, `GeomFill_Line` and `GeomFill_AppSurf` (the
    approximated surface: Bezier pieces, B-spline least squares, variational smoothing, pieces of NbMaxP sections),
    over AppBlend: `AppBlend_Approx` and the generic `AppBlend_AppSurf<TheSectionGenerator, TheLine, ThePoint>`.
  - Fillings: `GeomFill_Coons`, `Curved`, `Stretch`, `GeomFill_BSplineCurves` and `GeomFill_BezierCurves` (two, three
    or four curves, three styles), and the constrained filling `GeomFill_ConstrainedFilling` with its boundaries
    (`GeomFill_SimpleBound`, `BoundWithSurf`, `DegeneratedBound`), `GeomFill_CoonsAlgPatch`, `GeomFill_TgtOnCoons`
    and `GeomFill_CornerState`.
  - Gordon surfaces (new in OCCT 8): `GeomFill_Gordon` and `GeomFill_NetworkSurface` over a network of profiles and
    guides, with a parallel contact search that gives the serial result.
  - Surfaces are handed out frozen; the caller's curves are never changed.
- Draw-lite: `appsurf` and `fillcurves`; the four corpus cases they make runnable pass.
- Tests: OCCT's GTests GeomFill_BSplineCurves and GeomFill_Gordon; unit tests of every class. Native recordings (no
  bindings exist): the fillings (tools/fillrec, 880 cases, 568,389 doubles), Gordon and NetworkSurface
  (tools/gordonrec, 380 cases) and the surfaces through sections (tools/appsurfrec, 400 cases), all bit-identical
  but 10 two-section smoothings where native and the port throw different exceptions past an AppDef bug.

Phase 5 (part): 2D fillets and chamfers (unit 5R).

- `OcctNet.ModelingAlgorithms`: ChFi2d, all of it (`ChFi2d_Builder`, the analytical and iterative fillet algorithms,
  `ChFi2d_FilletAPI`, `ChFi2d_ChamferAPI`), and `BRepFilletAPI_MakeFillet2d`: fillets and chamfers on the vertices of
  planar faces and between pairs of edges. Faces given are never written; results, fillets and chamfers are frozen;
  `Modified` answers for the caller's edges.
- Draw-lite: `chfi2d`, `fillet2d`, `chamfer2d`; the corpus scan knows branches on a case's variables.
- Tools: `tools/chfi2drec`, the native recorder of ChFi2d_FilletAPI and ChamferAPI.
- Tests: unit tests (OCCT has no GTests here); 1,200 recorded FilletAPI/ChamferAPI cases, every token identical to
  native; oracle tests of MakeFillet2d on 520 faces (random polygons and arc profiles, build123d.NET's rounded
  rectangle and chamfer patterns), every result byte-identical and every history identical; the corpus's fillet2d cases
  (11 runnable, 10 OK, 1 missing its data).

Phase 5 (part): fair curves (unit 5Q).

- `OcctNet.ModelingAlgorithms`: the FairCurve package: `FairCurve_Batten` (curves simulating physical battens through
  two points with tangency constraints, free or imposed sliding, height and slope) and `FairCurve_MinimalVariation`
  (minimal variation of curvature, with curvature constraints and a physical ratio), working objects whose `Curve()`
  returns a new, frozen 2D B-spline; the energies (`FairCurve_EnergyOfBatten`, `FairCurve_EnergyOfMVC`), the tension,
  sagging and jerk distributions, `FairCurve_BattenLaw`, `FairCurve_Newton` and `FairCurve_AnalysisCode`.
- Tests: native recordings (tools/fairrec, a C++ recorder built against native OCCT): 750 cases of battens, minimal
  variation curves, Draw's command sequences and the energies' values, gradients and hessians, every result
  bit-identical to native, exceptions included; unit tests (OCCT has no FairCurve GTests).
- Draw-lite: `battencurve`, `minvarcurve`, `setpoint`, `setangle`, `setslide`, `freeangle`, `freeslide`, `setheight`,
  `setslope`, `setcurvature`, `freecurvature`, `setphysicalratio`. No corpus case uses them.
Phase 5 (part): plates and filling (unit 5P).

- `OcctNet.ModelingAlgorithms`:
  - Plate (the thin-plate solver `Plate_Plate` and its pinpoint, linear, G1 to G3 and free constraints), NLPlate
    (non-linear plates over a surface), LocalAnalysis (curve and surface continuity analyses).
  - GeomPlate: the plate surface builder `GeomPlate_BuildPlateSurface` with point and curve constraints, the plate
    surface `GeomPlate_Surface` (geometry, immutable to callers, with `WithBounds`), its B-spline approximation
    `GeomPlate_MakeApprox` with the G0 and G1 criteria, and `GeomPlate_BuildAveragePlane`.
  - N-sided filling: `BRepFill_Filling` with its constraint classes, and the maker `BRepOffsetAPI_MakeFilling`
    (build123d.NET's `Face.MakeSurface` and `MakeSurfacePatch`). The face is new topology; the caller's edges and faces
    are never written; `Shape()` and `Generated` publish frozen shapes; a built filling can take more constraints and be
    built again, as build123d.NET does.
  - A solved plate and the plate surface over it evaluate from several threads at once (OCCT's evaluation cache
    dropped; same values).
- Draw-lite: `plate`, `gplate`, `approxplate`, `filling`, `fillingparam`.
- Tests: OCCT's GTests Plate_Plate and GeomPlate_BuildPlateSurface; unit tests of every class. Oracle: MakeFilling
  against native OCCT on build123d.NET's MakeSurface (random contours of lines, arcs and B-splines, rebuilt with
  points), holes in boxes with G1 and G2 supports, cylinder caps, points, points on faces, free constraints and an
  initial surface: all 206 builds byte-identical as BRep text, every Generated list identical, every value
  bit-identical but where native reads uninitialised memory. Corpus: the filling cases (6 runnable, from none; 1 OK, 1
  known problem as OCCT, 3 missing their data, 1 failing as native OCCT 8 does).

Phase 6 (part): BRepAlgoAPI and the public API, the Boolean milestone (unit 6P).

- `OcctNet.ModelingAlgorithms`:
  - `BRepAlgoAPI_BuilderAlgo.SimplifyResult` (and so every Boolean operation's): UnifySameDomain on the result, its
    history merged into the operation's; the arguments are never written, whatever the non-destructive flag.
  - The functional twins (`BRepAlgoAPI.Fuse`, `Common`, `Cut`, `Section`, `Split`): `BRepAlgoAPI_Options.Simplify`
    now works, and each takes an optional `Message_ProgressRange`; a cancelled operation throws
    `OperationCanceledException` over the `BRepAlgoAPI_Failure` that carries OCCT's `BOPAlgo_AlertUserBreak`.
  - `BOPAlgo_PaveFiller` no longer fails when it would write a frozen argument vertex's own tolerance back into it (a
    shape cut again by one of its arguments).
- Tests: OCCT's GTests of BRepAlgoAPI_Fuse, Cut, Common, BuilderAlgo (TKBO) and Cut, Fuse, Section (TKBool), 232
  tests, 7 skipped for fillets (phase 7); unit tests of the simplification, progress and cancellation. Against native
  OCCT: SimplifyResult on random primitives and on the boolean group's and data/occ's arguments, native's destructive
  mode, the inverted-solid check, and the corpus's `bfuzzyvalue`/`bglue` cases (589 comparisons: 513 byte-identical,
  72 where native's destructive mode differs and its non-destructive result is the port's, 4 canonically identical where
  native varies); the determinism test (1,728 repeated and parallel runs at degrees 2 to the processor count, all equal
  to the serial run).

Phase 6 (part): checks and the other builders (unit 6G).

- `OcctNet.ModelingAlgorithms`: BOPAlgo_CheckerSI, ArgumentAnalyzer and CheckResult (self-interference and argument
  checks) with `BRepAlgoAPI_Check`; BOPAlgo_MakerVolume (solids from faces); BOPAlgo_CellsBuilder (cells, materials,
  internal boundaries); BOPAlgo_MakePeriodic and BOPAlgo_MakeConnected (periodic and connected shapes, repetitions,
  twins, materials); BOPAlgo_RemoveFeatures with `BRepAlgoAPI_Defeaturing`. Inputs are never written (a frozen input is
  copied where OCCT writes into it); results, histories and check results hand out frozen shapes. `BOPDS_DS`'s
  interference table iterates in OCCT's order.
- Draw-lite: `bopcheck`, `bopargcheck`, `bopapicheck`, `xdistef`, `checkcurveonsurf`, `mkvolume`, `bcbuild`, `bcadd`,
  `bcaddall`, `bcremove`, `bcremoveall`, `bcremoveint`, `bcmakecontainers`, `makeperiodic`, `periodictwins`,
  `repeatshape`, `clearrepetitions`, `makeconnected`, `cmaterialson`, `cmakeperiodic`, `crepeatshape`,
  `cperiodictwins`, `cclearrepetitions`, `removefeatures`; the Boolean session (`baddobjects`, `baddtools`, `bclear*`,
  `bfillds`, the option commands) and the history commands (`setfillhistory`, `savehistory`, `modified`, `generated`,
  `isdeleted`); `unifysamedom` records its history.
- Tests: unit tests of every class. Against native OCCT (tools/borec, on the corpus's inputs captured by Draw-lite and
  on random primitives and data/occ shapes): checks 488 of 488 identical; volumes and cells 797 of 801 byte-identical,
  4 with the Free flag masked; periodic and connected shapes 488 of 499 byte-identical, 11 with Free masked; feature
  removal 220 of 225 byte-identical, 5 the same error; parallel runs equal to serial ones. Corpus: of the cases using these commands, none
  runnable before; now check commands 97 (OK 84, 1 known problem, 12 missing data), `mkvolume`/`bc*` 152 (OK 142, 1
  known problem, 9 missing data), periodicity and connection 9 (OK 7, 2 missing data), `removefeatures` 42 (OK 25, 17
  missing data); none failing.

Phase 5 (part): sweep laws and sections (unit 5S1).

- `OcctNet.ModelingAlgorithms`: BRepFill's package statics (`Face`, `Shell`: build123d's ruled surfaces; `Axe`,
  `ComputeACR`, `InsertACR`), the location laws (LocationLaw, ACRLaw, Edge3DLaw, EdgeOnSurfLaw), the section laws
  (SectionLaw, ShapeLaw, NSections), Section, SectionPlacement, CompatibleWires, Pipe, TransitionStyle, TypeOfContact,
  ThruSectionErrorStatus; ShapeUpgrade_RemoveLocations; BRepOffsetAPI_MakePipe. Frozen inputs are never written
  (copies where OCCT writes into them). BRepFill_Pipe and MakePipe run BRepFill_Sweep, which unit 5S2 ports: until
  then they throw Standard_NotImplemented through a placeholder.
- Draw-lite: `pipe` (its 58 runnable corpus cases wait for 5S2).
- Tests: unit tests of every class. Against native OCCT: `BRepFill.Face`, `Shell`, `Axe`, `ComputeACR` and `InsertACR`
  through build123d.NET's bindings, 1,900 cases all identical (byte-identical BRep text; 23 Axe cases throwing on both
  sides); the laws, sections, placement and RemoveLocations (tools/brepfillrec) 460 cases all identical;
  CompatibleWires (tools/cwrec) 385 of 390 identical, the other 5 looping sections where native varies from run to run.

Phase 5 (part): the 2D wire offset (unit 5O2).

- `OcctNet.ModelingAlgorithms`: `BRepOffsetAPI_MakeOffset` (the offset of a planar face's or planar wires' contours in
  their plane, arc or intersection joins, closed or open results, `ConvertFace` and the approximation option, as
  build123d's `offset_2d` and slots use it) over BRepFill_OffsetWire, TrimEdgeTool and OffsetAncestors;
  `BRepOffsetAPI_MakeEvolved` over BRepFill_Evolved, TrimSurfaceTool, MultiLine, ComputeCLine and ApproxSeewing (walls
  and faces of horizontal and vertical profile parts; slanted parts wait for unit 5S2's BRepFill_Sweep, the volume mode
  for phase 7). The caller's shapes are never written; results hand out frozen shapes.
- Fixed: line/circle intersections (IntCurve_IntConicConic) differed from OCCT's in the last bits on about 4% of
  inputs; they are now bit-identical.
- Draw-lite: `mkoffset`, `openoffset`, `evolved`; `topoload -approx`. DrawCorpus knows the offset group's `command`
  branches. Corpus: of the 752 cases using `mkoffset` or `openoffset`, none runnable before, 626 now (621 of the offset
  group's wire grids): OK 477, 77 known problems, 72 missing data, none failing. `evolved`: 2 of 29 runnable (missing
  data); 22 wait only for `lastrep`.
- Tests: unit tests of the offset and evolved classes; against native OCCT through build123d.NET's MakeOffset (random
  closed and open profiles with segments and arcs in random planes, holed faces, both joins and signs, build123d.NET's
  `Offset2D` and slot patterns, approximated ellipses and B-splines, `ConvertFace`): 1,228 offsets, every result
  byte-identical (104 not done on both sides), the generated lists the same (74 in another order: native's follow
  addresses); MakeEvolved's values against tools/evorec.

Phase 5 (part): pipe shells (unit 5S2).

- `OcctNet.ModelingAlgorithms`: `BRepOffsetAPI_MakePipeShell` over BRepFill_PipeShell (one or more sections or a
  section with a scaling law, every trihedron mode, transformed, right or round corners, shells and solids,
  `Simulate`, the history), BRepFill_Sweep and BRepFill_TrimShellCorner; `BRepOffsetAPI_MiddlePath`. With the sweep in
  place, `BRepOffsetAPI_MakePipe` and `BRepOffsetAPI_MakeEvolved`'s slanted profiles now build. The caller's profiles
  and spine are never written; results hand out frozen shapes.
- Fixed in the port, against OCCT: a swept planar face no longer reverses the plane of a face already built.
- Draw-lite: `pipe` runs; its 58 runnable corpus cases: OK 53, one known problem, 4 missing data, none failing.
  `evolved` builds slanted profiles.
- Tests: OCCT's BRepFill_PipeShell and BRepOffsetAPI_MakePipeShell GTests; against native OCCT through build123d.NET's
  MakePipeShell, 522 random cases (every mode and transition, solids, several and punctual sections, build123d.NET's
  sweeps): every built result, first and last shape and history byte-identical; MakePipe and MiddlePath through
  tools/piperec, 270 cases all identical; MakeEvolved's slanted profiles against tools/evorec.

Phase 5 (part): lofts and projection (unit 5T).

- `OcctNet.ModelingAlgorithms`: `BRepOffsetAPI_ThruSections` (ruled and smoothed lofts, shells and solids, point end
  sections, CompatibleWires on or off, smoothing, weights, parametrisation, continuity, maximal degree, the history),
  BRepFill_Generator and `BRepProj_Projection` (cylindrical and conical). The caller's sections are never written:
  they are copied at Build where OCCT writes into them, and their unchanged sub-shapes are given back in the result.
- Tests: OCCT's BRepOffsetAPI_ThruSections GTests and the two loft GTests of BOPAlgo_PaveFiller; against native OCCT
  through build123d.NET, 630 random lofts and 248 cases of OCCT's thrusection corpus (every built result, first and
  last shape and history byte-identical; lofts whose first section is also the last vary natively from run to run),
  266 projections (every wire identical, one canonically through decision 577's non-destructive Booleans).

Phase 6 (part): build123d.NET's Booleans (unit 6M, the phase 6 milestone).

- Tests: build123d.NET's own tests' operations replayed against native OCCT, their operands rebuilt with
  build123d.NET's public API.
  - 244 Booleans (fuse, cut, common, section, split, with build123d.NET's options) and 253 cleans
    (UnifySameDomain): all 497 are byte-identical with native, histories included. Native was repeatable on every
    one, and the port's parallel runs equal its serial ones.
  - 179 construction cases (MakePipeShell, ThruSections, MakeFilling, BRepFill, BRepProj_Projection, the Geom2dGcc
    solvers, MakeFillet2d, MakeOffset, PointsToBSplineSurface): 177 are byte-identical, 2 give the same error on both
    sides, and 1 is identical once the port's operands are unfrozen.
- Benchmarks: a Booleans suite (`-- booleans`, `-- booleans-profile`) over build123d.NET's Booleans and the corpus's
  simple and complex grids. Serially the port takes 0.93× to 1.04× native's time (geometric mean 0.83×), within the
  2× target. The clean takes 0.64× to 0.98×. The parallel speed-up on these small Booleans is below native's.
Phase 6 (part): Draw-lite Booleans and healing, the phase 6 corpus milestone (unit 6L).

- Draw-lite: the rest of BOPTest (`bop`, `bopcommon`, `bopfuse`, `bopcut`, `boptuc`, `bopsection`, `bcommon`, `bfuse`,
  `bcut`, `btuc`, `bsection`, `bopcurves`, `bbuild`, `bbop`, `bsplit`, `buildbop`, `bapibuild`, `bapibop`,
  `bapisplit`, `bsimplify`, `edgestofaces`, `edgestowire`, `attachpcurve`, `buildpcurvesonplane`, `btolx`,
  `breducetolerance`, `bopaddpcs` and the data-structure debug commands), `sewing`, `fastsewing`, and SWDRAW's
  ShapeAnalysis, ShapeFix, ShapeTool and ShapeUpgrade commands whose algorithms are ported (`fixshape`, `fixwgaps`,
  `fixsmall`, `fixsmallfaces`, `settolerance`, `freebounds`, `fbclose`, `statshape`, `getanasurf`, `removeloc`,
  `reshape`, ...). Commands that OCCT runs in place work on a copy of Draw's frozen variables and rebind the variables
  that share a changed sub-shape; Booleans of Draw variables are non-destructive. `unifysamedom`'s history now also
  answers for the rebound shapes.
- Corpus: 4,385 cases using the Boolean commands are runnable (621 before): OK 3,687, BAD 84 (OCCT's TODOs), 612
  missing data, 2 failing for attributed reasons (one through DRAWEXE's destructive default, one that native OCCT
  fails too); 903 using the healing commands (none before): OK 602, BAD 12, 289 missing data, none failing. The heal
  group's split and convert grids wait for phase 7's ShapeUpgrade and ShapeCustom.
Phase 5 (part): Draw-lite construction, the phase 5 corpus milestone (unit 5W).

- Draw-lite: the lofts (`thrusections`, `gener`, `pruled`), the pipe-shell commands (`mksweep`, `setsweep`,
  `addsweep`, `deletesweep`, `buildsweep`, `errorsweep`, `simulsweep`), `middlepath`, `geompipe`, the projections
  (`prj`, `cprj`), the continuity commands (`surfaceCcontinuity`, `surfaceGcontinuity`, `curveCcontinuity`,
  `curveGcontinuity`, `getcurvcontinuity`, `getsurfcontinuity`), `ruled`, `partuyau`, the qualified curves (`qcircle`,
  `qline`, `circ2d3Tan`), `interpol` (from a file) and `tanginterpol`. `pipe`, `thrusections` and the sweeps record
  their history for `savehistory`. The corpus scan can count a case's procedures only where they are called.
- Corpus: 1,085 cases use the new commands; none runnable before, 938 after: OK 569, BAD 48 (OCCT's own TODOs),
  321 without their data files; none failing. With the earlier units, 1,807 cases using phase 5's construction
  commands run.
- Tests: the commands on hand-made shapes and curves, their inputs left unchanged.

Phases 5 and 6 complete (integration).

- Oracle tests: the loft and projection oracles' native reruns read the same bytes as the port, so a rerun can't loft
  inputs one ulp apart (decision 944); native calls that reach `AppDef_Variational` are serialised, because OCCT's
  FEmTool criteria share unlocked caches between threads (decision 945, occt-issues.md); the sewing oracle sews
  natively until it meets the port's variant, up to 16 times (decision 946).
- The full suite: 10,008 tests passing, 9 skipped.

Phase 7 (part): ShapeCustom, the healing pilot (unit 7A).

- `OcctNet.ModelingAlgorithms`: ShapeCustom whole: the package functions (`ApplyModifier`, `DirectFaces`,
  `ScaleShape`, `BSplineRestriction`, `ConvertToRevolution`, `SweptToElementary`, `ConvertToBSpline`), the
  modifications (DirectModification, ConvertToRevolution, SweptToElementary, ConvertToBSpline, BSplineRestriction with
  its RestrictionParameters, TrsfModification), and the geometry tools ShapeCustom_Curve, Curve2d and Surface.
  SHMessage: Shape Healing's message texts compiled in, which `ShapeExtend.Init` loads through
  `Message_MsgFile.LoadFromString` (decision 975).
- The caller's shape is never written: the modifier rebuilds what changes and shares the rest, the results are frozen
  once, at the end, and the caller's curves and surfaces that OCCT changes in place are copied first (decisions 973,
  974). The rule for the later healing units is decision 973's.
- Tests: frozen-input unit tests; oracle tests of the six package functions against build123d.NET's bindings on
  primitives, Boolean results, swept and mirrored shapes, the heal group's inputs and data/occ (5,919 runs, all
  identical); `tools/shcustomrec` records BSplineRestriction with other restriction parameters and the geometry
  tools on 556 inputs (8,878 records, all identical).
Phase 7 (part): Draw-lite's cheap gaps (unit 7W).

- Draw-lite: Draw's `dversion`, `meminfo`, `lastrep`, `dmode`, `discr`, `defle`, `XProgress`, `removeinternals` and
  `repaint` (a viewer no-op); the geometry commands `proj`, `to2d`, `to3d`, `project`, `projonplane`, `crvpoints`,
  `crvtpoints`, `2dproj`, `2dextrema`, `2dintersect`, `2dintanalytical`, `intconcon`, `incdeg`, `insertpole`,
  `cmovepoint`, `convert`, `segsur`, `setweight`; the topology commands `validrange`, `shape`, `subshape`,
  `BRepIntCS`, `xbounds`, `xclassify` and `concatC0wire`. `prism` and `revol` record their history. The corpus scan
  reads the scripts of `repeat` and `do`.
- Fixed: `BRepAlgo.ConcatenateWireC0` threw Standard_ImmutableObject when it reversed a concatenation of several
  pieces.
- Corpus: 512 more cases runnable (10,617 of 21,068): OK 337, BAD 18 (OCCT's TODOs), 138 missing data, 19 failing for
  attributed reasons (progress output, the viewer's mesh, phase 7's evolved volume mode). The four cases the new scan
  default exposed are fixed (bug29586) or attributed (bug23881 and bug29333_2: DRAWEXE's destructive Booleans;
  bug26034: native OCCT built with exceptions fails it too).

- Corpus (unit 7W's follow-up): the Boolean corpus test run whole: 5,530 runnable, OK 4,095, BAD 129, 1,292 missing
  data, 8 failing, all attributed (bugs/modalg_6/bug26393: DRAWEXE's destructive Booleans; bugs/modalg_7/bug83: the
  port's section is about 6x slower than native's on two B-spline sheets).
Phase 7 (part): helix (unit 7D).

- TKHelix, new in OCCT 8: HelixGeom (HelixCurve, the analytical helix adaptor; Tools, the B-spline approximation;
  BuilderApproxCurve, BuilderHelixGen, BuilderHelixCoil, BuilderHelix) and HelixBRep_BuilderHelix (composite helix and
  spiral wires by heights, pitches or numbers of turns). The builders' curves and wires are frozen when handed out;
  the smoothing between parts changes copies of the edges' curves (decision 994).
- Draw-lite: `setaxis`, `comphelix`, `helix`, `spiral`, `comphelix2`, `helix2`, `spiral2`; `vzfit` as a viewer no-op.
- Tests: TKHelix's six GTests; `tools/helixrec` records native TKHelix on the helix grid's parameters (56 cases,
  all byte-identical, BRep text included). Corpus: the 56 helix cases are runnable: OK 54, BAD 2 (OCCT's own TODO).

Phase 7 (part): the rest of ShapeUpgrade, and ShapeAlgo (unit 7B).

- ShapeUpgrade: the divide tools (ShapeDivide and its Angle, Area, Closed, ClosedEdges and Continuity variants;
  FaceDivide, FaceDivideArea, ClosedFaceDivide, WireDivide, EdgeDivide, ClosedEdgeDivide), the split tools (2D and 3D
  curves, surfaces, with their Continuity, Angle and Area variants), the Bezier converters (curves, surfaces,
  ShapeConvertToBezier), FixSmallCurves, FixSmallBezierCurves, RemoveInternalWires, ShellSewing and
  C0BSplineToSequenceOfC1BSplineCurve. ShapeAlgo: its process-wide AlgoContainer and the ToolContainer.
- The caller's shape is never written: the dividers copy a frozen shape at the entry and give back its unchanged
  sub-shapes, and the geometry OCCT changes in place is changed on copies (decisions 998, 999).
- Tests: OCCT's FaceDivide GTest, frozen-input unit tests; `tools/shupgraderec` records twelve tools with the heal
  group's Draw parameters on 527 inputs (6,324 records: 6,323 identical, 1 attributed to OCCT writing into the
  caller's surface).
Phase 7 (part): the offset foundations (unit 7E).

- BRepOffset but BRepOffset_MakeOffset: Analyse (edge types: convex, concave, tangent, mixed; the tangent faces'
  treatment), Tool, Inter2d, Inter3d, Offset (offset faces, pipes and spheres), Interval, MakeLoops, SimpleOffset,
  MakeSimpleOffset, the package (`Surface`, `CollapseSingularities`) and the enums. Also ChFi3d's package functions
  (DefineConnectType, IsTangentFaces, ConcaveSide, NextSide, SameSide) with ChFiDS_TypeOfConcavity, and
  TopOpeBRepTool_TOOL's `Nt`.
- Copy at entry for the offset family (decision 1005): the makers copy a frozen input before OCCT's in-place writes,
  so `Locked(false)` and `Free(true)` act on the copy, and they give back the caller's unchanged sub-shapes.
  MakeSimpleOffset's solid mode and BRepOffset_Offset's pipes and spheres never write into a caller's shape.
- Tests: `tools/offsetrec` records native Analyse, Offset and MakeSimpleOffset on 40 primitives, Boolean and fillet
  results and data/occ shapes: 1,984 records, all byte-identical (two are the same exception).

Phase 7 (part): LocOpe (unit 7H).

- LocOpe, TKFeat's local operations: SplitShape, WiresOnShape, Spliter, BuildWires, BuildShape, Generator,
  GeneratedShape, GluedShape, Gluer, SplitDrafts, Prism, DPrism, Revol, RevolutionForm, Pipe, LinearForm, FindEdges,
  FindEdgesInFace, CSIntersector, CurveShapeIntersector, the package functions, PntFace and Operation.
- The caller's shapes are never written: each operation works on copies of the frozen shapes it is given, all sharing
  their copies, and gives back the caller's sub-shapes it left unchanged (decisions 1013, 1014). Results are frozen;
  BRepFeat (unit 7I) reads the Internal forms.
- Tests: unit tests per class on frozen inputs; `tools/locoperec` records native LocOpe on 119 inputs (primitives,
  data/occ's shapes, the feat group's data files): 5,201 records, all identical (DPrism's shapes compared canonically:
  native varies run to run).
- Fix: BRepFill_OffsetWire down-casts its spine's plane as OCCT does (decision 1018).

Phase 7 (part): ShapeProcess and the healing Draw commands (unit 7C).

- ShapeProcess (the operator registry and performer, Context, ShapeContext, Operator, UOperator, the operator library
  of eighteen operators), ShapeProcessAPI_ApplySequence and TKernel's Resource_Manager. OCCT's default resource files
  (XSTEPResource's IGES and STEP) are compiled in; other files are read only from directories the caller gives, never
  through CSF_ environment variables (decision 1023). The operators run on a copy of a frozen shape and give back its
  unchanged sub-shapes, the history keyed by the caller's sub-shapes (decision 1022).
- Draw-lite: SWDRAW's ShapeUpgrade commands (`DT_ShapeDivide`, `DT_SplitAngle`, `DT_ShapeConvert`,
  `DT_ShapeConvertRev`, `DT_SplitCurve2d`, `DT_SplitCurve`, `DT_SplitSurface`, `offset2dcurve`, `offsetcurve`,
  `splitface`, `DT_ToBspl`, `DT_ClosedSplit`, `DT_SplitByArea`, `DT_SplitByNumber`, `RemoveIntWires`), ShapeCustom
  commands (`directfaces`, `expshape`, `scaleshape`, `bsplres`, `convtorevol`) and ShapeProcess commands (`SPApply`,
  `DT_ApplySeq`).
- Tests: Resource_Manager's GTests; `tools/shprocrec` records native ShapeProcess (OCCT's and the heal group's
  sequences, each operator alone) on 527 inputs: 13,702 records, 13,673 identical, 29 attributed to OCCT's hash-ordered
  maps. Corpus: 2,607 newly runnable cases (OK 1,584, BAD 41, 982 missing data, none failing).
Phase 7 (part): the 3D offset (unit 7F).

- BRepOffset_MakeOffset: the offset shape and the thick solid with the Arc and Intersection joins, the Complete mode's
  splits of the offset faces (BRepOffset_BuildOffsetFaces, planar shapes), thickening with its missing walls, the
  conical faces' correction, the history (`Generated`, `Modified`, `IsDeleted`); BRepOffsetAPI_MakeOffsetShape and
  BRepOffsetAPI_MakeThickSolid (by join and by the simple algorithm).
- The caller's shape is never written: the offset copies a frozen input at the entry, runs OCCT's in-place writes
  (`Locked(false)`, pcurves, tolerances) on the copy and gives back the unchanged sub-shapes; the history answers for
  the caller's sub-shapes (decision 1030).
- Tests: OCCT's GTests (23 cases), frozen-input tests, and the oracle against native OCCT on primitives, Boolean
  results, faces and shells and data/occ's shapes, both joins and signs, with and without intersection, and
  build123d.NET's Hollow, Offset3D and Thicken calls: 724 runs, every result and history identical, canonically equal or
  attributed to native varying from run to run (decision 1035).

Phase 7 (part): the blend functions (unit 7J), the first step to 3D fillets.

- Blend: the function interfaces the walking and the approximation of a blend use (Blend_AppFunction, Function,
  FuncInv, CSFunction, RstRstFunction, SurfRstFunction and the point inverses) and Blend_Point.
- BlendFunc: the functions of constant and evolving radius fillets (ConstRad, EvolRad), chamfers (Chamfer, ConstThroat,
  ConstThroatWithPenetration, ChAsym), ruled blends, and fillets between a surface and a curve (CSConstRad,
  CSCircular), with their inverses on restrictions, and the package's tools.
- ChFiDS: the fillet builders' data: spines (Spine, FilSpine with its radius laws, ChamfSpine, ElSpine), stripes,
  surface data, common points, face interferences and their maps, and the error status build123d.NET reports.
- Tests: `tools/blendrec` records native OCCT's functions on plane, cylinder, cone and B-spline pairs and its spines on
  a box, a cylinder and a B-spline solid: 235 cases, all identical bit for bit; derivatives against finite differences;
  unit tests of ChFiDS's data.
Phase 7 (part): drafts and the rest of TKOffset (unit 7G).

- Draft and BRepOffsetAPI_DraftAngle (taper faces of a shape: planes, cylinders, cones); BRepAlgo_NormalProjection,
  BRepOffsetAPI_NormalProjection and FindContigousEdges; BRepFill_Draft, DraftLaw and BRepOffsetAPI_MakeDraft (draft
  skins); BiTgte_Blend and its curves (the rolling ball); BRepFill_AdvancedEvolved, so BRepOffsetAPI_MakeEvolved's
  volume mode works.
- The caller's shape is never written: the draft angle copies the modifier's result before OCCT's in-place wire
  corrections when it shares the caller's sub-shapes, and the rolling ball and the evolved volume copy a frozen input at
  the entry (decisions 1044, 1046, 1047).
- Draw-lite: the 3D offset commands (`offsetparameter`, `offsetload`, `offsetonface`, `offsetperform`, `offsetshape`,
  `offsetcompshape`, `thickshell`, `mkoffsetshape`, `offsetshapesimple`), the draft commands (`depouille`,
  `ndepouille`, `draft`), `rollingball`/`brollingball`/`trollingball` and `nproject`; a backslash-newline now ends a bare
  Tcl word. 1,687 corpus cases newly runnable (OK 405, BAD 63, 1,216 missing data, 3 failing, attributed).
- Tests: unit and frozen-input tests; the draft angle against native OCCT (870 runs, every result and history identical
  or canonically equal); `tools/draftrec` records MakeDraft, BiTgte_Blend and the evolved volume (181 runs, all
  byte-identical but 4 attributed). Fixed: unit 7F's offset threw reading the history of a run with a null result.
- BRepFeat (unit 7I): the form features (MakePrism, MakeDPrism, MakeRevol, MakePipe), the ribs and grooves
  (MakeLinearForm, MakeRevolutionForm), MakeCylindricalHole, SplitShape, Gluer, Builder; the caller's shapes are never
  written (the features work on copies and give back the unchanged sub-shapes; decision 1052). Draw-lite's feature
  commands (`featprism`, `featperform`, `splitshape`, `hole`...): 280 more corpus cases pass. Oracle: DPrism and
  SplitShape against native OCCT, the other makers against a native recording (tools/featrec). A Boolean argument
  holding frozen sub-shapes now runs non-destructively (decision 1056).

Phase 7 (part): the walking of blends (unit 7K, BRepBlend), the second step to 3D fillets.

- The walkers: BRepBlend_Walking (a blend between two surfaces, stopping on the faces' restrictions and correcting the
  corners), BRepBlend_CSWalking (a curve and a surface), BRepBlend_SurfRstLineBuilder and RstRstLineBuilder (a surface
  and a restriction, two restrictions, with the losses of contact), their line, extremities and points on arcs.
- The surface/restriction and restriction/restriction functions of constant and evolving radius and the inverse
  functions at the walkings' ends; the curve and blend tools.
- The approximation's side: BRepBlend_AppFuncRoot with AppFunc, AppFuncRst and AppFuncRstRst (the walking line as a
  sweep function), BRepBlend_AppSurface and BRepBlend_AppSurf.
- Tests: `tools/blendrec` now records native OCCT's walking step by step on planes, a plane and a cylinder, B-splines,
  a curve and a plane, and restrictions, with the lines' approximations: 112 cases (45 of them walk), all identical
  bit for bit; unit tests of the line, extremities, tools and approximation function.

Phase 7 (part): the legacy data structure's core (unit 7L), which 3D fillets and chamfers write their results into.

- TopOpeBRepDS: the data structure and its handle, points, curves, surfaces, the interferences (curve/point,
  surface/curve, solid/surface, shape/shape, edge/vertex, face/edge), transitions, the iterators and explorers, the
  shape data and the package's functions; TopOpeBRepTool_ShapeTool. Ported whole for what ChFi3d, ChFiKPart and the
  reconstruction of unit 7R need; the legacy builder's filters and reducers are left out (decision 992).
- The data structure is its own context: nothing in it is process-wide.
- `tools/dsrec` records the data structure native fillets and chamfers hand to the legacy builder (15 cases: boxes,
  cylinders, cones, a sphere, a torus, a Boolean result, chamfers), in a text format the port writes too
  (`TopOpeBRepDS_TextDump`), so that the fillet units can compare theirs with native's byte for byte. Every recording
  reads into the port's data structure and writes back as native's.
Phase 7 (part): build123d.NET parity, its first part, and Quantity_Color (unit 7X).

- Quantity_Color and Quantity_ColorRGBA (colours: the 509 named colours, RGB, sRGB, HLS, CIE Lab and Lch, hex strings),
  the last classes build123d.NET calls that the port lacked outside phase 7 and STEP. Identical bit for bit with native
  OCCT on 14,326 records.
- build123d.NET's healing, offset, draft and feature calls (Hollow, Offset3D and the Offset operation, Thicken,
  Face and Shell Offset, Draft, ExtrudeTaper's draft, DPrism, SplitByPerimeter, ToSplines) replayed on the port from its
  tests' inputs, with their histories, failures and build123d.NET's finishing steps: 93 calls, none different (85
  identical or canonically identical where native varies, 2 attributed to native's run-to-run variation, the same
  failure on both sides in the others).
- Benchmarks: `-- phase7` times those calls against native OCCT: 1.56× native serial in all (geometric mean 1.09×);
  offsets and drafts within 2×; DPrism, SplitByPerimeter, ToSplines and three small hollows above it (decision 1073).

Phase 7 (part): the foundations of hidden-line removal (unit 7P).

- Intrv (intervals with tolerances and their Boolean operations), TopBas, TopCnx.
- HLRAlgo: the projector (parallel and perspective), the edge status and its iterator, the min-max boxes, the edge and
  wire blocks, interferences, and the polygonal algorithm's data (bi-points, triangles, hiding data, the internal
  triangulation, shells) and PolyAlgo.
- Contap: the contours (silhouettes) of a surface for a direction, a draft angle or an eye: in closed form on planes,
  spheres, cylinders and cones, otherwise by the boundary search, the interior search and the walking (phase 5's
  generics).
- Fix: `Standard.Epsilon` of the largest reals is 0, as OCCT's.
- Tests: `tools/hlrrec` records native OCCT's projectors, intervals, edge statuses, min-max boxes and contours (60 on
  quadrics, tori, a plane and a B-spline surface): 85 cases, all identical bit for bit; unit tests of the projector,
  the edge status and the contours.

Phase 7 (part): the fillets' construction data (unit 7N1), the first of the fillet builders.

- ChFiKPart: the fillets and chamfers computed analytically, written into the legacy data structure as native OCCT
  writes them: a cylinder between two planes, a torus or sphere between a plane and a cylinder or cone, the chamfers
  (symmetric, two distances, distance and angle, constant throat with or without penetration) on the same pairs, and
  the toric, spherical and rotule corners.
- ChFi3d_Builder_0, whole: the builders' free functions (pcurves and their same parameter, the edges between fillets,
  the intersections of fillets and faces, the elementary spines' curves, writing a stripe into the data structure, the
  topology helpers).
- Tests: tools/dsrec records native OCCT's analytic cases on real faces and Builder_0's functions (compiled from OCCT's
  own source): 66 cases, all identical byte for byte. The fillets write only the builder's working copy of their
  input (unit 7N2 copies it at entry).

Phase 7 (part): the data model of hidden-line removal (unit 7Q1).

- HLRTopoBRep: the outlining of a shape for a projector (its faces' contours as internal outlines and outlines, their
  isolines, its edges split at their vertices), with its data.
- HLRBRep's data model: the edge and face data, the data structure the hider walks (projection, min-max boxes, faces'
  flags and orientations of outlines, interferences of an edge with a face's boundary, classification by a line of
  sight), the loading of a shape, the shape bounds, the interference lists, vertex lists and area limits.
- HLRBRep's projected curves and surfaces with their tools and local properties, and the 2D curve intersection and
  line/surface intersection it uses (phase 5's generics instantiated).
- The outliner copies a frozen shape at the entry: OCCT writes into its input's vertices.
- Tests: `tools/hlrrec` records native OCCT's outlining, data structure and hider's walk on five primitives in eight
  projectors and on the hlr group's shapes: 52 cases, all identical bit for bit; unit tests of the curves, surfaces,
  data, merging and the copy at the entry.
Phase 7 (part): follow-ups on the differences from native (unit 7Y).

- BRepOffset_Tool's `EnLargeFace` puts the enlarged offset surface on the offset's own working face, as OCCT changes it
  in place: OCC5805.brep's thick solid (bugs/modalg_2/bug5805_3 and _4) is one shell of seven faces as natively; the
  offset oracle gains three byte-identical results.
- BRepFill_Filling (BRepOffsetAPI_MakeFilling) accepts a caller's edge on the face swept from it (build123d.NET's
  MakeSurfacePatch threw NullReferenceException); results as native's.
- Public `TopoDS_Builder.MakeWire`, `MakeShell`, `MakeSolid`, `MakeCompSolid` (frozen results, as `MakeCompound`) and a
  `BRepTools_History` copy constructor, for build123d.NET.
- Oracle and corpus: the DPrism oracle reads native's input again for each run (6 differences were native's writes into
  its input); memory-trend corpus cases run once more when they fail; MakeDraft's four and DPrism's eleven tapered fuses
  stay attributed, with their causes narrowed. A stress of build123d.NET's native binding from many threads reproduces
  the gate's native-only access violation (decision 1109).

Phase 7 (part): the fillets' reconstruction on the Boolean engine (unit 7R, option C).

- `ChFi3d_BOPReconstruction` replaces TopOpeBRepBuild_HBuilder for the fillet builders: from the data structure the
  fillets fill, it builds the edges of the curves, the fillet faces, the input's faces and edges cut (concave fillets
  growing a face, holes kept or dropped, a fillet reaching a cone's apex), and the shells and solids, with
  `BOPAlgo_BuilderFace`; it answers `IsSplit`, `Splits`, `Merged`, `NewFaces` and `NewEdges` as ChFi3d asks.
  `ChFi3d_Reconstruction.Create` gives it to the builders. It writes only into the shapes it makes.
- Tests: `tools/dsrec --recon` records native OCCT's data structure, result and history for 120 fillets and chamfers
  (blend/simple A to H, blend/complex's shapes in the dataset, build123d.NET's, shells, voids, compounds, corners of
  four faces). Compared geometrically (volumes, areas, counts, validity, boxes, histories as sets): 114 equal, 3
  attributed to native (two invalid native results, Bezier pieces made B-splines), 3 not comparable.

Phase 7 (part): the fillet builder (unit 7N2), up to the topological reconstruction.

- ChFi3d_Builder, whole: the spines and stripes, the walking and approximation of the fillet surfaces, the analytic
  cases and their splitting by the faces' restrictions, the extremities, the corners of one, two, three and more
  fillets, and the writing of everything into the legacy data structure. ChFi3d_FilBuilder (constant and evolving
  radii) and ChFi3d_ChBuilder (one distance, two distances, distance and angle) with their corners.
- The builders work on a copy of a frozen input and never change the caller's shape.
- `Compute` hands its data structure to `ChFi3d_Reconstruction`, the seam unit 7R implements on the Boolean engine;
  until then it stops there with a NotImplementedException.
- Tests: tools/dsrec records 38 native fillets and chamfers (boxes, cylinders, cones, a sphere, a torus, Boolean
  results, a tangent chain, a four-edge corner, concave edges, a shell, build123d.NET's test inputs and failures): the
  data structure at the reconstruction is native's byte for byte in all 35 that reach it, and the faulty contours and
  stripe statuses build123d.NET reads are native's in all.
Phase 7 (part): the hidden-line removal algorithms (unit 7Q2). TKHLR is complete.

- HLRBRep_Algo: the exact hidden-line removal of shapes for a projector (each shape hidden by itself and by the
  others), and HLRBRep_HLRToShape: its visible and hidden sharp, smooth, sewn, outline and isoline edges as compounds,
  in the view plane or in 3D, for all the shapes, one of them or one of its faces. With HLRBRep_InternalAlgo,
  HLRBRep_Hider, HLRBRep_EdgeBuilder and the package's edge builders.
- HLRBRep_PolyAlgo and HLRBRep_PolyHLRToShape: the polygonal hidden-line removal of meshed shapes, faster and
  approximate.
- HLRAppli_ReflectLines: a shape's reflect lines (outlines and edges) for a view, in 3D or 2D.
- The caller's shapes are not written into (the exact algorithm's outlining copies a frozen shape; the polygonal one
  only reads); every compound is frozen.
- Draw-lite: HLRTest's commands (hprj, houtl, hfill, hload, hhide, hres2d, reflectlines, hlrin3d, hlrin2d and the rest),
  build3d, vcomputehlr with the view projections (vfront, vtop, vright, ...), and Draw's view commands as no-ops: 188
  corpus cases run that didn't (OK 44, BAD 5, two attributed, 137 without public data).
- Tests: `tools/hlrrec` records native OCCT's exact and polygonal hidden-line removal and reflect lines on primitives,
  pairs of shapes and the hlr group's shapes in eight views: 133 cases, 1890 compounds, all identical as BRep text
  (50 with the Free column masked); unit tests of the algorithms, frozen inputs and runs on several threads.

Phase 7 (part): the public fillet and chamfer API (unit 7N3).

- BRepFilletAPI_MakeFillet, BRepFilletAPI_MakeChamfer and BRepFilletAPI_LocalOperation: fillets with constant and
  evolving radii and chamfers by one distance, two distances or a distance and an angle, with their histories and the
  diagnostics of failed contours, on 7N2's builders and 7R's reconstruction. The caller's shape is never written and
  the result shares its unchanged faces; results and histories are frozen. FilletSurf_Builder (a fillet's surfaces
  and curves without a shape). The functional twins `BRepFilletAPI.Fillet` and `BRepFilletAPI.Chamfer`.
- Tests: OCCT's GTests for MakeFillet and MakeChamfer; against native OCCT, 1,922 fillets and chamfers on primitives,
  Boolean results, data/occ's solids and the GTests' inputs, geometrically native's where both results are valid but
  for 35 attributed to the reconstruction (a face with a seam keeps the band the fillet removes), and build123d.NET's
  MaxFillet probes, all native's.
- Draw-lite: the fillet and chamfer commands (`blend`, `bfuseblend`, `bcutblend`, `mkevol`, `updatevol`,
  `buildevol`, `tolblend`, `continuityblend`, `checkhist`, `chamf`, `chamf_throat`,
  `chamf_throat_with_penetration`) and the feature commands `fillet` and `bossage`; the rolling-ball commands read
  `tolblend`'s tolerance; `encoderegularity` rebinds the variables sharing the shape. 883 corpus cases newly runnable
  (799 with data): OK 723, BAD 34, IMPROVEMENT 8, FAILED 34, all attributed (mostly the reconstruction's invalid
  results).

Phase 7 (part): build123d.NET parity, its second part: fillets and chamfers (unit 7X).

Phase 7 (part): build123d.NET parity for fillets and chamfers (unit 7X, its second part).
- Tests: every 3D fillet, chamfer and MaxFillet build123d.NET's tests make (63 calls: Shape3D.Fillet, Chamfer and
  MaxFillet and the fillet and chamfer operations, with build123d.NET's validity check and failure messages) replayed
  on the port from native's input bytes: results geometrically native's, the faulty contours, exceptions and MaxFillet's
  probes exactly; none different. One difference attributed to the reconstruction: the input solid's own history
  (removed in the port, modified into the result's solid natively). With part 1, every phase 7 call build123d.NET's
  tests make reproduces native (plan milestone 2).
- Benchmarks: the fillets and chamfers join the `-- phase7` suite, within 2× native serial (0.54× to 1.05× by
  operation). Phase 6's parallel Boolean benchmark measured again.

Phase 7 (part): the reconstruction's tail (unit 7R3).

Phase 7 (part): the reconstruction's tail (unit 7R3).
- Fixed: the band a fillet removes from a face whose seam it crosses (box common sphere, cylinder T, OCC1077,
  OCC426); fillets ending at a vertex given as a point; fillet sections overflowing an edge; fillet faces whose loop
  reads as a hole; zero-length curve edges; the input solid's history (`Modified` and `IsDeleted` of the solid, as
  native's).
- 7N3's oracle: 1,252 of 1,255 primitive runs native's (1,220 before), the GTests' inputs 7 of 7, histories of solids
  compared; the fillet corpus: OK 736 (723), FAILED 20 (34), all attributed.

Phase 7 complete (1 November 2026): finishing.
- Healing (ShapeCustom, ShapeUpgrade, ShapeProcess), helix, offsets and drafts, features (LocOpe, BRepFeat), 3D
  fillets and chamfers (ChFi3d on a reconstruction over the Boolean engine, option C, instead of TopOpeBRepBuild), and
  hidden-line removal, each compared with native OCCT: byte for byte where native repeats itself, otherwise
  canonically or geometrically, with every difference attributed.
- build123d.NET's phase 7 calls (healing, offsets, drafts, features, fillets, chamfers, MaxFillet) replayed from its
  tests: none different. Fillets and chamfers run at 0.5 to 1.05 times native's time.
- The Draw corpus: 16,381 of 21,068 cases runnable (10,066 OK); port-status: 48.1% of OCCT's lines (TKFillet,
  TKOffset, TKFeat, TKShHealing over 99%, TKHLR and TKHelix whole).
- A faster merge gate (Release, about 15 minutes) and the native oracle's use-after-free found and fixed (decision
  1109).

Phase 8 (part): STL (unit 8H1).
- Ported: RWStl and RWStl_Reader (ASCII and binary, reading and writing, multi-domain files, node merging by angle),
  StlAPI, StlAPI_Reader and StlAPI_Writer, BRepBuilderAPI_MakeShapeOnMesh, Standard_ReadLineBuffer; a new
  Standard_IStream (C++ stream rules over a .NET stream). Streams first, file paths on top; limits for hostile input
  (RWStl_ReadLimits: bytes, facets); cancellation through Message_ProgressRange; frozen results. DESTL waits for TKDE.
- Oracle (tools/stlrec): data/occ's shapes meshed and written as ASCII and binary STL byte for byte as native (the
  binary header included); every STL file of data/stl, the dataset and the tests' inputs, and 21 derived inputs
  (concatenated, truncated, lying headers), read every way: triangulations bit for bit, StlAPI_Reader's shapes as BRep
  text; 2 lines attributed (native runs out of memory reading text as binary).
- Draw-lite: `readstl`, `writestl`; 67 corpus cases newly runnable (OK 7, SKIPPED 59 for data not public, FAILED 1
  attributed: the progress output).
Phase 8 (part): the STEP parser (unit 8P).
- `OcctNet.DataExchange`: StepFile_ReadData, and a hand-written, reentrant scanner and parser (`StepFile_Scanner`,
  `StepFile_Parser`) in place of OCCT's flex and bison code, filling it as OCCT's do, error recovery and messages
  included. They read a stream, with limits for hostile input (`StepFile_ReadLimits`: file size, records, nesting) and
  cancellation through `Message_ProgressRange`.
- Tests: tools/steprec compiles OCCT's own scanner and parser. All 340 STEP files of OCCT's dataset and data/step, and
  1,329 hostile and mutated inputs, parse as natively, but for two inputs native crashes on. The port parses in 0.74×
  native's time.
Phase 8 (part): XSBase's foundation (unit 8A1).
- Ported: MoniTool (but its timers and case data), Interface (but STAT and the message dictionary), IFGraph, LibCtl's
  library as C# generics, XSMessage's texts, and TCollection_HAsciiString.
- The statics become a parameter object, `Interface_StaticSet`, passed to each read and write; the protocols'
  module lists are initialised once; no other process-wide state changes.
- Compared with native OCCT: 19,400 recorded lines identical (the formatting of reals STEP writes, the line buffer,
  the statics, the message utilities, bit maps, entity lists); the graph, share, check, copy and file-reading tools
  tested on a toy norm. 24 OCCT bugs found, one fixed (an out-of-bounds shift in EntityCluster::Remove).
- IFSelect's member trace for unit 8A2: 41 of 76 classes reached.
Phase 8 (part): StepData and the STEP header (unit 8B).
- Ported: StepData (the reader data with its text decoding, the reader tool, the model, the writer, the dumper,
  protocols, modules and libraries, select types and members, fields, descriptors, undefined and free-form entities,
  factors), StepFile_Read on unit 8P's parser, HeaderSection, RWHeaderSection, APIHeaderSection_MakeHeader,
  UnitsMethods, DESTEP_Parameters, and Resource_Unicode's decoding over .NET's encodings corrected by OCCT's tables.
- Texts are .NET strings, written back as UTF-8; no process-wide state changes (protocols registered once; the
  CasCade length unit read from the parameter set); StepFile_Read reads streams, without a global mutex, with limits
  and cancellation.
- Compared with native OCCT (tools/stepdatarec): the 340 STEP files of the corpus read into a model and written back
  identically (1.5 million texts decoded, 2.7 million lines written); 248 crafted texts decoded under every code page
  (105 decodings attributed: the system locale, reads past a text's end); the code tables equal OCCT's on all 71,374
  entries its conversions reach. One OCCT bug fixed (an endless recursion copying a named select member).
Phase 8 (part): Transfer, TransferBRep and XSAlgo (unit 8A2).
- Ported: Transfer (the transient and finder processes, binders, actors, iterators, dispatch, input and output tools,
  results), TransferBRep (shape binders and mappers, the shape services, the reader), XSAlgo (the shape processor, the
  algorithm container) and TKDE's DE_ShapeFixParameters.
- XSAlgo reads its parameters from the caller's `Interface_StaticSet`; no process-wide state changes. The shape
  processor never changes its input and returns frozen shapes; the reader publishes frozen shapes.
- Compared with native OCCT (tools/xsalgorec) on data/occ's shapes with STEP's default sequences: 210 records, 207
  identical, 3 attributed. Transfer tested on a toy norm. 12 OCCT bugs found, one fixed (an endless recursion in
  Transfer_ActorDispatch).
Phase 8 (part): the STEP entity generator (unit 8C1).
- tools/stepgen generates STEP's entity classes and their readers and writers from OCCT 8's own C++, translating each
  class's header and source to C# under docs/translation-rules.md; deterministic, with a `--check` mode the tests run.
- Generated: StepBasic, StepGeom, StepShape, StepRepr, RWStepBasic, RWStepGeom, RWStepShape and RWStepRepr (809
  files, 58,631 lines); nothing written by hand.
- Round trips of the dataset's 338 STEP files through the generated readers and writers, with a test protocol: of
  1,451,636 records of these packages (93.9% of all), 1,450,960 are written back the same, and the 676 others differ
  as OCCT's own reading and writing make them (each attributed).
Phase 8 (part): STEP geometry (unit 8D).
- Ported: StepToGeom (STEP's points, directions, vectors, placements, transformation operators, curves and surfaces
  into Geom and Geom2d) and GeomToStep (Geom, Geom2d and gp into STEP entities), with the file's units through
  StepData_Factors; StepToGeom's yaw-pitch-roll conversion waits for StepKinematics.
- Compared with native OCCT (tools/geomsteprec), with the default units and with inches and degrees: 4.2 million
  conversions of the corpus's 338 STEP files' geometric entities, and the conversion of 85 constructed cases and of
  data/occ's geometry into STEP entities, written and read back: identical. 8 OCCT bugs found, one fixed (unbounded
  recursion on cyclic references).
Phase 8 (part): the other STEP entity packages and StepAP214's protocol (unit 8C2).
- Generated by tools/stepgen: StepVisual, StepAP214, StepAP203, StepAP242, StepDimTol, StepKinematics, StepFEA,
  StepElement and their RW packages (804 files, 92,276 lines), with StepAP214's protocol, its general module and its
  read-write module (the dispatch over 826 case numbers), all from OCCT 8's C++. Written by hand: 106 lines (the protocol's
  singleton, the libraries' initialisation, the dispatch's static maps). StepAP209_Construct is left to unit 8F.
- `RWStepAP214.Init()` registers the modules once; `StepAP214.Protocol()` is the protocol. Their static tables are
  filled once by C#'s static initialisation; nothing changes afterwards.
- The H-collections are Standard_Transients, as in OCCT (`NCollection_Array1`, `Array2` and `Sequence` derive from
  `Standard_Transient`); `NCollection_Array1` has OCCT's Iterator.
- Round trips of the dataset's 338 STEP files with the real protocol: 98.9% of the 1,546,314 records are recognised
  (the rest are types OCCT doesn't know either); of those, 1,526,805 are written back the same and the 2,107 others
  differ as OCCT's own reading and writing make them (each attributed, 13 OCCT bugs logged).
Phase 8 (part): IFSelect, XSControl and the STEP header's editor (unit 8A3).
- IFSelect as its member trace reaches (40 of its 76 classes: the work session, work library, model copier,
  share-out, modifiers, selections, signatures and counters, dispatches, editors); XSControl but its command files
  (the controller, work session, reader, writer, transfer reader and writer, selections and signatures on transfers,
  Vars, Utils); APIHeaderSection_EditHeader.
- A work session owns its parameters (an `Interface_StaticSet`) or is given one; a controller declares its norm's
  statics in it (`InitStatics`). Controllers are recorded once, process-wide, as the libraries' modules. Reading takes
  .NET streams and a progress range; writing can go to a stream through the share-out's modifiers
  (`XSControl_Writer.WriteStream`). Readers publish frozen shapes.
- Compared with native OCCT (tools/xscontrolrec) on the corpus's 331 STEP files up to 3 MB: the work session's roots,
  selections, signatures, check lists and label lookups, in its two modes, identical (27,589 lines). Tested on the toy
  norm and on STEP models. 11 OCCT bugs logged.
Phase 8 (part): the assembly tree and the fresh mesh formats (unit 8T).
- XdeDoc, new: an immutable assembly tree in place of XCAF (`XdeDoc_Tree`, `XdeDoc_Product`, `XdeDoc_Instance`):
  shared products, placed instances, names, colours with alpha, visibility, layers, validation properties and
  sub-shape attributes; frozen shapes; `Flatten` for meshing and viewing, `Meshed` to mesh every part.
  `XdeDoc_Document` gives it XCAF's label interface (the shape, colour and layer tools' calls) for STEPCAFControl.
- glTF 2.0 (`.gltf` + `.bin`, `.glb`), OBJ (+ MTL) and 3MF written fresh over the tree, with instancing and colours;
  glTF read fresh into the tree, with limits for hostile input. Streams first, cancellation through
  `Message_ProgressRange`, deterministic output.
- Checked against OCCT's de_mesh cases on the dataset's Lantern (native's counts and structure), round trips, and the
  formats' rules in the tests.

Phase 8 (part): STEP topology (unit 8E).
- StepToTopoDS: the translation of STEP's shape representation items (manifold solid breps, breps with voids, faceted
  breps, shell based surface models, wireframe and face based models, geometric sets, tessellated solids, shells,
  faces and surface sets) into BReps, with its translators of vertices, edges, loops, faces and shells, its tools and
  MakeTransformed. `Value()` gives frozen shapes; a reader works on `InternalValue()` and freezes at the end.
- TopoDSToStep: the conversion of BReps into STEP entities (MakeManifoldSolidBrep, MakeBrepWithVoids,
  MakeFacetedBrep, MakeFacetedBrepAndBrepWithVoids, MakeShellBasedSurfaceModel, MakeGeometricCurveSet, the builders
  and the tessellated items). The shapes converted never change.
- Compared with native OCCT (tools/toporec): all 2,194 of the corpus's shape items translated byte for byte, and
  1,726 conversions of data/occ's shapes written identically.
- 8D's tests now read with StepAP214's protocol; the transient process takes checks on null entities as OCCT's does.
Phase 8 (part): the XDE Draw-lite commands over the document (unit 8G1).
- Draw-lite documents: an `XdeDoc_Document` under a Draw variable (`XNewDoc`, `NewDocument`, `Close`), with XDEDRAW's
  shape, colour, layer, validation property and dump commands (`XAddShape`, `XGetOneShape`, `XStat`, `Xdump`,
  `XSetColor`, `XGetAllColors`, `XAddLayer`, `XGetAllLayers`, `XSetProps`, `XDumpAssemblyTree`... about 70) with
  OCCT's output, and the glTF and OBJ commands (`ReadGltf`, `WriteGltf`, `WriteObj` and their shape forms) over
  unit 8T's reader and writers.
- XdeDoc: XCAF's auto-naming (per document), colour labels, removal of shapes, components, colours and layers; a fix
  of `AddShape` for compounds; glTF's per-face primitives (`RWGltf_WriteOptions.MergeFaces`).
- Corpus: 109 cases using the commands become runnable (none before): 63 OK (xcaf's BRep grids, bugs/xde, de_mesh's
  glTF), 37 skipped for data that isn't public, 9 failures attributed. Most of de and xcaf wait for STEP (unit 8G2).
- ShapeFix_EdgeProjAux: when it reverses the parameters of an edge's ends, the edge now holds the reversed pcurve
  they refer to (as OCCT, which reverses it in place), where before it kept the unreversed one (four edges of
  tr9_r1001-ec.stp lost their pcurves on reading).
Phase 8 (part): STEPControl, the first milestone (unit 8F).
- Ported: STEPControl (the controller with STEP's statics, STEPControl_Reader and STEPControl_Writer, the reading and
  writing actors), STEPConstruct's unit contexts, parts, assemblies, AP203 context and context tool, StepSelect's work
  library and step type, STEPEdit, the STEPSelections selections, StepToGeom's yaw-pitch-roll rotation. STEP shapes
  and assemblies are read and written without native code, from and to .NET streams, with limits for hostile input
  and cancellation; readers publish frozen shapes; writers never change their input; a session's write actor is its
  own, so output doesn't depend on what the process wrote before.
- Compared with native OCCT: the corpus's 338 STEP files read with identical shapes (331 byte for byte, 7 but for the
  Free flag), roots and counts, and identical check messages for 337; data/occ's shapes and assemblies written
  identically in every model type (AP214IS, in process) and in 708 of 720 schema and model type cases (AP203,
  AP214IS, AP242DIS, tools/stepctlrec); round trips identical or canonically identical.
- Draw-lite: XSDRAW's session per interpreter with `param`, `data`, `entity`, `xload`, `writeall`, `writeent`,
  `listtypes`, `newmodel`, `tpstat`, `tpdraw`, `tpcompound`, and `stepread`, `stepwrite`, `testreadstep`,
  `testwritestep`, `stepfileunits`, `steptrans`: 274 corpus cases made runnable (44 OK, 224 skipped for missing data,
  4 BAD as in OCCT, 2 failures attributed).
- Phase 8, unit 8G2: STEPCAFControl's reader and writer over the assembly document (`XdeDoc_Document`): assemblies,
  external references, names, colours (surface, curve, per sub-shape, instance, visibility), layers, validation
  properties, the length unit and sub-shape names to and from STEP, from and to streams; the rest of STEPConstruct
  (Styles, RenderingProperties, ValidationProps, ExternRefs, Tool). GD&T, materials, views, metadata and SHUOs are
  not transferred.
- Compared with native XCAF documents (tools/stepcafrec): the corpus's 338 STEP files read into identical documents
  (332; 6 attributed to GD&T and a native misread name); 458 documents written, 377 identical, 70 identical but for
  the order of the style representations, 11 attributed.
- Draw-lite: `ReadStep` and `WriteStep` over its documents; the de group's STEP grids run (999 corpus cases made
  runnable: 255 OK, 76 BAD as in OCCT, 660 skipped for missing data, 8 failures attributed).
- Phase 8, unit 8Z: STEP external references read safely. `STEPCAFControl_Reader` reads the files a STEP file refers
  to through a resolver (`SetExternFileResolver`; `FileSystemResolver`, OCCT's way and the file API's default;
  `FolderResolver(root)`, confined to a folder; or the caller's, from an archive or memory), can be told to read none
  (`SetExternFilesMode(false)`), applies the caller's read limits and cancellation to every external file within a
  budget across them (`STEPCAFControl_ExternFileLimits`: files, bytes, depth), and stops at cycles (a stack overflow in
  OCCT). `ReadStream` reads no external file unless given a resolver. `STEPCAFControl_Writer.WriteStream(stream,
  externStreams)` writes the multifile mode into the caller's streams.
- Phase 8, unit 8W: the data-exchange corpus (the third milestone). Draw-lite gets `ReadFile`, `readfile`,
  `WriteFile` and `writefile` (STEP, STL, glTF and BRep, with `-conf` configurations), `xnorm`, Tcl's encodings
  (`encoding`, `fconfigure -encoding`), `exec` (removing files only) and `binary format`; the mesh commands take the
  session's length unit. Of 3,366 data-exchange corpus cases, 2,174 run: 631 OK, 97 BAD as in OCCT, 1,436 skipped
  for data that isn't public, 10 failures attributed; the 1,192 others need OCAF storage, IGES, VRML, GD&T, notes,
  views, materials, an OBJ reader or the viewer.

Phase 8 complete (2 November 2026): data exchange.
- XSBase (IFSelect as traced), StepData with a hand-written reentrant STEP parser, STEP's entity classes and their
  readers and writers generated from OCCT 8's own C++ (tools/stepgen: 25 packages, about 151,000 lines), StepToGeom,
  GeomToStep, StepToTopoDS, TopoDSToStep, STEPControl and STEPCAFControl over an immutable assembly tree (XdeDoc) in
  place of OCAF and XCAF; STL ported; glTF, OBJ and 3MF written fresh, with a glTF reader. Each compared with native
  OCCT: STEP read and written as native does on the dataset, every difference attributed.
- Streams first, limits for hostile input and cancellation throughout; no disk access from streams unless asked.
- The Draw corpus: 17,872 of 21,068 cases runnable (10,462 OK); 2,174 data-exchange cases run, 10 failures attributed.
  port-status: 62.0% of OCCT's lines.
- build123d.NET and Bento import and export STEP (with names, colours and assemblies), STL, glTF and 3MF on OCCT.NET;
  the first packages built for nuget.org as 0.1.0-preview.1.

Phase 9 (part): Schematiq.Collections (unit 9A).

- Returned collections are Schematiq.Collections' (`ISchematiqList<T>`), from nuget.org, in place of Bento.Collections
  0.4.0: the same library, renamed and published by Bento's owner. `PackedList<T>` is an `ISchematiqList<T>`.

Phase 9 (part): OCCT.NET as build123d.NET's default backend (unit 9D1).

- build123d.NET now builds on OCCT.NET by default, from the packages on nuget.org; native OCCT is opt-in there and
  kept as the oracle's reference. The oracle tests and benchmarks reference build123d.NET's projects on its native
  backend explicitly, and restore by the project graph so that holds for restore too. `Build123dNativeRoot` lets a
  build123d.NET worktree use another checkout's native build.
Phase 9 (part): the differential run (unit 9D2).

- build123d.NET's whole test suite compared op by op on native OCCT and OCCT.NET, through a shape log in build123d.NET
  and `Build123dDifferentialTests` (`tools/b3d-differential.ps1`): of 16,044 shapes compared, 15,118 are identical as
  BRep text (with the Free and Checked flags masked), 160 canonically and 750 in another order or representation; the
  first divergence of each of the 18 other tests is attributed: native varying from run to run (11 tests), backend-
  specific code in build123d.NET (5), OCCT.NET not writing a caller's face (1), a test mutating a canonically identical
  result's text (1). No port bug.
Phase 9 (part): the triage of five corpus failures (unit 9F).

- Fixed: a frozen face with a seam swept with MakeRevol or MakePrism (and MakePipe's profiles) now answers its history
  as native OCCT does; `Generated` threw TopoDS_LockedShape (bugs/modalg_6/bug26406), and `IsDeleted` called a seam
  deleted (bugs/modalg_7/bug30346_2).
- Fixed: BRepOffsetAPI_MakeFilling with frozen boundary edges that meet only within tolerance lost an edge of the
  face (bugs/filling/bug23380); the face is now native's.
- Attributed, not the port: lowalgos/extss/bug29712_44 (OCCT's script), demo/samples/anc101 (OCCT's sample fails
  natively too), bugs/fclasses/bug1281 (Draw's plugin loader).
Phase 9 (part): the performance review (unit 9E).

- docs/performance.md: where build123d.NET's suite and Bento's examples spend their time on OCCT.NET, against native.
  Five fixes that keep native's results: a quadratic in `Intf_TangentZone` (BRepCheck on filleted solids), the eager
  allocation of every `NCollection_DynamicArray`, the Delaunay mesher's queue of deleted links, the cell filter's
  index copies and a temporary in `math_NewtonMinimum`. The suite now takes 1.9× native's time run serially (3.7×
  before); the rest is mostly the garbage collector and the JIT, with proposals for both.
- `benchmarks/OcctNet.Bento.Benchmarks`: Bento's guide examples, built, meshed and measured, on OCCT.NET or native.

Phase 9 (part): ReadyToRun packages (unit 9R).

- The packages' assemblies are compiled ahead of time for win-x64 (ReadyToRun), keeping their IL for other platforms:
  the first use of each operation no longer waits for the JIT.

Phase 9 complete (2 November 2026): the switch-over.
- On nuget.org as 0.1.0-preview.2 and preview.3, over Schematiq.Collections; built in Release and ReadyToRun, checked
  from a clean feed; Bento's 3D models extension uses them.
- OCCT.NET is build123d.NET's default backend; build123d.NET's whole suite gives native's shapes, every difference
  attributed.
- Two port bugs fixed (sweeps' histories, the filling's edges); a performance review halving build123d.NET's time on
  OCCT.NET (docs/performance.md).
