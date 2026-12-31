# Changelog

All notable changes to the Kerf.Modeling package (until 0.2.0 the build123d.NET packages). Versions follow [SemVer](https://semver.org); before
1.0 a minor version may break the API.

## 0.14.0

0.14.0 is about results that were wrong and said nothing. Every operation now checks what it made: a part whose faces pass through
each other, or with an outline that doesn't close, is refused. Fillets and chamfers beside pins, walls, steps and keyways,
hollows with openings, moved and drafted faces, Booleans at a seam, narrow meshes and parts far from the origin are right in many cases
where they were wrong or refused. New are fillets of varying radius, curvature-continuous fillets, ribs, thin walls, extrusions and
revolutions up to a face, drill points, and tags that last through operations.

To upgrade, rebuild, and fix what no longer compiles. Then read "Results that change", and "Right in 0.13.1, and refused now". The
kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In detail" names its decision.

### Breaking changes

These don't compile:

- **`ModelingDiagnostics.TagNotCarried` is `TagUnknown`**, and its code `modeling.tag-unknown`.
- **`Assembly.FindIntersectingChildren` returns an `IntersectingChildren`**, not a tuple. It converts to the old tuple, but `.Item1` to
  `.Item3` don't compile. Read its `.Warnings`: what was thrown is now said there.

These compile once rebuilt (`Clean`, `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` have a new optional last parameter, so code
built against 0.13.1 fails until it is), or behave differently:

- **A chamfer on a face too narrow for it is refused**, `fillet.too-large`, with the most that fits. To carry on past the face, as before, pass
  `new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }`.
- **`Position` of a vertex is the vertex's own point**, not the origin of the shape's placement.
- **Angles that are swept** must be above 0° and at most a full turn, and a taper or draft under 90°.
- **`Extrude` up to a target that covers only part of the profile is refused.** `ExtendTarget` carries the target's face on.

### Results that change

- **A closed `Spline` through points** is another curve, the same whichever point comes first. A tapered `Helix` measures its pitch along the axis.
- **Fillets at corners:** two rounds that meet at a corner of three edges, or any at a corner of four or more, leave the exact shape where a patch
  was left. Volumes move a little, and picks by number there need making again.
- **A fillet or chamfer that reached a pin, boss or lug** and took it away is refused, `fillet.reaches-feature`. One that goes on past the end of its edge
  warns, `fillet.past-edge-end`.
- **Chamfers stop at the wall their edge ends at**, and rounds and chamfers of an arc carry on round where the arc ends at a flat or a keyway.
- **`Thicken` of faces that meet at bends** gives one solid, mitred outside. If you filled the wedges yourself, stop.
- **`Hollow` may give several solids**, with the warning `offset.not-connected-shell`. Hollows and offsets with a room filled in, or folded over
  themselves past a hollow bend, are right or refused.
- **`Draft` of one side of a loft** takes along the faces it runs smoothly into. `Loft` marks such edges smooth, so drawings give them as `Smooth` or `Seam`.
- **`NetworkSurface` is smooth between its curves**, where it had slight creases, and `Patch` with arcs among four sides is the exact Coons patch. Both move a little
  inside their outlines.
- **A point that a curve passes twice** is refused by `TangentAt`, `Trim` and the like, where the answer depends on the pass. Give the position.
- **`Clean` keeps tagged faces apart.** `Clean(mergeTagged: true)` merges them as before.
- **`ModelHistory` calls far fewer things removed.** What it can't tell is unknown.

### New

- **Fillets:** a `RadiusLaw` along an edge (linear, smooth, spline, tapered to fit, a chord's width), a radius for each edge in one call, rounds
  that leave each face with its own curvature (`FilletSection.Curvature`), and rounds larger than the corners beside them (`TightCorners.Collapse`).
- **`Extrude`:** two sides, offsets, thin walls (`ThinWall`) and `ExtendTarget`. **`Revolve`:** two angles, both ways, and up to a face.
- **`Rib`, `Web` and `Pipe`**; drill points and far-side heads (`ModelHoleOptions`); flat-cut corners, `Chamfer(part, vertices, distance)`.
- **`SplitFaces`, `ExtendSheet` and `UntrimFace`:** a part's faces divided, a sheet's edge moved out, a face's holes filled.
- **`CurvePlacements`, `Frame3D.TangentTo`, `Frame3D.Between` and `BoundingBox`.**
- **Tags last through operations**, with warnings where one can't be followed.
- **`Assurance.NotChecked`:** the general checks that a result didn't pass, and why.
- **Warnings where nothing was said:** `fillet.corner-patched`, `fillet.past-arc-end`, `fillet.runs-on`, `offset.through-wall`, `offset.cut-level`, `mesh.open`,
  `mesh.volume-mismatch`, `modeling.network-creased`, `exchange.precision-lost` and others.

### Performance

- Faster: checking a sweep for crossings (3,400 sweeps, 650 s to 94 s); distances to a part with pegs, 4.9 s to 0.05 s; `ProjectedCurve` onto a network, 7.9 s to
  0.2 s; `FillOutline` of many edges, 5.7 s to 0.17 s; face moves that were right before, a third of the time; Booleans on long threads and thin rings,
  about half. A ball cut near its pole no longer runs for days.
- Slower: `Loft`, up to 1.4 times; corners of three rounds or more, up to 4; hollows with walls of 99 % or more of a bend's radius, 2 to 4; the mesh of a hollowed loft,
  about 2; refusing a chamfer that is too large, 1 to 3 s and at worst minutes; joining a swept handle to a hollowed cup, 1.9 s to 4.2 s; drafting a face past
  100 pockets, 0.16 s to 0.5 s. The checks of every result add about 2 %.
- Against earlier releases on one quiet machine: small chamfers take 1.6 to 1.9 times 0.13.1's time (2 to 7 ms more each), and three whole parts 5 to 14 % more.
  Bento's eleven models take 10 % longer to recalculate than in 0.13.0 and 26 % longer the first time in a process, as more code is compiled then; `ShapeFixer`
  takes 43 % less.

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
- **`Enclose` of a few boxes** with a face that runs on well past the end of its spline's knots (`modeling.sew-inconsistent`).

### Known faults

Silent unless it says otherwise: the result is wrong, `IsValid` is true and nothing is said. All were so in 0.13.1 too, but for those of ribs, corner cuts and `SplitFaces`, which are new, and the narrow rims and ellipses, which it refused. What 0.13.0 and 0.13.1
listed and isn't under "Fixed" below still holds.

- **Chamfers beside a nook**, a wall on each side of the edge's end, and at some leaning or overhanging posts can run on past the wall. Compare the volume.
- **`OffsetFaces` of a flat face moved outwards beside a side that is an arc**, as a bowl's rim, doesn't carry the arc on: a bowl 60 across and 12 high,
  its top moved up by 1, adds 2853.757 for 2851.630. Inwards is right. Draw the part to its full height instead (GitHub issue 255).
- **`Revolve` of faces on both sides of the axis, turned past 180°,** gives solids that overlap, so the volume counts the shared space twice: two discs opposite each other
  give twice the ring at a full turn. Discs in different planes overlap as soon as one's sweep reaches the other. Revolve one side only (GitHub issue 279).
- **`Fillet` with a radius for each edge, where edges of one smooth run are given different radii,** drops or blends one of them by the order they are given in.
  Give a smooth run one radius, or a `RadiusLaw` (GitHub issue 281).
- **`fillet.past-face-end` isn't given** for a `RadiusLaw`, where the edges' radii differ, where filleted edges meet at a corner, where the face narrows along the edge, or round
  a hole near a side, though the round runs past the face's end. The solid is right, but a rim narrower than its round is now built where 0.13.1 refused it (GitHub issue 282).
- **A chamfer wider than its face round an ellipse** or another curve that isn't an arc is built without a word, as the guide says. The solid is right (GitHub issue 285).
- **A `Rib` drawn exactly to a slanting or round wall** leaves a wedge open beside its square end. `ExtendEnds` closes it (GitHub issue 291).
- **A corner cut** (`Chamfer` of a vertex) **that takes part of a pin's foot** leaves the pin overhanging.
- **A Boolean after `SplitFaces`** joins the faces split, and a tag on one of them then names the whole. Split last (GitHub issue 287).
- **A tube, ring or ball shell moved inwards by just over half its wall** comes back as a thin solid, where nothing should be left.
- **A union of several parts at once** can lose part of one, as a ring against a cylinder's side with a pin elsewhere. Join them one at a time.
- **A cut can miss a crossing** that touches none of a spline face's edges, up to 3 mm wide on a face of 60, or remove nothing of a finger under 3 mm wide on a
  spline edge. The distance to such a finger can be too long.
- **A closed cavity that starts exactly at the wall an edge ends at**, in the corner a round takes off, is left behind outside the part.
- **Offsets inwards of overlapping bosses** that had to be repaired can be a little too large.
- **With round joins, a hollow above a ring-shaped groove**, with less material behind its opening than the wall, can stand out of the opening.
- **`Draft` by a large angle beside a sloping corner notch** can leave a small wedge above the top, and one of 0.005° or less can come back undrafted.
- **`Enclose` can miss a shallow or narrow crossing** of two faces; it finds more than it did.
- **A fitted network** can bend sharply between unevenly spaced curves. Look at it before using it.
- **Slow, not wrong:** chamfering a pocket's rim by exactly its depth, or the foot of a pad, can take minutes. It can be cancelled.
- **On Linux and on a Mac a few results at extreme sizes differ from those on Windows,** none without an error or a warning, but for the largest radius below.
  On Linux, in our tests: a fillet along a top edge and a boss's foot together, a fillet with six radii on a block, and two rounded sweep corners of half a degree
  or less are refused, where Windows builds them; `FindMaximumFilletRadius` at a twisted blade's root finds 1.364, where Windows finds more than 1.45; and some
  refusals have another code or message. A Mac refuses a few too. On both, the mesh of a very narrow ring between two oval
  posts can cover it twice, with the warning that the mesh is open.

### In detail

#### Changed: a chamfer on a face too narrow for it is refused by default (breaking)

- **`Chamfer` refuses a chamfer where a face beside its edge is too narrow for it anywhere along the edge** (`fillet.too-large`, with the edge, the face, where it
  runs out and the most that fits; kernel decisions 3819 and 3822). They were built past the face's end, with `fillet.past-face-end` or without a word. To
  build them, pass `options: new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }`. The guide's chapter on fillets and chamfers has the rule.
  Inside edges, as at the foot of a boss, are refused too, and built by the option.
- **Not judged**, and built or refused as before: modes other than `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes,
  cylinders and cones, some chamfers by an angle, and what lies past a seam that a face carries on smoothly over (kernel decision 3819).
- **`FindMaximumChamferDistance` stops at the width of the faces beside the edges** in every such case.
- **`Chamfer` warns with `fillet.through-wall` where it goes through the wall of a pocket beside the edge** (kernel decision 3821).

#### Added: every operation checks its result, and says what it checked (GitHub issue 214)

- **What the outermost operation gives is checked for faults that suit any shape** (kernel decisions 3795 to 3800; the guide, "How sure is a
  result"), in every operation that makes a sketch or a part. A face whose outline doesn't close is refused, `kerf.outline-open`,
  with the shape attached. So are two faces of one solid that pass through each other, `kerf.faces-cross`: in a sheet that bounds no solid they are a warning, and so is
  `kerf.crossing-undecided`, where it can't be told. Edges or corners much looser than those of what it was made from are a warning,
  `kerf.tolerance-grown`. Meshing a part warns, `mesh.volume-mismatch`, where the mesh holds more or less than its deflection
  allows. A fault found already in what the operation was given is a warning. A crossing shallower than about 1/300 of the part's size can be missed.
- **New: `Assurance.NotChecked`** lists the general checks a result didn't pass by being made, each with why: not run, undecided, or
  not needed because of how the shape was made (a box, wedge, cylinder, cone, ball or ring needs none of them; a straight extrusion of a checked flat face, text for one, isn't searched for crossings). `Assurance.Checks` now lists those passed for every operation, not for
  Booleans and a few others alone, and `AssuranceCheck.Note` says what one that passed left out.

#### Added: chamfers as wide as the face beside them

- **`Chamfer` builds where it uses a face up exactly** (kernel decision 3811): a pocket's rim down to its floor, a rim chamfered its whole width, a
  boss's top down to the plate, two chamfers that meet in the middle of a face, an arc's wall over its whole height. These were refused.
- **`Chamfer` round a basin with leaning walls builds**, also a lofted one, whose walls are flat splines (kernel decision 3813).
- **More refusals say the most that fits**, and that length builds.

#### Added: curvature-continuous fillets

- **Added: `ModelFilletOptions.Section`** (kernel decisions 3861 to 3866): with `FilletSection.Curvature`, `Fillet` gives a round
  that leaves each face with that face's own curvature (G2), so reflections cross the join without a kink. The default is circular,
  and a fillet that doesn't ask is unchanged.
- **The radius means the same as before**: that of the ball whose contacts the round runs between. It isn't the section's own radius,
  which is tightest in two bands, one near each face (about 0.60 of it at a square edge), and flatter between them (1.39 of it). Equal area between flat faces; beside a curved face the area
  differs a little.
- **Built** on single straight edges between flat faces, or a flat face and the outside of a cylinder, and on circular edges between a cylinder and a flat face (a hole's
  rim, a boss's root), inside and outside.
- **Edges that meet at a corner, or join smoothly, aren't made with this section yet**, in one call or one after the other: round them with the circular section, or choose edges that don't meet. After such a round, this section can't be used on an edge that meets it at a sharp corner, nor is the circular one built there at the first round's size or near it (a clearly smaller one may be): round such corners with the circular section throughout. Those, varying
  radii and other faces fail, with the kernel's `fillet.section-not-built`; it is never made circular without a word.
- **Refused: a straight edge where the ball rolls inside a cylinder**, such as a bar cut by a flat (this section would pass through the
  flat close to its contact).
- **Refused: a corner that could be collapsed, with `TightCorners.Collapse`**, naming both options: the corner is collapsed with the circular section only.
- **Refused: a straight edge between two cylinders**, such as two bars side by side (the circular round it is made from is a fitted
  surface there).
- **Cost**: once warmed up, 6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44
  beside a cylinder along the edge or with ends that aren't square to it, and 44 to 97 against 23 to 33 on a plate with 100 holes. The
  first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores).
- **Added: `FigureReference.Section`**: such a round's `Assurance` states its distance from its section.

#### New: a warning where a fillet or chamfer runs on into an edge nobody asked for

- A blend carries on along the chain of edges while the faces beside it meet within 0.1 radians, as before. Where it goes over a join of 0.01 radians
  (0.57 degrees) or more into an edge that wasn't asked for, it now says so, `fillet.runs-on`, with the join's angle and the edge, once for each chain (kernel decision 3880).
  No result changes; ask for that edge too and nothing is said.

#### New: a round whose ball rests on a hole's rim says so

- An inside edge's fillet that reaches a little way over a hole or a pocket in the wall beside it is the ball's own round, which rests on the rim there and
  fills less than rounding first and drilling afterwards. It now says so, `fillet.rests-on-rim`, an information (kernel decision 3881). No result changes.

#### New: a fillet or chamfer that goes on past a round notch into the rest of its edge says so

- Where a notch breaks an edge in two and the blend of one piece reaches further in than the notch, it goes on behind it and takes the other piece too. That
  was said at square and slanting notches and is now said at round ones, `fillet.past-edge-end` (kernel decision 3882): the result is much more than the blend of
  the piece asked for, 18.922 for 4.311 in the plainest case. Results are unchanged, but one that would take the whole of a face there is refused.

#### Added: tags last through operations

- **Added: a tag on a vertex, edge or face is carried through every operation that keeps a record of what it made**
  (kernel decisions 3968 to 3972): Booleans, holes, fillets, chamfers, extrusions, revolutions, lofts, sweeps, thickening,
  mirrors, even scales, drafts, offsets, shells and `Clean`. Every piece of a split face has its
  tag, a merged face the tags of all its parts, and a face made from an edge the edge's: tag a sketch's edge "front" and
  `TaggedFace("front")` is the extrusion's side. A cut's tool gives its tags only to what it made.
- **Added: warnings when a tag can't be followed.** `modeling.tag-lost` says an operation left nothing of what had the
  tag. `modeling.tag-unknown` says it can't tell what became of it. So far that is the answer after `Split`, `Hollow`,
  `Operations.Scale` and an uneven scale.
- **Added: `Clean(mergeTagged: true)`.** `Clean()` now keeps tagged faces, edges and vertices apart from others; this
  merges them as before. A part without tags is cleaned exactly as it was.
- **Breaking: `ModelingDiagnostics.TagUnknown` (`modeling.tag-unknown`) replaces `TagNotCarried`
  (`modeling.tag-not-carried`).** To upgrade, rename it. Code that expected a refusal after a Boolean, a fillet or an
  extrusion now gets the tagged face, and an object with tags can carry the two new warnings.
- **Fixed: `Select.New` after thickening faces that don't meet, one way, gives the new faces and edges** (kernel decision
  3977). It said it didn't know.

#### New: `Hollow` and `Offset` open a flat face with rounded edges

- **`Hollow` and `Offset` open a flat face whose edges are rounded, inwards** (GitHub issue 179; kernel decision 3998): a box, a slab
  or a pot with its top edges rounded, hollowed with the flat top open. 0.13.1 gave an error, and before that it came out shut in
  silence. Either `JoinKind` does. Where the wall is thinner than the round, or equal to it, the whole flat face is open and its walls go straight
  in from its edge; where it is thicker, a flat rim is left. Some that were refused are made.
- **Still an error:** a pad or a blind hole in such an opening, whose shell would come apart; a wall as thick as the round or thicker
  where the sides aren't square to the opening; a pocket in a side too near the opening; a face over a step; a hole from below
  that ends less than about twice the wall beneath the opening, which a box with sharp edges can have; and openings whose shared sharp edge isn't square or is broken by a notch.
- **Known, as with any `Offset` of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.

#### New: extrusions, revolutions, ribs, holes, placements and datum planes

- **Extrude: two sides, offsets and thin walls** (kernel decisions 4021 to 4024). `ModelExtrudeOptions` gains `SecondAmount` and
  `SecondTaper` (the other side's own length and taper), `StartOffset`, `EndOffset` (past or short of the face an
  extrusion runs up to) and `Thin`: `ThinWall.Inside(t)`, `Outside(t)`, `Centered(t)` or `TwoSided(inside, outside)`
  extrudes a wall along open or closed curves, or a face's outlines, instead of filling them. A wall too thick for its
  curve is refused with `modeling.thin-wall-failed` and the thickest that builds.
- **Revolve: two angles, both ways, and up to a face** (4025). `ModelRevolveOptions.SecondAngle` and `BothDirections`, and
  `Revolve(profile, axis, Until.Next, target)`, each part of the profile stopping at the first face it meets. A target that doesn't stop the whole profile is refused.
- **`Rib` and `Web`** (4026, 4037): walls along open lines, filled out to the part's faces, with `ModelRibOptions` for both ways, a
  depth and extended ends. A rib some of which meets nothing is refused (`modeling.rib-not-reached`), never left short.
- **Drill points and far-side heads** (4027, 4028): `ModelHoleOptions { DrillPoint, FarSide }` on `CutHole`,
  `CutCounterBoreHole` and `CutCounterSinkHole`. The warning `modeling.hole-point-breaks-through` says when only the point comes out.
- **`CurvePlacements`** (4029): placements along a curve by count or spacing, turned to it or not.
- **Corners of solids** (4030): `Chamfer(part, vertices, distance)` cuts them off flat.
- **`Pipe(path, radius, wall)`** and **`BoundingBox(shape, margin)`** (4031).
- **`Frame3D.TangentTo(face, point)`** and **`Frame3D.Between(face, face)`** (4032): datum planes touching a face, and midway between two.
- **New codes for what these can't make:** `modeling.revolve-failed`, `modeling.rib-failed`, `modeling.pattern-failed` (`CurvePlacements`),
  `modeling.pipe-failed` and `modeling.datum-failed`, and the warning `modeling.rib-end-short` where a rib's line ends just short of the part.
- **Recompile:** `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` take a further optional argument, so code built against 0.13.1 needs building again. No source changes.

#### New: faces split by curves or shapes, a sheet extended, a face untrimmed

- **New: `SplitFaces(part, faces, by)`**, and the same for a sheet: divides the faces given, and nothing else, by curves
  lying on them or by the faces of another shape where they meet as they stand (they aren't extended). The volume and
  the shape stay, and every piece keeps its face's tags. A curve that ends inside a face, joins its outline to a hole,
  or passes over it without lying on it is refused (`modeling.not-split`), never left out. A given face left whole while
  another is divided has the warning `modeling.face-not-split`.
- **New: `ExtendSheet(sheet, edge, distance)`** moves a free edge of a sheet out along its face's own surface: a straight
  edge of a plane, an edge round the axis of a cylinder, cone, sphere, torus or revolved surface, one along a cylinder,
  and an end or a side of a surface extruded square to its section. Any other edge is refused
  (`construction.extend-failed`), as is a distance past the end of the surface, with the most there is as `limit`, and
  one that would make the sheet meet itself.
- **New: `UntrimFace(sheet, face)`** fills a face's holes along its own surface, all of them or those with an edge given,
  and `UntrimFace(face)` does so on a copy of a face, a solid's as well. Refused (`construction.untrim-failed`) where
  there is no hole, or another face uses the hole's edge, stands in it or touches what would fill it.
- **Where a round surface's seam lies makes no difference** to what is split or filled, but for the limits below.
- **Limits, each refused with a message** (kernel decisions 4132 to 4136): splitting a round face so that a piece winds
  more than once about it (two helices round a tube); a ring through a sphere's pole that runs along the seam there; a
  crossing that all but touches itself (on a part of size 10, within about 1e-2); filling a hole that a seam crosses more
  than once, or a torus's over both its seams; splitting a loft that closes on itself without being periodic, solids of one
  part that share a face, a sheet extended by 5e8 or more, and faces of which part of the crossing isn't found.
- **`Draft` refuses all the pieces of a split face together**, or whole faces beside a split one (`modeling.draft-failed`):
  draft first, and split after. One piece alone, as one side of a parting line, drafts as it should.
- **Limits that aren't refused:** one body that crosses a plane or round face in several places can lose a cut thousands of times
  smaller than the face (a body that cuts nothing of a face it crosses has the warning `modeling.face-not-split`, but not for some very small cuts: up to about 0.00002 across were lost without a word in tests, and up to 0.0012 where only a corner or tip of a body pokes into a round face, growing with the part; the largest found, not bounds); and `limit` can be too long, by the
  distance between them, where a revolved curve meets its axis twice within about a thousandth of its size.

#### Added: fillets past tight corners

- **`ModelFilletOptions.TightCorners`**: with `TightCorners.Collapse` (of `Kerf.Fillets`), `Fillet` rounds the edges about a flat
  face by more than the radius of the upright rounds between its walls: a box's top, a pocket's floor. The corner's round is
  used up, and those of the walls beside it are carried on until they meet. By default it's refused as before, and the message
  says that the option may build it, where the walls and corners are what it needs.
- `FindMaximumFilletRadius` takes no options and answers for the default: the corner's radius.

#### Added: fillets of varying radius, and a radius for each edge

- **`Fillet(part, edges, law)`** rounds edges by a `Kerf.Fillets.RadiusLaw`: `Linear(2, 5)`, `Linear(4, 0)` (closing to the corner),
  `Smooth`, `Spline`, `TaperToFit(3)` and `ChordWidth(4)`, along each edge's whole chain of tangent edges.
- **`Fillet(part, [new EdgeFillet(a, 2), new EdgeFillet(b, 3)])`** gives each edge its own radius in one call, or its own law
  (`EdgeFillet.Along(edge, law)`). `part.Fillet(…)` has both forms.
- **Their results say how sure they are:** `Assurance` reads `Measured`, with a `FaceFigure` for each round's faces against
  the new `FigureReference.RollingBall`, the surface the ball sweeps. That goes with what is asked: a law, an end radius, or
  radii that differ between the edges are measured; edges all given the one constant radius are the fillet
  `Fillet(part, edges, radius)` makes, and stated as that is.
- A fillet made by `EdgeFillet.Along` whose `Radius` or `EndRadius` was then set by `with` throws an `ArgumentException`.

#### Changed: a closed `Spline` is even all round

- **Results change: a closed `Spline` through points is the same curve whichever point comes first** (kernel decision
  3775), its bend running on over the first point as over the others. It used to break there: through 5 even points on a
  circle of 12 it strayed 0.57 beside the first point and 0.11 opposite; now 0.113 everywhere.
- **What moves:** every `Spline` made with `periodic: true`, what is made from one, and `Curve.Join` of splines joined
  smooth all the way round. Few points move most: 12 round a circle of 12 by 0.037, 5 by 0.68, 3 by 3.9. Areas and
  lengths change with them (5 round: area 1.3% less, 447.9 where the circle has 452.4). With a tangent given and no
  `Weight`, the weight is now 1, so those move too, and the direction is taken however near the points beside it lie. A curve through few points far apart can bend tighter at
  the first than it did, and a sweep along it be refused as too tight. A selector or a stored figure that depended on the
  old shape needs checking.
- **Unchanged:** open splines, `BSpline`, constrained sketches, `Airfoil` and the kernel's `BSplineCurve3D.Interpolate`.
  *Upgrading:* to keep the old curve, make it with the kernel's: `new Curve(ShapeFactory.FromCurve(
  BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true, Tolerance = 1e-6 }).Value).Value)`.
  With tangents, add `ScaleTangents = false` and `Tangents`, one a point: its direction as a unit vector times its `Weight`,
  or `default` where it has none. A tangent that had no weight takes the old curve's speed there, which 0.13 gives as
  `edge.AsCurve().Derivative(t, 1).Magnitude`, `t` being the distance along the chords to the point.
  For `Curve.Join` of splines smooth all round, give every spline the old curve's direction at both its ends, beside the
  conditions and weights it has: `point.With(new SplineTangent.Along(d))`, `d` being what 0.13 gives as `TangentAt(0)` of the edge
  that starts there. That holds for one spline or several (2,388 random joins of one to six came back within 4e-13). Two
  splines of two points each, with no tangent given, have no old curve to give: 0.13 threw.
- **New refusals:** a plane or face asked to hold the tangent where the curve stops and turns straight back
  (`modeling.spline-tangent-undefined`), the same between splines joined smooth all round (`modeling.join-not-smooth`), and
  points too far apart to measure (`modeling.spline-failed`).

#### Changed: operations on parts placed far from the origin

- **Parts drawn near the origin and placed far from it are now worked on near it** (kernel decisions 3854 to 3859):
  `Add`, `Subtract`, `Intersect`, `Split`, `Clean`, `Offset`, `Hollow`, `OffsetFaces`, `Extrude`, `Revolve`, `Rib`, `Web`,
  `Chamfer` and `Fillet` (each edge's own radius and radius laws included), where the parts together are further than 1,024 times their size from the origin. Of
  980 operations tried on parts placed 100 m to 100 km off, 9 were refused and 160 gave another count of edges or faces, or a
  vertex elsewhere, than the same operation near the origin, nearly all of them edges left in two (their volumes were
  right); now none of the 980 is refused and 2 differ, by vertices on an edge. What is refused near the origin is refused far off too (a 3D chamfer may not be: decision 3829),
  and parts just nearer than that (40 mm across at 2 km, say) work as before, edges left in two included.
  Faces and edges left alone are the same ones, and tags, history, warnings and assurance are as they were; points in
  messages are the world's. Nothing changes nearer the origin, nor for a part whose own geometry was drawn far off.
- **A result's placement is as before**: `Placement`, `Position`, scaling, turning and placing again give what they gave, for the
  result and for its solids, faces, edges and vertices (kernel decision 3860).
- **Upgrade note:** `edge.TryGetLocalCurve` gives a curve and the placement that takes it to where the edge is. Of an edge made far off
  that placement may now be other than the identity, so code that left it out has to apply it. `TryGetCurve`, `TryGetSurface` and
  `ToSurface` give the world's coordinates, as ever: apply nothing to them.

#### Changed: an extrusion up to a target that covers only part of the profile

- **`Extrude(profile, Until, target)` refuses a target that covers only part of the profile** (4033), with
  `modeling.extent-not-reached`. It used to return the uncovered part run on past the target, with no message. The new
  `ModelExtrudeOptions.ExtendTarget` ends the extrusion on the face reached carried on past its edges (planes, cylinders, cones and
  spheres; of a round one, the side that is met). A body in front of the face that stops the rest now stops what is over it.
- `Extrude` up to a target with a `Taper` on a side that ends there is an argument error (4034); the taper was ignored (issue 270).
- An extrusion up to a target whose cleaning would make it invalid is kept uncleaned, with `modeling.not-cleaned` (4041).
- An extrusion or a revolution both ways, or with a second amount or angle, that ends at a target has the profile's tag on both end
  faces (4045). It was lost, or on one of them.
- New warning `modeling.extent-sampled` (4046): the target has a free-form face that may have an undercut, looked for only by samples.

#### Changed: a kernel `EdgeFillet` with two radii is linear between them

- It followed an S-shaped curve though it was documented as linear. Kerf.Modeling had no two-radius fillet; a caller of the kernel's
  sees such fillets change between their ends. `RadiusLaw.Smooth(r1, r2)` is an S-curve, level at both ends; the exact old
  law is the cubic `RadiusLaw.Spline` in the kernel's changelog.
- Two radii round a closed chain of tangent edges, or a varying radius on one edge of a chain with a constant radius on
  another, are refused (`fillet.law-not-closed`, `fillet.conflicting-radii`): the radius runs along the whole chain.

#### Fixed: a fillet or chamfer of a round edge that ends at a flat or a keyway

- **The round edge of a shaft with a flat, or of a bore with a keyway, is now blended all the way** (kernel decision 3751). Where the size reached the depth of
  that cut, the blend left the arc in a straight line and left material: 1.4 % too little was taken on a shaft of radius 10 with a flat 1 deep, chamfered 1.5,
  and 55 % too little with six such flats. OCCT does the same. It is now what blending the edge before making the cut gives, and larger sizes that failed build too.
- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; kernel decision 3750), where that can't be done, as at a wall that an arc meets at a slant or a rib on the flat:
  the result is as before, and leaves material. A smaller size, or blending the edge before adding the wall, gives the right shape.
- **The largest size `FindMaximumFilletRadius` and `FindMaximumChamferDistance` find on such an edge has changed**: up to where the end face or the wall is used
  up, 10.000 for 1.900 on a shaft of radius 10 with a flat 1 deep, and 11.993 for 3.076 for a chamfer of a bore of radius 4.2 with a keyway 2.8 deep. At a wall it
  is the largest that comes out right, and so can be less than before.

#### Fixed: arguments at or past their limits made wrong shapes, with nothing said

- **Upgrade note: a tapered `Helix` changes.** Its pitch is now measured along the axis, as its height is, so it turns
  height / pitch times whatever the cone; it was measured along the slope, and at a cone angle of 60° it turned twice as
  often. To keep a helix as it was, give the pitch times the cosine of the cone angle. A cone that narrows to its tip
  before the height is refused, with the most that fits; it ran on past the tip (issues 261 and 263; decision 3753).
- **Upgrade note: angles.** 0° and more than a full turn are refused wherever an angle is swept: `Revolve`, `CenterArc`,
  `EllipticalCenterArc`, `EllipticalStartArc`, `TangentRadiusArc` and `Circle`, as `Cylinder` always did. 361° made 1°, a
  `CenterArc` of 0° a whole circle, and `Revolve` took 720° for one turn. A full turn with a hair of rounding on it is the
  full turn. `HyperbolicCenterArc` of 0°, which was infinitely long, is refused too (issue 258; decision 3752).
- **Fixed: `SlotCurve` round a closed curve** is a ring. It was filled in (issue 257; decision 3755).
- **Fixed: `Superellipse` of a high order** follows its curve: at order 100 its area was half what it should be. Past the
  order where the spline through the points asked for strays by 1% (about 5, with 16 points) points are added until it is
  within 0.001%; below that nothing changes. Fewer than 2 points are refused (issue 259; decision 3757).
- **Fixed: `CounterBoreHole` and `CounterSinkHole`** refuse a head no wider than the hole, and a counterbore as deep, as
  `CutCounterBoreHole` and `CutCounterSinkHole` do (issue 260; decision 3754).
- **A countersink deeper than its hole is cut off at the hole's depth**, by `CounterSinkHole`, which let its tip poke out
  below, and `CutCounterSinkHole`, which refused it (decision 3754).
- **Fixed: `PolarLine`** by its run at 90°, or its rise at 0°, is refused; it was 1.6e17 long (issue 262; decision 3756).
- **Fixed: `ConstrainedLines`** gives the tangent at the point where two curves touch, and none across two that cross by a
  hair (issue 264; decisions 3759 and 3767).
- **Made at the limit:** `RectangleRounded` with a radius of half its side (round ends, or a circle), and `Extrude`
  tapered to a point (a pyramid, a cone) (issue 265; decision 3758).
- **Refusals that say why** (issues 265 and 270; decision 3761): slots too short or of no width, a `Polygon` in one line
  or whose sides cross, a `TangentArc` that is a line, a `RadiusArc` or `SagittaArc` whose ends are one point, a `Wedge`
  with its top turned over, a `Cone` of no radius, a `Revolve` across its axis, an `Offset` that leaves nothing, a `Draft` too steep (with the
  most it can be), a face moved in as far as the part is deep, and a `BSpline`'s knots that aren't numbers (it was made,
  its length NaN) or aren't as many as it needs.
- **Refused, where a wrong shape was made with nothing said** (found by going through every argument; decision 3768): a
  taper or draft (`Extrude` on either side, `Draft`, `DraftPrism`) of 90° or more (180° came out straight, 185° as 5°), a `Trapezoid`'s angle outside 0° to 180° or its
  height not above 0, a `RegularPolygon` or `Superellipse` of a negative size, arcs of a radius of 0 or infinity, a
  `Bezier` or `BSpline` through a point that isn't a number, pattern placements spaced by one, an `Airfoil` of 2 points.
- **`Text` on a path:** a `PositionOnPath` outside 0 to 1 is refused, and letters past an end of the path are a warning,
  `modeling.text-failed` (issue 270; decision 3762).
- **Drawings:** `DrawingOptions.IncludeSeams = false` leaves out the seams; SVG circles and arcs near a half turn are read
  back where they are; `CheckVisibility` passes a drawing whose covered lines lie on visible ones (issues 268 and 270;
  kernel decisions 3763 to 3765).

#### Fixed: sketches made from curves, and wrappers, say how sure they are

- **Fixed: everything made from a drawn sketch read `Unverified`** (kernel decision 3769): `FindRegions` and `FillOutline`
  stated nothing. A flat face whose edges are lines and arcs lying on the curves given and meeting to rounding is now
  `Exact`, and an extrusion of it too. Anything less stays `Unverified` and its `Reason` says why: edges that only nearly
  meet, splines, a tolerance above the default, a curve off the plane, a curve so near an edge that it was taken as it. Gaps of
  more than 1e-9 in all, along a side or at a corner, never read `Exact`; smaller ones may, far from the origin or beside
  a wide arc (from 1e-13 on a sketch 10 long).
  `Verify()` then reads `Proved` where the edges are pieces of the curves given and it proves them.
- **Fixed: a wrapper lost the class** (3770). `new Part(part.Solids())`, `new Sketch(sketch.Faces())`, `new Curve(…)` and
  `new Assembly(parts)` are as sure as the least sure of the objects their shapes came from, where the list still says
  (a selection, or selections joined with `AddRange`). A shape picked out of its list, or from elsewhere, stays
  `Unverified`.
- **`Verify()` says what is missing** (3771): where something the shape was made from holds its class down, the `Reason`
  ends with "no surer than what it was made from" and that input's reason.
- **Class changes only:** no geometry changes. With `AssuranceOptions.Require`, results refused before may now pass.

#### Fixed: a vertex's `Position`, overlapping parts beside a warning, a closed curve's corner

- **Breaking: `Position` on a vertex is the vertex's own point** (3772), as `Center()` gives it. It was the origin of the
  shape's placement, the same for all eight corners of a box. Every other shape's `Position` is unchanged.
  *Upgrading:* code that wants the old value asks `vertex.Placement.Origin`. `WithPosition` still replaces that origin.
  `ShowTopology(showCenter: false)` of a vertex shows its point.
- **Breaking: `Assembly.FindIntersectingChildren` returns an `IntersectingChildren`** (3773) with `Intersect`, `Shapes`,
  `Volume` and `Warnings`. A pair whose check warned (a loose input, a common made again) threw the warning as a
  failure, so the assembly got no answer; now it answers, with the warnings beside it, each naming its pair. A check that
  fails still throws. *Upgrading:* **read `.Warnings`**: a caller who deconstructs the answer, or stores it in a tuple, no longer
  hears of them at all. `var (intersect, shapes, volume) = …`, `.Intersect`, `.Shapes`, `.Volume` and a tuple of the old
  type compile as before; `.Item1` to `.Item3` of the answer itself don't. Recompile.
- **New: the one corner of a single closed curve can be filleted** (3774; 2D `Fillet`, on a face, a sketch or a curve): a
  drop or a leaf drawn as one spline. It was refused, asking for the outline to be cut in two. What comes back is the
  curve, trimmed, and the arc. Chamfering such a corner is still refused.
- **Results change: some 2D fillets between two edges, one or both free-form, differ or are refused** (3776). The arc nearest
  the corner was taken, and beside a curve that comes back past its corner that could be a wrong one, valid and without a
  word: two cusps in place of the corner, an arc of more than half a turn (at worst the outline inside out), or one that cut
  through a bend of what it removed. The arc now runs on from both edges, goes no more than half round and has nothing it cuts
  away inside its circle; of several such, the one that cuts least away, though where the nearest is one of them it stays. Where
  there is none the radius is refused with `modeling.fillet-failed`, saying why; but where one edge is free-form and no circle of
  the radius is found touching both, it is refused with `modeling.no-solution` ("Unable to find a tangent arc"), as before. An
  arc that fits is sometimes not found, and the radius then refused. Those that were right are the same, and of
  3,543 random corners between lines and arcs all but one, between two wide arcs.
- **Fixed: `FindRegions` threw on a line shorter than the tolerance** (a box of 5e-8, say). It is left out, with the warning
  `modeling.curves-enclose-nothing`.

#### Fixed: a hollow of two overlapping bosses came out valid and wrong

- **`Hollow` and `Offset` refuse a result with an edge that really lies off a face it bounds**, and say how far and where (`kerf.invalid-result`;
  kernel decision 3777). Two bosses of radius 10, 15 apart on a block, hollowed by 4.9 with `JoinKind.Intersection` and the bottom open, gave
  148,136.25 where 141,290.22 is right, with only the warning `kerf.tolerance-grown`. 0.13.1 refused it.
- **Results change: an offset of a solid or sheet with a sharp corner where a face meets itself, at a closed curve's seam, is refused where no join was made
  there**; 0.13.1 gave a solid without the join. The error says where the corner is. Draw the closed curve as two edges that meet at the corner.

#### Fixed: a wire sunk into a ring, or through it, wasn't joined to it (issues 207 and 224)

- **Fixed: `Add` of a curved round wire sunk part way into a `Torus` could give two solids and the sum of the volumes**, valid
  and with nothing said, and `Subtract` could take nothing off (kernel decision 3778). Both are now right.
- **Fixed: a straight wire through a `Torus` could be left out of the union, or its hole not cut**, where the ring's seam runs
  through the crossing; and with a second wire that was joined, nothing was said (kernel decisions 3778, 3781 and 3782).
- **A union, cut or split whose faces cross but aren't divided there now fails** (`boolean.section-edge-lost`; kernel
  decision 3779), where it could be returned as good before. If one of yours does, its earlier result was most likely
  wrong: compare its volume with what you expect, then see the upgrade note in the kernel's changelog: move one part
  a little where the message says the faces cross, or heal a loosely toleranced import first.
- **A Boolean can carry a new warning, `boolean.section-edge-undecided`**, where what may be missing is too thin to tell.

#### Fixed: a chamfer cut past the end of its edge into the wall the edge ends at

- **Fixed: `Chamfer` stops at its picked edge's end** (kernel decision 3783). Where the edge ran out from an upright at a
  slope, or the upright leaned out over it, the chamfer went on into the upright, valid and without a warning; a concave
  edge's fill ran on in the same way. It now ends in the plane of the upright's side.
  Between two walls it stops at the one the edge runs into most squarely, and between two as square to it, at the one the cut meets.
- **New warning, `fillet.past-edge-end`:** where the chamfer still runs on past a wall its edge ends at, `Chamfer` says so.
- **A chamfer wider than the side of the post its edge ends at goes on to the post's next side** (kernel decision 3790), as in
  0.13.1, or to the end of the face where the post stands over it. Where it is wider than the whole post it stops in the plane of the first side, and `fillet.past-edge-end` says so.
- **Upgrade note: chamfers whose edge ends at a wall can come out smaller** (a slab with cut corners under an upright:
  32607.95 before, 32608.370 now). Chamfers that don't end at a wall are the same, and some that were refused now build.
  Fillets are not changed.
- **Fixed: a small chamfer at a round boss's foot could run on past the foot's end, along a step that begins there, with
  no warning** (decision 3786). It now ends at the boss's end where the boss is flush with the bar's, and warns
  (`fillet.past-edge-end`) where it can't be ended there. The same edge in a pocket of that shape, cut past its end
  at every size, warns too. The same check, and so the same warning, holds for fillets.
- **Fixed: a chamfer or fillet at the foot of a boss that stands on a floor and hangs over its end could run on past the
  foot's end over a step, with no warning**, where the boss's underside is level with the floor (decision 3788). It warns now.
- **Fixed: a fillet at the foot of a boss flush with a bar's end, by a step that begins there, ran on over the step**, with a
  warning (decision 3791); 0.13.1 was right. It ends where the boss does again. A chamfer of such a foot is made faster too.
- **A chamfer at a post with rounded corners is made as at one with sharp corners** (kernel decision 3792). Where the post's side leans over the edge by less than 45
  degrees, the new rule for narrow faces refused it with `fillet.too-large`; 0.13.1 built it right.
- **`fillet.past-edge-end` is no longer given where a blend ends at one face after another at its edge's end, each line of it at just one** (kernel decision 3793), as
  at an edge that ends at a short side with a steeper one behind it. The blends are as they were.
- **New warning: a fillet or chamfer whose end cuts into the part says so** (`fillet.past-edge-end`, decision 3789), as at the
  foot of a round boss that comes to a leaning side at a tangent. The shape is as before, and is wrong at that end.
- **New warning: a fillet at the foot of a round boss flush with a bar's end says so where it runs on over a step beside it** (`fillet.past-edge-end`, kernel decision 3794), where
  the step's side turns away from the foot. The shape is as before, and has too much at that end.

#### Fixed: points that classified on the wrong side of a solid

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, by a surface of revolution (kernel
  decision 3803), a loose edge (3804) or an edge just behind the point (3805). Booleans on such parts could be refused or wrong.

#### Fixed: points by an offset wall that classified on the wrong side of a solid

- **Fixed: `IsInside` and `ClassifyPoint` could give the wrong side, with no diagnostic, near the edge of a hollow's inner wall** where the wall is the offset of a revolved or extruded
  curve or of a B-spline surface (a hollowed vase or loft, a thickened sheet; kernel decisions 3807 to 3810).

#### Fixed: a round lost on a part placed far from the origin

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (kernel decision 3824). They are built now. New since 0.13.1, which refused these.
- **Fillets that failed only because the part is far from the origin now build** (kernel decision 3825), as at the feet of square bosses and round the
  mouths of pockets. A fillet that can't be built there takes two to four times as long to fail.
- **Fixed: a fillet or a Boolean could run for minutes or longer where two curved edges lie side by side just past the tolerance**, about 3e-7 apart, and
  couldn't be cancelled (kernel decision 3826), as where a round leaves 3e-7 of a tube's wall. 0.13.1 did too.
- **A 3D chamfer that can't be built near the origin, for a part placed far from it, is tried once more where the part is** (kernel decision 3829), as
  at the round end of a loft from a rectangle to a circle, some of which 0.13.1 made. Such a chamfer that can't be built in either place takes about twice as long to fail (up to 3.4
  times, measured with `ChamferMode.RollingBall`), and one made at the second try takes as long as the failed first one and more: seconds, or minutes for some lofts.
- **Some chamfers that took minutes to be refused now stop at their work limit** (kernel decision 3830), with `fillet.work-limit-reached` among the diagnostics: those where the
  fuse of the chamfer's faces has two edges side by side at their tolerance, as at the round end of some lofts. `ChamferOptions.WorkLimitScale` raises the limit.

#### Fixed: parts far from the origin

- **Fixed, for parts far from the origin** (kernel decisions 3831 to 3838): parts made by `Add` and `Subtract` of parts
  placed 100 m off and more mesh again; a part's principal moments and `Bounds` are right however far off it was drawn;
  `IsValid` doesn't refuse a sound part placed kilometres off; and `ExportStep` keeps every digit of its coordinates.
- **New warning, `exchange.precision-lost`:** `ExportStl` and `ExportThreeMf` say when a part is so far off, or its
  pieces so far apart, that the format's seven digits move its mesh by more than the deflection. Write it near the origin, or
  as STEP. `ExportGltf` writes such a part, or each of its solids, near its node's own origin, and warns only of a solid too
  long for its deflection.
- **The guide** says how `placement * frame` differs from moving a frame with a part (`frame.Transformed(placement.Transform)`),
  and that a viewer's buffers are in single precision: triangulate a far part without its placement.

#### Fixed: fillet corners that were quietly the wrong shape

- **Fixed: `Fillet` of two edges that meet at a corner could fill the corner with a patch instead of the round** (kernel
  decisions 3839 to 3846). The solid was valid, and nothing said so. It happened with an edge longer than about 30 to
  50 radii ending under a curved top, with unequal radii under a cylinder, and on fitted surfaces with creases. A block 10 wide and 50 deep under a
  curved top, with a top edge and the upright edge at its end rounded by 1, lost 3.827 mm³ where 3.949 is right.
- **Fixed: some of these were refused** ("Not closed", "Bad orientation") where the two rounds touch the third edge
  nearly, but not quite, at one point. `Chamfer` had the same fault. A looser
  `ModelFilletOptions.Tolerance` could turn such a refusal into a quietly wrong corner; it no longer does.
- **Results change:** a part with such a corner has one face fewer than before and a slightly different volume. If you
  have rounded curved-top parts with an earlier version, build them again.
- **Fixed: `Chamfer` of two edges by small, different distances could be wrong at the corner**, by the order of the edges: with
  0.0014 and 0.0018 on a cube, by a fifth of the smaller.
- **A corner that still can't be made right is refused**: at a corner of three edges, all convex or all concave, the end of a
  fillet or of two is checked against the rolling ball, also where the radius changes. Corners between a convex and a concave
  edge, and corners of more than three edges, aren't checked.

#### Fixed: `Sweep` could run out of memory checking its result

- **Fixed: `Sweep` round rounded corners could take gigabytes or never come back** where a long flat side of it lay beside a small
  corner (kernel decision 3847): a thin gutter round a gentle bend, or a rectangle with one side close to the path. The
  check of the result now takes little memory whatever the sizes, and is faster on most sweeps. `Loft` uses the same check.
- **Every other answer is the same.** A shape too crowded for the check to finish is now refused, saying so, never passed as
  sound (kernel decision 3849).

#### Fixed: `Fillet` beside another fillet it overlaps

- **Changed: the fillets at the feet of two bosses that overlap are always the two joined, with a crease between them**, whichever you make first and in one
  call or two (kernel decision 3850). With the larger first the smaller could run on up it instead, and the part could change from one to the other
  as you moved a boss. The same goes for the rims of two holes.
- **Fixed: such a fillet could count what the two share twice**, valid and without a word (kernel decision 3851). It now gives the right
  part or fails with `modeling.fillet-failed`, whose message says that the two overlap and couldn't be joined. That is mostly where they only just
  overlap: a radius a tenth larger often joins, and one a tenth smaller is often clear.
- **The fillets of bosses or holes that overlap can be made in one call**, round, square or slots; they had to be made one after the other.
- The guide says which part to expect.

#### Fixed: a fillet or chamfer could delete or cut what stands past its edge's end

- `Fillet` or `Chamfer` took a lug, tab or plate at the end of the edge, flush with a face beside it or on a rounded corner, without a word. Taken
  whole, it now fails with `modeling.fillet-failed` or `modeling.chamfer-failed` (the kernel's `fillet.reaches-feature`). Taken in part, it builds as
  before with the warning `fillet.past-edge-end` (kernel decision 3867).
- The same warning now comes with a fillet or chamfer deeper than a step past the edge's end, which goes on over the step. The result is as before.
- A gusset whose slope starts at the edge's own end gives the warning where it's narrower than the blend. A wider one counts as a slanted end, and the blend goes
  through it with no warning (kernel decision 3870).

#### Fixed: a false warning on the rim of a shaft with a keyway

- A fillet or chamfer of a rim with a keyway across it warned `fillet.past-edge-end`, though the result was right: near the keyway's full depth where its floor
  is flat, and from less than half of it where it is round. It says nothing now (kernel decision 3883).
- Such a chamfer that is too large was refused with a limit that was too small: 1.604, where 1.89 builds right. It is still refused, now without a limit.

#### Fixed: hollows refused that can be made, and rooms lost with nothing said

- **`Hollow` makes more parts with openings** (kernel decisions 3884 and 3885): open at a step's riser, at a wall of a pocket or of a hole, at the side of a rib, round bosses, at two sides that meet, and parts read from STEP whose faces are rational splines. They were refused.
- **Results change: a hollow or offset with one of its rooms filled in, or an opening left shut, is made right or refused** (kernel decisions 4088 and 4089), and the error says where. Where Kerf couldn't check whether a small gap was filled in, the result comes with the warning `offset.unverified`, which says why.
- **Results change: a hollow that falls into separate solids is given, with a warning** (kernel decision 3889), for a wall inwards; outwards it is still refused. A block open round its blind pocket is its walls and, apart from them, the pocket's lining. All the solids are in the one result, and the warning `offset.not-connected-shell` gives their number as its value `solids`, over all of the part's solids where it had several. It was refused before.
- **A hollow or offset still refused says why first**: the kernel's own reason comes ahead of the advice to try another join.
- **A mitred hollow of a part with a low step is made** (kernel decision 3886). It was refused as too thick there.
- **Results change: a hollow with wall left beneath an opened flat face, beside something lower than the wall or slanting towards the opening, is refused** (kernel decision 3890), and the error says where and that a thinner wall may work. **A fault inside the kernel's engine is no longer given as the reason**; it is among the diagnostics.
- **A hollow round is no longer given as the limit of a hollow that couldn't be made.** Such a refusal had the code `offset.too-large` and gave the round's radius as the most that fits, which was wrong: the wall of a bore grows from its centre. It is now `modeling.offset-failed`, with the kernel's own error among the diagnostics. A round that stands out is still named with its limit.

#### Fixed: `ModelHistory` called edges and vertices removed that were still there

- **Fixed: `ModelHistory` after `Draft`, `Fillet`, `Chamfer` and `Offset` of solids** (kernel decisions 3894 to 3896).
  A draft lost 626 of 2,719 edges over 300 random parts, though every one was in the result; a fillet or chamfer lost 224
  of 10,729; an offset could tie a vertex to one far away. A tapered extrusion's record is now complete too: 43 of the
  same parts had none.
- **Fixed: what the kernel says nothing of is no longer called removed** (kernel decision 3897). `IsRemoved` is false for
  it, `Modified` is empty, and it isn't in the result: its fate is unknown.
- **Fixed: a solid's round `Offset` loses no edge or corner its faces still meet in.** `Offset(box, -1)` called all 12
  edges and 8 corners removed; each now has its image, and `EdgesMadeBy` credits it to its maker. An offset face, edge or
  corner's source is now also `IsRemoved`, as after `Draft` and `OffsetFaces`, so records merged across an offset name only what
  is there.
- **Fixed: an offset that was repaired named faces, edges and corners the repair had replaced**, which aren't in the result.
- **Results change:** where two edges lie between the same two faces, or an edge has other neighbours than before (a chamfer
  beside it was swallowed), a round offset can't tell which is which. `EdgesMadeBy`
  and `VerticesMadeBy` then fail with `modeling.made-by-unknown`, as they did not before: the answers they gave left those
  edges out. `FacesMadeBy` answers as before.
- **Changed: one sub-shape of unknown fate no longer hides every maker.** Only what the record names nowhere, of the same kind,
  is unknown.
- **Edges and vertices derived through a sketch's or curve's fillet are now told**, where `EdgesDerivedFrom` and
  `VerticesDerivedFrom` failed with `modeling.derivation-unrecorded`.
- **Fixed: `Merge` with the record of a fillet, chamfer, offset or draft forgot that a shape was removed** if it had also
  generated something, in either step. It now says both. Merging a Boolean's record is unchanged (kernel decision 3894).
- **Fixed: `Merge` called a shape removed when only what it had made was gone.** Filling a hollowed box's cavity again "removed" the
  box's untouched bottom.
- **Documented: "unknown" as a state of `ModelHistory`.**
- **Fixed: `Draft` failed with "An empty Shape has no center"** where the face that couldn't be drafted wasn't one of
  those given. It now says what failed.
- **Shapes, labels, colours, tags and exported files are unchanged.**

#### Fixed: hollows that were still wrong with nothing said

- **`Hollow` keeps every room** (kernel decision 3900): where a neck thinner than two walls, or a dip, parts the room in two,
  one was filled in. Two boxes joined by a bar, hollowed by 2.5, gave 12945 for 9570.
- **Overlapping bosses, rods with a flat, and flat-sided parts open at a side are hollowed right** with the intersection join
  (kernel decisions 3898, 3899 and 3901; GitHub issue 180).
- **Results change: some hollows that came out wrong are refused** (kernel decisions 3901 to 3905), and the error says where.
- **A hollow or offset whose repair is found wrong says how** (kernel decision 3901), not only that what was made isn't valid.
- **`Hollow` refuses a closed wall that came out inside out**, with a negative volume or more than the solid's (kernel decision 3906).

#### Fixed: subtracting or intersecting a ball could run for days

- **Fixed: `Subtract` and `Intersect` with a `Sphere` whose pole comes near the other shape's side could run for days, and
  `Cancellation.Within` didn't stop them** (issue 247; kernel decisions 3907 to 3910). The issue's cut and common now
  come out right, in seconds, with the warning `boolean.retried-with-spheres-turned`. A time limit stops them on time.
- **A result made after an attempt was stopped so is proved right or refused**, and one given has the warning
  `boolean.curve-ran-away` (kernel decision 3911).
- **Results change:** some Booleans with small tools at a seam or a pole that were refused are now made (133 of 508
  refused among 24,000 random ones).

#### Fixed: lofted cones and cylinders can have their faces moved, and be hollowed with a branch or a bore

- **Fixed: a post made by `Loft` of two circles was refused by `OffsetFaces`, and by `Offset` with openings once a branch
  or a bore was on it** (issue 226; decisions 3914 and 3915), where the same post from `Cone` was not. New in 0.13.0,
  which makes such a loft one exact cone or cylinder. Both now give the same volumes: 18 and 14 over 60 with a branch of
  6, hollowed by 1.5 from the foot, 10087.485; its top up by 1, 49119.015; its side out by 0.5, 51576.147. The same goes
  for lofts of several circles on one axis, `Straight` lofts, and such lofts read back from STEP.
- **Known differences, not new** (decision 3915): a loft to a point is still made of B-spline faces, and moving its faces
  is refused; so is moving some faces of a smooth loft of polygons or rounded rectangles, where a `Straight` loft of the
  same sections works.
- **Fixed: a post of cones that meet at a slight angle, under 5.7°, is hollowed and offset exactly**, by `Revolve`, `Cone` and
  `Cylinder` as by `Loft` (issue 249; kernel decision 3917). Many were refused, or built with a grown tolerance.
- **Fixed: `Draft` of one side of a loft with rounded corners could be wrong, and said nothing** (kernel decision 3918): 73583.674
  for 72829.462. It now takes the corners along, as an extrusion's does (66551.404). Where a file's edges aren't marked smooth it is
  refused with `modeling.draft-failed`, saying that the corners weren't drafted with it.
- **Upgrade note: `Loft` and `SurfaceLoft` mark their edges smooth where two faces run on into each other** (kernel decision
  3919), as extrusions, `Sweeps.Loft` and STEP files do. Shapes, meshes, fillets and offsets are the same. What changes:
  - `Draft` of one side takes the faces it runs smoothly into along: a slot's round end, drafted outwards by 2°, was drafted
    alone (17893.210) and now takes the rest of the ring (19130.515).
  - A side that several sections cut into flat bands is one side: `Draft` of any band, or of all, tilts the whole column, with any
    number of sections (kernel decision 3920). With four square sections the top band could be drafted alone about its own foot
    (77508.571). To draft one band alone, loft it as a solid of its own, draft that, and `Add` it to the rest.
  - Drawings give those edges as `LineKind.Smooth`, or `Seam` between two pieces of one surface, where they gave `Sharp`. A
    drawing that shows only `Sharp` edges and outlines no longer shows the eight uprights of a rounded prism.
  - Whatever selects or skips marked edges, as fillets and offsets do in choosing where to go on, may choose differently. None did
    in 26 lofts tried.
  - An edge smooth only in part of its length, and a real corner, stay unmarked.

#### Fixed: lofts overlapping themselves at an edge, a corner or a crease built valid

- **Fixed: `Loft` of a shape whose parts press into each other along an edge could build valid** (`construction.loft-folds`;
  kernel decision 3922): where a corner of the sections, the circle between two faces of a ruled loft, or the loft's
  end ring touches another part of the loft, and where a loft closing in a sharp crease crosses itself right beside
  it. These were listed as known misses (overlaps up to 2.9e-2 of the size built). Each is now refused, and the message
  says that the loft passes into another part of itself at an edge, or through itself beside the edge it closes at.
- **Results change:** a few lofts that built are now refused, each with a measured overlap or crossing: 33 of 8,000
  random lofts closing in a crease, 24 of 560 with cornered sections. Lofts of sections with thin walls, notches or
  slits are unchanged (600 tried).
- **Cost:** `Loft` takes 1.04 to 1.38 times as long (round sections under 1.1), up to 1.6 times for the kinds fixed.
  `Sweep` is unchanged, and is not checked this way.
- **Known misses, not new** (kernel decision 3922): a flat end of a loft pressed onto a flat side of the same loft can
  still build valid up to 1.0e-3 deep on a loft 16 long (3.2e-3 before), and a loft to a point can push its tip into
  its own side by up to 1.8e-3 at size 16.5. Leave such ends more room than that.
- **The message beside a crease** says to open the angle or use fewer sections; more sections make it worse.

#### Fixed: face moves and drafts that were refused

- **Fixed: `OffsetFaces` and `Draft` refused moves in which the part gains or loses a face, an edge or a corner**: past a notch or a
  hole, off a corner shared with a face in the same plane, or one piece of a split face (kernel decisions 3923 and 3924).
- **A side drafted past the far edge is now built**: a box's side leant so far that it comes to the opposite side below the top gives
  a wedge, and the top is gone (kernel decision 3924). It was refused (`modeling.draft-failed`).
- **`Draft` takes a free-form side** where the faces given are the whole of an outline extruded along the pull: a boss, a pocket or a
  whole part (decision 3925). Give it every face of the outline; a part of one is refused as before.
- **`Draft` no longer gives a part that passes through itself** where a face is drafted in through a hole that isn't beside it: it's
  made right, or refused (kernel decision 3924).
- **A drafted outline keeps its top's and floor's tags**, and walls moved as one each keep their own (kernel decision 3928). A whole
  outline that can't be drafted says why.
- **Changed: the search for the greatest angle a refused `Draft` allows is limited by counted work**, not by two seconds, so the message is
  the same on a busy machine. Where the limit ends it, the message gives the angles it lies between (kernel decision 3929).
- **Fixed: a wall moved or drafted across the floor of a slot could leave part of the floor standing out of it**, with no warning
  (kernel decision 3931).
- **Moving or drafting faces past other features follows one rule** (kernel decision 3931): what the picked faces don't reach stays as
  it was (a post in a tray when the rim is lowered past its top); a slot or notch beside them goes where they pass its floor; a boss
  that stands out of them stays. Where a feature could go as well as stay, the call fails and says both readings.
- **`OffsetFaces` and `Draft` warn where the result is what was asked for and may not be what was meant** (kernel decision 3931):
  `offset.through-wall` where a face goes right through its own wall and opens the pocket behind it, `offset.cut-level` where the
  faces go past the top of a rib or step that wasn't picked and cut it level. `Draft` also warns with `offset.left-hanging` where a
  face goes in past a step or pad that wasn't picked and leaves it hanging out past the face (kernel decision 3924); pick its
  faces too, or draft less far. And with `offset.face-gone` where the faces beside a drafted one now run over the whole of it.
- **A cone's `Draft` about a neutral plane beyond the cone's apex is refused** (`modeling.draft-failed`; kernel decision 3924): take a
  plane that crosses the cone on the face's own side of the apex.
- **`Draft` of a round side past its point is refused** (`modeling.draft-failed`; kernel decision 3924): a slim pin drafted so far that it
  comes to a point before its end came as two cones touching at the point, with no warning, in 0.13.1 too.
- **`Draft` of all the pieces of a split round face is built** (kernel decision 3931): a rod's or a tube's side divided by `SplitFaces`,
  every piece drafted together, was refused (`modeling.draft-failed`). The pieces are now drafted as one face: the part is the same as
  the whole face drafted, and the split is gone. To keep the pieces, draft first and split after. All the pieces of a flat face together
  are refused as before.

#### Fixed: hollows that were right and were refused

- **`Hollow` outwards of a tray with a shallow valley in its floor, one side of the floor open, is made again** (kernel decision 3933): it was refused
  as too thick. 0.13.1 made it.
- **A mitred `Hollow` of a low step, rib or slot whose riser the wall and the round at its foot just use up is made again** (kernel decision 3935), such as
  a wall of 3 beside a riser of 6 with a round of 3: it was refused as having a face that couldn't be meshed. 0.13.1 made it.
- **`Hollow` and `Offset` inwards of parts whose moved faces leave slivers beside the room are right** (kernel decision 3934): some hollows of slotted
  bars, crossing plates and plates with holes were refused, though 0.13.1 made most of them, and `Offset` counted the slivers in with nothing said.

#### Fixed: fillets at corners of four edges and more

- **Fixed: `Fillet` of two or more edges that meet at a corner of four edges or more, such as a pyramid's tip, filled
  the corner with a smooth patch that wasn't the round** (kernel decisions 3936 to 3948). It was valid, typically 0.12
  of the radius off, and nothing said so. **Every edge rounded by one radius now leaves the ball's skin; anything else
  leaves the mitre:**
  - **The ball's skin,** between flat faces, is pieces of ball and of cylinder of that radius, and a single piece of
    ball where one ball touches all the faces.
  - **The mitre** is what each round would leave alone, in common, whatever their radii and the faces: two edges, more
    but not all of them, or all of them with radii that differ. The order of the edges makes no difference,
    but now and then, where only one order can be built, another leaves the patch and its warning.
- **What can't be built so is built as before, now with the warning `fillet.corner-patched`:** every edge between curved
  faces, and a convex edge with a concave one. The message names the corner and says about how far off the round it is.
- **Two edges at a corner of three that were refused because the corner would be wrong are built** as their mitre where
  that can be proved, such as an upright and a top edge of a hexagonal prism of radius 5 at 4.4. The rest are refused as
  before, now saying which corner, how far off, and what to try.
- **Results change:** a part with such a corner has slightly different volume, and its corner other faces. If you have
  rounded the tips of pyramids, gems or roofs with an earlier version, build them again. Rounds that meet in a mitre
  have one face fewer than before. A selector that picked the corner's patch finds the mitre's edge, or pieces of ball,
  there. If you relied on such a fillet failing to find the largest radius, a larger one can succeed now.
- **Radii that nearly agree:** all the edges of a corner by one radius leave the ball's skin, and by radii that differ,
  however little, the mitre, which is a sharper corner. Radii less than 1e-7 apart, as 0.3 and 0.1 + 0.2, are one.
- **A loft's rim round a re-entrant corner,** as a pocket with walls that lean: such a fillet is built as before, and now
  has the warning where two rounds are mitred at a corner that a rolling ball would turn round.
- Some of these corners that were refused now build. None that was built is refused.
- **Time:** a corner with three rounds or more that end in a mitre takes up to 2.7 times as long as before, and one with
  every edge rounded by radii that differ 3 to 4 times: each round after the first is a Boolean. On an imported part
  with curved faces the second can be 18 times, about a second.

#### Fixed: meshes that strayed from their part or were left open, some without a word

- **Fixed: hollowed lofts are meshed coarsely inside at any deflection, and nothing said so** (issue 149; kernel decision
  3949). The inner wall of a hollowed three-circle loft is 0.11 off at 0.05 and at 0.002 alike, as its edges are loose.
  `Triangulate`, `Tessellate` and the exporters now give `mesh.deflection-exceeded`, with the true distance and the cause.
- **Fixed: turned splines strayed up to 22 times their deflection, and a plain turned cylinder was warned of falsely**
  (issue 178; kernel decisions 3950 and 3951).
- **Fixed: spheres and tori with edges drawn inside their face lost a third or more of their volume when meshed**
  (kernel decision 3953).
- **Fixed: a part with a narrow step was exported open, and nothing said so** (issue 225; kernel decision 3954). A lofted post
  with a cap 0.0081 narrower on top had 43 to 107 open sides in its STL at most deflections. It is closed now. A closed solid
  whose mesh is open all the same gives a new warning, `mesh.open`, from `Triangulate`, `Tessellate` and the exporters.
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; kernel decision 3952).
- **Results change:** faces that strayed have more triangles, at most four times as many and 1,000. Most parts that gave
  `mesh.deflection-exceeded` no longer do, while parts with loose edges now do. Every face that kept to its deflection has
  the same mesh as before, but for part cones' tips, faces with internal edges, and faces that came out open.

#### Fixed: faces the mesher left out or open

- **Fixed: a flat face with internal edges a hair inside its outline was left out of the mesh** (kernel decision 3955), with
  `mesh.faces-not-meshed`.
- **Fixed: the ring between a post and a cap a hair smaller was left out at many deflections** (issue 237; kernel decision 3956). The
  issue's part is now written closed at every setting tried, as are a slot and an oval that touch their round foot's outline (issues 245 and 251).
- **Fixed: a round post touching the side of its round foot was open there at most deflections** (issue 251; kernel decision 3956).
- **Fixed: an oval or a round post that touches its foot's outline was still open at some settings** (issues 245 and 251; kernel decision 3957).
- **Fixed: a narrow ring that can't be meshed kept every other in the shape open** (kernel decision 3959). The others are now mended, where the work allowed is enough.
- **Changed: a flat face with internal edges that was left out of the mesh, as its triangles fold, now keeps them** if their area is within 2%
  of the face's own (kernel decision 3958). `mesh.faces-not-meshed` still says so each time. A part tried had been 17% short in volume.
- **Changed: a narrow ring that can't be meshed whole is less often filled as the disc it goes round** (kernel decision 3960), which put up to
  twice the volume in a part's mesh, with `mesh.open`. It is still open, and said, but its volume is near the part's in most of those tried.

#### Fixed: a corner where only an outside edge and an inside edge are blended is the right shape, or said not to be

- **Where an outside and an inside edge end at one corner and another edge there is left sharp, the inside edge is blended over
  the outside one** (kernel decision 3962), for fillets and chamfers, as the same two calls make it. The corner was filled with a smooth patch
  that wasn't the exact shape, and nothing said so: a bracket's inner corner and one front edge rounded 2 took 7.929, and now take
  8.207. A round runs on along the short edge the outside round leaves, which is tangent to it; a chamfer stops at the outside
  chamfer's plane, as the short edge there turns a corner. **Results change** at such corners, and some calls that failed there now build. A call with several such corners can take up to
  twice as long.
- **New warning where such a corner is still a patch** (`fillet.corner-patched`, now of chamfers too; kernel decision 3961): where the
  blend would run on along an edge that wasn't asked for, as from a boss's upright and one side of its foot to the other side, where
  a radius varies, or where the two steps can't be built. The message names the corner and says how to have the exact one.

#### Fixed: network surfaces were creased between their curves; larger fits; `SurfaceLoft` of single edges

- **Fixed: a `NetworkSurface` through curves spaced unevenly couldn't be thickened, hollowed or offset, and held a fillet
  beside it to a smaller radius** (issues 151, 152; kernel decision 3981). It had a slight crease along each inner curve
  (0.112° on the guide's own network, 1.12° on a car's nose). It is now smooth there, at twice the curves' degree and as
  exactly through them. **Not every network is cured:** one creased by less than 0.003° is left as it was, without a warning,
  and still can't be thickened; `Thicken`'s refusal now says so, and what may help: curves that cross at more even fractions, or, with caution, a fit. The nose's front rim takes a fillet of up to 4.71 mm, where 2.66 was the limit.
- **Upgrading: these surfaces change between their curves, and there is no switch back.** Every curve is still met
  exactly. Between them, by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm. Over 527 networks drawn as a user might, by 0.07% of the size at the median, 0.36% for 95 in 100, and 0.74% at most
  (0.73 mm on a nose-like shape of 120 mm was the largest in length); over 398 more of the same kinds, 0.94% at most. The surface's
  normals differ from the old one's by a median of 2.1° and at most 18°, which can show in reflections. Volumes, sections and meshes change with them. They have 1.6 to 4 times
  the poles. Making the hull takes as
  long as before, the nose 1.3 times as long, the car 1.6 (239 ms where it was 146), and small uneven networks 1.5 to 2.4 (a 4 x 4,
  45 ms where it was 23). One left creased takes from 0.5 to 1.4 times as long. The car takes 2.8 times as long to mesh.
- **Fixed: a network asked tangent or curvature continuous to its neighbours (`TangentTo`, `CurvatureTo`) could be refused
  for its inner curves' speeds alone** (`modeling.network-not-continuous`). The exact surface places the inner curves for
  the fill, and its creases bent them there. Of 18 networks over a saddle with curves at speeds of their own, 17 that were
  refused are built; those with even speeds are unchanged.
- **New warning, `modeling.network-creased`** (provisional: it may change)**:** where no smooth surface is made, the creased
  one is built as before, and now says so and why (value `reason`): 1 the smooth one would take over four times the poles,
  which is every uneven network of about 8 x 8 curves or more; 2 it would bend much more sharply somewhere, or fold, for the less
  even ones; 3 it couldn't be made, or
  failed a check that the creased one passes; 4 arcs of 150° or more join in pieces there; 5 a curve given turns a corner, and the surface
  turns there by more than the corner does, or on between the others; 6 a family is closed. `Thicken`, `Hollow` and
  `Offset` will fail on it, and `Thicken`'s refusal says that a crease is why. Without the warning no crease of 0.003° or
  more was left, but for corners of the curves given themselves (and up to half as much again as one, as far as the curves
  either side).
- **Networks with polylines** keep the creases of their corners, so still can't be thickened. They change only where some
  line without a corner was creased and is smooth now; a network of polylines alone is unchanged.
  Of networks of polylines alone most now warn (reason 5) where their crossings are uneven: 208 of 285 tried, and 2 of 99 with
  even crossings. Between the curves their surfaces turn by more than 1.5 times the corners given. The surfaces are as they were, to the bit.
- **A small edit can switch a network** from smooth to creased or back, such as one more point on one spline. It then moves
  between its curves: by up to 1.46 mm on a car-like body of 200 mm, 0.87 mm on a nose-like shape of 120 mm,
  and 1.6% of the size of a strongly curved patch (the largest found). At the very limit rounding decides, so Windows and a Mac could differ.
- **`NetworkFit.WithinTolerance` takes fewer poles** (issue 171; decision 3984): it refines only the spans that need it. A
  car's body takes 2,806 poles where it took 10,873. Results change within the tolerance. Where a fit is still larger than
  the surface built exactly at its curves' own degree, `modeling.network-approximate` says so, with both counts (`poles`,
  `exact`; smoothed, the exact one can take up to four times `exact`).
- **Fixed: `SurfaceLoft` threw for a section of one edge** (an arc, a line, a spline), which it is documented to take
  (issue 154; decision 3985). Messages say "an Edge", not "a Edge".
- **Guide:** every C# example now shows the usings it needs beyond the usual ones, `Wire.FromEdges`'s
  `using Kerf.Construction;` among them (issue 177), and a test compiles them all (decision 3986).

#### Fixed: `OffsetFaces` changed parts the move doesn't reach, and refused many it could make

- **Fixed: moving a face could change another part of the solid without a word** (issue 231; kernel decision 3991): two bores that
  cross off centre lost the edge between them when a post elsewhere was moved. What the move doesn't reach is now left as it was.
- **Fixed: a flat face with a dimple or a dome in it** no longer carries the round face on straight past its middle, nor
  does one with an O-ring's groove. Where a round face would still be carried on straight, the move is refused.
- **Fixed: the underside of a box couldn't be moved once three or four of its top edges were rounded** (issue 240).
- **More moves are made:** faces of a block with a boss or notch over its edge, of a solid with a shut cavity, of a D-shaped bar, and of a block
  with a thread in its bore.
- **A flat face can be moved exactly level with the next that looks the same way,** and becomes one with it (kernel decision 3992).
- **Figures:** of 6,361 random moves held to the same part drawn afresh, 3,706 are now right where 1,712 were, and 2,537 are refused where
  4,582 were. On 3,216 more, on parts mirrored, scaled, or with tori and round grooves, 1,471 are right where 510 were. 32 of them all were
  wrong with no warning, and none is now. No move that was right is lost; those took a third as long or less.

#### Fixed: offsets past the radius of a hollow bend folded over themselves

- **Fixed: `Offset` and `Hollow` of a part by more than the radius of a hollow bend** (a dip in a spline's side, a freeform top)
  gave a valid part that folded over itself, nearer than asked and without a word (kernel decisions 3995 and 3996). The fold
  is now cut away, leaving a crease where the two sides of the bend meet. Extruded, revolved and doubly curved shapes work.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius: a dish round
  both ways alike, two folds that run into each other, most mitred joins.
- **`Hollow` inwards by exactly a rounding's radius** could throw `InvalidCastException`; it now fails with `modeling.offset-failed`,
  saying that a thickness a little more or less may work.
- **`Shell.Offset` past a bend** gives the shell with its fold cut away. **`Face.Offset` past a bend fails** (`ModelingException`):
  the crease parts the face in two, which one `Face` can't be, and it returned a folded face before. The message names the
  kernel's `Offset(distance, options)` of `Kerf.Offsets`, which returns both as a `Result`.
- **An opened `Hollow` that can't be built past a bend** says which bend, its radius, and that up to it nothing folds, where it
  said "An alternative kind may resolve this error."
- **Cost:** an offset with no fold takes as long as before (0.98 times at the median of 270, 1.22 at the 95th percentile). One whose
  fold is cut away takes 1.8 times at the median of 74 and 9 at the 95th percentile: mostly 0.3 to 1.5 s, the longest 4.7 s from 1.4 s.

#### Fixed: `Offset` and `Hollow` could cover part of an opening

- **Fixed: a thin wall put outside a part, its opening beside a rounded edge, could cover a strip of the opening**, valid and with no
  diagnostic (GitHub issue 232; kernel decisions 3999 and 4000). 0.13.1 gave these with `JoinKind.Arc` where 0.13.0 gave an error. Most are now
  made right, with either `JoinKind`; a wall that still covers part of an opening, or outwards runs on past it, is an error.

#### Fixed: a wall twice a round's radius

- **Fixed: `Hollow` and `Offset` outwards, with an opening and `JoinKind.Intersection`, could give a wrong solid where the wall was exactly twice the
  radius of a hollow round**, as at a boss's foot, valid and with no diagnostic (GitHub issue 238; kernel decision 4001). It is an error
  now; `JoinKind.Arc` makes the shell.

#### Patches that fold, and tangency along part of an edge

- **Fixed: `Patch` could make a four-sided patch that passes through itself, valid and without a word** (issue 135,
  decision 4004), such as a wall wound a little more than once round. It is now refused, `modeling.patch-folds`, with
  where, unless a plate can be made of the loop instead.
- **The check is the same far from the origin as near it.** It looks at the patch as moved to its own middle; the patch is
  made, and stays, where its loop is.
- **A Coons patch that turns back over itself without touching is said**: past a corner that turns in, the patch runs on
  beyond its loop and comes back over itself. It is made as before, with the warning `modeling.patch-folds` giving where,
  the normal's turn (`angle`) and how far over itself it lies (`distance`).
- **Fixed: a variational fill could pass through itself within its loop without a word** (decision 4005), as a wall
  wound more than once round with bent ends did. A plate is made instead where one can be. A crossing smaller than a cell
  of the grid it is looked for on, 96 by 96 over the fill, can still be missed. A fill that comes within its tolerance of
  itself, but doesn't touch, is made as before, now with the warning `modeling.patch-folds` saying where and how near.
- **Upgrading: such loops used to build and can now fail.** Where no plate can be made either, `Patch` fails with
  `modeling.patch-folds`, giving where the surface meets itself, and then the plate's own reason. The patch made before was
  not a sound face. Instead, wind the loop less far, or divide it with curves across it and patch each part (each is then
  sound alone, though parts of a wall that winds past its own start still pass through each other). A wound loop that
  doesn't reach itself is made as before.
- **Fixed: a patch's `Report.Deviation` could be stated about 1 % low** (decision 4009), where its largest lies just beside
  a knot of the loop. A patch that was within its tolerance only by that error is now refused or made finer.
- **Fixed: `TangentTo` and `CurvatureTo` refused an edge along part of a face's edge** (`edge.Trim(0, 0.5)`; issue 164,
  decision 4006). Such an edge is now matched, reported `PatchTangentMatch.Coincident`, also beside an edge matched to that
  face whole, where it was passed over without a word and left a crease.
- **Fixed: a loop with a network surface's exact edge was declined by the variational fill** (issue 166, decision 4007)
  where the edge's curve changes speed at its knots.
- **Upgrading: some loops with such an edge change from a plate to a fill** where a plate could be made of them before. The
  shape differs a little: on a loop whose edge's speed jumps by 1.1 to 2.5 times, the area went from 137.873 to 137.835
  mm², 0.03 % less. `Report.Construction` says which was made.
- **A fill refused for its accuracy says what would do** (issue 165, decision 4008): the message ends with the
  `Tolerance`, `AngularTolerance` and `CurvatureTolerance` that its finest grids would have met.
- **A plate refused for being off its boundary names a tolerance to try** (issue 136, first item), such as for a point
  raised in the middle of a square, where that is under a hundredth of the loop's size. It may not be enough: on random
  loops raised at a point it worked for 20 of 20 with four sides and 1 of 5 with five.
- **Fixed: a patch's shape jumped as a wide arc among its four sides passed 150° or 300°** (issue 137, decision 4003).
  Such a patch is now the exact Coons patch of its sides.
- **Upgrading: patches with arcs among their four sides change shape** (arcs of circles or ellipses, and other rational
  curves), where nothing is asked tangent and no point given.
  - They become the exact Coons patch of their sides. The boundary stays exact and the inside moves: by about 1 % of the
    loop's size at the median, 11 % at worst, on random loops. No loop made before was lost, of 1843.
  - Loops with two straight sides opposite each other, joined to arcs of unlike angles, still jump at 150° and 300°, by up
    to 0.13 mm.
  - A loop whose exact patch folds or passes through itself is made by the older blend, with the warning
    `modeling.patch-folds`. Its shape jumps from that of a loop a little different, by 0.18 to 4.8 mm on random loops 30 to
    40 across, up to 12.7 % of the size. About 1 random loop in 100 is made so.
  - Near the bow at which that blend itself comes to cross, a loop can be made or refused by turns, in a band about a
    ten-thousandth of the bow wide. What is made there is sound. If yours is one, patch it in parts.
  - Some loops refused as folded, with or without arcs, whose normal only turns sharply (corrugated roofs), are now made:
    the proof decides, not the grid of normals (decision 4004).
  - Such patches take about half as long to make as in the release before at the median, 1.95 times at worst. `Hollow` of a
    solid with one takes 2.1 to 2.7 times as long in total where all four sides are arcs (4.4 for one solid), 1.0 to 1.6
    with fewer (2.5).
  - `Hollow` can refuse a solid it took before: 1 of 309 tried, and none of the 147 ordinary ones.
  - Splines whose opposite sides have unlike knots are blended by control points as before, up to 1.9 mm off the Coons
    formula.
- **Upgrading: some patches asked `TangentTo` or `CurvatureTo` a face change shape,** those with
  one edge along part of an edge of the face and another along the whole of one of its edges.
  - The partial edge is held to the face too, where it was passed over without a word: creases of up to 30° go to 0.01° or
    less. The patch moves by 0.03 to 0.13 mm at the median, by kind, and 0.46 mm at worst, up to 2.6 % of the loop's size.
  - Where the edge can't be held, the patch is as before, with the new warning `modeling.patch-tangent-face` naming the
    edge, and its crease stays (up to 45° on the loops tried). It can't be held where the loop's next edge leaves the face
    at its end; the warning gives by how much, to compare with `AngularTolerance`. No loop made before was refused.
  - Two such edges that can't be held together are both passed over, each with the warning, even where one alone could be
    held (two of 20 raised loops between a U's walls).
  - Asked `CurvatureTo`, such an edge is passed over too where the next edge only bends differently from the face. The
    warning says so, and that `TangentTo` can hold it there.
  - `NetworkSurface` asked `TangentTo` or `CurvatureTo` still passes such an edge over, without a word.
  - Plates seldom hold such an edge (none of the five tried did): they pass it over, with the warning, and the crease stays.
  - Loops with two such edges take longer: raised ones between a U's walls 1.2 to 1.6 times at the median and 5.4 at
    worst, flat ones 2.5 times (4 to 11 ms). Loops with one take as long as before at the median, 2.4 times at worst.

#### Fixed: `Enclose` refused solids closed by a patch with arc sides, and built some whose faces cross

- **Changed: `Enclose` now refuses some parts it used to build, because their faces go through one another**: two arched patches
  whose middles pass each other, or a floor or lid that bulges out through a wall. 0.13.1 builds most of these too, so this is
  stricter than 0.13.1; every such part we know has faces that really cross. `Enclose` used to find only crossings that reach an
  edge. The failure is `modeling.enclose-self-intersects`, with an estimate of the depth (value `depth`) where the search on the
  faces found it. Where the depth is within what the faces' own edges and corners state, the part is built with a new warning from
  `Enclose`, `kerf.faces-cross`, with the depth and the two faces. A crossing can still be missed: one within about 0.1% of the
  face's width of a side the two faces share, or one narrower than about a thirtieth of the face's length, as one of a row of
  small bumps (a 40 x 30 x 10 box under a lid with 24 small bumps in a row towards a wall, 1.65 mm apart, one of them out through
  it, was built without a word at 0.3 mm through and refused at 1 mm). Whether such a one is found can depend on how the part is
  turned. `Sew` doesn't look for one (decisions 4017 and 4019).
- **Fixed: walls with arched tops and the `Patch` over them were often refused at the default tolerance**,
  `modeling.sew-inconsistent`, though they meet exactly. Where `Enclose`, `Sew` or `Openings` would refuse faces for the
  sewing's own coarse fit, they now sew them once more with a closer one, under the same checks (decision 4011). Faces that
  were accepted give the same result as before, and faces that truly lie apart are still warned of or refused.
- Such faces are closed only where every two of them are proved not to go through one another, and none to fold or go through
  itself. Otherwise the refusal stands (decision 4016).
- **Known loss against 0.13.1:** walls with arched tops, their patch, and a floor that runs on past the end of its spline's knots can be
  refused, `modeling.sew-inconsistent`, though they are right and 0.13.1 closed them: 8 of the boxes we tried (decision 4016).
- A corner of a solid closed that way can keep a tolerance past the one asked, though its edges lie within it. The warning
  `modeling.sew-tolerance-raised` says so, with the loosest corner's tolerance and the one asked (values `corner-tolerance`
  and `asked`) (decision 4015).
- Such a refusal can take longer than before, as the faces are sewn twice before it is given: about 1.1 to 1.7 times as long at the
  median of two sets of parts, and up to 5 times (0.5 s at most) on the small parts measured whose faces do cross. Where
  the proof can't be settled for two faces it took up to about 3 s more, and it can take longer on a part of many faces.
- **Fixed: some boxes under many patches were refused with "the faces couldn't be checked for crossing one another"**, though their
  faces only share a straight side. The kernel's section of two faces can fail in one order and work in the other. `Enclose` now
  tries both, and takes "no crossing" from the second only where every two faces of the solid are proved clear of each other, and
  none to fold or go through itself (decision 4018).

#### Fixed: extrusions up to the last face, and the plane of a wire

- `Extrude` up to the last face along a slanted direction left out a separate body further on that wasn't straight above the
  profile, with no message (4047).
- `CommonPlane` saw a wire by eight points along it, and missed a short bend on a long line (4035).

#### Fixed: `Fillet` and `Chamfer` that lost a pin, boss or pocket they reached (GitHub issue 219)

- **Fixed: `Fillet` or `Chamfer` of every edge round a flat top could remove a pin standing on it** (kernel decisions
  4048 to 4057), valid and without a word, where the blend reached the pin's foot. It now fails with
  `modeling.fillet-failed` or `modeling.chamfer-failed`, and the message names the pin and, where it can, the size under
  which the blend keeps clear of it; the kernel's `fillet.reaches-feature` follows, with that size as its `limit`.
- **Fixed: pockets and holes in the way are cut through the blend**, as if drilled after it, where many were refused.
  A post in a pocket whose floor edge is filled stands in the fill.
- **Fixed: `FindMaximumFilletRadius` and `FindMaximumChamferDistance` could give a size that `Fillet` or `Chamfer` then
  refused**, beside a ridge the ball rests against, as the search built with a looser tolerance.
- **Upgrade note:** a call that had lost a feature without saying so now fails. Use a smaller size, or add the pin after
  the blend. `FindMaximumFilletRadius` and `FindMaximumChamferDistance` stop where a pin would be reached, and go on past
  a hole.

#### Fixed: placements, tangents and pieces along the outline of a face that closes on itself

- **Fixed: `PlacementAt`, `Placements`, `DistributePlacements` and `ParameterAt` along the outer wire of a cylinder's,
  cone's, sphere's or torus' side** could face backwards or across the wire, with nothing said (decisions 4058 and
  4059). A position given as a length or a share is now followed to its edge and never found again from its point, and
  the wire's curve runs every edge the right way. Listed as a known fault in 0.13.0.
- **Fixed: `Trim` of such a wire** joined the pieces in the wrong order, failed, or threw at a cone's tip, and
  `OrderEdges` gave the seam's two passes in either order. Trimming a long wire is faster too: 105 to 0.8 ms for 199
  lines.
- **Results change: a point the curve passes twice is refused where the answer depends on which pass is meant.** That is
  the seam of such an outline, or where a curve crosses itself. `TangentAt(point)` and `DerivativeAt(point)`, where the
  passes differ, `Trim` and `TrimToLength` at a point, `ReferencePoints.Between` and a `BridgeEnd` past G0 fail with
  `modeling.not-measurable`, which gives the positions: pass the one you mean. They picked one without a word before. Every
  pass within 1e-6 of the point counts, so a crossing given to 6 or 7 decimals is refused too. A corner, a closed curve's
  start and a point beside either are one place, and answered as before.
- **Fixed: positions along a line and a loop, reversed, jumped** from the line's far end to the loop, as its edges came out
  of order (decision 4060).
- **`ParameterAtPoint` gives the first of such places**, as the curve runs.
- **`TangentAt` given a cone's tip** is along the side, not across it.
- **Unchanged to the bit:** positions, tangents, placements and pieces along flat outlines and open wires.
- **Cost:** `TangentAt` at a point takes about as long as before or less, at a joint too. One that is refused takes longer:
  60 to 270 us on the seam of an extruded spline. `PlacementAt` on a cylinder's outline goes from 10.9 to 0.16 ms.

#### Fixed: rounds and chamfers beside a boss as wide as the bar it stands on

- **Fixed: edges that end where a face runs smoothly into a round wall now build** (kernel decisions 4061 to 4065). On a bar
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
  bar's sides (all level edges chamfered 2 there gave 14544.537 for 14506.828, without a warning; kernel decision 4070).
- **Where another boss, a rib or a groove is nearer the boss's foot than the radius** the foot is built if it can be shown right and
  refused otherwise (`fillet.off-round`, kernel decision 4069).
- **Chamfers of a convex and a concave edge that end together there are refused** (`fillet.tangent-end`), and where
  chamfering the convex edge first builds, the message says so: the two orders give different solids.

#### Fixed: the foot of a square boss, and a top edge that runs on along a foot's round

- **Fixed: the foot of a boss with sharp uprights is rounded all the way round** (issue 211; kernel decision 4067). Two foot edges that meet at a
  sharp upright were refused at every radius. Now the round turns about the upright, a part of a ring, as the ball does: a 30 x 20 boss on a
  plate gains 21.761369 at radius 1, which is the figure by hand. For walls square to the face they stand on and one radius, whatever the
  outline, and for all of the edges or some (174 tried, all right).
- **Where walls lean or the radii differ it is still refused, and the message now names the corner and says what Kerf can build there** (kernel decision 4068).
- **Fixed: a top edge that ends on the round at a boss's foot now builds where the body came from a file or was cleaned** (kernel decision 4066).
  The same body as first built was already right.
- **Results change: a fillet or chamfer that runs into a face with no edge near is refused** (`fillet.self-intersecting`, kernel decision 4071). A
  rod passing just over the flat at a boss's foot was run into, valid and without a warning: a chamfer of 2 on a wide plate added 108.909 for
  106.767.
- **Fixed: a boss's foot and the edge of its plate rounded together, nearer than the two rounds reach** (kernel decision 4072). The two were built as if
  each were alone: at radius 5, 6 apart, 140.759 was added for 91.104, valid and without a warning. **Results change:** a convex and a
  concave edge whose blends overlap on a face are now rounded one kind after the other, the convex first, or refused (`fillet.off-round`).
  Chamfers there are refused. Rounded one kind after the other in the same way: a convex edge whose round runs over a hole, asked for with any concave
  edge (part of the hole's mouth was closed over), and two edges on flats that meet at a few degrees.
- **Results change: a fillet or chamfer that swallows a rod running along inside it is refused** (`fillet.self-intersecting`, kernel decision 4071). The rod
  was counted twice.
- **Fixed: two radii at the corner of a block whose walls are split into several faces** (kernel decision 4073). Both edges got the first radius:
  1 and 2 on a block of 40 took off 17.07 for 42.67, valid and without a warning. Where nothing else builds it, it is refused.

#### Fixed: rounds that go past a face's end, at rounded openings, and at a boss that touches its block's side

- **Fillets past the end of a face beside the edge now build in more cases**, with the warning `fillet.past-face-end`, as single straight
  edges already did: past both faces beside an edge, on the rim of a hole or an arc through a plate thinner than the radius, on
  a whole outline that passes a notch, and on lofted walls (kernel decision 4074). They were refused as too large. The part's other
  features mustn't be in the way: then it is still refused. A radius equal to a rib's or a wall's thickness builds too, without a
  warning; from just over it to about 0.05% over is refused on a rib. **Results change:** a round past
  both faces beside its edge at one place was refused as too large in 0.13.1 (a cube of 10 by 11) and is now built, with the warning saying BOTH and carrying what fits,
  unless less than a hundredth of the narrower face would be left across the corner. `OffsetFaces` puts such a round back the same way (kernel decision 4074). Chamfers and `FindMaximumFilletRadius` are as they were.
  In 0.15.0 the default will change: the face's far edge will stay where it is, and today's way will be an option.
- **Inside edges of a pocket in a block with rounded edges now build** where the pocket's corner ends at the rounding: flush with the
  opening (kernel decision 4075).
- **The foot of a boss that just touches the side of the block it stands on builds** whichever way the boss's seam is turned, as a fillet
  or a chamfer, flush with the side (kernel decision 4076). Where it touches a wall that stands on the same flat it is refused, as before.
- **Fixed: faces and edges you have split stay split, with their tags**, where a fillet or chamfer adds material at a foot or a limit
  (kernel decision 4077). Two tagged faces on one plane could become one with both tags, away from the edges rounded.
- **Fixed: an edge given twice to `Fillet` is warned of** as when given once (kernel decision 4077).
- **Results change: a fillet at the foot of a round boss with a wall nearer than its radius is refused** (`fillet.off-round`, kernel decision 4078). It was
  7% too small beside one wall, 13% between two, valid and without a warning: 69.996 for 75.569 at radius 3, half a unit from the wall.

#### Fixed: the root of a twisted blade, and failures without a reason

- **Fixed: fillets along the root of a loft whose strips meet at a corner that hardly turns build again** (GitHub issue 275, kernel decision 4080).
  They built in 0.13.1 and were refused in 0.14.0-preview.1. The corner is filled with a patch that is held to the rolling ball, and the
  result has the warning `fillet.corner-patched` with how far off it is: about 0.0001 of the radius on the blade reported.
- **Fixed: a fillet or chamfer that fails at a corner says which corner and why** (kernel decision 4081). The message could be
  "on 0 of 8 edges (error: )", or name a seam that had nothing to do with it.
- **Results change: a fillet whose corner of three edges can't be made exactly builds where its patch is within a tenth of the radius**
  (kernel decision 4082), with the warning `fillet.corner-patched` saying how far off it is, as corners of four edges or more did. It was refused past a
  twentieth. The root of a lofted post on a slab tilted by 15 degrees now builds, as in 0.13.1, which said nothing. Where anything exact can be
  built, it still is. Such a patch can fold slightly near its tip, as in 0.13.1; the warning says so.
  A refusal for such a corner no longer advises a smaller radius where that can't help.
- **Fixed: a round's end that nothing closes is refused with its place** (kernel decision 4083). It was `engine.program-error`, "the operation failed".

#### Fixed: a rib's other foot could be rounded unasked

- `Fillet` of a rib's foot, the upright at its end and the rim of a hole near the foot also rounded the rib's other foot, without a word (new since 0.13). It
  now rounds only what was asked, with the warning `fillet.corner-patched` at the corner, or fails with `modeling.fillet-failed` (kernel decision 4084).

#### Fixed: rooms filled in by `Hollow` and `Offset`, with nothing said

- **Results change: a hollow or offset proved to have a room filled in fails** with the kernel's `offset.face-left-out`, saying where (kernel decision
  4088). A turned shaft with a cross hole through its disc, hollowed with mitred joins, came out valid with much of the disc's room filled in. Some are now made right instead: a flat bar of 20 x 60 x 6.06 with a hole of radius 1.8 across it, walls of 3, keeps both of its rooms.
- **A result that couldn't be checked for this carries the warning `offset.unverified`**, saying why. It is otherwise as it was.
- **Not every lost room is found**: a pass is no proof. A room filled in just beneath a flat opening with rounded edges isn't seen, with either join.

#### Fixed: a false `modeling.sweep-tilted` warning on closed paths

- **Fixed: `Sweep` along a closed path said a section was "90 degrees off square" when it was drawn square to the edge that
  ends at the path's start** (kernel decision 4092). The sweeps were right. A section at a corner is now judged against both
  edges meeting there. One that leans from both is still warned about.
- **Faster:** `Add` on a long modelled thread and `Subtract` on a long thin ring with rounded edges (kernel decisions 4093 to
  4095), with the same results, and a cancel or time limit is heard sooner in both (4096).
- **Faster and closer:** the area and volume of long spline faces, and of faces cut along very long fitted curves (kernel decisions 4097
  and 4098). Their figures move in the last digits.

#### Fixed: `FilletPolyline` with rounds that meet or overlap (issue 252)

- **Fixed: a radius too large for a side gave a path that turned back on itself** (kernel decision 4104), silently. It is
  refused now (`modeling.fillet-failed`), and the message names the side and the largest radius that fits, which builds.
- **Fixed: rounds that meet exactly are joined**, with no line between; that was refused with "Can't make a line". A round
  may also use up the whole of an end side.
- **Results change:** a radius that isn't finite is an `ArgumentException`, and a radius of more than 0 but under 1e-6 is refused.
- **Fixed: `Offset2D` of a straight-sided closed curve inwards by exactly the distance at which it closes up** gave a line
  there and back (kernel decision 4105). It fails as it does past that distance.
- **Fixed: `Clean` could return an invalid solid without a word** (kernel decision 4103), such as an oval bar less a tilted
  ring. Faces that can't be merged rightly are now left unmerged, with the warning `healing.simplify-failed`, and the
  same goes for a Boolean's own clean-up.

#### Fixed: Booleans refused, or wrong, by where a seam lay (issues 233, 234, 236, 241, 242, 244 and 248)

- **Fixed: `Add`, `Subtract` and `Intersect` of curved parts were often refused because a seam or a pole ran by the crossing**,
  and `Add` of several parts given together where one after another they were right (kernel decisions 4116, 4117 and 4120).
  The result then carries the warning `boolean.retried-with-seams-turned` or `boolean.retried-one-after-another`.
- **Fixed: `Subtract` and `Add` could lose part or all of a small tool with nothing said**, under an edge or a vertex of very
  large tolerance (kernel decisions 4118 and 4122), however large the body. It is now kept, or the operation fails, or, where very little
  is wrong or nothing can tell, the result carries the warning `boolean.tolerance-grown`, which says by about how much.
- **Fixed: `+` could lose whole solids with nothing said** where a part had several, as a ball that only touches a plate does
  (kernel decision 4121).
- **Fixed: `Intersect` could give a part with a negative volume** (issue 234; kernel decision 4119): an oval bar and a ring
  through its side came out at -2.07 for 96.62, spoilt by a second clean of a right result.
- **Fixed: distances to the wall of a hole drilled from a bore could be wrong with nothing said** (kernel decisions 4123
  and 4124): a point on the wall read as up to 0.56 off it, and points in the open hole as inside the part.

#### Fixed: sound sweeps round corners that were refused

- **Fixed: `Sweep` refused sound parts at corners** (kernel decisions 4137 to 4141, 4144 and 4145; issues 197, 200, 203 and 204): gutters and
  frames round a closed path, made in one place and refused in another, or refused where the path began along a side; a
  half-round gutter rounded one way and not the other; a section with its flat side or its seam on the corner's axis; and
  a rounded corner beside an arc.
- **Fixed: a corner inside one edge of a sweep's path wasn't seen as a corner** (kernel decision 4142; issue 197). A
  `ProjectedCurve` of several legs, or legs joined into one spline, is now cut at its corners, and
  `ModelSweepOptions.Corners` says what is done there as between two edges. `ProjectedCurve` still gives one edge.
- **A slight corner inside an edge is still swept through, and now says so**: up to 5.7° under the default `SweepCorners.Refuse`,
  and up to 10.3° under the others wherever cutting it fails or would be slow (beside a curved leg, and for some curved sections). The sweep is smoothed over there, by about half
  the square of the turn times the section's reach (1.6e-4 of it at 1°); past the sweep's tolerance the warning
  `geometry.conversion-inexact` gives the place, the turn and the distance, where nothing was said.
- **Results change:** a path with a sharper corner inside an edge is refused under `SweepCorners.Refuse` as `modeling.sweep-corner`,
  naming the edge and the place, where it was `construction.sweep-folds`, or was built with its corner smoothed over (a
  line and an arc turning 30° came out 0.21 % short, with nothing said).
- **`SweepCornerReport.Join`** is, for a corner inside an edge, that edge's index.
- **Fixed: a mitred ellipse or closed spline could come out up to 9% too small and pass as valid** (kernel decision 4143). It is refused
  now, as `construction.sweep-failed`. Many other mitred ellipses are refused as before.
- **Fixed: a sweep whose rounded corner, or the tip of whose mitred one, runs into another part of it, or whose path runs back along itself, was given as valid** (kernel decision 4146).
  It is refused as `construction.sweep-folds`.

#### Fixed: a bent sheet was thickened in pieces

- **Fixed: `Thicken` joins faces that meet at bends** (kernel decision 4150). Each face was thickened by itself, so outside a bend a
  wedge was missing and the solids only touched: two 20 x 30 flats bent by 5° and thickened 1 outwards gave two solids of
  1200.00, not one of 1201.31. The faces of a sheet are now thickened as one, mitred at its bends and at corners where three or more
  faces meet.
- **Fixed: the ends of the slabs stuck out inside some corners, with nothing said:** where a bend isn't square to the sheet's edges, as on
  a pyramid's sides or a hip roof, or where curved faces meet (a dome and its floor).
- **Faces that lie edge to edge at a corner without sharing the edge are joined too** (4153). They need no `Sew` first.
- **Fixed: with `BothDirections`, faces whose normals disagree are joined** (4157). One way, they go to opposite sides of the sheet, and
  `modeling.thicken-corner-not-joined` now says so, of faces that share the edge and of those that only touch along it.
- **New warning, `modeling.thicken-corner-rounded`** (4152): where a mitre can't be built the bend is round outside.
- **`modeling.thicken-corner-not-joined` is now rare.** It says that a wedge is missing, where, and why the sheet couldn't be joined.
- **Upgrade note: results change** for faces thickened together that meet at a corner: one solid where there were several, and larger by
  the wedges. A single face, a smooth sheet and an inward bend that was right give what they did. If you filled the wedges
  yourself, stop: they are there. To keep a slab for each face, thicken the faces one at a time.

#### Fixed: a fillet no longer deletes what stands across an edge of the face at a chain's end

- `Fillet` or `Chamfer` deleted a boss or a lug that stands across an edge of the face where the chain ends, or on a ledge beside the edge,
  without a word. It now fails with `modeling.fillet-failed` (the kernel's `fillet.reaches-feature`). A pocket or a hole
  that a round of varying radius reaches is cut through it, as through one of a constant radius.
- Tags go through a fillet of varying radius as through one of a constant radius: an edge's tag to its round, also along a chain.

#### Fixed: an offset inwards that leaves nothing

- **`Offset`: a solid moved inwards by more than it is deep could come back as made, with a volume of 0**: two of its faces laid on each other, alone or beside another solid.
  Such a result is now refused with `kerf.invalid-result`, "it holds nothing" or, of several solids, "one of its 2 solids holds nothing",
  or with why it can't be made where that is found, as `offset.faces-meet` (kernel decision 4186; 0.13.1 too).

#### Faster: distances, section and projected curves, `Enclose` and `FillOutline`, with the same answers

The results are the same to the bit, but for the pin in a bore below. Times are on one machine, before and after.

- **`DistanceTo` a part with pegs or bosses on a round side** (issue 153): 4.9 s, now 0.05 s.
- **`SectionCurve` of a patch** (issue 168): 5.4 and 6.3 s, now 0.86 and 0.99 s.
- **`ProjectedCurve` onto a network skin** (issue 169): 0.70 s, now 0.09 s, with 165 poles; 7.9 s, now 0.20 s, with 1,380.
- **`FillOutline` of many edges** (issue 185): 5.7 s, now 0.17 s, for 192 edges with spline flanks; the time grew with the square of the edges.
- **`Enclose` of patches** (issue 170): only a little faster, 1.2 s, now 0.99 s, for four; 15.3 s, now 12.8 s, for a hull of six.
- **Fixed: the distance of a pin in a bore that a round hole crosses** (issue 229; kernel decision 4110): 5.4 to 9.9 s, now 0.09 to 0.26 s, and
  no longer warns `measurement.distance-unproven`. **Results change:** the distance is the
  same to the bit; its uncertainty is smaller (3.0e-4 to 7.3e-5 for a pin 0.3 from its bore).
- **`Enclose` with a patch of degree 25** (issue 196; kernel decisions 4112 and 4113): 136 s, now 55 s.

#### Faster: handles and other swept parts joined to rounded ones

- **Faster, the same results to the bit:** `+`, `-` and `&` on parts with narrow curved faces, such as rounded rims (kernel decision
  4114). The tea cup of build123d is still slower than in 0.13.1, as more points are
  checked: its handle is joined in 4.2 s, where it took 1.9.
- **Faster, the same results to the bit:** `NetworkSurface` where a crease was smoothed (kernel decision 4115). A small uneven
  network: 0.49 s, now 0.37 s.

#### Documented: what a fillet's or chamfer's bound says

- `FilletRadiusBound` and `ChamferDistanceBound` give an upper bound: nothing larger fits on the faces beside the edges, and a
  smaller size may not build either. Their documentation said that anything larger is refused. It may instead be built past a
  face's end, with the warning `fillet.past-face-end`. Nothing in what they do has changed.

#### Documented: `Tessellate`'s deflection is relative

- `Tessellate`'s `linearDeflection` is relative to each edge's size, not a distance in the model's units. Neither its
  documentation nor the guide said so. Nothing in what it does has changed. To mesh to a distance, use `Triangulate`.

## 0.13.1

0.13.1 is 0.13.0 with fixes to faults that users reported, and nothing new. Most gave a wrong result with nothing said.
Three were new in 0.13.0: sweeps along long or wavy paths, threads of many turns refused, and mirrored BREP files read
inside out. Nothing in the API changed, so rebuild and go on.

What you may notice:

- **Some results that were wrong are now an error:** a face moved through another or exactly onto one (`OffsetFaces`),
  and a hollow part whose opening came out shut, as under a top with rounded edges. Each entry says what to do instead.
  A ball cut by planes that meet, hollowed with its flats open, was given thin walls (issue 218), and some such solids
  threw an exception (issue 222): all those reported now give an error.
- **Read again** STEP files of parts turned from an arc that ends on the axis, or made of spheres, that came in wrong. A
  part turned from an arc that starts and ends on the axis was written wrongly: export it again.
- **Sweeps along long paths change** in their last places, or more where they were wrong.

Everything under 0.13.0's "Known faults" still holds. Found since, silent, and not fixed here:

- **`Add` and `Subtract` of a curved round wire and a ring it crosses** can leave the two as if they didn't touch (GitHub
  issue 207). `Intersect` of the same two is refused. Check that the result is one solid.
- **The mesh of a hollowed loft through three or more circles** can stray from its inner wall (issue 149).
- **`OffsetFaces` of a flat face with a dimple or a dome in it** carries the round face on straight past its middle.
- **`Fillet` or `Chamfer` of all the edges round a flat top** can take away a pin or boss standing on it, where the blend
  reaches the pin's foot (issue 219). Blend the edges first and add the pin after.
- **A hollow part with a slot in its rounded top and walls wider than the round** can come out with a side opening shut, or
  with walls too thick, as in 0.13.0 though less often. Check its volume.

### Fixed: a part of a sphere read from STEP as the rest of the sphere

- **Fixed: `Step.Read` could give a face on a sphere as the rest of that sphere**, valid and with no diagnostic (kernel
  decision 3730), where the face's boundary passes both poles. A hollow half ball of volume 23,631 was read as 881,147.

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
- **Fixed: `Shape.IsValid` threw a `NullReferenceException`** for some solids with two shells facing out and more after
  them, as a box, two voids and a lump beside it (decision 3733). Such a solid isn't valid, and the check now says so.

### Fixed: a face lost from a mesh where a boss is flush with a block

- **Fixed: a face with an internal edge could be left out of the mesh** (`mesh.faces-not-meshed`), as where a round boss
  flush with a block's side is fused through a tube's wall (issue 150; decision 3734). The solid was right: the lone
  line in the face is where the boss touches it, joined to the outline at a vertex. Such a face could also have a hole in
  its mesh with nothing said. The hole is mended where joining the line to the outline does it, and else the face is
  named in `mesh.faces-not-meshed`.

### Fixed: the centre of a mirrored sketch

- **Fixed: `Center()` of a mirrored sketch was (0, 0, 0)**, with nothing said (issue 208; kernel decision 3735), as was
  `Center(CenterOf.Mass)`; also of any compound that holds its faces or edges in another compound, or holds faces beside
  edges or shells. The area and the faces' own centres were right.
- **Results change:** a compound's centre is weighed by the volume of its solids if it has one, else by the area of its
  faces, else by the length of its edges, at any depth. `Shape.CombinedCenter` weighs a compound so too: of sketches or
  curves, which had no weight, it gave no number.

### Fixed: `OffsetFaces`

- **A face can no longer be moved through one it isn't beside, or into another solid** (issue 192, kernel decision 3737): the part came
  back valid, passing through itself, with a wrong volume. It is refused, `offset.faces-meet`, naming the face reached and, where it is
  proved, how far the faces can go (`limit`). Where Kerf can't tell, the part carries the warning `offset.unverified`.
- **A boss, pocket or pin is no longer left out of the result without a word.**
- **Faces can be moved to leave a step, slot or floor under 0.001**, which was left with loose corners or refused (kernel decision 3739).
- **Right results are no longer refused** where the moved face's area grows and then shrinks on the way (issue 183), or where the
  face has a spline for its outline (issue 199; kernel decision 3738).
- **Upgrade note: a face moved exactly onto another's plane is now refused where the result would keep walls of no height or films of no
  thickness** (kernel decision 3737). A block's top moved down to its plate came back with the right volume and a face too many, and a later
  cut, join or fillet of it failed. Move the face a little short or past, or cut the block away instead.

### Fixed: `Hollow` and `Offset` with openings came out shut beside a concave edge

- **Fixed: `Hollow`, and `Offset` with `Openings`, could return a closed solid with a face of no thickness over the
  opening** (kernel decision 3740), where the opening has a concave edge: a side of a pad standing on a box, the floor of
  a pocket, the inside of an L. It was valid and no diagnostic said anything; 0.12.1 and 0.13.0 do it too. The opening is now
  open. Some offsets that were refused for the same reason are made.
- **An opening that comes out covered whole, where no wall can reach across it, is an error** (kernel decision 3741), with
  either `JoinKind`: a cavity or walls had been left out. It happens on the side of a pad with `JoinKind.Intersection`, and
  outwards with `JoinKind.Arc` where two pads have sides in one plane. The other join sometimes makes the shell, but often doesn't.
  Not told still, with either `JoinKind`: a shut opening all of which lies within the wall's thickness of the surfaces of the
  faces that meet it (a pad's side over a tilted pocket); with `JoinKind.Intersection`, also one in line with a nearby face that has
  a sharp edge.
- **Opening a flat face whose edges are rounded is an error** (GitHub issue 179; kernel decision 3741) where it came out shut
  in silence: a box, a slab or a pot with its top edges rounded, hollowed with the flat top open and the wall thinner than
  the round. The opening isn't made yet. A way round, `top` being the flat face:
  `part - Offset(part, -wall).Value - Extrude(top, -wall).Value`.
- **A cylinder cut by slanted planes and opened at one of them is an error** where it came out valid, shut, without one of its
  walls and with the wrong volume (GitHub issue 215), mostly with `JoinKind.Intersection`. Many such solids are still refused
  with either `JoinKind`, and whether one is can turn on how it was built.
- **Known:** `Fillet` along the edges of such an opening's rim often fails, with an error.

### Fixed: parts turned from an arc that ends on the axis, through STEP

- **Fixed: `ImportStep` lost the domed face of a part revolved from an arc that ends on the axis, its centre off the
  axis** (kernel decision 3742; GitHub issue 148). The face came back with no area and the part with the wrong volume,
  with no diagnostic; only `IsValid` was false. The files were right: read them again.
- **Fixed: `ExportStep` of a part revolved from an arc that starts and ends on the axis** wrote a file that reads as the
  whole circle revolved, valid and wrong (kernel decision 3743): a part of 170.9 came back as 2,131.8. Export such a part
  again.
- **Fixed: `ImportStep` never returned** on some hyperboloids with a hole beside the pole, and threw on some rings turned from a
  hyperbola (kernel decisions 3744 and 3745).

### Fixed: sweeps along long or wavy paths, a regression in 0.13.0

- **Fixed: `Sweep` along a spline through many points came out worse at 0.13.0's finer default tolerance than at 0.12.1's**
  (GitHub issue 181; kernel decision 3746). A disc of radius 1.2 round a closed spline through 48 points was 5.2e-4 off in
  volume, with its skin up to 0.02 off, and `geometry.conversion-inexact` warned of up to 0.262. It is now 1.4e-8 off,
  within its tolerance of 1.2e-5, with no warning. A finer tolerance no longer misses by more than a looser one,
  except where the path's frame jumps, which is as it was.
- **Fixed with it: Booleans and meshes of such a sweep** (issues 189 and 191). Joining a tie to the rail, or cutting one
  from the other, gave valid solids wrong by up to 6 of the 7.07 mm³ they share, and the rail's mesh held 7% less than the
  rail.
- Sweeps that met their tolerance before are unchanged, to the last bit. The affected ones have more spans (163 in place
  of 100 for the rail above).
- **Fixed: the offset of a long or wavy sweep, and the thickening of a face with many spans, could close loosely** (kernel
  decision 3747). The seam of the rail above, offset by 0.3, is now 6.1e-6 loose at the default tolerance, where 0.13.0 gave
  0.262. Offsets of square sweeps along wavy paths still fail, or close loosely with a warning, as they did. An offset that
  0.13.0 refused at once for such an edge may now be refused later, by the checks of its result.

### Fixed: threads and ridges of many turns refused as crossing themselves (GitHub issue 158)

- **Fixed: a screw's ridge or thread with level sides was refused from about six turns up**, however far apart its turns
  (`construction.sweep-folds`, "face 1 crosses face 5"; kernel decision 3748; GitHub issue 158, new in 0.13.0). So were
  some long round springs, square springs facing their axis, and threads with turns less than about 1e-5 apart. Those
  of the issue build now, with the right volumes. Some clear ridges of about 13 turns and more are still refused, as
  before: "its path couldn't be shown clear of itself".
- **Results change:** many sweeps and some lofts winding several turns that were refused, though clear of themselves,
  build.

## 0.13.0

0.13.0 is about knowing how far to trust a result. Tolerances follow one rule you can read and set, reports say whether
a figure is exact, proved or only measured, and every shape carries how sure it is. There are four new ways to make
surfaces and curves between parts: `NetworkSurface`, curvature-continuous `Patch`, `BridgeCurve`, and curves projected
onto faces or found where faces meet. Many results that came back as a success while wrong are now right, or fail, or
warn: sweeps through several sections, mirrored parts, sketch offsets, shells and STEP files among them. Kerf no longer
stops anything because of the time it has taken.

To upgrade, rebuild, and fix what no longer compiles. Then read "Results that change": the shape of a `Spline` with a
tangent, parts mirrored by a placement and sweeps with `Multisection` change with no error. Last, read "Known faults":
several are silent. The kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In
detail" names its decision.

### Breaking changes

These don't compile:

- **`BlendCurve` is `BridgeCurve`**, made between two `BridgeEnd`s, each with its own continuity.
- **Report figures are `Figure`s, not `double`s:** read `.Value`, and `.Basis` for how sure it is. They are the
  deviations in `PatchReport`, `PatchEdgeReport` and the loft's report (pairing, rails, centerline, ends,
  `Overshoot.Largest`). `PatchReport.AppliedTolerance` is an `AppliedTolerance`: read `.Value`.
- **Time limits are gone:** `ModelLoftOptions.TimeLimit`, `PatchOptions.Timeout` and the code
  `modeling.patch-timed-out`. Wrap the call in `using (Cancellation.Within(TimeSpan.FromSeconds(20)))`; past it,
  `TimeLimitExceededException` is thrown. A loft that spends its counted budget says `work` and `work-limit` where it
  said `time-limit`.
- **`Sew(faces, mergeCoplanar: true)`** is `Sew([.. faces], new SheetOptions { MergeCoplanar = true })`, the faces
  spread into the call.

These compile, or need only a rebuild, and behave differently:

- **Tolerances left out are null, not a number:** `PatchOptions.Tolerance` and the `tolerance` of the queries,
  `Hollow`, `ToSplines` and `FindMaximumFilletRadius` are `double?`. Reading one back gives null.
- **A tolerance you give is used as given.** `Patch` capped it at 1e-5 of the loop's size before.
- **A loft of two circles on one axis has one side face**, not two, and so has a `Straight` loft through more. A
  symmetric `Extrude` numbers its faces in another order. Models that keep a face's or an edge's number need making
  again.

### Results that change

- **A `Spline` with a tangent that has no `Weight`** has another shape, usually by a percent or two in length, and by
  up to a third. It used to change shape when it was turned. To keep the old one, give the tangent the `Weight`
  `Derivative(t, 1).Magnitude` read from the old curve at that point.
- **A part mirrored by `Moved`, `Located` or `placement * shape`** has a positive volume. Remove any `Reversed()` or
  `Math.Abs` that worked round the negative one: a `Reversed()` left in now turns the part inside out, with nothing
  said. Most mirrored sketches extrude the other way, and `Placement` no longer holds the mirror. "In detail" lists
  each case.
- **A `Sweep` with `Multisection`** keeps its sections' holes, which it filled in: two tubes gave a solid bar. Some
  sections with holes are now refused. Through several discs along a turning rail it is no longer thinner between them
  (2251 for a cylinder of 2356).
- **`Volume`, `Center` and the moments of a solid whose openings face each other**, a pipe without its ends, fail,
  where they gave a figure that meant nothing.
- **A loft to a point runs through its rail** wherever the rail leaves the section; it could miss by 2.9 mm, and report
  0.
- **`Offset` of a sketch** keeps every side and closes every corner whatever order its edges come in, or is refused.
- **`Edge.Reversed(true)`** of an edge already reversed now runs the other way from the edge it was given.
- **`TangentAt` where a curve comes to a stop** gives the direction it comes to there, not one made of rounding.
- **`FillOutline` with a closed curve given twice** makes one disc, not a disc of twice the area.
- **Default tolerances are smaller for most fillets, sweeps and shells, and larger for patches over 10 mm**, so volumes
  move in their last places and some results have more poles. The table is in the guide's tolerance section.
- **Edges state larger tolerances** where the old ones were too small, mostly on imported STEP models.
- **`new Text` with a missing font file** throws `ModelingException`, not `FileNotFoundException`; `Offset` with
  `JoinKind.Tangent` and `Extrude` along the profile's own X direction fail as results, where they threw.
- **`ImportGltf` counts a shared mesh each time it is placed** against `ReadLimits.MaxTriangles`, so a file may now
  pass it.
- **`ExportStep` keeps points nested in a compound:** the file reads back as an `Assembly`, where it was a `Sketch` or
  a `Curve` without them.
- **A 2D `Chamfer` leaves a circle's one vertex alone**, as `Fillet` does.

### New

- **`NetworkSurface`**: one face through a grid of crossing curves, exact by default, checked for folds, and tangent or
  curvature continuous to its neighbors where asked.
- **`PatchOptions.CurvatureTo`**: a patch that bends as the faces round it do.
- **`BridgeCurve`**: a curve joining two others, tangent or curvature continuous at each end, on their faces if asked.
- **`ProjectedCurve` and `SectionCurve`**: a curve projected onto faces, where two faces meet, and
  `SectionCurve.FromViews`, the 3D curve seen as one curve from above and another from the side.
- **Tolerances:** `ModelingTolerances` and `ToleranceRule`, one rule per kind of operation, set for a block with
  `ModelingTolerances.Use`; a `Tolerance` on fillets, sweeps, lofts, offsets and thicken; `AppliedTolerance`, what was
  used and why; the warning `modeling.tolerance-large`.
- **How sure a result is:** `shape.Assurance` on everything, `shape.Verify()` to measure or prove its edges, and
  `AssuranceOptions.Require` to refuse less than you ask for.
- **Sewing:** `Operations.Openings`, the holes left in a set of faces, each ready to `Patch`;
  `Operations.TangentChain`, the smooth run of edges through a picked one; `Sew` for faces of any surface; tolerances
  for `Enclose` and `Sew`.
- **`OffsetFaces`**: some of a solid's faces moved along their normals.
- **`ChamferMode.RollingBall`**: a chamfer given by a ball's radius.
- **Warnings where nothing was said:** sweeps that tilt, turn over, swell, crease or run past their sections
  (`modeling.sweep-…`), a ring loft that twists back, corners `Thicken` doesn't join, offset text that grows into
  itself, `ConnectEdges` given a branch, a `Polyline` that crosses itself, and open surfaces written to STL or 3MF.

### Fixed

Each of these gave a wrong result with nothing said, unless it says otherwise.

- **`Section` and `Project`** could lose part of the shape where the plane's origin was far from it.
- **A sketch `Fillet`** could fill in a hole; a 3D one could remove a boss whose foot's round touched a pocket's.
- **Lofts and sweeps that cross themselves**, or pass through their own end caps, could build, depending on their size
  and place. Those we know of are refused, but for the known faults below. Thin sweeps wrongly refused as crossing
  build.
- **Shells** that came back as the part itself, inside out or many times too thick are right or refused, and many
  refused because of a part's size or place now build.
- **STEP:** a cut ball could come back as the rest of the ball, and a closed rational loft as another solid.
- **Distances** to curved faces, and to faces with a corner inside, could be too long; `IsInside` could be wrong near a
  cleaned loft's faces, or take seconds.
- **Lengths and positions** on splines whose knots crowd together, or past a periodic spline's end.
- **A patch asked tangent** could state it was within 5.5e-7 of an edge with a narrow tooth it missed by 1.3e-3.
- **`Subtract` could run without end, deaf to cancellation**, on a small hole through a thin ring's rounded rim.

### Performance

- Faster: a symmetric `Extrude` (about 12 times), `FillOutline` (2 times), a box cut from a loft of two circles (5
  times), and Booleans on lofts and sweeps through circles or ellipses.
- Slower: thin sweeps along a closed spline (a median 1.28 times, for the check that they don't cross themselves);
  four-sided patches asked tangent (about 1 s, from under 0.5 s); splines of degree 5 and up, whose lengths and
  distances are now taken on every span (whole operations 2 to 4 times, the worst single measures far more); mirrored
  copies, each of which now copies its geometry; and STEP imports that heal what they read (about 1.3 times).

### Known faults

Silent: the result is wrong, `IsValid` is true and nothing is said. All but the last part of the STEP entry, and
an assembly's false clashes, were so in 0.12.1 too.

- **`PlacementAt` along the outer wire of a face that closes on itself** (a cylinder's side, a cone's, a torus) can face
  backwards, or across the wire, with nothing said, as the wire runs along the seam twice (kernel decision 3729). Use
  `CurveFrameMode.Frenet`, or the edges one by one; the outlines of flat faces are right. `TangentAt` given a cone's tip
  as a point can be across its side too: give the position, 0 or 1.
- **`Thicken`, `Hollow` and `Offset` can make walls that pass through each other** where two walls grow into a gap too
  narrow for both. One report's lofted wall, thickened by 3, passed through itself in 17 places. Most such parts come
  out right or are refused, so keep every gap wider than the two walls that grow into it.
- **A fillet or chamfer can remove a small boss or pin** that stands where the round goes. A box 20 x 15 x 10 with an
  upright edge rounded by 5, and then its top's edges by 3, loses a pin of radius 0.2 standing 1 in from the top's
  edge, with no warning. Add the pin after the fillet.
- **Offsetting a swept part** can leave edges further from their faces than they say (0.1 off for an offset of 0.05),
  where the path comes to rest in its middle, as a spline with a doubled control point does.
- **A sweep round a hairpin can pass through itself** where its section has corners and is turned a hair (1e-5 rad) out
  of square to the path. So can a sweep whose side folds through itself without reaching an end.
- **A loft whose parts run beside each other can overlap a little:** by up to 2.9e-3 for a `Straight` one along a
  hairpin 20 long with legs 2 apart, and by up to 2.9e-2 for a smooth one that touches along a corner of its section.
- **`Patch` can fold, or pass through itself**, across a loop that turns back on itself. One report also has a patch's
  area jump from 296 to 524 mm² as its loop turns past 210°; we haven't reproduced that one. Compare the patch's area
  with what you expect.
- **`Offset` of a sketch, inwards, can lose a piece.** A plate with a C cut out of it, offset by more than half the
  width of the C's mouth, loses what is inside the C.
- **`Offset` of a sketch with `JoinKind.Intersection`** can be wrong at a corner of two arcs whose circles, carried on,
  don't meet: there is no sharp corner to make. It can be off by a good part of the distance, or lose most of a small
  region. Use `JoinKind.Arc`.
- **`Project` of a face that crosses the workplane** gives only the part on one side: a 10 by 6 rectangle leaning 45°
  through it gives 21.2 mm² of 42.4. Move the workplane clear of the face.
- **STEP files from other systems in which a closed surface has no seam edge** are often read wrong, mostly stretched
  spheres and turned parts. `ImportStep` drops the color of a part made of several solids. New in 0.13.0: a turned
  rod's tip whose boundary the file writes backwards is read wrong (633.5 for 632.4), where 0.12.1 read it right.
- **`Fix`** gives some valid cut tori the wrong volume.
- **A cut by a very thin cylinder**, of radius about 2e-5 to 3e-4 mm, through a torus or a spline face can be wrong or
  missing.
- **A mesh can stray past the deflection asked for beside a corner of a curved face:** 0.32 for 0.2 in one case.
- **The mesh of part of a cone has triangles of no width** along each straight edge that ends at its tip (issue 131). The mesh
  is closed and its volume right, but another program may take them for faults. A whole cone has none.
- **A point inside a solid whose faces touch but aren't joined** is given its distance to the faces, not 0, where a compound
  holds the solid. Sew the faces first.
- **A point outside a few valid imported solids can read as inside**, and an assembly that holds one can show a false clash.
  The clash is new in 0.13.0: 0.12.1 never looked inside an assembly's solids.

Wrong, with something to see:

- **A Boolean of an ellipsoid and a ball** can leave the cut out. A ball scaled to 6 x 6.6 x 5.4, less a ball of radius
  1.3 at its side, gives 886.53 for 891.38 when the ball is at 190°, and is right at 150°. The only sign is the warning
  `boolean.not-splittable-edge`.
- **A solid built from faces that holds one face twice** counts it twice: a cylinder of 502.65 with its side given
  twice has a `Volume` of 837.76. Its `IsValid` is false. `Enclose` names a face given twice.
- **Offset text whose letters grow into each other** has an area up to 6% too large: `modeling.offset-faces-overlap`.

Refused or slow, though the result exists:

- **A `Multisection` sweep of sections with holes along a very irregular path**, such as a spline through random
  points, takes 15 s to 3 minutes, or is refused.
- **Some `Multisection` sweeps are refused as too tight** for their largest section, though it stands clear of the
  tight bend.
- **Rounds that just touch**, as those of a pocket's floor and of a boss's foot, are refused.
- **A cylinder with a flat along it, a D-shaped shaft, can't be hollowed** by 1 at a radius of 11.

### In detail

- **The check that a chamfer is on its distance costs far less round a rim with rounded corners; no result changes**
  (decision 3727). Chamfering the 20 edges round a housing's end took 5.2 ms and 6.4 MB in 0.12.1, 16.8 ms and 52 MB with
  the check, and takes 6.5 ms and 6.9 MB now.

#### Results change: closer fits

- **Rounds and sweeps are fitted more closely by default** (kernel decisions 3427, 3428; the rules are in "The
  tolerance policy"), so volumes, poles and pinned hashes of results with fitted rounds or sweeps move slightly. Each fitted
  face's tolerance now covers its distance from the true surface (a tube along a helix stated 1e-7 at 2.2e-5 off).
- **Fixed: a closed sweep whose path turns only slightly where it closes** (below the join tolerance, about 1e-4 rad) came
  back as made but invalid, its volume too large by the section's area times twice the corner extension. It is now right,
  and a sweep whose cleaning would make it invalid is kept as swept, with `modeling.not-cleaned`, never returned invalid.
- **Known limit:** a mitered sweep round a turn of about 1e-4 to 2e-4 rad whose section reaches 0.011 or less just past
  that turn is refused.

#### Added: how sure a result is, on the result

- **Every object carries its assurance** (`ModelShape.Assurance`, a `ShapeAssurance`, decisions 3430 to 3432): its
  class (`AssuranceClass` `Exact`, `Proved`, `Measured` or `Unverified`), the least sure of the step that made it and
  of the objects that step took in, with the figures, tolerances (`AppliedTolerance`) and checks (`AssuranceCheck`,
  `CheckBasis`) the step stated, and its inputs' assurances, carried as warnings are. It is what the operation already
  computed: reading it costs nothing. `Measured` is the largest a dense measure found, checked, never a guarantee.
  - Exact: the primitives of lines, planes, conics and quadrics (box, cylinder, sphere, the sketch primitives, lines
    and arcs, B-splines and Béziers of the poles given), an extrusion along a line, a revolution, rigid moves and a
    uniform scale of an exact object.
  - Measured: Booleans (their new edges' distances as the Boolean measured them), patches (the boundary's figure as a
    `FaceFigure`), network surfaces, lofts without rails.
  - Unverified: lofts with rails (a rail's `Strain` is an estimate), imported shapes, and every operation that states no
    figures yet (fillets, chamfers, offsets, sweeps, sewing): honest, not a guess. A kernel shape given where an object
    goes (a face selected from a part, an imported face) carries no class, so a result made from one reads `Unverified`:
    pass the object to carry its class.
- **`ModelShape.Verify()`**: the independent audit, run only when asked and cached on the object. Every edge's distance
  from its faces is proved (Taylor models, decision 3434) or measured densely, every face figure measured again by
  other code; a Boolean or an import whose edges are all proved reads `Proved`, a figure stated "at least" and measured
  densely reads `Measured`. A figure found understated, or an edge proved further from a face than its tolerance, is
  the warning `modeling.assurance-understated` and makes the class `Unverified`; an edge whose proof spent its budget
  is measured, and every edge left unproved (a near-tangent section, a surface the proof doesn't model, a spent
  budget) is said in the warning `modeling.assurance-downgraded`. Every edge end is checked against its vertex, and an
  invalid shape reads `Unverified` (`modeling.assurance-invalid`). A Boolean or import with edges Verify can't audit
  (wires, mesh faces) keeps its class as made. Cancellable.
- **`AssuranceOptions.Require`**: in a scope (`AssuranceOptions.Use`), a result weaker than required is refused with
  `modeling.assurance-below-required` (values `class`, `required`), judged on the outermost operation only; a bare
  constructor isn't judged, its `Make` form is.

#### Changed: edges' tolerances proved on more surfaces

- **The kernel's proof of an edge's tolerance now covers surfaces of extrusion and revolution, periodic B-splines,
  parabolas and offset curves and surfaces** (kernel decisions 3436–3439): a Boolean's section edges on such faces,
  stated `Measured` before, can be stated `Proved` by the assurance layer, or `AtLeast` where a point lies beyond the
  tolerance. The guide's "How sure a stated figure is" lists the kinds.

#### New

- **`BridgeCurve`** (replaces `BlendCurve`; kernel decisions 3442 to 3447): a G0, G1, G2 or G3 curve between any two
  points on curves (edges, wires or curve objects, at a fraction of their length or a point on them, ends or anywhere
  inside). At an end of a curve it carries on outward; inside one it follows the curve's direction, or the other way with
  `Flip`. `Weight` is a geometric tension (a multiple of the chord), the same however the curves are parametrized.
  `Report` measures both joins (gap, tangent angle, curvature and its rate of change), the largest curvature and the
  inflections. Refused, each with its code and figures: a point off its curve, an end with no direction or a corner or
  curvature break for the order asked, ends at one point, `Flip` at a curve's end, a bridge that crosses itself or has
  a cusp, and a join that misses Kerf's G2 rule (the loft's, now shared). About 0.6 ms a bridge.

#### Breaking changes

- **`BlendCurve` is `BridgeCurve`**, with no alias: `new BlendCurve(c0, c1, Continuity.C2, endPoints, weights)` is
  `new BridgeCurve(new BridgeEnd(c0, 1.0) { Weight = w0 }, new BridgeEnd(c1, 0.0) { Weight = w1 })`. C0, C1 and C2 are
  `GeometricContinuity.G0`, `G1` and `G2`, `endPoints` are the fractions 0 or 1, and a weight now multiplies the chord,
  not the curve's derivative. `BlendCurve`'s default `endPoints` were the closest pair of the two curves' vertices, so
  `BridgeEnd(c0, 1.0)` and `BridgeEnd(c1, 0.0)` stand for the default only where c0's end and c1's start are that pair;
  otherwise give the fractions of the closest ends. `docs/name-map/renames/0.13.0.tsv` lists it.

#### Results change

- **Fixed: `BlendCurve` was silently wrong in two ways** (kernel decision 3442). Given curve0's start or curve1's end,
  it ran back along the curve, a 180° cusp in the chain. With weights other than 1, it wasn't C2 (G2): the curvature at
  each end was off by the weight squared. `BridgeCurve` leaves outward at a curve's end and keeps G2 (and G3) at every
  weight, measured. Its curves differ from `BlendCurve`'s even at the default ends, as the tension is now geometric.
- **Fixed: a fuse or cut, cleaned, could leave an edge joined from spline pieces with a tolerance far above its
  inputs'** (the kernel's decision 3449): a tube on a reparametrised rational ellipse, cut and fused again, now keeps
  its caps' edges at 1e-7 (it was 0.0917, or the operation refused for tolerance growth at end weights 1e-3 and 1e3).
  Results with such edges change: their tolerances, their curves (C0 joints at the pieces' ends, the pieces' degree)
  and any pinned hashes.
  A chamfer or fillet on such an edge, now C0 at its pieces' joints as the input's edges were, can refuse loudly where
  it worked on the old glued curve (a chamfer of 1.5 on the tube's cap: "Unorientable shape", as on the unglued input).
- **Fixed: `DistanceTo` a face or an edge with a corner inside it could be silently too long** (the kernel's decision
  3454), such as a face extruded or revolved from a single spline with corners. Shapes without such corners give the
  same distances as before.
- **Results change: `Chamfer` along an edge whose curve isn't C2 is the same however the curve is parametrized, and on
  its length** (kernel decisions 3455-3456): ChFi3d's guide had been moved off such an edge (a rational circle or
  ellipse, as on an imported or lofted tube) by up to 0.06 on a part 10 across, so a chamfer of 0.3 came out 0.297 to
  0.315 wide and its volume depended on the curve's weights. Now measured, built again along the edge where off, and
  refused if still off. A chamfer refused so says why: the kernel's `fillet.off-distance` message, not "failed; try a
  smaller length".

#### Fixed

- **A sound loft was refused as folding, or built, by the last bits of a sine** (kernel decision 3460). Where a point
  of one section pairs with a point of another within a millionth of the way round of a knot of its spline, the loft's
  face now starts at the knot. Before, it started with a span so thin that rounding could turn the surface over in it, so
  the same loft could be built on Windows and refused on Linux (`construction.loft-folds`), or the other way round.
  The move is at most a millionth of the section's length, and `LoftReport.Seams` and `Connectors` state the point the
  solid has.
- **A sound loft along a centerline, far from the origin, was refused for straying from its rail** (kernel decision
  3463). The rail's deviation could be overstated by the rounding of coordinates of 10,000 mm and more, from twice to
  hundreds of times. Every deviation Kerf states or judges by the same dense measure (patches, networks, sections,
  projections, lofts) is now free of it.

#### Fixed: points inside a cleaned loft could read outside

- **`ClassifyPoint` and the Boolean volume checks read the right side of a solid whose cleaned faces cross a periodic
  loft's seam** (kernel decisions 3464 to 3466). The cut of `BooleanVolumeTests`' lofted jacket less its core, cleaned,
  has two such faces; a point 1.87 inside read OUT along one of the classifier's rays, which made the volume check refuse
  the clean. Measured on that cut and three variants of
  it, 300 random points each against the winding number of a fine mesh: 11 of 76,800 random rays read the wrong side
  before, and the classifier as it aims read 1 point of 1,200 wrong; none now.
- **Where the classifier can't prove a ray's crossings with a B-spline face it can't cut into patches** (a zero weight, an
  edge with no pcurve), the point is now UNKNOWN (`measurement.classification-unknown`) rather than silently IN or OUT.

#### Fixed: `IsInside` could take seconds on a part with a face past its surface's range

- **`IsInside` (and anything that classifies a point) fails at once with `measurement.classification-unknown`** where
  one face of the part leaves every line from the point unproved (a face whose pcurves run far past its surface's range,
  as in OCCT's `trj7_b1-ec-214.stp`), instead of after trying every line: under 0.1 s in place of 0.6 to 3.7 s a point
  once the part's classifier is kept (kernel decision 3467). The answer is the same. A caller can also bound a
  classification's time with `Cancellation.Use` and a token cancelled after its limit, which now stops it within a line.

#### Fixed

- **`DistanceTo` a part is 0 for what is inside it** (issue 146, kernel decision 3471). A cylinder of radius 4 inside a `Part` of
  radius 30 was 26 away, the distance to the part's skin, though 0 from `Solids()[0]`. **Such results change**, with those of
  `Distances`, `DistanceToWithClosestPoints`, `ClosestPoints` (the point inside, for both) and `OrderByDistanceTo`. For the distance to the skin, measure to the part's faces.
- **Fixed: distances to a face near its boundary or past a corner** (the kernel's decisions 3472, 3473, 3474 and
  3475). `DistanceTo` and the other distances could be wrong, too long or too short, on ordinary parts: 1 mm over an
  L-shaped plate, a few points read 18.028. They could also be too long near the edge of a face with a loose tolerance.
  Where the kernel can't tell which side of a boundary the nearest point is on (rare: a face with arcs of radius 10 km
  or more, say), the warning `measurement.distance-unproven` is raised as any other: thrown as `ModelingException`
  outside a step. The kernel's `Distance` gives the value with it.

#### Fixed: nearest points on B-spline faces

- **`Face.NormalAt(point)`, `Face.PlacementAt(point)` and the kernel's `Surface.Project` find the surface's nearest point
  where the kernel's projection gave a far one** (kernel decision 3479): a point on or near a B-spline, Bézier or offset
  face's boundary could take its normal or frame from a point up to millimetres away. Results where the projection was
  right are unchanged.

#### Breaking changes: report figures are Figures, with their basis

- **A report's figure that states how far a result is from what was asked is now a `Figure`** (`Value` and `Basis`,
  decisions 3483, 3484), from a `double`: read `.Value` for the number, `.Basis` for how sure it is. They are
  `PatchReport.Deviation`, `PatchEdgeReport.Deviation`, and in `LoftReport` `PairingDeviation`, the rails' `Deviation`,
  `ParameterSpread`, `CurvatureJump` and `Strain`, the centerline's `Deviation`, `Overshoot.Largest`, and the ends'
  `CurvatureFromRequested`, `CurvatureAlongSection`, `CurvatureFromRequestedBound` and `SectionMoved`. A list of point
  distances (`PointDeviations`), a smallest figure (`TightestRadius`) and an angle stay as they were.
- **The basis** is `Measured` (sampled on every knot span of every curve and surface it runs along, every local peak
  refined; decisions 3516, 3518), but for a rail's `Strain`, an `Estimate`; `Overshoot.Largest`, `Proved` where every
  cell of the loft is proved to keep within its sections (3595); a `SectionMoved` where nothing moved, an `Exact` 0; and
  an `Opening.Gap` whose sampling was capped, `AtLeast`. `Measured` is the largest found, never a guarantee.
- **A `Measured` figure includes a rounding allowance** (decision 3515): 32 ε of the largest coordinate of what was
  measured plus 8 ε of the figure. It is 7e-13 mm on a 100 mm part, and about 7e-9 mm 1e6 mm from the origin, so an
  exact result far out states its rounding rather than 0. Figures can be larger than 0.12.1's, as a peak between the old
  samples is now found; judgments against a tolerance use the figure as stated.

#### Fixed: a fillet that threw

- **`Fillet` no longer throws on a corner filling it can't bound** (decision 3485; see the kernel's CHANGELOG): the
  corner is said as unmeasured, with its tolerance.

#### New: curvature-continuous patches

- **`PatchOptions.CurvatureTo`** (kernel decisions 3486 to 3489): `Patch` made G2 to the faces round a loop, bending as
  they bend along its edges. Loops of three to eight sides, through the variational fill with a third-order energy. The
  curvature is measured along every edge asked, over every direction, relative to the larger curvature and one over the
  loop's size, and held to `PatchOptions.CurvatureTolerance`, **1e-3 by default**: an approximating fill can't reach the
  1e-6 that lofts and bridge curves are held to (the tests' holes reach 6e-7 to 3e-4). `PatchReport.CurvatureError`, and
  each edge's with the point where it is largest (`PatchEdgeReport.CurvatureError`, `CurvatureErrorAt`), say the figure.
  A patch past its tolerance, or a loop the fill doesn't take, is refused
  (`modeling.patch-not-curvature-continuous`); so is a corner where two faces asked bend differently (a filleted box's
  corner), or where an edge bends or twists unlike the face it meets (`modeling.patch-corner-overconstrained`, reasons 3
  and 4). About 0.4 to 2.7 s a patch.

#### Results change: patches

- **A four-sided loop asked tangent (`TangentTo`) is the variational fill**, not the degree-3 plate (decision 3487):
  `Report.Construction` is `Variational`. On square holes in quadratics it is 10 to 100 times tighter in angle (1.6e-5°
  to 3.9e-5° against 0.00014° to 0.00185°), and slower: 0.8 to 1.4 s against 65 to 470 ms. A loop the plate refused as
  unsettled (a cylinder's seam wing with a bowed edge) is made. The plate is tried only where the fill refuses, never
  because of the time taken (3698).
- **Fixed: a `Patch` asked tangent could understate how far it is from a narrow feature** (decision 3573): a tooth of a
  few short knot spans on a boundary edge fell between the 128 even points the measures took, and the patch was built
  stating 5.5e-7 or less where it was 1.3e-3 from the edge. Every measure is now taken on every knot span; such loops are
  refused (`modeling.patch-inexact`) with about the tooth's height.

#### Fixed: an edge's distance to a curved face could be too great

- **Distances between an edge and a B-spline, Bézier or other curved face are now the least ones** where the kernel's
  curve/surface search used to stop at a further pair (kernel decision 3495): on random cubic curves against bicubic
  patches, 21 of 150 least distances were too great, by up to 2.37, and two curves crossing a patch were reported 0.39
  and 0.16 apart. Booleans gain the same way: an edge that touches a face within tolerance, which the search missed, is
  now found (one more vertex where it splits the edge).

#### Faster

- **Cutting, fusing or intersecting a part whose faces are rational B-splines** (a loft or sweep through circles or
  ellipses, an imported NURBS part) spends far less time testing edges against faces (kernel decision 3433): that part of
  a 6 mm box's cut into a one-face loft through ellipses is 40 times faster. The results are the same.
- **Booleans on many-faced parts** (decisions 3566 to 3568): the 81 cuts of a perforated plate take about 7% less time,
  with the same results bit for bit.
- **`ModelShape.Verify()` proves its edges side by side** (decision 3497), with the same figures on any number of
  threads.

#### Results change

- **Booleans, sweeps and faces made on a wire's plane state their edges' tolerances at least at their measured distance
  from their faces** (kernel decision 3500): a few edges' tolerances rise, by up to 0.8% in the Booleans of
  OCCT's corpus and by more in some sweeps and pipes, whose samples can miss a peak between them; so `Verify` no longer
  finds them understated.
- **A flat face lying along a cylinder's or a cone's seam can be drafted** (kernel decision 3504): a cylinder cut in half
  at its seam refused the draft of its flat face, as the edge moved off the seam kept a stray curve on the round face.
- **A sweep no longer throws an `ArgumentException` where its faces' fit ends in very narrow spans** (kernel decision
  3505): it is refused where the faces cross and builds where they don't.

#### Changed

- **Fixed: an edge's stated tolerance could be under its real distance from its faces, with no warning, where its curve
  or a face's surface is a spline of degree 5 or more with many spans** (kernel decisions 3507, 3508). A narrow bump
  was passed by; every span is now looked at. Fillets on such splines read their edges' bends on every span
  too. Splines of degree 4 and less are unchanged.
- **Fixed: `Loft` could give a wall and a volume that are wrong, or an extra face, with no warning, between sections with
  such a spline cut on one and whole on the other** (kernel decision 3510).

#### Changed: a loft through coaxial circles is one face round, on its exact surface

- **Breaking (face counts): a loft whose sections are circles on one axis, each band straight along the loft (two
  circles, or a `Straight` loft of circles), has one side face round on the exact cylinder or cone, with a seam line**
  (decisions 3511, 3512, 3514), as OCCT's ThruSections and other CAD systems make it, where 0.12.0 cut it into two
  faces at least (decision 2712); each section's edge is its circle, holes of such sections too. A loft of two circles
  has 3 faces, 3 edges and 2 vertices (4, 6 and 4 in 0.12.0), and a box cut from it takes a fifth of the time. Saved
  models that name such a loft's faces or edges by index need to be made again.
- Other loops without corners (ellipses, offset circles, closed splines, smooth lofts of coaxial circles, whose exact
  surface would be a surface of revolution: a Boolean on it can cost three times as much) can be joined into one
  B-spline face exactly (each step the same surface, no fitting, smooth across), but that is held back in 0.13.0
  (decision 3513): the kernel's shell can't yet open some such faces with `Hollow`, so they keep 0.12.0's faces.
- `LoftReport.LateralFaces` (new, `LoftLateralFaces`: `Split`, `Joined`, `Revolved`) says which happened, and
  `HoleChain.LateralFaces` for each hole. `LateralFaceCount` is 1 where the faces are one round.
- New info `modeling.loft-faces-split`: a loft whose joined faces didn't make a valid result is made split, and says so.
- The pairing warning `modeling.loft-pairing-approximate` now says where as "between joined points N and N + 1 … of the
  width between them" (was "in face N … of the face's width").

#### New: network surfaces

- **`NetworkSurface`** (kernel decisions 3530 to 3542): one face through a grid of curves, `sections` across and
  `rails` along (build123d's `make_gordon_surface`), in any order and either way round; closed sections make a tube.
  Each section must cross each rail once: a double crossing (`modeling.network-not-grid`), a gap past a tenth of the
  tolerance (`modeling.network-curves-miss`) and closed curves whose seams don't line up
  (`modeling.network-seams-misaligned`, 3523) are refused before building, every bad pair at once, with indexes, the
  gap and a point.
- **The surface is measured and proved.** It is measured against every curve, on every knot span, both ways (3546,
  3548, 3521), and refused past its tolerance (`modeling.network-inexact`); proved free of folds and self-crossings by
  the kernel's `Surfaces.Folds` (3624), and one the proof can't settle is refused (`modeling.network-folds`,
  `modeling.network-not-proved`), never built unproved; a cell bulging past a quarter of its diagonal from its Coons
  patch is warned of (`modeling.network-ripples`). `Report` gives the deviation, corner gap, ripple, poles, and each
  curve's place and direction.
- **`NetworkSurfaceOptions.Fit`** (3547): `NetworkFit.Exact` (the default), at the curves' own degree for lines and
  splines (3526) and for arcs of one kind (3549), and exact for mixed weights too, at a higher degree (3520): a 6 x 6
  network of 11-point splines is 48 x 48 poles of degree 3, about 0.15 s. `NetworkFit.WithinTolerance` (3543 to 3546)
  refits each curve on knots its family shares: 27 x 15 poles, about 50 ms, warned `modeling.network-approximate` with
  the measured figure. `NetworkFit.ExactElseApproximate` fits only where the exact construction misses a family.
- **Tangent or curvature continuous at its boundary** (3522): `TangentTo` and `CurvatureTo`, faces along the boundary
  curves. The surface is then the variational fill of the four boundary curves through the inner ones: approximate
  (`Report.Exact` false), held within the tolerance of every curve, its angle and curvature error measured along each
  boundary curve; not met, it is refused (`modeling.network-not-continuous`). A closed network, or one whose boundary
  isn't four curves meeting at their ends, is refused. About 1 to 2 s for a 4 x 4 network closing a gently curved hole,
  4 to 16 s for strongly curved ones.
- **Networks too large to build** (more than 250,000 poles) are refused, `modeling.network-too-complex`: at once where a
  lower bound shows it (3524), otherwise after building. A cancel or a time limit stops the build (3525).

#### Fixed: the direction of a cone's outline at its tip

- **`TangentAt` at an end of the outer wire of a cone's side**, and `PlacementAt` there with `CurveFrameMode.Frenet`, were
  across the side, not along it, with nothing said, for about one pointed cone in six, `Cone(1, 0, 1)` among them (kernel
  decision 3729; since 0.12.0).

#### Fixed: shells, offsets and hollows

- **`Hollow` with an opening could refuse a right shell** (`modeling.offset-failed`, "couldn't be confirmed either way") where a
  point it checked was nearest the opening's rim, by the last digits of the solid's sizes: about one in 25 of a loft
  through ellipses (kernel decision 3728).
- **A shell the kernel made as its input, inside out, or many times too thick or too thin is right, or refused** (kernel
  decisions 3551, 3557, 3693). Seven ellipses lofted to square ends, hollowed outwards by 0.3 with the top open, came
  back as a valid solid of 7891 where the wall is 849.6; a plate 10 by 10 by 1 hollowed outwards by 1 passed with a wall
  half as thick as asked, with only the warning `offset.unverified`.
- **OCCT's CHE900 part is hollowed wherever it is and whatever its size** (kernel decision 3553): it was refused moved by
  0.1 mm at a hundred times the size. Shown for that part at thirty sizes and places.
- **A failed shell or offset is made again on a scaled copy** (kernel decisions 3631, 3554): 400 to 800 across, a small
  part scaled up and a large one down by a power of two, then scaled back and checked at its own size; the info
  `offset.scaled` says so. A box 1e-3 mm across hollowed by a tenth of its side failed, and now builds. Every shell that
  builds at its own size is unchanged.
- **`Hollow`, and `Offset` with openings, of a solid whose side is one closed B-spline face with a seam** (from files,
  mostly) failed "The thick solid isn't valid: Intersecting wires", and now shells as the same shape cut in two does
  (kernel decision 3689).
- **Known fault, not new, and silent: walls that don't fit a gap can pass through each other, or through themselves.**
  Two walls that grow into a gap too narrow for both can do so. Check that every gap and inside radius is wider than the
  walls that grow into it.

#### Faster: small operations

- **`FillOutline` is about twice as fast** (decision 3559): its check that no edge given was left out of the face no
  longer measures distances for an edge the face holds on the same curve (four lines: 1.15 ms, now 0.63 ms). The faces,
  edges and errors are the same.
- **Every operation's record of what it made reads its result's and inputs' sub-shapes with less work** (decision
  3560). The records, tags and `Select` answers are the same.

#### Results change: `FillOutline`, and symmetric extrusions

- **Fixed: `FillOutline` with a closed curve given twice made a disc of twice the area**, valid, with no diagnostic
  (decision 3562). The two circles were chained at their seams into one wire of two edges. The duplicate is now
  dropped, as a line given twice is, and the face is the disc. Also changed:
  - the very same closed edge given twice was refused with `modeling.loop-touches-itself`; it is now the disc;
  - two different closed curves meeting at their seams (a circle of radius 10 and one of radius 5 inside it, touching
    at the seam) made one face of the two discs' areas summed; now the second is left out
    (`modeling.curves-left-out`), as a concentric circle is;
  - any closed loop given with an extra edge between two of its points (an arc, its diameter and the circle's other
    half; a square and a diagonal; two triangles sharing an edge) said `modeling.loop-not-closed`; the loop is now
    found, and the extra edge is said to be left out (`modeling.curves-left-out`);
  - where the extra edges lie along that loop (an arc, its diameter, and the diameter again in two halves), they aren't
    left out, as edges along a loop never were, so what was refused is now the face (the half disc).
- **Fixed: `FillOutline` could drop a curve that only touches the loop at a few points, or a straight edge beside a
  near-copy of it** (decision 3564). A closed spline through eight points of a circle, with the circle, made the
  spline's disc and dropped the circle silently (it is 0.113 off the spline between them); a rectangle's top given as a
  line and again as a spline with a spike 0.1 wide dropped the line. Whether an edge lies on another is now decided
  exactly, not by sampling: the same line, the same circle or ellipse, or the same spline definition (poles, weights and
  knots, either way round), with its range covered. Both are now said to be left out (`modeling.curves-left-out`).
  - **Results change:** a duplicate that is the same curve but defined differently (a spline fitted again, a circle
    given as a spline, a line given as a spline of more than two poles) is no longer dropped: it is said to be left out,
    and the message says it runs between the same ends as the loop's edge but can't be shown to be the same curve, so
    give one of them. Duplicates made the same way (the same circle, arc, ellipse or spline twice, either way round, or
    turned about the circle's center) still make the face.
- **Changed: a symmetric extrude is now built as one prism** (decision 3563). This applies to one face
  extruded both ways by an amount, untapered, cleaned, and needing no clean: lines and circles square to the extrusion,
  no two edges in line. It used to be two prisms fused and cleaned.
  - About 12× faster: `Extrude(rectangle, 15, both ways)` 9.7 ms → 0.8 ms.
  - The same solid: volume, area, counts, validity and `Select.New`/`Select.Last` are unchanged.
  - **Results change: the order of its faces, edges and vertices (and some faces' orientation flags) changes.** Every
    geometric selector resolves to the same face or edge as before. A pick by number on a saved
    symmetric extrude may now name another face: regenerate kept files before 1.0, as with the loft face-count change.
  - Tapered, unclean, several-face and to-a-face extrusions, and profiles the clean would merge, are built as before.
- **Fixed: distances to an edge on a closed (periodic) spline that starts elsewhere than the spline does** (the kernel's
  decisions 3569 to 3572). `DistanceTo` could be silently too long, mostly for closed polylines held as splines, as some
  STEP files have them. A distance from such an edge to another edge or a face no longer raises
  `measurement.distance-unproven` without cause.
  From a point to such an edge of a few spans, `DistanceTo` takes up to 3.7 times as long (0.12 ms for 0.03 ms), as it is
  now proved like any other edge's.

#### Fixed

- **Fixed: a Boolean, run in parallel as by default, could rarely give a vertex a smaller tolerance than run serially**
  (kernel decision 3574), when two of its parallel steps raised the same vertex at the same moment. Results no longer
  depend on the threads' timing. No Boolean in the tests was seen to change.

#### Changed

- **Fixed: `Subtract` could run without end, deaf to cancellation, on a small round hole through the rounded rim of a
  large thin ring** (kernel decision 3577). It now finishes (up to two minutes on the case found, a ring of radius 500
  with a rim round of 0.05) with the right result, and stops within a fraction of a second of `Cancellation` being
  asked. No other cut's result changes.
- **Fixed: `Fillet` could return a part with a boss missing**, valid and with no warning, where the round of a pocket's
  floor and the round of the boss's foot just touch (kernel decisions 3578, 3579). It is now refused
  (`modeling.fillet-failed`); with the rounds apart it builds as before. Fillets are also checked for a volume that
  moved the wrong way for their edges (concave edges only add, convex only take), and chamfers for the same on edges
  between flat faces.

#### Changed: a loft's proofs bound their own rounding

- **The proofs that a loft doesn't fold or cross itself, and that a Curvature end holds, bound their rounding rigorously**
  (decisions 3589 to 3591, 3592), at its faces' normals, tips, caps and creases, and take an elementary face's radii
  and axis with their rounding. No loft that built before is refused.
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
- **New: a chamfer by a ball's radius, `Chamfer(part, edges, r, new ChamferOptions { Mode = ChamferMode.RollingBall })`**
  (decision 3598). The chamfer's face goes through the contacts of a ball of radius r rolled along the
  edge: r · tan(θ / 2) on both faces between planes, two contacts at a knife edge, and on an edge whose angle changes
  along it, Kerf's fillet of r with each section's arc replaced by its chord. A second length or an angle is refused.
  The guide's chamfer section says how the two conventions relate.
- **New: `OffsetFaces(part, faces, distance)` and its shorthand `part.OffsetFaces(faces, distance)`, some of a part's
  faces moved along their normals** (decision 3599). Other CAD systems' Offset Face, a push or pull: the faces beside
  them follow along their own surfaces, a round beside a moved face keeps its radius, and the rest stay where they were.
  A boss's wall moved out 1 takes the round at its foot with it (27863.065452, the closed form). What can't be built is
  refused, saying why; a face of another part is the selection's fault. On a part of several solids it moves the one the
  faces are on and keeps the others; its distance must be more than 1e-7 from zero. A `RollingBall` chamfer's failures
  give limits as the ball's radius.
- **Fixed: `Fillet` 1e8 from the origin** and `Hollow` 3e6 and 1e8 from it (kernel decisions 3600, 3602), which failed
  at every tolerance.
- **Results change: were refused. `Chamfer(part, edges, length, angle, reference)` whose length runs past the reference
  face's end onto a round tangent to it is built, the angle measured from the reference face** (Kerf decision 3604).
  On a straight edge between planes whose flat ends at a straight edge along it onto a convex round, the chamfer's face
  goes through the contact on the round at the angle from the flat. It failed `modeling.chamfer-failed`; elsewhere it
  still does. The guide's chamfer section says so.
- **A `ChamferMode.RollingBall` chamfer whose ball runs past a flat onto a round tangent to it rolls on** (Kerf decision
  3605): on a wall 4 thick rounded 3 on its far top edge, a ball of 1.5 builds 1454.709780. Where the ball can't roll
  on (no smaller than the round, both sides past their flats) it fails, saying why.
- **Results change: were refused. `Fillet` and `Chamfer` past both faces' ends beside a straight edge between planes are
  built with the `fillet.past-face-end` warning saying it runs past both; a notch with a shelf under the contact is the
  round less the notch** (Kerf decisions 3607 to 3609). Past both is where both faces are past their ends at the same
  place along the edge; elsewhere it's past one at each place, as before. Past one or both, one that would take the
  whole of the section beside the corner at an end of the edge (removing the part's end) is refused; past one it was
  built, warned only as past a face's end (on 0.12.0 too). The notch gets no warning unless the round cuts into its
  floor (`fillet.through-wall`).

#### Fixed: lofts and sweeps that cross themselves

- **`Loft` and `Sweep` of a shape crossing itself could build valid**, depending on its size and place
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decisions 3610, 3622): a loft through circles along a
  helix reaching its next coil was refused at the origin and built 1e6 from it and at 1e3 times the size; one along a
  hairpin whose legs run side by side built with its legs overlapping by up to 1.5e-4 of its size. The kinds tried are
  now refused at every size and place, and their clear neighbors build.
- **Thin sweeps refused as crossing themselves where they don't now build** (kernel decision 3688): a square of 0.2
  offset 0.6 along a closed spline, and L, U and polygon sections, were refused at some tolerances and built at others.
  The check stops at a cancel or a time limit.
- **Known fault, not new, and silent: a ruled loft's overlapping legs can still build valid** (kernel decision 3622). An
  example: a ruled loft through circles along a hairpin 20 long, its legs 2 apart, the circles turned 37° so that the seam
  is off the line where the legs touch, builds with its legs overlapping by up to 2.9e-3, and is refused at 9.9e-3. A
  smooth loft can miss too where the parts touch along a corner of its section or at its end ring (up to 2.9e-2), or where
  it closes on itself in a crease of 120° or more and crosses itself beside it. Leave parts of lofts that run beside each
  other more room than that.
- **Slower:** thin sweeps along a closed spline take a median 1.28 times as long as in 0.12.1, for the check; the worst
  single sweep takes 3.2 times as long (3623).

#### New: sewing

- **`Operations.Openings(surfaces, EncloseOptions?)`** (kernel decision 3613): the openings left where faces are sewn
  together, each an `Opening`: its free edges in order (the edges given, so a picked edge finds its opening with
  `Opening.Contains`), its `Loop` as one wire that `Patch` takes as it is, and its largest `Gap` to another opening's
  edges (for the only opening, to its own other edges) with the point (`GapAt`), measured on every knot span
  (decision 3617). A seam left open is two openings whose gap is its width, a slit one opening whose gap is its width; a
  missing face is an opening with a large gap.
- **`Operations.TangentChain(within, picked, tolerance = 0.5°)`** (decision 3615): the run of edges through a picked
  edge, each carrying on smoothly from the last, as a wire: a slot's rim from one of its edges. It stops where no edge
  carries on, or more than one does.
- **`EncloseOptions.Tolerance` and `SheetOptions.Tolerance`** (decisions 3611, 3714): the gap to sew within; null for
  the larger of 1e-6 mm and 1e-9 of the diagonal of the faces' box, so anything up to 1 m across sews as before.
- **`modeling.sew-tolerance-raised`** (decisions 3612, 3617, 3713, 3632): `Enclose`, `Sew`, `Openings` and the sheet
  operations warn, with the gap and where, when the sewing closed a gap past the edges' own tolerances, or left an edge
  further from its faces than the tolerance it had: that edge is raised to 1.1 times its measured deviation (values
  `raised`, `distance`, `raised-tolerance`, `along`, `past-asked`). A raised tolerance widens later Booleans' fuzz:
  features under about ten times it near the edge may be lost. Where 1.1 times the deviation is past the sewing tolerance,
  can't be measured in full, or the raised shape isn't valid, it is refused, `modeling.sew-inconsistent` (3619).
- **`modeling.enclose-open` gives each opening** (decision 3613): its message lists them, with each one's largest gap
  and the tolerance that would close the smallest (ten named, the rest counted); an info `modeling.enclose-opening`
  follows for each, carrying its loop, `edges`, `gap` and the point.

#### Breaking changes: `Sew`

- **`Operations.Sew(faces, mergeCoplanar)` is `Sew(surfaces, SheetOptions?)`** (decision 3614): it takes any shapes
  holding faces, and faces of any surface (it took only planar and cylindrical faces). `Sew(faces, mergeCoplanar: true)`
  is `Sew([.. faces], new SheetOptions { MergeCoplanar = true })`: a list of faces is spread, as a list of `Face` isn't
  one of `IShape`. Planar and cylindrical faces sew as before.

#### Results change: sewing

- **`Sew` given no faces fails `modeling.no-faces`** (decision 3614): it returned an empty sheet.
- **`Enclose` names a face given twice** (decision 3611), which was refused as "1 shell and 0 faces on their own".
- **`Enclose` takes faces that meet tangentially along an edge** (decision 3616): a fully filleted cube's own faces, and
  a corner patched tangent to its fillets, were refused.

#### Results change

- **Imported STEP models state honest edge tolerances** (kernel decisions 3627, 3628): the healing's edge fix measures
  the curves it keeps on every knot span, and the read checks every edge's tolerance against that measure, raising the
  understated with the warning `exchange.tolerance-raised` (or `exchange.tolerance-understated` past the read's largest
  tolerance). Imported edges that claimed to lie within 1e-7 of their faces while 0.3 mm off now say so.
  An imported edge whose curve on a face lies so far off that no tolerance should state it (further than ten times
  its size and 1 mm) is left not SameParameter and said, `exchange.curve-off-edge`.

#### Fixed

- **Fixed: a cut ball could come back from STEP as a different solid, with no warning** (kernel decisions 3639 to
  3642). A sphere with a corner, a box, a hole or another sphere cut out of it came back as the rest of the sphere in
  about half of all orientations. Some cuts in stretched spheres, and in parts turned from a spline that meets its
  axis, did so in every orientation, and so did holes in such parts away from the seam. Files from other systems that
  hold only 3D curves could be read wrong in the same way. The files Kerf wrote were right: read them again. **Still
  open:** files from other systems in which a closed surface has no seam edge can be read wrong, mostly stretched
  spheres and turned parts; so can a few cuts in wedges of a ball and parts turned through less than a full turn,
  where the file lacks 2D curves; a hole that touches the seam at a single point can read as not valid, its volume
  right; a very small part cut along its seam can read as not valid with a wrong volume (0.0140 for 0.0169); and a spline
  surface from another system whose ends miss each other by 1E-7 to 1E-3 can, with a hole in it, be read as the inside
  of the hole.

#### Fixed: STEP

- **A solid with a closed rational B-spline face whose end weights differ** (a loft joined round its loop, a
  reparametrised sphere) exported to STEP and imported again was another solid, or an open shell, silently (kernel
  decisions 3645, 3646, 3643): 6583.89 for 6470.58. It is now read as written, and Booleans and `Clean` across such a
  face's seam give the right face (3718).
- **A STEP solid that reads back open** (its shell isn't closed in the file) comes with the kernel's warning
  `exchange.solid-not-closed` (decision 3644), where the import said nothing.
- **Fixed: a kernel loft whose surface pinches or folds exactly on a row of the fold check's samples was made
  silently** (kernel decision 3647). It now fails with `construction.loft-folds`. Kerf.Modeling's `Loft`
  (`ControlledLoft`) has its own proof and is unchanged.
- **Fixed: a `Sweep` or kernel loft whose side passes through one of its own planar caps was made silently** (kernel
  decision 3648). A guided multi-section sweep of a square to a circle whose side poked 0.005 through the circle's face
  now fails with `construction.sweep-folds`. A sweep whose side folds through itself without passing through a cap (a
  square to a circle along a path ending in the circle's plane, 6.981 held where 23.862 is right) is still made, as in
  0.12.0.
- **Fixed: a multi-section `Sweep` of a face and a point dropped the point without a word**, sweeping a cylinder (785.4)
  where the cone (261.8) was asked (kernel decision 3650). The point is now the sweep's tip at its start or end. A
  point anywhere else, with curve sections, or in a sweep that isn't multi-section, throws an `ArgumentException`
  (curves with a point threw the kernel's "The shape is null").
- `FillOutline` and `FindRegions` with a curve given more than once (a circle twice or reversed, a circle in arcs with
  the whole circle, a square twice) are pinned by tests: one face of the right area (kernel decision 3649; fixed by
  3562).

#### Changed

- **Fixed: `Section` could lose material, or all of it, with no warning** where the plane's origin was far from the
  object, or where the object was away from the document's origin and the plane leaned (GitHub issue 103, kernel decision
  3651). A section is now whole wherever in the plane its origin lies.
- **Fixed: `Project` could lose part of a face with no warning**, or fail `modeling.nothing-projected`, where the
  workplane's origin was far from what was projected (kernel decision 3651).
- **Fixed: a `Spline` with a tangent changed shape when it was turned** (GitHub issue 104, kernel decision 3652). A
  tangent with no `Weight` now has the same length however the points and it are turned together. **This changes existing
  splines** whose tangent has no weight and lies along no axis, and most splines in space with one along an axis; flat
  splines with tangents along the axes, splines without tangents, and those whose tangents all have weights are the same.
  The tangent becomes one to two times as long, never shorter; the length of the curves tried changed by 1.6% in the
  middle case and 33% at most. A changed spline can bend tighter than before, so a shell or fillet that only just fitted
  may now be refused. To keep the old shape, set the tangent's `Weight` to the old curve's speed at that point, which
  0.12.1 gives as `Derivative(t, 1).Magnitude` on the edge's curve, `t` being the point's parameter.
- **Fixed: a `Spline` through two points with a `TangentTo` or `TangentToFace` condition** took its direction there from
  rounding, or failed with `modeling.spline-tangent-undefined`; it now starts from the line between the points (kernel
  decision 3652).
- **Fixed: `ReferencePoints.Intersections` and `Intersection` could give a crossing half-way round a closed edge**, off
  the face, where the edge crosses the face at its own start (GitHub issue 105, kernel decision 3653). A closed curve
  projected onto faces could also pass as lying on a face it leaves away from its start.
- **Fixed: `Fillet` on a sketch could fill in a hole with no warning, or fail**, where a smooth joint's edges both run
  backwards (GitHub issue 106, kernel decision 3654). A smooth joint is now left alone whichever way its edges run.

#### Fixed: mirrored placements and open solids

- **`Moved`, `Located` and `placement * shape` with a placement that mirrors give a sound part** (kernel decision
  3659), with the original's volume, not its negative: the faces are mirrored, as `Mirrored` mirrors them. Tags and
  what made each face are kept. The copy's geometry is its own, no longer shared with the original. **Upgrade notes.**
  These change without an error or a warning in code that mirrors with `Moved`, `Located` or `placement * shape`:
  - **`mirroredByPlacement.Reversed()` now turns the solid inside out.** It was the way round the fault. The volume is
    negative, `IsValid` is still true, and a later Boolean gives a wrong result with nothing said. Remove the
    `Reversed()`, and any `Math.Abs` on the volume.
  - **`Located(Placement.Identity)` no longer undoes a mirror.** The mirror is in the geometry. Keep the original, or
    mirror again.
  - **`shape.Placement` no longer holds the mirror**, so `other.Moved(shape.Placement)`, or a placement relative to it,
    doesn't mirror. Keep the mirroring placement in a variable of its own and use that.
  - **`Located(p)` after a mirror puts the part somewhere else.** It moves the part by the difference from the placement
    it has, and that no longer holds the mirror: after `Moved(mirror)` and `Located(mirror)` it is the one from before
    the mirror (a kernel shape's is the identity after `Located(mirror)`). A part at (30, 0, 0), mirrored across x = 0
    by `Moved` and then `Located` at the identity, was at (0, 0, 0) and is at (-60, 0, 0). The old
    `part.Moved(mirror).Located(p)` gave the part at `p` *not* mirrored: write `part.Located(p)` for that. For a
    mirrored copy at `p` write `part.Located(Placement.Identity).Moved(mirror).Located(p)`.
    `part.Located(p).Moved(mirror)` mirrors `p` too.
  - **Most mirrored sketches extrude the other way.** A `Rectangle`, sums and differences of sketches, and those moved
    or cleaned, turn over with the mirror, as `Mirrored` turns them. Extruded by 5 after a mirror across a plane square
    to its own, a `Rectangle` went to z = -5 and goes to z = +5; after one across its own plane it went to z = +5 and
    goes to z = -5; a slanted mirror changes it too. `new Sketch(face)` and a bare `Face` go the way they did. To be
    sure of the side for any of them, give it: `Extrude(sketch, 5, new ModelExtrudeOptions { Direction = new Vector3D(0,
    0, 1) })`.
  - **In a mirrored `Assembly`, a part held twice or more has another placement than one held once.** Repeated parts are
    mirrored once and placed, so each one's `Placement` is its mirrored place, with a turn; a part held once keeps its
    placement from before. At (30, 0, 0), mirrored across x = 0, that is (-30, 0, 0) against (30, 0, 0), and
    `Located(Placement.Identity)` takes them to x = 0 and x = -60. Read a part's position from its shape (`Center()`),
    not from `Placement`.
  - **Two `Moved` by one mirror aren't equal**, and a face or edge of the original, moved, isn't found in the mirrored
    part. Mirror once and reuse the result; use tags or `FacesMadeBy`, which are kept, or the mirrored part's own faces.
  - **Each mirrored copy costs a copy.** 200 mirrored `Moved` of a 406-face plate took 0.1 ms and take 2.9 s and 202 MB;
    a STEP file of 50 of them went from 1.6 MB to 110 MB. Mirror the part once, then move that copy to each place: those
    share. A mirrored `Assembly` does so itself for the parts it holds more than once.
- **`Assembly.WithChildren` on an assembly of wires under a mirror mirrors the children it is given** where one has
  faces, so the parts and the shape are in one place.
- **`Volume`, `Center` and the moments of a solid whose openings face each other fail** (kernel decision 3658), such as
  a pipe without its ends, where they gave a figure; as those of a solid open on one side did. Unsewn faces that meet
  still have a volume.

#### Fixed: sweeps through several sections, and along a rail, that came out wrong with nothing said

- **Fixed (results change): a `Sweep` through several discs along a turning rail was thinner between them** (kernel
  decision 3660; issue 118): two discs of radius 5 under a rail turning 30° made 2251.0 for a cylinder of 2356.2. So did
  discs whose own seams were turned against each other, in any frame. Three or more discs in a row with their seams apart
  may now have fewer faces, and some that were refused (`construction.sweep-folds`) build.
- **Fixed (results change): a `Sweep` with `Multisection` filled its sections' holes** (kernel decision 3664; issue
  114): a tube of 4 and 2 came out a full bar. Each hole is now swept through its partners in every section. Sections
  whose holes differ in number, or a section with holes running to a point, are refused (`modeling.sweep-holes-differ`),
  as are holes that can't be told apart, or that wind round a closed path into each other's places
  (`modeling.sweep-holes-ambiguous`). **Some sections with holes that swept before, as solid bars, are now refused**
  with `construction.sweep-failed`: where a hole runs into another or out through the side between the sections, and,
  round a closed path, where the holes come too near each other or the side to be shown apart, by four times the error
  the swept surfaces' fit reached.
- **New warning `modeling.sweep-runs-on`** (kernel decision 3661; issue 116): a sweep through several sections runs on
  past its first and last to the path's ends, and now says how far at each. The shape is as it was.
- **New warnings along a rail** (kernel decision 3663; issue 117): `modeling.sweep-tilted`, with the angle, where a
  `Rail` leans the section by more than 1°, as under `Up`; and `modeling.sweep-turns-over` where the rail passes so near
  the path that the section turns by 90° or more within a length of path as long as it reaches. The shapes are as they
  were.
- **New warning `modeling.sweep-overshoot`** (kernel decision 3662; issue 115): a sweep through several sections swells
  past the larger of two neighbors, or narrows below the smaller, by more than 5%, or by more than 1% where a rail's or
  an up direction's frame turns between two alike, with the size and where; or a wall between the outline and a hole, or
  two holes, thins by more than 5%. The shape is as it was. Circles that had to be swept with their seams as given
  (issue 118) always say how far they swell or thin.
- **New warning `modeling.sweep-creases`** (kernel decision 3665; issue 121): a sweep through several sections round a
  closed path creases where the path starts and ends, and its shape depends on where that is; past 0.1° it now says so,
  with the angle. The shape is as it was.

#### New

- **A closed loft that must twist back says so** (kernel decision 3668): `modeling.loft-ring-twists-back`, a warning,
  where the last gap of a `Closed` loft turns over 10° further than its two sections would alone, with both twists: four
  squares each 22.5° further round twisted back 67.5° in the last gap, which lost a fifth of its volume, and nothing
  said so. The loft is as it was.
- **`Thicken` says where faces meet at a corner it doesn't join** (kernel decision 3669):
  `modeling.thicken-corner-not-joined`, a warning with the edges, a point, and the gap outside the corner or how far the
  slabs' ends stick out inside a sharp one. The result is as it was.
- **`Offset` says where a sketch's faces grow into each other** (kernel decision 3673):
  `modeling.offset-faces-overlap`, a warning with the faces, the area they share pair by pair, and that of the gaps an
  outline closed round. The dot and stem of an i did so, and the gap an e's mouth closes round, which is a face, not a
  hole. The result is as it was. A sketch with a great many such pairs is told the least there is.

#### Fixed

- **A loft to a point follows a rail wherever it leaves the section** (kernel decision 3666). One that met it between
  two corners was left out, 2.86 mm from the loft in one case, and its report said a `Deviation` of 0. **Such lofts
  change**: they now run through the rail. The same goes for tags on a loft from one section to a point. A lone rail at
  a smooth place of the section (a circle, or where a rounded rectangle's side runs on into its corner) reaches half way
  round it there too, as between two sections; where the section already had a joint or its seam there, it reached all
  round.
- **A rail the loft doesn't run along is refused, never reported as followed** (kernel decision 3667):
  `modeling.loft-inexact`, with how far off the nearest edge starts.
- **`Offset` of a sketch keeps every side and closes every corner, whatever order its edges are given in** (kernel
  decisions 3671 and 3672). A profile with a Bézier or B-spline side could lose it, or come out with a gap as wide as
  the distance, and be called valid. Such results change; what can't be made whole is refused, `offset.incomplete`. With
  `JoinKind.Intersection` such profiles now offset outwards too, where they mostly failed. A few inward offsets that
  were right are refused too. **Still wrong with nothing said, as before:** a sketch offset inwards until a hole closes
  round part of it loses that part (a plate with a C cut out of it, by more than half the C's mouth, loses what is
  inside the C); and with `JoinKind.Intersection`, a corner of arcs whose circles don't meet past it, which has no sharp
  corner to make, can be off by a good part of the distance.
- **`ExportStl` and `ExportThreeMf` warn of an open surface, and `ExportGltf` draws one from both sides** (kernel
  decision 3670): `exchange.surface-not-closed`. Closed solids are written as before.

#### Changed

- **Fixed: `ExportStep` lost a point nested in a compound with a face or a curve**, with no warning (GitHub issue
  129, kernel decision 3674). Such a part reads back as an `Assembly` with its points as a part without a colour, as it
  did where the point wasn't nested; it read back as a `Curve` or `Sketch`, without the point.
- **Fixed: `Edge.Reversed(true)` of an edge that was already reversed ran the same way as the edge it was given** (GitHub
  issue 124, kernel decision 3677). **This changes its result for such edges**; a forward edge's is the same.
  If you turned such an edge a second time to work round it, drop that second turn.
- **Fixed: `TangentAt` where a curve comes to a stop at its end** gave a direction made of rounding, or failed with
  `modeling.not-measurable` where the speed came out exactly nought: the free end of a `Spline` through two points with a
  tangent at the other alone, or of a `Bezier` whose last two control points are one. It is now the direction the curve
  comes to there, so a piece trimmed from such an end and a sketch filleted there are right (GitHub issues 124 and 128,
  kernel decision 3676).
- **Fixed: `Trace` of a path that starts along Z** threw out of the operation. Its faces now lie in the path's own
  plane, or the XZ plane for a straight line.
- **`ImportGltf` says what it passes over** (instances, skins, morph targets, hidden nodes, unknown extensions), and
  `ReadLimits.MaxTriangles` counts a shared mesh at every place it stands, so **a file whose copies pass the limit is now
  refused**; raise `MaxTriangles` in the read's limits to read it (GitHub issue 126, kernel decision 3679).
- **New warnings, on models that are built as before** (GitHub issues 123, 124, 125 and 128):
  - `Sweep` of a section that starts more than 1° off square to its path (`modeling.sweep-tilted`, kernel decision 3675);
  - `ConnectEdges` given a branch or an edge twice (`modeling.edges-branch`, `modeling.edges-repeated`), `Trace` of a line
    that leaves its plane (`modeling.trace-not-flat`), and a `Polyline` that doubles back or crosses itself
    (`modeling.polyline-crosses-itself`; kernel decision 3676);
  - `Thicken` with a `NormalOverride` that doesn't say which side is up (`modeling.thicken-side-unclear`, kernel decision
    3678);
  - a 2D `Chamfer` of a smooth joint, where it cuts a flat (`modeling.chamfer-smooth-joint`, kernel decision 3682).
- **New note, which needs no attention**: a `Spline` through two points with a tangent at one stands still at the other
  (`modeling.spline-end-stops`, kernel decision 3676).
- **New note, which needs no attention**: a `SurfaceLoft` between two points is a closed shell
  (`modeling.loft-surface-closed`, kernel decision 3678).
- **Failures that were exceptions** (GitHub issue 128): `Offset` and `Hollow` with `JoinKind.Tangent`
  (`offset.join-refused`), `Extrude` along the profile's own X direction (`construction.no-volume`, as for any other
  direction in its plane), and `Text` with no file at
  its `FontPath` (`modeling.text-failed`, where `new Text` threw `FileNotFoundException` and now throws
  `ModelingException`: catch that instead, whose inner exception is still the other; kernel decisions 3680 to 3683).
- **A 2D `Chamfer` given a circle's one vertex leaves it alone**, as `Fillet` does, so a sketch with round holes can be
  chamfered at all its vertices (GitHub issue 128, kernel decision 3682).

#### Fixed: sweeps reaching a bend's center

- **A sweep whose section reaches the centre of a bend, and not past it, builds** (kernel decision 3684), where it was
  refused as `modeling.sweep-too-tight`: a disc round a bend of its own radius is a horn torus there, valid, its volume
  and area Pappus's. Within 1e-7 of the centre, either side, is
  at it, and `SweepReport.TightestRatio` is 1; past it by more is still refused. A section a millionth inside the centre,
  which was refused too, builds.

  | Section and bend | Before | Now |
  |---|---|---|
  | Disc of radius 5 round a bend of radius 5 | `sweep-too-tight` | builds, 3758.44 = π r² L |
  | Disc, off-centre disc, diamond reaching the centre of a bend of radius 10, 45° to 360° | `sweep-too-tight` | builds, Pappus |
  | Diamond's corner 1e-8 to 1e-6 inside the axis, or 1e-7 past it | `engine.null-object` (past: `sweep-too-tight`) | builds, Pappus |
  | Disc 1e-6 inside the centre | `sweep-too-tight` | builds |
  | Disc 3e-7, 1e-6 or 1e-3 past the centre | `sweep-too-tight` | `sweep-too-tight` |
  | Rectangle with its side on the axis, an open bend | `sweep-too-tight` | fails building (`construction.sweep-failed`), as it does 1e-6 off the axis |
- **Fixed: `Length`, `PositionAt` and `PlacementAt` on a spline whose knots crowd within a few units in the last place
  (toward 1, or about 0.5) were silently wrong** (kernel decision 3685): 1.2% of the length on a degree-9 wave, and
  0.325 mm along a line joined after it. They are now right, on periodic splines and offset curves too (`PositionAt` on
  a periodic one was 2e-3 off), as are a `Rail` sweep's guide and a
  multi-profile sweep's sections along such a path. An
  edge with no 3D curve with such spans is refused with a `ModelingException`, saying which span.
- **Results change: were wrong. `LengthBetween` on a periodic spline over a range outside its period** gave 0 for a
  whole turn over [1.5, 2.5] and half a turn over [0.5, 1.5] (kernel decision 3687). It is now measured turn by turn.

#### Fixed: `IsInside` on a solid damaged to 1e300 threw an `ArgumentException` that blamed the caller

- **`IsInside` and the other point classifications no longer let a zero-norm `ArgumentException` out of the kernel on a
  solid with a face damaged out of proportion** (kernel decision 3691): it read as the caller's misuse. Where the point
  can't be decided they throw the documented `ModelingException` with `MeasurementDiagnostics.ClassificationUnknown`, as
  for any undecided point.
- **`IsInside` never lets an unexpected kernel exception out** (kernel decision 3692): where the kernel's classifier
  fails, it throws its documented `ModelingException` (`ClassificationUnknown`), carrying the kernel's warning
  `measurement.classification-failed` that names the fault. Cancellation still throws `OperationCanceledException`.

#### Breaking changes: no time limits, and no time options

- **Kerf has no time limits of its own** (kernel decisions 3694 to 3699). A result depends only on its inputs, never on
  how busy the machine is. Removed, with no alias: `ModelLoftOptions.TimeLimit` (20 s by default), `PatchOptions.Timeout`
  and the code `modeling.patch-timed-out`. Bound the time with a token, or with `Cancellation.Within(TimeSpan)`: a limit
  reached throws `TimeLimitExceededException`, never a refusal. `docs/name-map/renames/0.13.0.tsv` lists them.
- **`ModelLoftOptions.WorkLimitScale`** (1 by default): the loft's proofs (folds and crossings, Curvature ends) have one
  counted work budget for the whole loft, every build and weight trial, in place of the 20 s clock; a budget spent
  refuses the loft `modeling.loft-not-proved` with the values `work` and `work-limit` (was `time-limit`). The scale
  multiplies every one of the loft's proof budgets.
- **The chamfer's refusal for work** says "couldn't be built within its work budget of N steps; … raise
  ChamferOptions.WorkLimitScale" in place of the time limit's message.

#### Results change: lofts refused only for time or work

- **Lofts the 20 s limit refused on a loaded machine** now build on every machine; one whose proofs need more than the
  budget is refused alike everywhere.
- **Lofts of many spans are no longer refused only because the fold proof ran out of work** (decision 3580). Its budget
  was 100,000 halvings, which a face of many spans spends without finding anything (a road surface of 8 sections with
  points 2 mm apart needs 109,822); it is now 32 halvings for each of the loft's patches where that is more, up to
  400,000. That road loft builds (2.2 s). A loft the proof can't settle is still refused, within a few seconds.

#### New: the tolerance policy

- **`ToleranceRule(FeatureFactor, PartFactor, Floor)` and `ModelingTolerances`** (decisions 3700, 3708): every default
  tolerance is `max(Floor, 50 ε × the largest coordinate, min(PartFactor × part size, FeatureFactor × feature size))`, one
  rule per operation type (`Sewing`, `Fillet`, `Chamfer`, `Sweep`, `Patch`, `Network`, `Curve`, `Offset`, `Loft`, `Query`,
  `ExportDeflection`, `Search`), with no ceiling. `ModelingTolerances.Use(tolerances)` sets them for a block, as
  `Cancellation.Use` (async-local; other callers never see it); a tolerance given to a call wins over the scope, the scope
  over `ModelingTolerances.Default`.
- **`modeling.tolerance-large`** (decision 3725): a default over `WarningThreshold` (1e-3 mm) is warned of where the
  result's measured deviation doesn't show it held closer, or the operation states none; it carries `deviation` where one
  is stated. A tolerance given is never warned of.
- **`AppliedTolerance(Value, ToleranceTerm Term)`** (decision 3702): what a result applied and which term set it
  (`Given`, `Floor`, `NumericFloor`, `Inputs`, `Part`, `Feature`), on the patch, sweep, loft, network and curve reports.
  Operations with no report (fillet, chamfer, offset, hollow, thicken, `Enclose`, `Sew`, `Openings`) state a default in
  the info `modeling.tolerance-applied`; `AppliedTolerance.From(diagnostic)` reads it back.
- **Per-call tolerances** (decisions 3704, 3705, 3429): `ModelFilletOptions` (new, on `Operations.Fillet` and
  `part.Fillet`), `ModelSweepOptions`, `ModelLoftOptions` (its inner fits), `ModelOffsetOptions` (3D offsets and hollows)
  and `ModelThickenOptions` each have a `Tolerance`, honored as given; null for the default. A chamfer's is the kernel's
  `ChamferOptions.Tolerance` (3709). A round between curved faces stops improving near 1e-6 and fails, loudly, when asked
  much tighter.

#### Breaking changes: tolerances

- **`PatchReport.AppliedTolerance` is an `AppliedTolerance`**, from a double: read `.Value`.
- **`PatchOptions.Tolerance` is a `double?`, and a tolerance you give is used as given** (decision 3540). It was capped
  at 1e-5 of the loop's size, so `Tolerance = 0.1` on a 10 mm loop applied 1.4e-4 and refused a gap it should have
  closed.
- **Defaults that changed** (decisions 3703 to 3707):
  - patches: `max(1e-6, 1e-5 × size)`, no ceiling, from `min(1e-4, 1e-5 × size)`: loops over 10 mm are held looser (a
    28 mm loop to 2.8e-4), under 0.1 mm to 1e-6 where they asked less;
  - fillets: `max(1e-7, min(1e-7 × part, 1e-5 × radius))`, from 1e-4 (a 10 mm part to 1.7e-6), at more poles;
  - sweeps: `max(1e-6, min(1e-7 × part, 1e-5 × reach))`, from 1e-4 of the sections' reach;
  - 3D offsets and hollows: the offset rule (its feature the thickness), from OCCT's 1e-4; thicken from 1e-5;
  - lofts' inner fits: `max(1e-7, 1e-9 × size)`, from 1e-7: unchanged under 100 mm;
  - queries (`WithValue`/`WithoutValue`, `ParallelTo`'s planar tolerance, the `BoundingBox` predicates, `IsInside`,
    `Touch`, `ConnectEdges`, `Edge`/`Wire.IsGeometricallyEqual`, `Edge.FindIntersections`/`FindIntersectionPoints`,
    `CommonPlane`, `Frame3D.Contains`): `double?`, null for `max(1e-6, 1e-9 × size)`; unchanged under 1 m but
    `ConnectEdges` (was 1e-9) and `WithValue`/`WithoutValue`, whose size is the value compared (areas over 1000 mm²,
    volumes over 1000 mm³ matched within 1e-9 of the value, was 1e-6). `IsNear`, `FacesIntersectedByAxis` and
    `FindIntersectingChildren` keep 1e-5, 1e-4 and 1e-5 mm³ as floors and grow with the size past 10 m, 100 m and
    1e4 mm³; the `Selector` records alike;
  - `ToSplines`: `double?`, null for 1e-5 of the shape's size, at least 1e-6, from 1e-3;
  - mesh exports (STL, glTF, 3MF): `max(0.01 mm, 1e-5 × diagonal)` where no deflection is given;
  - `FindMaximumFilletRadius` and `FindMaximumChamferDistance`: `tolerance` and `maxIterations` are nullable; by default
    the search runs to `max(1e-6, 1e-3 ×` the size found`)` in up to 40 halvings, from 0.1 mm in 10;
  - `shape.Hollow(faces, thickness, tolerance)`: `double?`, null for the rule, from 1e-4.

#### New: curves on faces, and where faces meet

- **`ProjectedCurve`** (kernel decisions 3719 to 3723): a curve (an edge, a wire or a curve object) projected onto
  faces, along a direction (`ProjectionOptions.Direction`, both ways) or square to them (the default), as one edge.
  Where it leaves the faces the curve ends (`Report.Start`, `Report.End`); where it falls into separate curves (front
  and back of a cylinder, a gap) `Near` chooses one, or they are refused with each curve shown
  (`modeling.intersection-count`, value `branches`). The edge is a cubic B-spline, one piece per face and per edge
  given, measured afresh against the true projection (`Report.Deviation`): unless exact it warns
  `modeling.curve-approximate` with the figure, and past its tolerance it is refused (`modeling.curve-inexact`). Nothing
  on the faces is `modeling.projection-misses`. It never crosses a hole or gap longer than about twice the tolerance.
  About 13 ms for a circle onto a plane or a cylinder.
- **`SectionCurve`** (decisions 3637, 3719 to 3723): `SectionCurve.Make(faceA, faceB)` is the curve where two faces
  meet, its pieces joined, measured by its distance to the true curve; `Near` chooses among several. Faces that only
  touch, lie on each other, or meet too nearly tangent to place the curve are refused (`modeling.intersection-tangent`).
  `SectionCurve.FromViews(curveA, directionA, curveB, directionB)` makes the 3D curve that looks like a plan from one side
  and an elevation from the other; `Report.Start` and `End` say how much of the first view it covers. About 3 ms for a
  plane through a sphere and 14 ms for a plan circle with an elevation line.
- Both take a `Tolerance`; null for `max(1e-6, 1e-5 × size)`. **`modeling.curve-tolerance-unmet`** (3703, 3518): a curve
  asked tighter than it reaches, but within the default, is given as close as it reaches, with this warning.
- Far from the origin they are as accurate as at it; a tolerance finer than the coordinates can hold (1.1e-6 at 1e8) is
  refused `modeling.curve-inexact`, naming that floor (3600, 3601).
- The guide's **bridge surface** recipe, a `SurfaceLoft` with `Curvature` ends on two faces, is tested between curved
  faces: G2 to 1e-15.

## 0.12.1

0.12.1 is 0.12.0 with fixes to two false refusals a user hit, each a failure where the result was right: a cut by tools
that touch each other face to face, and a loft whose sections' knots nearly coincide. Some lofts paired by
`LoftPairing.ArcLengthThroughout` that fell back to pairing as made are now paired evenly, as asked, with other volumes.
Nothing else changes.

### Fixed: false refusals

- **A cut by several tools that touch each other face to face is made again** (kernel decisions 3424 and 3425):
  `Subtract` with tools that touch where they cross the part, as a groove and a joint running from its side, failed
  `boolean.section-edge-lost` in 0.12.0 though its result was right (0.11.0 made it). The kernel's check now reads the
  piece of the section the touching tools share where it lies, and still finds a section edge lost where tools touch.
  With many touching tools the check is no longer slower than the cut (400 boxes: 8.3 s in the check, now 0.3 s).
- **A loft that couldn't run into itself was refused as `modeling.loft-not-proved` where two sections' knots
  nearly coincide** (kernel decisions 3422 and 3423). The face across the sections takes both sections' knots, and
  where two lie a billionth apart it has a sliver of a span whose sides the fold proof's search could never part ("two
  parts of it come within 0.12 mm of each other"). Whether a loft had one was chance, so the refusal came and went with
  the spacing of a spline's points (a road surface's height profile, refused at 2, 3, 4, 5 and 16 mm, built at 8). The
  proof now shows the face one-to-one over the two parts together, and such lofts build, with every interpolation. A
  face of very many spans (eight sections of 161 points) can still spend the search's budget and be refused
  (kernel decision 3423). Faces that really run into themselves are refused as before.

### Results change

- **Some lofts paired by `LoftPairing.ArcLengthThroughout` now keep that pairing** (kernel decision 3422).
  Before, the fold proof couldn't separate two patches of their faces that lie very close together, so it refused the
  evenly paired loft. The loft then fell back to pairing as made and warned with `modeling.loft-pairing-approximate`
  (`fell-back` 1). The proof now handles such patches, so these lofts are built paired evenly, as asked, without that
  warning. Their volumes change accordingly: for five ellipses turning a third of a turn, 6,034.32 mm³ as made becomes
  6,017.20 mm³ paired evenly.

## 0.12.0

0.12.0 is the release for Swarf, the CAD app over Kerf, and for lofts. There is one loft, `Loft`, that follows a
centerline, rails and tags, ends tangent or curvature-continuous (proved), at a point or on faces with holes, and says
how far it strays; `Patch` fills a closed loop, tags name what a feature needs, and wire frames give points, splines
with tangents and curves joined. Sweeps are measured before they are built and return their report. More results
that came back as a success while wrong are now right or fail (fillets and chamfers that run into the part, Booleans
and splits near a seam, measures of parts whose edges' tolerances grew, `PlacementAt` on reversed edges), and nothing
in this package crashes Swarf where `PlacementAt` overflowed the stack. To upgrade, rebuild against the breaking
changes below (the loft's and the sweep's new forms are the larger part), then read the new codes and warnings. The
kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In detail" names its decision.

### New

- **One loft:** `Loft(sections, ModelLoftOptions)` returns `Result<LoftedPart>`, its `Part` and its `LoftReport`
  (what was joined and how, `Overshoot`, `PoleCount`, `LargestDegree`); `SurfaceLoft` lofts open or closed wires into
  one shell (`LoftedSurface`). Its options: `Centerline`, holding the loft square to a curve, with tilted sections;
  `Rails` (`LoftRail`, `RailsByHeight`); `Tags` and connectors; `Start` and `End` as a `SectionCondition` (`Free`,
  `Perpendicular` with a taper, `Tangent`, and `Curvature`, a G2 end proved by Taylor models); `Interpolation`
  (`LoftInterpolation.Smooth`, `Straight`, `NoOvershoot`) and `CornerPairing` (`Matched`, `DrawingOrder`). Faces with
  holes and a point at either end are lofted.
- **Patches:** `new Patch(boundary, options)`, a surface across a closed loop, tangent to faces where asked, with its
  report (`PatchConstruction.Variational`, a trimmed degree-5 fill for loops of three and of five to eight sides, or
  the plate), and `Operations.Enclose`, faces of any surface sewn into one solid.
- **Tags:** `part.WithTag("lid", face)`, `WithTags` and `WithoutTag` name vertices, edges and faces, carried through
  the operations, found by `Tagged("lid")`, `TaggedFace` and the selector step `Selector.Tagged`;
  `curve.WithTag("drill", edge, 0.25)` tags a point along an edge.
- **Wire frames:** `ReferencePoints.Along` (by arc length) and `ReferencePoints.Intersections(edge, face)`, certified;
  `new Spline([new SplinePoint(p) { Tangents = [...], Weight = w }, ...])`; `Curve.Join(elements, smoothAt)`.
- **Sweeps with their report:** every `Operations.Sweep` returns `Result<Swept<T>>`, the shape and its `SweepReport`
  (the frame, the largest twist and tilt, the closing twist, the tightest bend and the corners);
  `ModelSweepOptions.Frame` (`ModelSweepFrame.MinimalTwist`, the default, or `Up(axis)`) and `Corners`
  (`SweepCorners`).
- **Whose a failure is:** the argument exceptions Kerf.Modeling and Kerf.Sketching throw are their own types,
  `Whose.Caller` by `Diagnostic.Whose`; an info (`Severity.Info`) is carried as a warning is, never thrown; a carried
  warning is the same `Diagnostic` instance on every object that carries it.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic (or warned only, where said).

- **Fillets and chamfers that run into the part:** a round wider than a wall beside its edge, over a hole, past the end
  of a face, over a shallow notch or a blind pocket, or a chamfer by a distance and an angle onto a tangent round
  (25.7 mm³ off on a fin): each right, warned `fillet.past-face-end` or `fillet.through-wall`, or refused
  (`modeling.fillet-failed` or `modeling.chamfer-failed`).
  `FindMaximumFilletRadius` on a shelled box's top edge gave 42, which cuts through the 2 mm wall: now 6.81.
- **Booleans and splits:** with the `Offset` or `Hollow` of a part turned from a `Bezier` or an arc (since 0.10.0);
  a Boolean whose result lost an edge where the inputs' faces cross fails `boolean.section-edge-lost`; with a plane
  face a few tolerances from a seam the sliver between them was lost at small scales, and is right; `Split` by a plane
  near a torus's seam gave a sliver for `Keep.Bottom`, and splits by a face or shell now prove their pieces and tell
  their sides from their own faces.
- **Measures and boxes:** `Volume`, `Area`, `Center` and the moments of a part whose edges' tolerances grew (5e-4 to
  9e-4 low on a holed plate split at 1e-3), of B-spline faces with crowded knots (1.9% short), and `DistanceTo` a
  B-spline edge with crowded knots (0.042 too long) are right; `Bounds()` of a trimmed sphere, torus, revolved or
  lofted face is tight (`new Box(40, 40, 40) & new Sphere(25)` gave ±25 for ±20).
- **Lofts:** a Curvature end given no weight could balloon to z = 418,096 for sections 10 mm across: it is shortened
  and warned `modeling.loft-end-shortened`; lofts that stray more than 5% past their sections now warn
  `modeling.loft-overshoot`; `CornerPairing.Matched` joined rounded sections off their corners (Gridfinity's foot
  0.89 mm³ short): exact now; a loft whose side left a cap the wrong way is refused.
- **Positions along a wire:** `PlacementAt` with the Frenet frame on a wire holding a reversed edge pointed against the
  wire; a wire starting at a degenerate edge (a cone's side) gave NaN; on a polyline with a repeated point, or a
  B-spline with knots crowded at its end, it overflowed the stack and took Swarf down.
- **Points on a face:** `Face.IsInside(point, tolerance)` on a loose face called anything more than 1e-12 off it
  outside; `Operations.FullRound` far from the origin refused a face it now rounds.
- **Sweeps:** each silent wrong volume found (a sweep that folds, a section too large for its bend, a transformed
  corner) is refused, made right or said; a face with holes is swept as the outer sweep with its holes inside.
- **Files:** `ExportStep` of a turned or extruded face whose basis curve is trimmed short of the face wrote it cut
  short.

### Breaking changes

These no longer compile or link; each says what to do instead.

- **One loft:** `Operations.ControlledLoft` is `Operations.Loft`, `ControlledSurfaceLoft` is `SurfaceLoft`; the old
  `Loft(sections, ruled, clean)` and `Loft<T>` are gone (`ruled: true` is
  `new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }`, and the solid is `.Value.Part`); `LoftEnd` is
  `SectionCondition`, `LoftEnd.Normal` `SectionCondition.Perpendicular`; `LoftReport` has two new required members,
  `Interpolation` and `Overshoot`. `docs/name-map/renames/0.12.0.tsv` lists them.
- **Sweeps:** every `Operations.Sweep` returns `Result<Swept<T>>` (read `.Value.Shape`); the path is an `IShape1D`
  (pass the curve, not `curve.AsShape()`); `ModelSweepOptions.Frame` replaces `IsFrenet`, `Normal` and `Binormal`, and
  `SweepGuide` is gone; `Corners` replaces `Transition`, and the transformed corner is gone;
  `SweepReport.ProfileExtent` is `TightestExtent`, `SweepCorner` is `SweepCornerReport`;
  `ModelingDiagnostics.SweepFrameChanged` is gone.
- **Selectors:** `Selector.Apply` and `Selector.For` take the object (`IShape`), not a kernel `Shape`.
- **Splines:** `Spline(points, tangents, tangentScalars, periodic)` and its `Make` are removed: put each tangent on its
  `SplinePoint`; `BlendCurve`'s `tangentScalars` is `weights`.

These compile but behave differently; each says what to do.

- **Sweeps' defaults:** the minimal-twist frame, and corners refused by default (`modeling.sweep-corner`);
  `PlacementAt` and `Placements` default to `CurveFrameMode.MinimalTwist`, so a section placed on a path lies in the
  frame the sweep carries it in. Figures on 3D paths move (35.556907 to 35.556833 for a rounded rectangle along a 3D
  spline).
- **Lofts:** corners are matched by shape, and the same however a loft is drawn; by arc length throughout, sections are
  fitted within 1e-8 mm; a `Straight` loft's faces are planes, cylinders and cones where they lie on one, as 0.11's
  ruled loft made them; options that conflict fail `modeling.loft-options-conflict`, not an `ArgumentException`;
  `SectionCondition.Curvature`'s weight is `double?`; a section's index in a loft diagnostic counts a point given first.
- **Positions along a reversed wire** follow its orientation, and a reversed edge's `Positions` and `Placements` run from
  its start.
- **Exceptions:** `Operations.BoundingBox`, `Extrude` and `Fillet` return a failed result where an `ArgumentException`
  escaped; `Fillet2D` of a wire that isn't planar throws a `ModelingException`, so a `catch (ArgumentException)` no
  longer catches them; `new Torus(…)` throws `ArgumentException` unless its minor arc runs forward by more than nothing
  and at most 360°.
- **`Face.IsInside(point, tolerance)`** on a loose face reads the point's distance against the tolerance.

### Performance

- **Quicker, with the same results:** `PositionAt` on a stiff spline in milliseconds, not up to 0.9 s; `DistanceTo`
  a B-spline of many poles 18 times; a loft along a long centerline in seconds (about 8 s at 1,000 poles, where it took
  98 s or more); a split by a face costs less than in 0.11.0 on every case measured.
- **Slower, or a figure that steps, for right answers (the owner's rulings):**
  - Lofts' joins (`CornerPairing.Matched` on smooth sections): a smooth join is joined to its partner where the
    curvature changes by a tenth or more (|Δκ|/max|κ| > 0.1) and the shorter feature either side turns at least a
    degree (Δκ·ℓ ≥ 1°); equal counts are judged by the mean offset, unequal ones by the farthest. Any threshold leaves
    a step where a section crosses it: a rounded rectangle lofted to one whose sides shrink below the degree (radius
    9.91 to 9.915) steps 67.0 mm³ (0.45%), and one near the switch to matching at radius 8.25 about 2.3 mm³ (0.016%).
  - Lofts measured for how far they stray (`Overshoot`): a vase with square ends about 1.27 times, circle to square
    to circle 1.18 times; lofts without rails allocate about 0.6% more, for the rails' machinery.
  - Measures of parts whose edges grew: a Boolean result's first `Volume` 0.12 to 0.27 ms more; a split by a plane of
    a part whose edges already grew 13% to 22% more. Splits by a face, checked: `Keep.Top`, `Bottom` and `Both` up to
    about 60% more on a holed plate, mostly the validity check, and `Keep.All` 1.27 to 1.32 times.
  - `PlacementAt(0)` in the minimal-twist frame 0.19 ms on filleted straight runs, where Frenet takes 0.04 ms; a
    placement further along up to about 2.4 times Frenet's.
  - `boolean.made-again-closed` is an info where `exact` is 1 or every gap left is within tolerance, and a warning
    otherwise: nothing slower, a severity that changes.
  - The kernel's: fillets' face check (a shell's top edge about 5%), sections proved against missed contacts (1.3 to
    1.6 times on a part against a moved copy), bug30790.step's `Bounds()` 3.2 times: see its CHANGELOG.
- **Against 0.11.0, whole models** (the release bench on a quiet machine, the kernel's
  `docs/benchmarks/2026-12-16-f5d4cccb5.md`): times are level or better; allocation is 2% to 9% higher on the users'
  cases (chamfer-housing +9.4%, collapse-housing +6.6%, fuse-detent +5.7%, the enclosures and the shaft gauge's exact
  run +2% to +3%), and the kernel's loft of three circles 12.5% more. Bento's examples: see the kernel's CHANGELOG.

### In detail

- **Results change: were wrong. Booleans with the `Offset` or `Hollow` of a part turned (or extruded) from a `Bezier` or
  an arc are right, and the result keeps the tolerance asked outwards** (Kerf 0.12.0, decision 3145; since 0.10.0). A
  box placed on the floor of a bowl turned from a Bézier and shelled outwards lost the floor's slab: `Intersect` gave
  -71.37 where the shell (7126.21) is the answer, an arc side -200.69, all successes. The shells' edges were 0.83 loose
  where 1e-4 was asked.
- **Results change: convention.** Such shells' volumes move by parts in 1e7 to 1e6, as the wall past the rim is carried
  on exactly; they were right before to within that.
- **New warnings:** `offset.tolerance-grown` from `Offset` and `Hollow` where the result is far looser than the tolerance
  asked, and `boolean.loose-input` from `Add`, `Subtract` and `Intersect` (not `Split`) where an input is loose beside its size: the result may be wrong
  within ten times that tolerance of the inputs' surfaces, which the check can't see (decisions 3146 and 3147).
- **Results change: were wrong.** A Boolean of loose inputs whose result only the loose tolerance could excuse, and one
  whose result holds a solid turned inside out, fail with `kerf.invalid-result` (decision 3148). `Offset` of a
  `Cylinder` with its top and side open, intersected with a box over half of it, gave an empty part, a success, where
  314.16 is right; a shell less a box whose top was 1e-5 below its rim gave a part of volume -0.0316.
- **Results change: were wrong. `Area`, `Volume`, `Center` and `MatrixOfInertia` of B-spline faces with knots crowded
  closer than 1e-12, and `DistanceTo` from a point to a B-spline edge with knots crowded within 1e-9 of an end, are
  right** (kernel decisions 3152 and 3154): an area was 1.9% short and a distance 0.042 too long, silently.
- **Results change: were wrong. The same holds where the face's knots crowd in V or at both ends** (kernel decision
  3156), and a NURBS conversion of a face whose bounds lie a hair outside its surface's knot range no longer throws
  where the knots crowd anywhere (kernel decision 3155).
- **Results change: were wrong. `Bounds()` of a part with a trimmed sphere, torus, revolved or lofted face is tight**
  (kernel decision 3170): `new Box(40, 40, 40) & new Sphere(25)` gave ±25 in x and y where the part is ±20, and
  `CheckedBounds` called it known; a sphere with a hole that misses its seam (`new Sphere(25) - Ry(new Cylinder(5, 60))`)
  was ±25 in y where it is ±24.49. Where the tight box can't be proved, `CheckedBounds` says so and `Bounds()` measures it.
- **Results change: were measured. A torus face that wraps round both its periods** (a torus with a hole through its tube) **has a known, tight box** (decision 3170, round 3): it was reported and measured from a mesh, about 140 times slower. A sphere octant's box, whose extremes lie at its corners, is known too.
- **Results change: were loose, called known. A part whose faces are revolutions with extremes on their edges** (STEP from other systems, OCCT's bug30790.step) **is now `Enclosure` or measured, and its `Bounds()` slower** (decision 3170): base boxed such faces up to 2.5·10⁻⁴ over and called them known; nothing cheap proves them tight, so `CheckedBounds` says so and `Bounds()` measures them, 3.2 times slower on that part (322 to 1,037 ms).
- **Breaking: `new Torus(r1, r2, minorStartAngle, minorEndAngle)` throws `ArgumentException` unless the minor arc runs
  forward by more than nothing and at most 360°** (kernel decision 3171): `new Torus(20, 5, Angle.FromDegrees(360))`
  made an empty solid, silently. Give 360° to 720° for a whole tube from 360°.
- **`PositionAt` on a stiff spline takes milliseconds, not up to a second** (decision 3172). On the surface lofted onto
  a rational face of weight 1e-3, a point by position took up to 0.9 s, and sampling an edge 2001 times took minutes. A
  call now takes about 15 ms and lands within 1e-11 of the length of the true point (4e-10 before). Ordinary curves give
  the same answers as before, bit for bit.
- **`DistanceTo(point)` on a B-spline of many poles is 18 times quicker** (decision 3173). The curve's or face's pole
  bounds are made once per shape, not at every call: 2.3 ms a call against 42 ms on a 1,000-pole curve, with the same
  answers.
- **Results change: were wrong. `Fillet` and `Chamfer` on a straight edge wider than a wall beside it cut through the
  wall, with a warning, `fillet.through-wall`; over a hole in a face beside the edge, the round is the one the hole cuts
  through; and a fillet or chamfer whose face passes through another part of the result fails `fillet.self-intersecting`**
  (Kerf decisions 3175 to 3179). A shelled box 2 thick rounded 7 on its outer top edge was valid and 0.507 low, its
  round running through the cavity; a block's R4 over a hole of radius 3 was 2.237 high, a patch on the hole's rim. Both
  were successes without a word; both are now exact.
- **Results change: were refused. `Fillet` and `Chamfer` past the end of one face beside a straight edge or a rim (a
  fin's top, a pocket's rim, a thin disc's rim) are built as if the face went on, cut where the part is, with a warning,
  `fillet.past-face-end`; a chamfer over a pin's hole that ChFi3d failed is built** (Kerf decisions 3183 to 3189).
- **`FindMaximumFilletRadius` and `FindMaximumChamferDistance` find the largest size built without a warning**: on a
  shelled box's top edge they gave 42, the side, which cuts through the 2 mm wall; now 6.81 and 3.98, under 4 + 2√2 and
  4. **A fillet's or chamfer's failure off the edge's round now says so first:** the failure is `modeling.fillet-failed`
  or `modeling.chamfer-failed`, its message the kernel's reason, once, and the kernel's `fillet.off-round` among its
  diagnostics.
- **Results change: were refused. `Chamfer` by two lengths, or by a length and an angle, whose other side runs past a
  face's end is built as if the face went on, with `fillet.past-face-end`**; a size beyond a limit is now refused or built
  with that warning, both carrying `DiagnosticValue.Limit` (Kerf decision 3183).
- **Results change: were wrong. `Fillet` over a shallow notch beside a straight edge (a blind hole breaking out through
  the end face, its floor within the round's depth) fails `modeling.fillet-failed`**, its message the kernel's reason
  (`fillet.off-round`, among its diagnostics) (Kerf decision 3197): a 10 cube's edge
  rounded 2.5 over one was 0.1868 high, without a word.
- **Results change: were wrong. `Chamfer` by a distance and an angle whose distance runs off its reference face onto a
  tangent round fails `modeling.chamfer-failed`, giving how far from the edge the face meets it** (Kerf decision 3200):
  it was measured from the round, 25.7 mm³ off on a fin, without a word; it's no longer tried again by two distances,
  which built the chord chamfer, its face at 42.5° for 45°. On a straight edge or a whole circle (a tube's rim beside a
  rounded rim) wherever along the edge it leaves the face. A chamfer's distance is documented as a chord (3199).
- **Results change: were wrong or silent. `Fillet` and `Chamfer` past the end of a face whose far edge isn't straight
  along the edge (tapered, an arc) are built as if the face went on with `fillet.past-face-end`, or refused past both
  faces** (Kerf decision 3197): a fin whose far edge is a concave arc was 0.67 and 3.22 high at R2 and R2.5, without a
  word; a hole in a tapered fin's top under a chamfer past its far edge was deleted (C2, 2.11 of symmetric difference),
  without a word; now the chamfer less the hole, warned.
- **Results change: were wrong. `Chamfer` by a length and an angle over a blind pocket or hole beside the edge keeps
  it** (Kerf decision 3189): it was filled in, without a word (a block's 2 @ 45° over a blind slot 3920.0 for 3860.6).
- **Results change: were wrong. `Fillet` and `Chamfer` whose contact leaves a face beside the edge only in a short stretch
  (past a V notch's tip, onto a narrow notch's rounded rim) are warned or refused** (Kerf decision 3197), and one that
  deletes a feature away from a curved or concave edge fails (Kerf decision 3189); both were silent.
- **Results change: were wrong. `Fillet` and `Chamfer` whose contact is off a face partly over a notch and partly past the
  face's end are warned `fillet.past-face-end`, or refused past both faces' ends** (Kerf decision 3197); they were silent.
  A shallow dimple wholly inside a round or chamfer on a curved edge, a loop or a variable radius is built again (3189).
- **`PlacementAt` on a `Curve` or `Wire` whose B-spline knots crowd at one place no longer throws "Failed to find point
  on curve"** (decision 3202). Where projecting the position's point back onto the wire's curve misses, its parameter is
  found by arc length and checked against the point; any other failure names the position and the point.
- **`PlacementAt` on a polyline with a repeated point no longer crashes Swarf with a stack overflow** (decision 3204).
  Away from the point the frames are as without it; at the point the frame is the incoming segment's. `Sweep` along
  such a curve now refuses (`construction.sweep-folds`) where it crashed.
- **`PlacementAt` on a B-spline whose knots crowd at the end of its range no longer crashes Swarf with a stack
  overflow** (decision 3205). Placements there are on the curve at the length asked for, z along its tangent.
- **Results change: were wrong (warned only). A loft with a `SectionCondition.Curvature` end given no weight no longer balloons far past its sections** (Kerf 0.12.0, decision 3206). Where the end's default tangent length carries its end span past the loft's own size (the larger of its largest section's size and the span's length), the tangent is shortened until the bend stays near the section, with the same proved curvature, and the loft warns `modeling.loft-end-shortened`, naming the end, the weight used and how far the default strayed (values `section`, `weight`, `default-largest-of-loft` and `largest-of-loft`, shares of the loft's size, unlike `loft-overshoot`'s `largest`). To build the default shape instead, give the end a weight of 1. Each shortened loft is also measured on the surface built before it is kept. A loft onto a rational face of weight 1e-3 rose to z = 418,096 for sections 10 mm across; it now keeps within z = 2.56. Where no shorter tangent qualifies, the default loft is built and warned of as before: nothing that built before is refused. Lofts within their own size, slender strips (ribs, flanges) measured against their length, and any weight given are unchanged to the bit and still warned of. **API change:** `SectionCondition.Curvature`'s weight is now `double?`, null by default (may be shortened); a weight given, 1 included, is kept. So `new Curvature(faces)` and `new Curvature(faces, 1.0)` are no longer equal records. `SectionCondition.Tangent`'s weight stays `double`. New: `LoftReport.EndReport.Weight`, the weight the end was built with, and `ModelingDiagnostics.LoftEndShortened`.
- **Fixed: `SurfaceLoft` and `Loft` threw `InvalidOperationException` ("vector has zero norm")** for a Curvature end on a tiny sharp rational face far from the origin (weight 1e-2, 1e-2 across, 1e5 out). It is now refused with `modeling.loft-inexact`, naming the section (decision 3206).
- **Changed message:** where a Curvature end can't follow its faces' tangent planes, `modeling.loft-inexact` now calls it a "curvature end", not a "tangent end" (decision 3206).
- **`Loft`: a Curvature end is proved, not only searched** (decisions 3207 to 3210; the guide's "One loft:
  `Loft`").
  - Once the search finds the end within 1e-6, every span of every column is bounded against its face over its whole
    length (Taylor models, roundings included), cut into pieces until each piece's bound is within the tolerance. The
    bound is of the same measure as `CurvatureFromRequested` and holds its true value at every point; a value measured
    in double arithmetic (`CurvatureFromRequested` included) may read above it only by that measure's own rounding.
  - `LoftReport.EndReport.Proved` (new) is true where every piece is proved, and `CurvatureFromRequestedBound` (new) is
    then the largest bound; both are null at ends without a Curvature condition.
  - Each piece is bounded against the face its run of the section carries on (`EndReport.Runs`), and within the hold
    distance of a joint against either run's face, so the proof is never made against a face the run didn't take
    (decision 3210).
  - Planes, spheres, cylinders, cones and tori are bounded in closed form; B-spline and Bézier faces (and trimmed faces
    over them) patch by patch, each piece cut where the section crosses one of the face's knot lines or its seam. A face
    whose surface isn't read (offset, swept or revolved surfaces) keeps the search, and its end reports `Proved` false.
  - Where the proof finds a point past 1e-6 the loft is refused with `modeling.loft-inexact`, as the search refuses it.
    Where a piece can't be bounded within the tolerance in 48 halvings, or the end takes more than 4,096 pieces (a
    provisional budget), a loft the search finds within 1e-6 is refused with `modeling.loft-not-proved`, naming the
    section, the place, the largest value read and the best bound.
  - The proof is held about the section's centre, its feet on a patch face sought there too, so lofts far from the
    origin are proved as near it (a loft 8e-3 across and 1e5 out within 4.4e-7; decision 3215).
  - A section lying a fraction of the hold off a B-spline or Bézier face (a cut or imported edge, a sketch snapped
    within tolerance) is proved: the face's foot is placed from how far the face's point is from being a foot, not from
    the section's distance to the face, which halving the pieces can't shrink (decision 3216). Before, a section 5e-7
    off a 10 mm face was refused `modeling.loft-not-proved` after up to 24 s.
  - Where the proof leaves pieces unresolved (or finds a point past 1e-6 the search missed), the loft is refined there and
    built again, at most three times, before it is refused (decision 3211).
  - `ModelLoftOptions.TimeLimit` (20 s by default, `Timeout.InfiniteTimeSpan` for none) limits the time a loft spends proving its
    Curvature ends; past it the loft is refused with `modeling.loft-not-proved`, the message naming the limit and how to
    raise it, so an end whose proof would run for minutes (bunched high-degree faces) never holds the caller longer
    (decision 3217).
  - Where every face of a Curvature end is one the proof reads, the search is spared its extra points, and the report's
    `CurvatureFromRequested` is the larger of what it read and the proved bound: an upper bound, never below the true
    difference (decision 3217).
  - A section a fraction of the hold off a face whose parameter runs very unevenly, far from the origin, is no longer
    refused `modeling.loft-face-off-section` from a foot that hadn't settled (decision 3217).
  - A Curvature end whose section lies 0.4 to 0.9 of the hold off a patch face bunched to a near stop (degree 9 at 1e-2 mm
    far from the origin, degree 25) is now proved, its foot placed by interval Newton, where it was refused
    `modeling.loft-not-proved` (decision 3218).
  - A Curvature end's section lying off a B-spline or Bézier face it carries on, within the hold distance but further than
    a ten-thousandth of it (a cut or imported edge, a sketch snapped within tolerance), is now brought onto the face before
    the loft is built: within its plane where it is planar (a solid's cap stays flat), else to its foot, at its own
    parameters, never further than the hold; the faces carried on are chosen first on the section as given. Not
    where the loft has rails (drawn through the section as given, they must meet it closer than any move): those lofts are
    built as before. `LoftReport.EndReport.SectionMoved` (new) is the largest move, `SectionMovedAt` (new) where (decision 3221). Lofts
    with their sections on their faces, and ends on planes, spheres, cylinders, cones and tori, are built exactly as
    before. This proves the class refused `modeling.loft-not-proved` though right (decision 3219: sections a hundredth to
    0.9 of the hold off faces bunched to a near stop, degree 9 to 25, 1e-2 mm and smaller, near and far from the origin),
    in about 1.5 s where the refusals took up to 13 s.
  - The proof's clearing of neighbor faces forms each patch cell's ranges once per face, not per piece; the outcomes are
    the same to the bit (a loft's square end on B-spline sides: 1.26 to 1.01 times integration's time; decision 3220).
- **Checked, not changed: a Curvature (G2) loft end with a small explicit `Weight` is right, within its proved bound**
  (Kerf 0.12.0, decision 3222). An independent measure was past the proved bound at small weights (1.5e-5 against
  2.5e-9). An exact rational evaluation of the built surface on the end edge puts every case within the bound
  (6e-12 there). The measure was reading the face just beside the edge, where a short tangent's curvature changes
  fast. The test measures now take their feet on the edge. Lofts build as before, to the bit.
- **Where an edge meets a face** (decision 3229): `ReferencePoints.Intersections(edge, face, options)` gives every
  crossing, touch and stretch within `Constants.Tolerance` with its extent (the kernel's certified `edge.FindMeetings`,
  decisions 3223 to 3228), and `ReferencePoints.Intersection(edge, face)` the one crossing's or touch's point, else
  `modeling.intersection-count` (values `crossings`, `touches`, `stretches`). Options that leave `Tolerance` unset take `Constants.Tolerance`.
- **`Loft` takes a centerline** (decisions 3232 to 3237; the guide's "A loft along a centerline").
  - `ModelLoftOptions.Centerline` holds the loft square to a curve: each section is carried along it in the frame a
    sweep uses (`CurveFrameMode.MinimalTwist`), and blended to the next by the loft's rule, so every section of the
    loft between them lies in the plane square to the centerline. Exact on lines, circular arcs and smooth chains of
    them; elsewhere fitted at degree 5 within 1e-9 of the loft's size (at least 5e-8 mm), or refused as `modeling.loft-inexact`
    within seconds where one stretch's fit would take too much work. Holes, tags, connectors,
    point ends (sharp) and the end conditions (at the centerline's pace, weight 1) work as before.
  - `LoftReport.Centerline` says where each section sits on it, how far the loft as made is from square to it and from
    the loft as defined, whether it was fitted, and its tightest bend.
  - Sections must sit square to it (place them with its `PlacementAt`): else `modeling.loft-section-not-square`. New
    codes `modeling.loft-centerline-misses`, `modeling.loft-centerline-ambiguous`, `modeling.loft-centerline-corner`
    and `modeling.loft-centerline-too-tight` (a loft reaching past a bend's center; reaching away
    from it builds, on a planar centerline however far). A ring, end weights other
    than 1, a Curvature end and a rounded nose along a centerline are `modeling.loft-options-conflict` in this release;
    a tapered Perpendicular end leaves at its angle and the centerline's pace.
  - Along a closed centerline the loft runs its way from the first section, through its start where the sections lie
    past it.
- `Loft`'s fold proof tests a patch passing an end cap's plane against the cap's outline rather than its box,
  so a loft that passes beside a cap (the next coil of a spring) is no longer refused as running into itself.
- **`Loft` takes rails and tilted sections along a centerline** (decisions 3239 to 3243).
  - Rails: each is followed where it crosses the plane square to the centerline, so the loft stays square to it; exact
    for a straight rail along a line and a circle about an arc's axis, fitted elsewhere within the centerline's
    tolerance (a straight rail or a circle proved so from its poles; a fit smooth across the rail's own knots, its
    `Deviation` measured over every span of the rail and held to the centerline's tolerance). A rail that runs back along
    the centerline is `modeling.loft-rail-crosses-twice`. Bounded: at most 2,500 poles along the centerline for the rails'
    fits and 80,000 in all, else `modeling.loft-inexact` within seconds, saying to draw the rail with fewer points or
    knots (decision 3244). A fitted rail's fit runs to half the centerline's tolerance (the bend has the rest), so it
    follows its rail less closely than the first cut of this release did (about 1e-8 mm against 1e-12 on an arc's rail,
    with half the poles), always within that tolerance. Two rails whose maps agree at the loft's seventeen places but not
    between them now blend across the column (decision 3246; they were refused as `construction.curves-apart`).
  - Tilted sections: a section's tilt is blended out over the spans beside it, the rest stays square; no fixed limit
    (a 45° mitre builds), refused only where the loft would run back along the centerline
    (`modeling.loft-section-not-square`), the crossing is ambiguous (`modeling.loft-centerline-ambiguous`) or the bend is
    too tight. Perpendicular there is square to the section. A square section, set off its centerline anywhere in its
    plane, stays at its square crossing as before (decision 3245). `CenterlineReport.Tilts` and `LargestBlendTilt` are new;
    `LargestTilt` now measures the spans held square only.
  - Rails with a tilted section are `modeling.loft-options-conflict` in this release.
- **Breaking: automatic corner matching chooses better and the same however a loft is drawn** (decision 3247). Where
  neighbouring sections have different numbers of corners:
  - A reflex corner (one turning inwards, as an L's notch) is joined only to a reflex corner, never to a convex one: a
    T to a square now joins the T's foot to the square's bottom corners, untwisted.
  - A join that would move a corner more than 0.15 of a turn in place round the loft is left out; that corner lands
    within the other section's edge instead. A long L or a Z to a triangle no longer twists its faces across 68° or 154°.
  - Matches that tie go to the one with the least twist, then the one whose connectors all turn least, so the result no
    longer depends on which vertex each section is drawn from, or on mirroring the loft. A 2:1 rectangle to a hexagon is
    now untwisted and symmetric, and a dodecagon to a triangle twists 5°, where either could take 15° by start vertex.
  - Lofts that change: only lofts with such a pair, where the choice was poor or a tie, for example a hexagon to a square
    (the same volume, now untwisted). An L to a square keeps its volume but is now twisted 11.25°: its notch isn't
    joined to the square's corner. Every loft whose neighbouring sections have as many corners builds the poles it
    built before.
- **`RailsByHeight` builds Straight and NoOvershoot lofts through inner sections in far fewer poles** (decision 3248).
  The rails are fitted with a crease (Straight) or a curvature break (NoOvershoot) at each inner section, as the loft
  has. Bowed rails twisted 30° through four or five sections, Straight, were refused as `modeling.loft-not-proved`;
  they now build. Where such lofts built before, they now take a fifth to four fifths of the poles.
- The refusal for rails that leave a section with a condition at different speeds (`modeling.loft-rail-against-end`)
  now names `RailsByHeight` as a remedy.
- **Breaking: `Loft` takes faces with holes** (decisions 3249 and 3250; the guide's "One loft: `Loft`"). A face
  with holes was an `ArgumentException`; each hole is now carried through every section as a hole through the solid,
  lofted by the outer's rule, spacing and end conditions, and each cap is a face with the holes; a ring's holes run
  right round it. Holes are matched section to section by their centres carried along the outer wires' own pairing, so
  they follow an outer that moves, turns, grows or leans. Where the sections' hole counts differ the loft fails with
  `construction.loft-sections-differ` (its value `holes` saying so); where a hole can't be told from another, with the
  new `modeling.loft-holes-ambiguous`, and a connector between the two holes says which is which. A hole that runs into
  the outer between sections is refused as the loft running into itself (or not shown not to). `LoftReport.Holes` gives
  each hole's chain: its inner wire in each face, its seams, connectors and face count (not required: a `LoftReport` made
  without it has none). Lofts without holes build as
  before, to the bit.
- **`Loft` starts or ends at a point** (decisions 3252 and 3253; the guide's "One loft: `Loft`"). A section
  given as `ShapeFactory.VertexAt(p)`, first or last, closes the loft to a tip: sharp with no condition there, a
  tangent-continuous nose square to an axis with `Perpendicular` or `Along`. New code `modeling.loft-nose-off-axis`
  where the section next to the point doesn't wind once round it along the axis. A point elsewhere, or only points, is
  an `ArgumentException`; a ring, a `Tangent` end or a connector at a point fails with `modeling.loft-options-conflict`.
  `LoftReport.Seams` gives a point's own position, and a pair with a point twists 0; at a sharp tip
  `AngleFromNormal` and `AngleFromRequested` are null, at a nose both are the angle to its axis.
  A nose's weight is the section's own size, not the loft's speed: with two sections to a tip, weight 1 is as
  round at any height (by `Smooth`, a paraboloid, half its cylinder; decision 3254). A seam given for a point that isn't the point
  warns with the new `modeling.loft-seam-ignored`.
- **New `SurfaceLoft`, open sections and `LoftedSurface`** (decision 3251; the guide's "One loft: `Loft`").
  Lofts open or closed wires, and points at either end, into one shell, returned as `Result<LoftedSurface>` (a
  `Sketch` and the report). An open section runs whichever way pairs nearer with the one before, by at least twice;
  else the new `modeling.loft-direction-ambiguous`, and a seam at an end says which. Open and closed together fail
  with `construction.loft-sections-differ`, its value `open`; a ring of open sections turned over (a Möbius band) with
  `modeling.loft-ring-twisted`.
- **Breaking: `Loft`'s `modeling.loop-not-closed` message** now names `SurfaceLoft` for open
  sections; the code and value are as before.
- **Fix: a loft whose side left a cap the wrong way and came back up through it is refused** (decision 3254).
  The fold proof passed over the side's patches on each cap's own row, so a side that set off from the rim under the cap
  was built, reported valid and proved, with its side through its cap: three circles by `Smooth`, r 10 at z 0, r 4 at
  z 0.3 and r 4 at z 10, dipped 0.41 below the first cap and crossed it all round, as did a circle to a small tilted
  circle near its edge, square at its end. Those patches are now proved to leave the cap on the solid's side, or to pass through its plane only
  off the cap; where that can't be shown the loft fails with `modeling.loft-not-proved` (or `construction.loft-folds`
  where the crossing is found). Lofts that leave their caps cleanly build to the bit as before.
- **`Loft` takes a curvature-continuous (G2) end: `SectionCondition.Curvature(faces, weight)`** (decisions 3256
  to 3260; the guide's "One loft: `Loft`").
  - Tangent to the faces as `Tangent` is, and bending across the section as they do, so reflections run on smoothly
    from the faces into the loft. Only the curvature square to the faces is matched; the loft's change of speed along
    itself is left free.
  - Measured on the made surfaces: `LoftReport.EndReport.CurvatureFromRequested` (and `CurvatureFromRequestedAt`) is the
    largest difference in normal curvature in any direction the loft sets (across the section and oblique to it), over
    the larger of the faces' largest principal curvature and one over the section's size (its furthest point from its
    center), searched across each span of each face (decision 3271). The fields are refined against this same measure, to 0.98 of the tolerance
    (decision 3264). Past 1e-6 the loft is refused with `modeling.loft-inexact`, naming the
    section and the place; so is a face whose curvature jumps or turns sharply inside it, as soon as refining stops
    bringing the difference down. `CurvatureAlongSection` (and `CurvatureAlongSectionAt`) reports
    the difference along the section's edge too, which is the section's own curve's (about 1e-5 where it is
    approximated off a cut face): reported, never refused.
  - Two of the faces that meet smoothly at a point of the section but bend differently across it there (a flat side
    meeting a round end, cut at a slant) fail with the new `modeling.loft-faces-curvature-differ`, its values the
    section, the point and both curvatures: no surface can follow both.
  - It adds a row along the loft, so lofts with it have more poles: two sections with it at both ends are cubics with
    two knots between them.
  - `Smooth` and `NoOvershoot` lofts, at ends with edges: with `Straight` or at a point, it fails with
    `modeling.loft-options-conflict`.
  - With rails (decision 3266): at a rail the loft is the rail, so each rail must bend across the faces as they do at
    the section (its curvature into them within 1e-6 of theirs), or the loft fails with `modeling.loft-rail-against-end`
    before anything is built, naming the rail (`rail`) and how far it is off (`largest`); so does a rail fitted to the
    loft's spacing there (`RailsByHeight`, or crossings spaced too unevenly). Between the rails the loft without rails is
    corrected through the rails' maps, and refined, until the surface as made bends as the faces do, measured. Rails that
    carry circles about their centre carry them whatever the loft between them does, so there the rails and the centre
    must bend alike (a surface of revolution's meridians, translates of one curve), or the loft fails with
    `modeling.loft-rail-against-end`.
  - In a `NoOvershoot` loft every span is raised to degree 5 and the end span takes the faces' curvature exactly
    (decision 3265). Fritsch and Carlson's proof covers cubics only, so `OvershootReport.Proved` there is true only
    where the poles keep between their sections; elsewhere the overshoot is measured and warned, with no
    `largest-*-weight-without-overshoot` for a curvature end. Such a loft can stray as far as a Smooth loft or further
    (a dome at weight 2: 21%); its warning names the curvature end and, where the loft built again at a half, a quarter
    or a tenth of the curvature ends' weights is proved within its sections, the largest of those
    (`start-weight-proved-without-overshoot`, `end-weight-proved-without-overshoot`; at most three more builds, only
    where it warns) (decision 3267).
- **`SectionCondition.Perpendicular` takes a taper: the take-off (draft) angle** (decision 3255).
  - `Perpendicular(weight, taper)` leaves the section leaning off square by `taper` all round, with
    `ModelExtrudeOptions.Taper`'s sign: positive narrows the loft away from the section (a hole widens), negative widens
    it. At a corner the loft runs along the line where the two sides' leaning planes meet. The weight is the take-off
    weight. Met within 1e-7 rad, measured (`EndReport.AngleFromRequested`, against the leaning planes).
  - Within 90° of square less 1e-3 rad (`ArgumentOutOfRangeException` past it). A tapered open section or point fails
    with `modeling.loft-options-conflict`; a section that isn't planar with `not-planar`, as before.
  - **Breaking (binary only):** `Perpendicular`'s constructor gains the optional `taper`, so code compiled against the old
    constructor must be rebuilt; source is unchanged. Untapered, a loft builds exactly the poles it built before.
- **`Loft`: a Tangent end (and a taper) is measured as finely as it is made**: at every knot across each face
  and four points between each two (sixteen more across a span within half the tolerance), not nine points a face, so `EndReport.AngleFromRequested` can be larger than before
  and a loft whose field strays past 1e-7 rad between the nine points is now refused with `modeling.loft-inexact` (a
  torus cut at a slant, lofted Tangent, which built at 1.73e-7 rad). A Tangent field coming within half the tolerance
  between its points is checked at sixteen more and refined where it strays, so such a loft can have more poles (a
  square-to-circle loft's side at its square: 684). A field is refined only where it fails or comes within half the
  tolerance, and beside those, not across the whole face (decision 3264). Lofts whose field stays clear of it build the
  same poles.
- **`Loft`, a Curvature end with rails, after review 5** (decisions 3268–3271).
  - A rail drawn as several curves joined smoothly well within the end's span builds as the single curve does; it was
    refused as "cut". Each curve takes an equal share of the rail's parameter, so a join close to the section (a Bézier
    split at 1e-3 of it) still jumps the speed there and is refused, loudly. Only a rail fitted to the loft's spacing is refused there, and the message now says why it was fitted.
  - Each rail's derivatives at the end are exact (analytic, through its map), and far from the origin the swung surface
    is held about the loft's own origin: of 52 attack lofts that build at the origin, 27 build at an offset of 1e5 (5 to
    7 before), and the others are refused. Lofts within ten sizes of the origin build the same poles. The test is
    relative (ten of the loft's sizes), so railed lofts smaller than a millimetre that lie between ten of their sizes and
    10 mm from the origin are now swung about their own origin too, whatever their ends, and their poles change: their
    rails are followed as closely or more (a cylinder to a square at scale 0.01, 5 mm out: 8.17e-13 to 8.02e-13).
  - A loft whose faces' shared edge parts by more than 1e-7 mm because it is very large (1e-11 of its coordinates is
    more than that) says so, and to build it smaller and scale it after, instead of only "unorientable shape".
  - NoOvershoot's weight hint builds again only while it helps: not where the loft strays furthest away from a curvature
    end, and stopping at a trial that isn't built or strays no less than the one before.
  - After a fold, the search for end weights that build stops past 200,000 Bézier poles of work, refusing with the same
    code and saying no weights were searched for: lofts on fitted rails refused in 7–25 s, now in 0.9–4.9 s.
  - Lofts with rails and a Tangent or Along end allocate less (the degree search factors each basis once).
  - A Curvature end's G2 is searched across every span wherever it is judged (its refinements and
    `CurvatureFromRequested`): at Chebyshev points, then by golden section about every local largest. Evenly spaced
    points read as little as a sixth of a narrow bump between them, and lofts built at 1.13e-6 (and on the previous
    release at 1.22e-6) reporting under 1e-6; it is a search, not a proof. More than ten of the section's sizes from the
    origin, where the coordinates' rounding moves the curvature, a loft is held to 5e-7 and refused past it with
    `modeling.loft-inexact`, saying how far from the origin it lies (decision 3271). Curvature ends allocate up to a
    quarter more; nothing else changes but the small railed lofts above.
  - A rail ending on a section's plane far from the origin is found to cross it (the plane test allows the coordinates'
    rounding); a rail that comes within the section's tolerance without crossing its plane no longer says it "misses" it
    by that distance.
- **`Loft`, a Curvature end on B-spline faces, after review 7** (decision 3272).
  - A Curvature end's G2 is searched patch by patch of the faces it lies on: each span is broken wherever the section
    crosses one of the face's knot lines, and each piece searched with points for the loft's degree and the face's. A
    B-spline face whose bending varied between the search's points (a bump four of its 400 knot spans wide) built
    reporting 2e-16 and was 8.5e-6 off; such lofts are now refused with `modeling.loft-inexact`, or built within 1e-6 and
    reporting it. The knots are read from B-spline and Bézier faces and from trimmed, offset and swept faces over them;
    a face whose structure isn't read (a swept surface on an offset curve, or one known only by evaluating it) is
    searched as before, and a feature narrower than the points' spacing can still pass unseen there.
  - The search about local largest values starts at 0.17 of the tolerance (from the points' Lebesgue constant), not a
    quarter: 97 of 162 lofts across a narrow bump read under a quarter and were up to 16 times that.
  - Cost: none on analytic faces (the same poles); on B-spline faces of a few knots the same poles, allocating 20–40% more
    in up to 1.8 times the time; on faces of many knot spans along the section more, as each patch is searched: 400
    under a straight section about five times, and under a degree-20 section 57 about five and 400 about twenty. Lofts without a Curvature end are unchanged.
- **`Loft`, a Curvature end on faces whose parameter runs unevenly, after review 8** (decision 3273).
  - Each piece of the search is sampled in the face's own parameter as well as the loft's, and split where the face's
    parameter turns, the section changes face, or the parameter's speed varies more than twofold. A single Bézier face
    whose parameter bunched about a point of its edge packed a bump of its bending into a few hundredths of a millimetre:
    a loft onto it built reporting 1.0e-7 and was 1.5e-6 to 1.8e-6 off (42 of 228 variants); such lofts are now refused
    with `modeling.loft-inexact`, or built within 1e-6 and reporting it.
  - A section that crosses a knot line where the face is only C1 or C0 and comes back between two of the search's
    points is now looked for; a closed face not flagged periodic no longer counts every knot as crossed at its seam.
  - A Curvature end on the faces of a square-to-circle loft split at the circle's seam inside a square's edge, refused
    before as not proved, is now refused first for its bending 1.4e-5 mm from that joint (1.48e-6).
  - Cost: none on analytic faces and lofts without a Curvature end (the same poles); on B-spline faces the same poles,
    allocating 1.3 to 3.7 times as much in 1.3 to 2.9 times the time on a few knots (most where the section changes face
    or crosses the face's parameters unevenly), and 2.2 to 3.2 times in 2.8 to 3.8 times on 60 to 400 knot spans.
- **`Loft`, a Tangent or Curvature end on faces meeting along the section, after review 9** (decisions 3273 and 3274).
  - A face holds a point of the section only within its own boundary. A plane held every point of its plane, so a face
    tangent to it along the same edge (a blend beside a flat face, an insert in a plate) was taken over: a Curvature end
    built flat, reporting nought, 3e-6 off the face's bending (every case measured), and a Tangent end reported an
    angle of nought 1e-3 rad off. Such lofts now follow the face, or are refused with `modeling.loft-inexact`.
  - Each face's corners on the section are looked at, so a face narrower than the points the end is checked at is
    seen; a Tangent end onto faces creased against each other there is refused rather than built.
  - A section grazing a knot line where its face is only C1 or C0 is found wherever the face's parameter turns toward
    it between the search's points, and to a ten-thousandth of their spacing; both of the face's parameters are
    sampled where both run; past the search's limit on splitting, a piece keeps its points in the face's parameter.
  - Nothing costs more; Curvature ends on B-spline faces allocate 0.34 to 0.93 times what they did. Four lofts on
    B-spline faces build slightly different poles, now reporting what is measured.
- **`Loft`, a Tangent or Curvature end on faces either side of its section, after reviews 10 and 11** (decisions 3275,
  3276 and 3277).
  - An end carries on the faces beyond its section. A face given that runs on under the loft, on its own side of the
    section (the faces "at this edge" of a part split along it), was taken over the face beyond when they tied or were
    creased: the loft built flat along it, 3e-6 or 1e-3 rad off the face beyond. Where a face beyond holds the same
    points it is now passed over with a warning, `modeling.loft-face-under-loft`, however narrow it is (a strip under
    the loft narrower than three millionths of the section's size escaped the first fix and still built flat). Where
    only faces under the loft hold them (a cover rising over a dome's cap, a blend rising over a fillet face, a canopy
    over a deck from its edge) the loft continues them, as before, with the same warning saying which way the loft leaves
    the section, so a loft that turns back over its own part (two sections, the second beside the part) can be told to
    take a section that sets its way. A face whose side can't be told (a surface singular at the point) is refused
    with that code where another face holding the point carries on too.
  - Every face of every end is known when deciding which faces lie near a point: two ends sharing their first and last
    faces no longer lose the second end's others (a notch's face built flat, 3e-6 off).
  - A face as narrow as the hold distance along the section is looked at, so one creased against its neighbors is
    refused rather than built 1e-3 rad off.
  - An edge lying on a torus's seam line that the face uses once is part of its boundary: a fillet's torus face cut by a
    tilted plane builds again rather than being refused.
  - A graze of a soft knot line is measured against the face's own parameter range, not its surface's.
  - Lofts without a Tangent or Curvature end cost what they did; Curvature ends allocate at most 1.014 times what
    they did.
- **`Loft`, a Tangent or Curvature end on faces that disagree where they hold the same points, after review 12**
  (decision 3278).
  - Where two or more faces given hold the same points of an end's section and carry on across it, what each says
    there is compared: their normals, and for a Curvature end their bending across the section. Where they disagree
    past the end's tolerance the loft is refused, `modeling.loft-faces-disagree`, naming the point, the section and
    each face with how far off it is, whichever side of the section each lies. Each new way of choosing between them
    had been beaten by a new arrangement of faces: a strip under the loft with the section inside it built flat,
    1e-3 rad off the face beyond, and two walls under the loft 0.58 rad apart built along the first given.
  - Faces meeting smoothly along the section still build: a fillet face and its wall, a sphere and a torus either
    side of an equator (G1, bending as the face beyond), a cover over a dome's cap.
  - Behavior change: a face under the loft creased against the face beyond (by more than 1e-7 rad), passed over with a
    warning since review 10, is refused now; give only the faces the loft carries on.
  - A narrow face's side is told by its edge that another face meets, among its edges running along the section; a
    face whose side can't be told, taken alone, gets the `modeling.loft-face-under-loft` warning.
  - An end whose faces take turns holding its section, many times in one stretch (the section lying at the edge of
    the distance within which a face holds it), is refused `modeling.loft-inexact` in about a second; it ran for hours.
- **`Loft`, a Tangent or Curvature end's faces decided per run of its section, and picks, after review 12's round
  11** (decision 3279).
  - Each end's section is cut into runs, parts of its edges along which the same given faces lie the same ways,
    each face's way told by its edge along the section; each run is decided once: the face beyond (faces beyond that
    agree, the first given), else the faces under the loft, followed with the warning. Faces beyond that disagree are
    refused, `modeling.loft-faces-disagree`, naming them and saying how to pick one. Each run's face is reported:
    `LoftReport.EndReport.Runs` (`LoftReport.EndRun`, with its loop and edge, `LoftRunFound`). A face's edge that comes
    near the section between the points where the faces are read, with no corner on it, is read where it comes
    nearest. Known limit: that search filters a face's edge by the section's point spacing, not the edge's own chord,
    and assumes one dip between two of the edge's neighboring points, its sagitta an estimate, not a bound; so a face
    beyond touching the section on a long edge whose points lie far off it, or beside a shallower dip of the same
    edge, can be missed, and the loft built off it with no warning about it (as before this change).
  - Behavior change: a face under the loft creased against the face beyond, refused in round 11, is passed over again
    with the `modeling.loft-face-under-loft` warning, and the loft carries on the face beyond (faces creased either side
    of the section, a strip under the loft beside the face beyond, review 12's neck tilted).
  - Behavior change: a section lying between one and two of its tolerances from the edge of a face beyond that
    disagrees with the one taken is refused (`modeling.loft-faces-disagree`): whether the section is on that face is
    decided by rounding there.
  - A sliver, a face lying within the section's tolerance of it across its whole width (its edges either side both
    within the tolerance of the section, so at most twice it wide), is taken as part of the section: passed over where a face beyond holds the run, followed where none does, each with the new warning
    `modeling.loft-face-sliver`.
  - New `SectionCondition.Tangent.Picks` and `SectionCondition.Curvature.Picks` (`FacePick`): a face pinned to the run
    a point lies on (at a joint of two runs, those its face holds), or wherever it holds the section. Each end's picks
    are its own, where both ends are given one list of faces too. Picks naming one face twice are each used. A pick
    is never ignored: one of a face not given, two
    on one run naming different faces, and one without a point overruled on every run its face holds, fail with
    `modeling.loft-options-conflict`; one whose face doesn't hold the section there, or whose point is off it, with
    `modeling.loft-face-off-section`.
- **`Loft` takes tag sets** (decision 3280; the guide's "Tags and rails on a loft").
  - `ModelLoftOptions.Tags` names tags whose one point on each section (a vertex, or a point at a fraction along an
    edge) the loft joins section to section, as a connector would. A point at a fraction splits the loft's faces, not
    the section's curves.
  - Give the tagged objects as the sections: a section given as an object holding one face or one wire (a `Sketch` of
    one region, a `Curve`) is now taken as that face or wire, where it was an `ArgumentException`.
  - A tag missing from a section fails with `modeling.tag-not-found`; tags out of order with
    `modeling.loft-connectors-cross`; a tag on a hole of one section and the outer wire of the next with the new
    `modeling.loft-tag-loops-differ`. Each names the tag and its section (value `section`).
  - `LoftReport.Connector` gains `Tag` and `Rail`, saying what made each line.
- **Breaking: two points of one section joined to one point of the next close the faces between them to it**
  (decision 3286). Two tags on one vertex, or two connectors from one vertex, make the face between them close to that
  vertex, proved as a tip is: a triangular face at the first or last section; at a middle section, a face either side
  of it, each closing to the point.
  - Connectors meeting at one vertex were refused with `modeling.loft-connectors-cross`; they now build.
  - Where the face leaves a middle point flat (to first order along one line or in one plane, as Smooth through
    sections mirrored about it, or NoOvershoot where the point lies beyond both neighbours), the fold proof can't show
    it free of a pinch, and it is refused (`modeling.loft-not-proved` or `construction.loft-folds`); Straight builds it.
  - Under Smooth and NoOvershoot, most middle points are refused as crossing: the face's two edges pass the point with
    different slopes and swap over beside it. Straight builds them. Where the proof finds a pinch at the point itself
    (NoOvershoot, which flattens the face there), it says `modeling.loft-not-proved`, not that the loft folds.
  - A rail through such a point is refused, naming the rail.
  - A connector from one section's seam to a point away from the other's is still refused as crossing the seams.
- **`Loft` follows rails** (decisions 3281 to 3283 and 3287; the guide's "Tags and rails on a loft").
  - `ModelLoftOptions.Rails` takes `LoftRail(curve)` (with an optional `Tag`). Each rail must cross every section once,
    within 5e-8 mm of its curve, and is trimmed where it runs past the end sections.
  - Between rails the sections are turned and scaled about their centres so that they run through every rail, exactly:
    four rails alike round a circle give circles all the way. The loft keeps its own poles across and the rails' own
    poles along; faces beside a rail that differs from its neighbour are three degrees higher across.
  - `LoftReport.Rails` gives each rail's crossings, measured `Deviation`, `Strain`, `ParameterSpread` and
    `CurvatureJump`, and whether it was `Fitted`.
  - New refusals: `modeling.loft-rail-off-section`, `-crosses-twice`, `-off-tag`, `-not-smooth`, `-unsettled`,
    `-against-end` and `-at-center`, and `modeling.loft-rails-cross`.
  - New warnings: `modeling.loft-rail-strained` (strain past 5), `-parameters-differ` (once for the loft, with its poles
    and about how many rails on one parameter would give), `-curvature-break` (a Smooth
    loft only slope-continuous across a middle section beside a rail whose crossings aren't spaced as the sections) and
    `-fitted`.
  - `ModelLoftOptions.RailsByHeight` fits the rails so their heights follow the loft's, at a cost in poles (about four
    times the rails' own along the loft, in a case measured). The fit keeps each rail's crossings at the sections and
    its tangents at the ends.
  - Rails on a ring, and rails on sections that aren't planar, are refused in this release.
- **`LoftReport.PoleCount` and `LargestDegree`**: the lateral faces' poles summed, and their largest degrees.
- **Breaking: automatic corner matching** (decision 3284). Where two neighbouring sections have different numbers of
  corners and nothing is given to join them, the corners of the one with fewer are each joined to a distinct corner of
  the other, by dynamic programming over their places round the loft and their turns, the same wherever each section's seam is and however the whole loft is turned. Before, none were joined, and
  every corner of one landed at an arbitrary point within an edge of the other.
  - Lofts that change: those with a pair of neighbouring sections whose corner counts differ, both with corners, and no
    seams, connectors, tags or rails given for the pair. For example a triangle to a square, or a square to a pentagon.
  - Every other loft builds the poles it built before.
- **A loft along a long, high-degree B-spline centerline no longer hangs** (decisions 3288 to 3290). Inverting the
  centerline's arc length could step off the start of the curve (a clamped spline of degree 9 to 25 and hundreds of
  poles), and the loft then never returned or was refused "straying" millions of mm. The inversion now stays on the
  curve, the centerline's arc length is tabulated to rounding (so lofts there that were refused near 1e-7 mm now build,
  and those still refused say an honest bound), and a parameter off a curve fails as `modeling.loft-failed` instead of
  being evaluated on the curve extrapolated.
- **A loft along a long centerline builds in seconds, not minutes** (decision 3292). A loft whose centerline has many
  knots (a degree-3 spline of 1,000 poles cuts its side into about 2,000 faces) spent nearly all its time choosing
  each face's side edges, a cost that grew with the cube of the knots: 98 s or more at 1,000 poles, now about 8 s. The
  shape built is the same, bit for bit.
- **A loft along a centerline whose knots crowd together finds its way along it** (decision 3293). Where a B-spline's
  knots were very close (a spline whose first spans are 1e-16 wide), the loft lost its place along the curve near
  them and was refused with a made-up figure ("strays 0.368 mm"). It now builds, or, if it truly can't find its place,
  fails as `modeling.loft-failed` saying by how much it missed. Lofts through sections and along rails are unchanged by
  this, and so are lofts along centerlines other than where the knots crowd (decision 3294).
  Where the curve's own parameter can't tell points that close apart (knots a few units in the last place apart, or
  far from zero), the loft now fails loudly wherever it misses, not only where it happened to look; and a loft along
  a straight-segment centerline of more than 4096 segments is refused, as before, without telling you to report a
  bug (decision 3295).
- **Loft rules: `ModelLoftOptions.Interpolation`, one rule between a loft's sections** (decisions 3296,
  3298, 3299 and 3302; the guide's "One loft: `Loft`"). `LoftInterpolation.Smooth`, the default, is the loft as it was,
  to the bit. `LoftInterpolation.Straight` runs straight from each section to the next, with an edge along each section
  within the loft, and never strays past its sections; its faces either side of a section are proved to meet only
  along it (creases that come very near each other without crossing may not be proved, and are refused as
  `modeling.loft-not-proved`). `LoftInterpolation.NoOvershoot` is slope-continuous, with an edge along each section
  within the loft, and keeps each point's way between its two sections in the loft's own frame: proved where
  neighbouring sections are scaled about the loft's axis at one pace or moved along it, unturned, of one kind of curve
  with the same rational weights. That guarantee covers straight lofts only: elsewhere NoOvershoot is measured, not
  proved, and can stray. Stretched sections (an ellipse changing its aspect) measure nothing to rounding; sections that
  twist, move sideways while they grow (5% in a case tested) or change kind (circle, square, circle: 1.4%) stray, and
  warn. Round a bend NoOvershoot can swing out (an elbow of circles at 0°, 20° and 90°: 16%; a U-bend: 29%; seven
  sections of a helix: 30%), and is measured and warned there as Smooth is, past its own threshold. An out-of-range `Interpolation` throws
  `ArgumentOutOfRangeException`. A banded loft (Straight, NoOvershoot) has a band of faces for each span, so more faces
  than a Smooth one. New code: `modeling.loft-monotone-stops`, a NoOvershoot loft that would stop dead at a section
  (value `section`, counted from 0).
- **The overshoot, on every loft: `LoftReport.Overshoot`, and the warning `modeling.loft-overshoot`** (decision 3301).
  How far the loft strays past its sections between neighbours, as a share of its largest section's size, in which
  span, where, and whether that is proved from its poles or measured. Where neighbouring sections turn to each other (a
  bend, a ring) the loft is also compared with the region the two sections sweep round the bend, which they set alone,
  so a bend isn't counted as straying: like sections that follow the bend measure 0, and any departure from it is
  measured. Past 5e-2 for Smooth, and 1e-6 for Straight and NoOvershoot, the result warns, its
  values `largest`, `span`, `x`, `y`, `z`, `threshold`, and for a NoOvershoot loft with an end condition whose span
  doesn't bend `largest-start-weight-without-overshoot` or `largest-end-weight-without-overshoot`.
- **Results made loud: calls that built quietly in 0.11.0 and now warn `modeling.loft-overshoot`.** The geometry is
  unchanged; each of these strays past its sections by more than 5% of its largest section, and said nothing:
  - circles r 10, 10.5 and 10 at z 0, 0.5 and 30, square at the start at weight 0.1: a valid solid ±148 mm wide
    reaching z 129 (`largest` 13.1);
  - **a Smooth loft with an end condition on a vase-like body, at any weight**: circles r 10, 20, 20, 10 at z 0, 10,
    20, 30, square at both ends, bulge 7.0% at weight 1 and still 7.0% at weight 0.01; square at the start alone at
    weight 0.01, 5.8%; `Along` ends 5.8% to 6.4%. Lowering the weight doesn't quiet it; `LoftInterpolation.NoOvershoot`
    does (0, proved);
  - **unevenly spaced sections under Smooth**: the same circles at z 0, 2, 25, 30 bulge 18.5%, and a ring of circles
    whose sizes change unevenly round it (r 5, 8, 5, 6, 5 at 0, 0.3, 2, 3.5 and 5 rad round a radius of 40) 42%;
    NoOvershoot keeps between them where it applies (not to a ring), Straight always;
  - **Smooth lofts that swing out round a bend**: circles r 5 square to an arc of radius 40 at 0°, 60°, 120° and 180°
    (a U-bend) leave their tube by 26% of r; seven circles over a turn of a helix of radius 40 and pitch 30, 24%; the
    elbow at 0°, 45° and 90° square at both ends at weight 2, 23%, or square at the start alone at weight 1, 25%;
  - any other Smooth loft bulging more than 5% between its sections; of the tests, the five ellipses and the Ds among
    ellipses, each turning 30° a section, paired evenly and falling back (5.5% and 16%).

  Like sections that follow a bend (a ring, an elbow, square ends that follow it) don't warn for the bend; a loft that
  leaves the bend's tube is measured by how far, and warns past its threshold.
- **Breaking: `LoftEnd` is `SectionCondition`, and `LoftEnd.Normal` is `SectionCondition.Perpendicular`** (decision
  3297). `ModelLoftOptions.Start` and `End`, and `LoftReport.EndReport.Requested`, are `SectionCondition`s. Rename
  `LoftEnd.Free` to `SectionCondition.Free`, `LoftEnd.Normal(w)` to `SectionCondition.Perpendicular(w)`, and
  `LoftEnd.Tangent(faces, w)` to `SectionCondition.Tangent(faces, w)`; the weights mean what they did. New:
  `SectionCondition.Along(direction, weight)`, leaving (or arriving) along a direction, met exactly; a direction within
  1e-3 of the section's plane or against the loft's way fails with `modeling.loft-direction-not-along` (values
  `section`, counted from 0, and `cosine`).
- **Breaking: options that conflict fail with `modeling.loft-options-conflict`, not an `ArgumentException`** (decision
  3300). A closed loft with an end condition threw; it now returns a failed result with the code, as do a closed loft
  with `NoOvershoot` and a `Straight` loft with an end condition (new combinations). Code that caught the exception
  should check the result's code.
- **Breaking: `LoftReport` has two new required members, `Interpolation` and `Overshoot`.** Code that makes a
  `LoftReport` itself (a test double, a deserializer) must set them, for example `Interpolation =
  LoftInterpolation.Smooth` and `Overshoot = new LoftReport.OvershootReport { Largest = 0, Span = 0, At = seam, Proved
  = false }`. `OvershootReport` has init properties, so members can be added to it later without a break. Tangent ends
  stay refined to within 1e-7 rad, measured (`EndReport.AngleFromRequested`).
- **A loft no longer crashes on a centerline that stops or on knots a few ulps apart** (decisions 3304 to 3306). A
  centerline whose poles coincide (it stops) threw "vector has zero norm"; it is now refused as a corner
  (`modeling.loft-centerline-corner`, with its angle) where it leaves the stop in another direction, and as a stop
  (`modeling.loft-centerline-ambiguous`) where it goes on the same way, whether it stops at a knot or between knots. A high-degree centerline with knots a few ulps
  apart threw from the curvature bound; it now builds. Any other exception from inside a loft or surface loft is a failed
  result, `kerf.engine-fault`, not a crash; misuse still throws.
- **Breaking: one loft.** `Operations.ControlledLoft` is now `Operations.Loft`, and `ControlledSurfaceLoft` is
  `SurfaceLoft` (decision 3309); the old `Loft(sections, ruled, clean)` and `Loft<T>`, over the kernel's `Sweeps.Loft`
  (ThruSections), are gone (the kernel's `Sweeps.Loft` stays). Callers of the old `Loft`: `ruled: true` is
  `new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }`; `clean` has no counterpart, as the loft's faces
  are one for each pair of neighboring joined points; a closed loop joined at its seam alone is cut in two, so a loft
  of circles has two side faces (and each end two edges) where the old loft made one face with a seam; the result is a `Result<LoftedPart>`, its `Part` the solid and its
  `Report` what was joined and how. A null or empty section is refused with an `ArgumentException`, where the old loft
  built nothing from it. Faces with holes, points at the ends and open sections (by `SurfaceLoft`) are all lofted.
  Messages and documentation say "loft", not "controlled loft". A new overload, `Loft(IEnumerable<IShape>, options)`,
  takes objects of different kinds together (a rectangle to a circle). An object of several faces given alone is lofted
  through its faces in order (as build123d's loft of a sketch); among other sections it is refused with an
  `ArgumentException`, where the old loft lofted its faces side by side. Points or an open curve given as an object
  are refused as having no faces (`NoFaces`), as before. Sections without corners (slots, ellipses) are
  paired by arc length from their seams, not edge for edge: `CornerPairing.DrawingOrder` (below) joins them as the old
  loft did.
- **Breaking: corners matched by shape between sections with as many corners** (decision 3310). The loft's chosen
  corner joins between consecutive sections with as many corners were made in order from the seams, so the loft could
  change with where an outline was drawn from or with mirroring; they are now matched as where the counts differ, over
  every rotation, each corner to the nearest in place and in how sharply it turns, and a reflex corner's join to a
  convex one left out (exact mirror-image ties, a square to a square turned 45°, still go by the drawing). Some lofts between differently shaped sections change their twist (an L to a stretched hexagon
  15°, was 13°; a U to an octagon gains 0.6% of its volume), and a 2:1 rectangle to itself turned 120° now twists
  as its mirror image turned 60° does (30°, was −60°); most others are unchanged. The new
  `ModelLoftOptions.CornerPairing = CornerPairing.DrawingOrder` joins as drawn instead: each section's seam at its
  first vertex and, between sections with as many vertices, vertex to vertex in order, smooth joins included, as
  build123d's loft does.
- **Breaking: by arc length throughout, reparametrized sections are fitted within 1e-8 mm, not composed exactly**
  (decision 3308). `LoftPairing.ArcLengthThroughout` still pairs within 1e-5 of a face, but a section's curve run
  evenly is now a B-spline fitted within a proved 1e-8 mm of it, at the face's own degree where that serves, rather
  than the exact composition at three times the curve's degree (9 or 12 across a conic). Such lofts have new poles:
  a quarter to nine tenths as many, often of a lower degree, the surfaces within 1e-8 mm of before (so, on a part a
  thousandth of a millimeter across, up to about a millionth of its size; NoOvershoot lofts move by up to 6e-6 of
  their volume, as their limiter acts on the poles). Lofts that fell
  back to uneven pairing because the composition passed degree 25 (Bézier sections of degree 9) or wasn't shown free
  of folds far from the origin now pair evenly.
- **`Patch`: a surface across a closed loop** (decisions 3313 to 3316 and 3318 to 3326; the guide's section 3,
  "Patches: a surface across a closed loop"). `new Patch(boundary, options)` and `Patch.Make` span one closed loop of
  edges, wires or curves, in any order and either way round, with a face: a plane where the loop is planar, the sphere,
  cylinder, cone or torus itself where the loop lies on one (asked tangent all round to its faces, or on a sphere with
  nothing tangent; `PatchConstruction.Quadric`, its seam and poles allowed inside the region,
  `modeling.patch-region-ambiguous` only where faces lie on both sides of the loop or it halves its sphere, the Coons
  patch or the plate wherever else the surface can't be used; on it the loop is held to at least its edges' own
  tolerance), a Coons
  patch (its edges the loop's curves exactly) where it has four sides, a plate otherwise or where
  `PatchOptions.TangentTo` (G1 to faces) or `Points` are asked. `patch.Report` (`PatchReport`) names the construction,
  the sides, the tolerance applied (`AppliedTolerance`: `PatchOptions.Tolerance`, 1e-4 mm, at most 1e-5 times the
  loop's size), the deviation measured both ways (128 points an edge, each local largest refined), the tangent angle
  (0° to 180°, so a patch folded back onto its face reads 180°), each point's distance from the face, and per edge
  given the patch's edge, its deviation, its `TangentAngle` and how it was matched to a face asked tangent
  (`PatchTangentMatch.Same` or `Coincident`). A patch off its boundary past the tolerance fails
  (`modeling.patch-inexact`); within it but past the edges' own tolerance it warns, `modeling.patch-tolerance-raised`,
  with the figure and the patch's edges that carry it, because a grown tolerance carries into every later Boolean; on a
  plate with nothing asked tangent it also gives `inside`, 2.5 times the figure, an estimate of how far inside the plate
  may be from the plate of the exact loop. `patch.Report`'s edges and faces follow the patch as it moves and mirrors, its patch edges the moved patch's own.
  Edge ends meet within a tenth of the applied tolerance. A plate is of degree 3 where a face is asked tangent and of
  degree 2 otherwise, which its boundary determines (the kernel's degree 3 left a C0 plate's middle to rounding), so a
  loop with sharp corners or of three curved sides is often refused as off its boundary: patch it in four-sided parts.
  The face is checked inside against a far finer approximation of its plate (`modeling.patch-inexact` past the
  tolerance), and refused (`modeling.patch-unsettled`, with the figures) where its middle isn't settled: with no
  tangency, a slight bend of the boundary moves it more than 2.5 times as far; asked tangent, built again from finer
  samples, it moves by more than half the tolerance (a point a tangent cap doesn't pass through). `PatchOptions.Timeout`
  (no limit by default) bounds a patch, `modeling.patch-timed-out` past it. New codes: `modeling.patch-not-closed`,
  `-not-one-loop`, `-loop-crosses`, `-degenerate`, `-folds`, `-inexact`, `-unsettled`, `-point-outside`,
  `-not-tangent`, `-corner-overconstrained`, `-tangent-face`, `-failed`, `-timed-out`, `-region-ambiguous` and the warning
  `-tolerance-raised`.
- **`Operations.Enclose`: faces of any surface sewn into one solid** (decision 3317): patches and other faces within
  1e-6 mm, turned outward, and checked before the solid is returned: `modeling.enclose-open` (the free edges),
  `-not-manifold` (edges on three faces or more), `-self-intersects` (faces crossing away from their shared edges,
  which the validity check passes), `-invalid` and `-no-volume`. A closed surface of one face (a sphere, a torus)
  encloses its solid.
- **New: `PatchConstruction.Variational`**, a trimmed degree-5 B-spline fill for loops of three and of five to
  eight sides (decision 3327).
- **Results change: were refused. Breaking.** `Patch` fills a loop of three or of five to eight sides with the
  variational fill (`Report.Construction` is `Variational`) before the plate, after the plane and the quadric. Loops
  the plate refused as off their boundary now mostly build; a loop the fill declines (a reflex corner, a corner nearly
  straight, points asked) goes to the plate as before. Four-sided loops are unchanged.
- **Results change: were wrong or refused late. Breaking.** `Patch` refuses a corner where an edge asked tangent meets
  one that isn't, and that edge leaves the face's tangent plane there, with `modeling.patch-corner-overconstrained`, now
  carrying the value `reason` (1: two faces' tangent planes differ; 2: this case) (decision 3328).
- **New: `ModelingDiagnostics.PatchFillDeclined`** (`modeling.patch-fill-declined`): where the variational fill
  doesn't apply to a loop and the plate is then refused, the refusal carries the fill's reason as this warning
  (decision 3327).
- **Results change: were built pinched. Breaking.** The variational fill declines a loop with a corner turning less
  than 30° (it was 10°), and one whose accepted surface curves more than 6 times as tightly close to a corner as
  elsewhere: such fills pinched at nearly straight corners (46 times the curvature elsewhere at a turn of 11°). Those
  loops go to the plate, and a refusal says why (decision 3327).
- **Results change: could be cut short silently (no loop tried did).** A side whose curve over the fill's domain can't be fitted within 1e-6
  is declined rather than used as fitted; the fill's domain checks its time limit too (decision 3327).
- The variational fill allocates about a third less, with the same results (decision 3327).
- **Breaking: a silent result made right. `Face.IsInside(point, tolerance)` is true where the point's distance from the
  face is at most the tolerance** (kernel decision 3336). It classified the face as a solid, whose ray walks only the faces
  of shells, so a point more than 1e-12 off the face was outside it whatever the tolerance: a point 1e-9 off a cylinder's
  side was outside it at a tolerance of 1e-3, and at sizes of 1e4 and more a face's own `PositionAt` points and centre
  could be outside it from rounding alone. A point within an edge's or vertex's own tolerance of it is inside, even where
  that is wider than the tolerance. A face wrapped in a shell of its own keeps the old test (`Shell.IsOnFace`), so it and
  the face alone can differ by up to the tolerance. build123d's `Face.is_inside` has the same fault and still has it:
  Kerf differs.
- `Operations.FullRound` on a face far from the origin no longer refuses it as lying outside the face: a 20 × 10
  rectangle turned 30° and 20° at (3e4, 2e4, 1e4) is rounded (area 189.26991), where it was refused with
  `modeling.no-solution` (kernel decision 3336). The same holds for the other checks that ask whether a point is on a
  face: a hole's start face, a full round's holes and boundary, and the history's test that a piece lies on what it came
  from, which may now keep a record it dropped (saying `Select.New` didn't know).
- An inward offset or shell whose flat faces meet says `offset.faces-meet` far from the origin too (kernel decision 3337).
- Results change: silent wrong results now fail. A Boolean of solids (`Subtract`, `Intersect`, `Fuse`, `-`, `&`, `+`)
  whose kernel result lost an edge where the inputs' faces cross is made again as the kernel makes a checked one, and fails
  with `boolean.section-edge-lost` if none of those ways keeps it, where it was a success with a piece missing: a thin
  bowl's rim (an offset or turned shell) cut by a box whose top lies in the rim's plane, tilted 0.001 degree across the
  rim's seam, lost the sliver above the rim (kernel decisions 3342 and 3343). The layer's own Booleans inside other
  operations (a twisted extrusion's holes, extrude-until, a tapered shell) are made again the same way.
- Results change: `Operations.Split` by a plane, face or shell within a few tolerances of a torus's, cone's,
  sphere's, cylinder's or revolved profile's seam, which kernel decision 3344 made fail, now gives the right pieces
  whichever side is kept, as does a sphere split through its poles by a planar B-spline face, which was silently
  wrong. The pieces' faces on the surface whose seam was moved carry the history of the faces given (kernel
  decisions 3350 to 3353). Not yet for a part whose curved faces share an edge round one axis (a
  cylinder with a filleted or chamfered rim, a stepped shaft from `Revolve`), nor for any part beside one in the same
  operation: the split is made as before; at scale 1e-3 within 1e-4 rad of its seams its pieces keep an edge grown over
  the sliver by the old seam, and measure right (kernel decision 3350's known limit).
- Results change: a subtraction, intersection or union with a part whose plane face runs a few tolerances from a torus's,
  cone's or revolved profile's seam is right; at small scales it silently lost the sliver between them (kernel decision
  3351). The seam moved first is the old seam's image in the history, so `Select.New` and `Select.Last`
  name only the edges the operation made, as where the seam is left in place, and `VerticesMadeBy` and `EdgesMadeBy`
  credit each moved rim vertex and seam to the step that made it (kernel decision 3354).
- Failures change: a fault of Kerf's own (`kerf.engine-fault`) met while a subtraction, intersection or union is made
  again with its spheres turned, or with its volume checked, fails the operation with that fault; the first result was
  kept, silently, or the first one's error given. A cap on a quadric (`Patch`) and a tapered extrusion's shell fail
  with such a fault rather than trying the next surface or the kernel's offset. Only a fault met turning the seams or
  spheres does this (it carries the value `turning` = 1); a fault met in the Boolean itself is handled as before.
- Results change: silent wrong results now fail. `Operations.Split` by a plane, and the shape's `Split` and `SplitBoth`,
  checked nothing: a plane through a torus's axis within a few tolerances of its seam gave `Keep.Top` nothing and
  `Keep.Bottom` a sliver of 3e-17 of the torus, or a half torus whole on one side and nothing on the other, each a
  success. Every split, by a plane, face or shell, now proves its pieces are the solids divided whichever side is kept:
  their volumes sum to each solid's, they close, none is inside out, none lies across a plane splitter that covers it,
  and no other splitting face passes through one uncut. One that
  isn't fails with `kerf.invalid-result`. A split by a face or shell gives the layer's own failures first, as before.
  Breaking: such a split fails even where the side kept happened to be right (kernel decisions 3344, 3345, 3347,
  3348 and 3349).
- An ordinary split by a face or shell (`Operations.Split`, as Swarf's Up to a face makes it) no longer warns
  `boolean.solid-builder-unused-faces`. From 0.11.0 every such split, right as it was, carried it: it came from sorting
  the pieces against the splitter's half-space, not from the split (kernel decision 3355). A split still carries every
  warning its own Boolean gives.
- `Operations.Split` by a face or shell with `Keep.Top`, `Keep.Bottom` or `Keep.Both` now proves its pieces as
  `Keep.All` does: a piece that isn't valid, or pieces whose volumes don't sum to the solid's, fail with
  `kerf.invalid-result` rather than being returned (a split that gave an invalid piece succeeded before). It costs up
  to about 60% more on a split of a holed plate, mostly the validity check (decision 3356).
- Results change: were wrong. A split by a face or shell (`Operations.Split`, the shape's `Split` and `SplitBoth`) now
  tells which side of the splitter each solid piece lies on from the piece's own faces on the splitter: on top where they
  face against the splitter's normal. The half-space it used before put its reference point a unit off the splitter at any
  scale, so a splitter folding back over the object (an S or spiral shell, a smooth S face at scale 1, any of them at a
  small scale) could put a piece on the wrong side with no warning. A piece against the splitter from both sides (a
  sheet twisted through the solid, a shell whose faces' normals disagree) is on neither: `Keep.Top`, `Keep.Bottom` and
  `Keep.Both` fail with the new `modeling.split-no-side`, and `Keep.All` returns it last with that warning; a piece
  whose side couldn't be read (no point found inside its face on the splitter) is treated alike under its own code,
  `modeling.split-side-unknown`, never given a guessed side. A closed
  splitter now has sides: a sphere's face keeps its inside beneath its outward normal, where `Keep.Top`, `Keep.Bottom`
  and `Keep.Both` failed `modeling.not-split`. Sorting costs about 0.1 ms a piece where the half-space cost 2 to 20 ms;
  with the check above, a split by a face costs less than in 0.11.0 on every case measured (decision 3358).
- **Sections, slices and intersections with a face that isn't elementary can now fail with `boolean.section-contact-missed`**
  (kernel decisions 3359 to 3362), where the kernel's section is proved to miss a tangential contact (a tangent line
  returned as its two ends, a touch point as nothing) instead of returning it silently incomplete.
- **A hole drilled into a bore's wall cleans the same on every platform** (the clean; the Boolean before it can still say `boolean.made-again-closed` on one platform and not another at some angles, a 0.13.0 item) (kernel decisions 3363, 3364 and 3366; Swarf's
  request 77). The common of a bored block with a hole's tool, a sliver touching the bore along its seam, warned
  `modeling.not-cleaned` on macOS arm64 and not on Windows x64; it is now cleaned, valid and right everywhere
  (`GluedEdgeCurvesTests`).
- **The layers' argument exceptions are Kerf's own, the caller's by `Diagnostic.Whose`** (decision 3368; Swarf's
  requests 70, 80 and 81). Every argument exception Kerf.Modeling and Kerf.Sketching throw is now their own type,
  derived from .NET's `ArgumentException`, `ArgumentOutOfRangeException` or `ArgumentNullException` with the same
  message, parameter name and value, so code catching those still catches it; `Diagnostic.Whose` says `Whose.Caller` of
  it, as of the kernel's (`new Box(-1, 1, 1)`, `new Cylinder(0, 5)`, `new Sphere(-1)`, `new Polyline(onePoint)`). Only a
  test of the exact type (xUnit's `Assert.Throws<ArgumentException>`) sees the change: use `Assert.ThrowsAny`, or test
  `Whose`. KERF0004 now makes a layer source that throws .NET's own an error.
- **Clearer words** for three argument errors: `new Polyline(onePoint)` says "A polyline needs at least two points."
  (was "Polyline requires two or more pts"), `FilletPolyline` "A filleted polyline needs at least two points.", and
  `new Line(points)` of other than two "A line through points needs exactly two, not n."; each names `points`.
- **An info is carried as a warning is, and never thrown** (decisions 3371 and 3373): `boolean.made-again-closed` with
  `exact` 1, or with every gap left within tolerance (`gaps-left-within-tolerance` equal to `gaps-left`, as the leaning
  bowl's Boolean of Swarf's request 75), is now `Severity.Info` on the result, `ModelShape.Warnings` and `WarningHistory`; where nothing carries a diagnostic
  (a measure, a kernel shape asked alone), a warning is still thrown as a failure (decision 3031), an info only traced.
- **A carried warning is the same `Diagnostic` instance on every object that carries it** (decision 3372; request 78),
  so "the same warning" may be told by reference; documented on `WarningHistory.Own` and `ModelShape.Warnings`.
- **A result operation gives what the geometry decides as a failed result, not an exception** (decision 3374): from
  `Operations.BoundingBox` a shape with no extent along an axis or an empty box is `modeling.construction-failed`, and
  unbounded geometry `modeling.box-not-finite`; `Operations.Extrude` of a face that isn't planar, with no direction,
  `modeling.not-planar`; `Operations.Fillet` of a sketch or curve whose wire isn't planar, `modeling.not-planar`.
- **A default `CurveExtent` is refused as the caller's** (decision 3374): `Edge.TrimToOther`, `PolarLine` and the
  arcs with a limit (`CenterArc`, `EllipticalCenterArc`, `ParabolicCenterArc`, `HyperbolicCenterArc`,
  `TangentRadiusArc`) checked it late (a `NullReferenceException`, or a failure of the build); now an
  `ArgumentException`, `Whose.Caller`, from each constructor and its `Make` alike.
- **A curve of loose edges can be filleted and chamfered**: `Operations.Fillet`/`Chamfer` of a `Curve` and
  `Curve.Fillet2D` on a curve whose edges aren't in a wire threw .NET's `ArgumentOutOfRangeException` (out of a result
  operation); the edges are now joined end to end into wires and edited as those.
- **Clearer words** for two more argument errors: the chamfer's reference edge that doesn't meet a corner chamfered
  ("reference edge not in edges"), and `ConstrainedLines` of two points ("Internal error - 1st tangency can't be an Axis
  | point", now the caller's, documented on the constructor).

- **Breaking: what a `catch (ArgumentException)` catches.** These threw an `ArgumentException` and now throw a
  `ModelingException` (an `InvalidOperationException`, `Whose.Refusal`) or return a failed result, so a
  `catch (ArgumentException)` round them no longer catches them (decision 3374):
  - `Operations.BoundingBox`, `Operations.Extrude` (a face that isn't planar, no direction) and `Operations.Fillet` (a
  sketch's or curve's wire that isn't planar): a failed result now, where the exception escaped the result before.
  - `Curve.Fillet2D` and `Sketch.Fillet2D` of a wire that isn't planar: a `ModelingException`, `modeling.not-planar`,
  `Whose.Refusal`.
  - Constructors that build through the layer's own step threw a `ModelingException` (`modeling.construction-failed`)
  for these already; only the code is new where one is reached.
  The open-wire and unsewable-faces checks changed too, but internally: no public member's exception changes
  (`Shape3D.DraftPrism` and `Face.Make` check closure first, and adding sheets rethrows its own `ArgumentException`).
- **Results change: were wrong (silently). `CornerPairing.Matched` joins smooth sections vertex to vertex** (Kerf 0.12.0, decision 3376; Swarf's request 72). Where neither section of a pair has a sharp corner, Matched now joins their smooth joins as it joins corners, where that doesn't turn one section against the other by more than 5°: with as many joins on each, judged by their mean offset (feature to feature, so a stretched rounded rectangle joins side to side); with different counts, only where every join of the section with fewer lies within 5° of its partner, so offsets either way can't cancel into a twist (a rounded rectangle to a slot is paired as before). A smooth join is a vertex where the pieces meet tangent and the curvature changes by a tenth or more, and where the shorter feature either side (however many pieces it is drawn in) turns at least a degree away from the other's curve: a line meeting an arc, as in rounded rectangles and slots, or arcs whose radii differ by a ninth or more. So results change only for pairs where both sections have such joins and pass that test. Circles and ellipses cut into arcs, G2 splines cut into pieces, circles drawn as cubic Béziers of spans up to about 120°, ovals nearer a circle, and circles with tiny tangent lines (as imports close gaps) have none, and are paired as before, wherever they are cut. Before, such pairs were paired by arc length from the seams, so a side's points met the other section's corner: a straight loft between rounded squares brought in all round (Gridfinity's foot) was not a true slope and came out 0.89 mm³ short. It is now exact, and its Smooth loft, refused before (`loft-not-proved`), builds. Where a loft so matched would be refused as folding or unproved, it is built as before instead and warned (`modeling.loft-pairing-approximate`, `fell-back` 1, naming the refusal). Matched stays the default. Pairs with corners are matched as before.
- **Results change: convention. A `Straight` loft's faces are planes, cylinders and cones where they lie on one, its sections' lines and arcs stay lines and circles, and its edges along the loft are lines** (decision 3377; Swarf's request 73). As 0.11's ruled loft made them; 0.12's previews made every face and edge a B-spline of the same shape. A face between two lines in a plane is that plane; one between two arcs of circles on one axis is a cone, or a cylinder where the radii are equal. Other faces (a twisted square's sides, a line to an arc) stay B-splines, their lines still lines. The shape is the same: where the plain faces can't be built, the loft is built as before. `GeometryKind` selectors and a corner's `Radius` read as they did in 0.11. Smooth lofts are unchanged, and NoOvershoot ones but for two free sections, which are built as Straight.
- **Fixed: `modeling.loft-section-edge-on` named the wrong section after a point given first** (decision 3378; Swarf's request 74). It counted only the sections with edges, so both its value `section` and its words named the section before the one refused. So did `modeling.not-planar`'s value for an end that can't be capped, and `modeling.loft-connectors-cross` and `modeling.loft-tags-collapse`. All now count the point. As with every loft diagnostic, the value `section` counts from 0 and the message from 1 ("Section 1" is value 0). Its documentation now says so.
- Results change: were wrong. `ExportStep` of a turned or extruded face whose basis curve is trimmed short of the face
  writes the surface over the whole face (kernel decision 3379; Swarf's request 67): read back with `ImportStep` it was
  a valid face whose edges lay up to 3.57 mm off its surface, its loose box short and its volume off by up to 2.1%,
  unsaid. `ImportStep` now warns `exchange.tolerance-grown` where a file's edges or vertices need tolerances above 1 mm
  to reach its surfaces, naming the parts (decision 3380).
- **Sweeps are measured before they are built, and a sweep that would be wrong is refused** (kernel decisions 3383 to
  3387). Each silent wrong volume found is now refused, made right, or said:

  | Before 0.12, built and valid | Volume | Now |
  |---|---|---|
  | Disc along a spline at 1.02 and 1.1 times its tightest radius | Pappus (wrong: it folds) | `modeling.sweep-too-tight` |
  | Disc along a planar spline at 1.5 times its tightest radius | Pappus (wrong) | `modeling.sweep-too-tight` |
  | Transformed corner of 30° | −6.7% | refused, or exact with `Mitered` |
  | Transformed corner of 90° (a disc) | −50% | refused, or exact with `Mitered` |
  | Transformed corner of 150° | −93% | refused, or exact with `Mitered` |
  | Transformed corner of 179° | 0.006 for 80 | refused (`modeling.sweep-corner-too-tight` with a rule) |
  | Turn of 0.5° under OCCT's 0.57° corner tolerance | −1.9e-5, tilted | a corner, by its rule |
  | Closed 3D loop, corrected Frenet frame | failed to close | closes: the closing twist is spread |
  | Any sweep at a thousandth of the size (a steep helix, a rectangle) | up to +1.1% | within 1e-4, and said |

  New codes: `modeling.sweep-corner` (values `join`, `angle`), `modeling.sweep-corner-too-tight` (values `edge`,
  `trimmed`, `length`), `modeling.sweep-too-tight` (values `radius`, `extent`, `at` and the point) and
  `modeling.sweep-up-along-path`.
- **A sweep's surfaces are fitted to its sections' size** (review 1, M1): to 1e-4 of the sections' reach from the path,
  up to a reach of 1, and 1e-4 beyond, where they were fitted to an absolute 1e-4 whatever the size, so a sweep a
  thousandth of the size was up to 1.1% off with nothing said. The fit is never finer than 1e-6 (ten times the least
  tolerance a shape keeps): below a reach of 1e-2 it is coarser than 1e-4 of the reach, and the sweep says so,
  `geometry.conversion-inexact` (values `largest`, the fit, and `tolerance`, 1e-4 of the reach). Sweeps of sections
  reaching 1 or more are fitted as before.
- **Breaking: every `Operations.Sweep` form returns `Result<Swept<T>>`**: the shape (`.Value.Shape`) with its
  `SweepReport` (the frame, the largest twist, the closing twist, the tightest bend and the corners), as
  `Loft` returns its report. Where code read `Sweep(…).Value`, it reads `Sweep(…).Value.Shape`.
- **Breaking: a sweep's path is an `IShape1D`** (an edge, wire, `Curve`, `Helix`, line object), not a kernel `Shape`:
  pass the curve itself, not `curve.AsShape()`. The forms taking a list of edges stay.
- **Breaking: `ModelSweepOptions.Frame` replaces `IsFrenet`, `Normal` and `Binormal`; the `SweepGuide` class is
  removed.** `ModelSweepFrame.MinimalTwist` (the default) turns the section no more than the path's bending makes it;
  `ModelSweepFrame.Up(axis)` keeps its attitude to a direction, which on a helix about the axis is the old Frenet frame
  exactly: a thread or a spring writes `Frame = ModelSweepFrame.Up(axis)` where it wrote `IsFrenet = true`. On a path
  whose slope against the axis changes, the section keeps the tilt it starts with and doesn't stay square to the path,
  so the sweep holds less than the section's area times the length (31.07 against 31.38 on a climbing spline).
  `ModelSweepFrame.Rail(curve)` turns it towards a curve, by length: write it where `Binormal = curve` was. The fixed
  `Normal`, whose section didn't stay square to the path, is gone without a replacement. The frame asked is the only one
  tried: `modeling.sweep-frame-changed` is removed, as no other frame is fallen back on.
- **Breaking: `ModelSweepOptions.Corners` replaces `Transition`; corners are refused by default, and the transformed
  corner is gone.** A join turning by more than `Constants.AngularTolerance` (1e-5°) is a corner: `SweepCorners.Refuse`
  (the default) fails with `modeling.sweep-corner`; `SweepCorners.Mitered` (the old `RightCorner`) and
  `SweepCorners.Round` (`RoundCorner`) treat it. Write `Corners = SweepCorners.Mitered` where `Transition =
  TransitionMode.RightCorner` was, and choose one where a path with corners was swept with the default.
- **Breaking: `PlacementAt` and `Placements` default to `CurveFrameMode.MinimalTwist`**, where they defaulted to
  `Frenet`, so a section placed on a path lies in the frame the sweep carries it in. On a planar path the placement is
  the same except past an inflection, where Frenet's normal flips to the other side; on a 3D path it differs by the
  turn Frenet makes about the tangent. **Migration:** write `frameMode: CurveFrameMode.Frenet` to keep the old placement.
- Figures that move with the minimal-twist frame on 3D paths: a rounded rectangle along a 3D spline holds 35.556833
  where it held 35.556907; four mixed sections along a 3D spline, placed with `PlacementAt`, build at 46.788942 (the
  corrected Frenet sweep failed and fell back on Frenet, 46.788903); placed in Frenet frames, which are 11.7°, 152.1° and
  161.1° off the sweep's there, their surface crosses itself and is refused (`construction.sweep-folds`); a two-section sweep that asked for the fixed normal (5, 0, 1) held 19.83, and in the
  default frame holds 6.981, as the corrected Frenet frame did; the introductory example 14's 45° corner, transformed
  by default to 91398.22 (6.8% short), is mitered, 98018.448. Planar paths are unchanged.
- **Breaking: `SweepReport.ProfileExtent` is `TightestExtent`, and the report's corner record `SweepCorner` is
  `SweepCornerReport`**, so the tightest bend's fields share a prefix and the record isn't taken for the rule
  (`SweepCorners`). `SweepReport` gains `LargestTilt` and `TiltPoint`, positional after the tightest bend's fields: code
  that constructs or deconstructs it by position adds them. `LargestTwist` is unwrapped, so it may pass 180° (an up
  direction on a steep helix: 448.3°, reported before wrapped into a half turn).
- An up direction that tilts the section more than 1° off square to the path warns, `modeling.sweep-tilted` (values
  `degrees`, `x`, `y`, `z`), and the report gives the tilt and where it is; one the path's tangent comes within 1e-3 rad
  of anywhere, proved between samples from the curvature, is `modeling.sweep-up-along-path`.
- A closed path with corners round which the minimal-twist frame comes back turned (a closed 3D polygon) fails as
  `construction.sweep-closed-corners-turned`, saying to fillet its corners, where it failed as crossing itself or
  invalid; a mitered corner where a straight edge meets a curved one, which OCCT's miter often can't build, adds to its
  failure to use `SweepCorners.Round` or end the curve straight.
- Fixed false refusals: a rib reaching nearly to its arc's centre, a square offset from a twisting loop (kernel decisions
  3391, 3392). The tightest ratio no longer depends on the size of the sweep (0.2319 at size 1 and 0.2748 at 1000 for an
  L along straight runs, now 0.274768 at both; kernel decision 3394).
- A face with holes is swept as the outer sweep with the holes' sweeps inside it, without a Boolean: as cavities round
  a closed path, and along an open path as one shell with a ring at each end (kernel decision 3397). A tube along a
  closed spline at a thousandth of the size took 11.7 to 22 s, now 0.24 to 0.32 s; at size 1, 0.83 s, now 0.25 to
  0.7 s. Along an open spline: 4.3 s and 0.9 s, now 0.13 s and 0.2 s.
- A small sweep whose surfaces are exact (lines and arcs swept along lines and arcs) no longer says its fit is coarse
  (kernel decision 3399).
- `PlacementAt(0)` in the minimal-twist frame no longer carries the frame along the curve: 0.19 ms on filleted straight
  runs, where Frenet takes 0.04 ms; a placement further along costs up to about 2.4 times Frenet's (kernel decision 3396).
- An up direction on ordinary 3D splines builds again where its tangents keep well off it (kernel decision 3395).
- **Tags: modeling names on vertices, edges and faces** (decisions 3400 to 3404; the guide's section 4, "Tags").
  `part.WithTag("lid", face)` (and `WithTags`, `WithoutTag`) names sub-shapes of a `Part`, `Sketch`, `Curve` or
  `Assembly`; `Tagged("lid")`, `TaggedVertex`, `TaggedEdge` and `TaggedFace` find them, `ShapeList<T>.Tagged` in a
  selection, and `Selector.Tagged` as a selector step, written `Tagged("lid")`, which `Selector.For` offers first where
  a tag is on exactly what was picked. Placed copies (`Moved`, `Located`, `*`, `Rotated`, `Translated`, a new label or
  color) keep them; an operation that changes the shape doesn't, and asking what it made for one is
  `modeling.tag-not-carried`, never a guess (`Mirrored` doesn't; a mirror placement through `Moved` does). `FindRegions` and `FillOutline` carry the tags of the curves they are
  given to the faces' edges and vertices, every piece of a split edge included; a tagged vertex where two lines run on
  in one stays a vertex; a tag on a curve that encloses nothing is warned of, `modeling.tag-lost`, and changes
  nothing of the faces. Tags travel on objects: give `FindRegions` the `Curve` (`SketchSolution.ToCurve`), not its
  edges, which carry none (a tag asked of the result then says so). New codes:
  `modeling.tag-not-found`, `modeling.tag-not-carried`, `modeling.tag-ambiguous` (value `matches`) and
  `modeling.tag-lost`. Tags take no part in equality. Untagged objects and curves give exactly what they gave.
- **Breaking: `Selector.Apply` and `Selector.For` take the object (`IShape`), not a kernel `Shape`** (decision 3403):
  a kernel shape carries no tags, so a selector with a `Tagged` step can't be applied to one. Pass the object:
  `selector.Apply(part)`, not `selector.Apply(part.AsShape())` (or `part.Shape`); `Selector.For(part, picked)`. Code
  passing a `Part`, `Sketch` or `Curve` already compiles unchanged; code passing a kernel `Shape` still compiles, as a
  `Shape` is an `IShape`, and selects as before.
- **Results change: were wrong. `Volume`, `Area`, `Center` and the moments of a part whose edges' tolerances grew are
  right** (Kerf decisions 3407 and 3408). The pieces of a plate of 20 by 20 holes at a scale of 1e-3, split by a tilted
  plane, measured 5e-4 to 9e-4 low, as did its `Subtract` and `Intersect` with a half space.
- **Results change: were wrong. `Split` by a plane fails `kerf.invalid-result` where a piece whose edges grew past 1e-7
  isn't valid, as `Split` by a face or shell and the Booleans do; and `Split` of a shape inside out fails `kerf.invalid-input`, by a plane, face or
  shell** (Kerf decision 3410). NIST's CTC-05 split across its middle gave pieces with unorientable shells, and a
  reversed compound split by a plane gave pieces of negative volume, as successes.
- **Reference points** (decisions 3411 and 3412; the guide's section 3, "Wireframe"): `ReferencePoints.Along(edge or
  wire, fraction)` by arc length (0 and 1 the ends exactly), `Between(curve, from, to, fraction)` either way along an
  open curve and across a closed one's start, `OnFace(face, u, v)` (fractions of the
  parameter box, checked inside the trimmed face), `Cylindrical` and `Spherical` about an axis (quarter turns and poles
  exact). Failures are results with the cause as values: `modeling.point-not-on-curve` (`distance`) and
  `modeling.point-outside-face`.
- **Splines with conditions on their tangents** (decision 3413): `new Spline([new SplinePoint(p) { Tangents = [...],
  Weight = w }, ...])`, each point free or holding every condition at once: `SplineTangent.Along` a direction,
  `PerpendicularTo` a plane (along its +normal), `TangentTo` a plane, `TangentToFace`. Each is measured on the curve
  to 1e-9 rad; conditions that can't all hold fail, `modeling.spline-tangents-conflict` (`point`, `angle`) or
  `modeling.spline-tangent-undefined`, and points in a row within 1e-6 fail `modeling.spline-points-coincident`.
  `Weight` is the tangent's length scale (not a NURBS weight); left out, the kernel's length, as before. `Spline.Points` and `IsPeriodic` give what it
  was made from. Splines through free points are made exactly as before.
- **Breaking: `Spline(points, tangents, tangentScalars, periodic)` and `Spline.Make(points, tangents, tangentScalars,
  periodic)` are removed** (decision 3414). Put each tangent on its point: `new Spline(points, [t0, t1])` is
  `new Spline([new SplinePoint(p0) { Tangents = [new SplineTangent.Along(t0)] }, p1, …, new SplinePoint(pn) { Tangents =
  [new SplineTangent.Along(t1)] }])`; a tangent at every point goes on every point; a scalar s is that point's
  `Weight = s`. The curves are the same. `new Spline(points)`, `new Spline(points, periodic: true)` and their `Make`s
  are unchanged.
- **Curves joined smoothly** (decision 3415): `Curve.Join(elements, smoothAt)` joins lines, arcs, splines and other
  curves end to start (their ends within their vertices' tolerances, as `Wire.FromEdges` joins them) into one `Curve`, bending the splines beside each join in `smoothAt` to meet their neighbours
  smoothly; fixed curves must already meet within the angular tolerance, else `modeling.join-not-smooth` (`join`,
  `angle`). `curve.Joins()` reports every join of a curve that is one chain: the index in `Edges()` of the edge it
  ends, its point, the angle it turns through, and whether that is smooth.
- **Tagged points along an edge** (decision 3416): `curve.WithTag("drill", edge, 0.25)` tags a point part of the way
  along an edge; `TaggedPoint(tag)` and `TaggedPoints(tag)` give the points a tag names (`TaggedPoint`: the point, its
  vertex or its edge and fraction), vertices included. Moves keep them, and `FindRegions` and `FillOutline` carry them
  to the piece of their edge that holds them. Tables without such points behave exactly as before.
- **Breaking: `BlendCurve`'s `tangentScalars` is renamed `weights`** (decision 3413), in the constructor and `Make`:
  `new BlendCurve(c0, c1, tangentScalars: (2, 0.5))` is now `new BlendCurve(c0, c1, weights: (2, 0.5))`; positional calls
  are unchanged, and so is the curve. A weight there, as on a `SplinePoint`, is a tangent's length scale, not a NURBS
  (rational) weight.
- **Breaking: positions along a reversed wire follow its orientation** (decision 3418). `PositionAt`, `TangentAt`,
  `PlacementAt`, `Placements`, `DistributePlacements`, `ParameterAt`, `ParameterAtPoint`, `StartPoint`, `EndPoint`,
  `Trim`, `OrderEdges` and a selection's `OrderBy(path)` walk a wire as `Edges()` gives its edges, each the way it runs
  in the wire, as `ReferencePoints.Along` and `Positions(deflection)` already did. **Only reversed wires change**
  (`IsForward` false), but they are common: **the wires of faces reversed in their solid are reversed, about half a
  solid's faces (3 of the 6 outer wires of a `Box`, 4 of 7 and 1 of 2 inner wires of a box with a hole through it), so
  code that walks `face.OuterWire()` or `face.InnerWires()` sees the change**; so do a mirrored sketch's wires, the outer
  wire of a flipped face and `wire.Reversed()`. For example `new Box(3, 4, 5).Faces()[0].OuterWire().Trim(0.2, 0.7)`
  ran from (-1.5, 1.6, -2.5) to (-1.5, -1.6, 2.5) and now runs from (-1.5, -2, 1.1) to (-1.5, 2, -1.1), the same loop
  walked the way its edges run. Forward wires, those holding reversed edges included, and edges give the same points
  and tangents as before. On a reversed open wire
  the start and end swap and positions run from the other end: `PositionAt(f)` is what `PositionAt(1 - f)` was, and
  `TangentAt(f)` what `-TangentAt(1 - f)` was. A reversed closed wire keeps its start (where `Edges()` begins, which
  needn't be the forward wire's start) and runs the other way round; to walk it from the forward wire's start, offset by
  that point's position: `var s = reversed.ParameterAtPoint(forward.StartPoint());` then
  `reversed.PositionAt((s + f) % 1)`. Seen through them: `Offset2D` with `Side.Left` or `Side.Right` of a reversed wire is to that
  side as the wire now runs, as it already was for a reversed edge; text along a reversed path, and a pattern of
  placements along one, run the other way. To keep the old positions of a reversed open wire, walk it turned back to
  forward: `((Wire)wire.Reversed()).PositionAt(f)`. build123d (0.13) still walks a reversed wire as if it
  weren't reversed (the name map's "Deliberate differences").
- **Results change: were wrong. `PlacementAt` with the Frenet frame (the default) on a wire holding a reversed edge**
  (decision 3418): its Z ran against the wire's tangent along that edge, on a forward wire too; it now points the way
  the wire runs, as `TangentAt` does. And on a closed wire, `ParameterAt(1)` gave the start's parameter, so
  `PlacementAt(1, frameMode: CurveFrameMode.MinimalTwist)` had the tangent the wire starts with; it now ends as the
  wire does. `ParameterAtPoint` of a closed wire's start is 0, never 1, and so is any point on the wire
  within `Constants.Tolerance` (of length) before its end, the very end included (`Trim(0.5, closed.EndPoint())` is the piece from 0 to
  0.5). A forward closed wire holding a reversed ellipse gave its start as 1.0000000003, so
  `Trim(w.PositionAt(0), w.PositionAt(0.6))` gave the piece from 0.6 to the end; it now gives the piece from 0 to 0.6.
- **Results change: were wrong. A wire that starts or ends with a degenerate edge** (the outer wire of a cone's
  side face, which starts at the apex) gave NaN from `PositionAt` and `TangentAt` at 0 or 1, and `PlacementAt` and
  `DistributePlacements` threw there; the walk's ends are now those of the first and last edges with a length, so 0 is
  `StartPoint()` (decision 3418).
- **Breaking: a reversed edge's `Positions(deflection)` and `Placements(deflection)` run from its start** (decision
  3418), as its positions do: `[0]` is `StartPoint()` and the last `EndPoint()`. They ran from the end of its curve,
  the edge's end, with each frame already turned to the edge's direction. Forward edges and every wire are unchanged.
  To keep the old order, reverse the list.

## 0.11.0

0.11.0 is the API release, the one rename before 1.0. The public names follow one set of rules (the full list, old to
new, is `docs/name-map/renames/0.11.0.tsv`; nothing that is persisted changes), Kerf.Modeling's twins of kernel types
are gone for the kernel's (`Placement`, `Frame3D`, `Axis3D`, `Continuity`, the export options, …), every angle is an
`Angle`, each object makes itself (`Box.Make`), and objects carry their warnings in place of the capture scope.
Beside the names, more results that came back as a success while wrong are now right or fail, and checked operations
are quicker with the same results. To upgrade, rebuild against the new names (`kerf-rename rewrite-twins` and
`wrap-angles` rewrite much of it), check each `==` on placements, frames, axes and objects, and read the new codes and
warnings. The kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In detail" names
its decision.

### New

- **Each object makes itself:** `X.Make(…)`, one for each constructor of the 48 objects, returning a `Result<X>`
  (`Box.Make`, `Text.Make`, `ConstrainedArcs.MakeCenteredOn`, …); `Operations` holds operations only, among them
  `FillOutline`, `ConvexHull`, `FindRegions`, `MeshToSolids`, `ConnectEdges`, `Sew` and `Interpolate`.
- **Angles:** `Kerf.Geometry.Angle`, made by `Angle.FromDegrees` or `FromRadians` and read by `.Degrees` or `.Radians`,
  for every angle the layer takes or gives; a sketch or part made in degrees computes with the same numbers, to the bit.
- **One set of frames:** the kernel's `Placement`, `Frame3D`, `Axis3D` and `EulerSequence`, with the layer's behavior as
  extension members; the part objects take `placement:`; `PlacementList`, `GridPlacements`, `PolarPlacements` and the
  other placement families.
- **Objects carry their warnings:** `obj.Warnings`, the same as its operation's `Result.Diagnostics` after any its
  inputs carried, and `WarningHistory` (`Own`, `Inputs`); alike warnings one step met are one, with `Diagnostic.Count`;
  `Diagnostic.Whose(exception)` says whose an exception is.
- **Tolerant comparisons:** `IsNear` is a distance and an angle, with `Constants.NearTolerance` and
  `NearAngularTolerance` (both 1e-5) by default; `PointComparer.Rounded` and `PlacementComparer.Rounded` key sets;
  `ParallelTo` and `NotParallelTo` of a frame take a `planarTolerance`.
- **Lofts paired by arc length exactly:** `LoftPairing.ArcLengthThroughout` for `ControlledLoft`, within 1e-5 of a
  face's width, asked for (the default is unchanged), with `LoftReport.PairingDeviation` and `Pairing` and the warning
  `modeling.loft-pairing-approximate`.
- **New warnings and codes:** `boolean.made-again-closed` (read `exact`), `construction.loft-knots-merged`,
  `mesh.volume-short`, `modeling.sweep-frame-changed`, `modeling.sheet-failed` and `modeling.nothing-exported`.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- **Chamfers by an angle:** a 3D chamfer by a distance and an angle was made by two distances, the second
  `distance·tan(angle)` (30° asked on a 60° edge gave 35.1°), and a 2D one likewise (35.10° at a parallelogram's 60°
  corner, 21.21° at its 120°; 52.77° for 40° beside an arc); an angle that can't close was built at another (60° on a
  hexagonal prism's upright gave 38.8°). Each has the angle asked, or is refused. A 2D chamfer on a face whose two edges
  meet at both ends chamfered the other corner.
- **Stored positions:** after a move, turn or mirror, `Polygon.Points`, `SlotCurve.Curve`, `SlotCenterPoint`'s points,
  `TangentRadiusArc`'s points, `Airfoil.CamberLine` and `Triangle`'s edges and vertices stayed where the object was
  built, and a `Polygon`, `SlotCurve` or `SlotCenterPoint` built with a rotation gave the points before the turn; an
  assembly's children stayed put under its mirror, scale and other transforms.
- **Drafts and pockets:** `DraftPrism` through all or up to a face from a profile off the part cut short or nothing (a
  square at 3 above a block of 1, nothing), and a taper left a skin across the hole's bottom; a pocket whose cut took
  nothing away was valid. `Draft`, `DraftPrism` and `SplitByPerimeter` wrong by a large part of the part, and fillets
  and chamfers likewise, fail `kerf.invalid-result`; fillets ending on a seam are right.
- **Split:** by a face or shell, `Keep.Inside` and `Keep.Outside` returned every piece, and `Keep.All` returned pieces
  that weren't valid or didn't sum to the solid.
- **Comparisons:** `IsNear` was a five-place rounding, so points 2e-10 apart could be apart and 1.7e-5 apart near, and
  a point mirror was near the identity; `Edge.IsGeometricallyEqual` rounded too. `ParallelTo(frame)` ignored the angle
  for a line or a conic and read its degrees as millimeters for a spline. A selector's axis a few millionths off Z was
  saved as `Axis.Z`, which selected other faces.
- **Warnings dropped:** `Split`, fillets, chamfers, drafts, cleans and `FindRegions` dropped their kernel step's
  warnings, and some warnings (`modeling.not-cleaned`, the measured-box warnings, a loft's) went only to a capture
  scope; each now reaches the result and its object.
- **Lofts and imports:** a ruled `Loft` through three circles named a section's circle as a lateral edge;
  `ImportStep` read a face whose bound isn't in the file as its whole surface, now left out and named.

### Breaking changes

These no longer compile or link; each says what to do instead.

- **The names:** `docs/name-map/renames/0.11.0.tsv` has every one, old to new. Kerf.Modeling's twins go for the
  kernel's: `Location` (`Placement`), `Plane` (`Frame3D`), `Axis` (`Axis3D`), `RotationOrder` (`EulerSequence`),
  `ContinuityLevel`, `FrameMethod`, `Kind`, `PrecisionMode`, `Transition`, `Unit`, `ImportLimits`, the export options,
  `MeshTolerances` and `OrientedBoundBox`; constructors become factories (`Placement.At`, `Frame3D.Of`,
  `Axis3D.Through`). `kerf-rename rewrite-twins` rewrites a project.
- **Angles:** every angle is an `Angle`: write `Angle.FromDegrees(d)`. `AngleInDegreesTo` and `SignedAngleInDegreesTo`
  (and its hidden −Z reference) go for `AngleTo` and `SignedAngleTo(other, reference)`.
- **Factories:** `Operations.Make…` go for `X.Make(…)`, and the static factories on kernel shapes (`Solid.MakeBox`,
  `Edge.MakeLine`, `Wire.Make`, `Face.Make`, …) go, each with a public route in the kernel; a `Result<Box>` is not a
  `Result<Part>`: write `var` or `.Map(b => (Part)b)`.
- **Warnings:** `Warnings.Capture()`, `WarningScope`, `Warnings.Warn` and `Note` are gone: read `obj.Warnings` or the
  result. `Bounds()` and `Tessellate` return results; `Face.OuterWire()` is the kernel's `Result<Wire>`.
- **Kernel shapes:** Booleans and operators on kernel shapes (`shape.Cut`, `a + b`, `a - b`, `a & b`) and their
  `Fillet`, `Chamfer`, `Fillet2D` and `Chamfer2D` shorthands are gone (they compiled, then threw
  `MethodAccessException`): wrap the shape (`new Part(solid)`) or call the kernel's operations, which return a `Result`.
- **Operations' forms:** a chamfer is one of three forms (a distance; two; a distance and an angle); the single edge or
  vertex forms of `Fillet` go; vertex forms are typed by their target; each of `Mirror`, `Scale`, `Split`, `Offset`,
  `Project`, `Sweep`, `Revolve`, `Extrude`, `Thicken` and the rest has one set of forms. `Mirror`'s and `Split`'s plane,
  `Scale`'s factor, a revolve's axis and `Mirrored`'s plane are required. `Text` takes a `ModelTextOptions`,
  `ExportDxf` a `DxfWriteOptions`, `Wedge` its top corners as `(X, Z)` pairs; `Face.Geometry` is `PolygonKind`,
  `TryGetPlane` gives a `Frame3D`, `Upcast()` is `AsShapes()`, and some parameters are renamed.
- **`Diagnostic.Whose`** replaces `IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug`.
- **Removed, one member per job:** `Cross`, `Distance` (`DistanceTo`), `ComputeVolume`, `ShapeOf(IShape)`,
  `ModelShape.AsShape()`, `Center()` on a point or a box, `Vector3D.Rotated(Axis, double)`, the vectors' `IsEqual`
  (`IsNear`, another test), the twins' formatted text and conversions.

These compile but behave differently; each says what to do.

- **Equality:** the kernel's `==` on placements, frames and axes is exact, where the twins rounded to five places; use
  `IsNear` for a tolerance. An object's `==` counts orientation: use `IsSame` where it shouldn't. Pairs within a hair of
  1e-5 apart may answer `IsNear` differently; `Touch` may list an edge twice.
- **Boxes:** `Bounds`, `CheckedBounds` and `OrientedBounds` are tight by default (a torus's oriented diagonal 34.176
  where it was 36.949), and a box not known fails `measurement.box-unknown`.
- **Exports:** an export's `Unit` is the shapes' unit, so another is refused: set `FileUnit` for the file's. A field
  left unset is the layer's default; `Producer = ""` writes no mark.
- **Warnings and errors:** a warning with nowhere to go is thrown as a `ModelingException`; an argument out of range is
  an `ArgumentException` from a constructor and `Make` alike (as are a fillet's radius, `Thicken`'s list of thickness 0
  and `Project(null)`); a kernel failure where no operation is round it is a `ModelingException`, where it was the
  kernel's `ArithmeticException`.
- **Chamfers:** results change on edges and corners that aren't right angles; an angle from a curved edge, or one that
  can't close, fails `modeling.no-solution`; a chamfer has no time limit by default (set `Timeout` for the old 20 s).
- **Types and defaults:** `Scaled`, `TransformGeometry`, `TransformShape` and `ToSplines` return the base kind (a
  `Box` scaled is a `Part`); `Sweep` of a kernel face is a `Result<ModelShape>`; text is Liberation Sans unless a font
  is named; `Continuity` refuses G1, G2, C3 and CN where C0, C1 or C2 were taken.
- **Lofts, sheets and splits:** a solid loft whose end section isn't planar fails `modeling.not-planar`; faces that
  don't sew fail `modeling.sheet-failed`; `Split` by a face or shell refuses `Keep.Inside` and `Keep.Outside`, and
  `Keep.All` returns the pieces where their sides can't be told, checked.
- **Selectors:** `ParallelTo(frame)` judges every edge by the angle; a negative angle throws; `Selector.Apply` fails
  where it threw. Text saved from 0.10 (`GroupBy(Axis.Z)`) doesn't parse.
- **Placements and figures:** frames aren't rounded to 14 places, so some edges come out exact (intersecting pipes,
  114 edges where there were 107); the BRep text of a turned part object changes; a moved copy's `Volume` may differ
  by a few ulps from 0.10.0's.

### Performance

- **Quicker, with the same results:** `Hollow`, and `Offset` with `Openings`, check their shells in about half the time
  of 0.10.0 (Bento's bottle example); checked Booleans share their faces' work within the check and within an operation,
  and read a moved part's volume once; the controlled loft's fold check allocates half to four fifths less (125 MB to
  27 MB); lofts and what's done with them are faster; `FilletRadiusBound` beside a wall of revolution cut at a tilt is
  3 to 11 times faster (4.2 s to 0.41 s).
- **Slower, asked for:** `LoftPairing.ArcLengthThroughout` costs roughly 4 to 36 times the loft's time and memory on
  the lofts it changes, and up to 75 times as long for later Booleans on the result.
- **Against 0.10.0, users' cases** (`release-check.ps1`, JIT against JIT, the same results): the two fused parts 9%
  quicker; the large enclosures and the shaft gauge 1% to 3% quicker and 4% smaller; the four chamfer cases 9% to 17%
  slower and 9% to 15% more bytes, each chamfer now checked by its volume (decision 3085). Bento's examples: see the
  kernel's CHANGELOG.

### In detail

- **Breaking: `Face.OuterWire()` is the kernel's, a `Result<Wire>`** (the kernel's decision 3009): the kernel's `Face`
  has an `OuterWire()` method now, which hides this layer's extension of the same name, so the extension is gone (one
  name per concept). Read `.Value`, or `.TryGetValue`. An empty face's still throws "An empty Face has no outer wire."
- Kernel members this layer calls that return a result since 0.11 (`IntegrateVolume`, `Bounds`, `ParameterAtLength`, …,
  decision 3008) fail as before where an operation is round them: their failure is said in its context ("volume failed:
  …"), with the same diagnostics, as when the kernel threw it. **A fit kept past its tolerance there, which the kernel
  threw, is now its warning `geometry.conversion-inexact`, on the result of the operation round it** (and, since ERR,
  on the object it makes: `obj.Warnings`; ERR removed the `Warnings.Capture()` scope), and the value is used.
- **Breaking: where no operation is round such a call, its failure is a `ModelingException`** (an
  `InvalidOperationException`) where the kernel's `ArithmeticException` was thrown: `Shape1D.Length`, a shape's measures
  by dimension, a face's surface. A caller that caught `ArithmeticException` there (an unconfirmed length) catches it as
  `ModelingException` now, with the same code and message.
- `Kerf.Topology.Shape.Bounds()` is the kernel's, a `Result<BoundingBox>`; this layer's `ModelShape.Bounds()` stays a
  `BoundingBox`, failing as its operations do. One concept, two receivers: the layer's says its failure (and raises its
  warnings) as every member of this layer does, the kernel's returns it; batch ERR takes them together. (ERR did: the
  layer's `Bounds()` forwards to the kernel's and is a `Result<BoundingBox>` too; see below.)
- **Booleans say when they were made again to close their faces:** the warning `boolean.made-again-closed` (kernel
  decision 3022), in `Diagnostics` from `Add`, `Subtract` and `Intersect` and in the made object's `Warnings` from the
  others (ERR removed the capture scope it was raised to), where the first result had gaps in its faces' boundaries
  inside a vertex's tolerance and the kernel made it again, up to four ways, which is slow. A face crossed almost tangentially, as a thin band grazing a curved face, is the usual cause.
- A Boolean's check reads the volume of an object or tool measured before at any rigid placement, and `Volume` of a part
  that isn't placed reads what the kernel measured of it (a Boolean's result, a loft), rather than integrating again
  (kernel decision 3020): the same figures, quicker on chains of Booleans and on parts moved about.
- **`Hollow`, and `Offset` with `Openings`, check their shells faster, with the same results** (the kernel's decisions 3024
  and 3025): the shell check no longer proves a plane's edge gaps again for every point, and it builds each face's
  classifier once for the check, not once a point, and keeps none after it. Bento's bottle example recalculates in about
  half the time it took in 0.10.0. Each result is the same, bit for bit, and a held result keeps no more memory than in
  0.10.0.
- **Checked Booleans are quicker, with the same results** (the kernel's decisions 3028 and 3029): the check of a
  Boolean's result builds the work it does for each face once for the check, where the inputs' and the result's
  classifiers each built it for a face they share. Each result, warning and error is the same, bit for bit, and a held
  result keeps no more memory.
- **The controlled loft's fold check costs a fraction of what it did on faces of high degree, with the same results**
  (decisions 3047 to 3049): it keeps each patch's box and halves once made instead of making them again for every
  other patch, finds its binomials in a table, and inserts knots into arrays made once. It makes the same tests in the
  same order, so it refuses and proves exactly what it did, and every loft is bit-identical. On the lofts
  `LoftPairing.ArcLengthThroughout` reparametrizes, the bytes allocated fall by half to four fifths (the spike's handle
  125 MB → 27 MB); they remain several times the loft by `LoftPairing.ArcLength`, mostly in the faces' own degree and
  poles (decision 3049), which is why arc length throughout is asked for and not the default (decision 3050).
- **`Operations.ControlledLoft` can pair its sections by arc length exactly, within 1e-5 of a face's width:
  `LoftPairing.ArcLengthThroughout`, asked for** (decisions 3075 to 3079 and 3050). By `LoftPairing.ArcLength`, the
  default and unchanged, the sections are paired by arc length between the joined points and, within each face, by their
  exact curves' parameters, up to 29% off equal arc length for an ellipse, warned past 1e-3. By arc length throughout,
  where a face's sections' exact curves don't run evenly together (an ellipse, a turned or squashed conic, an uneven
  spline, against a circle or one another), some of them are reparametrized by composition with a strictly increasing C2
  cubic, the same curves to 1e-8 mm, so the surface rules points at the same fraction of arc length on each (turned
  ellipses 3334.07 where by arc length 3635.03, an ellipse to a circle 3593.58 for 3686.14, the spike's handle 6347.61 for
  6434.39); lofts of lines, circles and anything already even are the same either way. The faces' degree rises (to 9 or
  12 across a conic), and with it the cost: roughly 4× to 36× the loft's time and memory on the cases it changes, and up
  to 75× as long for later Booleans on the result (decisions 3049 and 3050).
- **By arc length throughout, `modeling.loft-pairing-approximate` fires past 1e-5, only where the tolerance couldn't be
  met**: a curve approximated as made (an offset, a rational B-spline), a composed degree past 25, or a reparametrized
  loft that was refused (most often as not proved free of folds), which is then built with its curves as made, exactly
  as by arc length, and warned once, saying why (its value `fell-back` 1; decision 3051).
  `LoftReport.PairingDeviation` reports the departure as built, and `LoftReport.Pairing` the pairing asked.
- **`Loft` says when its sections' knots were merged** (`construction.loft-knots-merged`, kernel decision 3082), and its
  result carries the kernel's warnings: sections interpolated by their own chord lengths (`Spline`, `MakeSpline`) give
  the loft every section's knots, which makes everything done with it slower; interpolate them through the same
  parameters (`BSplineCurve3D.Interpolate(points, new InterpolationOptions { Parameters = … })`, then
  `ShapeFactory.FromCurve`; `Edge.MakeSpline`'s `parameters` until D3 removed it).
- Smooth lofts are polynomial where OCCT's fit left noise weights, and their check that they enclose something is exact
  where their faces allow it (kernel decisions 3083, 3084): the same shapes to under 1e-8 mm, volumes changed by at most
  the area × 1e-8 (about 1e-12 relative on lofts near the origin), lofts and what's done with them faster.
- **`Operations.Split` by a face or shell refuses `Keep.Inside` and `Keep.Outside`** (the kernel's decision 3087) with
  `ArgumentException`, as a plane does: they returned every piece, as `Keep.All` would. Both forms now say "Inside is
  invalid: a split keeps Top, Bottom, Both or All."
- **`Keep.All` with a face or shell fails `kerf.invalid-result` where a piece isn't valid or the pieces don't sum to the
  solid** (decision 3087), where it returned them silently: a loft at a scale of 1000 split by a crossing sphere.
- **`Operations.Split` by a curved face or shell with `Keep.All` returns the pieces where their sides can't be told**
  (decision 3087): a closed splitter (a sphere's face inside a box) or one touching the solid tangentially (a sphere
  inscribed in a cylinder; Swarf's Up to a face, a prism of radius 10 against a sphere's face of radius 10) failed
  `modeling.not-split` for every keep, though the pieces were right. `Keep.All` needs no sides; its pieces are checked
  valid and summing to the solid's volume (`kerf.invalid-result` if not). `Keep.Top`, `Bottom` and `Both` still fail there,
  now saying the sides can't be told and that `Keep.All` returns the pieces. The docs say "Top" is the side a curved
  face's normal points to.
- **Fillets and chamfers** take the kernel's check by volume and its right fillets at seams (decisions 3085 and 3086).
- The warning `boolean.made-again-closed` carries the value `exact` (kernel decision 3088): 1 where the Boolean was
  made again and its result closed, as sure as one never made again, and 0 where the first result stands or gaps remain;
  with `gaps`, `input-gaps` and `gaps-left`, the counts its message gives. Read it with `TryGetValue("exact", ...)`.
- **A mesh short of its solid's volume by more than 5% says so** (the kernel's decisions 3095, 3096): `Triangulate`,
  `Tessellate` (since ERR on `Triangulate`'s mesh's `Warnings` and `Tessellate`'s `Result`) and `ExportStl`, `ExportGltf`
  and `ExportThreeMf` (in their results) give the kernel's `mesh.volume-short` for a closed solid whose mesh holds
  noticeably less than it, as at the default deflection, a thousandth of the diagonal, a part thin against it can (a
  ruled loft of ellipses 5 × 0.5 over a ring of 100 is 12.8% short). The gallery's models and ordinary parts don't warn
  at the defaults. What a caller does: mesh finer where it's said, with the deflection the warning suggests.
- `Volume` of a solid moved or turned (not mirrored), and the volumes `CombinedCenter` weighs by, read the figure the
  kernel keeps for the solid in its own frame, the one its Boolean check reads (kernel decisions 3020 and 3097), rather
  than integrating each copy again: parts moved about, as in an assembly, are measured once. A moved copy's volume may
  differ by a few ulps from 0.10.0's (up to 99 ulps, 2e-14 relative, for a torus moved 1.6e4 mm; 410 ulps, 7e-14, for
  a 0.32 mm³ slice placed some 400 mm from the origin, where the figure in place was the further from the true one, as the owner ruled on 9 December 2026); it is now the same bits
  as the original's wherever it is placed. A reversed solid's is the forward one negated; a mirrored placement is measured
  as placed, as before. `Area` and `Center` are unchanged.
- **Operations whose Booleans are checked several times are quicker, with the same results** (the kernel's decisions
  3124 to 3126): each operation's Boolean checks (of the result as cleaned and as made, of each Boolean made again
  after a check failed, of each of several Booleans in one call) hand each other the work they built for each face,
  and drop it when the operation returns. Each result, warning and error is the same, bit for bit, and a held result
  keeps no more memory. A call that makes one Boolean, checked once, is unchanged.
- **`Loft(ruled: true)` and `Solid.MakeLoft(..., ruled: true)` through four or more circles or ellipses are built**
  (kernel decision 3129): they failed `engine.no-such-object`; with three, the loft's history named a section's circle
  as a lateral edge. What a caller does: nothing.
- **`Importers.ImportStep` no longer imports a face whose bound isn't in the file as its whole surface** (the kernel's
  decision 3135): it is left out, and the import's `exchange.entity-skipped` warning names it; a file left with nothing
  fails, as any import that reads nothing does. A curve, point or surface placed straight in a shape representation,
  which isn't read, is named in the same warning (decision 3136).
- The import's `exchange.entity-skipped` warning lists the entities the reader refused first and says whose its reason is
  ("The first (#n) says: …"), so a face left out is found by its number (the kernel's decision 3135).
- **`DraftPrism` through all, or up to a face, goes through from a profile off the part and with a taper** (the
  kernel's decision 3138): a profile above or below the part cut short or nothing (a square of 0.5 at 1.5 above a
  block of 1 cut half through; at 3 above, nothing), and a taper left a skin across the hole's bottom; each result was
  valid.
- **`Draft`, `DraftPrism` and `SplitByPerimeter` take the kernel's check by volume** (decision 3139): a result wrong by
  a large part of the part fails `kerf.invalid-result`, where only its validity was checked; and a `DraftPrism`
  pocket whose cut took nothing away is made right where Kerf's own Boolean can make it, or fails so.

### The public rename (unit R1)

The public names follow one set of rules (the rename specification, `docs/name-map/`): American spelling, one name per
concept, no OCCT protocol or abbreviation, `Minimum`/`Maximum` for a value's extremes, `…Kind` for classifying enums,
participles for copies, and one holder per area for the diagnostic codes, each code's string its holder's prefix and its
name in kebab case. **Nothing that is persisted changes:** no file format holds a Kerf name; Swarf's files hold its own keys.
The full list, old to new, is `docs/name-map/renames/0.11.0.tsv` (parameters included); the table below has this package's
types, members, enum members and codes. Every public name is in `docs/name-map/public.tsv`, with OCCT's and build123d's.

What changes behavior, not only a name:

- **Kerf.Modeling's twins of kernel types are gone** for the kernel's: `ContinuityLevel` (`Continuity`; G1, G2, C3 and CN
  are refused where C0, C1 or C2 were taken), `FrameMethod` (`CurveFrameMode`), `Kind` (`JoinKind`), `PrecisionMode`
  (`StepUncertainty`), `TightCorners`, `Transition` (`TransitionMode`, `Right`/`Round` now `RightCorner`/`RoundCorner`),
  `Unit` (`LengthUnit`; the mass units go), `ImportLimits` (`ReadLimits`), the export options (`StlWriteOptions`,
  `GltfWriteOptions`, `ThreeMfWriteOptions`, `StepWriteOptions`), `Operations.ChamferOptions` (the kernel's, whose `Mode` and
  `CheckResult` are now honored), `MeshTolerances` (`MeshOptions`, `MeshOptions.For(shape)`) and `OrientedBoundBox`
  (`OrientedBox`, with `DistinctCorners`, `Plane` and `Location` from Kerf.Modeling; `Frame` and `Placement` since R2).
- **An export's `Unit` is the shapes' unit**, as the kernel's: the modeling layer's shapes are millimeters, so another
  `Unit` is refused, naming `FileUnit`, which is the file's unit (before, `Unit` was the file's). Exports without options
  keep the modeling layer's settings (0.01 mm, 0.1 rad, "Kerf.Modeling", JSON glTF), and so do options given for
  what they leave unset (below). glTF too refuses a `Unit` other than millimeters (before, it scaled the model).
- **A field left unset is the modeling layer's**: the merged records' tolerances, `Producer` and glTF's `Binary` are
  nullable, null meaning not set, and each layer fills in its own default. So `new StlWriteOptions { Ascii = true }`
  given to Kerf.Modeling writes the file 0.10.0 wrote with `Ascii` set (0.01 mm, 0.1 rad, "Kerf.Modeling"), and a
  glTF given only a tolerance is JSON, its `.bin` beside it, as before; `Triangulate(new MeshOptions { … })` takes
  `MeshOptions.For(shape)`'s where unset, and a relative deflection must be given. `Producer = ""` writes no mark.
  Reading a tolerance gives a `double?` (`!.Value` where it was set).
- **`Bounds`, `CheckedBounds` and `OrientedBounds` are Kerf.Modeling's on its own shapes (`Part`, `Sketch`, `Curve`,
  `Assembly`) and the kernel's on the kernel's shapes**, so code with both `Kerf.Measurement` and `Kerf.Modeling` in
  scope has one member to call (before, `solid.Bounds()` was ambiguous there). All are tight by default; a kernel shape's
  box needs `using Kerf.Measurement`, and doesn't raise the measured-box warnings into `Warnings` (it carries them in its
  `CheckedBounds`); a default (null) kernel shape's box throws, as the kernel's always has, where an empty part's is empty.
  (ERR then made the layer's `Bounds()` forward to the kernel's: both are a `Result<BoundingBox>` carrying those
  warnings; see below.)
- **A vector's `Transformed(GeneralTransform3D)` turns it as a vector**, without the translation, as the kernel's
  `Transformed(Transform3D)` does (before, as `Transform`, it moved the point at its tip, unless `isDirection`, which is
  gone: `.Normalized()` gives a direction).
- **`OrientedBounds()` is the tight box**, as the kernel's now is by default (before 0.11, the loose one): it can be
  smaller, a torus's diagonal for example 34.176 where it was 36.949; a box of planes is the same.
- **On a kernel shape, `Scaled(factor, center)` is the kernel's** (`Kerf.Construction`, a `Result` with the history), so
  code with both namespaces in scope has one to call; Kerf.Modeling keeps `Scaled(factor)` (about the shape's position)
  on kernel shapes, `Scaled(factor, center)` on its own, and `Operations.Scale(shape, factor, center)` for any.
- `Scaled` and `Scale` name their center `center` (was `about`), as the kernel's `Scaled(factor, center)`;
  `MeshOptions.For(shape, percentOfDiagonal, angularDeflection)` (was `deviation`, `angular`): the first is a percentage of
  the diagonal, not a deflection.
- **Angles stay in degrees, under names that say so** (`AngleInDegreesTo`, `SignedAngleInDegreesTo`), beside the kernel's
  radians (`AngleTo`, `SignedAngleTo`). (ANG then removed these names for the kernel's, which give an `Angle`: see
  below.)
- `Bounds` stays the modeling layer's form of the kernel's (tight, with the measured fallback and its warnings); the
  kernel's is tight by default too now. (ERR then made them one: the layer's forwards to the kernel's and returns a
  `Result<BoundingBox>`.)
- Removed, one member per job: `Cross` (the kernel's `Cross`; for a `Direction3D`, `ToVector().Cross(v)` keeps the
  unnormalized vector), `Distance` (`DistanceTo`), `ComputeVolume` (`Volume`, `Length` or `Area` by kind), `ShapeOf(IShape)`,
  the public `ModelShape.AsShape()` (`Shape`), and `Center()` on a point or a box (the point; the box's `Center`).
- `FaceExtensions.IsPlanar` is `TryGetPlane` (`out Plane` here; `out Frame3D` since R2 and OPS-A); the DXF builder's
  and `ModelHistory`'s copies are `With…` and `[Pure]`; the options records left `Operations` (`ModelExtrudeOptions`, …).
- `modeling.nothing-exported` (was `exchange.nothing-done`) for an export of nothing; `exchange.nothing-done` stays the
  read's.

Migration, old to new (as of this unit: some new names below were renamed or removed again by later units in 0.11.0,
among them the `…InDegreesTo` names by ANG, `Location`, `Plane` and `Axis` by R2, the `Make…` factories by D3 and
`Text`'s font members by OPS-A; their sections say what to write):

| Kind | Old | New |
|---|---|---|
| Type | `Kerf.Modeling.ApproxOption` | `Kerf.Modeling.ApproximationKind` |
| Type | `Kerf.Modeling.BaseLineObject` | `Kerf.Modeling.BaseWireObject` |
| Type | `Kerf.Modeling.CurveLimit` | `Kerf.Modeling.CurveExtent` |
| Type | `Kerf.Modeling.EdgeMesh` | `Kerf.Modeling.ViewerEdgeMesh` |
| Type | `Kerf.Modeling.FaceMesh` | `Kerf.Modeling.ViewerFaceMesh` |
| Type | `Kerf.Modeling.GeomType` | `Kerf.Modeling.GeometryKind` |
| Type | `Kerf.Modeling.HeadType` | `Kerf.Modeling.HeadKind` |
| Type | `Kerf.Modeling.HemType` | `Kerf.Modeling.HemKind` |
| Type | `Kerf.Modeling.JernArc` | `Kerf.Modeling.TangentRadiusArc` |
| Type | `Kerf.Modeling.MeshType` | `Kerf.Modeling.MeshKind` |
| Type | `Kerf.Modeling.Operations.ExtrudeOptions` | `Kerf.Modeling.ModelExtrudeOptions` |
| Type | `Kerf.Modeling.Operations.LoftOptions` | `Kerf.Modeling.ModelLoftOptions` |
| Type | `Kerf.Modeling.Operations.OffsetOptions` | `Kerf.Modeling.ModelOffsetOptions` |
| Type | `Kerf.Modeling.Operations.SweepOptions` | `Kerf.Modeling.ModelSweepOptions` |
| Type | `Kerf.Modeling.Operations.ThickenOptions` | `Kerf.Modeling.ModelThickenOptions` |
| Type | `Kerf.Modeling.Pos` | `Kerf.Modeling.Translation` |
| Type | `Kerf.Modeling.ReliefType` | `Kerf.Modeling.ReliefKind` |
| Type | `Kerf.Modeling.Selector.NotOfGeomType` | `Kerf.Modeling.Selector.NotOfGeometryKind` |
| Type | `Kerf.Modeling.Selector.OfGeomType` | `Kerf.Modeling.Selector.OfGeometryKind` |
| Type | `Kerf.Modeling.Selector.Step` | `Kerf.Modeling.Selector.Stage` |
| Type | `Kerf.Modeling.ShapeMesh` | `Kerf.Modeling.ViewerMesh` |
| Type | `Kerf.Modeling.SweepMode` | `Kerf.Modeling.SweepGuide` |
| Type, merged | `Kerf.Modeling.ContinuityLevel` | `Kerf.Geometry.Continuity` |
| Type, merged | `Kerf.Modeling.FrameMethod` | `Kerf.Geometry.CurveFrameMode` |
| Type, merged | `Kerf.Modeling.GltfExportOptions` | `Kerf.Exchange.GltfWriteOptions` |
| Type, merged | `Kerf.Modeling.ImportLimits` | `Kerf.Exchange.ReadLimits` |
| Type, merged | `Kerf.Modeling.Kind` | `Kerf.Geometry.JoinKind` |
| Type, merged | `Kerf.Modeling.MeshTolerances` | `Kerf.Meshing.MeshOptions` |
| Type, merged | `Kerf.Modeling.Operations.ChamferOptions` | `Kerf.Fillets.ChamferOptions` |
| Type, merged | `Kerf.Modeling.OrientedBoundBox` | `Kerf.Geometry.OrientedBox` |
| Type, merged | `Kerf.Modeling.PrecisionMode` | `Kerf.Exchange.StepUncertainty` |
| Type, merged | `Kerf.Modeling.StepExportOptions` | `Kerf.Exchange.StepWriteOptions` |
| Type, merged | `Kerf.Modeling.StlExportOptions` | `Kerf.Exchange.StlWriteOptions` |
| Type, merged | `Kerf.Modeling.ThreeMfExportOptions` | `Kerf.Exchange.ThreeMfWriteOptions` |
| Type, merged | `Kerf.Modeling.TightCorners` | `Kerf.Fillets.TightCorners` |
| Type, merged | `Kerf.Modeling.Transition` | `Kerf.Construction.TransitionMode` |
| Type, merged | `Kerf.Modeling.Unit` | `Kerf.Exchange.LengthUnit` |
| Member | `Kerf.Modeling.Airfoil.CamberPos` | `CamberPosition` |
| Member | `Kerf.Modeling.Airfoil.FiniteTE` | `FiniteTrailingEdge` |
| Member | `Kerf.Modeling.Airfoil.MaxCamber` | `MaximumCamber` |
| Member | `Kerf.Modeling.Assembly.DoChildrenIntersect` | `FindIntersectingChildren` |
| Member | `Kerf.Modeling.Axis.AngleBetween` | `AngleInDegreesTo` |
| Member | `Kerf.Modeling.Axis.Position` | `Origin` |
| Member | `Kerf.Modeling.Axis.Reverse` | `Reversed` |
| Member | `Kerf.Modeling.Axis.WithPosition` | `WithOrigin` |
| Member | `Kerf.Modeling.BoundingBoxExtensions.ToAlignOffset` | `AlignmentOffset` |
| Member | `Kerf.Modeling.BoundingBoxExtensions.get_Measure` | `Volume` |
| Member | `Kerf.Modeling.BoxCorners.Max` | `Maximum` |
| Member | `Kerf.Modeling.BoxCorners.Min` | `Minimum` |
| Member | `Kerf.Modeling.Curve.Common` | `Intersect` |
| Member | `Kerf.Modeling.EdgeExtensions.FindTangent` | `ParametersWithTangentAngle` |
| Member | `Kerf.Modeling.EdgeExtensions.GeomEqual` | `IsGeometricallyEqual` |
| Member | `Kerf.Modeling.EdgeMesh.Points` | `Positions` |
| Member | `Kerf.Modeling.EdgeMesh.Type` | `Kind` |
| Member | `Kerf.Modeling.ExportDxf.AddDrawing` | `WithDrawing` |
| Member | `Kerf.Modeling.ExportDxf.AddLayer` | `WithLayer` |
| Member | `Kerf.Modeling.ExportDxf.AddNotes` | `WithNotes` |
| Member | `Kerf.Modeling.ExportDxf.AddShape` | `WithShape` |
| Member | `Kerf.Modeling.Exporters3D.Export3mfAsync` | `ExportThreeMfAsync` |
| Member | `Kerf.Modeling.Exporters3D.Export3mf` | `ExportThreeMf` |
| Member | `Kerf.Modeling.FaceExtensions.IsPlanar` | `TryGetPlane` |
| Member | `Kerf.Modeling.FaceExtensions.ParamAtPoint` | `ParameterAtPoint` |
| Member | `Kerf.Modeling.FaceMesh.Positions` | `NodePositions` |
| Member | `Kerf.Modeling.FaceMesh.Type` | `Kind` |
| Member | `Kerf.Modeling.GridLocations.Max` | `Maximum` |
| Member | `Kerf.Modeling.GridLocations.Min` | `Minimum` |
| Member | `Kerf.Modeling.HexLocations.MajorRadius` | `IsRadiusToCorners` |
| Member | `Kerf.Modeling.ImportLimits.MaxWalkSteps` | `MaxTraversalSteps` |
| Member | `Kerf.Modeling.JernArc.CenterPoint` | `Center` |
| Member | `Kerf.Modeling.JernArc.EndOfArc` | `End` |
| Member | `Kerf.Modeling.Operations.MakeJernArc` | `MakeTangentRadiusArc` |
| Member | `Kerf.Modeling.Location.Inverse` | `Inverted` |
| Member | `Kerf.Modeling.Location.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.Location.Position` | `Origin` |
| Member | `Kerf.Modeling.Location.Pow` | `Power` |
| Member | `Kerf.Modeling.Location.WithPosition` | `WithOrigin` |
| Member | `Kerf.Modeling.LoftReport.Columns` | `LateralFaceCount` |
| Member | `Kerf.Modeling.LoftReport.EndReport.Asked` | `Requested` |
| Member | `Kerf.Modeling.LoftReport.EndReport.OffAsked` | `AngleFromRequested` |
| Member | `Kerf.Modeling.LoftReport.EndReport.OffNormal` | `AngleFromNormal` |
| Member | `Kerf.Modeling.LoftReport.PairingDeparture` | `PairingDeviation` |
| Member | `Kerf.Modeling.MeshTolerances.Angular` | `AngularDeflection` |
| Member | `Kerf.Modeling.MeshTolerances.Linear` | `LinearDeflection` |
| Member | `Kerf.Modeling.MeshTolerances.Relative` | `IsRelative` |
| Member | `Kerf.Modeling.ModelHistory.AddModified` | `WithModified` |
| Member | `Kerf.Modeling.ModelHistory.Before` | `ExistingInputs` |
| Member | `Kerf.Modeling.ModelHistory.Brought` | `AddedInputs` |
| Member | `Kerf.Modeling.ModelShapeOperations.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.ModelShapeOperations.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.ModelShapeOperations.Scale` | `Scaled` |
| Member | `Kerf.Modeling.ModelShapeOperations.Translate` | `Translated` |
| Member | `Kerf.Modeling.ModelingDiagnostics.LimitNotReached` | `ExtentNotReached` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.Both` | `BothDirections` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.DefaultTaperDeviationLimit` | `DefaultMaxTaperDeviation` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.TaperDeviationLimit` | `MaxTaperDeviation` |
| Member | `Kerf.Modeling.Operations.OffsetOptions.Kind` | `Join` |
| Member | `Kerf.Modeling.Operations.ThickenOptions.Both` | `BothDirections` |
| Member | `Kerf.Modeling.Part.ChamferSizeLimit` | `ChamferDistanceBound` |
| Member | `Kerf.Modeling.Part.Common` | `Intersect` |
| Member | `Kerf.Modeling.Part.FilletSizeLimit` | `FilletRadiusBound` |
| Member | `Kerf.Modeling.Plane.FromLocalCoords` | `FromLocalCoordinates` |
| Member | `Kerf.Modeling.Plane.Reverse` | `Reversed` |
| Member | `Kerf.Modeling.Plane.ToLocalCoords` | `ToLocalCoordinates` |
| Member | `Kerf.Modeling.Plane.WithXDir` | `WithXDirection` |
| Member | `Kerf.Modeling.Plane.WithYDir` | `WithYDirection` |
| Member | `Kerf.Modeling.Plane.XDir` | `XDirection` |
| Member | `Kerf.Modeling.Plane.YDir` | `YDirection` |
| Member | `Kerf.Modeling.Plane.ZDir` | `ZDirection` |
| Member | `Kerf.Modeling.PointExtensions.DistanceToPlane` | `DistanceTo` |
| Member | `Kerf.Modeling.PointExtensions.GetAngle` | `AngleInDegreesTo` |
| Member | `Kerf.Modeling.PointExtensions.GetSignedAngle` | `SignedAngleInDegreesTo` |
| Member | `Kerf.Modeling.PointExtensions.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.PointExtensions.Round` | `Rounded` |
| Member | `Kerf.Modeling.PointExtensions.SignedDistanceFromPlane` | `SignedDistanceTo` |
| Member | `Kerf.Modeling.PointExtensions.Transform` | `Transformed` |
| Member | `Kerf.Modeling.Selector.NotOfGeomType.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.Selector.OfGeomType.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.Selector.Of` | `ShapeKind` |
| Member | `Kerf.Modeling.Shape1DExtensions.ParamAtPoint` | `ParameterAtPoint` |
| Member | `Kerf.Modeling.Shape1DExtensions.ParamAt` | `ParameterAt` |
| Member | `Kerf.Modeling.Shape3DExtensions.MaxChamfer` | `FindMaximumChamferDistance` |
| Member | `Kerf.Modeling.Shape3DExtensions.MaxFillet` | `FindMaximumFilletRadius` |
| Member | `Kerf.Modeling.ShapeExtensions.Entities` | `SubShapesOfType` |
| Member | `Kerf.Modeling.ShapeExtensions.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.ShapeExtensions.GetTopLevelShapes` | `TopLevelShapes` |
| Member | `Kerf.Modeling.ShapeExtensions.OrientedBoundingBox` | `OrientedBounds` |
| Member | `Kerf.Modeling.ShapeExtensions.SameAs` | `IsSame` |
| Member | `Kerf.Modeling.ShapeMesh.Tolerances` | `Options` |
| Member | `Kerf.Modeling.ShapeMesh.Vertices` | `VertexPositions` |
| Member | `Kerf.Modeling.ShapeOperations.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.ShapeOperations.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.ShapeOperations.Scale` | `Scaled` |
| Member | `Kerf.Modeling.ShapeOperations.Translate` | `Translated` |
| Member | `Kerf.Modeling.Sketch.Common` | `Intersect` |
| Member | `Kerf.Modeling.Sphere.ArcSize1` | `MinLatitude` |
| Member | `Kerf.Modeling.Sphere.ArcSize2` | `MaxLatitude` |
| Member | `Kerf.Modeling.Sphere.ArcSize3` | `SweepAngle` |
| Member | `Kerf.Modeling.Superellipse.SuperOrder` | `Exponent` |
| Member | `Kerf.Modeling.Text.Font` | `FontName` |
| Member | `Kerf.Modeling.Text.Txt` | `Content` |
| Member | `Kerf.Modeling.TransformExtensions.Svd` | `SingularValueDecomposition` |
| Member | `Kerf.Modeling.WireExtensions.GeomEqual` | `IsGeometricallyEqual` |
| Enum member | `Kerf.Modeling.Align.Max` | `Maximum` |
| Enum member | `Kerf.Modeling.Align.Min` | `Minimum` |
| Enum member | `Kerf.Modeling.AngularDirection.CounterClockwise` | `Counterclockwise` |
| Enum member | `Kerf.Modeling.DerivationKind.Between` | `BetweenShapes` |
| Enum member | `Kerf.Modeling.DerivationKind.OfAnotherKind` | `FromOtherKind` |
| Enum member | `Kerf.Modeling.DerivationKind.OfItsKind` | `FromSameKind` |
| Enum member | `Kerf.Modeling.FrameMethod.Corrected` | `CorrectedFrenet` |
| Enum member | `Kerf.Modeling.SheetSurface.Mid` | `Middle` |
| Enum member | `Kerf.Modeling.Transition.Right` | `RightCorner` |
| Enum member | `Kerf.Modeling.Transition.Round` | `RoundCorner` |
| Code property | `Kerf.Modeling.Exporters3D.NothingDone` | `Kerf.Modeling.ModelingDiagnostics.NothingExported` |
| Code property | `Kerf.Modeling.Exporters3D.WriteFailed` | `Kerf.Exchange.ExchangeDiagnostics.WriteFailed` |
| Code property | `Kerf.Modeling.Importers.LimitExceeded` | `Kerf.Exchange.ExchangeDiagnostics.LimitExceeded` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.ClassificationUnknown` | `Kerf.Measurement.MeasurementDiagnostics.ClassificationUnknown` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.KernelInvalidArgument` | `Kerf.DiagnosticCode.InvalidArgument` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.LimitNotReached` | `Kerf.Modeling.ModelingDiagnostics.ExtentNotReached` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.LoftSectionSideOn` | `Kerf.Modeling.ModelingDiagnostics.LoftSectionEdgeOn` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.ObjectFailed` | `Kerf.Modeling.ModelingDiagnostics.ConstructionFailed` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.SweepWarning` | `Kerf.Modeling.ModelingDiagnostics.SweepFrameChanged` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.TaperCornerUnmet` | `Kerf.Modeling.ModelingDiagnostics.TaperCornerGap` |
| Code string | `exchange.nothing-done` | `modeling.nothing-exported` |
| Code string | `kernel.invalid-argument` | `kerf.invalid-argument` |
| Code string | `modeling.classification-unknown` | `measurement.classification-unknown` |
| Code string | `modeling.limit-not-reached` | `modeling.extent-not-reached` |
| Code string | `modeling.loft-section-side-on` | `modeling.loft-section-edge-on` |
| Code string | `modeling.object-failed` | `modeling.construction-failed` |
| Code string | `modeling.sweep-warning` | `modeling.sweep-frame-changed` |
| Code string | `modeling.taper-corner-unmet` | `modeling.taper-corner-gap` |
| Removed | `Kerf.Modeling.BoundingBoxExtensions.Center` | `Kerf.Geometry.BoundingBox.Center (property, was Centre)` |
| Removed | `Kerf.Modeling.ModelShape.AsShape` | `Kerf.Modeling.ModelShape.Shape (IShape.AsShape implemented explicitly)` |
| Removed | `Kerf.Modeling.PointExtensions.Center` | `(the point itself)` |
| Removed | `Kerf.Modeling.PointExtensions.Cross` | `Kerf.Geometry.Vector3D.Cross (was Crossed); for a Direction3D, d.ToVector().Cross(v)` |
| Removed | `Kerf.Modeling.ShapeExtensions.ComputeVolume` | `Kerf.Modeling.ShapeExtensions.Volume, Length or Area by kind` |
| Removed | `Kerf.Modeling.ShapeExtensions.Distance` | `Kerf.Modeling.ShapeExtensions.DistanceTo` |
| Removed | `Kerf.Modeling.ShapeExtensions.ShapeOf(IShape)` | `AsShape() or the implicit conversion` |

### Every public angle is an `Angle` (unit ANG)

Kerf.Modeling's angles were numbers of degrees and the kernel's numbers of radians; both are now `Kerf.Geometry.Angle`,
made by `Angle.FromDegrees(30)` (or `FromRadians`) and read by `.Degrees` or `.Radians` (decision 3014). Every call that
gave a number fails to compile, so none is misread; the numbers Kerf.Modeling computes with are the ones it computed with
before, to the bit, for an angle given in degrees.

```csharp
var cone = new Cone(10, 4, 20, sweepAngle: Angle.FromDegrees(270));      // was arcSize: 270
var turned = plate.Rotated(Axis.Z, Angle.FromDegrees(30));               // was Rotated(Axis.Z, 30)
Angle a = v.AngleTo(w);                                                  // was v.AngleInDegreesTo(w)
Angle s = v.SignedAngleTo(w, new Vector3D(0, 0, 1));                     // the reference is given: no hidden -Z
```

- **What takes an `Angle`:** every object's angles (`Cone`, `Cylinder`, `Sphere`, `Torus`, `CounterSinkHole`, the sketch
  objects' `rotation`, `Trapezoid`, `Triangle`, `Circle`, the arcs' start and sweep, `Helix.coneAngle`, `PolarLine`,
  `PolarLocations`, `ConstrainedLines`, `Text`), the operations (`Revolve`, `Chamfer`, `Draft`, `CutCounterSinkHole`,
  `ModelExtrudeOptions.Taper`, `ExtrudeLinearWithRotation`, `DraftPrism`, `ExtrudeTaper`), `Rotated(axis, angle)` on
  shapes and transforms, `ParametersWithTangentAngle`, the selectors' parallel tolerance (`ParallelTo(Axis.Z,
  Angle.FromDegrees(0.5))`, its text written the same way), and the mesh's angular deflection (`Tessellate`,
  `Triangulate`, `MeshOptions.For`). Optional angles that defaulted to a number are `Angle?`, null for the old default
  (a full turn, 82° for a countersink, 90° for an arc).
- **What gives an `Angle`:** the objects' angle properties, `TangentAngleAt`, `Face.SemiAngle`, `Axis.AngleTo`,
  `LoftReport.Twists` and `EndReport`'s angles. `EndReport.AngleFromNormal` is null for a section that isn't planar
  (it was NaN).
- **Removed:** `AngleInDegreesTo`, `SignedAngleInDegreesTo` (and with it the hidden −Z default of the signed angle) and
  `Vector3D.Rotated(Axis, double)`, for the kernel's `AngleTo`, `SignedAngleTo(other, reference)` and
  `Rotated(Axis3D, Angle)`.
- **Unchanged until R2:** `Location`, `Rotation`, `Plane.Rotated`, `Orientation`/`WithOrientation`/`OrientationAngles`,
  `Transformed` and `Axis`'s `IsParallel` family keep their degrees; R2 replaces them with the kernel's `Placement`,
  `Frame3D` and `Axis3D`, in `Angle`.
- **The selectors' tolerance is in degrees**, as faces and lines always read it (its documentation said radians;
  decision 3013). For an edge in `ParallelTo(plane)` it was ignored for a line or a conic (exact to 1e-7) and read as a
  distance in millimeters for a spline; unit NEAR judges every edge by the angle (decision 3100).

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.Axis.AngleInDegreesTo` | `AngleTo` (returns `Angle`) |
| Remove | `Kerf.Modeling.PointExtensions.AngleInDegreesTo` | `Vector3D.AngleTo` / `Direction3D.AngleTo`; a direction and a vector: `d.ToVector().AngleTo(v)` |
| Remove | `Kerf.Modeling.PointExtensions.SignedAngleInDegreesTo` | `Vector3D.SignedAngleTo(other, reference)` (no −Z default) |
| Remove | `Kerf.Modeling.PointExtensions.Rotated` | `Vector3D.Rotated(Axis3D, Angle)` |
| Parameter | `Cone`, `Cylinder`, `Circle`, `CenterArc`, `EllipticalCenterArc`, `EllipticalStartArc`, `HyperbolicCenterArc`, `ParabolicCenterArc`, `TangentRadiusArc` (`arcSize`) and their `Operations.Make…` | `sweepAngle` |
| Member | `Circle.ArcSize`, `Cone.ArcSize`, `Cylinder.ArcSize` | `SweepAngle` |
| Parameter | `PolarLocations(angularRange)` | `sweepAngle` |
| Parameter | `Operations.Revolve(revolutionArc)` | `angle` |
| Retype | every angle above, a `double` of degrees (radians for the mesh's deflection) | the same member, an `Angle` |

### Each object makes itself: `Box.Make` (unit D3)

Each object has a `Make` for each constructor, returning its own `Result`; `Operations` holds operations only; and the
static factories Kerf.Modeling put on the kernel's shapes (`Solid.MakeBox`, `Edge.MakeLine`, `Face.Make`, …) are gone,
each with a public route (decisions 3037 to 3045).

```csharp
Result<Box> box = Box.Make(10, 20, 30);                                    // was Result<Part> box = Operations.MakeBox(…)
Result<ThreePointArc> arc = ThreePointArc.Make(a, b, c);                   // was Operations.MakeThreePointArc(a, b, c)
var arcs  = ConstrainedArcs.MakeCenteredOn(first, second, centerOn);        // was Operations.MakeConstrainedArcsCenteredOn
var face  = Operations.FillOutline(edges);                                 // was Operations.MakeFace(edges)
var wires = Operations.ConnectEdges(curves).Value;                          // was Wire.Combine(curves)
var edge  = Kerf.Construction.ShapeFactory.Line(p, q).Value;               // was Edge.MakeLine(p, q)
var solid = Kerf.Construction.Primitives.Box(10, 20, 30).Value.Shape;      // was Solid.MakeBox(10, 20, 30): corner at the origin
```

- **`X.Make(…)`, one per constructor, with its parameters** (decision 3037): `Box.Make`, `Text.Make`, `Spline.Make`, …
  for the 48 objects; `ConstrainedArcs.CenteredOn` has `MakeCenteredOn`. The constructor throws a failure as a
  `ModelingException`; `Make` returns the same failure. (Since ERR, an argument out of range is an `ArgumentException`
  from both: see below.) `Part`, `Sketch`, `Curve` and `Assembly` have none.
- **`Result<Box>` is not a `Result<Part>`.** `Result<Part> r = Box.Make(…)` doesn't compile: write `Result<Box>`, `var`,
  or `.Map(b => (Part)b)`; a `switch` whose arms are different objects' `Make` needs that `Map` on each arm.
- **Behavior change: an invalid shape a failure carries is on the error, not `TryGetInvalid`.** `Operations.MakeX`
  returned a `Result<Part>` (or `Sketch`, `Curve`), which held such a shape (a solid that isn't valid, a face of no area);
  a `Result<Ellipse>` can hold only an ellipse. Read `result.Error.Shapes` instead of `result.TryGetInvalid(out …)`; a
  script's constructor still throws a `ModelingException` whose `TryGetInvalid` gives it.
- **`Operations.Make…` go** (decision 3038): `Operations.MakeBox(…)` is `Box.Make(…)`, and so on for all 68, with
  `MakeTangentRadiusArc` as `TangentRadiusArc.Make`. `MakeFace`, `MakeHull`, `MakeRegions` and `MakeMeshSolids` are
  `FillOutline`, `ConvexHull`, `FindRegions` and `MeshToSolids` (decision 3041).
- **The topology factories go** (decision 3039). Their public routes:
  - `Edge.MakeLine(a, b)` → `ShapeFactory.Line(a, b).Value`; `Vertex.Make(p)` → `ShapeFactory.VertexAt(p)`;
    `Wire.Make(edges)` → `ShapeFactory.FromEdgesInAnyOrder(edges).Value`; `Wire.MakePolygon(points)` →
    `ShapeFactory.Polygon(points, closed: true).Value`; `Face.Make(wire)` → `ShapeFactory.FromWire(wire).Value`;
    `Face.FromPlane(frame)` → `ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(frame))).Value`;
    `Compound.Make(shapes)` → `Compound.Create(shapes)`; `Shell.Make(face)` → `Shell.Create([face])` (all
    `Kerf.Construction`);
  - `Solid.MakeBox/Cylinder/Cone/Sphere/Torus/Wedge(…)` → `Primitives.Box/…(…).Value.Shape`, the corner or base at the
    origin as before (the part objects are centered);
  - `Edge.MakeCircle(r)` → `ShapeFactory.Circle(new Circle3D(frame, r)).Value`; arcs through
    `TrimmedCurve3D.Arc(…)` and `ShapeFactory.FromCurve`, or the arc objects (`CenterArc`, `EllipticalCenterArc`, …);
  - `Edge.MakeSpline/Bezier/BSpline/Helix/ThreePointArc/TangentArc(…)` → `new Spline(…).Edge` and so on;
    `Edge.MakeConstrainedArcs/Lines(…)` → `new ConstrainedArcs/ConstrainedLines(…).Edges()`;
  - extrusions, revolutions, sweeps, lofts and thickening → `Operations.Extrude/Revolve/Sweep/Loft/Thicken`, or the
    kernel's `Sweeps`; filled and approximated surfaces → `Surfaces.Fill`, `BSplineSurface.Approximate` and
    `ShapeFactory.FromSurface`; `Solid.Make(shell)` → `HealingOperations.MakeSolid(shell)`;
  - `Wire.Combine(curves)` → `Operations.ConnectEdges(curves).Value` (decision 3040);
    `Vertex.CommonVertex(e1, e2)` → `e1.FindCommonVertex(e2)`, null where they share none (decision 3043).
  - `Face.Make(outer, holes)` → `ShapeFactory.FromWires(outer, holes, planarOnly: true, fix: true).Value`: **a face with
    holes needs `fix: true`** (its holes are turned to run the other way round from the outline; without it the face
    isn't valid, "Bad orientation of subshape");
  - `face.MakeHoles(holes)` → the kernel's `face.WithHoles(holes).Value` (the owner's ruling: one name per concept).
    **It doesn't fix the face**, as `MakeHoles` did: give each hole running opposite the outline (`hole.Reversed()` for a
    counterclockwise circle or a face's outer wire), or it fails "Bad orientation of subshape"; a hole with no curve on a
    curved face (a projected wire) needs `HealingOperations.Fix(face.WithHoles(holes, checkResult: false).Value)`;
  - an ellipse whose y radius is the larger → `Ellipse3D.FromRadii(frame, xRadius, yRadius)`; arcs of every conic →
    `ShapeFactory.Arc(conic, start, end, counterclockwise)`, the edge of `TrimmedCurve3D.Arc` with the same arguments: a
    clockwise arc from a to b is `Arc(conic, b, a, counterclockwise: false)`. `Edge.MakeCircle`'s hidden 360° for an end
    left out goes: give both ends;
  - `ExtrudeTaper(…, flipInner: false)` → `Operations.Extrude` with `ModelExtrudeOptions { Taper = …, ReverseHoleTaper = true }`;
    `Shell.MakeSheet(faces, mergeCoplanar)` → `Operations.Sew(faces, mergeCoplanar)`; `Edge.MakeMidWay(a, b, t)` →
    `Operations.Interpolate(a, b, t)` (decision 3045);
  - with no public route in 0.11.0: the twisted extrusion (`Solid.ExtrudeLinearWithRotation`, until a twist is an
    `Extrude` option, decision 3044).
- **A solid loft's end sections must lie in a plane** (decision 3045): `Operations.Loft` refuses, before lofting, a
  solid loft whose first or last section doesn't, with `modeling.not-planar` naming it; its caps would be planar faces.
  A vertex end, a closed loft and a shell loft are unchanged. An end that lies on a curved surface (a wire drawn on a
  cylinder, say), which the kernel used to cap with a face of that surface, is now refused too, by the owner's ruling;
  loft it as a shell and cap it yourself. Planar means within 1e-6, or the wire's largest edge tolerance if larger.
- **Faces that don't sew into a sheet are a failure**, `modeling.sheet-failed`: `Operations.Sew` returns it, and a
  sheet's 2D fillet and chamfer and `CutSheet` (internal since ERR) throw it as a `ModelingException`, where
  `Shell.MakeSheet` threw `ArgumentException`.

### Objects carry their warnings; argument errors are the caller's (unit ERR)

An object now carries the warnings of the steps that made it (decision 3032). The ambient capture scope is gone: what
an operation warned of is on its result and on the object it made, the same warnings in the same order, and an object
made from warned objects carries theirs too, earlier steps first, each once.

```csharp
var offset = Operations.Offset(squares, -1.5);       // Result<ModelShape>
offset.Diagnostics;                                   // this step's warnings, as before
offset.Value.Warnings;                                // the same, after any its inputs carried
var hollowed = part - new Box(2, 2, 2);               // an operator's warnings are its object's
hollowed.Warnings;                                    // was: using var w = Warnings.Capture(); … w.Diagnostics
hollowed.WarningHistory.Own;                          // this step's own; .Inputs the steps before, as a tree
```

| Before 0.11 | Now |
| --- | --- |
| `using var w = Warnings.Capture(); …; w.Diagnostics` | `obj.Warnings`, or the operation's `Result.Diagnostics` |
| `WarningScope`, `Warnings.Warn`, `Warnings.Note` | gone (internal) |
| `part.Bounds()` gave a `BoundingBox` | a `Result<BoundingBox>`: `.Value` where the box is sure to be known; a box not known is a failure, `measurement.box-unknown` (decision 3036) |
| `part.Tessellate(…)` gave the vertices and triangles | a `Result<(Vertices, Triangles)>`, its warnings on it |
| `part.Triangulate(…)` | the same `ViewerMesh`, with `Warnings`; each `MeshNode` has its `Warnings` |
| `shape.Cut(tool)`, `shape.Fuse(…)`, `shape.Intersect(…)`, `a + b`, `a - b`, `a & b` on kernel `Shape`s, `Axis3D`/`Frame3D`/`Placement`/`Point3D.Intersect(Shape)`, `Shell.CutSheet` | internal: a kernel shape can't carry a warning (the operators still compiled, and threw when run, until OPS-A removed them: see below). Use `Part`/`Sketch`/`Curve` (`Subtract`, `Add`, `Intersect`, `-`, `+`, `&`), or the kernel's `BooleanOperations.Cut`/`Fuse`/`Common`, which return a `Result` |
| `new Box(0, 1, 1)` threw `ModelingException` (`kerf.invalid-argument`); `Box.Make(0, 1, 1)` failed | throws the kernel's `ArgumentOutOfRangeException`, both (decision 3034) |
| `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException`, `IsKernelBug` | gone: `Diagnostic.Whose(exception)` (decision 3035) |

- **Breaking: a warning with nowhere to go is thrown** (decision 3031). A member whose value can't carry a warning (a
  measure, a point, a kernel shape, a selection) throws it as a `ModelingException` whose error is the warning (its code,
  words and shapes), where before it went to the trace alone: `stl.Volume` of a mesh with a triangle turned round throws
  `mesh.flipped`, `MeshOptions.For(shape)` throws `mesh.deflection-estimated` where the box it read fell back. Inside an
  operation that measures the same, it is that operation's warning. A kernel shape's `Fillet2D`, `Chamfer2D`, `Hollow`,
  `Fillet`, `Chamfer`, `Offset` and transformations run whole first, then throw every warning they raised, each an error.
  (OPS-A then made the fillet and chamfer shorthands the objects' only, carrying their warnings: see below.)
- **Breaking: an argument out of range is an `ArgumentException`, from the constructor and `Make` alike** (decision
  3034): a size, a NaN, a null, a zero vector, a weight below zero, an angle past a turn. Whatever needs the geometry to
  decide is a failure or a warning: `PlacementAt` with its X direction along the tangent fails, `modeling.construction-failed`
  (it was an `ArgumentException`), `TangentAt` where a curve's speed falls to nothing fails,
  `modeling.not-measurable` (it was the kernel's `InvalidOperationException`), and a slot whose center separation is under twice the tolerance fails, said. A few
  kernel members still refuse as an argument what needs the geometry (an arc through three points in a line): those are
  argument exceptions until unit MOB makes them failures.
- **`Diagnostic.Whose(e)`** says whose an exception is: `Whose.Refusal` for a `ModelingException` (by its exact type,
  also inside a `TargetInvocationException` or an `AggregateException` of one) that isn't `kerf.engine-fault`; `Whose.Bug` for a fault Kerf met (`kerf.engine-fault`) or an
  exception it marked, or one of the kernel's own failures let out of a public member; `Whose.NotKerfs` for everything
  else, an argument exception among them (the caller's broken precondition).
- **`Operations.Split` keeps the Boolean's warnings** (K-15's gap G7): a box split by a shell carries the solid
  builder's unclassified-faces warning on the split's result and its object. Every kernel result the layer reads keeps
  its warnings (decision 3033): a fillet's, a chamfer's, a draft's, a clean's, `FindRegions`' among those that dropped
  them. The typed overloads (`Split(Part, …)`, `BoundingBox(Part)`) carry their object's earlier warnings, and
  `MeshToSolid`'s part carries the mesh's.
- **A sweep's frame warning has one code:** where the frame asked failed and another was used, the warning is
  `modeling.sweep-frame-changed`, with the kernel's words; the sweep's other warnings keep their own codes (every
  warning of a sweep's step was relabeled before).
- **A step that warned of nothing owns nothing:** `WarningHistory.Own` is empty, as its result's warnings are, and
  `Warnings` holds what its inputs carried.
- The importers' objects carry the reader's warnings, as their results do; the selections that return a `Result`
  (`Edges(Select)`, `EdgesMadeBy`, `EdgesDerivedFrom` and their kin, `Selector.Apply`) carry those met selecting.
- **A warning a step meets again is given once, counted:** alike warnings (the same code, words, ids and values) one
  step raised, as a Boolean's attempts each say theirs, are one diagnostic whose `Count` says how many and whose `Shapes`
  are every sub-shape any of them named. A cut that gave four alike `boolean.acquired-self-intersection` gives one,
  `Count` 4.
- **Warnings that were notes reach results now.** Before 0.11 some warnings went only to a capture scope (a note), never
  into a result's `Diagnostics`; each is now the step's warning, on its result and its object:

  | Warning | Met in | Before 0.11 |
  | --- | --- | --- |
  | `modeling.not-cleaned` | the algebra's `Add`, `Subtract`, `Intersect` and operators, `Clean`, the Booleans that leave a clean out | a note |
  | `measurement.box-measured`, `measurement.box-fallback` | a step that reads a box that was measured or fell back (`Bounds` inside an operation, an alignment) | a note |
  | the kernel's warnings on a value read through the layer's measures and results (`ValueOrFailure`; a fit kept past its tolerance) | any step | a note |
  | `construction.loft-knots-merged` and a loft's other warnings | a loft whose solid is recovered | a note |
  | `construction.non-manifold-wire` | a wire of edges that branch | a note |

- **A helix, circle or sweep path that can't be is the caller's argument error, said up front:** `new Helix(0, …)`
  (a pitch, or height, of 0 or less; a cylinder's radius of 0) and `new Circle(0)` throw `ArgumentOutOfRangeException`
  naming the parameter, as their `Make` does (they gave the kernel's "out of range" and `modeling.not-planar`), and a
  sweep along no edges throws `ArgumentException`.
- **`ControlledLoft`'s part carries the loft's warnings** (`LoftedPart.Part.Warnings`), as its result does; by arc length
  throughout, a first try kept warns once, and one that falls back leaves none of its own (decision 3051).
- Equality ignores warnings; a copy (`Moved`, `WithLabel`, `As<T>`) keeps them.

### Small follow-ups (unit FOLLOWUPS)

- **`Wire.Stitch`'s failure says what to do in Kerf.Modeling's words:** "Stitch adds this wire's edges, then the
  other's, each meeting the wire so far; Wire.FromEdgesInAnyOrder takes edges in any order.", where it relayed the
  kernel's advice, which names the kernel's own calls. The code (`construction.wire-not-connected`), the values and the
  rest of the message are the kernel's, as before.
- **`FilletRadiusBound` beside a wall of revolution cut at a tilt is 3 to 11 times faster**
  (kernel decision 3052), with the same limits and results: a torus cut 2° off square, 4.2 s to 0.41 s.

### `IsNear` is a distance and an angle; the selector's plane test is an angle for every edge (unit NEAR)

`IsNear` was the five-decimal-place rounding the layer's old `Vector` called equality, kept by R2 as a stopgap: two
points 2e-10 apart either side of a rounding boundary weren't near, and two that rounded alike could be 1.7e-5 apart. It
is now a tolerance test with named defaults (decision 3098):

```csharp
a.IsNear(b);                                   // points within Constants.NearTolerance, 1e-5
a.IsNear(b, 0.01);                             // within 0.01 (the kernel's member; was IsEqual)
d.IsNear(e, Angle.FromDegrees(0.1));           // directions within 0.1°; by default Constants.NearAngularTolerance, 1e-5 rad
axis.IsNear(other, 1e-3, Angle.FromDegrees(1));  // origin within 1e-3 and direction within 1°; frames and placements alike
```

- **Points and vectors** compare by distance (a vector by the length of the difference); **directions** by the angle
  between them (opposite directions aren't near); **axes** by origin and direction; **frames** by origin, X and Z;
  **placements** by origin, by how they turn X, Y and Z (a mirrored placement isn't near its unmirrored twin; the
  rounded key called a point mirror near the identity) and by the size of their scale, within the linear tolerance. A
  negative or NaN tolerance throws.
- **The defaults** are the reach of the rounding they replace: `Constants.NearTolerance` (1e-5) and
  `Constants.NearAngularTolerance` (1e-5 radians, the turn that moves a unit direction's tip by 1e-5). Every call compiles
  unchanged; a pair within a hair of 1e-5 apart may answer differently.
- **One name in the kernel too** (the owner): the kernel's `Point3D`, `Point2D`, `Direction3D` and `Direction2D`
  `.IsEqual(other, tolerance)` are **`IsNear(other, tolerance)`**, the same tests, now refusing a negative or NaN
  tolerance; Kerf.Modeling's `IsNear(other)` is the default form of each. The vectors' `IsEqual(other, linear, angle)`
  (OCCT's lengths-and-directions test, another concept) goes for `IsNear(other, tolerance)`, the length of the
  difference.
- **`IsNear` can't key a set:** a tolerance test isn't transitive. `PointComparer.Near` is **`PointComparer.Rounded`**
  (and R2's `PlacementComparer.Near` is `PlacementComparer.Rounded`), still the five-place rounding, an equality whose hash
  agrees, and documented as not `IsNear` (decision 3099). The placement comparer also keys the sign of the scale, so a
  point mirror isn't the identity in a set.
- **`Edge.IsGeometricallyEqual(other, tolerance)`** compares its ends, centers and control points within its own
  `tolerance` (1e-6 by default), where it rounded them to five places, and so does `Wire.IsGeometricallyEqual`. Edges
  whose points differ by 1e-6 to 1e-5 were equal and now aren't: `Touch`, which drops an edge equal to one it found,
  may list an edge twice that it listed once. A larger tolerance given now loosens the points too.
- **`ParallelTo(frame)` and `NotParallelTo(frame)` judge an edge by the angle** (decision 3100). An edge is parallel when
  it lies in a plane, to within the new `planarTolerance` (a distance, `Constants.Tolerance`, 1e-6, by default), whose
  normal is within the angle of the frame's; a straight edge when its direction is within the angle of the plane. Before,
  the angle was ignored for a line or a conic (exact to 1e-7 radians) and its number of degrees read as millimeters of
  pole spread for a spline. Now a line or circle tilted 1° is parallel at 5° and not at 0.5°, and a spline wobbling
  0.3 mm out of the plane isn't parallel at any angle, unless `planarTolerance` takes it in. A spline's distance is its
  poles', which may stand a little further out than the curve. With the defaults, a circle edge tilted by up to 1e-5°
  is now parallel, as its faces always were, and a spline whose poles stand more than 1e-6 mm out of the plane (where
  1e-5 mm passed) isn't.
- **A negative angle** given to `ParallelTo` or `NotParallelTo` (an axis or a frame) throws `ArgumentOutOfRangeException`,
  where it selected nothing.
- **`Selector.Apply` fails, rather than throws,** when a convexity step can't measure a vertex or a lone edge: it threw
  `InvalidOperationException` ("this selection was not taken from a shape"), and now the failure
  `modeling.selector-not-applicable`, as it promises.
- **Saved selectors:** text without `planarTolerance:` reads as before, the default, and its tolerance (written
  `Angle.FromDegrees(…)`, or a bare number of degrees in 0.10's text) is the same angle. Only an edge step's selection can
  change, as above; face steps and `ParallelTo(axis)` are untouched. A step with a planar tolerance that isn't the
  default writes it: `ParallelTo(Frame3D.XY, planarTolerance: 0.001)`. The two plane steps' `Deconstruct` has a third
  out parameter, so `step is Selector.ParallelToPlane(var f, var t)` and `var (f, t) = step` take a third variable.

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.PointComparer.Near` | `Rounded` |
| Member | `Kerf.Geometry.Point3D.IsEqual`, `Point2D.IsEqual`, `Direction3D.IsEqual`, `Direction2D.IsEqual` | `IsNear` (parameter `tolerance`) |
| Remove | `Kerf.Geometry.Vector3D.IsEqual`, `Vector2D.IsEqual` | `IsNear(other, tolerance)`, the length of the difference (another test: hand work) |
| Member | `Kerf.Modeling.PlacementComparer.Near` (new in 0.11) | `Rounded` |
| Parameters | `IsNear(other)` on points, vectors, directions, axes, frames and placements | `IsNear(other, tolerance)` / `IsNear(other, linearTolerance, angularTolerance)`, optional |
| Parameter | `ParallelTo(frame, tolerance)`, `NotParallelTo(frame, tolerance)` and the two plane steps | `planarTolerance` added, optional |
| Deconstruct | `Selector.ParallelToPlane`, `NotParallelToPlane` (frame, tolerance) | (frame, tolerance, planarTolerance) |

### One shape for an operation (unit OPS-A)

- **Fixed: a chamfer by a distance and an angle has the angle asked on every edge** (decision 3104). It was made as
  a chamfer by two distances, the second `distance·tan(angle)`, which is the asked angle only where the edge's faces
  meet at 90°: on a 60° edge, asking 30° gave 35.1°. It is now the kernel's chamfer by an angle. **Results change on
  edges whose faces don't meet at a right angle**; on right-angled edges they are the same, bit for bit. Where OCCT's
  chamfer by an angle fails on an edge between two planes (it did on an equilateral prism's upright at 30°, at some
  lengths and not others), the same chamfer is built by its two distances, the second
  `distance·sin(angle) / sin(opening + angle)`.
- **Fixed: a 2D chamfer by a distance and an angle has the angle asked at every corner** (decision 3104). The second
  distance was `distance·tan(angle)` at every corner, so at a parallelogram's 60° corner 30° asked gave 35.10°, and at
  its 120° corner 21.21°. It is now `distance·sin(angle) / sin(corner + angle)`, the corner the angle its edges make.
  Where the other edge is an arc or another curve, the chamfer's line is drawn at the angle from the point at the
  distance along the reference, and the second distance is the length along the curve to where it meets it (40° asked
  on a circular segment's corner gave 52.77° by the tangent). **Results change at corners that aren't right angles**;
  at right-angled corners they are the same, bit for bit. Corners of different angles are chamfered one group after
  another.
- **Fixed: a 2D chamfer is made at the corner asked** (decision 3113). On a face whose two edges meet at both ends
  (a circular segment), `Chamfer` of a `Sketch`'s or `Curve`'s vertex chamfered the other corner, silently, by one
  distance, two distances or an angle alike. It now chamfers the vertex given. The 2D fillet was right already.
- **Breaking: a 2D chamfer by an angle from a curved edge is refused** (decision 3104): an angle from a curve is no one
  direction, so `Chamfer(sketch, vertices, distance, angle, reference)` fails with `modeling.no-solution` where a
  corner's reference edge (by default its first) is curved, saying to give two distances there. Before, it was built at
  an angle by the tangent. Give a straight edge as the reference, or two distances.
- **Breaking: a chamfer's angle that can't close is refused** (decision 3104). Where the angle and the angle the faces
  (between two planes) or the corner's edges make reach 180°, the chamfer's face or line never meets the other at any
  length: `Chamfer` fails with `modeling.no-solution`, saying the largest angle that fits there, and the shorthands throw
  it as a `ModelingException`. Before, it was built at another angle (60° asked on a hexagonal prism's upright, whose
  faces meet at 120°, made a chamfer at 38.8°), or, in 3D since this unit's first change, failed saying to try a
  smaller length. A chamfer at an angle that fails otherwise no longer says to try a smaller length, as a smaller one
  isn't known to build. Ask an angle under the one the message gives.
- **Breaking: a chamfer is one of three forms** (decision 3103, 3105). `Operations.Chamfer(target, edges, distance)`,
  `Chamfer(target, edges, distance, secondDistance, reference?)` and `Chamfer(target, edges, distance, angle,
  reference?)` replace the one form with `secondLength:`, `angle:` and `reference:`, which refused both at once at run
  time; the vertex forms are the same three with `Edge? reference`. `length` is `distance`, `secondLength` is
  `secondDistance`. A distance that isn't finite and above zero, an angle outside (0°, 90°), or an empty selection throws
  `ArgumentOutOfRangeException`.
- **Breaking: a fillet's radius and selection are checked before anything is built** (decision 3105):
  `Fillet(target, edges | vertices, radius)` and the `Fillet`/`Fillet2D` shorthands throw `ArgumentOutOfRangeException`
  for a radius that isn't finite and more than zero, or no edges or vertices. Before, the radius went to the kernel or
  the 2D fillet, which refused it as their own failure or exception (a `Result` failure for a radius of 0 or less on a
  part). Give a radius above zero and at least one edge; check those before calling where they come from a user.
- **Breaking: the vertex forms are typed by their target:** `Fillet`/`Chamfer` of a `Sketch`'s vertices is a
  `Result<Sketch>`, of a `Curve`'s a `Result<Curve>`, of any other `IShape` a `Result<ModelShape>` as before.
- **Breaking: a single edge or vertex form is gone:** `Fillet(part, edge, r)` is `Fillet(part, [edge], r)`.
- **Breaking: the shorthands are on objects only, and carry their warnings** (decision 3105).

| Before 0.11 | Now |
| --- | --- |
| `part.Fillet(r, edges)` (a kernel `Shape`) | `part.Fillet(edges, r)`, a `Part` |
| `part.Chamfer(d, d2, edges, face, options)` | `part.Chamfer(edges, d, options)`, `part.Chamfer(edges, d, d2, reference, options)` or `part.Chamfer(edges, d, angle, reference, options)`, a `Part` |
| `face.Fillet2D(r, vertices)`, `wire.Chamfer2D(…)` on kernel shapes | `sketch.Fillet2D(vertices, r)`, `sketch.Chamfer2D(vertices, d, d2?, reference?)`, a `Sketch`; on a `Curve`, a `Curve` |
| kernel `Shape`/`Solid`/`Face`/`Wire` `.Fillet`, `.Chamfer`, `.Fillet2D`, `.Chamfer2D` | internal: wrap the shape (`new Part(solid)`, `new Sketch(face)`, `new Curve(wire)`), or use the kernel's `FilletOperations` and `Fillet2DOperations`, which return a `Result` |
| a shorthand threw each warning as an error | its object carries the warnings; it throws only a failure, with that failure's warnings |
| `Operations.Chamfer(t, edges, length: 1, angle: Angle.FromDegrees(30))` | `Operations.Chamfer(t, edges, 1, Angle.FromDegrees(30))` |
- **Breaking: one set of forms per operation** (decision 3106). `Mirror`, `Scale`, `Split`, `Offset`, `Project`,
  `BoundingBox`, `Sweep`, `FillOutline`, `FindRegions`, `Trace`, `Revolve`, `Extrude` and `Thicken` each take kernel
  shapes in any list (`Op<T>(IEnumerable<T>) where T : struct, IShape`), a mixture (`IEnumerable<IShape>`), objects of
  one class (`IEnumerable<Part>`, `<Sketch>`, `<Curve>`) where the result's class follows, one shape (`IShape`) and one
  object. A `List<Box>` mirrored is a `Part` now, not a `ModelShape`; `BoundingBox(part)` is a `Result<Part>`. Code
  that passed a `List<Shape>`, a `List<Face>` or one shape compiles as before; `Sweep(face, …)`, `Sweep(edge, …)`,
  `Sweep(wire, …)` and `Sweep(shell, …)` now return `Result<ModelShape>`, not `Result<Part>`/`Result<Sketch>`: wrap
  the section as an object (`Sweep(new Sketch(face), …)`, `Sweep(new Curve(wire), …)`) for the typed result, or read
  `.Value` as the base kind.
- **Breaking: `ShapeList<T>.Upcast()` is `AsShapes()`**, on any sequence of shapes, keeping a `ShapeList`'s `Origin`.
- **Breaking: a revolve's axis is required, and `clean` is `ModelRevolveOptions.Clean`** (decision 3107).
- **Breaking: `Mirror`'s and `Split`'s plane, and `Scale`'s factor, are required** (decision 3108); write the old
  default, `Frame3D.XZ`, where it was left out (`Mirror(part)` → `Mirror(part, Frame3D.XZ)`), and `Scale(…, 1)` did
  nothing.
- **Breaking: `Thicken`'s list forms refuse a thickness of 0, NaN or an infinity** (decision 3106) with
  `ArgumentOutOfRangeException`, as its single forms did: a list of faces used to go to the kernel with it. Give a
  thickness other than zero.
- **Breaking: `Project(null)` throws `ArgumentNullException`** (decision 3106), not a `NullReferenceException` or a
  failure from inside; give the shapes to project.
- **Breaking: parameters renamed** (decision 3108): `toExtrude` → `profile`/`faces`, `toThicken` → `sheet`/`faces`,
  `bisectBy` → `plane`/`tool`, `sectionBy` → `plane`/`planes`. Only named arguments are affected.
- **Breaking: `Text` takes a `ModelTextOptions`, and its font is Liberation Sans by default** (decision 3109). Text
  that named no font was Arial where Arial is installed, Liberation Sans with a `font.substituted` warning elsewhere; it
  is Kerf's own Liberation Sans on every machine now, even where another copy is installed, so its shape changes where
  Arial was installed (Windows, macOS), and is the same everywhere. Name
  `Font = "Arial"` for the old look. `Text.Options` holds the options as used, in place of `FontName`, `FontPath`,
  `FontStyle`, `TextAlign`, `Align`, `TextPath`, `PositionOnPath` and `SingleLineWidth`. `Text.Path` is the path where
  the text is now, turned by its rotation and moved, located and mirrored with it, as `Polygon.Points` are (decisions
  3120, 3121); `Options.Path` is the path as given, so the options make the same text again.
- **Breaking: `ExportDxf` takes a `DxfWriteOptions`** (decision 3110); its `DefaultLayer` is a `DxfLayer`, and one not
  named `"0"` is refused.
- **Breaking: `Wedge` takes its top face's corners as `(X, Z)` pairs** (decision 3111), `TopMinimum` and `TopMaximum`,
  in place of `XMin`, `ZMin`, `XMax` and `ZMax`.
- **Breaking: typed values** (decision 3112): `CurveExtent.Target` is internal (read `Kind` and `TryGet`);
  `PlacementList` has one constructor per kind of value, and a face that isn't planar is the failure
  `modeling.not-planar`; `Face.Geometry` is `Face.PolygonKind`; `Face.TryGetPlane` gives a `Frame3D`, `default` when
  false; `VertexOperators` is gone, and so are the operators `+`, `-` and `&` on kernel shapes that a program outside
  Kerf could still compile and that then threw `MethodAccessException` when run (they were internal since ERR, but the
  compiler bound them): `v1 - v2` of two vertices, or `solid + solid`, is now a compile error, as ERR meant. Use the
  objects' operators (`new Part(solid) + other`) or the kernel's Booleans, which return a `Result`.

| Before 0.11 | Now |
| --- | --- |
| `Mirror(part)`, `Split(part)` | `Mirror(part, Frame3D.XZ)`, `Split(part, Frame3D.XZ)` |
| `Split(part, bisectBy: Frame3D.YZ)`, `Split(part, bisectBy: face)` | `Split(part, plane: Frame3D.YZ)`, `Split(part, tool: face)` |
| `Scale(shapes)` | `Scale(shapes, 1)` (it did nothing) |
| `Revolve(profile)`, `Revolve(profile, axis, angle, clean: false)` | `Revolve(profile, Axis3D.ZAxis)`, `Revolve(profile, axis, angle, new ModelRevolveOptions { Clean = false })` |
| `Extrude(toExtrude: s, 5)`, `Thicken(toThicken: f, 1)` | `Extrude(profile: s, 5)`, `Thicken(sheet: f, 1)` |
| `Section(part, sectionBy: Frame3D.XY)` | `Section(part, plane: Frame3D.XY)` (`planes:` for a list) |
| `Sweep(face, path)` gave `Result<Part>` | `Sweep(new Sketch(face), path)` for `Result<Part>`; `Sweep(face, path)` is a `Result<ModelShape>` |
| `edges.Upcast()` | `edges.AsShapes()` |
| `new Text("Kerf", 10, "Arial", null, FontStyle.Bold, (TextAlign.Left, TextAlign.Bottom), align, path, 0.5, null, rot)` | `new Text("Kerf", 10, new ModelTextOptions { Font = "Arial", FontStyle = FontStyle.Bold, HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Align = align, Path = path, PositionOnPath = 0.5, Rotation = rot })` |
| `t.FontName`, `t.TextAlign`, `t.TextPath` | `t.Options.Font`, `t.Options.HorizontalAlignment`/`VerticalAlignment`, `t.Options.Path` |
| `new ExportDxf(DxfVersion.R12, LengthUnit.Inch, ColorIndex.Red, tolerance: 0.01)` | `new ExportDxf(new DxfWriteOptions { Version = DxfVersion.R12, Unit = LengthUnit.Inch, DefaultLayer = new DxfLayer("0", ColorIndex.Red, null, null), Tolerance = 0.01 })` |
| `new Wedge(10, 5, 8, 2, 2, 8, 6)` | `new Wedge(10, 5, 8, (2, 2), (8, 6))` |
| `extent.Target is Axis3D a` | `extent.TryGet(out Axis3D a)` or `extent.Kind == CurveExtentKind.Axis` |
| `new PlacementList(points.Cast<object>())`, a mixed list | `new PlacementList(points)`; one list per kind |
| `face.Geometry == "RECTANGLE"` | `face.PolygonKind == PolygonKind.Rectangle` |
| `face.TryGetPlane(out var plane)` then `plane!.Value` | `face.TryGetPlane(out var plane)` then `plane` |
| `a + b` or `a - b` of vertices (compiled until now, and threw `MethodAccessException` when run) | `ShapeFactory.VertexAt(a.Point + (b.Point - Point3D.Origin))`; `a.Point - b.Point` is a `Vector3D` |
| `solid + other`, `face - face`, `a & b` on kernel shapes (the same) | `new Part(solid) + other`, `new Sketch(face) - face`, or the kernel's `BooleanOperations.Fuse`, `Cut` and `Intersect`, which return a `Result` |

### Objects that stay true; one meaning of `==` (unit OPS-B)

- **Breaking: an object's `==`, `!=` and `Equals` count the orientation, as the kernel's `Shape ==` does**
  (decision 3118). A reversed copy of an object is no longer equal to it; `IsSame` still answers "the same shape in
  either orientation", and is what to call where orientation shouldn't count. Empty objects of one class are still
  equal, and label, colour and warnings still aren't compared. `LoftedPart`, a record holding a `Part`, compares
  it the same way.
- **Breaking: `Scaled`, `TransformGeometry`, `TransformShape` and `ToSplines` return the base kind** (decision 3119).
  A `Box` scaled is a `Part`, a `Circle` a `Sketch`, a `Line` a `Curve`, typed so; their constructor values no longer
  describe the result, so they aren't kept. Label, colour, `ForConstruction`, history and warnings are kept. Moves,
  rotations and mirrors keep the class.
- **Breaking: a chamfer has no time limit by default** (kernel decision 3116). `ChamferOptions.Timeout` was 20 s.
  `Operations.Chamfer`, the objects' `Chamfer` and `FindMaximumChamferDistance` take no cancellation token: bound them
  with `using (Kerf.Cancellation.Use(token)) { … }` around the call, or pass
  `new ChamferOptions { Timeout = TimeSpan.FromSeconds(20) }` where the options are taken to keep the old limit.
- **Breaking: `Mirrored` takes its plane** (decision 3122). `.Mirrored()` meant `Frame3D.XY`; write
  `.Mirrored(Frame3D.XY)`.
- **Fixed: an object's stored positions follow it** (decision 3120). After `Moved`, `Located`, `Rotated`, `Translated`,
  `Mirrored`, `*` by a placement or `ToLocalCoordinates`/`FromLocalCoordinates`, `Polygon.Points`, `SlotCurve.Curve`,
  `SlotCenterPoint.Point`/`SlotCenter`, `TangentRadiusArc`'s points, `Airfoil.CamberLine` and `Triangle`'s edges and
  vertices are where the moved object is, not where it was built.
- **Fixed: they are right from construction too** (decision 3121). A `Polygon`, `SlotCurve` or `SlotCenterPoint`
  built with a `rotation` (or an alignment that moves it) gave the points before the turn; they now lie on the shape.
- **Fixed: an assembly's children follow its mirror, scale and other transforms** (decision 3123). They were left
  where they were while the compound moved.

### One set of frames: `Placement`, `Frame3D`, `Axis3D` (unit R2)

Kerf.Modeling's own `Location` (with `Translation` and `Rotation`), `Plane`, `Axis` and `RotationOrder`/`Intrinsic`/
`Extrinsic` go; their places are the kernel's `Placement`, `Frame3D`, `Axis3D` and `EulerSequence`, and their other
behavior is Kerf.Modeling's extension members on those types (decision 3053). The `System.Numerics.Plane` clash goes
with the type.

```csharp
using static Kerf.Topology.Placement;
var boss   = Translation(0, 0, 7) * new Cylinder(13, 14);                   // was new Translation(0, 0, 7) * …
var wedge  = new Wedge(10, 5, 8, (0, 0), (4, 8), placement: Rotation(x: Angle.FromDegrees(90)));   // was new Rotation(90, 0, 0)
var onSide = Frame3D.XZ.Offset(5) * new Circle(4);                         // was new Location(Plane.XZ.Offset(5)) * …
var holes  = new GridPlacements(20, 20, 3, 2) * new Cylinder(2, 10);       // was GridLocations
var top    = part.Faces().GroupBy(Axis3D.ZAxis).Last();                    // was GroupBy(Axis.Z)
var frame  = Frame3D.Of(face);                                             // was new Plane(face)
var (alpha, beta, gamma) = part.Placement.ToEulerAngles();                 // was part.OrientationAngles
```

- **Constructors become factories:** `new Location(p)` is `Placement.At(p)`, `new Location(v)` `Placement.Translation(v)`,
  `new Location(plane)` `Placement.FromFrame(frame)`, `new Location(p, (x, y, z))` `Placement.At(p, x, y, z)` with
  `Angle`s, `new Location()` `Placement.Identity`; `new Plane(origin, x, z)` is `Frame3D.At(origin, x, z)`, `new
  Plane(face)` `Frame3D.Of(face)`, `new Plane(axis)` `Frame3D.Of(axis)`; `new Axis(p, v)` is `Axis3D.Through(p, v)`, `new
  Axis(edge)` `Axis3D.Of(edge)`.
- **Presets:** `Axis.X`/`Y`/`Z` are `Axis3D.XAxis`/`YAxis`/`ZAxis`; `Plane.Top`, `Front` and `Right` are `Frame3D.XY`, `XZ`
  and `YZ` (one name per frame, decision 3055); `Intrinsic.XYZ` is `EulerSequence.IntrinsicXYZ`.
- **Equality is exact; `IsNear` is the tolerant one** (decision 3057). The twins compared to five decimal places; the
  kernel's `==` and `Equals` are exact. `placement.IsNear(other)`, `frame.IsNear(other)` and `axis.IsNear(other)` are the
  layer's tolerant comparison (a distance and an angle since unit NEAR, decision 3098), and `PlacementComparer.Rounded`
  keys a set or dictionary by the five-place rounding. A comparison that compiles may answer differently now: check each
  `==`, `Equals`, `Assert.Equal` and hash set on these types.
- **The part objects take `placement:`** (decision 3058): `Box`, `Cone`, `ConvexPolyhedron`, `Cylinder`, `Sphere`, `Torus`
  and `Wedge` (and their `Operations.Make*`) take `Placement? placement`, a full rigid placement applied after `align`,
  which may turn and move the object. The object's own shape is moved by it, so `box.Placement` is the placement given and
  `new Box(…, placement: p)` is `p * new Box(…)`. `BasePartObject.Rotation` goes. The BRep text of a turned object
  changes (its location is on the object's compound), its geometry doesn't; `.Located(q)` on it now replaces the
  placement, as on `p * box`.
- **The word "Location" becomes "Placement":** `PlacementList` (was `LocationList`, and `Locations`, whose constructor
  it takes), `GridPlacements`, `PolarPlacements`, `HexPlacements`, `PlacementAt`, `CenterPlacement`, `Placements(…)`,
  `DistributePlacements`, `LocalPlacements`, `MeshNode.Placement`, the oriented box's `Placement` (and `Frame`, was
  `Plane`), and a shape's `Placement` (was `Location`). Parameters named `plane` are `frame`, `location` `placement`
  (but the topology factories', which unit D3 removes).
- **Euler angles are `Angle`s:** `shape.OrientationAngles` goes for `shape.Placement.ToEulerAngles()`;
  `WithOrientation(Vector3D)` is `WithEulerAngles(Angle, Angle, Angle, sequence)`; `Frame3D.Rotated(x, y, z, sequence)`
  takes `Angle`s. `WithLocation` goes: `Located` does the same. `Transformed(rotation, offset)` goes: the kernel's
  `Transformed(in Transform3D, copyGeometry)` with `(Translation(offset) * Rotation(…)).Transform`.
- **`Axis3D.IsSkew(other, angularTolerance, linearTolerance)`** takes an angle and a distance (decision 3059): its one
  number was read as both. The kernel's `IsParallel`, `IsNormal`, `IsOpposite` and `IsCoaxial` take their tolerance;
  `Constants.AngularTolerance` is the 1e-5° the layer gave when none was given.
- **Frames from a placement or a face aren't rounded to 14 places** (decision 3060), as build123d does: they are as
  computed, which is more exact (the gallery's intersecting pipes now meet the box's faces in exact ellipses: 114 edges
  where there were 107, the volume the same).
- **The selector's text:** `GroupBy(Axis3D.ZAxis)`, `ParallelTo(Frame3D.XY)`, and an axis or frame that isn't a preset as
  `Axis3D.Through(…)` or `Frame3D.At(origin, zDirection: …)` (a plane step holds its plane by its origin and normal), which
  read back to exactly the same numbers (decision 3061). A preset is named only where the value is exactly the preset: an
  axis a few millionths of a radian off Z is written as itself, as the text then selects what the step does (0.10 wrote
  it `Axis.Z`, which selected other faces). Text saved from 0.10 (`GroupBy(Axis.Z)`) doesn't parse as this release's.
- Gone with no successor: the twins' formatted text (`ToString("F2")`), the unary minus of a location
  (`Placement.FromFrame(p.Frame.Reversed())`), `Plane * Plane` and the conversions (`ToPlacement()`, `ToAxis3D()`,
  `ToFrame3D()`, `ToPlane3D()`, `ToTransform3D()`, which is `.Transform`).
- On a kernel shape (`Face`, `Wire`, `Solid`…), `Moved(placement)` and `Located(placement)` are the kernel's and return
  `Shape`: cast where a `Face` was wanted. (Since the kernel's D3 they return the shape's own type, a `Face` for a
  `Face`, and the cast is redundant: kernel decision 3042.)
- `kerf-rename rewrite-twins` rewrites a script or project's code (`kernel/tools/kerf-rename/README.md`).

## 0.10.0

0.10.0 makes Kerf.Modeling fail one way and say more. An operation whose failure a caller should expect returns a
`Result` with a code, its shapes and its numbers; exceptions are for misuse and cancellation; a query with no answer
for a shape's kind is null. Many results that were wrong without a word are now right or fail, and each step can now
say what it made. The kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In
detail" names its decision.

### New

- **What each step made:** `FacesMadeBy`, `EdgesMadeBy` and `VerticesMadeBy` (with `MadeByIncluding`), `Trace`, and
  `FacesDerivedFrom`, `EdgesDerivedFrom`, `VerticesDerivedFrom` and `ParentsOf` (with `DerivationKind`), through any
  number of later steps (Swarf's request 27). `Select.New` and `Select.Last` now answer through shells, `Thicken`,
  sweeps of a face, tapered extrusions, lofts, holes and 2D fillets.
- **Holes into a part:** `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`, at a location on the
  part, to a depth or through.
- **A controlled loft:** `Operations.ControlledLoft` with `LoftOptions` (connectors, seams, pairing, end conditions),
  returning a `LoftedPart` with its `LoftReport`; its sections kept exactly, proved not to fold.
- **Tapers:** a tapered `Extrude` has its sides ruled exactly and is shelled exactly; rounded corners
  (`ExtrudeOptions.TaperCorners = TaperCorners.Rounded`); `ExtrudeOptions.TaperDeviationLimit` for lofted sides.
- **Meshes as solids:** an STL's faces take part in `Subtract`, `Add`, `Common`, `Split`, the measures and `Distance`
  as the solid they bound; `Operations.MeshToSolid` and `MakeMeshSolids` keep it.
- **More:** `CheckedBounds()`; `ModelShape.Measure(Dimension?)`; `Operations.Hollow`; `Part.FilletSizeLimit` and
  `ChamferSizeLimit`; `ImportOptions`; `ModelShape.FileUnits`; `edge.MeetsSmoothly(other)`;
  `WarningScope.Diagnostics`; `Shell.SweepMulti`; `Selector.Step`s for every selection that takes plain values
  (`NotOfGeomType`, `OfConvexity`, `Between`, `OrderByDistanceTo`, `GroupByConvexity` and others).
- **Failures with their numbers and shapes:** `fillet.too-large` carries the most that fits as its `limit`;
  `modeling.fillet-failed` names the edges at fault; `offset.faces-meet` names the two faces and the most that fits.
  New codes include `modeling.taper-changes-shape`, `taper-not-offset`, `taper-inexact`, `taper-approximate`,
  `taper-corner-unmet`, `hole-failed`, `hole-changed-solids`, `loop-not-closed`, `not-planar`, `not-split`,
  `nothing-projected`, `box-not-known`, `box-not-finite`, `classification-unknown`, `selector-not-applicable`,
  `not-measurable`, `foreign-selection`, `made-by-unknown`, `not-in-history`, `derivation-unrecorded` and
  `derivation-ambiguous`.
- **For hosts:** set `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>` in your program
  until .NET fixes its JIT (the kernel's decision 2844).

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- A tapered `Extrude` past where its outline changes shape gave a solid crossing itself (a 20 × 10 profile, 149.56);
  its lofted sides could be off their taper.
- `Operations.Thicken` of a pointed cone's side outward gave a volume of 3.7e102; `Offset` of a box with a hole,
  shrunk past the hole, kept no hole; a rounded taper offset whole was 0.4% too big; an offset of a part with a
  drill-pointed hole was wrong at the cone's tip.
- A loft that folds back on itself came back valid with a third of its volume, and a ring of sections matched
  mirror-wise with a fifth; a sweep folding through its own axis was valid; a multi-section sweep along a spline missed
  its middle sections.
- `Operations.FullRound` rounded with a circle only near the touching one (109% off at 89.5°).
- `Fillet` past a convex arc in a face beside its edges was up to 1,363 mm³ low, and `MaxFillet` overstated it;
  corners shallower than 0.1 rad were left sharp; `Face.Chamfer2D` and `Wire.Chamfer2D` longer than their edge kept
  the wrong shape; a 2D fillet or chamfer of another copy's vertices left the corners as they were.
- `ExportStep` and `Export3mf` in inches wrote the millimeters labeled as inches, a part 25.4 times too large.
- `ImportStl` read text with a bad vertex line as the triangles before it; exported meshes of a placed part were open
  along its edges.
- `Edges()`, `Faces()` and the other listings lost a sub-shape about once in 2³¹ pairs (an imported plate listed 18 of
  19 edges); `ConnectedEdges(…, ContinuityLevel.C1)` missed smooth edges that both end at a vertex.
- `IsInside` was true for a point in a cut thread's groove; `Subtract` and `Common` of spheres crossing near their
  poles cut to nothing or gave the whole first sphere; a cut of a thread with its core could keep a column of
  material.
- `Distance`, `DistanceTo` and `ClosestPoints` near spline faces (0.12 for touching), and `Volume`, `Area` and lengths
  on splines with short spans or extreme weights (up to 79% off).
- `Bounds()` fell short of faces past their spline's knots, across a seam or with edges it can't read.
- `Edge.Trim` of a piece of a circle shorter than 1e-9 of its parameter gave the whole circle; `Edge.TrimToLength`
  past the end ran on or stopped short; `Wire.Trim` dropped a short piece of a long edge.
- `Wire.Stitch` left out an edge of the other wire that didn't meet the wire so far; `ImportStep` of STEP data that
  gave no shape returned an empty `Assembly` as a success.
- `Faces(Select.Last)` asked from several threads at once could throw `NullReferenceException`.

### Breaking changes

These no longer compile or link; each says what to do instead.

- `Faces(Select)`, `Edges(Select)`, `Vertices(Select)`, `Wires(Select)`, `Shells(Select)` and `Solids(Select)` return
  a `Result<ShapeList<T>>`, failing with `modeling.no-history` on an object with no record; `Select.All` is gone and
  `default(Select)` throws. Add `.Value` where the object has a record, or read `Error`; call `Faces()` for all.
- The importers take an `ImportOptions? options` and the token last, and all return `Result<ModelShape>`:
  `ImportBrep` gives a `Part`, `Sketch` or `Curve`, and `ImportStl` a `Sketch` of one face. Pass
  `new ImportOptions { Limits = …, Name = … }`; take `read.Value.Shape`, or an STL's face as
  `read.Value.SingleFace()`.
- `ImportLimits`' constructor gains `MaxExpandedShapes`, `MaxPlacementItems`, `MaxWalkSteps` and `MaxSubShapes`, with
  defaults: recompile, and add them to a deconstruction.
- `Operations.MakeFace`, `MakeHull`, `FullRound`, `Section` and `Trace` return `Result<Sketch>`; `Split` and `Project`
  return results; `Operations.BoundingBox` returns `Result<ModelShape>`; `MaxFillet` and `MaxChamfer` return
  `Result<double>`; `Selector.Apply` returns `Result<ShapeList<Shape>>`. Read the result, or `.Value` where it can't
  fail.
- The forms of `Fillet`, `Chamfer` and `Draft` without a target are gone, and the target is an `IShape`: pass the part
  first, `Fillet(part, part.Edges()…, r)`.
- `Extrude`, `Revolve` and `Thicken` take an `IShape`, `Loft` an `IEnumerable<IShape>`, and `Add`, `Subtract` and
  `Common` of a `Part`, `Sketch` or `Curve` `params IEnumerable<IShape>`, with operators of their own. One object or
  shape needs no change; pass an `IEnumerable<Shape>` to the generic `Add<T>` or `Loft<T>`.
- `Offset3D` is gone: `Operations.Offset(part, t, new OffsetOptions { Openings = [..faces] })`, or `Operations.Hollow`.
- `SkipClean` is gone: set `Clean = false` in the operation's options.
- `ModelingDiagnostics.TryGetInvalid(Exception, out Shape)` is gone:
  `catch (ModelingException e) when (e.TryGetInvalid(out var invalid))`.
- Queries with no answer are null where they threw: an edge's or wire's `Radius` (`double?`), `Center(CenterOf)`
  (`Point3D?`), `Edge.ArcCenter` (`Point3D?`), `ConvexityOf(edge)` (`Convexity?`) and a curve's `Normal()`
  (`Vector3D?`); a cylindrical face's `Length` and `Width` are null. Test for null.
- `StlExportOptions`, `ThreeMfExportOptions` and `GltfExportOptions` lose `LinearDeflection` and `AngularDeflection`
  (relative to each edge) for `Tolerance` in millimeters and `Angle` in radians (0.01 mm and 0.1 by default): write
  `new StlExportOptions { Tolerance = 0.02 }`, or multiply a relative figure by the part's size.
- `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole` and its kin) take a depth, which they always needed:
  for a hole through a part, call `CutHole(part, [location], radius)` with no depth.
- `Selector.ParallelTo` gains `Tolerance`, and `GroupByAxis` and `GroupByKey` `Digits` (optional); `Solid.ExtrudeTaper`
  gains optional `deviationLimit`, `corners` and `roundedAt`: recompile.
- `Location.Pow` throws `ArgumentException` for a power the location can't hold, where it wrapped to a wrong one.

These compile but behave differently; each says what to do.

- **Warnings:** a warning an operation's result carries no longer reaches the `Warnings.Capture()` scopes: read it from
  the result. `Operations.Extrude` carries its steps' warnings on its result.
- **Failures in place of .NET's exceptions:** many throws are now failed results or `ModelingException`s with codes
  (`modeling.not-planar`, `face-failed`, `extrude-failed`, `limit-not-reached`, `path-not-joined`, `draft-failed`,
  `fillet-failed`, `foreign-selection`, `not-measurable`, `selector-not-applicable`, and the kernel's
  `construction.loft-sections-differ`). Catch `ModelingException`, or read the result.
- **Undecided points:** `IsInside` throws `ModelingException` with `modeling.classification-unknown` where the kernel
  can't decide, and the hole operations fail with it. Catch it where a point may lie on a curved face.
- **Lofts and sweeps:** `Solid.MakeLoft`, `Shell.MakeLoft` and `Operations.Loft` fail `construction.loft-folds` where
  the loft folds or its sections are matched mirror-wise, `modeling.not-planar` for a warped end section and
  `result.invalid` for an invalid loft; sweeps fail `construction.sweep-folds`; `Solid.SweepMulti` with
  `makeSolid: false` throws: call `Shell.SweepMulti`. Multi-section sweeps along splines change shape, passing through
  their sections, and warn `modeling.sweep-warning` where they still miss one.
- **Tapers:** a tapered `Extrude` fails `modeling.taper-changes-shape` (with the length that builds as its `bound`),
  `taper-not-offset`, `taper-inexact` or `taper-corner-unmet` where it gave a wrong solid or threw
  `InvalidOperationException`, and builds lofted sides within `TaperDeviationLimit` with `modeling.taper-approximate`.
  Read the codes in place of catching.
- **Fillets and chamfers:** a fillet past a convex arc fails, and `MaxFillet` is smaller; an edge a fillet or chamfer
  would leave as it is fails, naming it; `Wire.Fillet2D` at an open wire's end fails `modeling.fillet-failed`, where it
  threw `ArgumentException`. `FullRound` rounds exactly or fails `modeling.no-solution`; its geometry moves by the old
  error.
- **Offsets and shells:** results that were wrong fail with the kernel's `offset.face-left-out`, `offset.faces-meet`,
  `offset.cone-apex` or `offset.mitre-not-straight` (a mitred `Kind.Intersection` offset of a curved face: use
  `Kind.Arc`), or `modeling.offset-failed` from the shell check; a pointed part that isn't round at its point is
  refused: make the thick part as one part less another, or round the point. `Offset2D` warns `offset.approximate`.
- **Meshes:** `meshing.deflection-exceeded` comes on faces of any kind; `Triangulate()` of a part none of whose faces
  meshes throws `ModelingException` (`meshing.failed`), and the exports refuse it. An STL's `Volume` is the volume its
  triangles enclose (it was 0), and throws `ModelingException` (`mesh.open`) where they enclose none; an STL's sketch
  refuses its own algebra: use `Operations.MeshToSolid`.
- **Files:** `ExportStep` and `Export3mf` in another unit convert the lengths. `ImportStep` refuses a model of more
  than 1,000,000 nodes (raise `ImportLimits.MaxNodes`), skips damaged colors and names with `exchange.entity-skipped`,
  and warns of missing or mixed units. `ImportStl` refuses malformed text and coordinates that aren't finite or lie past
  1e9 mm. `ImportBrep` refuses data past its new limits or with placements that aren't rigid. `ImportGltf` gives a face
  of triangles for each part.
- **Empty STEP imports:** `Importers.ImportStep` and `ImportStepAsync` fail with `exchange.nothing-done` where the data
  gives no shape, saying why, where they returned an empty `Assembly`. Handle it as any failed import.
- **Wires:** `Wire.Stitch` throws `ModelingException` with `construction.disconnected-wire`, naming the edge, where it
  built a wire missing an edge. Use `Wire.Make(edges)`, which takes the edges in any order.
- **Boxes:** `Bounds()` gives a box measured from a mesh where a face's box falls back, with
  `measurement.box-measured` (or `measurement.box-fallback` where it can't be measured); its first read can take time
  and be cancelled. `Operations.BoundingBox` fails `modeling.box-not-known` or `modeling.box-not-finite` where it
  built a box of no known size.
- **Distances:** a point or shape within 0.001 inside a solid is 0 away.
- **History:** a pattern's copies are the pattern's; a copy is derived from what it copies placed again; a shell's
  walls are its own; `ToSplines` drops the record; `Loft` and 2D `Fillet` and `Chamfer` keep records, and `MakeFace`
  and `MakeRegions` a lineage, so `Select.New` and `FacesMadeBy` answer differently there.
- **Smaller ones:** `Edge.Trim` refuses a piece of a periodic curve shorter than 1e-9 of its parameter
  (`construction.piece-too-short`); `Edge.TrimToLength` past the end fails `measurement.length-past-end`; `Split` that
  doesn't divide warns or fails `modeling.not-split`; `Project` fails `modeling.nothing-projected` where nothing
  projects; `Hollow` of a part holding loose faces or curves fails `modeling.mixed-dimensions`; Booleans of spheres
  crossing near their poles have new seams, so a selector counting circles there may see more.

### Performance

- **Quicker or leaner:** a part's history keeps 64% to 70% less (57% to 61% with every step's result held), with the
  same answers; a ruled taper allocates 11% less than its loft did; a `Subtract` of a polyhedral solid of 100,000 faces
  takes about 22 s, where it took 345 s (the kernel's classifier and check).
- **Slower, for right answers:** a taper's checks 17% to 38% more bytes (lofted ones 41%); a taper's exact shell 1.6 to
  11 times the bytes of the kernel's; the shell check (a box 4.8 to 7.4 MB, a filleted box 17 to 44 MB); `Solid.MakeLoft`
  1.1 to 1.75 times; `ControlledLoft` a third to 1.5 times `Loft`'s bytes; meshing 5% to 10%; the first `Bounds()` of a
  shape whose box falls back (0.13 to 0.26 s for a thickened cone's tip).
- **Slower than 0.9.0 on whole models, with the same results:** `Hollow`, and `Offset` with `Openings`, check every shell
  against its input, and the check re-measures planar faces' edge gaps each time: Bento's bottle example recalculates in
  261 ms, where it took 68 (3.8 times). Fixes that keep every result the same are planned for 0.11.0. A part made of many
  Booleans with several tools each takes 25% to 40% longer (the shaft gauge 40%, the enclosure 25%), and small parts
  allocate 10% to 30% more, from history recorded through the chain.

### In detail

- **`CheckedBounds()`: a shape's box as far as it is known** (the kernel's decision 2679). On every shape and object, the
  `Bounds()` twin, tight by default: a `ShapeBox` whose `Kind` is `Known`, `Enclosure` (a finite box that holds the shape
  but may be larger) or `Unknown` (no finite box is known to hold it: a damaged face, a spline continued through a zero
  of its weight, a face on a whole plane), with the reason. Its `Box` throws `measurement.box-unknown` where it isn't
  known: an unknown box is never a figure. It is worked out once for the shape's geometry at its placement and kept, and
  raises nothing into `Warnings`, so a cached box's warning can't land on whichever reader asked first; the reason is in
  the value. `Bounds()` gives the same figures as before and raises the kernel's `measurement.box-fallback` each time it
  is asked, now from the box kept, so asking it again costs nothing.
- **`MeshTolerances.For` and `Triangulate()` with no tolerances cope with a box that isn't known** (the kernel's decision
  2680; Swarf's request 66). Where the box is known the tolerance is today's to the bit. Where it is only an enclosure it
  is 0.1% of that, and where no finite box is known 0.1% of the extent of the shape's edges (each by its tight box; an
  edge with no finite box is left out, and counted), each raising the kernel's `meshing.deflection-estimated` saying the
  figure and why; where no edge has a finite box either, `MeshTolerances.For` throws `meshing.deflection-unknown`: give
  tolerances. They took 0.1% of the whole space before (3.46e97 for Swarf's damaged bowl, six triangles), without a
  word. **Meshes that move:** only those of a shape whose box isn't known.
- **Breaking: `Triangulate()` and `MeshTolerances.For` no longer raise `measurement.box-fallback`** where the shape's
  box is only an enclosure or isn't known: they read the box through `CheckedBounds()`, which raises nothing. They raise
  `meshing.deflection-estimated` instead, whose text ends with the box's reason and whose value `faces` is the reason's
  count of faces fallen back. **What a caller does:** one that looked for `measurement.box-fallback` in `Warnings` after
  `Triangulate()` looks for `meshing.deflection-estimated`, or asks `CheckedBounds()`. `Bounds()` still raises it.
- **3MF and glTF exports write a part whose box isn't known when its mesh fits, and say so** (the kernel's decision
  2682); they refused it as reaching infinity. The result carries the box's reason (`measurement.box-fallback`), and,
  as STL's does, `meshing.faces-not-meshed` where the mesher reports a face of a part (any part) it couldn't mesh, which
  3MF and glTF never said (a face it left without triangles without reporting it is said since the kernel's decision
  2742).
- **`BoundingBox()` holds a face whose range reaches past its spline surface's knots** (kernel decisions 2683 to
  2685). Faces read from files often have pcurves a rounding or 1e-8 past their B-spline surface's knots; their loose
  and optimal boxes, and so a whole part's, could fall short of the face there (the loose box by 0.063 on a NASA CRM-HL
  fuselage face). They now hold it; a face inside its surface's knots is bounded as before, to rounding.
- **`ImportBrep` bounds the sub-shapes a BREP file's table lists** (the kernel's decision 2687). **New:
  `ImportLimits.MaxSubShapes`**, 10,000,000 by default: every shape each entry of the table lists as part of it, in
  every entry, counted as the table is read, before each is built; past it, `exchange.limit-exceeded` naming
  `ImportLimits.MaxSubShapes`. A shell naming one face 20,000,000 times, a few hundred kilobytes zipped, held 4 GB.
  Cancel is heard within one entry of the table. A root placed with a scale is read with the kernel's warning
  `exchange.root-scaled`, giving the `scale` (decision 2691), and nothing is written to the console (decision 2690).
  **Breaking:** `ImportLimits`' constructor gains a parameter, `MaxSubShapes`, with its default: source that calls it
  compiles unchanged, and a program built against the old constructor is built again (binary); a deconstruction of
  `ImportLimits` gains it too (source). BREP data listing more than 10,000,000 sub-shapes, which was read, is refused.
- **`ImportBrep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 2693 to
  2699, Swarf's request 70). It passed neither its limits (but the bytes) nor its token to the kernel's read, which
  ignored Cancel; it passes both now. **New: `ImportLimits.MaxPlacementItems`**, 2,000,000 by default, the items a BREP
  file's table of placements makes, and **`ImportLimits.MaxWalkSteps`**, 200,000,000, the steps of the read's walks
  where the file lists shapes, curves or faces many times over; `ImportLimits.MaxExpandedShapes` now also bounds the
  copy of a BREP shape whose root placement has a scale. Past any of them, `exchange.limit-exceeded`, naming the limit
  as `ImportLimits` has it. A BREP placement that isn't rigid (a shear, a scale that differs along its axes) is refused
  with `exchange.malformed` rather than squared up, as is one holding an item to a power past the 2,147,483,647 an
  item holds (each item is counted by its power's bits, so any power an item holds is read), and a root scaled past what
  the geometry holds is a failure, not an exception. **Breaking:** `ImportLimits`' constructor gains two
  parameters, `MaxPlacementItems` and `MaxWalkSteps`, with their defaults: source that calls it compiles unchanged, and
  a program built against the old constructor is built again (binary); a deconstruction of `ImportLimits` gains the two
  too (source). BREP data past the new limits, or holding a placement that isn't rigid, which was read, is refused.
  **Breaking:** `Location.Pow` refuses a power whose location can't be held, rather than wrap it to a wrong location:
  where an item of the location would be raised past the 2,147,483,647 either way that it holds
  (`loc.Pow(65536).Pow(65536)` gave the identity), or the exponent is `int.MinValue` on any location but the identity
  (which threw `OverflowException`, or overflowed the stack), it throws `ArgumentException` holding the kernel's
  overflow (`Diagnostic.IsKernelFailure` is true of it). A caller keeps the composed power within that range, or builds
  the location it wants directly rather than by so large a power, and catches `ArgumentException` where the power comes
  from data.
- **Replacing offset curves with B-splines fails with the kernel's `geometry.conversion-inexact`** where the
  approximation can't reach the tolerance, rather than a plain `InvalidOperationException` (`Offset2D` with `asBSpline`,
  the 2D offset operations, a taper's loft).
- **Exported meshes are closed wherever a part is placed** (the kernel's decision 2704, Swarf's request 47): a Join of
  parts moved before it, then turned, exported to STL, 3MF and glTF open along the edges where its faces' placements
  met. Every part is meshed as drawn and placed last, its faces sharing their edges' points.
- **The mesh exports' tolerance is a distance in millimetres** (the kernel's decision 2705, Swarf's request 16).
  **Breaking:** `StlExportOptions`, `ThreeMfExportOptions` and `GltfExportOptions` lose `LinearDeflection` and
  `AngularDeflection`, which were relative to each edge's size as build123d's, for `Tolerance`, the most a facet may
  stand off the surface in millimetres, and `Angle`, in radians; the defaults are 0.01 mm and 0.1 rad, where they were
  0.001 of each edge and 0.1. A caller writes `new StlExportOptions { Tolerance = 0.02 }`; one that passed a relative
  number multiplies it by the part's size, or keeps the default. Each takes a `Producer`, "Kerf.Modeling" by default,
  null for none, written as the file's mark (decision 2706): printable ASCII of at most 80 characters (an STL's not
  beginning "solid"), refused with `ArgumentException` as it is set. `ExportStl` of an assembly writes each part placed.
- **`ExportStep` and `Export3mf` in another unit write it** (the kernel's decision 2707, Swarf's request 40).
  **Breaking:** `StepExportOptions.Unit` and `ThreeMfExportOptions.Unit` are the unit the file is written in, the
  model's millimetres converted (a 10 mm box in inches holds 0.3937); they wrote the millimetres labelled as inches, a
  part 25.4 times too large. A caller who relied on the label moves nothing: the file is now what it says. An imported
  STEP file declaring no unit, or several, warns (`exchange.unit-missing`, `exchange.units-mixed`).
- **`ImportStl` reads a binary STL by its length, and refuses a corner that isn't finite** (the kernel's decision 2708,
  Swarf's request 39): `exchange.not-finite`, where a NaN was read, and `exchange.out-of-range` past 1e9 mm, where it
  threw. A STEP file whose parts declare no unit, or several, warns, naming them.
- **Fixed: a pointed cone's side thickened outwards was a success reaching the whole space** (kernel decision 2709;
  Swarf's request 68). `Operations.Thicken` of the side of `Solid.MakeCone(10, 0, 20)` by 2 gave a part with a volume of
  3.7e102 and a box of ±1e100, with nothing said. It now gives the thick cone with its sharp tip, 1671.27663, as it does
  with the tip down, for a cone made by turning a line, and for a cone's shell. A thickening the kernel finds reaching
  too far fails, with `result.invalid`, or across a cone's apex with the kernel's `offset.cone-apex`, saying where the
  apex is. **What a caller does:** nothing.
- **`Operations.ControlledLoft`: a loft whose sections' points are joined as asked and whose ends leave as asked**
  (kernel decisions 2711 to 2717), beside `Loft`, which stays the default. `LoftOptions` takes `Connectors`
  (`LoftConnector(section, from, to)`, each end a `SectionPoint.Vertex(i)` or `SectionPoint.Near(point)`), `Seams`,
  `Pairing` (`LoftPairing.ArcLength` or `Parameter`), `Closed`, and `Start` and `End` (`LoftEnd.Free`,
  `LoftEnd.Normal(weight)`, `LoftEnd.Tangent(faces, weight)`, G1). It returns `Result<LoftedPart>`: the part and a
  `LoftReport` of the seams and connectors joined (chosen or given), each pair's twist, how far the pairing strays from
  the rule within a face, and how each end was met.
  - The sections are kept exactly: lines, arcs of circles and ellipses and B-splines are each face's curves as they are,
    so the loft's end edges are the sections' (within 1e-11 mm on the cases tested), and the faces share their edges as
    built, with no sewing. Connectors land exactly; today's loft missed the same connectors by up to 20 mm.
  - Normal ends are exact (within 1e-14°); tangent ends follow their faces within 1e-7 rad (the handle on two cone bosses
    within 2.2e-13°, where `Loft` arrives 15° off), along the line both faces share at a section's corner.
  - It proves from its surfaces' poles that it doesn't fold, pinch or run into itself, and fails with
    `construction.loft-folds` where it does, or `modeling.loft-not-proved` where it can't tell (a twist within about a
    degree of half a turn); where end weights carry it too far, the values `largest-start-weight` and
    `largest-end-weight` give the largest that build, each end's with the other as asked.
  - Within a face the sections' exact curves are paired by their own parameters; where that strays more than a
    thousandth of the face from equal arc length (ellipses, B-splines) it warns with `modeling.loft-pairing-approximate`,
    and the report's `PairingDeparture` gives the figure (two 12 × 4 ellipses a quarter turn apart: 28.7%).
  - New codes: `modeling.loft-connectors-cross`, `loft-no-such-vertex`, `loft-no-such-section`, `loft-point-off-section`,
    `loft-ring-twisted`, `loft-section-side-on`, `loft-face-off-section`, `loft-face-in-section`, `loft-inexact`, `loft-not-proved` and the warning `loft-pairing-approximate`, each
    with values; and `modeling.not-planar`, `modeling.loop-not-closed` where they apply.
  - Its record says which section edges generated each face, which vertices each edge along the loft, and what the end
    sections became, so `Select.New` and "made by" answer for it.
  - It allocates between a third of and 1.5 times what `Loft` does on the same sections.
  - Not yet: conditions on middle sections, G2 ends, open sections, vertices as sections, faces with holes.
- **A behaviour change: every kind of copy answers "derived from" alike, as what it copies placed again** (the owner's
  image rule, 28 November 2026; decision 2759). A move or transformation (`Pos * a`, `Moved`, `Located`,
  `part.Mirror(plane)`, `part.Scale`, `Rotate(…, transform: true)`), `Ops.Mirror` and a pattern (`locations * part`)
  now follow one rule. `Ops.Scale` doesn't: it keeps no record, so every answer about what it made is loud
  (`modeling.made-by-unknown`, `modeling.derivation-unrecorded`), as before. Asked of an earlier object, a copy stands for its original: a round on a copy's edge is derived from
  the original's edge, in one generation, and `ParentsOf` gives the original's edge. Asked of an object that holds the
  copy (a join of a box and its copy), the copy's sub-shapes are its own: a round on the copy's edge is the copy's edge's,
  not the original's. What changes for a pattern's and `Ops.Mirror`'s copies, which were derived from what they copy:
  `FacesDerivedFrom`, `EdgesDerivedFrom` and `VerticesDerivedFrom` asked of the source no longer find the copies' own
  faces, edges and vertices, and `ParentsOf` gives none for them; asked of a join holding the source and its copy, a
  round on the copy is no longer the source edge's; `ParentsOf` of a round on a copy, asked of the source, gives the
  source's edge, where it gave none; a copy of an extrusion's side is derived from the sketch's edge directly, not from
  the extrusion's side. A caller who found copies by "derived from" finds them by who made them:
  `FacesMadeBy(source, MadeByIncluding.Copies)`, unchanged. Where copies are joined over each other, so that one
  sub-shape is the image of several originals, the answer names them all, or is `modeling.derivation-ambiguous` where
  which came with which isn't kept. No public signature changes; a copy now keeps nothing on its step.
- **`Distance`, `DistanceTo` and `ClosestPoints` between shapes are right where a spline face is near another shape**
  (kernel decisions 2719 to 2734): a ball touching a revolved spline was 0.12 apart, a gap of 0.05 0.17. A distance the
  kernel can't prove to a thousandth raises `measurement.distance-unproven`.
  Analytic fits OCCT sampled are right too: a ball in a toroidal race was 0.010 for 0.050, a pin on a torus and nearly
  parallel cylinders read touches of 2.4e-5. A distance is proved to the deflection or a thousandth of it, whichever is
  more: compare clearances with that (the kernel's `DistanceResult.Allowance`).
- **`DistanceTo` from a point on an edge by its end is 0** (kernel decision 2733): it gave the vertex's distance, up to
  1e-7. A point past an edge's end is its distance from the end, within the vertex's tolerance too.
- **`Distance`, `DistanceTo`, `ClosestPoints`, `DistanceToWithClosestPoints` and `Distances` give a point's nearest on a
  face whose extrema OCCT samples** (kernel decisions 2735 to 2739): the reviewer's rational B-spline revolved about
  the axis it touches said 2.1429 to the face for a point 0.00046 from it. Where the kernel can't prove a distance the
  least, they raise its warning `measurement.distance-unproven` (`Warnings`), with the least it may be as `lower`.
- **Breaking (behaviour): `Triangulate()` of a part none of whose faces meshes throws** (the kernel's decision 2742),
  `ModelingException` with `meshing.failed`, where it returned an empty mesh without a word (the revolved offset of a
  cusp). A face that meshes to no triangles, or to triangles of no area though it is wider than the deflection (absolute
  or relative), beside others is said, `meshing.faces-not-meshed` raised into `Warnings`, naming it; `ExportStl`,
  `Export3mf` and `ExportGltf` say it too, and refuse a part none of whose faces meshes with `meshing.failed`.
  **What a caller does:** catch the exception where it triangulates parts that may be damaged, or give tolerances
  that mesh the face. **Meshes that move:** none.
- **An export of a part with no faces says nothing of it is written** (the kernel's decision 2743):
  `exchange.part-not-written` on `ExportStl`, `Export3mf` and `ExportGltf` of a wire or an edge.
- **Breaking: `Operations.FullRound` rounds with the circle that touches the edge and both its neighbours, exactly, or
  fails** (kernel decision 2749). It found the circle from a Voronoi diagram of points sampled on the edges, as
  build123d does, so the circle was only near the touching one and nothing said so: 9e-6 of the radius on the buffer
  stand's trapezoid (2.5 × 4, sides at 84 degrees), 5.7e-4 on a trapezoid ten times as high as it is wide at 88 degrees,
  and 109% on one fifty times as high at 89.5 degrees, an arc that touched nothing in a face that was valid. Now the
  circle comes in closed form for lines and circular arcs (for three lines, the incentre or an excentre of the triangle
  they make), and by Newton's method from the Voronoi estimate for other curves, and is checked against the edges before
  it is used. Where no circle touches all three within their extents from inside the face (a neighbour too short,
  neighbours opening away from a short edge, a reflex corner, another edge in the arc's way), the round fails with
  `modeling.no-solution` saying why, carrying the edge to blame. **What a caller sees:** every full round's geometry
  changes by the old error: on the buffer stand the volume falls by 3.2e-6 of it; a 34 × 10 rectangle's end rounded has
  the area 290 + 12.5π, where it was 5.7e-4 more, and hollowed 290 − 12.5π, where it was 0.63 more; the buffer stand has
  26 faces and 64 edges, where it had 28 and 72. `voronoiPointCount` only seeds Newton's method for curves that aren't
  lines or arcs; the circle doesn't depend on it. The public API is unchanged.
  A neighbour touched within the modelling tolerance of its far end is replaced by the arc whole; a curve's end the
  circle passes through at an angle isn't touched; a hole the round would cut away is refused; the face made is checked
  (valid, within the original, outside the circle when hollowed) and no kernel exception escapes the result; the
  parent's other faces are kept.
  A hollow that clears the face's far side by more than the tolerance is made at any size; a curved neighbour's touch is
  found as the foot of the normal on its curve and measured off the edge as a line's is; a round
  on a hole's wire refuses a hole it would cut away; an edge at a corner another face shares is rounded, and one two
  faces share is refused.
  Where the circle touches a neighbour is decided by the one modelling tolerance as a distance, for lines and curves
  alike: further than that from the far end, the neighbour is cut back, or, where the piece left spans less of its
  curve's parameter than the kernel resolves, the round is refused saying the piece is too short; the face made is
  checked for the arc touching every neighbour it meets, dropped ones included.
- Tests only: a bolt in its tapped hole built as Swarf builds them (`ThreadFit`), with a reference least distance worked
  out from the thread form alone, and `ThreadFitDistanceTests`, which prove its distance to the model's tolerance (kernel
  decision 2750): four fits always, 54 with `KERF_THREAD_SWEEP=1`.
- **A part's history costs about a third of what it did** (K7c; decision 2756). Who made each face, edge and vertex
  (what `FacesMadeBy`, `EdgesMadeBy`, `VerticesMadeBy` and `Trace` read) is now kept as one shared credit for every
  sub-shape credited alike, and where a sub-shape came from is held without keeping the geometry of every face the steps
  since rebuilt. On long chains of holes, fillets, Booleans, patterns, shells and tapers, what the final part keeps for
  this falls by 64% to 70%, and with every step's result held, by 57% to 61%. Every answer is the same, compared answer
  by answer before and after; time is unchanged.
- **`Trace` finds what a step made in that step's object after `part.Mirror(plane)`, `Scale`, `Rotate(…, transform: true)`
  or `Clean()`** (decision 2757). It answered none there, though `FacesMadeBy` said the object made those faces; asked of
  the object before the transformation, it still finds them as they were.
- **A behaviour change: a shell's walls offset from the walls it keeps are its own** (the owner's rule B; decision
  2758). A face, edge or vertex made from one of its own kind belongs to the step that made it wherever the one it was
  made from is still in the result, and stands for it, keeping its maker, where that is gone. So `FacesMadeBy(shell)` on
  a box shelled inwards with its top open gives the 5 inner walls and floor, where it gave none, matching `Select.Last`;
  the box keeps its 6 faces (the walls kept and the rim), 11 with `MadeByIncluding.Generated`; and the inner edges and
  corners are the shell's. Outwards, the shell makes its outer walls, the rounds between them, and the rim round each
  opening, which lies beside the opening and is derived from it (the owner's exception to rule B for outward shells),
  so `Select.New` counts the rim too. A solid's `Offset` is unchanged.
- **What each new face, edge and vertex was derived from: `FacesDerivedFrom`, `EdgesDerivedFrom`,
  `VerticesDerivedFrom` and `ParentsOf`** (the owner's K-26; decision 2759). New public API on every object
  (`ModelShape`), and the new `DerivationKind` (`OfItsKind`, `OfAnotherKind`, `Intersection`, `Between`). Each new sub-shape keeps,
  as keys holding no geometry, the sub-shapes its operation made it from, so `part.FacesDerivedFrom([arc], sketch)`
  finds the face an extrusion made from a sketch's arc through any number of later steps, and still finds it after the
  sketch is edited and the part rebuilt. A sub-shape a later step keeps or trims is the same sub-shape, not one derived
  from it. Where an operation didn't say what it made something from, the answer is the new failure
  `modeling.derivation-unrecorded` (`ModelingDiagnostics.DerivationUnrecorded`) carrying it, never a guess: a fillet's,
  chamfer's, offset's, shell's or draft's new vertices and the edges between two of its new faces, a 2D fillet's arcs.
  A moved copy's sub-shapes and the pieces of a split edge are sub-shapes of their own: asked of an object that holds the
  copy they are the copy's, and asked of one made before the copy they are the original's moved, as a pattern's copies
  are. An answer is
  given only where the history proves it; where a sub-shape asked about might be a parent but isn't proved to be (a piece
  of a face split after something was made from the whole, the same object given twice), the answer is the new failure
  `modeling.derivation-ambiguous` (`ModelingDiagnostics.DerivationAmbiguous`), never one of them chosen.
- **Breaking: `Extrude(Shape, …)`, `Revolve(Shape, …)` and `Thicken(Shape, …)` take an `IShape`, and
  `Loft(IEnumerable<Shape>, …)` takes an `IEnumerable<IShape>`** (decisions 2759 and 2762), so an object given brings
  its record and its result knows what each face came from; `Revolve` and `Sweep` of objects bring theirs too, and a loft
  through objects of different kinds (`Loft([rectangle, circle])`) brings each. A list of kernel shapes goes to the
  generic `Loft<T>`, unchanged; `Loft([])` is still refused. A caller passing an object or a kernel shape needs no change;
  a null object is now refused as `ArgumentNullException` naming the parameter (`toExtrude`, `toThicken`, `profile`),
  where the conversion to a shape named `model`.
  New: `ControlledLoft<T>(IEnumerable<T>, LoftOptions?)`, which brings the objects given.
- **A behaviour change: an extrusion, revolution, loft, sweep or thickening of an object is known to have been made
  through it**, so `FacesMadeBy(sketch)` asked of it answers none (it made everything), where it failed with
  `modeling.not-in-history`.
- **A behaviour change: `Loft` keeps a record** (decision 2762): `Faces(Select.New)` gives its sides, and `Edges(Select.New)`
  its edges along, where both gave everything; each side is derived from one edge of each section and each edge along from
  a corner of each, and its caps are its end faces. A loft of faces with holes, or one recovered, keeps the record from
  nothing it had.
- **A behaviour change: `MakeFace` and `MakeRegions` give their sketch a lineage** (decision 2762): `FacesMadeBy`,
  `EdgesMadeBy` and `VerticesMadeBy` answer for it (all of it is the step's own, derived from nothing) where they failed
  with `modeling.no-history`, and "derived from" can be asked about its edges of whatever is made from it.
  `Select.New` still fails, as they keep no record.
- **A fillet's, chamfer's, draft's, offset's and shell's new edges where a new face meets one it kept are derived from both
  faces** (decision 2760), `DerivationKind.Between`; edges between two new faces and their new vertices stay unrecorded.
- **A shell, `Thicken`, `Sweep` of a face and a tapered `Extrude` now keep a record, so `Faces(Select.New)`,
  `Select.Last` and "made by" answer through them** (Swarf's request 27(a), the rest; decision 2763). Each failed
  with `modeling.no-history`, and "made by" through a shell (`Offset` with `Openings`) with `modeling.made-by-unknown`,
  because the kernel kept what it was given as copies it named nowhere. Now a shell's new faces are its inner walls
  and floor, a thickening's or a sweep's or a taper's all but the face it started from (the far face and the walls),
  as an extrusion's always were; through a shell, a face is its maker's (the walls it keeps, and those offset from them,
  as for a solid's `Offset`). A record that doesn't say where every vertex, edge and face of what the operation keeps
  went is dropped rather than kept, so the answer is still `modeling.no-history` where that happens: a face thickened
  both ways, a taper made by the loft it falls back on, a multi-section sweep or a sweep of curves.
- **`Selector.Step` has a step for each selection that takes plain values** (API review row 28; decision 2764): new
  `NotOfGeomType`, `OfConvexity`, `NotOfConvexity`, `NotParallelTo`, `ParallelToPlane`, `NotParallelToPlane`, `Between`,
  `WithValue`, `WithoutValue`, `OrderByAxis`, `OrderByKey`, `OrderByDistanceTo` and `GroupByConvexity`, so a selection
  such as `Edges().Where(Convexity.Concave).Between(Axis.Z, 0, 5)` can be kept as a value and applied again. Each writes
  itself as the C# of its call. New public API.
- **Breaking (small): `Selector.ParallelTo` gains `Tolerance`, and `Selector.GroupByAxis` and `Selector.GroupByKey`
  `Digits`**, each an optional last parameter defaulting to the selection's own default, so `new
  Selector.ParallelTo(Axis.Z)` and its text are unchanged; a caller that deconstructs one gets the extra value. An axis
  other than `Axis.X`, `Y` or `Z` is now written as C# (`new Axis(new Point3D(…), new Vector3D(…))`), where it was
  written as the axis's description.
- **A shell open on two faces side by side names the pieces of the edge between them** (decision 2765). The box's
  edge between a shell's two adjacent openings is left in pieces under the walls that cross it; they are now the
  box's edge, modified, where the record called them new and the shell's. A record of a shell, `Thicken`, `Sweep` or
  tapered `Extrude` that leaves any piece of what the operation was given unnamed is dropped, so the answer is
  `modeling.no-history` rather than a wrong list.
- **A group step past the groups selects nothing, where its text run as C# throws** (decision 2765): the one
  difference between a `Selector.Step` and its text, now said in `Selector.Step`'s remarks and the guide.
- **What a step made, asked of an object made from it through any number of later steps: `FacesMadeBy`, `EdgesMadeBy`
  and `VerticesMadeBy`** (Swarf's request 27; decisions 2766 to 2771). New public API on every object
  (`ModelShape`), naming the step by the object it made, or several for a feature made by several operations:
  `rounded.FacesMadeBy([boss, joined])`. Each object now knows who made each of its faces, edges and vertices, worked
  out as its operation ran, so the answer needs none of the objects in between. The owner's rulings decide who made
  what: a face is credited to the step that made it, not to a Boolean that combined it; a join or an intersection makes
  only what it truly creates, whichever operand is which; a cut makes what its tool leaves (a pocket's walls and floor);
  an extrusion, revolution, loft, sweep or thickening makes all of its result; a mirror's or a pattern's copies are its
  own, each remembering what it copies. `MadeByIncluding` (flags) adds faces merged from two steps (`Shared`), faces a
  later step generated from what the step made (`Generated`, a fillet's rounds) and copies (`Copies`). A merged face
  left out is said, as the new warning `modeling.made-by-shared` (`ModelingDiagnostics.MadeByShared`) carrying it. An
  answer that can't be given is a failure, never an empty list: `modeling.no-history` where an object has no record,
  the new `modeling.made-by-unknown` (`MadeByUnknown`) where the way from the step passes an operation that recorded
  nothing or an object given as a kernel shape, carrying the sub-shapes that might be the step's, and the new
  `modeling.not-in-history` (`NotInHistory`) where the object isn't known to have been made through the step.
- **`ModelShape.Trace(subShape, maker)`: the sub-shape of an earlier object that a vertex, edge or face came from**
  (Swarf's requests 22 and 27). Through every step since, however the part has been moved or turned; tracing an edge's
  vertices says which end is which. A vertex, edge or face: a solid, shell, wire or compound throws
  `ArgumentException`. New public API.
- **`edge.MeetsSmoothly(other)`: whether two edges share an end and run on into each other without a corner, whichever
  way each runs** (Swarf's request 20; decision 2772). New public API. **A fix:** `ConnectedEdges(parent,
  ContinuityLevel.C1)` (and `C2`) graded continuity only of edges running one into the next, so two smooth edges that
  both ended at their vertex read as a corner and were quietly left out; it now finds them.
- **Breaking: `Faces(Select.New)`, `Edges(Select.Last)` and their kin return a `Result<ShapeList<T>>`, and an object
  with no record fails with `modeling.no-history`** (API review row 29, decided by the owner; decision 2770). It
  selected nothing and raised a warning into any open scope, so "unknown" read as "none". A caller adds `.Value` where
  the object is known to have a record (an object, a Boolean, an extrusion), or reads the result's `Error`.
  `Select.All` is gone: all of an object's faces are `Faces()`, with no argument. `Wires(Select)` on `ModelShape` and
  `Curve` follows suit.
- **Breaking: `Part.Add`, `Subtract` and `Common` (and `Sketch`'s and `Curve`'s) take `params IEnumerable<IShape>`,
  and `Part + Part`, `Part - Part` and `Part & Part` (and `Sketch`'s and `Curve`'s) have their own operators**
  (decision 2769). So an object given keeps who made its faces; a kernel shape still can be given, and brings no
  record. A caller passing a single object or shape needs no change; one passing an `IEnumerable<Shape>` to the
  `params` form calls the generic `Add<T>` instead, unchanged. A caller who wrote `part + (Shape)other` to reach the old
  operator gets the same shape, with what came from `other` unknown to `FacesMadeBy`.
- **Breaking, a behaviour change: `IEnumerable<Location> * part` (and `IEnumerable<Plane> * part`) make copies by one
  pattern step** (decision 2768): `FacesMadeBy` credits their faces to the pattern, each remembering what it copies,
  where they were the original's. The shapes are unchanged. `location * part` still moves it.
- **Breaking: `Fillet`, `Chamfer` and `Draft` take their explicit target as an `IShape`** (decision 2769), so a `Part`
  given keeps who made its faces whatever list of edges or faces is given with it. A caller passing a `Part` or a
  kernel shape needs no change.
- **`Part & IEnumerable<ModelShape>` (and Sketch's and Curve's), and `Curve & IEnumerable<Shape>`**: the forms `+` and
  `-` had. New public API.
- **Breaking: `default(Select)` throws `ArgumentOutOfRangeException`**, and **a behaviour change: `ToSplines` on an
  object drops its record** (decision 2770): it kept a record naming sub-shapes the new geometry doesn't have, so
  `Select.New` called everything new; it now fails with `modeling.no-history`, as for any new geometry.
- **A behaviour change: a sketch's or sheet's 2D `Fillet` and `Chamfer` record the face they edit** (decision 2774):
  `Select.New` on a filleted square gives its four arcs, where it gave all eight edges, and `FacesMadeBy` credits the
  trimmed sides and the face to the rectangle. An operation whose record doesn't account for all it was given is
  unknown to `FacesMadeBy`, never credited with the rest.
- **A tapered `Extrude` is right or fails with a code; it is never a valid solid of the wrong shape** (kernel decisions
  2785 to 2788; Swarf's requests 31 and 32). Past the length at which the profile's outline, moved in or out by the
  taper, changes shape (a side shrinks away, a slot closes, the outline splits or closes up), Kerf returned the sides
  carried straight on, a solid crossing itself, as valid: a 20 × 10 rectangle with its top corners cut off to leave a 2 mm
  top, tapered 45° over 2, gave 149.5634. A draft or loft that came out wrong was returned too: the upper half of a disc of
  radius 10 widening 60° over 5.5 held 2752.842 where its taper holds 2781.635, a Bézier arch closed by a line 20° over 4
  held 1421.579 where 1422.513 is right, and Liberation Sans's D at 1° over 1 was a thousandth out. Each now fails, saying
  why. A side split in two (two edges on one line to the tolerance, 10⁻⁶, as an imported drawing's
  nearly straight corners are) is drafted as one, the profile made again of the merged sides, where its shorter piece shrank away on its own:
  a 20 × 10 rectangle so split, 45° over 3, gave 359.57 and now 366. Other tapers the checks pass are unchanged, to the
  bit.
- **Breaking: a tapered `Extrude` fails with three new codes where it returned a wrong solid or threw** (decisions 2785
  to 2788). New: `ModelingDiagnostics.TaperChangesShape` (`modeling.taper-changes-shape`), carrying how far along the
  extrusion the outline first changes shape as its `bound` (`DiagnosticValue.Bound`), the profile as its shape;
  `ModelingDiagnostics.TaperNotOffset` (`modeling.taper-not-offset`), where the kernel can't offset the outline as far as
  the taper needs (as for Liberation Sans's A, whose counter's offset fails at every distance), the kernel's `modeling.offset-failed` after it;
  and `ModelingDiagnostics.TaperInexact` (`modeling.taper-inexact`), where the solid built doesn't hold the taper's volume,
  giving both, carrying the solid as its shape and as the result's invalid value (`TryGetInvalid`), to look at, not to
  build on. `Operations.Extrude` returns them as a failed `Result`; it threw `InvalidOperationException` ("could not be
  built. The taper may collapse the profile"), which it no longer does. `Solid.ExtrudeTaper` throws them as a
  `ModelingException`, where it threw a plain `InvalidOperationException` for the offset or loft failing, or returned the
  wrong solid. **What a caller does:** read the failed result's code in place of catching `InvalidOperationException`
  around a tapered `Extrude`; where it is `modeling.taper-changes-shape`, a taper shorter than its `bound` (at the same
  angle) may be built; at the bound itself, and past it, it fails; `modeling.taper-not-offset` and `modeling.taper-inexact` are Kerf's limits
  (free-form sides are lofted, and a loft is exact only where each point keeps to its offset), for which a straight
  extrusion builds. A caller that checked a taper's volume itself may lean on these checks: Kerf measures a lofted taper's
  sides against the taper's and says how far they stray (decision 2934), which a volume can't. A taper of lines and
  arcs is checked by arithmetic and its far end, with no offset and no volume (17% to 38% more bytes, the time within
  noise); a lofted one by the area of its far end's offset and its volume (an ellipse, 41%); see decision 2788.
- **A shape's sub-shapes are listed by identity, so none goes missing** (kernel decision 2790): `Edges()`, `Faces()`,
  `Vertices()`, `Wires()`, `Shells()`, `Solids()` and `Entities` listed each sub-shape once by its hash alone, and a
  TShape's hash is 31 bits drawn at random, so two different sub-shapes shared one about once in 2³¹ pairs and one of them
  was quietly left out: a different count from run to run (an imported plate once listed 18 of its 19 edges), and a
  selection, fillet or chamfer that missed an edge. They are now listed once each by `IsSame` (the same TShape at the same
  location), in the same order and with the same orientation as before; a compound of 150,000 edges lists all 150,000.
  Nothing a model is made of follows the hashes either: its faces, edges and vertices come out the same, in the same
  order, whatever hashes are drawn.
- **A mesh's warning says whether the mesh is off or only may be** (kernel decision 2791): `meshing.deflection-exceeded`,
  passed on by the exports, `Tessellate`, `Triangulate` and `TriangulateTree`, has the value `proven`, 1 where a point is
  proven further from the surface than the tolerance and 0 where only the bound couldn't confirm it within.
- **Breaking: a point or shape just inside a solid is no distance from it** (kernel decision 2792): `DistanceTo` and
  the kernel's `Distance` gave a vertex up to 0.001 inside a solid its distance to the boundary (up to 0.00099); it is 0
  now, and shapes overlapping by that little are inner. A distance whose vertex near a solid's boundary couldn't be
  classified raises `measurement.distance-unproven` to `Warnings`.
- **An approximation kept further off than its tolerance is said** (kernel decision 2793): the kernel's operations
  succeed with `geometry.conversion-inexact` (values `largest` and `tolerance`) where the engine keeps an approximation
  past its tolerance with no exact form, and Kerf.Modeling passes it on where it passes on the kernel's warnings. The
  kernel now proves an approximation's distance rather than sampling it (kernel decision 2797): `largest` is a bound
  the result may be off by, and where none can be proved (a projected curve) the warning says so and has no `largest`.
- **A distance in closed form is proved to the model's tolerance** (kernel decision 2795): the kernel's
  `DistanceResult.Allowance`, which `Distance` documents, is 2e-7 for a pin in a hole or two boxes, 1e-7 for a line over
  a plane, and keeps a thousandth of the value only where a search or an iteration proves only that (spline and
  free-form faces, most pairs with a cone, skew circles).
- **A box that falls back is measured from a fine mesh** (the kernel's decision 2798; the owner's ruling of 6 December
  2026). `CheckedBounds()` gives a `ShapeBox` of the new kind `Measured` where the box asked fell back and a fine mesh of
  the faces that fell back keeps to its deflection: a size to within its `Tolerance`, with the note
  `measurement.box-measured` as its `Reason`. Known boxes don't change.
- **Breaking (behaviour): `Bounds()` gives a measured box**, a size to within its tolerance, and raises
  `measurement.box-measured` each time it is asked, where it gave the enclosure or the whole space (±1e100) and raised
  `measurement.box-fallback`; it still does where the box can't be measured. **What a caller does:** one that looked for
  `measurement.box-fallback` after `Bounds()` looks for `measurement.box-measured` too, or asks `CheckedBounds()`.
- **Breaking (behaviour): `Operations.BoundingBox` builds a box only of a size** (the kernel's decision 2800): a known box,
  or a measured one, with `measurement.box-measured` on the result. It refuses a box that is only an enclosure with the
  new failure `modeling.box-not-known` (`ModelingDiagnostics.BoxNotKnown`) where it couldn't be measured: the mesh failed,
  missed its deflection, or couldn't be kept to a hundredth of the face's size (the owner's ruling: a box looser than that
  is no usable size to set a part on the bed or space a pattern by, so "size unknown" is said instead), where it built the enclosure, larger than the
  part by an amount nobody knows (the boxes review's offset across an apex: 2.7 by 2.4 by 2.7); a box not finite is
  refused as before (`modeling.box-not-finite`). **What a caller does:** handle the failure as `modeling.box-not-finite`
  is handled, or give the part a box of its own.
- **`Bounds()` and `CheckedBounds()` can take time, and be cancelled, where a box falls back:** the first read of such a
  shape meshes the faces that fell back (about 0.13 to 0.26 s for a thickened cone's tip; up to seconds for a face whose mesh
  is then refused), kept with the shape so later reads cost nothing; under an ambient cancellation they now throw
  `OperationCanceledException`, which a box read never did. A known box costs what it did.
- **`Operations.BoundingBox` of an object whose box is empty** (it has nothing to bound, as the corpus's
  `bug27063_emptyedge.brep`) throws `ArgumentException`, "… has nothing to bound: its box is empty", the documented misuse,
  where reading the empty box's corner threw `InvalidOperationException`. Each `measurement.box-measured` note on its result
  names its object (`Shapes`).
- `MeshTolerances.For` (and so `Triangulate()` with no tolerances) takes 0.1% of a measured box's diagonal, raising
  `meshing.deflection-estimated` saying it was measured, as it does for an enclosure.
- **An STL is cut, joined and measured as a solid is** (Swarf's request 38; the kernel's decisions 2802 to 2807). A
  shape of mesh-only faces (what `ImportStl` gives) takes part in `Cut`, `Fuse`, `Intersect` and the algebra's
  `Add`, `Subtract` and `Common` (and their operators) as the solid its triangles bound, made by the kernel's
  `TriangleMesh.ToSolid` with its flat triangles merged; one that bounds none fails the operation with the kernel's
  code (`mesh.open`, `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate`, `mesh.self-intersecting`,
  `mesh.limit-exceeded`), and triangles turned round to face out are warned of (`mesh.flipped`, `mesh.inside-out`) in
  the operation's `Result`. New: `Operations.MeshToSolid(IShape, MeshSolidOptions?)`, the solid as a `Part`, to keep.
  **A behaviour change:** a mesh's `Volume` is the volume its triangles enclose (a 10 × 20 × 30 box's STL: 6000), and
  `Center()` its centre, where they were 0 and the face's; a mesh that doesn't close has no volume, and `Volume` throws
  `ModelingException` with `mesh.open` rather than give 0. `Area` is the triangles' whether it closes or not. A compound holding an STL beside parts counts its volume (an open
  one fails). An STL's sketch refuses its own algebra (`Subtract` and the rest throw `ArgumentException` pointing to
  `Operations.MeshToSolid`), as its result would be a sketch holding a solid; the shape's `Cut`, `Fuse` and `Intersect`
  and a part's algebra take it.
- **A mesh anywhere in a shape** (beside a part in a compound, deeper, or split over several faces) counts in `Volume`,
  `Center()` (each kind), `Area` and `Bounds()`, and takes part in every Boolean, the algebra and `Split` as its solid,
  or fails with its own code naming `Operations.MeshToSolid` (the kernel's decision 2808).
- **Two closed STLs side by side act as two solids**, and a mesh's `Distance` and the shape queries take it as its solid
  (the kernel's decision 2809). `ExportStep` of an STL writes its solid, or fails with the mesh's code; `MeshToSolid` of
  several closed meshes gives a compound of their solids.
- **Separate closed outward meshes are separate solids and their volumes sum, overlapping, apart or one inside another,
  as solids in a compound do; inward pieces are cavities of what surrounds or touches them** (the kernel's decisions 2809 and 2810). New: `Operations.MakeMeshSolids`, each mesh's solid with what merging
  did (the kernel's `MeshSolid`), so the figures under the warning's threshold are reachable from here; `MeshToSolid`
  is built on it.
- **An STL's pieces nest as a solid's shells do** (the kernel's decision 2811): within one STL they are one object's
  (overlapping pieces are refused, a piece inside another facing the same way is `mesh.nested`); separate STLs' outward
  pieces are separate solids whose volumes sum; an inward piece is a cavity of the smallest piece holding it.
- **`ImportStep` names the file's units** (Swarf's request 49; the kernel's decisions 2707 and 2815). New:
  `ModelShape.FileUnits`, the length units the STEP file declares, by its names (`""` for one it converts without
  naming), on the root `ImportStep` returns; kept as the object is moved, labelled or coloured, empty on what an
  operation that changes its geometry makes of it, and empty for an object not read from STEP. The reader's unit
  warnings came with the model already (`exchange.unit-missing`, `exchange.units-mixed`), and now
  `exchange.unit-unnamed`.
- **`ImportStl` refuses text it can't read, naming the line, and says the triangles it leaves out** (the kernel's
  decisions 2813 and 2814, Swarf's request 50). **Breaking:** text STL with a vertex line that isn't three numbers (a
  word, `1,5`, a line cut short), or a facet without its lines, fails with `exchange.malformed` and the `line`, where it
  was imported as the triangles before it; warnings: `exchange.triangles-dropped` and `exchange.unterminated`. The face
  is the kernel's `TriangleMesh.ToFace()` of what `Stl.Read` gives, the same face as before.
- **`ImportGltf` gives each part a face of its triangles** (the kernel's decision 2812), where it gave a compound of a
  face per primitive.
- **`ModelShape.FileUnits` is cleared by a mirror**, as by every operation that builds new geometry; moves, turns and
  locations keep it. `ImportStl` past the limits fails with `exchange.limit-exceeded`, as documented (was
  `exchange.malformed`).
- **Fixed, a behaviour change: `Offset` and `Thicken` of a `Cone`, `Sphere` or hemisphere build where they failed** (kernel
  decisions 2817 and 2818). `Cone`, `Sphere` and the like are centred, so moved, and the kernel's offset refused a moved
  pointed cone or sphere (`offset.bad-normals`); `Cone(5, 0, 5)` offset by ±0.3 now gives the exact solid with either join
  (192.6410664 round, 196.4208556 mitred outwards; 81.8580216 inwards), and a pointed cone's side thickened inwards is
  built (its sharp inner tip, 1168.6218053 for `Solid.MakeCone(10, 0, 20)`'s side by −2) up to where its wide end's rim
  reaches the axis, past which it is refused saying the most that fits; part of a cone's side (half, a quarter, a
  rounded taper's corner) is built inwards too, its part of the whole. A part placed by a mirroring placement is offset
  as its mirror image. **What a caller does:** nothing; results that failed now succeed.
- **Fixed: a rounded taper offset whole with the intersection join was a valid solid of the wrong volume** (kernel decision
  2817, amending 2925). The kernel's offset left each round's offset cone running on past the floor, faces crossing,
  a solid 0.4% too big (741.08 for 738.19, a 10 × 10 square widening 10° over 5,
  rounded, offset by 0.3), with nothing said. The kernel now checks such a result for crossing faces, so `Offset` fails with
  `modeling.offset-failed`, saying the solid has rounded corners the kernel's offset can't move. **What a caller does:**
  offset a taper with sharp corners, or shell it with a cap open, which is built exactly.
- **Fixed: an offset of a part with a drill-pointed hole, or of a shell turned round, came out wrong at a cone's apex**
  (kernel decision 2819): the kernel's offset took every cone's face as offset away from its axis, whatever the face's
  normal. Each face is now offset the way its normal points; where that can't be built (a pointed hole grown) the
  offset fails rather than giving the wrong solid. **What a caller does:** nothing.
- **Fixed: a revolved or lofted part coming to a point on its axis (not a cone) was offset the wrong way at its point**
  (kernel decision 2819): a crater whose profile rises from its point and then falls, offset outwards with round joins,
  came out slightly too small, nothing said. It is now read at the point itself; where the kernel's offset can't be built
  there, or the way there can't be told for sure, the offset fails rather than giving the wrong solid. **What a caller
  does:** nothing.
- **Changed: a pointed part that isn't round at its point is refused by `Offset` and `Thicken`** (kernel decision 2819):
  a loft of a point and an ellipse (an elliptic cone), a loft of a point and a circle off its axis, a revolved profile
  with a near-corner or a tip bending more tightly than the offset came out a valid solid of the wrong size, nothing said.
  The kernel's offset now builds across such a point only where it can be made right (an S-shaped dimple in the profile
  narrower than the kernel's 64 samples across it can still be missed, as before), and otherwise fails, saying
  the point isn't round enough for an offset across it (the kernel's `offset.cone-apex`, naming the face); a cone, a revolved part and a loft of coaxial circles build as before. **What a
  caller does:** make the thick part as one part less another, or round or cut off the point first.
- **`Subtract`, `Common` and `Add` of spheres crossing near their poles are right** (kernel decision 2820; OCCT #1766):
  spheres of radius 100, 1e-3 apart, subtracted to a failure, and their common and union were right only to a tolerance
  grown 5000 times, with `boolean.tolerance-grown`. Each is now made with the spheres turned, their poles away from the
  crossing, right to the crescent's closed form, with the warning `boolean.spheres-turned` in the `Result`'s `Warnings`.
  The result's spherical faces have new seams and poles: `Edges()` on them can differ from the inputs' (a hole's circles
  through such a lens came back as half-circles), so a selector counting circles there may see more. A clean that would
  move the boundary of faces on turned or near-coincident spheres is left out, with the note `modeling.not-cleaned`, as the kernel's `Unify`
  now refuses it (kernel decision 2823); other cleans are as before. A result claiming an input lay inside the other, or
  that the inputs barely overlapped, on the strength of a tolerance larger than the inputs' where it's tested, fails
  instead (2822), as does one whose edges' tolerance the Boolean grew past a tenth of its size (2821). Ordinary results are
  unchanged: a part fused with a feature it holds, a ball inscribed in a box, keep their edges and vertices.
- **`Offset` and `Hollow` shell a solid turned from a spline, where they refused it** (kernel decision 2826).
  build123d's tea cup's bowl (a revolved spline, open at its planar top and bottom) shelled 3 inwards failed with
  `result.invalid`, "the thick solid is wrong: it reaches 63.51 past its input's box and more", though the kernel's shell
  was right: the size check read the inner wall's loose box, which reaches twice its radius out on one side. It builds
  now, its volume within 2.4e-8 of Pappus on the wall's section worked out apart from Kerf (the kernel fits the arc
  join's torus as a B-spline, 2e-6 off), and the whole tea cup (its base, every edge rounded and the swept handle) builds
  as one valid solid. Other revolved spline bowls shelled open at the top or at both ends build too; two too thick for
  their bowls are still refused.
- **One way to fail** (batch A1 of the 0.10 API review; kernel decisions 2827 to 2838). An operation whose failure a
  caller should expect returns a `Result<T>` with a code, the shapes concerned and numbers as values; exceptions are for
  misuse (a null, a NaN, a value out of range, the wrong kind of input) and cancellation; a member that can't return a
  `Result` (a constructor, an operator, a property) is a documented shorthand of one that does and throws only
  `ModelingException`, with that result's diagnostics; a query a shape's kind may have no answer to is null. The breaks
  below each say what a caller does.
- **Breaking: `Selector.Apply(Shape)` returns `Result<ShapeList<Shape>>`,** a failure with
  `modeling.selector-not-applicable` (the step as its `step` value, the shapes it couldn't measure) where it threw that as
  a `ModelingException` (decision 2827). Inside, a step's measure throws the layer's own failure, which is caught by its
  type, where five of .NET's exception types were caught to find out. **What a caller does:** read the result
  (`TryGetValue`, `IsFailure`, `Error`) in place of catching; `.Value` throws as any failed result's does.
- **Breaking: queries with no answer for a shape's kind are null, never a throw** (decision 2828). An edge's or wire's
  `Radius` is `double?`, null where the curve isn't a circle (it threw `InvalidOperationException` "Shape could not be
  reduced to a circle"), as a face's already was. `Center(CenterOf)` is `Point3D?`: null for a solid's or a compound's
  `CenterOf.Geometry` (it threw `ArgumentException`) and a shell's but by its `BoundingBox` (it threw
  `NotSupportedException`); a vertex's is its point, whichever is asked (it threw). A face's `Length` and `Width` are
  null for a cylindrical face (they threw `NotImplementedException`), as for other faces that aren't planes. **What a
  caller does:** test for null (`edge.Radius is { } r`), or `.Value` where the kind is known; drop the catches.
- **The centre of mass of a compound of vertices is their mean point** (decision 2828), where `Center()` threw
  `NotSupportedException`.
- **Breaking: sorting or grouping by a measure a shape hasn't throws `ModelingException` with the new
  `modeling.not-measurable`** (`ModelingDiagnostics.NotMeasurable`), naming the shape (decision 2828): `GroupBy`,
  `OrderBy`, `OrderByDescending` by `ShapeKey.Radius` over straight edges, by `ShapeKey.Length` over vertices. They threw
  a plain `InvalidOperationException` "a vertex has no length". **What a caller does:** catch `ModelingException`, or
  filter first (`Where(GeomType.Circle)`).
- **New: `ModelShape.Measure(Dimension?)`, the mass properties as a `Result`** (decision 2828): a part's volume, centre
  and moments, a sketch's area's, a curve's length's, to the precision `Volume` and `Area` use, failing with the
  kernel's `measurement.unconfirmed` where they throw it. `Volume`, `Area` and `Center()` are its shorthands.
- **Breaking: a warning an operation's result carries no longer reaches the `Warnings.Capture()` scopes too** (decision
  2829; Swarf's request 14 follow-up, the review's row 3(a)). A scope collects what no result carries: the shorthands'
  warnings, `Tessellate`'s, and those of an operation that then failed. So a caller reading both the
  result and the scope sees each warning once, where it saw it twice. An operation inside another (a hole's Boolean)
  hands its warnings to the outer result. **What a caller does:** read an operation's warnings from its result; drop
  any de-duplication of the scope against it.
- **Breaking: `ModelingDiagnostics.TryGetInvalid(Exception, out Shape)` is removed** (decision 2830). **What a caller
  does:** `catch (ModelingException e) when (e.TryGetInvalid(out var invalid))`, which is the same.
- **Breaking: `Operations.MakeFace`, `MakeHull`, `FullRound`, `Section` and `Trace` return `Result<Sketch>`** (decision
  2831), so every operation in `Operations` that can fail returns a result (the pure computations `Mirror`, `Scale`,
  `BoundingBox`, `ProjectPoints` and `ProjectWorkplane` return the value). `MakeFace` of curves that don't close fails with the new
  `modeling.loop-not-closed` (`ModelingDiagnostics.LoopNotClosed`), saying where the loop is open and carrying the
  curves, where it threw `ArgumentException` "Face can only be created with closed wires"; `modeling.curves-left-out`
  and `modeling.loop-touches-itself` are failures, where they were thrown. `FullRound` where the geometry takes no full
  round (an edge without a neighbour at each end, an arc that can't end on one) fails with `modeling.no-solution`, where
  it threw `ArgumentException`. A null argument throws `ArgumentNullException` (it was `ArgumentException`). **What a
  caller does:** read the result; `MakeFace(curves).Value` where the curves are known to close.
- **New: `Operations.Hollow(Part, double, OffsetOptions?)`, a hollow part as a `Result`** (decision 2832), the faces in
  `Openings` left open, with no openings a closed hollow solid. `shape.Hollow(…)` is its shorthand, and throws only
  `ModelingException`: where the kernel made no shape it threw a plain `InvalidOperationException` "hollow Error", and
  now `modeling.offset-failed`.
- **Breaking: `Offset3D` leaves the public API** (decision 2832): it is `Operations.Offset` of a part with
  `OffsetOptions.Openings`. **What a caller does:** `Offset(part, thickness, new OffsetOptions { Openings = [..faces] })`.
- **Breaking: `MaxFillet` and `MaxChamfer` return `Result<double>`** (decision 2833): a failure with
  `modeling.fillet-failed` or `modeling.chamfer-failed` where no size that builds was found within the halvings (they
  threw `InvalidOperationException` "Failed to find the max value…"), and with `modeling.foreign-selection` where an edge
  isn't the shape's own (they threw it as a `ModelingException`). New: `Part.FilletSizeLimit(edges)` and
  `Part.ChamferSizeLimit(edges)`, the kernel's limit from the geometry without trying, on a part. **What a caller
  does:** `.Value`, or read the result.
- **Breaking: the importers take an `ImportOptions` and the cancellation token last, and all return
  `Result<ModelShape>`** (decision 2834). New: `ImportOptions` (`Limits`, and `Name`, what STEP's messages call the
  data). `ImportStep(Stream, ImportLimits?, CancellationToken, string name)`, whose token came before the name while
  `ImportStepAsync`'s came after, is `ImportStep(Stream, ImportOptions?, CancellationToken)`; every importer's
  `ImportLimits? limits` is `ImportOptions? options`. `ImportBrep` returns a `Part`, `Sketch` or `Curve` by what was read
  (it returned a `Shape`), and `ImportStl` a `Sketch` of the one face holding the triangles (it returned the `Face`).
  **What a caller does:** pass `new ImportOptions { Limits = …, Name = … }`; take the shape as `read.Value.Shape`, an
  STL's face as `read.Value.SingleFace()`.
- **Breaking: the forms of `Fillet`, `Chamfer` and `Draft` without a target are removed** (decision 2835):
  `Fillet(IEnumerable<Edge>, double)`, `Fillet(IEnumerable<Vertex>, double)`, `Chamfer(IEnumerable<Edge>, …)`,
  `Chamfer(IEnumerable<Vertex>, …)` and `Draft(IEnumerable<Face>, Plane, double)` found the target from where the
  selection was made, which any LINQ step lost, and then threw `ArgumentException`. **What a caller does:** pass the
  part first: `Fillet(part, part.Edges()…, r)`.
- **Breaking: `SkipClean` is removed** (decision 2836), an ambient switch beside each operation's `Clean`. A Boolean
  always cleans (a clean that would spoil or change its result is still left out, with `modeling.not-cleaned`).
  **What a caller does:** where an operation offers it, `Clean = false` in its options.
- **`Face.IsInside` reads the kernel's `IsOnFace` result** (decision 2837): it throws `ModelingException` with
  `modeling.classification-unknown` where the point can't be decided, as before, without catching the kernel's
  `ArithmeticException`.
- **The shorthands' failures are `ModelingException`:** `Triangulate`'s was already (the guide said
  `InvalidOperationException`); `Offset3D`'s and `Hollow`'s "made no shape" were plain `InvalidOperationException`s
  (decision 2832). `MakeHull` of edges along one line (one, or several whose hull runs there and back) fails with
  `modeling.hull-failed`, where it threw `ArgumentException` "Face can only be created with closed wires" or succeeded
  with a face of no area; of edges of next to no size, with `modeling.hull-failed` where it failed with the kernel's
  `engine.null-object`.
- **Breaking: more failures that threw .NET's exceptions are coded** (decisions 2831 and 2839). New:
  `modeling.not-planar`, `modeling.face-failed`, `modeling.extrude-failed`, `modeling.path-not-joined`
  (`ModelingDiagnostics.NotPlanar`, `FaceFailed`, `ExtrudeFailed`, `PathNotJoined`).
  - `MakeFace` of a closed loop that isn't planar fails with `modeling.not-planar`; `Face.Make` throws it as a
    `ModelingException` (it threw `ArgumentException` "wires not planar"), and `modeling.face-failed` where the wires
    bound no single face or don't lie on the surface (it threw `ArgumentException` or `InvalidOperationException`).
    `Face.MakeSurface`, `MakeSurfacePatch`, `MakeHoles` and `SewFaces` throw `modeling.face-failed` too, and
    `MakeSurfacePatch` given no constraints throws `ArgumentException` (misuse; it threw `InvalidOperationException`).
  - `Extrude(…, Until, target)` fails with `modeling.limit-not-reached` where the extrusion misses the target or the
    surface it reaches doesn't cut it (it threw `ArgumentException`), and `modeling.extrude-failed` where it made nothing.
  - `Sweep` along edges that don't join end to end fails with `modeling.path-not-joined` (it threw `ArgumentException`).
  - `Solid.Draft` of a face that isn't a plane, cylinder or cone throws `modeling.draft-failed` as a `ModelingException`.
  - An edge's or face's parameter search that doesn't converge (`ParamAtPoint`, the projection) throws the kernel's
    `numerics.not-converged` as a `ModelingException`; a polyline whose segments don't make one wire,
    `modeling.object-failed`; `ConstrainedLines`' no-solution, `modeling.no-solution`; a 2D offset that collapses,
    `modeling.offset-failed`.
  **What a caller does:** read the result, or catch `ModelingException`.
- **Breaking: more queries with no answer are null** (decision 2839): `Edge.ArcCenter` is `Point3D?` (null for an edge
  that isn't on a circle or ellipse; it threw), a non-planar face's `AxesOfSymmetry` is empty (it threw),
  `ConvexityOf(Edge)` is `Convexity?` (null for an edge on one face only or on more than two; it threw), and a curve's
  `Normal()` is `Vector3D?` (null for a curve not in a plane, a helix; it threw). An empty edge's or wire's `Radius` is
  misuse, `InvalidOperationException`, as its `Center` is. **What a caller does:** test for null.
- **`Vertex & Vertex` is defined** (decision 2839): the vertex where they meet, or nothing; it threw
  `NotSupportedException`.
- **Misuse throws before an operation runs** (decision 2839): `Hollow` (both forms) of a thickness that is zero or not a
  number throws `ArgumentOutOfRangeException`, and of an empty part `InvalidOperationException` (they failed with
  `kernel.invalid-argument` or `modeling.offset-failed`); `Trace` of a width that isn't positive throws
  `ArgumentOutOfRangeException` (zero threw `ArgumentException`, a negative width succeeded). `Part.FilletSizeLimit` and
  `ChamferSizeLimit` of another copy's edges throw `ModelingException` with `modeling.foreign-selection`, as `Fillet`
  fails, rather than the kernel's argument error.
- **Breaking: edges that don't join fail once, in `Wire.Make`, with `modeling.path-not-joined`** (decision 2840), where
  it threw `ArgumentException` "Edges are disconnected": every `Sweep` form and `Offset` of a curve fail with it.
  **What a caller does:** read the result, or catch `ModelingException`.
- **Breaking: `Split` and `Project` return results** (decision 2840). `Split` by a face or shell that doesn't divide an object
  keeps it, or leaves it out, by the side of the face's surface where it lies wholly on one side, as before, with the new
  warning `modeling.not-split` (it was quiet); where the face's surface meets or passes through it (a face too small, or
  beside it on its mid-plane), it fails with `modeling.not-split` (Top gave nothing, Bottom and All the whole object,
  silently). Each solid of a part is judged alone, as a list of them is, and a curved splitter that doesn't divide a solid
  fails, as its surface's sides can't be told reliably (decision 2842). A splitter that divides a solid but leaves every
  piece on one side (a closed one, a sphere's face) fails with `modeling.not-split` too, where `Keep.Bottom` gave nothing
  (older than this branch), and the words name which solid of a part by where it is, "the solid at (30, 0, 0)" (decision 2843).
- **`Hollow` of a part holding loose faces, shells or curves beside its solids fails with `modeling.mixed-dimensions`**,
  and an opening that is no solid's face with `modeling.foreign-selection` (decision 2843), where both were dropped
  without a word. `Project` projects a sketch's or curve's faces and
  edges (it passed over them) and fails with the new `modeling.nothing-projected` where nothing projects from what was
  given (a part's solids, or edges alone), where it gave an empty assembly or curve. **What a caller does:** `.Value`, or
  read the result; project a part's faces.
- **`MaxFillet`/`MaxChamfer` of no edges throw `ArgumentException`** (it was the kernel's internal argument exception),
  **a closed `Hollow` of a part (an object holding one solid) is built** (it failed with `result.invalid` "from a solid it
  made a Shell", where the bare solid worked; older than this branch), **`Hollow` too thick for a convex round face fails with the kernel's `offset.too-large`**, naming the face, its radius
  (the most that fits) as its `limit` value (it said the kernel made no shape, or only that it couldn't be built), and **`Thicken` of zero or not a number throws `ArgumentOutOfRangeException`**
  (it failed with `kernel.invalid-argument`) (decision 2840).
- **`Selector.For` passes over a selector it found that then doesn't apply** (decision 2827), where it threw: it gives
  the others.
- **The API record prints generic constraints, tuple element names and a type parameter's `?` exactly** (decision 2838):
  `Result<T>.Value` is `T`, not `T?`; `IsInside<TSelf>(…) where TSelf : IShape3D`; `(double Major, double Minor)? Radii`.
  No API changed with it.
- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (the kernel's
  decision 2844): .NET 10.0.11's on-stack replacement on arm64 can quietly miscompile a method part way through a long
  loop. A library can't set it for its callers; the kernel's CHANGELOG and README say why, what it costs and how to
  reproduce the fault (`kernel/tools/jit-osr-repro`). Kerf.Modeling's tests now set it.
- **`Faces(Select.Last)` and the other `Select.Last` and `Select.New` selections, asked of one object from several threads
  at once, no longer throw a `NullReferenceException` now and then** (Swarf's report of 4 December 2026; decision 2858).
  A record worked out what it needed when first asked and kept it in a way another thread could read half written. Now
  each thread gets the answer it would get alone. Nothing else changes.
- **Breaking: `Edge.Trim` refuses a piece of a periodic curve too short to resolve** (kernel decision 2859). A piece of
  a circle, ellipse or periodic spline spanning less than 1e-9 of its parameter came back as the whole curve (span 6.28
  for 5e-10 of a circle, at any radius), and `Trim(0.3, 0.3)` was the whole circle too. Both now fail with
  `construction.piece-too-short`, saying how much the piece spans; `Edge.MakeCircle` with angles that close does too. A
  piece just short of the whole turn is that piece, as before.
- **`Wire.Trim` keeps a short piece of a long edge** (decision 2859): it left out a piece shorter than 1e-6 of the edge's
  length, so on a wire of two lines 1e5 long a trim ending 1e-3 into the second ended 1e-3 short. It now leaves out only
  a piece shorter than the tolerance, 1e-6.
- **`Operations.FullRound` keeps a leftover piece down to the kernel's own limit** (decisions 2749 and 2859): it refused
  a neighbour's piece beyond the round spanning less than 2e-9 of its curve's parameter, and now refuses only one spanning
  less than 1e-9, the edge builder's limit, so a stub 1.1e-6 long on sides of radius 1e3 is kept, where it was refused.
  Its check that the arc meets each neighbour with one tangent now also checks the way the arc leaves it, which a cusp
  passed. Its check that the round stays within the face is made on the face's boundary, not by a boolean, which at
  sides of radius 1e5 and 1e6 took a sound round for one reaching outside; and the limit applies to periodic neighbours
  only, as the kernel's does.
- **Breaking: a loft is checked, and one that's wrong fails** (kernel decisions 2862 and 2863). `Solid.MakeLoft`,
  `Shell.MakeLoft` and `Operations.Loft` passed the kernel `CheckResult = false`, so a closed loft of three squares that
  folded back on itself came back valid with a third of its volume, and a loft from a square with two corners raised
  1 mm came back invalid, without a word. Now a loft that folds fails with `construction.loft-folds`, carrying it; a
  solid whose first or last section doesn't lie in one plane fails with `modeling.not-planar`, naming the section, as
  `Face.Make` refuses such a wire (a shell from it is built: it has no caps); and `Solid.MakeLoft` or `Shell.MakeLoft`
  of a loft that isn't valid otherwise fails with `result.invalid`, carrying it, where it returned it. `Operations.Loft`
  still recovers an invalid loft by capping it from the sections, and checks what it makes. **What a caller does:** catch
  `ModelingException` (or read the failed `Result`) and its code, where it took the solid; a section that isn't planar
  belongs between two that are, or in a shell. Ordinary lofts are the same; `Solid.MakeLoft` takes 1.1 to 1.75 times as
  long. A tapered `Extrude` whose loft folds is refused with `modeling.taper-inexact`, as one too far from its taper is,
  saying it folds (decision 2865).
- **Breaking: an offset in the plane that is near its distance, not exact, warns** (kernel decision 2861): `Offset2D` raises the
  kernel's `offset.approximate` to `Warnings`, and `Operations.Offset` carries it in its result, where a polyline stood in
  for an edge bending tighter than the distance (text offset outwards, an ellipse inwards), with the furthest the offset
  is from its distance as the value `largest`. A tapered `Extrude` checked against such offsets of its outline says so,
  once, with the same code.
- **Breaking: a mesh off its surface by more than its tolerance warns, whatever the surface** (kernel decisions 2860, 2868, 2869): the exports,
  `Tessellate`, `Triangulate` and `TriangulateTree` pass on `meshing.deflection-exceeded` for any face, where only spheres'
  and tori's were measured, with `largest`, `measured` and `tolerance` as its values. A caller that showed no warning
  from these meets it now, on faces of any kind. A B-spline extrusion meshed at 0.001 mm is
  0.0107 mm off and now says so.
- **Breaking: sweeps are checked, a shell's too** (kernel decision 2866): `Solid.Sweep` (solid or not), `Shell.Sweep`
  and `Operations.Sweep` fail with `construction.sweep-folds` where the sweep folds or crosses itself (a circle of radius
  4.5 round a bend of radius 3), where a shell sweep wasn't checked at all and a solid's fold passed as valid.
- **Breaking: `Solid.SweepMulti` with `makeSolid: false` throws `ArgumentException`, and the new `Shell.SweepMulti` makes
  that shell** (it threw `InvalidCastException`, casting the shell to a solid). **What a caller does:** call
  `Shell.SweepMulti(profiles, path, isFrenet, binormal)`.
- **Breaking: `Face.Chamfer2D` and `Wire.Chamfer2D` refuse a chamfer longer than its edge** with `fillet.too-large` (kernel
  decision 2867), where a valid face of the wrong shape came back.
- **`Operations.Offset` of a face whose outline's offset comes out open fails with `modeling.offset-failed`**, where it
  threw `ArgumentException` out of an operation that returns a result (Liberation Sans's S offset by 0.7).
- **A loft whose end section is warped by less than its edges' tolerance (1e-7 to 5e-7) fails with `modeling.not-planar`**,
  where it failed with `result.invalid`.
- **Fixed: a 2D fillet's failure named the corner "VERTEX REVERSED"** (kernel decision 2881). `Operations.Fillet` with
  vertices, `Face.Fillet2D` and `Wire.Fillet2D` wrote a vertex into their messages as its own text, OCCT's shape type and
  orientation ("The corner at VERTEX REVERSED can't be filleted with a radius of 6."). They now name it by its point, in
  the object's own place, and say why: "The corner at (5, -5, 0) can't be filleted with a radius of 6: no arc of that
  radius touches both of its edges within their lengths, so the radius is too large for them…". The messages of a wire
  that isn't planar, a vertex not on the wire, `Plane.ShiftOrigin(Vertex)` off the plane and `new Axis(Edge)` of a
  degenerate edge, which did the same, are reworded too.
- **Breaking: `Wire.Fillet2D` at an open wire's end fails with `modeling.fillet-failed`** (kernel decision 2881), saying
  it is an end and not a corner, where it threw `ArgumentException` ("Vertex must connect exactly two edges"); so does a
  vertex the wire runs through more than once. `Operations.Fillet` skips an open wire's ends, as before.
  **What a caller does:** catch `ModelingException`, not `ArgumentException`, if it fillets an open wire's ends itself.
- **Fixed: a 2D fillet given a closed edge's seam failed** (kernel decision 2884). A circle's, a whole ellipse's or a
  closed spline's one vertex was refused (an `ArgumentException`, "Vertex must connect exactly two edges"), so `Operations.Fillet` of a sketch with a round hole, given all its vertices, failed as a
  whole. A seam the edge runs smoothly through is no corner and is left as it is; the sketch has its corners rounded and
  the hole unchanged. A closed edge that turns a corner at its seam fails with `modeling.fillet-failed`, saying the
  fillet needs two edges there.
- **A 2D fillet's radius too small to build says what builds** (kernel decision 2884): it failed with
  `construction.disconnected-wire`, blaming the wire. It now fails with `modeling.fillet-failed`, saying why and naming a
  radius shown to build at that corner ("A radius of 2E-06 was shown to build there."), or that no larger radius tried
  built. The message of a fillet that would leave a closed wire open no longer says a smaller radius may build: at every
  corner of a 10 square 4.9999999 and 5.0000001 both give it, and 5 builds; it now names a larger radius shown to build
  there where one is found.
- **A 2D fillet that all but uses an edge up says so** (kernel decision 2884, round 4): 9.9999995 at a 10 square's corner
  built a wire with two edges 5e-7 long, under the tolerance; a 10 by 2 rectangle's right corners at 0.9999999 were
  said to be "so small". Each edge the fillet trims is now measured, and a radius that would leave a piece shorter than
  the tolerance, or bring an end of its arc within it of another vertex, fails with `modeling.fillet-failed` naming the
  edge; a radius is called too small only where a larger one was shown to build.
- **A 2D fillet past an edge's end says it overruns it** (kernel decision 2884, round 5): 10.0000001 at a 10 square's
  corner was said to fall "1E-07 from the vertex … all but used up"; it now says its arc would end past the edge's far
  end, by how much. The amounts in these messages are printed to six figures.
- **A 2D fillet's overrun of a curved edge is measured along it** (kernel decision 2884, round 6), with the kernel's
  `Edge.LengthAlong`, not the straight line, which on an arc falls short and past half a turn isn't monotone.
- **A 2D fillet whose kernel step fails says so plainly** (kernel decision 2884, round 7): `modeling.fillet-failed`,
  naming the corner, in place of the kernel engine's own words.
- **A fault in a kernel step of a 2D fillet reaches the caller** (kernel decision 2884, round 8): the fault's diagnostics
  follow `modeling.fillet-failed` in the failure, which says it was a fault in the kernel, where they were only the
  inner exception.
- **A fault met while a 2D fillet tries a larger radius is reported as that** (kernel decision 2884, round 9): the asked
  radius's own failure first, then a notice of the radius being tried, then the fault's details.
- **The notice of a fault met while a 2D fillet tries a larger radius has its own code, `modeling.fillet-interrupted`**
  (`ModelingDiagnostics.FilletInterrupted`, kernel decision 2884, round 10); a bug is classified by the kernel's one list,
  which takes an argument out of range as one too.
- **`ImportStep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 2885 to
  2892, Swarf's request 70): `ImportLimits.MaxNodes` now bounds a STEP file's nodes (each shared assembly or part
  counted at every place it is placed, before any is built), and the new `ImportLimits.MaxExpandedShapes`, 2,000,000 by
  default, the sub-shapes copied to give a mapped item a scale; past either, `exchange.limit-exceeded`. A file of a few
  kilobytes that places a shared assembly in a shared assembly many deep is refused in a quarter of a second, where it
  took seconds to minutes and gigabytes, and one past the kernel's own guards on a shape is refused whole, where it
  gave "Nothing was read or written" or a near-empty model. A file past a limit is said to be past the import's limits,
  naming the limit as `ImportLimits` has it ("Could not import STEP data: it is past the import's limits. … more than
  the limit of 1000000 (ImportLimits.MaxNodes)…"), where it said "it isn't readable STEP data" and named the kernel's
  `ReadLimits`. **Breaking:** `ImportLimits`' constructor gains a sixth parameter, `MaxExpandedShapes`, with its
  default: source that calls it compiles unchanged and gets the default, and a program built against the old
  constructor is built again (binary); a deconstruction of `ImportLimits` (`var (bytes, entities, depth, triangles,
  nodes) = limits`) no longer compiles, as `Deconstruct` gains the sixth too: add it (source).
  `ImportLimits.MaxNodes` now refuses a STEP file of more than a million nodes, which was read: a caller reading larger
  assemblies raises it. Damaged STEP data no longer throws from `ImportStep`: a damaged colour, name or property is
  left out and named in `exchange.entity-skipped`.
- **An `Offset` or shell that left out a face's offset fails, where it was a quiet success** (the kernel's new
  `offset.face-left-out`; decision 2901). **Behaviour changes:** `Offset(new Box(40, 30, 20) - new Pos(0, 0, -4) *
  new Rotation(0, 90, 0) * new Cylinder(1.5, 60), -9)` gave a 22 × 12 × 2 box of 528, the hole left out, where nothing is
  left past about −7.88; it now fails with `offset.face-left-out`, naming the hole's face. The same at −7.9 and −8, and
  with `Kind.Intersection` at −8 and −9 (5460.69 and 7091.93, a repair of an invalid result, which is now checked too:
  a repair that is valid but left a face out fails with this first, where it failed with the unrepaired result's
  `result.invalid`). A plate 100 × 20 × 5 with 50 fins 1 thick shrunk by 2.6 (48 slivers, 88.3), a box with a pocket
  shrunk by 9 (the bare shrunk box, 528) and a box with a boss shrunk by 5.1 (a lens of 32.86 where about 1.7 is right)
  now fail too, `offset.faces-meet` first where two flat faces have met. `Hollow` throws the failure as a
  `ModelingException`, as for `offset.faces-meet`. A plate 60 × 40 × 5 with four holes of 3.2 near its corners, offset
  by −2 with `Kind.Intersection`, gave one corner sliver of 0.44 where 1866.1 in five solids is right, and now fails the
  same way. Results the check passes are unchanged. Where nothing could be checked (a distance no more than about 120
  times the faces' tolerance) an `Offset`, shell or thickening succeeds with the kernel's warning `offset.unverified`,
  raised in the warnings scope; `Solid.Thicken` (and so `Operations.Thicken`) now raises the kernel's warnings too.
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 2902): the L of an arm 2 high and
  a block 20 high, offset by −11, names the block's faces with a `bound` of 10, where it named the arm's.
- **`WarningScope.Diagnostics`: the warnings a `Warnings.Capture()` scope collects, as diagnostics with their codes and
  shapes** (Swarf's request 14; decision 2906). New public API, beside `Messages`, which keeps the words. Every
  warning now has a code: the new `modeling.not-cleaned` (`ModelingDiagnostics.NotCleaned`) for a result kept
  uncleaned, which had none, and the kernel's `construction.non-manifold-wire` for a wire that branches. Which
  warnings an operation's result carries is unchanged, but **a behaviour change:** those it carries now keep their
  shapes, which they lost. Such a warning reaches the scopes open round the operation too, so a caller reading both
  sees it twice: read the result's for the operation's own, the scope's for those no result carries.
- **Failures say their numbers and shapes, not only in words** (decisions 2905 and 2907). The kernel's
  `fillet.too-large` after `modeling.fillet-failed` carries the most that fits as its `limit` value
  (`DiagnosticValue.Limit`): `Fillet(box, box.Edges(), 20)` on a box 40 × 30 × 20 gives 10. **A behaviour change:**
  `modeling.fillet-failed` itself now names the edges at fault in its `Shapes` (the faulty contours' edges the kernel
  names), where it named none. Where the kernel names none, `Shapes` stays empty, which means not known which, not
  "none at fault": `Shapes` holds only what Kerf named, never every edge given in its place.
- **A shell too thick for the solid fails with the kernel's new `offset.faces-meet`** (decision 2908). **A behaviour
  change:** `Offset` by −16 of a box 20 tall with its top open failed with `result.invalid`, "its volume is 24000 from
  24000. The offset failed; another kind of join may work."; it now fails with `offset.faces-meet`, naming the two
  sides 30 apart and carrying 15 as its `bound` (no more can fit; less may still fail, as 14.99 does). Closed, it
  failed with `modeling.offset-failed` ("it made no shape"), and now fails with `offset.faces-meet` too, the top and
  bottom meeting at 10, carried as its `limit` (9.999 builds). `Hollow` throws it as a
  `ModelingException`, where it threw one with `result.invalid` (openings) or a plain `InvalidOperationException`
  (none).
- **Throws that are now failed results** (decisions 2909 and 2910). **Behaviour changes:** `Draft` of a face that
  isn't a plane, cylinder or cone threw `ArgumentException` "Draft not supported on face(s) with geometry: SPHERE"; it
  now fails with `modeling.draft-failed`, "The face to draft is a Sphere: a draft takes planes, cylinders and cones
  only.", naming the faces. `Loft` through sections with different numbers of holes threw `ArgumentException` "All
  sections must have the same number of inner wires"; it now fails with `construction.loft-sections-differ`
  (`Kerf.Construction.Sweeps.LoftSectionsDiffer`), saying how many holes each section has and carrying their faces.
- **A `Selector` step that doesn't suit its shapes throws `ModelingException` with the new
  `modeling.selector-not-applicable` (`ModelingDiagnostics.SelectorNotApplicable`)** (decision 2911). **A behaviour
  change:** `Selector.Apply` with `GroupBy(ShapeKey.Radius)` over straight edges threw a plain
  `InvalidOperationException` "Shape could not be reduced to a circle"; it now throws `ModelingException` (still an
  `InvalidOperationException`) whose error names the step, in words and as its `step` value (`DiagnosticValue.Step`,
  a whole number from 0), and carries the shapes it couldn't measure each alone; where it fails only on them
  together, it says so and names none.
- **Vertices from another copy of a sketch or curve, and `Hollow`'s, `MaxFillet`'s and `MaxChamfer`'s selections from
  another copy, fail with `modeling.foreign-selection`** (decision 2912). **Behaviour changes:** a 2D fillet or
  chamfer of another copy's vertices was a success that left the corners unchanged without a word; it now fails. A 1D
  fillet found corners by position, so one of an equal copy's vertices worked and now fails; a moved copy's threw
  `ArgumentException`, and a 1D chamfer `InvalidOperationException` "Sequence contains no elements", and both now
  fail. A sheet's fillet or chamfer threw `ArgumentException`, and now fails. `Hollow`, `MaxFillet` and `MaxChamfer`
  threw the kernel's `ArgumentException`, and now throw `ModelingException`.
- **Breaking: a multi-section sweep passes through each of its sections, and doesn't depend on how its path is
  parametrised** (kernel decision 2917). `Sweep` with `SweepOptions.Multisection` (and `Solid.SweepMulti`,
  `Shell.SweepMulti`) along a spline or any path whose parameter isn't proportional to its length missed the sections
  between the first and the last, with no warning: build123d's handle by 2.2e-3, 22 times the sweep's tolerance. It now
  blends between the sections by length along the path and passes within the tolerance of each; its geometry and
  volume change, two-section sweeps along such paths too (the handle's from 94.7809 to 94.9431). Guided sweeps (a
  `SweepOptions.Binormal` edge or wire) change too. Sweeps along lines and arcs, and single-section sweeps, are unchanged. A multi-section sweep that still passes further from a section than
  its tolerance, or that couldn't be measured against them, warns `modeling.sweep-warning`, carrying the kernel's
  `construction.sweep-misses-section` message and its values `largest`, `tolerance` and `section`.
- **A tapered extrusion is shelled exactly, with no 3D offset** (kernel decisions 2918 to 2920). `Operations.Offset`
  with `Openings` and `Operations.Hollow` (and `Hollow` on a shape) recognise a solid that is a taper along its profile's
  normal, from its geometry alone, wherever it has been moved: two parallel planar caps, every other face a side of the
  one slope, and the taper rebuilt from its near cap lying on its faces within 1e-7 mm, face for face. Its shell's other
  side is the taper's own sides moved by the thickness, which are the taper itself carried on past its ends and moved
  along the extrusion by t / sin α, so the walls are built exactly as the taper's sides are (planes and cones exactly, a
  free-form side ruled to its offset within 1e-7 mm), the floor and roof are planes, and nothing is fitted that the taper
  doesn't fit. Both joins inwards, and the intersection join outwards; the caps may be left open, one or both. The arc
  join rounds a corner concave for the solid with a cylinder of the shell's thickness about the taper's corner edge (the
  exact offset of that edge), where two lines meet there. **Behaviour changes:** decision 2932's two exceptions now
  build: the Bézier arch (0, 0), (10, 20), (30, 20), (40, 0) tapered 20° over 4 and shelled inwards with the
  intersection join (`modeling.offset-failed` before), and the line meeting an arc at 1e-3 rad shelled 0.5 inwards at
  ±5° with either join (`result.invalid` before at 5° with the arc join and at −5° with both), each holding its
  hand-worked volume within 1e-9; the intersection join at 5°, which the kernel built, held 180.59408 where the shell
  holds 180.59661. A solid that is a taper made otherwise is recognised too: the loft of two circles in build123d's
  `test_offset_failure` (a cone's frustum), whose shell the kernel failed and the ported test expected to fail, is
  shelled, within 1e-6 of the exact frustum less its inside. Any other solid, a taper slanted, a side face left open,
  an outward shell with the arc join, or a concave corner the arc join would round about a curved edge, is shelled by
  the kernel's offset as before. **Cost:** more bytes than the kernel's shell (1.6 to 11 times, decision 2921), and
  from a twentieth of the time on free-form sides to some tens of milliseconds more on planar ones.
- **A shell whose other side would cross itself is refused as the taper is**: `modeling.taper-changes-shape` or
  `modeling.taper-corner-unmet`, its words the shell's, with the most thickness that keeps its shape as its
  `DiagnosticValue.Limit` (a hole whose wall, moved by the thickness, meets the outline's is such a change). A shell too
  thick for the taper (its floor and roof meeting, or its walls filling it) fails with the kernel's `offset.too-large`,
  its `bound` the thickness no shell reaches where that is known.
- **A taper whose hole meets its outer outline, or another hole, part way along is warned** (kernel decision 2937,
  amended). It is built as before, as the outer outline's taper less the holes', and now carries the warning
  `modeling.taper-changes-shape` (a warning, not an error), its `bound` the length at which they meet and its words which
  hole meets what. **Behaviour changes:** such a taper was silent; Liberation Sans's O and D taper about 12% and 6% more
  bytes, as their holes' sides are intersected with their outlines'.
- **Every shell the kernel's 3D offset makes is checked** (kernel decision 2922): `Operations.Hollow`, `Hollow` and
  `Operations.Offset` with `Openings` refuse a shell that comes out in more pieces than its input, or whose new faces
  stray from the thickness by more than the tolerance at points inside them (measured by Kerf's proved distances), with
  `modeling.offset-failed` and the values `largest` and `thickness`. The check samples, so a shell it passes isn't proved
  right. **Behaviour changes:** shells the kernel built wrong are now refused: of the 109 kernel-built shells of the K3f sweep, Liberation Sans's h with the arc join (two solids). **Cost:** an ordinary shell
  allocates more: a box 4.8 → 7.4 MB, a filleted box 17 → 44 MB, a cylinder 1.0 → 3.3 MB. With the intersection join a
  point by a corner counts only nearer than the thickness, as the faces' offsets carried on to meet lie further.
- **A tapered extrusion's exact shell keeps its record** (kernel decision 2918, amended): `Select.New` gives the inside's
  walls and floor, `FacesMadeBy` the taper's kept walls and caps; the rim is the opening's own inwards and the shell's
  outwards. `Operations.Hollow` keeps one too where its shell is exact. A taper so slight that its shell would carry it on
  past ten thousand times its size is shelled by the kernel's offset, as a prism.
- **New: rounded corners for tapers, `TaperCorners.Rounded`** (`ExtrudeOptions.TaperCorners`, with
  `ExtrudeOptions.RoundedCorners` to name the vertices to round; `corners:` and `roundedAt:` on `Solid.ExtrudeTaper`;
  kernel decision 2923). The section is then the outline's true offset: each corner the taper opens out (a convex corner
  widening, a concave one narrowing) is rounded about the face's vertex at the distance moved, its round a cone from the
  vertex at the taper's angle, tangent to both its sides whatever their curves; a corner the taper closes stays sharp.
  No side is carried on past its end at a rounded corner, so such a corner never fails `modeling.taper-corner-unmet`:
  Liberation Sans's y and 4 at 0.5° to 2°, the p at 0.5°, the B drawn in, the & widened and a spike's tip widened, all
  refused with sharp corners, are built rounded, their sides within 1e-7 mm of the true offset and their volumes within
  1e-8 of Green's theorem on it. The p at 1° and 2° is refused `modeling.taper-changes-shape` where a tight curve of it
  folds (0.618 along at 1°). Each round is made from its vertex, in the record. A rounded taper is never drafted or
  lofted: where its sides can't be ruled, it fails with `modeling.taper-not-offset`. A corner is kept sharp only where
  its sharp corner lies within 1e-7 mm of its round at the far end; past that it is rounded, and where the round would be
  too small to be an edge (a spike's tip widened by a few millionths of a degree) the taper fails `taper-not-offset`,
  saying so. A rounded taper is followed in closed form where its wires are of lines and arcs, and shelled exactly, as any
  taper is, with a cap left open; offset whole, or shelled outwards with the arc join, it is the kernel's offset's, which
  can't move a cone at its apex.
  Sharp corners stay the default, and a taper that doesn't ask for rounded corners is built exactly as before.
- **`modeling.taper-corner-unmet`'s words suggest rounded corners** ("with rounded corners
  (ExtrudeOptions.TaperCorners = TaperCorners.Rounded), the true offset, the corner is rounded about its vertex as it
  opens and may be tapered"), where they said "drawn with the corner rounded".
- **Breaking: `Solid.ExtrudeTaper` takes two more optional parameters, `corners` and `roundedAt`.** Source that calls it
  builds as before; a caller compiled against the old signature is rebuilt.
- **An offset of a whole solid with a cone's apex among its points is checked, and its failure says why** (kernel decision
  2925, amended): the kernel's 3D offset can't move a cone at its apex with either join (a `MakeCone(5, 0, 5)`, or a
  rounded taper's rounds), and where it fails `Offset` and `Hollow` now say so rather than that another join may work;
  where it builds, its faces are checked at the thickness as a shell's are (decision 2922), and refused
  `modeling.offset-failed` where they aren't. **Behaviour change:** such an offset that was returned unchecked may now be
  refused; no other solid's offset changes.
- **A tapered `Extrude` that isn't drafted has its sides ruled exactly, each edge's to its own offset at the far end,
  where it lofted them** (kernel decisions 2927 to 2930). A line's side is a plane, an arc's a cone (along a slanted
  extrusion an oblique cone), a free-form edge's a ruled surface to its offset approximated within 1e-7 mm; corners are
  trimmed where the offsets cross at each height, and the faces share their edges, with no sewing. Of the K3c review's
  sweep of 431 tapers, the 129 built with `modeling.taper-approximate` and the 23 refused as `modeling.taper-inexact`
  (Liberation Sans's t, f and P, the half disc widening 60° over 5 to 6, the P and D widening) are now built clean,
  within 7e-8 mm of the taper's sides; the drafted tapers and the refusals before any side is built are unchanged.
  - A free-form edge makes one side face, whatever its spans.
  - The loft is kept as the fallback where a wire can't be ruled: its warning or refusal says why ("its sides couldn't
    be ruled exactly, as a free-form side would have to be carried on past its end at a corner …"). A free-form side
    isn't carried on past its end (decision 2928).
  - The record is kept: `Select.New`, `Select.Last` and "made by" answer for a ruled taper as for a drafted one, each
    side generated by its profile edge, each corner's edge by its vertex, the far cap by the profile (decision 2930). A
    taper with any wire lofted keeps none, as before.
  - A wire with no corners has its volume and far end by Steiner's formula wherever its offset doesn't fold (decision
    2929), not the kernel's offset, which can be 2e-6 of the area off.
  - The words name a ruled solid as such, not a loft; "a loft only approaches the taper's sides" is said only of one.

  **Behaviour changes, each an approximate or refused taper that is now right:** the volumes of the tapers above are the
  taper's (the Bézier arch at 20° over 4 1422.513 where its loft held 1421.579; the half disc 2781.636 where its loft held
  2752.842 and was refused). Over the sweep they allocate 11% less than their lofts did; the half disc, refused before, costs 82% more bytes and about 3.4 times the time (about 50 ms). **What a caller does:**
  nothing; `modeling.taper-approximate` and `modeling.taper-inexact` remain for the loft's fallback and the caller's
  `TaperDeviationLimit`.
- **A ruled taper shells, fillets, cuts and exports where its loft did** (kernel decision 2932, from the K3d review): a
  wire of one closed edge is ruled in two halves, so no face meets itself at a seam the kernel's offset can't shell, and
  an arc's oblique cone is smooth as a B-spline. A wire whose loft fallback fails too says why it was lofted before the
  loft's own failure. The referee works out a section with corners on its own (decision 2931), so a right ruled taper is
  no longer refused where the kernel's offset misplaces a corner (a crescent's horn, slanted).
- **New: the value `face` on `modeling.taper-approximate` and `modeling.taper-inexact` from `Extrude`**: the 0-based
  index of the face concerned among those extruded, in order, beside `wire` (kernel decision 2933). A caller tapering
  several faces at once knows whose a warning or refusal is without tapering each alone.
- **A tapered `Extrude` with lofted sides is judged by its sides, not its volume: built within the tolerance, built with a
  warning within a limit, refused past it** (kernel decision 2934; the default limit and the volume's bound are for the
  owner's ruling). The check added with `modeling.taper-inexact` compared each lofted wire's volume with its taper's. It
  refused tapers that were right (Liberation Sans's O, o and 0 at 1° over 1; a smooth closed spline at 5° and ±10° over
  4), and a volume can't see a loft whose errors either side of the taper cancel (Liberation Sans's c strays 1e-4 with
  its volume right). Each loft's sides are now measured against the taper's:
  - within Kerf.Modeling's tolerance (10⁻⁶ mm), it is built;
  - past it, within the new `ExtrudeOptions.TaperDeviationLimit` (`DefaultTaperDeviationLimit`, 0.05 mm), it is built
    with the warning `modeling.taper-approximate`, whose values `largest`, `mean`, `tolerance`, `limit`, `volume-error`
    and `wire` say how far it strays, and in which loft (the O 2.2e-5 mm, the D 2.1e-3, a Bézier arch at 20° over 4
    0.02);
  - past the limit, with its volume more than 0.1% off, or where it can't be measured, it fails with
    `modeling.taper-inexact`, now carrying `largest` and `mean` too (Liberation Sans's t, f and P, about 0.5 mm off; the
    half disc of radius 10 widening 60° over 5.5, 0.43 mm off and 1% short).

  The words give the distance in millimetres and against the tolerance, the volume's error, and why the profile was
  lofted, with advice that holds for the case. `Solid.ExtrudeTaper` takes the limit as `deviationLimit`.
  **Breaking: what a caller does:**
  - Tapers it saw refused as inexact (the D, the arch, the stretched spline) are now built with the warning: read
    `Result.Diagnostics` for `modeling.taper-approximate`, and set `TaperDeviationLimit` to the most it accepts.
  - `Operations.Extrude` now carries the warnings of the steps it took on its result, where they went to the open
    `Warnings.Capture` scopes.
  - `Solid.ExtrudeTaper` has a new optional parameter, so a caller compiled against it is rebuilt.
- **A tapered profile with holes that fails as `modeling.taper-inexact` carries the whole solid tried, not a hole's loft**
  (kernel decision 2935). The failure's shape and invalid value (`TryGetInvalid`) is the outer outline's loft cut by its
  holes'. Its message gives the profile's volumes where they are the whole solid's, then names the loft refused with that
  loft's own figures. Where they aren't (a hole reaching through the wall), or the whole can't be made (then that loft is
  carried alone), the figures are the loft's, and the error's value `wire` says which. The error carries its figures as
  `volume` and `expected`. Why the whole couldn't be made follows as its own diagnostics, with their codes.
  **What a caller does:** read the carried solid as the profile's, and the figures as the loft's where `wire` is present.
- **A tapered `Extrude` no longer needs the kernel's offset of the outline, so the tapers it refused as
  `modeling.taper-not-offset` are built right or refused truly** (kernel decisions 2936 and 2937). The outline of a wire
  with free-form sides is now followed exactly from the profile to the far end: where it changes shape, its area at each
  distance, the taper's volume and its far end are all worked out from each edge's exact offset and each corner's exact
  crossing. And a side that a sharp corner needs carried on past its end is carried on along its end's osculating circle
  (rule C): a line along itself, an arc round its circle, a free-form curve round its circle of curvature there, so a
  circle stored as a rational or a cubic Bézier tapers as the exact circle does (the cubic within its own fit) and a
  nearly tangent corner's run-on shrinks to nothing with its angle. A free-form side carried on wasn't ruled before, and
  the loft it fell back on needed the kernel's offset, which failed at every distance on most letters. Of the K3c
  review's sweep, the 163 such refusals are now built clean (142: Liberation Sans's A, B, S, a, e, s, 2, 3, 8 and most
  other letters at 1° over 1, their sides within 1e-7 mm of the taper's), refused as `modeling.taper-changes-shape` with
  a true bound (10), or refused as the new `modeling.taper-corner-unmet` (11: the p, y and 4, below). Seven random
  straight polygons the K3 review found refused at 30° are built to the review's own volumes. A rational free-form side
  is ruled within 1e-7 mm of its taper (a quarter disc stored as a rational Bézier drawn in 20° over 4 was lofted 0.19%
  short and refused `modeling.taper-inexact`). `modeling.taper-not-offset` now means only that Kerf couldn't follow the
  outline, or that a wire it couldn't rule has a loft fallback whose far wire the kernel couldn't offset.
- **A free-form side's offset folds where a convex stretch is drawn in past its radius of curvature, and is said there;
  one moved out doesn't fold** (decision 2938). The fold guard had the sign the other way round, so the blob slanted
  (−2, 3, 4) widening 15° was lofted and warned 7.9e-3 mm off for a fold it hasn't. **Behaviour changes:** that blob, and
  it widening 17° to 30°, are ruled clean; the blob narrowing 15° over 6 fails `modeling.taper-changes-shape` 4.50492
  along, where its tightest convex stretch folds; Liberation Sans's t and f widening fail where their concave stretches
  fold (0.3268 and 0.3500 out). Bounds the kernel's offset found by their corners are the same, now said as the fold
  they are (the P's hole, 1.00754 drawn in). **What a caller does:** nothing new; a taper it saw refused may now be
  built, or refused with a bound.
- **The referee measuring a taper's sides finds each point's nearest edge more surely** (decision 2937): a point beside
  a corner where short edges meet was measured to the wrong edge (Liberation Sans's b, read 0.029 mm off where it is
  2e-8), and one beside a free-form edge's end, where a second difference across the end misled the search, 0.08 mm off.
- **New: `ModelingDiagnostics.TaperCornerUnmet`, `modeling.taper-corner-unmet`** (decision 2936): a corner the taper
  opens out, whose two sides, carried on past their ends along their circles of curvature, curve away from each other
  and stop meeting, so the taper has no sharp corner there. Its words name the corner (its point on the profile) and the
  face, with the value `face` from an `Extrude`; its `bound` is the length along at which they part. **Behaviour
  changes:** Liberation Sans's p, y and 4 at 0.5° to 2° over 1, refused `taper-not-offset` before, are refused so (each
  at one sharp corner where a line meets a Bézier whose end curves tightly away: the 4 at 1° over 1 0.0586 along, moved
  1 micron); the y at 0.5° over 1 is still built, as its corner parts past the far end. Where Kerf's outline of lines
  and arcs said such a corner "loses a corner" as `taper-changes-shape`, it now says this (request 32's peanut drawn in
  45° over 1.5, 0.5 along). **What a caller does:** treat it as a refusal with a bound, as for `taper-changes-shape`: a
  shorter extrusion or a smaller taper, or the corner drawn rounded.
- **`IsInside` is right near threads and other B-spline faces, and the Booleans' checks no longer refuse a right result
  of a tapped part and its bolt** (kernel decisions 2941 and 2942; Swarf's request 43). The kernel's classifier missed a
  crossing where its line grazed a thin B-spline face, so `IsInside` of a point 0.01 into a cut thread's groove was
  true, and `Common` and `Subtract` of a plate tapped M5 and a bolt through it with a 0.1 gap failed, saying their
  results were wrong; `IsInside` is now false there, and both succeed.
- **Breaking: `IsInside` (of a solid or of a face) throws, and the hole operations fail, where the kernel can't decide
  whether a point is inside or on it** (kernel decision 2942). New: `ModelingDiagnostics.ClassificationUnknown`
  (`modeling.classification-unknown`). Where no line the kernel's classifier tries can be proved to cross the shape's
  curved faces where it does, `IsInside` throws `ModelingException` with it, naming the point, where a solid's returned
  false and a face's threw .NET's `ArithmeticException`; `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` fail
  with it in their result. Other operations may fail with the kernel's `measurement.classification-unknown` for the same
  reason. `IsValid` never throws for it: such a shape isn't valid, as its check can't vouch for it. **What a caller
  does:** where a point may lie on or very near a curved face, or the shape may be invalid, catch `ModelingException`
  around `IsInside`. Nothing in Kerf's tests reaches it.
- **A thread cut from a part in one `Subtract`, with its lead-in cone in the same cut, no longer fails** (kernel
  decision 2943; Swarf's request 44 and fault U2). A part less a screw whose faces are ruled between one-turn helices,
  with its core, bore and cone, failed "The cut's result isn't valid: Unorientable shape" at some sizes, depths and
  hands (M5 through 10 mm with no allowance; left-hand blind holes at M3, M6 and M10; every right-hand through hole
  three or four diameters deep with the cone), and a caller had to make the screw again another way or cut the cone by a
  second `Subtract`. Each now cuts first time. **What a caller does:** nothing; a retry or a second cut kept for this can go.
- **A Boolean whose clean was proved wrong no longer returns its result as made unless that is valid** (kernel decision
  2944). A sphere of radius 25, 1e-5 off a box over half of it, was cut into an invalid whole sphere (a vertex of 49.9);
  its clean was valid and proved wrong, and the result as made, which no point of the check could see past, was returned
  as a success. It is now made again, and right. **What a caller does:** nothing.
- **A cut that left a piece of its object inside one of its tools, as a solid of its own, no longer succeeds** (kernel
  decision 2945). A 20 × 20 × 8 box less an M3 screw and its core, moved 1e-6 or 2e-6 along their axis, kept a column
  of the box inside the core, 3158.163 for 3147.060, valid and with no diagnostic. It is now made again and right, with
  the warning `boolean.fuzzy-value`. **What a caller does:** nothing.
- **Holes into a part: `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`** (decisions 2946, 2947 and
  2948).
  New public API: `CutHole(part, at, radius, depth = null)`, `CutCounterBoreHole(part, at, radius, counterBoreRadius,
  counterBoreDepth, depth = null)` and `CutCounterSinkHole(part, at, radius, counterSinkRadius, counterSinkAngle, depth
  = null)`, each returning the drilled part as a `Result<Part>`; the depth comes last, and the countersink's angle has
  no default. Each location (on the part's surface, its Z out of the part, as `face.LocationAt(point)` gives) is the
  hole's start plane, square to its Z, and its axis, down its −Z; depths are measured from the start plane. The hole's
  start face is the face whose surface passes through the start and which its outline meets there, so in the mouth of an
  existing hole it is the face round the mouth. Ahead of the start plane a hole removes everything inside its outline,
  to its depth, or with none through all of the part along its axis, on past any gap or cavity. Behind it, it removes
  only what lies between the plane and the start face's surface, on its material side (the wedge of a tilted or curved
  start face, at any angle on flat, cylindrical and spherical faces, on a fillet narrower than the hole where only it
  and the faces it runs smoothly into stand behind the plane, and on a cone where nothing else stands there), so a
  hole at any angle short of along the face comes out whole, and nothing that stands proud of the face: not the far arm
  across a slot, not a boss or a riser beside the hole, even inside its mouth. On a torus or a free-form face, what
  behind the plane doesn't meet the face (a far arm) is left alone. A start on a convex edge or corner cuts
  what lies under all its faces (square to the top, the half or quarter that is there); a start in the mouth of an
  existing hole, tilted or not, enlarges or counterbores it. A counterbore needs a floor (a flat face facing the start
  within its ring) and a countersink some of its cone with the hole carrying on below it. A hole that can't be cut as
  asked fails with the new `modeling.hole-failed` (`ModelingDiagnostics.HoleFailed`), saying which hole and what to
  change: it starts inside the part, on no face's surface (saying how far off it is; so too a start level with a face
  but over a pocket wider than the hole), or in a concave corner; its Z points into the part or lies along the face; it
  would remove nothing; its head has no seat (saying how thick the material is, or that a hole as wide as the head is
  already there); its mouth runs off a curved face narrower than it (something else stands behind the start plane, or
  a face beside it rises beyond its surface), never leaving material in the mouth; it starts on a torus or a free-form
  face with some of the part behind its start plane meeting the face; it would remove all of the part; or a size is
  wrong. A hole that takes away a
  whole solid of the part, or splits one, succeeds with the new warning `modeling.hole-changed-solids`
  (`ModelingDiagnostics.HoleChangedSolids`) in its result. The result records what it made as a cut does: `Select.Last`
  gives the holes' walls and floors, `Select.New` their rims. A null location is an `ArgumentNullException` naming
  which.
- **Breaking: `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole`, `MakeCounterBoreHole`,
  `MakeCounterSinkHole`) take a depth, `double` where it was `double?` defaulting to null** (decision 2946). Given no
  depth, they always threw `ArgumentException` "No depth provided", their `Make…` twins too, though documented as going
  through "the builder's part", which Kerf doesn't have. **What to do:** code that gave a depth is unchanged; for a hole
  through a part, call `CutHole(part, [location], radius)` (or the counterbored or countersunk one) with no depth, in
  place of `part - location * new Hole(radius, depth)`. A hole cut by hand to a depth of the bounding box's diagonal
  goes on through material behind its start, as the object cuts as far above its origin as below: drilled into one arm
  of a U channel, it went through both, and a counterbore bored the far arm out at its radius.
- Tests only: `TolerantBoundaryDistanceTests` (kernel decision 2949), distances to faces built with edges whose curves
  lie off their pcurves by a known gap, against references from the pcurves' region alone: the K-30 review's flank and
  sector, square to the axis and tilted, and face–face, face–edge, vertex–face, shell–solid, compound–solid and two
  tolerant faces; and two whose tolerant edge is away from the nearest pair, which keep their allowance.
- **`Loft` of sections whose last is the first (a ring) builds where it killed the process** (kernel decision 2951; OCCT
  #1783): `Loft([slot, circle, slot, slot])`, the last the first's own object, overflowed the stack.
- **`Subtract`, `Common` and `Fuse` of nearly coincident solids are right or fail** (kernel decision 2952; OCCT #1766):
  spheres of radius 100 1e-3 apart subtracted to nothing, a success, and their common was the whole first sphere. The
  subtraction now fails with `result.invalid`, saying why; the common is the lens.
- **A Boolean whose result's tolerance grew far past its inputs' says so** (kernel decision 2955): the warning
  `boolean.tolerance-grown` in the `Result`'s `Diagnostics` of `Add`, `Subtract` and `Common` (and raised to `Warnings`
  from the others), naming both tolerances: two spheres of radius 100 1e-3 apart have a common right only to 5e-4.
- **Breaking: `Edge.TrimToLength` past the edge's end fails** (kernel decision 2970) with `measurement.length-past-end`,
  naming the length asked and the edge's: a spline gave its whole rest, shorter than asked, without a word, and a line
  or an arc ran on past the edge. Up to the end, and back to the start with a negative length, it trims as before; a
  closed circle or periodic spline may wrap round its seam, up to its whole length. `Edge.PositionAt` past 1 still gives
  the end of a spline (the full round reads it so).
- **A shell whose kernel offset comes out open says where** (kernel decision 2969): `Offset` with openings fails with
  `modeling.offset-failed` saying the shell its walls were glued into is open along so many edges and near where, with the
  kernel's `offset.shell-open`, where it said the result came out in 2 solids. The loft's chamfer by 0.05 is now ChFi3d's
  own, 740.85236, on Windows as it was on Linux and macOS (kernel decision 2964).
- **From the kernel** (decisions 2962 to 2967): meshes of bent polyline edges within their deflection, NaN and infinite
  weights refused, every crossing found by `FindIntersections` after a failed solve, cones with leaning seams meshed.
- **Breaking (loud): `Fillet` past a convex arc in a face beside its edges fails, and `MaxFillet` no longer overstates**
  (kernel decision 2974). Where an edge's loop runs round a convex arc in a flat face (a slab with rounded lobes, a box
  whose upright edges are rounded), a radius past the arc's own came back valid and wrong: upstream's trefoil slab,
  lobes of radius 10, filleted 10 to 17.75 round its top, was 68 to 1,363 mm³ low, and `MaxFillet` gave 17.75. It now
  fails with `modeling.fillet-failed` and the kernel's `fillet.too-large`, saying the most that fits, and `MaxFillet`
  gives 9.999999645, which builds right. Each run of edges is judged by its own radius, so a second radius elsewhere in
  the same call no longer hides it.
- **`Fillet` and `Chamfer` round a corner shallower than 0.1 radians** (kernel decision 2973): asked with other edges,
  such an edge was left sharp without a word; asked alone, it failed with "there are no suitable edges". A corner so
  shallow that its fillet would differ from it by under 1e-7 is still left as it is.
- **Breaking (loud): an edge `Fillet` or `Chamfer` would leave as it is fails it** (kernel decision 2972), its message
  naming it, with the kernel's `fillet.not-rounded`: an edge bounding one face only. A smooth edge (a
  rounded edge, a seam) among those asked is still left out without a word.
- **`Bounds()` says when a box falls back** (kernel decision 2977). A face whose box couldn't be had exactly (a spline
  continued past its knots through a zero of its weight, whose box is the whole space; a surface that can't be evaluated
  where its box is read) raises the warning `measurement.box-fallback`, the box a coarser enclosure that still holds it.
- **Breaking: `Operations.BoundingBox` returns `Result<ModelShape>`,** a failure with the new
  `modeling.box-not-finite` (`ModelingDiagnostics.BoxNotFinite`), naming the shape, where a shape's box fell back to the
  whole space (kernel decision 2977; decisions 2831 and 2840 made the operations that can fail return results, and a
  valid part can now give one). It built a solid of the box whatever it was, 2e100 across for one that is the whole
  space. A shape whose geometry is unbounded (a face on a whole plane) still throws `ArgumentException`, as misuse.
  **What a caller does:** read the result (`.Value` where the shapes are known to be bounded, or `TryGetValue`).
- **Breaking: `Solid.MakeLoft`, `Shell.MakeLoft` and `Operations.Loft` of a ring whose sections the loft matches
  mirror-wise fail with `construction.loft-folds` on every platform** (kernel decision 2989), where on Windows a ruled
  ring of five hexagons came back valid with a fifth of its volume. A loft refused before is refused as before, with
  the same code: sections in one plane still fail `construction.no-volume`. **What a caller does:** as for any folded
  loft.
- **An approximation kept past its tolerance where the kernel had no operation watching fails with
  `geometry.conversion-inexact`** (kernel decision 2990), a `ModelingException`, where an `InvalidOperationException` from
  the kernel could have escaped.
- **Breaking: `Wire.Stitch` fails where an edge doesn't meet the wire so far, where it left the edge out** (kernel
  decision 3000). It adds this wire's edges, then the other's, one by one through the kernel's `Wire.FromEdges`, which
  left out an edge that didn't meet the wire built so far and went on, so a wire whose first edge lay away from this one
  was stitched on without it. It now throws `ModelingException` carrying the kernel's `construction.disconnected-wire`,
  which names the edge by its index among the two wires' edges and says how far its ends are from the wire's open ends.
  A face's and a loft's wires that Kerf.Modeling builds the same way (a controlled loft's faces and caps, a ruled taper's
  caps and sides) fail the same way rather than come out with an edge missing; their edges meet in order, so they are
  unchanged. **What a caller does:** nothing, if each edge meets the wire before it; otherwise use `Wire.Make` with the edges,
  which takes them in any order.
- **Breaking: `Importers.ImportStep` and `ImportStepAsync` fail where nothing is read** (the kernel's decision 3001;
  the owner's ruling of 7 December 2026). STEP data that parses but gives no shape (no product or shape representation,
  every entity of a type Kerf doesn't support, or every part lost to entities that couldn't be read) fails with
  `exchange.nothing-done` (the kernel's `Step.NothingDone`), "Could not import <name>: Nothing was read: " and why, with
  the reader's warnings beside it, where it was an empty `Assembly`, a success. An import that gives some shapes and
  leaves others out still succeeds with `exchange.entity-skipped`.

## 0.9.0

- **Wrong results fixed:** a `Cut` of a long threaded part could keep material as a success (OCCT #1671); `Thicken`
  past a curved face's centre gave a wrong solid and now fails saying the most that fits (Swarf's request 11);
  `ProjectLines` drew some outlines doubling back (#1699) and some edges visible behind the part (#575).
- **`Select.New` and `Select.Last`** answer for extrusions, revolutions, offsets, mirrors and the objects.
- **Failures in place of throws or empty successes:** an extrusion of nothing, a fillet of mixed dimensions, edges of
  another copy, a loop touching itself, an offset the kernel can't make (Swarf's request 12), each with its own code.
- **Breaking:** `Select.New` and `Select.Last` on an object with no record select nothing with `modeling.no-history`,
  where they threw; `Extrude`, `Revolve`, `Sweep` and `Thicken` of nothing fail, where they gave an empty part.


- **Fillets and chamfers next to curved faces, and Booleans, allocate less,** with the same results: the shaft gauge's
  chamfer of 96 rims 54% less, the gauge built whole 4% less, the enclosure 1.5% less (kernel decisions 2570 to
  2573).
- **`Chamfer` at a limit builds at corners of three edges that aren't square, where OCCT fills the corner with a
  plane,** as below the limit: a hexagonal prism of radius 5 and height 8 chamfered at a top corner by 5 (333.364334) or
  on every edge by 2.5 (276.149726), a pentagonal prism likewise, a square pyramid's base corner, a tapered box's top
  corner and every edge. They failed, saying the case can't be built yet. A triangular prism's corner, which OCCT fills
  with a curved surface, still fails so (kernel decisions 2628 to 2630).
- **Fillets round a re-entrant corner build about a third quicker on 4 processors,** with the same results to the bit:
  where two straight edges meet round the inner corner of a plane (an L's top loop), Kerf builds the fillet itself
  (decision 2559), and its two Booleans now run in parallel. An L's top loop at 1 took 79 ms and now 51 on 4
  processors, for 2% to 5% more bytes; on 1 processor nothing changes. The same holds where Kerf builds corners and
  slanted ends once ChFi3d has failed (kernel decisions 2639 to 2642).
- **`MakeFace` on a loop that touches itself fails saying where, with the new `modeling.loop-touches-itself`**
  (`ModelingDiagnostics.LoopTouchesItself`). Two triangles meeting at a corner, given as one polyline or two, or a
  notch whose tip reaches the far side, failed with "fix face failed: The fixed face isn't valid: Bad orientation of
  subshape"; now "MakeFace makes one face from one closed loop, and this loop touches itself at (0, 0, 0), so it bounds
  no single face. Use MakeRegions for a face for each region it encloses.", the loop's edges as the error's shapes.
  `MakeRegions` gives the two triangles. A triangle inside a square sharing one of its corners is still one face, the
  square less the triangle (kernel decision 2631).
- **An `Offset` that the kernel leaves without a shape fails with `modeling.offset-failed`**, the kernel's
  `offset.failed` ("it made no shape") after it, where it failed with `engine.null-object` ("something needed is
  missing: the shape is null"): a cylinder offset inwards by its radius or more, a box with a hole offset outwards past
  the hole's radius (kernel decision 2634).
- **`Thicken` refuses a curved face thickened past the centre it curves about, saying the most that fits, where it
  gave a wrong solid without a word** (Swarf's request 11). A cylinder of radius 5, its round face thickened by −6, was
  the tube of −4, valid; now it fails with `modeling.thicken-failed` (the kernel's `offset.too-large` after it): "thicken
  failed: The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where
  it closes up on its axis." The same for a hole's wall thickened into the hole, spheres, a torus's tube (its minor
  radius) and inside (R − r, outwards), a cone towards its axis (past its narrow end's radius over the cosine of its
  half-angle), and freeform faces past the tightest bend found on them. `Offset` with `Openings` (a shell) or of a solid
  that keeps a face moved past its centre, as a cylinder hollowed inwards by 6 did (772.8, valid), fails with
  `offset.too-large`, carrying the shape; a rounded box offset inwards past its edges' radius builds as before. Within
  1e-7 of a cylinder's, sphere's or tube's radius is now at it, and refused (kernel decisions 2578 to 2584).
- **A `Cut` of a long threaded part no longer leaves material behind as a success** (OCCT #1671). A rod with a thread
  swept along 17 to 18 turns of a helix, its flats cut along it, could keep one flat's material, a success, with its
  `Common` half what it should be; at other phases it failed. The kernel's section of the rod's cylinder with the
  thread's flanks was walked with steps too long for so long a face, and now isn't, so every phase's cut and common are
  right (kernel decision 2653).
- **A Boolean's clean no longer leaves joined spline edges further from their faces than their tolerance**, which only
  `Validate` with `Exact` saw: each joined edge's tolerance now covers its distance from its faces (kernel decision
  2654).
- **A hidden-line outline no longer runs back on itself or leaves its face** (OCCT #1699): a spline the exact method
  fitted to an outline is now the polyline through the outline's walked points where the spline doubled back or left
  them (kernel decision 2647).
- **`DrawingOptions.CheckVisibility`** (off by default) checks a drawing from `ProjectLines` by sight lines and makes
  it a failure, `drawing.visibility-wrong`, carrying the drawing, where a line is drawn visible behind the part or
  hidden with nothing in front; the guide's drawing section says how (kernel decisions 2648 to 2652).
- **The kernel's distance between edges now gives each place the minimum is reached** (OCCT #305, kernel decision
  2643): two edges on offset ellipse arcs that cross twice had only one crossing among its solutions. `Distance`,
  `DistanceTo`, `ClosestPoints` and `DistanceToWithClosestPoints` read its value and first solution, which are as they
  were; the places that were missing come after it, in the kernel's `DistanceResult.Solutions`.
- **`Select.New` and `Select.Last` answer for extrusions, revolutions, a solid's offset, mirrors and the objects, and no
  longer throw** (Swarf's request for a "made by this operation" rule). `Extrude` (one way, both ways and up to a face),
  `Revolve`, `Offset` of a solid with no openings and `Mirror` now keep the kernel's record of what they did in
  `History`, as the Booleans, `Fillet`, `Chamfer`, `Draft` and `Loft` did: `Extrude(new Rectangle(10, 20), 5).Value
  .Faces(Select.New)` is the four sides and the top, not the profile; a revolution's start is a copy of its profile, so
  isn't new; a mirror makes nothing new, each face being one of its input's mirrored (`History.Modified`). The objects
  (`Box`, `Rectangle`, `Line` and the rest) record that everything in them is new.
- **Breaking: `Select.New` and `Select.Last` on an object with no record select nothing, with the new warning
  `modeling.no-history` (`ModelingDiagnostics.NoHistory`), where they threw `InvalidOperationException`.** The empty
  list then means "unknown", not "none": check `History`, which is null for those objects. A tapered `Extrude`,
  `Sweep`, `Thicken`, `Offset` with openings or of a sketch or curve, and a `Loft` with `clean: false` still record
  nothing, as their kernel algorithms keep parts of the input as copies they don't name, which would be called new.
- **`Extrude`, `Revolve`, `Sweep` and `Thicken` of something with no faces fail, where they gave an empty part as a
  success** (Swarf's request 12). **A behaviour change:** a sketch holding only a point, extruded by 5, was a success of
  volume 0 with no diagnostic; it now fails with the new `modeling.no-faces` (`ModelingDiagnostics.NoFaces`): "There's
  nothing to extrude: no faces were given, only 1 vertex.", carrying the vertex. The same for a curve given to
  `Extrude` or `Thicken`, and for points given to `Revolve` or `Sweep` (a curve still sweeps into a face). `Loft` with
  such a section fails the same way ("There's nothing to loft through: section 2 of 2 has no faces, only 1 vertex."),
  where it threw `ArgumentException` "More than one wire is required". Nothing at all (an empty sketch, no faces in a
  list) still gives an empty part, and a sketch's faces with loose points beside them extrude as before, the points
  left out.
- **A fillet or chamfer of a shape that mixes dimensions fails, where it threw `ArgumentException` "Invalid object
  dimension"** (Swarf's request 12): the corners of a sketch's faces with a loose point beside them fail with the new
  `modeling.mixed-dimensions` (`ModelingDiagnostics.MixedDimensions`), "Can't fillet a shape that mixes 1 face with 1
  vertex: a fillet works on shapes of one dimension. Fillet the faces on their own.", carrying the point; a sketch of
  points alone fails with `modeling.no-faces`.
- **Edges or faces from another copy of the part fail with the new `modeling.foreign-selection`
  (`ModelingDiagnostics.ForeignSelection`), carrying them.** `Chamfer` threw `InvalidOperationException` "Sequence
  contains no elements"; it now fails with "The 12 edges to chamfer aren't the shape's own: they were taken from
  another shape, or from another copy of this one. Select them from the shape itself.", and the same for a reference
  face. **Behaviour changes:** `Fillet` failed with `kernel.invalid-argument`, "operation failed: An edge isn't one of
  the shape's.", and now fails with this code and message (the shape's own `Fillet` method throws `ModelingException`,
  an `InvalidOperationException`, where it threw an `ArgumentException`); `Draft` threw `ArgumentException` "All faces
  must share the same topological parent (a Solid)", and now fails; and `Offset` with an opening that isn't a face of
  the objects offset, which it left out without a word (a box offset by −1 came back closed, 512 where it should have
  been open, 424), now fails.
## 0.8.0

- **`Fillet` and `Chamfer` at their limiting sizes,** as a novice expects: a cube filleted 5 on every edge is a ball, and
  chamfered 5 an octahedron; a cylinder's rims chamfered to its radius are a bicone. The limit a refusal states is the
  real one, and a size within tolerance of it is the limit.
- **Constrained sketches:** Kerf.Sketching 0.8.0, released with Kerf, solves sketches of points, lines, circles and
  arcs; the guide's new section 10 shows it, feeding `MakeFace` and `MakeRegions`.
- **Breaking:** the package carries IL only; a fillet round a re-entrant corner that was wrong now rolls round it, or
  fails.


- **The guide has a section on constrained sketches** (section 10; Common mistakes and Coming from build123d are now 11
  and 12): Kerf.Sketching, the 2D constraint solver in a package of its own, and how its solutions become faces with
  `MakeFace` and `MakeRegions`. build123d has no solver; `name-map.md` says so.
- **`Chamfer` at its limit, within tolerance either way, is the limit, as `Fillet` is:** a cylinder of 5 by 10 with its
  top rim chamfered 5 + 1e-9 is the same cone on a cylinder as at 5, where it failed, and 10 − 1e-9 on one edge of a
  10 mm cube is half the cube. A length a hair short of a limit that can't be built yet now fails as the limit does,
  where it built a sliver face 1e-9 wide (the kernel's decision 2523). **What a chamfer too large says fits is the real
  limit:** on a cylinder of 5 by 4, 20 on its top rim said 5, and then 4 at 5; it now says 4 at once, and 2 for both
  rims, as `Fillet` does (decision 2524). Guide: section 5.
- **Breaking: the package carries IL only,** in `lib/net10.0`, the same file on every platform, and no longer the
  ReadyToRun build for Windows x64 in `runtimes/win-x64/lib/net10.0`: the third change to its layout in three releases.
  No code changes, but a fresh process compiles Kerf with the JIT as it goes, so its first operations are slower on
  Windows x64. **An application that wants faster startup sets `PublishReadyToRun` when it publishes**
  (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`), which compiles Kerf ahead of time with it. The kernel's
  CHANGELOG says more (its decision 2537).
- **`Chamfer` at its limit where faces close to a point or a line is built** on boxes, prisms and other convex solids
  of flat faces, one length on both faces: a 10 mm cube's every edge at 5 is an octahedron (166.667), its top loop at 5
  a pyramid on a box (666.667), two or three edges at a corner at 10 the rest past those planes, where all of these
  failed; checked by their volume, and the same within the tolerance either way (the kernel's decision 2554).
  **`MaxChamfer` and the limit a failure states are right on flat faces that aren't four-sided:** a hexagonal prism's top
  closes to its centre at its apothem, 4.330127019 for a radius of 5, where 8, its sides' height, was said; past it,
  `Chamfer` refuses at once, "the most that fits is 4.330127019, where its edge on a face beside them closes to a
  point" (decision 2555). Guide: section 5.
- **`Fillet` and `Chamfer` at their limits on prisms whose faces don't meet at right angles** (hexagonal, triangular,
  pentagonal prisms, wedges): the limit now counts a face that's a convex polygon, used up where the contact lines of the
  edges on it leave nothing of it, so a hexagonal prism's top loop says 4.330127019, its apothem, where it said 8, and a
  triangle's top its inradius; `MaxFillet`, `MaxChamfer` and the failures say so. At the limit they're built: the top loop
  to a point, every edge of a triangular prism to a capsule, three edges at a corner, one top edge, and chamfers on edges
  apart. **Changes a result that worked:** the hexagon's top at 4.4, built with no top face left, is refused (the kernel's
  decisions 2560 and 2561). Guide: section 5.
- **`Fillet` and `Chamfer` on two edges that meet at a corner at different angles** (an upright and a top edge of a
  hexagonal prism), where OCCT's corner comes out wrong, from 4.33 on a prism of radius 5: they returned a valid but wrong
  part, and now the chamfer is built from its planes and the fillet fails, saying so (the kernel's decision 2562).
- **`Chamfer` at a rim's limit is built, as `Fillet` is:** a cylinder of 5 by 4 with its top rim chamfered 4, or both rims
  at 2, both rims of a cylinder of 5 by 10 at 5 (two cones), a hole's or a boss's rims where they use up its wall, where
  each said it couldn't be built yet. **Convex and concave edges at a limit together** are built too, fillets and
  chamfers: a blind hole's top and floor, a boss's top and root, an L's upright edges; and **`Fillet` on a hole's rims
  with a plate's other edges**, every edge of a plate with a hole at half its thickness. Each is checked against its
  volume by Pappus or its section (the kernel's decision 2556). **An arm of a face that isn't four-sided is a width:**
  an L's top loop, its arms 6 wide, says the most that fits is 3, where it said 8, and builds at 3 (decision 2557). A
  chamfer past a face's width that came out broken says what fits (decision 2558). **Fixes a wrong result:** a fillet round a
  re-entrant corner, as an L's top loop at its inner corner, was valid and wrong in 0.7.0, mitred where the ball pivots:
  an L 20 by 20, arms 6 wide, 8 tall, its top loop at 1 was 1615.215334 and is now 1615.235908; such a corner costs some
  twenty times the bytes for now. Where Kerf can't build such a corner (radii that differ there), `Fillet` now fails
  naming it, where it returned the mitre (decision 2559). A hexagonal prism's top loop fillet fits its apothem, as its
  chamfer does (decision 2557). Guide: section 5.
## 0.7.0

- **New:** `MakeRegions`, a face for every bounded region of any curves in a plane, as Fusion's profiles;
  `Selector.For` for a set of picks, its suggestions ranked by total cost.
- **Wrong is loud:** `MakeFace` fails with `modeling.curves-left-out` where it kept the first loop and dropped the rest
  of the curves, whatever their order; a 1D fillet or chamfer of a curve of several pieces keeps them all; a chamfer
  that can't end where its faces meet smoothly says so (`fillet.tangent-end`).
- **Everywhere:** the package loads on Linux and macOS, runs under WebAssembly AOT, and uses threads in a browser that
  has them (see the kernel's CHANGELOG).
- **Breaking:** `MakeFace` throws where it silently dropped curves; `Selector.For` orders its suggestions by cost and
  refuses a `count` below 1.

- **Selectors for several picks:** `Selector.For(shape, picked)` takes a set of faces, edges or vertices, all of one
  kind, and finds selectors that select exactly that set, such as a box's four top edges giving
  `Edges().GroupBy(Axis.Z).Last()` (Swarf's request 7). Each is applied to the shape before it is returned.
- **`Selector.For` orders its suggestions differently:** by total cost rather than fewest steps first, each step costing
  4 plus its move's (0 for a group at an end of an axis, 1 for a filter, 2 for the smallest or largest of a measure, 5
  and more for a group further in, 12 for the distance from the origin; the API docs give the rule). So two end groups
  come before one inner group: a circle on a boss's top gives `Edges().GroupBy(Axis.Z).Last().GroupBy(Axis.X).First()`
  where it gave `Edges().GroupBy(Axis.X)[5]`, and the circle at a boss's foot
  `Edges().Where(GeomType.Circle).GroupBy(Axis.Z).First()` where it gave `Edges().GroupBy(ShapeKey.Distance).First()`.
  A `count` below 1 or a negative `maxSteps` now throws `ArgumentOutOfRangeException`, where a `count` of 0 returned
  every selector found.
- **The package loads on Linux and macOS:** from 0.3.0 to 0.6.0 its assembly, like the kernel's, was precompiled for
  Windows x64 alone and threw `BadImageFormatException` elsewhere. It now carries IL in `lib/net10.0` and the Windows
  x64 build in `runtimes/win-x64/lib/net10.0`; the kernel's CHANGELOG says more.
- **A chamfer of edges that run into fillets fails saying why, and no longer throws** (kernel decision 2467; Swarf's requests 4 and 5): `Chamfer` of a box's vertical edges after its top edges were filleted, where each chamfer runs on up the mitre between two fillets to where the faces meet smoothly, fails with `modeling.chamfer-failed`, naming the vertex and how many more, saying another length is unlikely to help and to chamfer before filleting, and the kernel's `fillet.tangent-end` among the diagnostics, where it said "try a smaller length"; at 0.2 it threw `InvalidOperationException: Sequence contains no elements`. The lengths that built (0.5 and 0.6 there) are unchanged.
- **Kerf.Modeling runs under WebAssembly AOT** (`RunAOTCompilation=true` on browser-wasm), with the desktop's results,
  about 4 to 7 times quicker than under the interpreter; 0.6.0 failed there at the first Boolean or fillet. See the
  kernel's CHANGELOG.
- **Breaking: `MakeFace` fails when a curve it was given isn't part of its face** (decision 2471; Swarf's request 8): a line across the loop, a tail, a second closed curve or a second loop were dropped silently, as build123d's `make_face` does; `MakeFace` now throws `ModelingException` with `modeling.curves-left-out` (`ModelingDiagnostics.CurvesLeftOut`), saying how many edges were left out and where the first is, the edges as the error's shapes. It makes one face from one closed loop: for faces from any set of curves use `MakeRegions`. The result no longer depends on the order the curves come in (a tail before the loop threw "Face can only be created with closed wires"), an edge given twice or lying along the loop isn't left out, and input with no closed loop still throws that `ArgumentException`. Where every edge is used, the face is as before.
- **A 1D fillet or chamfer of a curve of several pieces keeps them all** (decision 2471): `Fillet` and `Chamfer` of vertices of a `Curve` whose edges make more than one wire edited the first wire and dropped the rest, and failed for a vertex on another; each piece is now edited at its own vertices.
- **New: `MakeRegions(curves, plane)`,** a face for every bounded region of curves in one plane, as Fusion's profiles:
  curves open or closed, crossing, overlapping, dividing one another or with tails; closed curves inside a region as
  faces and holes; the faces in a stable order (by area, largest first, then position). Curves that enclose nothing are
  left out with the warning `modeling.curves-enclose-nothing`; curves off the plane fail with
  `modeling.regions-not-planar`, and curves that enclose nothing at all with `modeling.no-regions` (the guide's section 3;
  decision 2472).
- **Threads in the browser:** meshing and the Booleans use threads in a WebAssembly application built with
  `WasmEnableThreads`, found at run time, with the same results; a synchronous `[JSExport]` call runs them on its own
  thread. The guide's section 9 says what the page needs (decisions 2474 to 2478).

## 0.6.0

- **No silent wrong result Kerf knows of:** a Boolean proved wrong is made again before it fails, and one whose faces
  don't close fails; `Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and
  B-spline faces, or throw `ModelingException` with `measurement.unconfirmed`; a 2D offset that crosses itself, is open
  or lies on the wrong side fails; `ImportStep` warns of invalid faces and of entities it left out.
- **More fillets and chamfers build:** fillets whose radius changes along the edge, on the true rolling-ball surface;
  every edge of crossing cylinders and equal tees; chamfers on B-spline faces, at corners of mixed edges, and on lofts;
  `ChamferOptions.TimeLimit` per call.
- **Parallel volumes, as a caller chooses**, and `IsInside` reusing a part's classifier point by point.
- **Speed:** fillets and chamfers of every edge about a third quicker, Booleans a little quicker with 10% fewer bytes,
  a user's shaft gauges 36% quicker with half the bytes; the checks make the users' enclosures 14% slower than 0.5.0
  (2.2 to 2.5 s).
- **Breaking:** an assembly placed with a scale imports as its parts scaled, as the kernel's `Moved` and `Located` now
  refuse a scale; a measure that can't be confirmed throws; some operations that gave a wrong success now fail.

- **A 2D offset left open, or on the wrong side of its wire, fails** (kernel decisions 2442, 2443): `Offset2D` of a closed wire inwards that gave a wire left open at a vertex, marked closed, now fails, as does one whose loop lies on the other side of the wire than asked (a wire whose edges aren't in order, offset inwards past its width), with the kernel's `offset.wrong-side` and the point, where both were returned as successes.
- **A STEP import reports invalid slivers** (kernel decision 2427): faces bounded by two edges or fewer are among those an import checks, so invalid slivers come with `exchange.invalid-face`, where they came silently.
- **A 2D offset that crosses itself fails, saying where** (kernel decisions 2422, 2423): `Offset2D` of a wire or face whose parallel crosses itself, or one of whose loops crosses another, now fails, the kernel's `offset.crosses-itself` among its diagnostics with the point, where it returned the crossing wire; one not at its distance from the wire carries `offset.not-at-distance`.
- **A cut that removed nothing is no longer passed by its result's tolerance** (kernel decision 2433): the cuts of OCCT #1496's tubes bent at 24 and 24.5, a success that removed nothing, now fail with `The cut's result is wrong: it removed nothing, ...`.
- **The common of two swept tubes whose bends differ is right** (kernel decision 2429): OCCT #1496's tubes, an annulus swept along corners filleted at 24 and 30, had a common larger than either tube, a success; it's now 18541.24, matching both cuts, and several other commons, cuts and fuses of such tubes that failed or were wrong are right or fail. The two cuts of tubes bent at 24 and 24.5, which remove nothing, now fail (kernel decision 2433).
- **A point outside a part's thread is outside it, and an assembly placed with a scale imports as its parts scaled** (kernel decisions 2452, 2453): see the kernel's CHANGELOG. `ImportStep` of an assembly whose placement has a scale gives one shape of its parts, the scale made part of their geometry, where the kernel no longer takes a scaled placement.
- **STEP import, distances and exact outlines that were wrong and a success are right** (kernel decisions 2446 to 2448): see the kernel's CHANGELOG. A STEP patch on a sphere or a torus whose outer boundary runs clockwise is the patch, not the rest of the surface; the distance between disjoint solids is never 0 because a point outside one's box read inside it; an exact projection of a loft through splines of many points has both its silhouettes. Nothing to change in a caller.
- **`Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and B-spline faces, or fail saying so** (kernel decisions 2455 to 2458): they could be off by up to 1.5e-3 with no sign (an offset's volume; a thick sweep's area 3e-5). Each such face is now confirmed by a finer integration; a figure that can't be confirmed throws a `ModelingException` with `measurement.unconfirmed`, naming the face, and a Boolean whose check needs it fails with that code (kernel decision 2460). On swept and B-spline parts a measure costs up to about 2.8 times what it did, on the users' parts about 1.7 times.
- **`sweep` says why where it threw** (kernel decisions 2357, 2358): a sweep of a profile whose tolerance is larger than the profile (a FreeCAD file's vertex of tolerance 2e8) now fails naming the tolerance, and a right or round corner too tight for a thin profile fails naming the corner and saying the transformed transition can sweep it, where both reported only OCCT's internal error.
- **`Chamfer` along an edge that isn't smooth is at the distance asked on small parts too, and builds round a small solid with curved edges where it failed** (kernel decisions 2318 to 2326): OCCT keeps such a chamfer's distance from a smoothed copy of the edge, which on a part 0.3 across put a chamfer of 0.01 at 0.0104 to 0.0147, returned as a success, and it failed where such chamfers met. The chamfer is now built along the edge itself, or fails if it can't be held to its distance; where the chamfers meet, the kernel's own construction builds them and proves the solid by volume, in 11 to 15 s. A chamfer in which the chamfers have taken one of each other's contacts away is now always a failure.
- **A Boolean that lost part of an input, valid and inside every rule of volume, is caught and made again** (kernel decisions 2345 to 2348): see the kernel's CHANGELOG; nothing to change in a caller. A fuse like OCCT #344's, which returned a part 6% short, now returns the right one with the warning `boolean.other-way-round`.
- **A Boolean whose first result is wrong or invalid near a touch succeeds more often, and comes out closed more often** (kernel decisions 2361 to 2369): one proved wrong is also made with each crossing near a vertex given a vertex of its own (warning `boolean.crossings-apart`), and one that isn't valid is made again the same ways as a wrong one before it fails. Twelve Booleans of equal cylinders that failed within 3e-4 of a touch now succeed, each right; nothing that succeeded fails. The clean no longer opens a face's boundary inside a wide vertex.
- **`Chamfer` of an edge between two flat faces of a solid, ending where an earlier chamfer's face rises out of one of them, now builds** (kernel decisions 2235 to 2237): OCCT fails at that corner; the result is checked at its distances and by its volume.
- **`Fillet` on a rim whose arcs end on a rib, beside a bore or on a cone, and on edges that end on a seam running to a
  cone's apex, on a sphere or on a cylinder cut through its end, now builds where it failed or was wrong** (kernel
  decisions 2243 to 2248); a fillet that still fails on a seam says so.
- **Booleans of solids that nearly touch come out with closed faces far more often** (kernel decisions 2285 to 2290): see the kernel's CHANGELOG; nothing to change in a caller. A few that failed as invalid, a few parts in 1e11 of a large cylinder's radius past a touch, now succeed.
- **A clean can't make a wrong Boolean pass** (kernel decision 2277): the check of a Boolean's volume measures against the result's own tolerance, and the clean could raise it (to 236 on a cylinder of radius 50000) until nothing could be proved, so a cut that removed nothing was returned as a success, 74% out. Where the clean at least doubles the tolerance, the result as made is checked too.
- **Booleans of solids that nearly touch come out with closed faces more often** (kernel decision 2276): see the kernel's CHANGELOG; nothing to change in a caller.
- **A Boolean's clean merges faces of a sphere held on two frames turned about one axis** (kernel decision 2262; OCCT #1573): halves of a spherical cap from a sphere and the same sphere turned came out as three or four faces; they are now one.
- **`Volume` and `Area` are right across a gap that a vertex covers** (kernel decisions 2257, 2258): a Boolean of surfaces that nearly touch can leave one vertex over two crossing points, and each face's boundary open between them by the vertex's width. The part is valid, but its volume was read short or long by the gap: a cylinder less an equal one crossing 3e-7 from a touch was 1e-5 out at radius 500, 2e-4 at radius 5 and 6e-4 at radius 0.5, with no warning. Volumes, areas and centres of mass are now read across such a gap; over 2,034 such Booleans at radii 0.5 to 50,000 none is more than 8.2e-8 out. A Boolean whose faces are open only inside a vertex's tolerance no longer fails as one "whose faces don't close": 25 of those did, each right.
- **`Importers.ImportStep` warns of faces it read invalid** (the kernel's decisions 2313 to 2315): the kernel's reader checks the faces its healing changed and those with a vertex off its edge's curve, and an invalid one is a warning in the result's `Diagnostics`, `exchange.invalid-face` (the kernel's `Step.InvalidFace`), naming the STEP faces; the import still succeeds. Refuse a result with that warning if an invalid face is no use to you. A file that loses everything to entities that couldn't be read says, in `exchange.entity-skipped`'s message, that the model is empty.
- **`Importers.ImportStep` says when it had to leave entities out** (the kernel's decision 2308): a STEP file with a reference to something that isn't in it, or an entity that couldn't be translated, imported as a success with those parts missing and nothing said. The result's `Diagnostics` now carry the kernel's warning `exchange.entity-skipped`, with the entities' identifiers, from `ImportStep` and `ImportStepAsync`.
- **STEP imports that came back with invalid faces read right** (kernel decisions 2305, 2306, 2309): a cylinder's or cone's face whose bound has a step in it (two invalid faces for one), a strip 0.001 wide between two lines that share their vertices (a face of no area), and tessellated faces given as triangle strips or fans (wound inside out).
- **A Boolean whose result is scraps fails even where the scraps have large tolerances** (kernel decision 2311): the kernel's check of a result's volume let its own tolerances widen the margin without limit.
- **`Clean` merges faces of one curved surface whose shared edge has curves on them a little apart, inside its tolerance** (the kernel's decision 2292): three faces of one cone that stayed three, and merged after a STEP round trip, are now one.
- **A 2D offset whose medial axis loops fails over at once** (kernel decisions 2220 to 2222): `Offset` of a wire or
  face inwards past its curves' bends could spend seconds and gigabytes in the kernel before giving the same result (7.4
  s and 22.4 GB for a wire of 36 B-splines, now 0.05 s and 46 MB). Results are unchanged.
- **A Boolean whose result's faces don't close is made again, and fails if nothing closes it** (kernel decisions 2224 to 2226, 2228, 2229): the kernel's new checks of commons and cuts run on what comes out of the clean, as its other checks do. Where the faces of a near-touching result don't close, its volume depends on where it's measured from; the Boolean is made again (the other way round, then with a fuzzy value), and where that fails too it fails as any wrong result does (`Cut`, `Fuse`, `Intersect` and the operators throw; `Add`, `Subtract` and `Common` give the failure). A Boolean made again with a fuzzy value is now checked at the fuzzy value asked for, not the one it was made with, so a cut that removed nothing of a tool partly inside the part, which passed made again, now fails. Two cylinders of radius 5000 crossing just past a touch gave a common 1.4e-4 short; it now comes out right.
- **`Chamfer`'s time limit is set per call: `ChamferOptions.TimeLimit`** (kernel decisions 2185, 2186): the time the
  kernel's own construction may take where OCCT's chamfer fails, a `TimeSpan`, 20 s by default as before; any positive
  time up to 49 days raises or lowers it, and `Timeout.InfiniteTimeSpan` turns it off. Zero, a negative time or one over
  49 days is refused (`ArgumentOutOfRangeException`). It's wall-clock time, so the same chamfer can build on a quiet
  machine and fail at the limit on a busy one; the failure now says the limit used and how to change it (the guide's
  section 5).
- **`Fillet` of every edge of two crossing cylinders now builds** (kernel decisions 2193 to 2195): where a cylinder's rim is cut into arcs by a branch, OCCT fails at the four corners; Kerf rounds the rim first and then the branch's edges, which run on over the rim's rounding, and checks the result by the ball, failing it if that doesn't hold. 401 of 401 branch radii from 0.5 to 4.9 build, where none did.
- **`Chamfer` at a corner of convex and concave edges, where a chamfer along a wall's foot runs on past the walls' convex edge, now builds** (kernel decisions 2198, 2199): the chamfer ends against the other wall and the chamfer made before at its foot; OCCT fails there.
- **`Fillet` across a cylinder of exactly its radius, as a block's rounded corners with its foot filleted at their
  radius, now builds** (kernel decisions 2166 to 2168): the ball can't roll there, so the fillet is a piece of a
  sphere, which OCCT can't build; Kerf builds it and checks it by the ball and its volume, failing it if they don't hold.
- **A chamfer OCCT can't build on B-spline faces is now built, in about 14 s, with a limit of 20 s** (kernel decisions 2175 to 2179): the loft from a square to a circle with every edge chamfered, now builds at 544 of the 1,006 lengths it failed at, in 12 s on average; 227 (all those below about 0.016 among them) stop at the limit. Past the limit `Chamfer` fails with `modeling.chamfer-failed`, saying it couldn't be built within its time limit, with the kernel's `fillet.time-limit` and OCCT's own failure among its diagnostics. Chamfers that worked are unchanged.
- **`Chamfer` on a loft's B-spline faces now builds at lengths near 0.01 too, in about 11 s** (kernel decisions 2182, 2183): the loft from a square to a circle, every edge chamfered, at 0.01 to 0.014, where it failed at the 20 s limit. A Boolean with an edge lying close beside a B-spline face, without touching it, no longer takes seconds or minutes over that edge.
- **`Fillet` of constant radius now lies on the true rolling-ball surface** (kernel decisions 2156, 2158, 2162):
  OCCT's sections put it off by up to 2.4% of the radius, so volumes and areas move slightly (most by under 1e-4,
  fillets on a cone's sector by about 1.4%). A fillet no ball of its radius fits now fails rather than returning a
  surface off the ball.
- **`Fillet` where two cylinders meet and turn tangent, as in an equal tee, now builds** (kernel decision 2133):
  a branch of the same radius through a cylinder, filleted where they meet, failed at about one radius in five,
  mostly below 0.1; it now builds at every radius tried, each result checked by rolling the ball over it.
- **`Offset` of a loft from a square to a circle, outwards, now works** (kernel decision 2129): it failed at every
  distance, "Bad orientation of subshape", as round joins made a face of no area at each corner where the side faces are
  tangent, through `Offset` and `Offset3D` alike.
- **A fillet whose face narrows to a point between two of its edges is built** (kernel decision 2131): a fillet
  whose line just reaches a notch's deepest point, or along an edge whose faces are tangent at a point, was a
  `fillet.self-intersecting` failure, at some radii only in the second case; it's now built, its face in two meeting
  at that point.
- **A fillet or chamfer whose edges meet, or run along each other, fails** (kernel decision 2125): `Fillet` and `Chamfer`
  return the kernel's `fillet.self-intersecting` error, carrying the shape (`TryGetInvalid`) and naming the edges, the
  shorthand throws it with the advice to try a smaller radius, and `MaxFillet` stops below such a radius. OCCT #1570's
  part filleted at 5.5 is the case; at 5 it's clean.
- **`IsInside` classifies a point once, not twice, and asked point by point of one part reuses its classifier** (kernel
  decisions 2110 and 2111): the same answers, a fraction of the time and memory when many points are asked.
- **A Boolean proved wrong is made again before it fails,** as the kernel's are: with its inputs the other way round, then
  with a small fuzzy value (warnings `boolean.other-way-round` and `boolean.fuzzy-value`). OCCT #1629's thread cut, which
  failed, and its common, which failed too, are now right, through `Cut`, `Intersect`, `-`, `&`, `Subtract` and `Common`;
  `Add`, `Subtract` and `Common` give the kernel's warnings in their results' `Diagnostics` (kernel decisions 2103, 2104
  and 2115). OCCT #245's cut and common, of a sphere whose seam lies in a flat face, are right too, at a fuzzy value of
  a thousand tolerances (kernel decision 2117).
- **Parallel volumes, as a caller chooses** (kernel decision 2092): `using (ParallelVolumes.Use()) { … }` integrates the
  volumes that Booleans check, `Volume` and the mass properties measure on several threads, where a shape has 16 faces
  or more that aren't flat, with the same results to the bit; `Cut`, `Fuse`, `Intersect` and `ComputeVolume` take
  `parallelVolumes` for one call. Off by default: for one large part on an idle processor, not for parts built side by
  side (guide, section 9).

## 0.5.1

- **`Export3mf` writes closed meshes** (kernel decision 2191). In 0.5.0 a part whose faces had been placed by a move
  and a turn, such as a plate with a pocket cut by a moved and turned box, cylinder or text, came out with its mesh open
  along those faces' edges in slicers: each face had its own copies of its edges' vertices, some differing from the
  neighbouring face's in the last digits, and Bambu Studio and PrusaSlicer sliced it with stray fill. Faces now share
  their edges' vertices, so a closed part's 3MF is a closed mesh, with the same triangles and fewer vertices.
- **`ExportGltf` and `ExportStl`:** a vertex shared by faces has the same coordinates in each, so readers that join
  identical vertices join them; glTF also shares the vertex itself where the faces' normals agree.

## 0.5.0

- **`Text`, DXF export and drawing sheets:** build123d's `Text` and `ExportDXF`, and notes and sheets with a title block
  in SVG and DXF.
- **Quicker:** fusing small parts and collapsing chamfers are fast again (0.4.0's two slowdowns), and a user's enclosure
  builds about a third quicker than on 0.4.0. Guidance for building parts in parallel, and async import and export.
- **Failures you can catch:** every object that can't be made from its values throws `ModelingException`, and each has a
  `Make…` operation returning a `Result`.
- **Breaking:** `ModelingException` in place of the several types objects threw; no mutable collections handed out;
  `PageSize` moved to `Kerf.Drawing`.
- **A mesh further from its surfaces than the deflection says so,** with the kernel's warning
  `meshing.deflection-exceeded`, naming the faces and the furthest one's distance: `ExportStl`, `ExportGltf` and
  `Export3mf` give it in their results, and `Triangulate`, `Tessellate` and `TriangulateTree` raise it to `Warnings`,
  where `Triangulate` and `Tessellate` dropped the mesh's warnings (`meshing.faces-not-meshed` too). It's met at relative
  deflections (the exports' default) on small fillet tori, up to 1.14 times out; the meshes are unchanged (kernel
  decision 2071; the guide's section 7).
- **The guide's section 9 on building parts in parallel and the runtime's settings** (unit 14F): parts built with
  `Parallel.For` came out the same in 1.5 to 1.7 times less wall time on 4 processors; `TieredPGO` off and
  `CallCountingDelayMs` 0 cut a parallel run's processor time by 35% to 45%; the server collector suits an application
  that owns its machine, and the workstation collector a shared one (kernel decisions 2078 and 2080).
- **`Warnings.Capture` and `SkipClean` last until they are disposed, wherever that happens** (unit 14F): a scope disposed
  in another task ends on the flow that opened it too, where it stayed open (that flow went on skipping the clean, or
  collecting warnings); a task that outlives a scope no longer uses it, so its later warnings go to the enclosing scope
  still open, and its Booleans clean again; and `Cancellation.Use` likewise. Within one flow, nested and disposed with
  `using`, nothing changes. The guide's section 9 now says what may be shared between threads, Kerf's kept volumes and
  checks included (kernel decision 2076).
- **`TightCorners.Collapse` builds more of what it refused:** a tight arc beside a convex arc, corners of several arcs
  together, sides drafted by one angle, and corners that are B-splines, ellipses or Béziers where the collapse swallows
  them whole; a tight arc beside a concave arc, a curve swallowed only in part, and sides drafted by different angles
  are still refused, saying why (kernel decisions 2048 to 2050; the guide's section 5).
- **`MaxChamfer` and `MaxFillet` give the proved limit, less twice the shape's tolerance, where the limit itself can't be
  built and that can:** 1.6999998 for the guide's rounded box, whose corners close to a point at 1.7, where the search
  gave 1.594, and 9.9999998 for a fillet using up a face beside a slanted end, where it gave 9.944. Where the limit
  builds, or none is proved, the answers are as they were (kernel decision 2047).
- **STEP export copies less:** the header's FILE_NAME is rewritten in place, where the whole file was turned into a
  string and back; 13% to 18% fewer bytes on an enclosure's parts, the same files (kernel decision 2053).
- **A mesh at relative tolerances** (`MeshTolerances` with `Relative`) keeps spheres and tori within the deflection worked out for each face, where they could be several times out; some small fillet tori stay up to 1.14 times out beside a long boundary edge (kernel decisions 2056 and 2057).
- **A sketch object narrower than the tolerance fails, carrying its face,** where it was a valid face of no area returned
  as a success: `Ellipse(1, 1e-12)`, a `Trapezoid` or `Rectangle` 1e-8 high, `Circle(1e-12)`. A face whose mean width
  (twice its area over its perimeter) is under 1e-7 fails with `modeling.object-failed`, as a `ModelingException` from
  the constructor or a failure from `Operations.Make…` (`TryGetInvalid` gives the face). From 2e-7 they are valid as
  before (kernel decision 2059).
- **Async import and export** (unit 14G): `Importers.ImportBrepAsync`, `ImportStepAsync`, `ImportStlAsync` and
  `ImportGltfAsync`, `Exporters3D.ExportBrepAsync`, `ExportStepAsync`, `ExportStlAsync`, `ExportGltfAsync` and
  `Export3mfAsync`, by stream and by file, and `ExportDxf.WriteAsync`: the data read into memory asynchronously and
  then parsed, or made in memory and then written asynchronously, with the same results and bytes as the synchronous
  forms. A missing file or folder throws before the task starts. There are no async modelling operations: they're CPU
  work, run on the threads the caller chooses (kernel decision 2061).
- **The guide's section 9, "Running operations in parallel":** shapes and parts shared between threads, operations on
  many threads at once giving what they give on one (a new test builds, meshes, draws and exports parts on several
  threads against one), and how `Cancellation.Use`, `Warnings.Capture` and `SkipClean` follow threads and `await`s,
  with a `Parallel.ForEach` and a `Task.WhenAll` example. Its later sections are now 10 and 11 (kernel decision 2062).
- **A Boolean whose result nearly touched is checked at points** (the kernel's decision 2066): a result with a tolerance
  over 1e-5 and at most 64 faces that points prove wrong now throws, as a wrong volume does; a fuse of cylinders of radius
  5000 nearly crossing, 16.5% short, was a success. Checking results also costs less: ordinary parts' Booleans allocate
  about 10% less (decisions 2063 to 2068).
- **Notes as outlines are filled in DXF 2013:** each letter's contours (outer and holes) are a solid `HATCH` in the
  notes' layer and colour, under the contours, which stay, so a viewer such as LibreCAD draws the text filled as the
  SVG does, where it drew it hollow. `new ExportDxf(fillOutlines: false)` writes the contours alone, as before (for a
  laser cutter engraving outlines, say). R12 has no `HATCH` and is unchanged (kernel decision 2042).
- **Breaking: no mutable collections handed out** (unit 13P, kernel decision 2044): `edge.ConnectedFaces(parent)` and
  `ElementsOfType<T>()` return a `ShapeList` (they returned a `List`), `ModelHistory.Modified` and `Generated` an
  `ImmutableArray<Shape>` (an array), and `MatrixOfInertia` an `ImmutableArray<ImmutableArray<double>>` (a
  `double[][]`). Indexing, `Count` or `Length`, `foreach` and LINQ work as before, with the same values in the same
  order; code that added to or wrote into the result copies it first (`[.. result]`). The modelling layer's public
  API is listed in docs/public-api.txt, which a test keeps current.
- **Text in DXF:** `ExportDxf` writes a drawing's notes (`Kerf.Drawing.DrawingNote`) on a `"notes"` layer, as closed
  polylines of their outlines by default or as TEXT with a text style for each font (`textOutput: TextOutput.Text`;
  R12's text is ASCII, so other notes stay outlines there, with the warning `modeling.dxf-text-as-outlines`), and
  `AddNotes` adds notes alone. A drawing sheet (`Kerf.Drawing.Sheet`) is written as any drawing is; the guide's
  section 8 has one (kernel decisions 2030 to 2033).
- **Breaking:** Kerf.Modeling's unused `PageSize` enum has gone; `Kerf.Drawing.PageSize` has its values, and ANSI C to E.
- **DXF export:** `ExportDxf`, build123d's `ExportDXF`, writes sketches, faces, wires, edges and line drawings to DXF
  for other CAD programs and laser cutters: layers with colours, line types and weights, units in the header, lines,
  arcs, circles, ellipses and splines exactly (rational ones with their weights, where build123d approximates), and the
  hidden lines of a drawing on their own layer. DXF 2013 by default, R12 for older programs (kernel decisions 2009
  to 2011).
- **Breaking: an object that can't be made from its values throws `ModelingException`,** one type carrying the error a
  `Result` would (`Error`, with its code, and `Diagnostics`), where it threw `ArgumentException`,
  `InvalidOperationException` or, from a few, the kernel's own exceptions. **Each object has a `Make…` operation
  returning a `Result`** instead (`Operations.MakeTriangle`, `MakeSpline`, `MakeConstrainedArcs`, …, as
  `MakeConvexPolyhedron` was). New codes: `modeling.no-solution`, `modeling.limit-not-reached` and
  `modeling.object-failed`. `ModelingException` is an `InvalidOperationException`, and the operators' and topological
  methods' failures are one too; code catching `ArgumentException` for an object's geometric failure must catch
  `ModelingException` (kernel decision 2013). An argument wrong on its own (a null, too few points, a missing angle)
  is still an `ArgumentException`.
- **`RectangleRounded` of radius 0 is the rectangle,** where it threw; a negative radius is an `ArgumentException`.
  **A large `Triangle`** (sides of 1e10, whose lengths come out 8e-6 from the solver's) finds its edges, where it
  threw. **`Rectangle` of a size 0** fails as `Box` does, where it returned a face that isn't valid as a success. **A
  closed `FilletPolyline` of two points** fails saying so, where it threw an index error. **`SlotCenterToCenter`
  and `SlotOverall` too short to have a side** fail as `ModelingException`, where the kernel's internal exception
  escaped. **`ConstrainedArcs` and `ConstrainedLines` with no solution** say so (`modeling.no-solution`), where
  they said the selector returned nothing (kernel decision 2013).
- **An operation reports the kernel's refusal of a value as a failure every time,** `kernel.invalid-argument` in context
  ("box 0 × 1 × 1 failed: …"), where after many calls the JIT's optimisation could make one throw `ArgumentException`
  or lose its context (an extrusion along a zero vector, a box of size 0, and a cone, sphere, torus, circle or Bezier
  curve refused; kernel decisions 2014 and 2028).
- **`Text`** (unit 13E): build123d's text, a sketch of a string's faces with holes in letters as holes, to emboss or
  engrave, with its font, style, alignment, text on a path, single-line width and rotation; `Operations.MakeText` gives
  it as a `Result`. On the same font file it gives build123d's faces, areas and bounding boxes to 1e-13. Fonts are found
  among the installed ones, or read from a file, by the kernel's own reader; where one isn't installed, Kerf's own
  Liberation Sans stands in, which has Arial's widths, with a warning. A character the font has no glyph for fails,
  naming it (the kernel's decisions 2018 to 2024). **Breaking:** the unused `FontStyle` and `TextAlign` enums of
  Kerf.Modeling are the kernel's `Kerf.Fonts.FontStyle` and `TextAlign`, with the same members.
- **A `Cylinder`, `Hole`, `Sphere`, `Torus` or `Wedge` too small to be valid fails, and a `Rectangle` 1e-9 wide,**
  where each returned a shape that isn't valid as a success; **a `Superellipse` about 1.5e-7 wide and a `Triangle`
  with a side under the tolerance** fail as `ModelingException`, where they threw `InvalidCastException` and
  `InvalidOperationException` (kernel decision 2029).
- **Fusing a small part onto a large one is quick again:** a detent bump on an enclosure's door now takes less time than in 0.3.0 (0.4.0 took 4 to 5 times as long). A screw boss inside the door takes 1.3 to 1.4 times 0.3.0's time, against 4 to 5 in 0.4.0. The results are the same (the kernel's decisions 2034 to 2038).

## 0.4.0

- **Silent wrong answers found and fixed,** and failures that say why: a chamfer or fillet too large says what fits,
  2D offsets are within 0.1% of the distance, and `ConvexPolyhedron` builds from any points whose hull has volume. New:
  chamfers past tight corners, see-through parts in pictures, and `Operations.MakeConvexPolyhedron` giving a `Result`.
- **A part built by many cuts and fuses is about a sixth quicker,** at 0.94 times build123d's time on native OCCT for
  ordinary extrude-and-cut parts (the kernel's decisions 2000 and 2001).
- **Breaking:** `Kind.Tangent` and `MeshTolerances.ControlAllSurfaces` have gone.
- **`Chamfer` refuses a length past the tightest convex arc in a face beside its edges, saying what fits,** as `Fillet` does for a radius: "the most that fits is 1.7, the radius of the tightest convex arc in a face beside them", `modeling.chamfer-failed`, where it built a broken shape and failed with `result.invalid`. A chamfer by a length and an angle past it came back valid but wrong, and now fails (kernel decision 1985). **A chamfer that's built broken says it couldn't be built at that length**, after the faults (1986). **`MaxChamfer`**, beside `MaxFillet`, finds the largest length that builds, not trying past what the geometry allows (1987).
- **Chamfer past tight corners:** `Chamfer(…, options: new ChamferOptions { TightCorners = TightCorners.Collapse })` chamfers a rounded prism's end, or a housing's, by more than its corners' radius, letting each corner collapse to a point, where it was refused and needed a hull or loft by hand (kernel decision 1988). Off by default; below the corners' radius it changes nothing. A Kerf addition: build123d has nothing like it.
- **Pictures can show see-through parts:** give a `SceneItem` a colour with an opacity under 1 (kernel decision 1998).
- **`Wire.MakeConvexHull` and `MakeHull` are 100 to 5,000 times quicker and touch curves exactly:** a section of lines and arcs in about a millisecond, where 120 lines took 29 s and 4.6 GB. Areas agree with before to 1e-4 or better, closer to the exact hull (kernel decision 1997).
- **`ConvexPolyhedron` gives a valid solid for any points whose hull has volume, with one face for each flat side,** where points 1e-7 to 1e-6 apart, or a side with a run of close points, threw. It's about 50 times quicker on a few hundred points, and no longer crashes on a few thousand. Points closer than 1e-6 count as one. A set with no volume throws `ArgumentException` saying why; **`Operations.MakeConvexPolyhedron`** returns the same as a `Result<Part>`, failing with `modeling.hull-failed` (kernel decisions 1993 and 1996).
- **`Wire.MakePolygon(…, close: true)` closes a polygon whose ends are within 1e-6,** where ends 1e-7 to 1e-6 apart gave an open wire (kernel decision 1994).
- **A part built by many cuts and fuses spends about a third less on its Booleans' checks,** with the same results: the volume check no longer measures each result twice, and fusing a second boss or rib onto a part allocates about a third less (kernel decisions 2000 and 2001). On eight ordinary parts, the Booleans now take about as long as native OCCT's.
- **`Kind.Tangent` has gone** (a breaking change): an offset's kind is `Kind.Arc` or `Kind.Intersection`. In a 2D offset the tangent join gave the intersection join's result or nothing at all, and `Offset3D`, `Hollow` and a solid's `Offset` threw on it (kernel decision 1982). Use `Kind.Intersection`.
- **An ellipse or spline offset inwards past its sharpest bend is within 0.1% of the distance,** where it was up to 1% off, silently (kernel decision 1980). **A closed curve whose offset comes out open fails** as `modeling.offset-failed`, where `Operations.Offset` threw (decision 1981).
- **`Importers.ImportStep` past `ImportLimits.MaxBytes` or `MaxEntities` fails as `exchange.limit-exceeded`,** as documented and as BREP does, where it was `exchange.failed` (kernel decision 1965).
- **A 2D offset that closes up now fails, saying so, instead of throwing out of `Operations.Offset`** ("leaves nothing: the shape closes up at that distance", `modeling.offset-failed`), and a face that closes up is no longer an empty success. **A shape offset inwards past a waist gives each piece,** a dumbbell its two discs, where it threw. A face of several that closes up is left out with a warning. **A hole whose offset fails now fails the offset,** where it was silently left out (kernel decisions 1956 and 1957; the kernel's `docs/offset2d-survey.md`).
- **`Offset3D` and `Hollow` of a cone with its apex, inwards with round joins, now give the right solid,** made with mitres, with a warning that `Operations.Offset` returns as `offset.join-changed`; before, `Offset3D` gave a shape with no solid in it, and `Hollow` failed. **An offset or hollow solid that comes out nonsense now fails, holding the shape,** where it gave a volume of 2e100, or a repair that filled the wall, as a success (decisions 1947 and 1948).
- **`MeshTolerances.ControlAllSurfaces` has gone** (a breaking change): a mesh keeps to `Linear` on every kind of surface without it, by default, with no more triangles (kernel decision 1954). Remove it from a constructor or `with`; nothing else changes.
- **`Solid.Extrude` along the profile's plane and `Solid.MakeLoft` of sections in one plane now fail,** where they gave a solid of no volume.
- **A loft whose recovery runs out of memory says so,** rather than that it couldn't be recovered (kernel decision 1943).
- **Round all of a cube's edges to half its side and get a sphere, all of a bar's for a capsule,** and likewise slanted ends, a chain round a top, and an L's top. `MaxFillet` gives the radius that just fits, where it gave a little less.

- **Round a disc's rim to its full height, make a full round, a hemisphere or a sphere from a short cylinder:** these used to fail, and now give exact tori and spheres.

- **A fillet too large for a circular edge, such as a cylinder's rim, says what fits,** and `MaxFillet` doesn't try above it.

- **`Center` and `Plane(face)` are exact for a planar face bounded by lines and circles,** and far quicker, so the last digits of what's built on one can change.
- **An extrusion with nothing to merge skips its clean,** with the same shape and order, for a quarter to a half fewer bytes (the kernel's `docs/performance.md`).
- **A fillet that can't fit fails at once and says what does,** where it could take seconds; a radius a hair from the limit, either way, is the limit. `MaxFillet` gives the same answers with fewer tries (the kernel's `CHANGELOG`).

## 0.3.0

- **Bento's examples recalculate about 4.6 times as fast as at 0.2.0, with 72% fewer bytes:** 265 ms from 1,211 ms, and 126 MB from 450 MB, with ReadyToRun (the kernel's `docs/performance.md`).
- **Recalculation and a parallel round are about a fifth quicker, with about a fifth fewer bytes,** on Bento's examples, with the same shapes and meshes (a loaded machine). `Volume` and `Area` are exact on planar faces, so they can differ from before in their last digits.
- **`Volume` of a compound counts its solids at any depth,** and a compsolid's; a box in three nested compounds had a volume of 0.
- **`&` no longer returns an invalid solid** when a clean would spoil its good result.
- **Equal cylinders that nearly cross are right,** and a failing fillet fails sooner (the kernel's `CHANGELOG`).
- **Fillets and chamfers that just fit work:** radius 10 on one edge of a 10 mm cube gives the quarter cylinder it should, as do two fillets that meet on a face and a chamfer of a face's whole width, on straight edges between planes. A radius that's too large says so and says what fits, in place of "no starting solution". `MaxFillet` finds such a limit exactly, and no longer throws on a cylinder's rim when its last try fails (decisions 1847 to 1850).
- **A modelling call can be stopped:** inside `using (Kerf.Cancellation.Use(token))` every operation obeys the token, operators and constructors included (`docs/11t-bento.md`).
- **What used to end the process is a failure:** an assembly or compound nested more than 64 levels, which died at 300 to 3,000; a long loop of moves, which now also stays linear; and files nested too deep.
- **Requests too large to be meant fail at once:** a pattern of more than `LocationList.MaxCount` (10 million) locations, a tessellation of more than 10 million triangles.
- **A Boolean whose result is proved wrong fails, carrying the shape:** a cut larger than its object, a fuse smaller than its larger input, a solid inside out in the result, an empty common of solids that overlap, and the like, which used to be a valid shape with the wrong answer. As for an invalid result, `#VALUE!` in a cell and `ModelingDiagnostics.TryGetInvalid` for the shape (kernel decisions 1860 to 1868).
- **Areas and volumes are integrated precisely (a bug fix; results change):** `Area`, `Volume`, `ComputeVolume`, and sorting and grouping by them, to a millionth of each face's contribution, and the moments of inertia to 1e-9. OCCT's default of a fixed number of points was 6.5e-5 out on an introductory example, and can be 3.7% out on swept and B-spline faces. Over Bento's eleven examples this costs no more. `Center()` and `new Plane(face)`'s origin are on the precise path too, at 1e-9: a curved wall's centre was a whole unit out on a part 100 across.
- **A partial torus is a slice of the tube (a bug fix; results change):** `new Torus(…, minorStartAngle, minorEndAngle)` and `Solid.MakeTorus` close the arc of the section with a straight line. They used to make OCCT's solid under the arc, closed by flat discs to the axis: 210.6 and not 53.5 for the outer half with R = 5, r = 1.
- **A default sweep that fails tries another frame:** the Frenet frame, then the discrete one, as long as the result is valid (OCCT #1630). The operation's result carries a warning (`ModelingDiagnostics.SweepWarning`) naming the frame used; a shape's own `Solid.Sweep`, `Face.Sweep` and `Shell.Sweep` raise it through `Warnings`.
- **A sweep that encloses no volume fails and says why:** a `SweepMode` direction square to the path, or a path in the section's plane, gave a "valid" solid of no volume.
- **`OneD` and `TwoD` have gone from the public API:** `edge.ConnectedEdges(parent)`, `edge.ConnectedFaces(parent)` and `Wire.Combine(edges, tolerance)` replace them (its default tolerance is 1e-9, not 1e-6); `SortWiresByBuildOrder` is internal.
- **Typed parameters where there were `object`s:** a small `SweepMode` for `Solid.Sweep` and `SweepMulti` (a `Vector3D`, `Direction3D`, `Wire` or `Edge` converts to one), `CurveLimit` for `edge.TrimToOther`, `CurveLimit` for `shape.Intersect` too, and overloads of `FindIntersections`, `FindIntersectionPoints` and `ShapeOf`. The wrong type now fails to compile.
- What Bento has to change: [docs/answers-bento.md](docs/answers-bento.md).
- **Lengths are true (a bug fix; results change):** `Length`, `PositionAt` and the kernel's `LengthBetween` and `ParameterAtLength` were up to 1.5% out on uneven curves, as OCCT's are: an ellipse of 10 by 1 measured 41.24 for 40.64, and half way along a symmetric curve wasn't its middle (decision 1768).
- **Bugs that tests of their own found (unit 11J):** `BoundingBox` of a sketch off XY stays where the sketch is; `ProjectPoints` accepts a plane's own origin; `ParseNaca4` refuses five-digit and malformed codes; `(Solid)new Box(...)` works. **These now throw `ArgumentException`:** a scale by zero, unless the shape has no extent on that axis (was a collapsed shape); `Revolve` with an arc of 0 (was a full turn); `Torus` with a minor circle reaching its axis (was a solid through itself). Decisions 1769 to 1774.
- **No operation reports success for an invalid result (breaking).** A Boolean, sweep, loft, offset, fillet or chamfer whose result isn't valid fails
  with `result.invalid`, and the message says why; a sweep's "invalid solid" warning and `modeling.fillet-failed` for an invalid fillet are now this.
  `TryGetInvalid` on a result, or `ModelingDiagnostics.TryGetInvalid` on what a shorthand threw, gives the shape. A clean that would spoil a good Boolean is
  left out, with a warning. `docs/11r-bento.md` says what this means for a cell (decisions 1742, 1791 to 1796).
- **Names, cleaned up (no results change; `docs/clean-up-bento.md` lists what Bento changes):** every object's height is `Height` (was `BoxHeight`,
  `RectangleHeight`, `ConeHeight`, `CylinderHeight`, `TrapezoidHeight`, `SlotHeight`). `Polygon.Pts` is `Points`. `StlExportOptions` says
  `LinearDeflection` and `AngularDeflection`, as the glTF and 3MF options do. `DPrism` is `DraftPrism`. `GeomAdaptor()` is `AsCurve()` on edges and
  wires and `AsSurface()` on faces. `Triangle`'s parameters are `sideA` to `sideC` and `angleA` to `angleC`, as its properties are, and
  a few other parameters have full names (`trsf` → `transform`, `lefthand` → `leftHanded`).
- **Gone:** `SlotArc`, deprecated: use `SlotCurve`. `TopologyUtils` and `OneD.OffsetTopodsFace` are internal.
- **Quicker to open:** the first use in a process takes about a third less time (745 ms to 509 on Bento's examples), for packages about 20% larger. Results don't change. Grouping by a measure no longer boxes its keys.
- **`MeshTolerances.ControlAllSurfaces`,** off by default, and its documentation no longer promises a maximum deflection: a long fillet can stray from it.

- **`shape.BoundBox()` is now `shape.Bounds()`,** beside the kernel's `BoundingBox()`, which has a different default. Its `tolerance`
  argument, which did nothing, has gone.
- **STEP's header names Kerf:** `Kerf.Modeling` as the originating system, and the kernel's other changes.
- **Messages in Kerf's terms:** `Plane`'s and the shapes' messages no longer name OCCT's types.
- **`StepExportOptions.CleanDuplicates`** merges exactly equal entities when writing STEP. Off by default.
- **Faster recalculation:** `Extrude` until a surface no longer measures exact distances when bounds settle which surface it is, and
  `MeshTolerances.For` is about ten times quicker on filleted parts. Results don't change.
- What Bento has to change: [docs/11l-bento.md](docs/11l-bento.md).

## 0.2.0

The first release as Kerf.Modeling, replacing `Build123d` and `Build123d.OcctNet`. Every name and most signatures changed from the `OcctNet.*` and `Build123d` packages, and there's no compatibility
layer. Before 1.0 a minor version may break the API again.

- **One set of shapes and values:** shapes are the kernel's structs, with build123d's conveniences as extension members;
  `Part`, `Sketch`, `Curve` and `Assembly` are the modelling objects; points, vectors and boxes are the kernel's
  (`docs/one-set-of-shapes.md`).
- **A .NET API:** no Python conventions, typed options, and selectors in .NET's terms.
- **Results:** operations, importers and exporters return `Result`; operators throw.
- **Managed only:** it runs on Kerf.Kernel's public API, with no native backend and no Schematiq.Collections.
- **Images:** SVG and PNG through the kernel.

The units, oldest first:

- Kerf's unit 10B: `Build123d` calls OCCT.NET's types directly, under OCCT's names: OCCT.NET's structs, nothing
  disposed. `Build123d.OcctNet` (the generated layer that gave OCCT.NET the native binding's API) is gone, and so is the
  native backend (`Build123d.Occt`, its shim, bindings, generator and native build, `tools/pack.ps1`,
  `-p:Build123dBackend`). `Build123d` builds against the repository's kernel only: `UseOcctNetPackages` and
  `OcctNetVersion` are gone, as it uses kernel members the published packages don't make public.
- Kerf's unit 10E: the package and assembly are `Kerf.Modeling`, the namespace `Kerf.Modeling` (was `Build123d`), over the
  renamed kernel (`Kerf.Kernel.*`): the kernel types it shows are the kernel's new names (`Kerf.Geometry.Point3D`,
  `Kerf.Topology.Shape`…). Its own classes keep their names (`Shape`, `Edge`, `Box`…) until unit 10M merges its shapes
  onto the kernel's. No behaviour changes.
- Kerf's unit 10F: a failure in the kernel says what was being done again, as it did before 10B: the primitives,
  lofts, extrusions, revolutions, sweeps, thickening, triangulation and Booleans throw a `Kerf.KerfException` whose
  message starts with the operation ("box 0.0 × 1.0 × 1.0 failed: …", "extrude until / extrude failed: …"), whose
  diagnostics are the kernel's (a failed Boolean's alerts, with their codes and shapes) and whose inner exception is the
  kernel's own (OCCT.NET's exception type before). A STEP file that can't be read keeps its `ArgumentException`, with
  the exchange status's message. The 2D chamfer's history is read without an exception per vertex.
- Kerf's unit 10H4: `Fix`, the 2D chamfer and `FixDegenerateEdges` hand the shape to ShapeFix directly instead of a
  private copy: the kernel's healing no longer writes into its input, so the results share what wasn't fixed. Results
  are otherwise as before.

- Kerf's unit 10J: the kernel's `NCollection_Map` is `HashSet<T>`; the two places the layer used it (`ShapeHistory`,
  `Wire`) follow. No behaviour changes.
- Kerf's unit 10H3: the kernel's extrusions, revolutions, sweeps and lofts no longer copy their inputs. Results are
  as before: extruding a face taken from another part gives a solid that shares the face, its edges and vertices with
  the part, which stays unchanged (new tests: `ConstructionInputsUnchangedTests`).
- Kerf's unit 10H5: fillets, chamfers, offsets, shells, thickenings and drafts no longer copy the part at the kernel's
  entry: the results share the faces the operation left alone, and the part is never written. Results are otherwise as
  before.
- Kerf's unit 10K1: `Face.MakeSurfacePatch` with `ContinuityLevel.C2` constraints works (the kernel's MakeFilling threw
  on G2), and `C1` keeps meaning tangent continuity.
- Kerf's unit 10H6: triangulating a part no longer copies it in the kernel: the mesh is written in a working overlay,
  and copying it out allocates less than half what it did (the normals go straight into the buffer).
  `ShapeMeshTests.ABigMeshComesOutQuickly` checks the allocation and the best of five runs instead of one timing, which
  failed on loaded machines. Results are as before.
- Kerf's unit 10J2: the kernel's `NCollection_DataMap`, `NCollection_DynamicArray` and indexed maps are `Dictionary`,
  `List`, `IndexedSet` and `IndexedMap`; the layer's uses (`Vertex`, `OneD`, among others) follow. No behaviour changes.
- Kerf's unit 10K2: `Face.Chamfer2D` chamfers the face with the kernel's MakeFillet2d again, as build123d did before it
  worked around OCCT's merging of a holed face's wires into one (the kernel keeps them apart now): a chamfer on a face
  with holes is one operation, and its history comes from the kernel. `Face.Fillet2D` keeps build123d's wire-by-wire
  fillet.
- Kerf's unit 10L1: the kernel's geometry and topology getters became properties (`X`, `Direction`, `Type`,
  `Placement`…) and `Distance`/`Angle` became `DistanceTo`/`AngleTo`; the layer's call sites follow, rewritten by
  the same tool. The layer reaches the kernel's now-internal engine through `InternalsVisibleTo` until 10M. No
  behaviour changes.
- Kerf's unit 10L2: the kernel's `GlueMode`, `FilletShape`, `OffsetMode`, `TransitionMode` and `ParametrizationType`
  moved into its public namespaces (`GlueMode.GlueOff` is `GlueMode.Off`); the layer's call sites follow, rewritten by
  kerf-rename. No behaviour changes.
- Kerf's unit 10L3: STEP is written and read, and STL, glTF and 3MF written, through the kernel's public
  `Kerf.Exchange` (`Step`, `Stl`, `Gltf`, `ThreeMf`, `ModelNode`), and `Triangulate` meshes through `Kerf.Meshing`'s
  `Mesher`, which meshes in a working overlay instead of a private copy. The files are byte for byte as before (the STEP
  native references pass unchanged). The STL and glTF readers and BREP import keep their glue until 10M.
- Kerf's unit 10K4: the kernel's 2D constraint solvers are right, so the constrained arcs and lines use their
  tangency points as given: no parameter offset for enclosed solutions, no re-intersection for tangent and oriented
  lines. Constrained arcs tangent to three curves now work on free-form curves (the third tangency threw). Two
  identical circles raise "Unable to find common tangent line(s)" (they gave no lines).
- Kerf's unit 10M1: the layer calls the kernel's public API alone (the kernel gives it no `InternalsVisibleTo`), and
  its public API shows no engine type: `Vector(Xyz)`, `ToGpXyz`, `Color(ColorWithAlpha)`, `ToQuantityColorRgba`,
  `BoundBox.FromBndBox`, `OrientedBoundBox.FromBndObb`, `ShapeHistory.FromBoolean`, `FromUnify`, `FromSewing` and
  `FromAlgorithm(MakeShape)` are gone or take the kernel's public types (`ToKerfColor`, `FromBoundingBox`,
  `FromOrientedBox`, `FromHistory(Kerf.Topology.ShapeHistory)`); `Edge.GeomAdaptor()` and `Wire.GeomAdaptor()` return
  the kernel's `EdgeCurve` and `WireCurve`. `Meshed` is gone (the kernel never stores a mesh on a shape). Numbers print
  as .NET's invariant text ("1", not Python's "1.0") and `ToString(format)` takes .NET formats ("G6", "F2"); `Repr()`
  is gone. A kernel failure is still a `KerfException` in context; an argument the kernel refuses first is one too
  (`kernel.invalid-argument`), and BREP data that isn't BREP is `exchange.malformed`. STL, glTF and BREP are read
  through `Kerf.Exchange`. Results are unchanged: volumes, face counts, the STEP references byte for byte, the
  Python-reference tests at their level. `docs/10m1-bento.md` lists the members Bento sees renamed or removed.
- Kerf's unit 10M2: the public API is redesigned for .NET; `docs/10m2-bento.md` lists every member renamed, removed or
  retyped, and `docs/name-map.md` maps Python build123d to the new names. Selections are typed extension methods on any
  sequence of shapes, beside LINQ (`Where(GeomType.Plane)`, `ParallelTo(Axis.Z)`, `OrderBy(Axis.Z)`,
  `GroupBy(ShapeKey.Area)`, LINQ's `Last()`); the string selectors, the list operators and `First`/`Last` properties
  went. A Part, Sketch or Curve combines into its own class (`Part + Shape` is a `Part`; `Add`, `Subtract`, `Common`),
  and `Mirror`, `Scale`, `Split`, `Offset` and `Sweep` are typed for them. `Extrude`, `Sweep`, `Offset` and `Thicken`
  take options records (`Operations.ExtrudeOptions`…), and an extrusion up to a target is its own overload. Expected
  failures are `KerfException`s with codes (`ModelingDiagnostics`), or `Result<T>` from the `Try` forms
  (`TryFillet`, `part.TrySubtract`…); `DraftAngleError` went; null inputs throw `ArgumentNullException`; messages are
  .NET sentences. `Mode`, the tuple conversions (`new Vector(1, 2, 3)`, `new Alignment(x, y)`, `new Tangent(edge,
  tangency)`), `%`, `^` and `&` on geometry went. `PySet`, `PyComparer` and `PyMath` are .NET (`PointOrder`,
  `KeyComparer`, `Numerics`) with the same results. `ToGp…` are `ToPoint3D` and the kernel's other names, `Wrapped` is
  `KernelShape`. Results are unchanged: volumes, face counts, the STEP references, the Python-reference tests.
- Kerf's unit 10M3: no `KerfException`. `Operations`' `Fillet`, `Chamfer`, `Extrude`, `Loft`, `Revolve`, `Sweep`,
  `Offset`, `Thicken` and `Draft`, the `Add`, `Subtract` and `Common` of a Part, Sketch or Curve, and the importers
  return `Result<T>`; the `Try` forms went. The operators, the objects' constructors and the topological shapes' own
  methods return the value, as the shorthand for inputs known to work, and throw `InvalidOperationException` with the
  same message on failure. A failed thickening, solid offset or unrecoverable loft is a failure with a code
  (`modeling.thicken-failed`, new; `offset-failed`; `loft-failed`), and data an importer can't read the exchange's
  diagnostic, where they were exceptions. Results are unchanged. `docs/10m3-bento.md` lists what changed for Bento.

Phase 10 (part): no Schematiq.Collections (unit 10P1).
- `ShapeList<T>` holds an `ImmutableArray<T>`, and the package no longer depends on Schematiq.Collections. No public signature
  changed, and results are the same; `Add` and `AddRange` now copy the list. `docs/10p-bento.md` lists what changed for Bento.
- Kerf's unit 10P2: the exporters return `Result` with the exchange's diagnostics, where they returned `bool` and threw,
  and take options records (`StepExportOptions`, `StlExportOptions`, `GltfExportOptions`, `ThreeMfExportOptions`). The
  kernel's values refuse misuse with .NET's exceptions, which the layer reports as before. KERF0003 now covers the layer,
  and finds nothing. Results are unchanged. `docs/10p2-bento.md` lists what changed for Bento.
**Tests (unit 10P3).** Every public member runs in a test (`PublicMemberTests`). The packaging test is `ExtensionLoadTests`, reading `KERF_MODELING_LIB`.

**One set of shapes (unit 10Q, question 56).** The layer uses the kernel's shapes: no `Shape`, `Vertex`, `Edge`, `Wire`, `Face`, `Shell`, `Solid`, `Compound` or `ShapeType` of its own, and its conveniences are extension members on the kernel's structs. `Part`, `Sketch`, `Curve` and the new `Assembly` derive from `ModelShape`, which carries the label, colour, construction flag and history. A list remembers what it was selected from (`Origin`); what needed a parent reads that or takes it as an argument. `Color` is the kernel's (`ColorExtensions`: `Color.Parse`, `FromCode`, `Rgb`). `ShapeHistory` is `ModelHistory`. `Shape.ProjectFaces` no longer throws where a projection is a shell. Results are unchanged. `docs/one-set-of-shapes.md` is the design, and `docs/10q-bento.md` lists every change. `Vector`, `BoundBox` and `Matrix` are still the layer's, for the reasons there.

**One set of values (unit 10Q2).** `Vector`, `BoundBox`, `Matrix` and `Tangency` went, for the kernel's `Point3D`, `Vector3D`, `Direction3D`, `BoundingBox`, `GeneralTransform3D` and `Tangency`, with extension members. A position is a point, an offset a vector; the tolerance is `IsNear` and `PointComparer`. On a struct, `Edges()` and the rest are the selection, as on a `Part`, and `IsClosed` means closed. `IsUnbounded` is `IsInfinite`. A file importing every namespace qualifies nothing common. Results are unchanged, to the byte on Bento's examples. `docs/10q2-bento.md` lists what changed for Bento.

## 0.1.0

- OCCT's failures reach the caller as OCCT.NET's exceptions (`Standard_Failure` and its subclasses, with `OcctType`),
  until results replace them: `OcctException`, `OcctContext` and the "… failed:" prefix are gone. No more native
  faults or memory pressure (`Extras.AddMemoryPressure`, `MemoryPressureOf`).
- A wire's `Triangulate` and `TriangulateTree` work: they threw `InvalidCastException`.
- `Wire.Fillet2D`'s history matches native's on OCCT.NET: the fillet records the finished wire's edges, not each edge
  MakeWire returned on the way, which OCCT.NET may since have replaced in a copy (`Fillet2DTests.FilletRecord`).
- `ShapeList<T>` is over Schematiq.Collections (`ISchematiqList<T>`, 1.0.0-beta.1 from nuget.org), the version Bento
  ships, in place of Bento.Collections 0.4.0; the local feed and `tools/pack-bento.ps1` are gone.
- OCCT.NET is the default backend, from its packages on nuget.org (`OcctNetVersion`, 0.1.0-preview.3), or from an
  OCCT.NET checkout's projects with `-p:OcctNetRoot=<checkout>/`. A fresh clone builds and tests with `dotnet test`.
  Native OCCT is opt-in with `-p:Build123dBackend=Native` (into `bin-native`, `obj-native`), kept as the reference
  OCCT.NET's oracle compares against, and no longer published; `tools/pack.ps1` packs it locally, as `0.1.0-native`,
  for its load-context test only. `Build123dNativeRoot` takes the native build from another checkout.
- A shape log for the differential run (OCCT.NET's unit 9D2): with `BUILD123D_SHAPE_LOG` naming a folder, every new
  kernel shape a `Shape` wraps is written there as BRep text, one file per test, with the build123d call that made it
  and a digest of its vertices' exact points. Off, it costs one static field read; on, it only reads the shapes. Run
  the suite one test at a time with it (`-- xUnit.ParallelizeTestCollections=false`); OCCT.NET's
  `tools/b3d-differential.ps1` runs it on both backends and compares the logs.
- A spike: `-p:Build123dBackend=OcctNet` builds `Build123d` on OCCT.NET, the managed port of OCCT, with no native
  libraries (`src/Build123d.OcctNet`, generated by `tools/generate-occtnet.ps1`). Native OCCT stays the default.
  On OCCT.NET's phase 7, 3D fillets, chamfers, offsets, thickening, drafts and `BRepFeat` (extrusion until, split by
  perimeter) are forwarded too; what OCCT.NET hasn't ported (STEP) throws `NotSupportedException`.
- Import and export, as build123d's `importers.py` and `exporters3d.py`: `Importers.ImportBrep`, `ImportStep`,
  `ImportStl`, `ImportGltf` and `Exporters3D.ExportBrep`, `ExportStep`, `ExportStl`, `ExportGltf`, `Export3mf`. Streams
  first, file paths on top; `ImportLimits` for hostile data; cancellation. STEP on both backends, written byte for byte
  as native OCCT writes it and read to the same shapes, without names, colours or assemblies yet. STL, glTF and 3MF
  on the OCCT.NET backend only, over OCCT.NET's writers and readers.
- The OCCT.NET backend forwards `STEPControl_Reader` and `Writer` (OCCT.NET's phase 8): no class throws "not yet
  ported" any more. It references `OcctNet.DataExchange`.
- STEP's names, colours and assemblies on the OCCT.NET backend, as build123d's `import_step` and `export_step`, through
  OCCT.NET's STEPCAFControl and its assembly tree (`Extras.ReadStep`, `WriteStep`, `StepKeepsAssemblies`). A STEP
  stream that refers to other files is refused. Natively STEP stays shapes alone (XCAF isn't bound).
- `BoundingBox()` bounds faces holding only triangles (STL, glTF) by their triangles, rather than giving an empty box.
- `IntroductoryExamplesTests`: the 37 introductory examples that need no text, in algebra mode, checked against
  native OCCT's volumes and face counts.
- The native `TopoDS_Iterator` keeps the shape it iterates alive. OCCT 8's iterator holds no reference to it, so a
  shape reachable only through its iterator could be finalized, and its children freed, mid-iteration.

- Licensed under Apache-2.0.

The first packages, for Bento's 3D-models extension.

- Geometry: Vector, Axis, Plane, Location, Rotation, Matrix, Color, BoundBox.
- Topology: Shape, ShapeList and Vertex through Compound, with selectors and history.
- Objects and operations in algebra mode: the part, sketch and curve objects, location lists, and the
  generic, part and sketch operations (not yet `insert`, `add`, `make_brake_formed` or text).
- Native libraries for Windows x64 only.
- Operations no longer change their inputs or the geometry those inputs share, and can run concurrently
  on shared shapes:
  - meshing works on copies (`Shape.Mesh` is replaced by `Meshed`, which returns a meshed copy);
  - booleans run non-destructive;
  - ShapeFix, loft and tapered extrusion work on copies.
- Warnings are collected by `Warnings.Capture()` scopes, which replace the static `Warnings.Raised` event.
- `Shape.Triangulate` gives a structured, immutable `ShapeMesh` for viewers and picking:
  - face meshes, with nodes shared within each face, surface normals, outward winding and the surface type;
  - edge polylines, taken from the face meshes, with the curve type;
  - vertices.
  Each list is in the order of `Faces()`, `Edges()` and `Vertices()`, and the whole mesh is copied out of
  the kernel in bulk. `MeshTolerances.For(shape)` gives tolerances in proportion to the shape.
  `TriangulateTree` gives the assembly tree, with labels, colours and locations, meshing each instanced
  geometry once.
- Native faults on Windows come back as typed `OcctException`s on any thread (`IsFault`). OCCT failures
  say what was being done (`OcctContext.Doing`, `OcctException.Operation`). Failed booleans name OCCT's
  alerts.
- New results tell the GC about their native memory (`GC.AddMemoryPressure`). Triangulation frees its
  temporary native mesh at once.
- Reading BRep data rejects truncated, garbled and overlong input instead of hanging or overrunning a
  buffer.
- Selectors take build123d's `property` arguments by name (`FilterBy("IsClosed")`, `FilterByValue("Radius", 5)`,
  `SortBy("Length")`, `GroupBy("Area")`), and `FilterByValue(SortBy, value)` takes a measure.
- `Selector`: a selection as plain values that can be kept and applied again. `Selector.For` finds the
  simplest selectors for a picked face, edge or vertex.
