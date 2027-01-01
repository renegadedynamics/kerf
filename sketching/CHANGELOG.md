# Changelog

All notable changes to the Kerf.Sketching package. It is versioned with Kerf from 0.8.0, its first release (decision
2538; its previews were 0.1.0-preview.N), and depends on Kerf.Modeling. Versions follow [SemVer](https://semver.org); before 1.0 a minor version
may break the API.

## 0.14.0

No API changes of its own: it depends on Kerf.Modeling 0.14.0, and so takes its changes (see Kerf.Modeling's CHANGELOG). A
closed `Spline` of Kerf.Modeling changes shape; those of a constrained sketch don't.

## 0.13.1

No changes of its own: 0.13.0's code, depending on Kerf.Modeling 0.13.1, and so taking its fixes (see Kerf.Modeling's
CHANGELOG).

## 0.13.0

No API or code changes of its own: 0.12.1's behavior, depending on Kerf.Modeling 0.13.0, and so taking its changes (see
Kerf.Modeling's CHANGELOG). Three codes it already gave are now in the list of diagnostics: `sketching.unsatisfied`,
`sketching.degenerate` and `sketching.projection-degenerate`.

## 0.12.1

No changes of its own: 0.12.0's code, depending on Kerf.Modeling 0.12.1, and so taking its two fixes (see
Kerf.Modeling's CHANGELOG).

## 0.12.0

0.12.0 gives a sketch's points and curves tags that carry on to the faces made from it, and points found on a curve
after each solve. A sketch solves as before, to the bit. Its argument exceptions are Kerf's own types, the caller's by
`Diagnostic.Whose` (see Kerf.Modeling's CHANGELOG). Each entry under "In detail" names its decision.

### New

- **Tags:** `ConstrainedSketch.Tag`, `Untag` and `Tags`; `SketchSolution.ToCurve()` makes the solved edges into one
  Kerf.Modeling `Curve` carrying them, for `Operations.FindRegions` to carry on to the faces; the warning
  `sketching.tag-not-on-curve`.
- **Points found after solving:** `ConstrainedSketch.PointAlong` and `PointBetween`, by arc length, taking no part in
  the solve; `SketchSolution.DerivedPosition(id)` asks without throwing; the warning `sketching.derived-point-failed`.

### Breaking changes

- **Argument exceptions:** what Kerf.Sketching throws for a bad argument is its own type, derived from
  .NET's argument exception it was, with the same message, so code catching those still catches it; `Diagnostic.Whose`
  calls it `Whose.Caller`. Only a test of the exact type sees the change: use `Assert.ThrowsAny`, or test `Whose`.

### In detail

- **Tags on a sketch's points and curves** (decision 3405): `ConstrainedSketch.Tag("seam", "bottom.start")`,
  `Untag` and `Tags`, kept through every change and solve. `SketchSolution.ToCurve()` (and `ToCurve(ids)`) makes the
  solved edges into one Kerf.Modeling `Curve` carrying them, a curve's tag on its edge and a point's on the vertex of
  every edge end joined to it by `Coincident`, for `Operations.FindRegions` to carry on to the faces; made once, so
  asked again it is the same object. `SketchEdge.Tags` gives an edge's own, only to read: `Edges()` carry no tags into
  `FindRegions`; give it `ToCurve(ids)`. A tag with nothing to be on (a center, a
  spline's inner control point, a curve left out) is a warning, `sketching.tag-not-on-curve`, with the tag and the
  point or curve as its ids.
- **Points found after solving** (decision 3417; the guide's section 10, "Points found after solving"):
  `ConstrainedSketch.PointAlong(id, curve, fraction)` and `PointBetween(id, curve, from, to, fraction)` add a point found
  on a curve by arc length after each solve, given by `Position` and `GlobalPoint`, taking no part in the solve (the
  solution is the same with or without them) and `DerivedPoints` lists them. Tagged, it is a tagged point of
  `ToCurve()`'s curve, for `FindRegions` to carry on. One whose ends aren't on the curve once solved is the warning
  `sketching.derived-point-failed`, and `Position` or `GlobalPoint` of it throws `InvalidOperationException`, saying
  why; `SketchSolution.DerivedPosition(id)` asks without throwing, a `Result<Point2D>`.

## 0.11.0

0.11.0 is the API release, the one rename before 1.0. The public names follow one set of rules (the full list, old to
new, is `docs/name-map/renames/0.11.0.tsv`), angles are `Kerf.Geometry.Angle` and frames the kernel's `Frame3D`. A
sketch solves as before, to the bit, and no code string changes. To upgrade, rebuild against the new names and write
angles as `Angle.FromDegrees(d)`. Each entry under "In detail" names its decision.

### New

- **Angles and distances apart:** `SketchConstraint.Distance` and `Angle`, `SketchMeasure` (what
  `SketchSolution.Measure` returns) and `WithValue(id, Angle)`.

### Breaking changes

- **The names:** `SketchCodes` is `SketchingDiagnostics`; `SketchSolution.Issues` is `Diagnostics` and `MaxResidual`
  `MaximumResidual`; `SketchSolveOptions.OtherAnswerWithin` is `AlternativeSolutionDistance` and `Drag` `Drags`; an
  ellipse's `Major` is `MajorAxisEnd`; `WithDriven` is `AsDriven`; `Sweep` is `SweepAngle`; `IsImage` is `IsCopy`.
- **Angles:** `Angle`, `Rotated` and `SweepAngle` take an `Angle` named `angle` (was `degrees`, a `double`);
  `SketchConstraint.Value` and `SketchMeasure.Value` are split into `Distance` and `Angle`; `SketchArc.SweepAngle` is an
  `Angle`, in [0°, 360°). `WithValue(id, double)` refuses an angle's constraint, naming it: give an `Angle`.
- **Frames:** `new ConstrainedSketch(Frame3D.XZ)` takes a `frame` (was `plane`, Kerf.Modeling's `Plane`), and
  `ConstrainedSketch.Frame` and `SketchSolution.Frame` were `Plane`. A frame made from a face isn't rounded to 14
  places.

### Performance

- **Against 0.10.0:** the release bench has no row of its own for the solver; a sketch's faces are made by Kerf.Modeling,
  whose changes are in its CHANGELOG.

### In detail

### The public rename (unit R1)

The public names follow one set of rules (the rename specification, `docs/name-map/`): American spelling, one name per
concept, no OCCT protocol or abbreviation, `Minimum`/`Maximum` for a value's extremes, `…Kind` for classifying enums,
participles for copies, and one holder per area for the diagnostic codes, each code's string its holder's prefix and its
name in kebab case. **Nothing that is persisted changes:** no file format holds a Kerf name; Swarf's files hold its own keys.
The full list, old to new, is `docs/name-map/renames/0.11.0.tsv` (parameters included); the table below has this package's
types, members, enum members and codes. Every public name is in `docs/name-map/public.tsv`, with OCCT's and build123d's.

What changes: `SketchCodes` is `SketchingDiagnostics`; `SketchSolution.Issues` is `Diagnostics` and `MaxResidual`
`MaximumResidual`; an ellipse's `Major` is `MajorAxisEnd`; `WithDriven` is `AsDriven`. No code string changes.

Migration, old to new:

| Kind | Old | New |
|---|---|---|
| Type | `Kerf.Sketching.SketchCodes` | `Kerf.Sketching.SketchingDiagnostics` |
| Member | `Kerf.Sketching.ConstrainedSketch.Sweep` | `SweepAngle` |
| Member | `Kerf.Sketching.ConstrainedSketch.WithDriven` | `AsDriven` |
| Member | `Kerf.Sketching.SketchConstraint.IsImage` | `IsCopy` |
| Member | `Kerf.Sketching.SketchEllipse.Major` | `MajorAxisEnd` |
| Member | `Kerf.Sketching.SketchEllipseArc.Major` | `MajorAxisEnd` |
| Member | `Kerf.Sketching.SketchSolution.Issues` | `Diagnostics` |
| Member | `Kerf.Sketching.SketchSolution.MaxResidual` | `MaximumResidual` |
| Member | `Kerf.Sketching.SketchSolveOptions.Drag` | `Drags` |
| Member | `Kerf.Sketching.SketchSolveOptions.OtherAnswerWithin` | `AlternativeSolutionDistance` |
| Enum member | `Kerf.Sketching.SketchConstraintKind.Sweep` | `SweepAngle` |
| Code property | `Kerf.Sketching.SketchCodes.Ambiguous` | `Kerf.Sketching.SketchingDiagnostics.Ambiguous` |
| Code property | `Kerf.Sketching.SketchCodes.Conflicting` | `Kerf.Sketching.SketchingDiagnostics.Conflicting` |
| Code property | `Kerf.Sketching.SketchCodes.Degenerate` | `Kerf.Sketching.SketchingDiagnostics.Degenerate` |
| Code property | `Kerf.Sketching.SketchCodes.Flipped` | `Kerf.Sketching.SketchingDiagnostics.Flipped` |
| Code property | `Kerf.Sketching.SketchCodes.LineShrunk` | `Kerf.Sketching.SketchingDiagnostics.LineShrunk` |
| Code property | `Kerf.Sketching.SketchCodes.NotConverged` | `Kerf.Sketching.SketchingDiagnostics.NotConverged` |
| Code property | `Kerf.Sketching.SketchCodes.OtherAnswerNear` | `Kerf.Sketching.SketchingDiagnostics.OtherAnswerNear` |
| Code property | `Kerf.Sketching.SketchCodes.ProjectionDegenerate` | `Kerf.Sketching.SketchingDiagnostics.ProjectionDegenerate` |
| Code property | `Kerf.Sketching.SketchCodes.Redundant` | `Kerf.Sketching.SketchingDiagnostics.Redundant` |
| Code property | `Kerf.Sketching.SketchCodes.SideChosen` | `Kerf.Sketching.SketchingDiagnostics.SideChosen` |
| Code property | `Kerf.Sketching.SketchCodes.SuspectedConflict` | `Kerf.Sketching.SketchingDiagnostics.SuspectedConflict` |
| Code property | `Kerf.Sketching.SketchCodes.Unsatisfied` | `Kerf.Sketching.SketchingDiagnostics.Unsatisfied` |

### Angles are `Angle` (unit ANG)

Kerf.Sketching takes and gives `Kerf.Geometry.Angle` where it took and gave degrees, and solves as it did: the solver is
given the angle's degrees, the number the sketch held before, so a sketch made in degrees solves to the bit (decision
3015).

- `Angle(id, first, second, Angle angle)`, `Rotated(id, copy, original, center, Angle angle, multiplier)` and
  `SweepAngle(id, arc, Angle angle)`: the parameter is an `Angle`, named `angle` (was `degrees`).
- `SketchConstraint.Value` is split: `Distance` (millimeters) and `Angle` (for `Angle`, `SweepAngle` and `Rotated`).
- `SketchMeasure(Id, Distance, Angle)`, likewise; `SketchSolution.Measure(dimension)` returns a `SketchMeasure`.
- `WithValue(id, Angle)` is new; `WithValue(id, double)` refuses an angle's constraint, naming it.
- `SketchArc.SweepAngle` is an `Angle`, in degrees in [0°, 360°).

| Kind | Old | New |
|---|---|---|
| Parameter | `ConstrainedSketch.Angle(degrees)`, `Rotated(degrees)`, `SweepAngle(degrees)` (`double`) | `angle` (`Angle`) |
| Member | `SketchConstraint.Value` | `Distance` or `Angle` |
| Member | `SketchMeasure.Value` | `Distance` or `Angle` |
| Retype | `SketchSolution.Measure` (`double`) | `SketchMeasure` |
| Retype | `SketchArc.SweepAngle` (`double`) | `Angle` |

### Frames are the kernel's `Frame3D` (unit R2)

Kerf.Modeling's `Plane` is the kernel's `Frame3D` (decision 3053): `new ConstrainedSketch(Frame3D.XZ)` (the parameter is
`frame`, was `plane`), and `ConstrainedSketch.Frame` and `SketchSolution.Frame` (were `Plane`). A sketch solves as
before; a frame made from a face isn't rounded to 14 places (decision 3060).

## 0.10.0

0.10.0 adds copies held in the solve and a check for another answer nearby, and makes a solve's findings Kerf's own
diagnostics, with ids and numbers a program can read. Each entry under "In detail" names its decision.

### New

- **Copies in the solve** (Swarf's request 36): `Translated`, `Rotated` and `Offset` hold a copy as its original moved,
  turned or offset, adding no freedoms (`SketchConstraintKind.Translated`, `Rotated` and `Offset`;
  `SketchConstraint.Multiplier`, `Ends` and `IsImage`; `SketchOffsetEnds`).
- **Another answer near** (request 24): `SketchSolveOptions.OtherAnswerWithin`, a distance; a success warns
  `sketching.other-answer-near` unless no other answer within it is proved. 0, the default, checks nothing.
- **Findings as diagnostics:** each carries its constraint and entity ids (`Diagnostic.Ids`) and its numbers by name
  (`SketchValues`, read with `Diagnostic.TryGetValue`). New warnings: `sketching.suspected-conflict` (the fewest
  constraints the solver can't meet), `sketching.side-chosen` (a distance or tangency met on a side nothing was drawn
  on) and `sketching.line-shrunk`.
- **Cancellation:** every solve obeys the cancellation in force, and `Solve` takes a `CancellationToken`.
- **For hosts:** set `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>` in your program
  until .NET fixes its JIT (the kernel's decision 2844).

### Behavior changes

- Lines drawn parallel and made `Perpendicular` now solve, the solve trying again with the line turned; some failures
  are now certified conflicts.
- A tangency at a shared point with no side drawn solves, with `sketching.side-chosen`, where it failed
  `sketching.unsatisfied`.
- A line that an angle reads, collapsed under 10⁻³ mm and under a hundredth of its drawn length, fails
  `sketching.degenerate`, where only one of 10⁻⁷ mm did.
- A rounded rectangle whose corners can't fit fails `sketching.not-converged` with `sketching.suspected-conflict`, not
  as a conflict.

### Breaking changes

- `SketchIssue` is gone: `SketchSolution.Issues` is an `ImmutableArray<Diagnostic>`, the result's `Diagnostics` in
  order, so a failure's error is last. Read `result.Error` (or `Issues[^1]`), and the ids as `Diagnostic.Ids`.
- A `sketching.not-converged` error's ids are only the constraints still unmet, and its message no longer names the
  fewest set: read the `sketching.suspected-conflict` warning's ids.
- `Solve(SketchSolveOptions, CancellationToken)`, the token optional, replaces `Solve(SketchSolveOptions)`: source
  compiles unchanged; recompile.
- `SketchConstraint.IsDimension` is the dimensions alone (`Distance` to `MinorRadius`), where it was `Kind >= Distance`:
  a `switch` over every kind has three more to handle.
- Two diagnostics are equal only if their ids are too.

### Performance

- `OtherAnswerWithin` costs two factorizations the size of the diagnostics' own: from a few tens of percent to a few
  times the solve, about eight times on a profile of 200 entities. It is off by default.

### In detail

- **A solve's findings are Kerf's own diagnostics, each with its ids and the numbers a program needs as data**
  (batch K4; decision 2775). **Breaking:** `SketchIssue` is gone. `SketchSolution.Issues` is now an
  `ImmutableArray<Diagnostic>`, the result's `Diagnostics` exactly, in the same order, so on a failure the error is
  last, where it was first: read a failure's error as `result.Error` (or `Issues[^1]`). Each diagnostic's ids are
  `Diagnostic.Ids` (new in Kerf), read as `SketchIssue.Ids` was; `Severity`, `Code` and `Message` are as before. The
  warnings in `Result.Diagnostics` now carry the ids too, where they carried only the code and the words.
- **Numbers a program needs, by name** (`SketchValues`; read with `Diagnostic.TryGetValue`): `sketching.redundant`
  carries `equations` and `redundant-equations`, so partly redundant (fewer than all: it still takes a freedom away) is
  told from wholly without the words (Swarf's request 17); `sketching.ambiguous` carries `within`, how loosely the
  touching positions are placed, in millimetres, and, for two tangencies at one point, `apart` (request 23);
  `sketching.conflicting` carries `residual`, how far the constraint named first is from holding.
- **The fewest constraints the solver can't meet are a warning of their own, `sketching.suspected-conflict`**
  (`SketchCodes.SuspectedConflict`; request 28; decision 2778). **Breaking:** a `sketching.not-converged` error's ids
  are now only the constraints still unmet, and its message no longer ends with the sentence naming the fewest set; that
  set is the new warning's ids, beside the error in the failed result's diagnostics.
- **A distance met on a side nothing was drawn on is said: `sketching.side-chosen`** (`SketchCodes.SideChosen`;
  request 25; decision 2779). A point drawn on a line and then held 5 mm from it, points drawn level and given a vertical
  distance, a circle tangent to a line through its centre: the solve still takes the side its rule gives, and now warns,
  naming the constraint and its entities; so do a tangency at ends whose arc's centre was drawn on the line, and a
  perpendicular whose lines were drawn exactly in line (which way it turned was the solve's). Draw the geometry a little
  way off on the side meant, and it is kept, silently. Given only where the solve diagnoses (`Diagnose = false`: no
  warning but a projection's).
  **A behaviour change:** such a tangency written at a shared point no longer fails as `sketching.unsatisfied` ("touches
  on the other side of the line from the one drawn") when no side was drawn; it solves, with the warning.
- **Lines drawn parallel can be made perpendicular** (request 18; decision 2776). Two lines drawn exactly parallel and
  made `Perpendicular` failed as `sketching.conflicting`, naming the perpendicular alone, a line collapsed to a point; with
  one of them held level they failed as `sketching.degenerate` from as much as a degree off parallel. A solve that fails
  where a parallel, perpendicular, collinear, angle or sweep was drawn more than 45° from holding (or whose line it
  collapsed) is now tried again with that line turned to hold, its length kept, an angle or sweep to the angle asked,
  and taken only if every residual and check holds and no line is collapsed; the search for a conflict solves its
  subsets so too. Both cases solve; fixed parallel lines made perpendicular are a conflict naming the fixes. Every sketch
  that solved from its drawing before solves to the same bits. **A behaviour change:** some sketches that failed now
  solve, and some failures are now certified conflicts.
- **A line an angle reads, collapsed, fails the solve** (decision 2782). **A behaviour change:** a line that a parallel,
  perpendicular, collinear, angle, horizontal or vertical reads, left under 10⁻³ mm and under a hundredth of its drawn
  length with no `Length` of its own, is `sketching.degenerate` ("too short to hold its angle"), where only a line of no
  more than 10⁻⁷ mm was: at 10⁻⁷ mm a line meets any angle, so contradictory angles solved.
- **A line shrunk to meet an angle is said: `sketching.line-shrunk`** (`SketchCodes.LineShrunk`; decision 2783). Where
  a parallel, perpendicular, collinear, angle, horizontal or vertical drawn more than 45° from holding was met by leaving
  a line under a quarter of its drawn length, and no `Length` of its own sizes it, a warning names the line and those
  constraints, with `SketchValues.DrawnLength` and `SketchValues.Length`. It changes no number.
- **A conflict of one constraint alone reads** "The constraint 'p' can't hold: …", where it read "Where  hold, …"
  (request 18; decision 2777).
- **A solve obeys cancellation** (decision 2780). **Breaking** for binaries: `Solve(SketchSolveOptions, CancellationToken)`,
  the token optional, replaces `Solve(SketchSolveOptions)`; a call with options alone compiles unchanged, so recompile.
  Every solve, `Solve()` too, obeys the
  cancellation in force (`Cancellation.Use`) at every step of the solve and of the search for a conflict, throwing
  `OperationCanceledException` when cancelled.
- **A rounded rectangle whose corners can't fit isn't called a conflict** (request 28; decision 2781): its constraints
  have a solution, a profile that crosses itself, so no conflict is certified; from the drawing it fails as
  `sketching.not-converged`, with the fewest constraints in `sketching.suspected-conflict`.
- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (the kernel's
  decision 2844): .NET 10.0.11's on-stack replacement on arm64 can quietly miscompile a method part way through a long
  loop. The kernel's CHANGELOG and README say why and what it costs. Kerf.Sketching's tests now set it.
- **Copies in the solve: `Translated`, `Rotated` and `Offset`** (Swarf's request 36; decisions 2870 to 2875).
  `sketch.Translated(id, copy, original, step, k)` holds `copy` as `original` moved k times the vector of the line `step`;
  `Rotated(id, copy, original, center, degrees, k)` turned k times the angle about a point; `Offset(id, copy, original,
  distance, ends)` a line parallel at the distance, or a circle or arc concentric with its radius less the distance, to
  the left as the original runs (positive shrinks a counter-clockwise arc or circle). Each takes exactly the copy's
  freedoms, so a copy adds none, and is counted, named redundant and certified conflicting as any constraint is: a
  dimension on a copy can drive a shared step line's spacing, or move the original. An offset's ends are moved along the
  original's normal (`SketchOffsetEnds.Moved`, so copies of curves meeting smoothly meet with no join), or held only on
  the offset curve (`StartMeets`, `EndMeets`, `BothMeet`) to meet a neighbour's copy at a corner with a `Coincident`.
  Rotated's angle and Offset's distance are fixed values (`WithValue` changes them; they are not dimensions, so not
  driven or measured): a dimension needing them to move is reported as a conflict or a redundancy naming the image
  constraint. An offset of an arc or circle by its radius or more fails with `sketching.degenerate`, naming the offset,
  the copy and the original. Misuse is refused when the constraint is added: k = 0, a copy of another kind, an entity
  already a copy, a cycle of copies, a reference copy, an offset of an ellipse, a spline or a point.
- **New: `SketchConstraintKind.Translated`, `Rotated`, `Offset`; `SketchConstraint.Multiplier`, `Ends` and `IsImage`;
  `SketchOffsetEnds`.** **Breaking:** `SketchConstraint.IsDimension` was `Kind >= Distance`; it is now the dimensions
  alone (`Distance` to `MinorRadius`), so code reading the kinds by order, or switching over every kind, has three more to
  handle.
- **Another answer near: `SketchSolveOptions.OtherAnswerWithin`** (Swarf's request 24; decisions 2876 to 2878). Set
  to a distance in millimetres, a success says nothing more only where it is proved that no other answer lies within it
  (from a bound on the equations' curvature over the whole distance, the exact answer placed from the one met within the
  tolerance, and a count of J·Jᵀ's eigenvalues under the bound; with freedoms, that no other sheet of answers comes
  within it); else it
  carries the warning `sketching.other-answer-near` (`SketchCodes.OtherAnswerNear`): another answer lies within it, found
  or estimated; or one can't be ruled out, with the one found or estimated further away; or it can't be judged (a point
  on a spline, an ellipse, a length the distance could bring to zero). Its ids are the constraints that only just tell
  the answers apart and the entities that would move; its values `within`, and where there is one, `apart` and `found`
  (`SketchValues.Found`, new). 0, the default, checks nothing: nothing is then said of other answers but
  `sketching.ambiguous`, at the tolerance. Long flexible chains and profiles (50 entities and more) can't be proved clear
  and are warned. Its cost is two factorisations the size of the diagnostics' own: a few tens of per cent to a few times
  the solve, about eight times on a 200-entity profile with every side equal to the first (sketching/docs/diagnostics.md,
  "Another answer near").
- **A turn that is a whole number of turns is refused** (`Rotated` with k·θ ≡ 0 mod 360°, as k = 0; decision 2879).

## 0.9.0

- **Ellipses and elliptical arcs, splines, and points and edges projected from a solid** as fixed reference geometry
  ("sketch on this face, lined up with that edge"), with their constraints, dimensions and diagnostics. The solve stays
  arithmetic alone, the same bits on every platform, now checked on Windows, Linux and macOS.


- **Ellipses and elliptical arcs** (unit 19D1): `ConstrainedSketch.Ellipse(id, center, major, minorRadius)`, an ellipse
  of centre `id.center` whose major axis runs to `id.major`, its minor radius a variable of its own (five freedoms), and
  `EllipseArc(id, center, major, minorRadius, start, end)`, an arc of one, counter-clockwise from `id.start` to `id.end`,
  which the solve keeps on the ellipse (seven freedoms); the new entities `SketchEllipse` and `SketchEllipseArc`
  (`Center`, `Major`, `MajorRadius`, `MinorRadius`, and an arc's `Start` and `End`), and `WithMinorRadius`. The solve
  stays + − × ÷ and √ alone, the same bits on every platform.
- **Constraints with them:** `On` (within an elliptical arc's ends, too); `Tangent` with a line anywhere, on the side
  drawn, and at shared or given end points with lines, arcs and elliptical arcs; `Tangent` between an ellipse and a
  circle, arc or ellipse at a point the constraints hold on both (ends joined, or a point `On` both), and, with none,
  a failure, `sketching.unsatisfied`, saying so; `Coincident` at an arc's ends; `Fix`; `Concentric` with circles, arcs
  and ellipses; `Midpoint` of an elliptical arc, halfway by the ellipse's parameter; and the major axis as a line for
  `Horizontal`, `Vertical`, `Parallel`, `Perpendicular`, `Collinear`, `Angle` and `Symmetric`.
- **Dimensions `MajorRadius` and `MinorRadius`**, driving with a value and driven without, and their kinds
  `SketchConstraintKind.MajorRadius` and `MinorRadius`.
- **Degrees of freedom, `FreeEntities`, redundancy, conflicts, flips, dragging and the edges** take ellipses as they do
  circles: an ellipse's free minor radius is `"e.minor"`; a flip warns of an elliptical arc bulging the other way and of
  an ellipse whose minor radius has become the larger; `Edges()` gives `Edge.MakeEllipse`'s ellipses and arcs of them,
  so a face of one extrudes to an elliptical cylinder of volume π·a·b·h.
- **With splines and reference geometry:** a spline's end is `Tangent` to an elliptical arc's end, its end leg along
  the ellipse's tangent there; a point can be `On` a spline and an ellipse at once; and `Reference(id)` makes an ellipse
  or elliptical arc reference geometry, its minor radius fixed with its points, so a dimension or constraint that would
  change it fails as `sketching.conflicting`, and `WithMinorRadius` on it throws.
- **A circle at an angle to the sketch's plane is projected as an ellipse** (`Project(id, edge)`), where it was refused:
  its major axis the circle's diameter along the line the two planes share, its minor radius r·|cos θ| (a circle of
  radius 5 tilted 60° is an ellipse of radii 5 and 2.5); an arc of one as an elliptical arc, counter-clockwise; and an
  elliptical edge as the ellipse or elliptical arc it projects to. A circle or ellipse seen edge-on is still the line it
  covers, with its `sketching.projection-degenerate` warning; splines and other curves are still refused.
- **Splines** (unit 19D2): `ConstrainedSketch.Spline(id, controlPoints, degree = 3)` adds a `SketchSpline`, a clamped,
  non-rational B-spline of its control points with uniform knots (`ControlPoints`, `Degree`, `Knots`, `Spans`, `Start`,
  `End`, `Evaluate(t)`), degree 1 to 9. Its control points are sketch points, `id.start`, `id.p1`, …, `id.end`, which
  every point constraint takes; the spline takes `On` (a point's place along it is solved for, and must be between its
  ends), `Fix`, and `Tangent` at its ends to a line's, an arc's or another spline's end. Its edge in `Edges()` is the
  kernel's B-spline of the same control points, knots and degree, for `MakeFace`, `MakeRegions` and `Extrude`. Degrees
  of freedom, free coordinates, redundancy, conflicts, flips at a tangent end and dragging all cover splines. A spline
  whose first or last leg collapses fails as `sketching.degenerate`. Not supported, and refused as misuse: splines
  through fit points, closing a spline smoothly on itself, dimensions of a spline, and `Equal`, `Concentric`,
  `Midpoint` or `Tangent` along one (decisions 2592 to 2599).
- **Points and edges projected from a solid, as fixed reference geometry: "sketch on this face, lined up with that
  edge"** (Swarf's requirements, "Later"). `ConstrainedSketch.Project(id, vertex)` (or a `Point3D`) is a fixed point;
  `Project(id, edge)` a straight edge as a fixed line, a circular edge whose circle is parallel to the plane as a fixed
  circle or arc (counter-clockwise, as every arc); `ProjectEdges(prefix, edges)` a list, as `prefix0`, `prefix1`…;
  `ConstrainedSketch.OnFace(face)` a sketch in a planar face's plane (`new Plane(face)`). Reference geometry
  (`SketchEntity.IsReference`) never moves and counts no freedoms; constraints refer to it as to any entity
  (`Coincident`, `On`, `Distance`, `Tangent`, `Collinear`…), and the solution has it exactly where it was projected.
  `SketchSolution.Edges()` leaves it out of the profile; `Edges(includeReferences: true)` puts it in.
- **A constraint that would move projected geometry fails as `sketching.conflicting`,** naming the geometry after the
  constraints: "The constraint 'd' conflicts with the projected geometry 'corner' and 'front', which doesn't move: they
  can't all hold. Where the projected geometry stays, 'd' is 5 mm from holding and can't be brought nearer; remove or
  change 'd'." A `Fix` of it is redundant; `WithPoint` and `WithRadius` on it throw; a drag leaves it.
- **What degenerates is kept and said:** a straight edge seen end-on is a fixed point, a circle or arc seen edge-on the
  line it covers, and every solve warns with the new `sketching.projection-degenerate` (`SketchCodes.ProjectionDegenerate`).
  A circle at an angle to the plane (it projects to an ellipse), an ellipse, a B-spline or another curve is refused
  with an `ArgumentException` saying why.
- **`ConstrainedSketch.Reference(id)`** makes a drawn entity reference geometry, fixed where it is drawn: saved projected
  numbers make the same sketch again, and the same solved bits, on any platform. The solve is the same bits everywhere
  given the projected numbers; the numbers projected from a solid come from Kerf.Modeling and may differ in their last
  bits between platforms (sketching/docs/determinism.md).
## 0.8.0

- **The first release of Kerf.Sketching, a 2D constraint solver,** versioned with Kerf (Swarf's request 10): points,
  lines, circles and arcs with caller-chosen ids; about twenty kinds of constraint; driving and driven dimensions. A
  solve starts from the sketch as drawn, gives the same numbers bit for bit on every platform, interpreted or AOT, and
  reports degrees of freedom and what's free, redundant and conflicting constraints by name, failures to converge and
  flips. Dragging and re-solving take milliseconds on sketches of 200 entities.


- **Kerf.Sketching, a 2D constraint solver** (a package of its own, over Kerf.Modeling; Swarf's request 10):
  `ConstrainedSketch`, an immutable sketch in a `Plane`, of points, lines, circles and arcs (centre, start, end,
  counter-clockwise), each with an id the caller chooses, their points named `id.start`, `id.end`, `id.center`.
  Constraints: `Coincident`, `On` (optionally within ends), `Horizontal`, `Vertical`, `Parallel`, `Perpendicular`,
  `Collinear`, `Tangent` (between curves, or at given end points), `Equal`, `Concentric`, `Midpoint`, `Symmetric`,
  `Fix`. Dimensions, driving with a value and driven without: `Distance`, `HorizontalDistance`, `VerticalDistance`,
  `Length`, `Radius`, `Diameter`, `Angle` (with its sense), `Sweep`. `WithPoint`, `WithRadius`, `WithValue`,
  `WithDriven` and `Remove` return changed sketches.
- **`ConstrainedSketch.Solve()`** moves the sketch from where it was drawn to the nearest positions that meet every
  constraint within `ConstrainedSketch.Tolerance` (10⁻⁷ mm), by Levenberg–Marquardt then minimum-norm steps, and gives
  the same numbers bit for bit on every platform, the browser's interpreter and AOT included. It returns a
  `Result<SketchSolution>`: the solved entities by id (`Entities`, `Position`, `Measure`), the driven values, the
  residuals by constraint, and Kerf edges (`Edges()`) for `MakeFace` and `MakeRegions`. A failure is
  `sketching.not-converged`, `sketching.unsatisfied` (an angle met the other way round, a point beyond its ends) or
  `sketching.degenerate`, naming the constraints or entities, and carries the last positions reached. Misuse (an unknown
  id, the wrong kind of entity, a null, a negative length) throws an `ArgumentException`. Docs: `sketching/docs/`.
- **A solve's diagnostics** (`sketching/docs/diagnostics.md`): `SketchSolution.DegreesOfFreedom` and
  `IsFullyConstrained`, from the rank of the Jacobian at the solution (rigid motions count: with nothing fixed, at least
  3), and `FreeEntities`, each entity that can still move with its free coordinates (`"bottom.start.y"`, `"rim.radius"`),
  for colouring free geometry. New codes: `sketching.redundant` (a warning on a success, naming the constraint that
  follows from others, the last by id of a dependent set, and those it follows from), `sketching.conflicting` (an error
  naming the smallest set found that can't all hold, the constraint that can't be met given the others first, with how
  far it is), and `sketching.flipped` (a warning naming the entities when the solution bulges, turns, joins or runs the
  other way from the drawing). A conflict that collapses a line is now reported as the conflict rather than
  `sketching.degenerate`, and constraints that conflict no longer fail as `sketching.not-converged`; a not-converged
  failure names the fewest constraints the solver can't meet together. Warnings are in `Result.Diagnostics` and
  `SketchSolution.Issues`, each issue with the ids concerned. Every diagnostic is the same whatever order the sketch was
  built in. Solved numbers are unchanged. The search for a conflict runs only on a failure and re-solves parts of the
  sketch: milliseconds for small sketches, about a quarter of a second for the rounded rectangle.
- **Dragging: `ConstrainedSketch.Solve(SketchSolveOptions)`** with `SketchSolveOptions.Drag`, a list of
  `SketchDrag(Point, Target)`: each dragged point goes as near its target as the constraints allow, then the rest of the
  sketch moves as little as it can from where it was. A point the constraints hold stays put and the solve succeeds; a
  drag is never a constraint and isn't in the residuals. With no drags it is `Solve()`, bit for bit. A view drags by
  solving the last frame's `SketchSolution.Sketch` with the next target. Docs: `sketching/docs/dragging.md`.
- **Re-solving is cheaper and gives exactly the numbers of a solve from scratch:** a sketch made from another by
  `WithPoint`, `WithRadius`, `WithValue` or as a solution's `Sketch` keeps the pattern the first solve worked out (never
  any numbers), so a re-solve after a dimension change or a moved point gives the same bits as a solve of the same
  positions from scratch, only sooner.
- **The solve is sparse and its nearest-point phase is Newton's method:** the steps factor a sparse augmented system
  (minimum-degree order, LDLᵀ) instead of a dense QR, and the nearest-point phase uses the equations' second
  derivatives. A 50-entity sketch re-solves in under a millisecond on the desktop (17A's dense solve: 70 to 100 ms), about
  a millisecond in the browser AOT and under 5 ms interpreted; a drawing far from its shape reaches the nearest solution
  in a few steps. Results change in their last bits (positions within 10⁻¹⁴ mm of the dense solve's on the classic
  sketches), the same on the desktop and in the browser, interpreted and AOT.
- **The package depends on a Kerf.Modeling that exists:** the one released with it, or, for a solver release or
  preview made on its own, one named when it is packed. 0.1.0-preview.1 depended on Kerf.Modeling 0.7.0-preview.1 by
  luck of the branch it was packed from; a prerelease label given to `dotnet pack` reached Kerf.Modeling's version as
  well, which `sketching/Directory.Build.props` now refuses (decision 2497). The package carries its CHANGELOG.md.
- **The guide's section on constrained sketches** (`modeling/docs/guide.md`, section 10): adding the package, the model
  and its ids (`bottom.start`, `arc1.center`), the constraints, driving and driven dimensions, solving, faces from the
  solution with `MakeFace` and `MakeRegions`, what a failed solve reports, and the classic sketches (a rectangle, a
  slot, an L bracket, a hexagon from one radius, a rounded rectangle) as worked examples, each run and checked.
- **Tangency between curves gives the right degrees of freedom however it is written:** where the two curves have a
  point in common by the constraints (ends made coincident, a point held `On` both, a line's end on the circle),
  `Tangent("top", "right")` is now written at that point, as `Tangent("top.end", "right.end")` is. Swarf's slot written
  with curve tangencies counted 5 freedoms (4 with `Equal`) and called each tangency redundant; it now counts 1 and 0,
  with no warning, as the end-point form does, and the touching points are exact rather than up to 10⁻⁴ mm off. The side
  drawn is still kept: met on the other side, the solve fails with `sketching.unsatisfied` naming the tangency. Docs:
  `sketching/docs/equations.md`.
- **A distance of 0 between points is a coincidence:** it no longer leaves the point counted free.
- **New warning `sketching.ambiguous`** (`SketchCodes.Ambiguous`): two tangencies touch a curve at the same point with
  no point held there (a circle inside another, both tangent to a line where they touch), where the degrees of freedom
  and redundancy can't be judged for certain and the positions are less precise. The message says how to make it exact
  (a point `On` each curve there). Docs: `sketching/docs/diagnostics.md`.
- **The diagnostics are cheap:** 17B's dense basis of the Jacobian's rows made every solve and drag frame of a large
  sketch slow (a chain of 200 lines: 130 ms, nearly all of it the diagnostics); the basis is now sparse, built in an
  order kept with the sketch's structure. At 200 entities a drag frame now takes 1.2 to 6 ms on the desktop and 3 to 24
  ms in the browser AOT (was 107 to 244 and 173 to 389 ms), and Swarf's chain of 200 lines re-solves in about 1 ms (was
  126). Solved numbers are unchanged. Docs: `sketching/docs/diagnostics.md`, `sketching/docs/dragging.md`.
- **Drag frames report the degrees of freedom and free entities** (as well as redundancy and flips), so free geometry
  can be coloured as it is dragged; only the search for a conflict is left to a plain `Solve()`. New
  `SketchSolveOptions.Diagnose` (true by default): false skips the diagnostics, for drag frames where every millisecond
  counts; the solved numbers are the same either way. Docs: `sketching/docs/dragging.md`, "What Swarf should call when".
- **Curves that only just touch get the right degrees of freedom:** a point on two circles that touch, a triangle whose
  sides add up, distances whose circles touch. The rank, judged to first order, counted a freedom too many there and
  called a needed constraint redundant (drawn exactly on the touching point), or happened to count right (a hair off).
  Each dependency is now tested to second order: a touching is counted as holding the point, nothing is called
  redundant, and `sketching.ambiguous` warns that a change smaller than the tolerance could give two points or none, and
  how precise the position is. Where curves cross rather than touch, the count can't be told and the warning says so.
  17E's three touching curves drawn exactly at the point now count 0 freedoms, not 1. Docs:
  `sketching/docs/diagnostics.md`, "Singular configurations", which also lists what is still judged to first order.
- **Parallel and perpendicular together on one pair of lines are reported as conflicting,** naming both, where the solve
  was reported not converged or degenerate.
- **Naming a conflict is much cheaper:** it searches the few constraints the failed solve left unsatisfied (and their
  neighbours) before all of them. A conflict in a 200-entity sketch took 29 to 330 ms and up to 281 MB to name on the
  desktop; now 3 to 13 ms and 3 to 21 MB, naming the same constraints. The rounded rectangle's 13-constraint conflict:
  6 ms to 3 ms. Docs: `sketching/docs/diagnostics.md`, "Conflicting constraints" and "What each costs".
- **Large sketches with many sides or radii equal to the first are diagnosed faster:** the 200-entity profile re-solves
  and drags in about 3.6 ms on the desktop, where it took about 6 ms, the diagnostics now a third of a frame rather than
  two thirds. Solved numbers are unchanged. Docs: `sketching/docs/dragging.md`, "The profile's diagnostics".
- **The package carries IL only,** in `lib/net10.0`, the same file on every platform, as Kerf's do from 0.8.0; the
  previews also carried a ReadyToRun build for Windows x64 in `runtimes/win-x64/lib/net10.0`. An application that wants
  faster startup sets `PublishReadyToRun` when it publishes (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`),
  which compiles Kerf.Sketching ahead of time with it; the solve gives the same bits either way (the kernel's decisions
  2537 and 2539).
