# Changelog

All notable changes to the Kerf.Sketching package. It is versioned with Kerf from 0.8.0, its first release (decision
2538; its previews were 0.1.0-preview.N), and depends on Kerf.Modeling. Versions follow [SemVer](https://semver.org); before 1.0 a minor version
may break the API.

## Unreleased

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
