# Phase 17 plan: Kerf.Sketching 0.1.0, a 2D constraint solver

> **Agreed, 15 November 2026** (the owner), from Swarf's request 10 (`swarf/docs/kerf-requests.md`) and its full
> requirements (`swarf/docs/kerf-solver-requirements.md`), which this plan follows. Runs beside 0.7.0's release.

## The goal

A solver for sketches in a plane: points, lines, circles and arcs, each with an id the caller chooses; about twenty
kinds of constraint; dimensions that drive or are driven. A solve is a `Result` that reports the degrees of freedom
and what is free, redundant constraints (warnings), conflicting constraints by name, a failure to converge (a failure)
and flips (warnings), starting from the sketch as drawn. It gives the same answer bit for bit on every platform Kerf
runs on, including the browser interpreted and AOT, and is fast enough to drag a point at frame rate.

## Decisions settled before building (the owner, 15 November 2026)

- **A package of its own, `Kerf.Sketching`,** in this repository (`sketching/`, beside `kernel/` and `modeling/`),
  depending on Kerf.Modeling for `Plane` and for the edges it gives `MakeFace` and `MakeRegions`. It has **its own
  version line** (0.1.0, with `-preview.N` builds for Swarf along the way), so solver previews don't need a Kerf
  release, and Kerf.Modeling stays the port of build123d's API. Release tooling learns a sixth package.
- **An arc is its centre, start and end points:** three ordinary point entities plus one equation, |start − centre| =
  |end − centre|, sweeping counter-clockwise from start to end (the sense belongs to the entity; it isn't a variable).
  Its radius and sweep are measured from the points. A circle is a centre and a radius.
- **Determinism by arithmetic:** the solver's equations, Jacobians and linear algebra use only `+ − × ÷` and `√`,
  which IEEE 754 rounds exactly on every platform. No trigonometry inside a solve: angles are kept as cross and dot
  products of directions, and where a reported value needs an angle (a driven angle, a sweep), Kerf's own
  implementation is used, not `Math`. No fused multiply-add (`Math.FusedMultiplyAdd`), no parallel reductions, a fixed
  order of every sum. The Kerf geometry built from a solution goes through the kernel, which uses `Math`, so it may
  differ in the last bits between platforms; the solved numbers don't.
- **Clean-room licence:** no GPL or LGPL code (nothing from SolveSpace, NeoGeoSolver.NET or PlaneGCS). MIT or Apache
  solvers (ezpz, sketch-solver, fiksi, laman) may be read and ported with their notices kept. Test cases are written
  fresh, not taken from sketch-solver's corpus.
- **Changes and decisions as fragments** (the owner's item 2, 15 November): a unit writes its decisions in
  `kernel/docs/decisions.d/<unit>.md` and its CHANGELOG lines in `<package>/changelog.d/<unit>.md`, not in the shared
  files, so branches don't conflict; numbers are still given at each PR; a release gathers the fragments (decision 2479,
  0.7.0's release).

## Units

| Unit | What |
|---|---|
| **17A** | The package, the sketch model (entities, constraints, ids, driving and driven dimensions) and the solve from the drawn positions: residuals for every kind, Newton with Levenberg–Marquardt, solved geometry by id as numbers and as Kerf edges; tests for each kind against hand-worked geometry. **First preview** (0.1.0-preview.1). |
| **17B** | The diagnostics: degrees of freedom and which entities (or coordinates) are free, from a rank-revealing factorisation of the Jacobian; redundant constraints as warnings; the smallest conflicting set by name; not converged, with how far and where; flips. |
| **17C** | Dragging (points pulled towards targets, softly) and re-solving from a previous solution, identical to a solve from scratch; timings for 10, 50 and 200 entities, desktop and browser, interpreted and AOT; determinism checked across them. |
| **17D** | Release tooling for the sixth package and its own version line; the guide's section on constrained sketches; the classic sketches (rectangle, slot, L bracket, hexagon, rounded rectangle) as examples. |

17A comes first; 17B and 17C build on its model, and 17D's tooling can start beside 17A.
