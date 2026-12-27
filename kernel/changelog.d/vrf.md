### Added: fillets whose radius follows a law (lane VRF)

- **`EdgeFillet.Along(edge, law)` rounds an edge's whole chain of tangent edges by a `RadiusLaw`:** `Linear(start, end)`,
  `Smooth(start, end)` (the S-shaped curve, level at both ends), `Spline(degree, knots, radii)`, `TaperToFit(radius)` (one radius,
  made smaller only where it wouldn't fit, with the warning `fillet.tapered-to-fit` saying where) and `ChordWidth(width)` (the round one
  width across). An end radius of 0 closes the round to the corner there. The law runs by length, in the direction of the first
  edge given on the chain (decisions 81101 to 81105).
- **A law that doesn't fit is refused before anything is built** (`fillet.too-large`): where along the chain, the radius there, the
  most that fits, and how much of the law does. New failures: `fillet.conflicting-radii` (two laws, or a law and a constant radius, on one
  chain) and `fillet.law-not-closed` (a closed chain whose law ends at another radius than it starts at).
- **Every round of varying radius is measured** against the surface its ball sweeps, the balls solved apart from its
  construction, and the figure stated as the information `fillet.round-measured`; one further off than its tolerance allows fails
  (`fillet.off-round`). `FilletOptions.MeasureRounds` asks the same of constant radii (decision 81106). The figure is read at
  three points for each coefficient of the round's surfaces and along their boundaries: a look ten times as close finds
  between 0.98 and 1.00 of it (decision 81108).
- **A law that doesn't fit part way along a chain** says the greatest radius the law scaled to fit really reaches (`limit`)
  and the scale (`scale`); the law scaled as said builds: it is built before it is said, beside a round wall a few fit tolerances under the room (decision 81118). There the round has to clear the end of the face beside it by the
  tolerance; at an open chain's end it may come just to it (decision 81113).
- **`EdgeFillet.Along(edge, law) with { EndRadius = … }` or `with { Radius = … }` throws**: a law is the whole of the radius.
- `TaperToFit` is nowhere more than the room and nowhere less than nine tenths of the least room, and is smaller over more of
  the chain than where the radius doesn't fit (its law is a cubic of eight spans).

### Changed: a fillet's radius to `EndRadius` is linear (lane VRF)

- **`new EdgeFillet(edge, r1, r2)` now runs straight from `r1` to `r2`,** as its documentation said. It built OCCT's S-shaped law,
  slower at both ends and steepest in the middle, so a fillet with two radii changes between its ends (its radii at the ends are the
  same): for an edge rounded 2 to 5, by up to 0.16 in radius. **To upgrade:** nothing, where the straight run was wanted; to keep the shape it had, give the cubic with control radii r1, r1 + d/7,
  r2 - d/7 and r2 (d = r2 - r1): `RadiusLaw.Spline(3, [0, 0, 0, 0, 1, 1, 1, 1], [2, 17.0 / 7, 32.0 / 7, 5])` for 2 to 5.
  `RadiusLaw.Smooth(r1, r2)` is the S-curve level at both ends. It also runs along the whole chain of tangent edges, where it ran along the edge given with its neighbours
  at the nearer end's radius, and starts at the start of the edge as given (a reversed edge's own start), where it started at the curve's
  (decision 81101, the owner's ruling).
- `EndRadius`, or `Radius` with one, may be 0.
- **Two radii that built before and are now refused**, each because the radius runs along the whole chain of tangent edges:
  round a **closed chain** (a rim, a loop of lines and arcs) `new EdgeFillet(edge, r1, r2)` with different radii fails with
  `fillet.law-not-closed` (give a `RadiusLaw.Spline` that ends at
  the radius it starts at); and on a chain **given a varying radius on one edge and a constant radius on another** it fails
  with `fillet.conflicting-radii`, where the varying radius ran along its own edge only (give the chain one law). Edges of one
  chain each given a constant radius build as before.
- A boss or a rib standing on a face wholly inside a two-radius round was deleted without a word; it is now refused
  (`fillet.too-large`, saying where the round meets its foot; decision 81107).

### Fixed: a fillet or chamfer takes away only what lies in its way (lane VRF)

- **A boss that stands across an edge of the face at a chain's end, or on a ledge beside the edge, was deleted without a word** by a
  fillet or chamfer in the cases found. Now refused (`fillet.reaches-feature`; decision 81116). With a foot wholly inside a face it was put
  right by lane PIN.
- **Not fixed yet: a fillet of constant radius, or a chamfer, can still take a lug, tab or plate at a chain's end, or part of it, without
  a word,** where it is flush with a face beside the edge or stands on a rounded corner or a ledge. It is as in 0.13. A law refuses these, or builds with
  the warning `fillet.past-edge-end` over what is flush with a wall.
- **A radius to an end radius says when something beside its edges is gone** (warning `fillet.reaches-feature`), or when it goes on past the end of an
  edge, over a step lower than it is deep or a lug flush with a wall or, in an inside edge, with the floor (warning `fillet.past-edge-end`, which laws
  have too; decisions 81121 and 81124). The result is as it was. A constant radius does the same without a word, as in 0.13.
- **A corner where rounds of varying radii meet, which OCCT fills with a patch only near them, says how far off it is** (warning
  `fillet.corner-patched`) where that is more than a hundredth of the radius. One that came apart, an edge more than a tenth of the radius off its
  faces, is refused (`kerf.invalid-result`); it was given as valid (decision 81123).
- The warning that a corner's filling is off its edges, or couldn't be confirmed, names the corner (decision 81123).
- **A fillet by a law, or with an end radius, that reaches a pocket or a hole is cut through by it,** as one of a constant radius is
  (decision 81119). Beside a boss it is refused with the scale at which it fits.
- `fillet.radius-changes-at-a-corner` says that it is also the answer for a law of many steep spans or a long chain with no
  corner of its own.
