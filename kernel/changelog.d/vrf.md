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
  (`fillet.off-round`). `FilletOptions.MeasureRounds` asks the same of constant radii (decision 81106).

### Changed: a fillet's radius to `EndRadius` is linear (lane VRF)

- **`new EdgeFillet(edge, r1, r2)` now runs straight from `r1` to `r2`,** as its documentation said. It built OCCT's S-shaped law,
  slower at both ends and steepest in the middle, so a fillet with two radii changes between its ends (its radii at the ends are the
  same): for an edge rounded 2 to 5, by up to 0.16 in radius. The law it had is a cubic with control radii r1, r1 + d/7,
  r2 - d/7 and r2 (d = r2 - r1): `RadiusLaw.Spline(3, [0, 0, 0, 0, 1, 1, 1, 1], [2, 17.0 / 7, 32.0 / 7, 5])` for 2 to 5.
  `RadiusLaw.Smooth(r1, r2)` is the S-curve level at both ends. It also runs along the whole chain of tangent edges, where it ran along the edge given with its neighbours
  at the nearer end's radius, and starts at the start of the edge as given (a reversed edge's own start), where it started at the curve's
  (decision 81101, the owner's ruling).
- `EndRadius`, or `Radius` with one, may be 0.
