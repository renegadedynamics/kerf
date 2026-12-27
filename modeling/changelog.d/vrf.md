### Added: fillets of varying radius, and a radius for each edge (lane VRF)

- **`Fillet(part, edges, law)`** rounds edges by a `Kerf.Fillets.RadiusLaw`: `Linear(2, 5)`, `Linear(4, 0)` (closing to the corner),
  `Smooth`, `Spline`, `TaperToFit(3)` and `ChordWidth(4)`, along each edge's whole chain of tangent edges.
- **`Fillet(part, [new EdgeFillet(a, 2), new EdgeFillet(b, 3)])`** gives each edge its own radius in one call, or its own law
  (`EdgeFillet.Along(edge, law)`). `part.Fillet(…)` has both forms.
- **Their results say how sure they are:** `Assurance` reads `Measured`, with a `FaceFigure` for each round's faces against
  the new `FigureReference.RollingBall`, the surface the ball sweeps. That goes with what is asked: a law, an end radius, or
  radii that differ between the edges are measured; edges all given the one constant radius are the fillet
  `Fillet(part, edges, radius)` makes, and stated as that is.
- A fillet made by `EdgeFillet.Along` whose `Radius` or `EndRadius` was then set by `with` throws an `ArgumentException`.

### Changed: a kernel `EdgeFillet` with two radii is linear between them (lane VRF)

- It followed an S-shaped curve though it was documented as linear. Kerf.Modeling had no two-radius fillet; a caller of the kernel's
  (Swarf's scripts, say) sees such fillets change between their ends. `RadiusLaw.Smooth(r1, r2)` is an S-curve, level at both ends; the exact old
  law is the cubic `RadiusLaw.Spline` in the kernel's changelog.
- Two radii round a closed chain of tangent edges, or a varying radius on one edge of a chain with a constant radius on
  another, are refused (`fillet.law-not-closed`, `fillet.conflicting-radii`): the radius runs along the whole chain.

### Fixed: a fillet no longer deletes what stands across an edge of the face at a chain's end (lane VRF)

- `Fillet` or `Chamfer` deleted a boss or a lug that stands across an edge of the face where the chain ends, or on a ledge beside the edge,
  without a word. It now fails with `modeling.fillet-failed` (the kernel's `fillet.reaches-feature`). A pocket or a hole
  that a round of varying radius reaches is cut through it, as through one of a constant radius.
- Tags go through a fillet of varying radius as through one of a constant radius: an edge's tag to its round, also along a chain.
