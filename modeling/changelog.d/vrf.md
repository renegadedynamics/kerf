### Added: fillets of varying radius, and a radius for each edge (lane VRF)

- **`Fillet(part, edges, law)`** rounds edges by a `Kerf.Fillets.RadiusLaw`: `Linear(2, 5)`, `Linear(4, 0)` (closing to the corner),
  `Smooth`, `Spline`, `TaperToFit(3)` and `ChordWidth(4)`, along each edge's whole chain of tangent edges.
- **`Fillet(part, [new EdgeFillet(a, 2), new EdgeFillet(b, 3)])`** gives each edge its own radius in one call, or its own law
  (`EdgeFillet.Along(edge, law)`). `part.Fillet(…)` has both forms.
- **Their results say how sure they are:** `Assurance` reads `Measured`, with a `FaceFigure` for each round's faces against
  the new `FigureReference.RollingBall`, the surface the ball sweeps.

### Changed: a kernel `EdgeFillet` with two radii is linear between them (lane VRF)

- It followed an S-shaped curve though it was documented as linear. Kerf.Modeling had no two-radius fillet; a caller of the kernel's
  (Swarf's scripts, say) sees such fillets change between their ends. `RadiusLaw.Smooth(r1, r2)` is an S-curve, level at both ends; the exact old
  law is the cubic `RadiusLaw.Spline` in the kernel's changelog.
