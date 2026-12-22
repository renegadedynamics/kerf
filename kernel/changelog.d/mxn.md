### Fixed (lane MXN)

- **Fixed: a Gordon surface through a network whose two families' weights disagree missed one family and still said it
  was exact** (decisions 96101, 96102). Polynomial profiles with rational guides (or the reverse), and rational families
  of mismatched weights (arcs of different spans), gave a surface through one family to rounding and up to about 2% of
  the network's size off the other, with `GordonSurface.IsApproximate` false; native OCCT does the same. One family is
  now lifted (its curves' numerators and weights multiplied by one positive spline, the curves unchanged) so that the
  weights agree at the contacts, and the surface holds both families to rounding. It is of higher degree than before.
- **Changed: `Surfaces.Gordon` measures its surface against its curves and says how far** (`GordonSurface.Deviation`,
  decision 96102): each curve against the surface's iso line where it lies, on every knot span of both, every peak
  refined. An exact surface measured farther than the tolerance is refused (`construction.gordon-failed`, `approximate`
  1), or with `allowApproximate` returned as approximate.
