### New

- **`Surfaces.Gordon`** (decision 92901): the Gordon surface through a network of profiles and guides (OCCT's
  `GeomFill_Gordon`, ported earlier and internal until now), with `GordonSurface` (the surface, whether it was
  approximated, the contact gap, and where each curve lies on it) and `construction.gordon-failed`. It checks nothing more
  than OCCT does: a curve meeting another twice, near misses within the tolerance, and folds pass through. Rational curves
  of mixed weights can come back exact and off one family (0.0114 on a radius-10 sphere of great-circle arcs). Use
  Kerf.Modeling's `NetworkSurface`, which measures it.
