- **Breaking: a sweep through several sections passes through each of them, and doesn't depend on how its path is
  parametrised** (decision 11801). `Sweeps.Sweep` with several profiles placed each at its arc length but ran through
  the sections in proportion to the path's parameter, so along a spline, an ellipse or a Bézier it missed the sections
  between the ends, with no warning: build123d's handle by 2.2e-3, 22 times the tolerance of 1e-4, and a sweep of mixed
  sections along a cubic spline by up to 0.29. The sweep now runs through the sections by length along the path, so it
  comes within its tolerance of every section, and the same path in space gives the same solid however it is
  parametrised (a cone of circles along a straight Bézier with uneven poles is the exact 28π, as along a line). The
  geometry and volume of multi-section sweeps along such paths change, two-section ones too (the handle's from 94.7809
  to 94.9431). Sweeps along lines and circular arcs (to 1e-14) and sweeps of a single profile (exactly) are unchanged.
  Guided sweeps (`SweepFrame.Auxiliary`) run by length too, so they change as well (one test's from 23.782 to 23.862).
- **New: `construction.sweep-misses-section`** (`Sweeps.SweepMissesSection`, decision 11801), a warning on a sweep
  through two or more profiles that passes further from one of them than its tolerance, measured after it is built at
  25 or more samples along each edge of each profile (at least 3 to each knot span of a B-spline); values `largest`,
  `tolerance` and `section` (its place, from 1). A sweep that couldn't be measured says so with the same code, without
  `largest`. The sweep is kept. The default tolerance of 1e-4 is large for sections a few thousandths across: give a
  smaller one there.
