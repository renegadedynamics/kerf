- **Breaking: a sweep through several sections passes through each of them** (decision 11801). Along a path whose
  parameter isn't proportional to its length (a spline, an ellipse, a Bézier), `Sweeps.Sweep` with several profiles
  placed each at its arc length while the sweep runs through the sections in proportion to the parameter, so it missed
  the sections between the ends, with no warning: build123d's handle by 2.2e-3, 22 times the tolerance of 1e-4, and a
  sweep of mixed sections along a cubic spline by up to 0.29. Each section is now placed where the sweep shows it, and
  such sweeps come out within their tolerance of every section. Their geometry and volume change (the handle's from
  94.7809 to 94.7530); sweeps along lines and circular arcs, and sweeps of a single profile, are unchanged.
- **New: `construction.sweep-misses-section`** (`Sweeps.SweepMissesSection`, decision 11801), a warning on a sweep
  through two or more profiles that passes further from one of them than its tolerance, measured after it is built at
  25 samples along each edge of each profile; values `largest`, `tolerance` and `section` (its place, from 1). The
  sweep is kept.
