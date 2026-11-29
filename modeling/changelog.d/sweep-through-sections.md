- **Breaking: a multi-section sweep passes through each of its sections** (kernel decision 11801). `Sweep` with
  `SweepOptions.Multisection` (and `Solid.SweepMulti`, `Shell.SweepMulti`) along a spline or any path whose parameter
  isn't proportional to its length missed the sections between the first and the last, with no warning: build123d's
  handle by 2.2e-3, 22 times the sweep's tolerance. It now passes within the tolerance of each, and its geometry and
  volume change (the handle's from 94.7809 to 94.7530). Sweeps along lines and arcs, and single-section sweeps, are
  unchanged. A multi-section sweep that still passes further from a section than its tolerance warns
  `modeling.sweep-warning`, carrying the kernel's `construction.sweep-misses-section` message and its values
  `largest`, `tolerance` and `section`.
