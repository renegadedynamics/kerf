- **Breaking: a multi-section sweep passes through each of its sections, and doesn't depend on how its path is
  parametrised** (kernel decision 11801). `Sweep` with `SweepOptions.Multisection` (and `Solid.SweepMulti`,
  `Shell.SweepMulti`) along a spline or any path whose parameter isn't proportional to its length missed the sections
  between the first and the last, with no warning: build123d's handle by 2.2e-3, 22 times the sweep's tolerance. It now
  blends between the sections by length along the path and passes within the tolerance of each; its geometry and
  volume change, two-section sweeps along such paths too (the handle's from 94.7809 to 94.9431). Guided sweeps (a
  `SweepOptions.Binormal` edge or wire) change too. Sweeps along lines and arcs, and single-section sweeps, are unchanged. A multi-section sweep that still passes further from a section than
  its tolerance, or that couldn't be measured against them, warns `modeling.sweep-warning`, carrying the kernel's
  `construction.sweep-misses-section` message and its values `largest`, `tolerance` and `section`.
