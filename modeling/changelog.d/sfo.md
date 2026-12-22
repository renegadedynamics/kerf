### Fixed: a loft overlapping itself along its seam built; thin sweeps check faster (lane SFO)

- **Fixed: `Loft` and `Sweep` of a shape whose parts overlap along a closed face's seam could build valid**
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decision 99901): a loft through circles along a hairpin
  whose legs run side by side built with its legs overlapping by up to 1.5e-4 of its size. It is now refused wherever
  the overlap is more than the tolerance, at every size and place tried, and its clear neighbours build.
- **Faster: the self-crossing check of `Sweep` and `Loft` on thin sections** (kernel decision 99902), with every verdict
  unchanged. Thin sweeps
  along a closed spline take about 1.3 times as long as before the check of 0.13.0 (1.9 times before this).
