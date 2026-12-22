### Fixed: a loft overlapping itself along its seam built; thin sweeps check faster (lane SFO)

- **Fixed: `Loft` and `Sweep` of a shape whose parts overlap along a closed face's seam could build valid**
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decision 99901): a loft through circles along a hairpin
  whose legs run side by side built with its legs overlapping by up to 1.5e-4 of its size. The smooth loft of round
  sections is now refused at every overlap tried that is more than the tolerance, at every size and place tried, and its
  clear neighbours build.
- **The misses this left are fixed by lane LEC** (kernel decision 99901; kernel decision 82401, placeholder): a ruled loft whose legs
  overlap at the circles between its faces, a smooth loft whose parts touch along a corner of its section or at its
  end ring, and one that closes in a sharp crease and crosses itself beside it, which all built valid after this fix,
  are now refused. What still builds is listed there: a flat end pressed onto a flat side, and the tip of a loft to a
  point pushed into its own side.
- **Faster: the self-crossing check of `Sweep` and `Loft` on thin sections** (kernel decision 99902), with every verdict
  unchanged. Thin sweeps
  along a closed spline take a median 1.28 times as long as before the check of 0.13.0 (1.85 times before this); the
  worst single sweep takes 3.2 times as long (single readings reach 5.5).
