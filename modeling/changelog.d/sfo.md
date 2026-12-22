### Fixed: a loft overlapping itself along its seam built; thin sweeps check faster (lane SFO)

- **Fixed: `Loft` and `Sweep` of a shape whose parts overlap along a closed face's seam could build valid**
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decision 99901): a loft through circles along a hairpin
  whose legs run side by side built with its legs overlapping by up to 1.5e-4 of its size. The smooth loft of round
  sections is now refused at every overlap tried that is more than the tolerance, at every size and place tried, and its
  clear neighbours build.
- **Known miss, not new: a ruled loft's overlapping legs can still build valid, without a word** (kernel decision 99901):
  the ruled loft through circles along the same hairpin (20 long, its legs 2 apart), the circles turned 37° so that its seam
  is off the line where the legs touch, builds with its legs overlapping by up to a measured 2.9e-3, and is refused at
  9.9e-3; the same in proportion at a thousandth and a thousand times the size. With its seam on that line it is refused
  from the least overlap tried, 6e-6. A smooth loft can miss too where the parts touch along a corner of its section or
  at its end ring: sections with a corner at their seam pointing at the other leg built overlapping by up to 2.9e-2.
  So can one that closes on itself in a sharp crease (120° or more) and crosses itself right beside it.
  Leave parts of such lofts that run beside each other more room than that.
- **Faster: the self-crossing check of `Sweep` and `Loft` on thin sections** (kernel decision 99902), with every verdict
  unchanged. Thin sweeps
  along a closed spline take a median 1.28 times as long as before the check of 0.13.0 (1.85 times before this); the
  worst single sweep takes 3.2 times as long (single readings reach 5.5).
