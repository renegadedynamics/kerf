### Fixed: lofts and sweeps that cross themselves

- **`Loft` and `Sweep` of a shape crossing itself could build valid**, depending on its size and place
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decisions 99401, 99901): a loft through circles along a
  helix reaching its next coil was refused at the origin and built 1e6 from it and at 1e3 times the size; one along a
  hairpin whose legs run side by side built with its legs overlapping by up to 1.5e-4 of its size. The kinds tried are
  now refused at every size and place, and their clear neighbors build.
- **Thin sweeps refused as crossing themselves where they don't now build** (kernel decision 98401): a square of 0.2
  offset 0.6 along a closed spline, and L, U and polygon sections, were refused at some tolerances and built at others.
  The check stops at a cancel or a time limit.
- **Known fault, not new, and silent: a ruled loft's overlapping legs can still build valid** (kernel decision 99901). An
  example: a ruled loft through circles along a hairpin 20 long, its legs 2 apart, the circles turned 37° so that the seam
  is off the line where the legs touch, builds with its legs overlapping by up to 2.9e-3, and is refused at 9.9e-3. A
  smooth loft can miss too where the parts touch along a corner of its section or at its end ring (up to 2.9e-2), or where
  it closes on itself in a crease of 120° or more and crosses itself beside it. Leave parts of lofts that run beside each
  other more room than that.
- **Slower:** thin sweeps along a closed spline take a median 1.28 times as long as in 0.12.1, for the check; the worst
  single sweep takes 3.2 times as long (99902).
