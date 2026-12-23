### Fixed: lofts and sweeps that cross themselves

- **A loft or a sweep crossing itself could build valid, depending on its size and place** (`construction.loft-folds`,
  `construction.sweep-folds`; decisions 99401, 99901): through circles along a helix reaching its next coil, refused at
  the origin and built 1e6 from it and at 1e3 times the size; through many sections; two strands crossing by a
  thousandth of their tubes; and along a hairpin whose legs overlap along the closed face's seam. Those tried are now
  refused at 1e-3 to 1e3 times the size and up to 1e6 from the origin, and their clear neighbors build.
- **A sweep or a loft of a thin section along a bent path is no longer refused as crossing itself where it doesn't**
  (decision 98401): a crossing found on the faces' coarse grids is now confirmed on the surfaces. The check stops at a
  cancel or a time limit.
- **Known fault, not new, and silent: a ruled loft's overlapping legs can still build valid** (decision 99901). An
  example: a ruled loft through circles along a hairpin 20 long, its legs 2 apart, the circles turned 37° so that the
  seam is off the line where the legs touch, builds with its legs overlapping by up to 2.9e-3, and is refused at 9.9e-3.
  A smooth loft can miss too where the parts touch along a corner of its section or at its end ring (up to 2.9e-2), or
  where it closes on itself in a crease of 120° or more and crosses itself beside it.
- **Slower:** sweeps of thin sections along a closed spline take a median 1.28 times as long as in 0.12.1 (the worst
  single sweep 3.2 times), for the check (99902).
