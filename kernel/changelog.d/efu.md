- **Fixed: a Boolean whose solid builder dropped faces returned what was left as success** (decision 94001): OCCT's
  bug25983_1 knurl fused with its mirror came out empty with its faces stating their fit's error, and a knurl and a piece
  (32.8 of 54.04) with OCCT's tolerances, with no alert. The engine now fails with `boolean.solid-builder-failed` where a
  face that bounds the result is in none of its solids and lies outside them (with a fuzzy value, a warning,
  `boolean.solid-builder-unused-faces`), and `BooleanOperations` makes such a Boolean again the ways it makes one proved
  wrong. The knurl with OCCT's understated tolerances, which passed as 54.029 by a fuzzy retry, 0.013 short, now fails.
- **Fixed: a Boolean made again the other way round or with a fuzzy value could be wrong by a piece of the crossing**
  (decision 94002): the knurl's fuse made the other way round was 54.0208 for 54.042. Such a result is now kept only where
  the common (for a common, the cut) made the same way agrees with it by volume; the knurl's fuse is 54.0371.
