### Fixed: classifying a point of a solid damaged to 1e300 threw out of the classifier (lane THR)

- **The classifier says UNKNOWN where the solid's box reaches past the kernel's infinity, 2e100, on a side where it
  isn't open** (decision 97402): a face damaged out of proportion (a pole at 1e300) can't have a line's crossings with
  it computed in doubles. Before, `ClassifyPoint` on the repository's damaged lofts (`1822-loft`, `78-loft`,
  `846-loft`) threw a zero-norm `ArgumentException` from inside the classifier (from a line's intersection with the
  damaged face, from the fallback lines, or from the point at infinity's classification for a point outside the box),
  which read as the caller's misuse. A point on a vertex or edge of such a solid is still ON.
- **The point/surface extrema no longer throw from a point whose square distance to the surface overflows** (decision
  97401; past about 1.3e154). The nearest-point recovery added in this release (decision 94801) read the nearest extremum
  by an index none could set where every extremum was infinitely far, and threw `OutOfRangeException`
  ("NCollection_Sequence::Value") out of `ExtPS` (so `Surface.Project` answered no point). It now adds nothing there, and
  the extrema are OCCT's.
- **A point's classification never lets an unexpected exception out** (decision 97403): `ClassifyPoint` and `Classify`
  answer `Containment.Unknown` with the warning `measurement.classification-failed`, which names the exception's type,
  message and where it was thrown. Cancellation and the caller's misuse (a point past 2e100, a NaN tolerance) still throw.
