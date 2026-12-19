### Fixed: classifying a point of a solid damaged to 1e300 threw out of the classifier (lane THR)

- **The point/surface extrema no longer throw where every extremum is at an infinite distance** (decision 97401). The
  nearest-point recovery added in this release (decision 94801) read the nearest extremum by an index none could set
  where a surface damaged out of doubles (a pole at 1e300) put every one infinitely far, and threw
  `OutOfRangeException` ("NCollection_Sequence::Value") out of `ExtPS`, `Surface.Project` and the solid classifier
  (`ClassifyPoint`, `SolidClassifier`). It now adds nothing there, and the extrema are OCCT's.
- **The classifier says UNKNOWN, not a zero-norm exception, where the solid's box reaches past the kernel's infinity,
  2e100** (decision 97402): its fallback lines can't be placed across such a box in doubles. `ClassifyPoint` on the
  repository's damaged lofts (`1822-loft`, `78-loft`, `846-loft`) now answers for every point instead of throwing.
