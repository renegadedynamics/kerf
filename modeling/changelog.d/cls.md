### Fixed: points inside a cleaned loft could read outside (lane CLS)

- **`ClassifyPoint` and the Boolean volume checks read the right side of a solid whose cleaned faces cross a periodic
  loft's seam** (kernel decisions 96301 to 96303). The cut of `BooleanVolumeTests`' lofted jacket less its core, cleaned,
  has two such faces; a point 1.87 inside read OUT along one of the classifier's rays, which made the volume check refuse
  the clean (lane EXT then aimed the ray elsewhere; the cause is mended here). Measured on that cut and three variants of
  it, 300 random points each against the winding number of a fine mesh: 11 of 76,800 random rays read the wrong side
  before, and the classifier as it aims read 1 point of 1,200 wrong; none now.
- **Where the classifier can't prove a ray's crossings with a B-spline face it can't cut into patches** (a zero weight, an
  edge with no pcurve), the point is now UNKNOWN (`measurement.classification-unknown`) rather than silently IN or OUT.
