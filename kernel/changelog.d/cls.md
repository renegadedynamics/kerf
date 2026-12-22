### Fixed: a point could be classified on the wrong side through a cleaned loft's faces (lane CLS)

- **The solid classifier's proof of its ray's crossings (decision 2941) now covers a B-spline face across its periodic
  surface's seam** (decision 96301). The clean (`UnifySameDomain`) merges the pieces of a loft's periodic B-spline face
  either side of its seam onto a trimmed surface reaching past the period (0.62 to 1.38 of a period 1 in the jacket of
  Kerf.Modeling's `BooleanVolumeTests`). Such a face had no proof, and where the ray left and re-entered it at a shallow
  angle, the face's intersector found only the re-entry: a point 1.87 inside the jacket's cut read OUT along that ray,
  unsaid. Its patches are now cut at the turns and placed back by the period.
- **Faces whose parameters pass a non-periodic surface's range** (by their pcurves' rounding or a little more) are now
  covered by the surface's end patches carried on as far (decision 96302); before, they had no proof either.
- **A B-spline or Bézier face the proof still can't cut into patches** (a zero weight, an edge with no pcurve) **leaves the
  ray unproved instead of proved**: the classifier tries other rays, and where none can be proved the point is UNKNOWN
  (`measurement.classification-unknown`), not silently IN or OUT (decision 96301).
- **The classifier's winding-number fallback no longer reads a point ON where a face's distance search didn't settle**
  (decision 96303); the point is undecided instead. A point 1.87 inside the jacket's cut read ON there.
- **How common:** on the cleaned jacket cut and three variants of it (the core moved or turned), 300 random points by 64
  random rays each, against the winding number of a fine mesh: 11 rays of 76,800 read the wrong side before, none now; the
  full classifier read 1 point of 1,200 wrong before, none now. The corpus's other B-spline solids and Kerf.Modeling's
  cleaned loft Booleans had none wrong either way. Classification costs the same within noise.
- **What it changes for users:** Booleans' volume checks (which classify points) on results with such faces, `ClassifyPoint`
  and Swarf's picking on them, and the Boolean's section cones (decision 3359), which read the same patches: a face past
  its surface's range, one piece "may touch anything" before, now has a cone per patch (which starts run can change, never a
  refusal).
