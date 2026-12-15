- **Results change: were wrong. A trimmed face's optimal box is its own, or said not to be** (decision 90651). A side
  whose surface's extreme lies in the face's parameter range but outside the face (in a hole, or cut away by a trim) was
  the untrimmed surface's, reported as known: a 40 mm cube intersected with a sphere of radius 25 was ±25 where it is
  ±20, a spline revolved and cut by a slab 2 mm over, a lofted bulge 10. Such a side is now cut to the face's extreme
  where that is proved (a sphere's or a torus's critical points, a B-spline's, Bézier's or planar revolution's, classified
  in the trim); where it isn't, `CheckedBounds` is no longer `Known` (`measurement.box-fallback`). Every other box is the
  same to the bit.
- **Breaking: a torus whose minor arc doesn't run forward by more than nothing and at most a turn is refused** with an
  `ArgumentOutOfRangeException` (decision 90652). A start of 360° with the end left at 360° made an empty solid, silently;
  0° to 720° twice the torus.
