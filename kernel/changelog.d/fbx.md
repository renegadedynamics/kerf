- **Results change: were wrong. A trimmed face's optimal box is its own, or said not to be** (decision 90651). A side
  whose surface's extreme lies in the face's parameter range but outside the face (in a hole, or cut away by a trim) was
  the untrimmed surface's, reported as known: a 40 mm cube intersected with a sphere of radius 25 was ±25 where it is
  ±20, a spline revolved and cut by a slab 2 mm over, a lofted bulge 10. Such a side is now cut to the face's extreme
  where that is proved (a sphere's or a torus's critical points, a B-spline's, Bézier's or planar revolution's, classified
  in the trim); where it isn't, `CheckedBounds` is no longer `Known` (`measurement.box-fallback`). A face whose first
  four edges are its seam and poles but which has more (a sphere with a hole along y) is no longer taken as an untrimmed
  surface: `new Sphere(25) - Ry(new Cylinder(5, 60))` was ±25 in y where it is ±24.49. Faces on closed, non-periodic
  B-spline surfaces (common in STEP files) read their seam as boundary, so their boxes are never cut short. Every other
  box is the same to the bit.
- **Results change: were measured. A torus face that wraps round both its periods** (a torus with a hole through its tube) **has a known, tight box** (decision 90651, round 3): it was reported and measured from a mesh, about 140 times slower. A sphere octant's box, whose extremes lie at its corners, is known too.
- **Results change: were loose, called known. A part whose faces are revolutions with extremes on their edges** (STEP from other systems, OCCT's bug30790.step) **is now `Enclosure` or measured, and its `Bounds()` slower** (decision 90651): base boxed such faces up to 2.5·10⁻⁴ over and called them known; nothing cheap proves them tight, so `CheckedBounds` says so and `Bounds()` measures them, 3.2 times slower on that part (322 to 1,037 ms).
- **Breaking: a torus whose minor arc doesn't run forward by more than nothing and at most a turn is refused** with an
  `ArgumentOutOfRangeException` (decision 90652). A start of 360° with the end left at 360° made an empty solid, silently;
  0° to 720° twice the torus.
