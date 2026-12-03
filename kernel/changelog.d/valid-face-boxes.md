- **A valid face's boxes hold it on every kind of surface** (decision 12701). A face whose pcurves run past its
  surface's bounds is the surface there, but `BoundingBox()` stopped at the bounds unless the surface was a B-spline or
  Bézier patch or a sweep of a spline curve: a trimmed cylinder's or cone's face, an offset trimmed plane's, sphere's or
  torus's, an offset sphere's past a pole, and the faces of revolutions and extrusions of trimmed or offset curves were
  short by up to 1.5, and by up to 20.8 on an offset rational spline. Every kind now reads the range the face's pcurves
  reach; a face inside its bounds is bounded as before, to the bit.
- **A face's optimal box is cut back to its edges only where that is proved** (decision 12701).
  `BoundingBox(optimal: true)` (and modeling's `Bounds()`) cut a side back to the face's edges wherever a sampled search
  found no extremum of the surface beyond them, which proves nothing: an offset spline's face was 0.118 short. A side is
  now cut only where no interior critical point of that coordinate is proved to lie beyond the edges (B-spline and Bézier
  surfaces and offsets of them, spheres and tori); otherwise it is the surface's box over the face's range. **What a
  caller sees:** optimal boxes that held mostly stay as large or grow: of a sweep of 638 that held, 241
  grew, 99 by more than 0.5 and the most 4.7 (12% of the face's size), mostly faces of revolutions, for which no cut is
  proved yet, and 33 shrank a little, where the proof cuts a side the old search left, every one still holding its face; build123d's `box_and_sphere` box is now ±2.5 in x and y where the solid reaches ±2, and a filling
  surface's face with a hole is boxed down to −5.12766 where the face stops at −5.11339. A proof that classifies a
  face's region will tighten them.
- **A box query returns a box, and says when it is coarser** (decision 12701). A face of an offset surface whose normal
  isn't defined somewhere on it (an offset of a turned line or a cone across its apex, of a turned parabola or
  hyperbola) could throw from either box; its optimal box is now its loose box there, and its loose box the whole space
  where that can't be had. Each such face is reported by the warning `measurement.box-fallback`: on the new
  `CheckedBoundingBox()` (a `Result<BoundingBox>`, `MeasureOperations.BoxFallback` its code), on modeling's `Bounds()`,
  and on every engine operation's result. Only an undefined value or derivative falls back; any other failure throws.
  A box that is the whole space where its face is finite (a spline continued through a zero of its weight) is reported
  the same way; it was silent. A face whose box can't be had at all is left out of its shape's box, which keeps its
  other faces and says it may not hold that one, where the whole shape's box was the whole space.
- **An offset cone's box holds it past its apex** (decision 12701). Past the apex an offset cone is evaluated two ways,
  2d apart: through its equivalent cone as made, and through its normal once reversed or transformed. Its boxes held
  only the first, and a reversed offset cone's face across its apex was 0.84 short; a range past the apex is now bounded
  by the basis grown by the offset, which holds both.
- **An offset of a turned line or a cone is bounded by its edges only where it is ruled** (decision 12701): where the
  line is parallel to the axis, or the face is proved off the apex (and, for a cone, on its reference nappe). An offset
  of a turned skew line (a hyperboloid) isn't ruled, and is now searched.
- **A seam with one pcurve is found through STEP's noise** (decision 12701). A face whose seam has one pcurve where it
  needs two was read as valid where its arcs' pcurves ended 1e-7 short of the period or ran past it; such a face is now
  bounded as decision 12602 bounds a face with an edge it can't read.
