- **`Bounds()` says when a box falls back, and `BoundingBox` refuses an unbounded box** (kernel decision 12701). A
  face whose box couldn't be had exactly (a spline continued past its knots through a zero of its weight, whose box is
  the whole space; a surface that can't be evaluated where its box is read) raises the warning
  `measurement.box-fallback`, saying whether the box is coarser than the shape or leaves a face out. `BoundingBox` built
  a solid from the box whatever it was, 2e100 across for one that is the whole space; it now throws `ArgumentException`
  for a box that isn't finite, saying why.
