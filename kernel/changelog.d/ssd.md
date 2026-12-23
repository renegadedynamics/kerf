### New: the section of two faces as geometry

- **`BooleanOperations.SectionCurves(Face first, Face second, options, cancellationToken)`** (decisions 92501, 94701):
  `Result<SectionCurves>`, without building a shape. Each `SectionPiece` (in `Curves`) has its 3D curve and range, its
  curves in both faces' parameters (`OnFirst`, `OnSecond`) and a `Tolerance` that covers all three; each `SectionTouch`
  (in `Touches`) is a point where the faces only touch, with its parameters on both. Pairs of planes, cylinders, cones,
  spheres and tori bounded by their own parameter ranges are intersected in closed form where the curves are lines and
  conics, about twice as fast as `Section` (a plane and a sphere 0.33 ms against 0.73). Other faces go the section's
  way, at its cost. `Section`'s checks apply, with its codes. On the surface/surface corpus it passes 87 of 119 against
  `Section`'s 83.
