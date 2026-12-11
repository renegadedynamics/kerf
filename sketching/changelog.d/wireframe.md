- **Points found after solving** (decision 84007; the guide's section 10, "Points found after solving"):
  `ConstrainedSketch.PointAlong(id, curve, fraction)` and `PointBetween(id, curve, from, to, fraction)` add a point found
  on a curve by arc length after each solve, given by `Position` and `GlobalPoint`, taking no part in the solve (the
  solution is the same with or without them) and `DerivedPoints` lists them. Tagged, it is a tagged point of
  `ToCurve()`'s curve, for `FindRegions` to carry on. One whose ends aren't on the curve once solved is the warning
  `sketching.derived-point-failed`, and `Position` or `GlobalPoint` of it throws `InvalidOperationException`, saying
  why; `SketchSolution.DerivedPosition(id)` asks without throwing, a `Result<Point2D>`.
