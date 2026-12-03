- **`Bounds()` says when a box falls back** (kernel decision 12701). A face whose box couldn't be had exactly (a spline
  continued past its knots through a zero of its weight, whose box is the whole space; a surface that can't be evaluated
  where its box is read) raises the warning `measurement.box-fallback`, the box a coarser enclosure that still holds it.
- **Breaking: `Operations.BoundingBox` returns `Result<ModelShape>`,** a failure with the new
  `modeling.box-not-finite` (`ModelingDiagnostics.BoxNotFinite`), naming the shape, where a shape's box fell back to the
  whole space (kernel decision 12701; decisions 4105 and 4114 made the operations that can fail return results, and a
  valid part can now give one). It built a solid of the box whatever it was, 2e100 across for one that is the whole
  space. A shape whose geometry is unbounded (a face on a whole plane) still throws `ArgumentException`, as misuse.
  **What a caller does:** read the result (`.Value` where the shapes are known to be bounded, or `TryGetValue`).
