- **Tags on a sketch's points and curves** (decision 83006): `ConstrainedSketch.Tag("seam", "bottom.start")`,
  `Untag` and `Tags`, kept through every change and solve. `SketchSolution.ToCurve()` (and `ToCurve(ids)`) makes the
  solved edges into one Kerf.Modeling `Curve` carrying them, a curve's tag on its edge and a point's on the vertex of
  every edge end joined to it by `Coincident`, for `Operations.FindRegions` to carry on to the faces; made once, so
  asked again it is the same object. `SketchEdge.Tags` gives an edge's own, only to read: `Edges()` carry no tags into
  `FindRegions`; give it `ToCurve(ids)`. A tag with nothing to be on (a center, a
  spline's inner control point, a curve left out) is a warning, `sketching.tag-not-on-curve`, with the tag and the
  point or curve as its ids.
