- `curve.Extrema(surface, curveRange, u, v)`: the local extrema of a curve's distance from a surface, as OCCT's
  `GeomAPI_ExtremaCurveSurface`, each a `CurveSurfaceExtremum` (the two points, their parameters and the distance);
  `geometry.extrema-failed` where they can't be computed or the curve keeps one distance from the surface
  (decision 84008).
