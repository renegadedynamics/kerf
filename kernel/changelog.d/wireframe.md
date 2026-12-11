- `curve.Extrema(surface, curveRange, uRange, vRange)`: the local extrema of a curve's distance from a surface, as
  OCCT's `GeomAPI_ExtremaCurveSurface`, each a `CurveSurfaceExtremum` (the two points, their parameters and the
  distance). Only extrema inside the ranges are given, and a place where the curve crosses the surface needn't be among
  them. `geometry.extrema-failed` where they can't be computed, or where the curve keeps one distance from the surface,
  that distance then its value `distance`; a range with a NaN bound is an `ArgumentException` (decision 84008).
