- **`Surfaces.Fill` says what its face misses** (decision 87001): a G1 or G2 edge the face meets more than
  `FillOptions.AngularTolerance` off now fails, `construction.fill-not-tangent` (values `angle`, `tolerance`, `edge`),
  carrying the face (`TryGetInvalid`), where it was a success; a bounding edge the face strays from past
  `FillOptions.Tolerance3D` is the warning `construction.fill-inexact` with the figure, where the edge's tolerance was
  raised without a word. A cylinder's cap asked tangent to its side was returned flat, 90° off.
- **`Surfaces.Coons`**: the Coons patch of two, three or four sides, its edges on them exactly, over OCCT's
  `GeomFill_BSplineCurves` (Stretch style) (decision 87002).
