- **Breaking: `Surfaces.Fill` says what its face misses** (decision 87001): a G1 or G2 edge the face meets more than
  `FillOptions.AngularTolerance` off now fails, `construction.fill-not-tangent` (values `angle`, `tolerance`, `edge`),
  carrying the face (`TryGetInvalid`), where it was a success, with any error the engine gave (an invalid face) beside
  it; a bounding edge the face strays from past `FillOptions.Tolerance3D` is the warning `construction.fill-inexact`
  (values `deviation`, `tolerance`, `edge`), where the edge's tolerance was raised without a word. A cylinder's cap
  asked tangent to its side was returned flat, 90° off. A caller that took such fills as done now gets a failure.
- **`Surfaces.Coons`**: the Coons patch of two, three or four sides, its edges on them exactly, over OCCT's
  `GeomFill_BSplineCurves` (Stretch style) (decision 87002).
- **Known: `Surfaces.Fill` through curved boundaries alone can be far from the surface expected** (decisions 87005,
  87010): at the default degree 3 a boundary on or near a conic (a ring, an ellipse) leaves the plate's inside to
  rounding (a saddle ring 4 mm high: its middle 7.3 mm up), OCCT's own behaviour (lane PLATEBULGE); across a lobed loop
  the plate dips past the loop's heights by its nature. `Fill` returns such plates without a word, as its remarks say;
  `Patch` chooses the degree and checks the result.
