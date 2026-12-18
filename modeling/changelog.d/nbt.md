### New

- **`NetworkSurface` tangent or curvature continuous at its boundary** (kernel decision 93401): `NetworkSurfaceOptions.TangentTo`
  and `CurvatureTo` (faces along the boundary curves, as `PatchOptions`' are), with `AngularTolerance` and
  `CurvatureTolerance`. The surface is then the variational fill of the four boundary curves through the inner ones:
  approximate (`Report.Exact` false), held within the tolerance of every curve and measured both ways, its angle and
  curvature error measured densely along each boundary curve (`Report.TangentAngle`, `CurvatureError`, and per curve),
  and proved free of folds. Not met, it is refused (`modeling.network-not-continuous`, naming the boundary curve, the
  point and the figure; `modeling.network-inexact` for an inner curve). A closed network, or one whose boundary isn't
  four of its curves meeting at their ends, is refused. With nothing asked, the exact Gordon surface as before. About
  1 to 2 s for a 4 x 4 network closing a gently curved hole, 4 to 16 s for strongly curved ones. A 2 x 2 network (no
  inner curves) is the G1 or G2 patch of its loop.

### Changed

- **`NetworkSurface`: closed curves whose seams don't line up** are refused before building as
  `modeling.network-seams-misaligned`, naming the curve and where it starts (kernel decision 93402); they were refused as
  a pinch or a kernel ordering failure.
- **`NetworkSurface`: networks far too large to build are refused at once** (kernel decision 93403): a lower bound on the
  poles from the kernel's merged knot vectors at the curves' own degree, refused before building past twice the limit;
  the poles built are counted after as before. Networks of curves sharing many knots (3 x 3 cubics of 150 knots: 23,716
  poles) still build. Independent splines whose degree the kernel raises (8 x 8 of 29 points: 1.6 million poles) are
  still refused after building, as before.
- **`NetworkSurface`: `Timeout` is honoured inside the exact build** (kernel decision 93404): a large network of curves
  whose knots don't line up (8 x 8 independent splines, 1.6 million poles) came back as `modeling.network-timed-out` only
  after the whole build, up to minutes on a loaded machine; it now returns within a few seconds of the limit.
- `Patch`: the variational fill's curvature refusal names the edge and point where the curvature is furthest off.
