- **Results change: were wrong. On a B-spline face whose knots crowd closer than 1e-12, `Area`, `Volume`, the center
  and the moments are right** (decision 90421). A face with u knots k⁸ over 100 spans measured 1.9% short, and a prism
  under it 1.3% short in volume. Faces whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `BSplineSurface.Segment` and the law's `Segment` keep every span on crowded knots**
  (decision 90422). They dropped a span and were up to 0.29 off the surface.
- **Results change: were wrong. The distance from a point to a B-spline curve is right where its knots crowd within
  1e-9 of the range's ends** (decision 90423). It was up to 0.042 too long on knots k⁸.
- **Results change: were wrong or refused. `Segment` on B-spline curves (3D and 2D), surfaces and laws takes a bound a
  hair outside the knot range as the end knot, and moves a bound onto a knot only where that moves the end by less than
  1e-7** (decision 90424, replacing the least-gap caps of 90382 and 90422). Bounds ±1e-12 or ±1e-10 outside the range
  threw "The geometry can't be constructed" once any two knots were closer than the tolerance (even 1e-13 apart in the
  middle), and a bound within half a crowded gap of a knot started the segment up to 0.33 off. Segments whose bounds have
  no knot within the tolerance but the one they stand on are the same to the bit.
- **Results change: were wrong. `Area`, `Volume` and the moments of a B-spline face whose knots crowd in V, or at both
  ends, are right** (decision 90425): -0.97% (area) and -0.33% (volume) on k⁸ V knots, and -1.0% with V knots crowded at
  both ends.
- `Segment` of a B-spline curve, surface or law merges a bound with a knot within OCCT's tolerance as OCCT does, except where the knots about the bound are crowded (decision 90426). This restores parity with OCCT on ordinary files.
