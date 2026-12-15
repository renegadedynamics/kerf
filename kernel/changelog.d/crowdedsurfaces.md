- **Results change: were wrong. On a B-spline face whose knots crowd closer than 1e-12, `Area`, `Volume`, the center
  and the moments are right** (decision 90421). A face with u knots k⁸ over 100 spans measured 1.9% short, and a prism
  under it 1.3% short in volume. Faces whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `BSplineSurface.Segment` and the law's `Segment` keep every span on crowded knots**
  (decision 90422). They dropped a span and were up to 0.29 off the surface.
- **Results change: were wrong. The distance from a point to a B-spline curve is right where its knots crowd within
  1e-9 of the range's ends** (decision 90423). It was up to 0.042 too long on knots k⁸.
