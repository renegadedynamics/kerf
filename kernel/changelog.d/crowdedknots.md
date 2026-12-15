- **Results change: were wrong. On a B-spline whose knots crowd closer than 1e-12 (knots k⁸ toward one end), `Length`,
  `PositionAt`, `TangentAt`, `PlacementAt` and `ParameterAt` are right** (decision 90381). The length straddled the
  crowded spans: 80.36 for 80.65 on a degree-9 wave, and its start point given at the fifth pole. Every point was on the
  curve, so nothing said so. Curves whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `Segment` and the Bézier conversion keep every span on knots closer than 1e-9**
  (decision 90382). They dropped the first span, 1.3 off the curve, and the loft's proved bend was bounded on that copy.
- **Results change: were wrong. On a B-spline with a span under 1e-4 of its range, a point at a length found by OCCT's
  search is checked by the length to it and, where that is off, found by walking the spans** (decision 90383). Knots k⁴
  on 97 spans put the point at 0.005 of the length 4.3e-3 from the right one. Curves without such a span are untouched.
