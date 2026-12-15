- **Results change: were wrong. On a B-spline whose knots crowd closer than 1e-12 (knots k⁸ toward one end), `Length`,
  `PositionAt`, `TangentAt`, `PlacementAt` and `ParameterAt` are right** (decision 90381). The length straddled the
  crowded spans: 80.36 for 80.65 on a degree-9 wave, and its start point given at the fifth pole. Every point was on the
  curve, so nothing said so. Curves whose knots are 2e-12 or more apart give the same figures to the bit.
- **Results change: were wrong. `Segment` and the Bézier conversion keep every span on knots closer than 1e-9**
  (decision 90382). They dropped the first span, 1.3 off the curve, and the loft's proved bend was bounded on that copy.
