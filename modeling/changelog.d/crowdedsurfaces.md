- **Results change: were wrong. `Area`, `Volume`, `Center` and `MatrixOfInertia` of B-spline faces with knots crowded
  closer than 1e-12, and `DistanceTo` from a point to a B-spline edge with knots crowded within 1e-9 of an end, are
  right** (kernel decisions 90421 and 90423): an area was 1.9% short and a distance 0.042 too long, silently.
- **Results change: were wrong. The same holds where the face's knots crowd in V or at both ends** (kernel decision
  90425), and a NURBS conversion of a face whose bounds lie a hair outside its surface's knot range no longer throws
  where the knots crowd anywhere (kernel decision 90424).
