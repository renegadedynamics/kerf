- **Results change: were wrong. `Area`, `Volume`, `Center` and `MatrixOfInertia` of B-spline faces with knots crowded
  closer than 1e-12, and `DistanceTo` from a point to a B-spline edge with knots crowded within 1e-9 of an end, are
  right** (kernel decisions 90421 and 90423): an area was 1.9% short and a distance 0.042 too long, silently.
