- **Breaking: `IsOnFace` returns `Result<bool>`, a failure with `measurement.classification-unknown` where the
  classifier can't decide the point** (decision 4111; batch A1 of the 0.10 API review), naming the point and why, where
  it threw an `ArithmeticException` whose `Diagnostic.FromException` was that code. **What a caller does:** read the
  result (`shape.IsOnFace(p).TryGetValue(out bool on)`); `.Value` where the point is known not to graze a B-spline face.
- **The public API records (`docs/api/public-api.txt` and the modelling and sketching layers') print generic
  constraints, tuple element names and a type parameter's nullability exactly** (decision 4112): `Result<T>.Value` is
  `T`, not `T?`, as its annotation says. No API changed with it.
