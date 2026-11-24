- **`IsInside` is right near threads and other B-spline faces, and the Booleans' checks no longer refuse a right result
  of a tapped part and its bolt** (kernel decisions 9501 and 9502; Swarf's request 43). The kernel's classifier missed a
  crossing where its line grazed a thin B-spline face, so `IsInside` of a point 0.01 into a cut thread's groove was
  true, and `Common` and `Subtract` of a plate tapped M5 and a bolt through it with a 0.1 gap failed, saying their
  results were wrong; `IsInside` is now false there, and both succeed.
- **Breaking: `IsInside` (of a solid or of a face) throws, and the hole operations fail, where the kernel can't decide
  whether a point is inside or on it** (kernel decision 9502). New: `ModelingDiagnostics.ClassificationUnknown`
  (`modeling.classification-unknown`). Where no line the kernel's classifier tries can be proved to cross the shape's
  curved faces where it does, `IsInside` throws `ModelingException` with it, naming the point, where a solid's returned
  false and a face's threw .NET's `ArithmeticException`; `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` fail
  with it in their result. Other operations may fail with the kernel's `measurement.classification-unknown` for the same
  reason. `IsValid` never throws for it: such a shape isn't valid, as its check can't vouch for it. **What a caller
  does:** where a point may lie on or very near a curved face, or the shape may be invalid, catch `ModelingException`
  around `IsInside`. Nothing in Kerf's tests reaches it.
