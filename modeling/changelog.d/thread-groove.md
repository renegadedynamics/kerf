- **`IsInside` is right near threads and other B-spline faces, and the Booleans' checks no longer refuse a right result
  of a tapped part and its bolt** (kernel decisions 9501 and 9502; Swarf's request 43). The kernel's classifier missed
  a crossing where its line grazed a thin B-spline face, so `IsInside` of a point 0.01 into a cut thread's groove was
  true, and `Common` of a plate tapped M5 and a bolt through it with a 0.1 gap failed, saying its empty result was
  wrong; `IsInside` is now false there, and the common succeeds, empty. **New:** `ModelingDiagnostics.ClassificationUnknown`
  (`modeling.classification-unknown`). Where the kernel can't decide whether a point is inside (every line it tries
  touches a curved face too closely to prove where it crosses), `IsInside` throws `ModelingException` with it, naming
  the point, where it returned false; `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` fail with it in their
  result. Nothing in Kerf's tests reaches it; a point a little away is decided.
