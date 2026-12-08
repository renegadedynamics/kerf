- **Breaking: no public member throws an expected failure; the 31 that did return a `Result` under the same name**
  (batch A1b's kernel half, decisions 42001 to 42003). A measure that couldn't be confirmed, a point the classifier
  couldn't decide, a fit kept past its tolerance where nothing watched and a point by length that can't be given were
  thrown as `ArithmeticException` or `InvalidOperationException`; they are now the result's error, with the same code,
  message and values. `IntegrateVolume`, `IntegrateArea`, `IntegrateLength` and `CenterOfArea` return `Result<double>`
  and `Result<Point3D>`; `Bounds`, `OrientedBounds`, `Intersect` (a line), `Classify`, `ClassifyPoint`,
  `FaceParameterClassifier.Classify`, `ParameterAtLength` (on `Curve3D`, `EdgeCurve` and `WireCurve`), `Face.ToSurface`,
  `Wire.OrderedEdges`, `Wire.ToCurve`, `FilletRadiusBound`, `ChamferDistanceBound`, `OpenBoundaries`, `ConnectEdges` and
  `ModelNode.ToShape` return a result of what they returned. Read `.Value` for the old behaviour, now an
  `InvalidOperationException` carrying the failure's code: **a caller that caught `ArithmeticException` (an unconfirmed
  measure) catches nothing now and must read the result.** `python kernel/tools/kerf-rename/a1bk-lane.py <solution>`
  brings code up to them where the build flags it.
- **Breaking: `Face.OuterWire` and `Face.UVBounds` are methods returning a result, and `Edge.TryGetCurveOnFace` and
  `TryGetCurveOnPlane` are `CurveOnFace` and `CurveOnPlane`**, returning `Result<(Curve2D Curve, Interval Range)?>`, null
  where the edge has none (decision 42002).
- **A fit kept past its tolerance in these members is their result's warning `geometry.conversion-inexact`**, where it
  threw (decision 2990): each opens the scope every public operation opens (decision 2797). `CheckedBounds` gives an
  `Unknown` box with that warning as its reason; `BooleanVolumes.Check`, `CheckToleranceGrowth` and `OffsetVolumes.Check`
  and `CheckFaces` return it as their error.
- **Operations that returned a result and could still throw one now fail with it** (decision 42003): a Boolean whose
  spheres were turned and whose volume couldn't be confirmed; an offset, thickening or hollow whose check met a face's
  centre or a point it couldn't have; `Fillet2D` and `Chamfer2D` an edge's length; `Measure`, `IsOnFace`, `Extrude`,
  `Sweep`, `Partition`, a mesh made a solid, and the STL, glTF, 3MF and OBJ writers and glTF's reader, a fit kept past its
  tolerance (now a warning); so too the Booleans' check of their result's tolerance, `RetryWithSpheresTurned` and
  `Step.Write`'s assembly tree, which ran outside their scopes. `InexactFits.Watched` and the operations' boundaries catch
  all four.
- `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug` stay public and hidden
  (`[EditorBrowsable(Never)]`) until Kerf.Modeling checks its own arguments; nothing in the kernel uses them.
