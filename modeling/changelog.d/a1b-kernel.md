- **Breaking: `Face.OuterWire()` is the kernel's, a `Result<Wire>`** (the kernel's decision 42002): the kernel's `Face`
  has an `OuterWire()` method now, which hides this layer's extension of the same name, so the extension is gone (one
  name per concept). Read `.Value`, or `.TryGetValue`. An empty face's still throws "An empty Face has no outer wire."
- Kernel members this layer calls that return a result since 0.11 (`IntegrateVolume`, `Bounds`, `ParameterAtLength`, …,
  decision 42001) fail as before where an operation is round them: their failure is said in its context ("volume failed:
  …"), with the same diagnostics, as when the kernel threw it. **A fit kept past its tolerance there, which the kernel
  threw, is now its warning `geometry.conversion-inexact`, raised to the scopes open** (`Warnings.Capture()`, or the
  result of the operation round it), and the value is used.
- **Breaking: where no operation is round such a call, its failure is a `ModelingException`** (an
  `InvalidOperationException`) where the kernel's `ArithmeticException` was thrown: `Shape1D.Length`, a shape's measures
  by dimension, a face's surface. A caller that caught `ArithmeticException` there (an unconfirmed length) catches it as
  `ModelingException` now, with the same code and message.
- `Kerf.Topology.Shape.Bounds()` is the kernel's, a `Result<BoundingBox>`; this layer's `ModelShape.Bounds()` stays a
  `BoundingBox`, failing as its operations do. One concept, two receivers: the layer's says its failure (and raises its
  warnings) as every member of this layer does, the kernel's returns it; batch ERR takes them together.
