### Fixed: `IsInside` on a solid damaged to 1e300 threw an undocumented exception (lane THR)

- **`IsInside` and the other point classifications no longer let an `OutOfRangeException` or a zero-norm
  `ArgumentException` out of the kernel on a solid with a face damaged out of proportion** (kernel decisions 97401 and
  97402). Where the point can't be decided they throw the documented `ModelingException` with
  `MeasurementDiagnostics.ClassificationUnknown`, as for any undecided point.
