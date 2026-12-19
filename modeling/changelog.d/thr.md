### Fixed: `IsInside` on a solid damaged to 1e300 threw an `ArgumentException` that blamed the caller (lane THR)

- **`IsInside` and the other point classifications no longer let a zero-norm `ArgumentException` out of the kernel on a
  solid with a face damaged out of proportion** (kernel decision 97402): it read as the caller's misuse. Where the point
  can't be decided they throw the documented `ModelingException` with `MeasurementDiagnostics.ClassificationUnknown`, as
  for any undecided point.
- **`IsInside` never lets an unexpected kernel exception out** (kernel decision 97403): where the kernel's classifier
  fails, it throws its documented `ModelingException` (`ClassificationUnknown`), carrying the kernel's warning
  `measurement.classification-failed` that names the fault. Cancellation still throws `OperationCanceledException`.
