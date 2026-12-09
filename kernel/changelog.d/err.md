### One `Bounds`; `Diagnostic.Whose` (unit ERR)

- **Breaking: `MeasureOperations.Bounds` (`shape.Bounds()`) gives the box as far as it is known, and fails where none
  is** (decision 60006): known, the box to the bit; measured from a fine mesh, the box with `measurement.box-measured`;
  only an enclosure, the enclosure with `measurement.box-fallback`; not known (a face on a whole plane, a spline past a
  zero of its weight, a fit kept past its tolerance, a curve whose geometry won't load), a failure,
  `measurement.box-unknown`, saying why. It gave the whole space (±1e100) where the box wasn't known. Kerf.Modeling's
  `Bounds` forwards to it: one method for one concept. `CheckedBounds` gives a box whose geometry won't load as unknown,
  where it threw.
- **Breaking: `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug` are gone**
  (decision 60005, decision 2830's second half). **`Diagnostic.Whose(exception)`** is the one way to ask whose an
  exception is: `Whose.Refusal` (a `ResultFailureException` Kerf threw where a result couldn't be returned, not
  `kerf.engine-fault`), `Whose.Bug` (a fault Kerf met and said, an exception it marked as its own, or one of its own
  failures let out of a public member) or `Whose.NotKerfs` (everything else: an argument exception, the caller's broken
  precondition, a callback's exception, cancellation).
