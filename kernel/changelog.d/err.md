### One `Bounds`; `Diagnostic.Whose`; `Diagnostic.Count` (unit ERR)

- **`Diagnostic.Count`**: how many times a warning was met, 1 unless Kerf.Modeling merged alike warnings one step met
  (the same severity, code, words, ids and values); compared by `Equals`, and said by `ToString` ("(3 times)").

- **Breaking: `MeasureOperations.Bounds` (`shape.Bounds()`) gives the box as far as it is known, and fails where none
  is** (decision 60006): known, the box to the bit; measured from a fine mesh, the box with `measurement.box-measured`;
  only an enclosure, the enclosure with `measurement.box-fallback`; not known (a face on a whole plane, a spline past a
  zero of its weight, a fit kept past its tolerance, a curve whose geometry won't load), a failure,
  `measurement.box-unknown`, saying why. It gave the whole space (±1e100) where the box wasn't known. Kerf.Modeling's
  `Bounds` forwards to it: one method for one concept. `CheckedBounds` gives a box whose geometry won't load as unknown,
  where it threw. Where a face's box fell back, `Bounds` now meshes it to measure the box, as Kerf.Modeling's did (a
  fraction of a second a face, up to seconds for one whose mesh is then refused), so it can take that long and can be
  canceled by the ambient cancellation (`Cancellation.Use`): it then throws `OperationCanceledException`, which it never
  did. It no longer runs inside the kernel's expected-failure wrapper.
- **Breaking: `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug` are gone**
  (decision 60005, decision 2830's second half). **`Diagnostic.Whose(exception)`** is the one way to ask whose an
  exception is: `Whose.Refusal` (Kerf.Modeling's `ModelingException`, by its exact type, thrown where a result couldn't
  be returned, not `kerf.engine-fault`; a type of another assembly deriving from `ResultFailureException` is not Kerf's), `Whose.Bug` (a fault Kerf met and said, an exception it marked as its own, or one of its own
  failures let out of a public member) or `Whose.NotKerfs` (everything else: an argument exception, the caller's broken
  precondition, a callback's exception, cancellation).
  An exception .NET wraps round another (`TargetInvocationException`, an `AggregateException` of one) is read as what
  it wraps; an aggregate of several is Kerf's bug if any of them is, else not Kerf's if any isn't, else a refusal.
