- **`Diagnostic.Whose` says `Whose.Caller` of an argument exception Kerf threw** (decision 91052; Swarf's requests 70
  and 80): a precondition the caller broke (`new Color(2, 0, 0)`, `new Direction3D(0, 0, 0)`, a size out of range),
  told apart from the same .NET types thrown by anyone else, which stay `Whose.NotKerfs`. Trim-safe: no reflection,
  the same answer ahead of time. The value is added last, so `NotKerfs`, `Refusal` and `Bug` keep theirs.
- **An index past the end of one of the kernel's own collections is `Whose.Bug`** (decision 91053; request 80): the same
  `ArgumentOutOfRangeException`, type and words, now marked as Kerf's fault, so it isn't read as the caller's.
- **The kernel's expected failures are `Whose.Refusal`** should one ever leave a public member (decision 91051; request
  71): `measurement.accuracy-unconfirmed`, `geometry.conversion-inexact`, `measurement.classification-unknown`,
  `measurement.length-past-end`. None is known to escape.
- **Reading a failed `Result<T>.Value` throws an exception carrying the result's diagnostics** (decision 91054; request
  79): still an `InvalidOperationException` with the same message, now a `ResultFailureException` (`Error`,
  `Diagnostics`), which `Whose` reads as its error says: `Refusal`, or `Bug` for `kerf.engine-fault`. A test of the exact
  type (`Assert.Throws<InvalidOperationException>`) needs `ThrowsAny`. A default result's is as before, `NotKerfs`.
- **`Severity.Info`, below a warning** (decision 91055; request 76, the owner's decision): worth knowing, needing no
  attention; `Diagnostic.Info(code, message)`; printed `info code: …`. `enum Severity { Info, Warning, Error }`, so
  `Warning` and `Error` are now 1 and 2, and `severity >= Severity.Warning` asks for attention.
  `boolean.made-again-closed` with `exact` 1 (the result as sure as a Boolean never made again) is now an info, and so
  is one whose gaps left are all within tolerance (`gaps-left` more than 0 and `gaps-left-within-tolerance` equal to it:
  each within a tenth of its vertex's tolerance and the result valid to the exact check; decision 91057, the owner's
  ruling on Swarf's request 75, the leaning bowl). Otherwise it is still a warning. The exact check reads the kernel's
  result before Kerf.Modeling's clean, so it errs toward a warning.
- **A check of data only Kerf makes is `Whose.Bug`** (decision 91053, corrected by review 1): 32 more sites (a fit's
  deviation and sources, a Bernstein patch's coefficients, a box Kerf measured, a box index's corners, the diagnostics
  Kerf translates, the mesher's extraction) throw the same exception, marked as Kerf's fault, not the caller's.
- **A layer's broken internal invariant is `Whose.Bug`** (decision 91062), where it was `NotKerfs`.
- **`Whose.Caller` is documented as it is**: an argument Kerf refused, the caller's input, usually checkable without the
  geometry, sometimes decided by it (decision 91061 lists those).
- **Reading a failed result's value says its error once**: its message no longer ends the error's sentence with two
  periods ("…a failure.. Check IsSuccess").
