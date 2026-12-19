### New

- **`Cancellation.Within(TimeSpan)`** (decision 97501): a scope like `Cancellation.Use` that cancels after the span. Past it
  the operation running throws **`TimeLimitExceededException`**, an `OperationCanceledException` naming the limit
  (`Limit`), so a limit reached is loud and told apart from a user's cancel. Scopes nest; the earliest limit stops the
  work. `Cancellation.ThrowIfRequested()` and `ThrowIfRequested(token)` are public, for a host's own loops.
- **`ChamferOptions.WorkLimitScale`** (1 by default; decision 97504): Kerf's own chamfer construction (where ChFi3d fails,
  and the rolling-ball chamfer from its fillet) has a counted budget of 2,000,000 steps; a budget spent fails
  `fillet.work-limit-reached`, values `steps` and `work-limit`.

### Breaking changes

- **`ChamferOptions.Timeout` is gone, and `fillet.timed-out` is `fillet.work-limit-reached`**
  (`FilletDiagnostics.TimedOut` is `WorkLimitReached`; decision 97502): Kerf has no time limits of its own. Bound the time
  with a token or `Cancellation.Within`.
- **`Surfaces.Folds` throws on cancel** (`OperationCanceledException`, or `TimeLimitExceededException`), where it returned
  "not proved": a cancelled proof is never a result a host would keep.
