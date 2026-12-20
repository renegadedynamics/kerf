### Breaking changes

- **No time limits, and no time options** (kernel decisions 97501 to 97506; the owner's rulings of 19 Dec). A result now
  depends only on its inputs, never on how busy the machine is. Removed, with no alias: `ModelLoftOptions.TimeLimit`
  (20 s by default), `PatchOptions.Timeout`, `NetworkSurfaceOptions.Timeout`, `ProjectionOptions.Timeout`,
  `SectionCurveOptions.Timeout`, and the codes `modeling.patch-timed-out`, `modeling.network-timed-out` and
  `modeling.curve-timed-out`. Bound the time with a token, or with `Cancellation.Within(TimeSpan)` (below): a limit
  reached throws `TimeLimitExceededException`, never a refusal. `docs/name-map/renames/0.13.0.tsv` lists them.

### New

- **`ModelLoftOptions.WorkLimitScale`** (1 by default): the loft's proofs (folds and crossings, Curvature ends) have one
  deterministic work budget for the whole loft, every build and weight trial, in place of the 20 s clock; a budget spent
  refuses the loft `modeling.loft-not-proved` with the values `work` and `work-limit` (was `time-limit`), the message naming
  the budget. The scale multiplies every one of the loft's proof budgets (the work, the 4,096 pieces of a Curvature end,
  the fold proof's halvings and pieces).
- **`Cancellation.Within(TimeSpan)` and `TimeLimitExceededException`** (from the kernel): see its changelog.

### Results change

- **A patch's surface no longer depends on the clock** (decision 97505, in place of 93105's time split): the variational
  fill runs to its end, and the plate is tried only where the fill refuses.
- **The chamfer's refusal for work** says "couldn't be built within its work budget of N steps; … raise
  ChamferOptions.WorkLimitScale" in place of the time limit's message.
- Lofts the 20 s limit refused on a loaded machine (degree-25 bunched faces under a Curvature end) now build on every
  machine; one whose proofs need more than the budget is refused alike everywhere.
