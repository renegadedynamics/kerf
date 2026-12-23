### Breaking changes: no time limits, and no time options

- **Kerf has no time limits of its own** (kernel decisions 97501 to 97506). A result depends only on its inputs, never on
  how busy the machine is. Removed, with no alias: `ModelLoftOptions.TimeLimit` (20 s by default), `PatchOptions.Timeout`
  and the code `modeling.patch-timed-out`. Bound the time with a token, or with `Cancellation.Within(TimeSpan)`: a limit
  reached throws `TimeLimitExceededException`, never a refusal. `docs/name-map/renames/0.13.0.tsv` lists them.
- **`ModelLoftOptions.WorkLimitScale`** (1 by default): the loft's proofs (folds and crossings, Curvature ends) have one
  counted work budget for the whole loft, every build and weight trial, in place of the 20 s clock; a budget spent
  refuses the loft `modeling.loft-not-proved` with the values `work` and `work-limit` (was `time-limit`). The scale
  multiplies every one of the loft's proof budgets.
- **The chamfer's refusal for work** says "couldn't be built within its work budget of N steps; … raise
  ChamferOptions.WorkLimitScale" in place of the time limit's message.

### Results change: lofts refused only for time or work

- **Lofts the 20 s limit refused on a loaded machine** now build on every machine; one whose proofs need more than the
  budget is refused alike everywhere.
- **Lofts of many spans are no longer refused only because the fold proof ran out of work** (decision 95601). Its budget
  was 100,000 halvings, which a face of many spans spends without finding anything (a road surface of 8 sections with
  points 2 mm apart needs 109,822); it is now 32 halvings for each of the loft's patches where that is more, up to
  400,000. That road loft builds (2.2 s). A loft the proof can't settle is still refused, within a few seconds.
