### Results change (lane RLB)

- **Lofts of many spans are no longer refused only because the fold proof ran out of work** (kernel decision 95601).
  The proof that a loft doesn't run into itself had a fixed budget of 100,000 halvings, which a face of many spans
  spends without finding anything (a road surface of 8 sections with points 2 mm apart, 8,925 patches, needs 109,822).
  The budget is now 32 halvings for each of the loft's patches where that is more, up to 400,000, with 400,000 pieces
  for the joined proof, and the proof of the patches' normals likewise tries 4 patches for each where that is
  more than 40,000. A loft the proof can't settle is refused within a few seconds (a 31,240-patch hairpin, 2.8 to
  4.8 s). What counts as proved is
  unchanged, and lofts that built before do the same work. That road loft now builds (2.2 s). A loft by
  `LoftPairing.ArcLengthThroughout` that fell back to the loft as made only for the budget may now build evened.
- **One clock for the whole loft: `ModelLoftOptions.TimeLimit` now bounds the proof that the loft doesn't fold or
  cross itself too**, not only its Curvature ends' proof (decision 95602), over every build and weight trial. Past it
  the loft is refused with `modeling.loft-not-proved`, its value `time-limit` the limit, as a Result. The default stays
  20 s; with `Timeout.InfiniteTimeSpan` the proof's step budgets alone bound it and results never depend on load. The
  fold proof also stops when the cancellation in force (`Cancellation.Use`) is cancelled, throwing
  `OperationCanceledException`. A loft refused as folding or not proved whose search for end weights that build
  reaches the limit keeps that refusal and its place, saying no weights are offered for the time.

### Faster (lane RLB)

- **The fold proof's joined proof of two patches of one face judges S_u's cone before gathering S_v's** (decision
  95603): a face that turns back along itself (a hairpin) no longer pays for the second. Results are the same.
