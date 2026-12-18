### Results change (lane RLB)

- **Lofts of many spans are no longer refused only because the fold proof ran out of work** (kernel decision 95601).
  The proof that a loft doesn't run into itself had a fixed budget of 100,000 halvings, which a face of many spans
  spends without finding anything (a road surface of 8 sections with points 2 mm apart, 8,925 patches, needs 109,822).
  The budget is now 32 halvings for each of the loft's patches where that is more, up to 1,000,000, and the proof of
  the patches' normals likewise tries 4 patches for each where that is more than 40,000. What counts as proved is
  unchanged, and lofts that built before do the same work. That road loft now builds (2.2 s). A loft by
  `LoftPairing.ArcLengthThroughout` that fell back to the loft as made only for the budget may now build evened.
- **The loft's fold proof stops when the cancellation in force (`Cancellation.Use`, or a host's time limit through it)
  is cancelled**, throwing `OperationCanceledException` (decision 95602). It is checked every 1024 halvings.

### Faster (lane RLB)

- **The fold proof's joined proof of two patches of one face judges S_u's cone before gathering S_v's** (decision
  95603): a face that turns back along itself (a hairpin) no longer pays for the second. Results are the same.
