- **`Fillet2D` and `Chamfer2D` fail in plain words** (decision 12301). Each failure says what was asked, why it can't be
  done and which corner, by its point ("A fillet of radius 50 doesn't fit the corner at (10, 0, 3): nothing of that size
  touches both of its edges within their lengths, so the size is too large for them…"), where it said only "The edges
  at the corner are tangent." or, for a status without a message, its OCCT name ("The corner couldn't be built
  (FirstEdgeDegenerated)."). The codes a caller can meet are unchanged (`fillet.not-planar`, `fillet.computation-error`,
  `fillet.connexion-error`, `fillet.tangency-error`, `fillet.not-authorized`) and now listed one by one in
  diagnostics.md; the statuses these operations aren't expected to meet fail with `fillet.failed`, where each had a code
  of its own. **What a caller does:** nothing, unless it matched on the messages' words, or on a code it can't meet.
- **`FeatureOperations.Draft` fails in plain words** (decision 12303): "The draft failed (EdgeRecomputation).", OCCT's
  status name, met when a face is drafted so far that it reaches the face across from it, now says that the edge where a
  drafted face meets its neighbour couldn't be computed, what most often causes it, and that a smaller angle or a neutral
  plane nearer the faces' middle may build. The code, `draft.face-failed`, is unchanged.
