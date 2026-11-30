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
  plane about which the faces are drafted less far may build. The code, `draft.face-failed`, is unchanged.
- **`Fillet2D` and `Chamfer2D` refuse a size too small to build** (decision 12304), with `fillet.too-small`
  (`FilletOperations.TooSmall`, new) naming the corner and the least it takes, 1e-7·tan(θ/2) for a fillet at a corner whose
  edges leave it θ apart, 1e-7 for a chamfer. A fillet below it failed with `engine.not-done` ("command not done") or,
  far below, was built with an edge shorter than the tolerance (a radius of 1e-12); a chamfer of 1e-10 made an invalid
  face.
- **`Fillet2D` at a closed edge's seam says it isn't a corner** (decision 12304): a disc's vertex failed with
  `fillet.computation-error` saying the radius was too large; it now fails with `fillet.connexion-error`, saying the
  vertex is a closed edge's seam. `fillet.computation-error`'s message no longer says as a fact that the size is too
  large, only that it may be, and a chamfer's says what a chamfer couldn't do.
