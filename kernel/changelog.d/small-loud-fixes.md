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
  (`FilletOperations.TooSmall`, new), naming the corner by its point and, where one was built, a size shown to build
  there. The result is built and checked: an edge it makes or cuts back shorter than the tolerance (1e-7) is too small,
  as is OCCT's builder failing at the corner, or an invalid face, where a larger size then builds there. A fillet of
  1e-9 on a square's corner failed with `engine.not-done` ("command not done"); one of 1e-12 was built with an arc
  shorter than the tolerance; a chamfer of 1e-10 made an invalid face, and at sharp corners a chamfer whose distances
  were above the tolerance was built with its own edge below it. `Chamfer2D` at a closed edge's seam now fails with
  `fillet.connexion-error`, as `Fillet2D` does, where it threw `ArgumentException`.
- **`Fillet2D` at a closed edge's seam says it isn't a corner** (decision 12304): a disc's vertex failed with
  `fillet.computation-error` saying the radius was too large; it now fails with `fillet.connexion-error`, saying the
  vertex is a closed edge's seam. `fillet.computation-error`'s message no longer says as a fact that the size is too
  large, only that it may be, and a chamfer's says what a chamfer couldn't do.
- **`Fillet2D` and `Chamfer2D` say when a size all but uses an edge up** (decision 12304, round 4): a fillet of 0.99999999
  at both ends of a 10 by 2 rectangle's short side, or of 9.99999995 at a 10 square's corner, failed with
  `result.invalid`, "Unorientable shape (and 1 more kind of fault)". It now fails with `fillet.leaves-sliver` (new),
  naming the edge and how much would be left, the invalid face still carried; a cut-back edge under the tolerance is
  refused the same way. A size is called too small only where a larger one was shown to build; `engine.fault` is never
  taken as one.
- **A 2D chamfer past its edge by less than the tolerance says it overruns it** (decision 12304, round 5): it was said to
  "leave only" some of the edge. `FilletOperations.LeavesSliver` (`fillet.leaves-sliver`) is public, and its amounts are
  printed to six figures.
- **How much of an edge a 2D fillet or chamfer leaves, or overruns, is measured along it** (decision 12304, round 6): on
  an arc edge the straight line from the corner was used, so a semicircle chamfered from both ends all but to its middle
  was said to leave 1.57 of its 15.7. A chamfer within the tolerance of using an edge up is now refused before it is
  built. New: `Edge.LengthAlong(from, point)` (`MeasureOperations`), how far along an edge's curve a point lies.
- **`Fillet2D` and `Chamfer2D` no longer pass OCCT's "command not done" to the caller** (decision 12304, round 7): a
  failure of OCCT's builder that isn't judged too small or a sliver is `fillet.failed`, naming the corner and what was
  asked, saying the builder failed there without saying why; a fault's own diagnostic follows it.
- **A fault in the 2D fillet and chamfer builder is said to be one** (decision 12304, round 8): the plain `fillet.failed`
  says the builder failed through a fault in the kernel (a bug), its own diagnostic following.
- **A fault met while a 2D fillet or chamfer tries a larger size is reported as that** (decision 12304, round 9): the
  asked size's own failure first, then a notice of what was being tried and where, then the fault; it was reported as
  the asked size's own. A bug in reading an invalid face for a sliver is reported, where it was taken as no sliver.
- **The notice of a fault met after the size asked has its own code, `fillet.interrupted`** (`FilletOperations.FaultInterrupted`,
  decision 12304, round 10), the fault's `engine.fault` entries after it, so a fault is counted once; the asked size's own
  failure names no corner where nothing showed one. New: `Diagnostic.IsKernelBug(Exception)`, for layers over the kernel,
  the kernel's one list of the exceptions that are bugs in the port.
