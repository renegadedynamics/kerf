- **A tapered `Extrude` no longer needs the kernel's offset of the outline, so the tapers it refused as
  `modeling.taper-not-offset` are built right or refused truly** (kernel decisions 3216 and 3217). The outline of a wire
  with free-form sides is now followed exactly from the profile to the far end: where it changes shape, its area at each
  distance, the taper's volume and its far end are all worked out from each edge's exact offset and each corner's exact
  crossing. And a side that a sharp corner needs carried on past its end is carried on along its end's osculating circle
  (rule C): a line along itself, an arc round its circle, a free-form curve round its circle of curvature there, so a
  circle stored as a rational or a cubic Bézier tapers as the exact circle does (the cubic within its own fit) and a
  nearly tangent corner's run-on shrinks to nothing with its angle. A free-form side carried on wasn't ruled before, and
  the loft it fell back on needed the kernel's offset, which failed at every distance on most letters. Of the K3c
  review's sweep, the 163 such refusals are now built clean (142: Liberation Sans's A, B, S, a, e, s, 2, 3, 8 and most
  other letters at 1° over 1, their sides within 1e-7 mm of the taper's), refused as `modeling.taper-changes-shape` with
  a true bound (10), or refused as the new `modeling.taper-corner-unmet` (11: the p, y and 4, below). Seven random
  straight polygons the K3 review found refused at 30° are built to the review's own volumes. A rational free-form side
  is ruled within 1e-7 mm of its taper (a quarter disc stored as a rational Bézier drawn in 20° over 4 was lofted 0.19%
  short and refused `modeling.taper-inexact`). `modeling.taper-not-offset` now means only that Kerf couldn't follow the
  outline, or that a wire it couldn't rule has a loft fallback whose far wire the kernel couldn't offset.
- **A free-form side's offset folds where a convex stretch is drawn in past its radius of curvature, and is said there;
  one moved out doesn't fold** (decision 3218). The fold guard had the sign the other way round, so the blob slanted
  (−2, 3, 4) widening 15° was lofted and warned 7.9e-3 mm off for a fold it hasn't. **Behaviour changes:** that blob, and
  it widening 17° to 30°, are ruled clean; the blob narrowing 15° over 6 fails `modeling.taper-changes-shape` 4.50492
  along, where its tightest convex stretch folds; Liberation Sans's t and f widening fail where their concave stretches
  fold (0.3268 and 0.3500 out). Bounds the kernel's offset found by their corners are the same, now said as the fold
  they are (the P's hole, 1.00754 drawn in). **What a caller does:** nothing new; a taper it saw refused may now be
  built, or refused with a bound.
- **The referee measuring a taper's sides finds each point's nearest edge more surely** (decision 3217): a point beside
  a corner where short edges meet was measured to the wrong edge (Liberation Sans's b, read 0.029 mm off where it is
  2e-8), and one beside a free-form edge's end, where a second difference across the end misled the search, 0.08 mm off.
- **New: `ModelingDiagnostics.TaperCornerUnmet`, `modeling.taper-corner-unmet`** (decision 3216): a corner the taper
  opens out, whose two sides, carried on past their ends along their circles of curvature, curve away from each other
  and stop meeting, so the taper has no sharp corner there. Its words name the corner (its point on the profile) and the
  face, with the value `face` from an `Extrude`; its `bound` is the length along at which they part. **Behaviour
  changes:** Liberation Sans's p, y and 4 at 0.5° to 2° over 1, refused `taper-not-offset` before, are refused so (each
  at one sharp corner where a line meets a Bézier whose end curves tightly away: the 4 at 1° over 1 0.0586 along, moved
  1 micron); the y at 0.5° over 1 is still built, as its corner parts past the far end. Where Kerf's outline of lines
  and arcs said such a corner "loses a corner" as `taper-changes-shape`, it now says this (request 32's peanut drawn in
  45° over 1.5, 0.5 along). **What a caller does:** treat it as a refusal with a bound, as for `taper-changes-shape`: a
  shorter extrusion or a smaller taper, or the corner drawn rounded.
