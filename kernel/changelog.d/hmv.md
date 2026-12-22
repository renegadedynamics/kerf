### Fixed (lane HMV)

- **The every-span measure of an edge's distance from its faces finds tops beside and between a surface's knot lines**
  (decision 99801). A peak sampled at a knot line's crossing was refined only towards the other sample of its pair where
  that one read higher by rounding, so a smooth top just before the crossing was passed by; a top just before a real
  kink (a knot where a curve, or a knot line where the surface, isn't C1) was no peak of the samples; a span of the
  surface lying inside one sample step was sampled at its ends only; and a periodic surface's seam, and its lines past
  the seam, weren't looked for at all. A peak is now refined past samples that say nothing about it, a curve's kink is
  sampled a thousandth of a step either side, each piece a step is cut into by knot lines is sampled by its own width, and
  the lines recur past the seam. bug33261.stp read with its healing stated an edge at 4.69383e-6 where its curves lie
  4.69398e-6 apart; it now states 4.92868e-6 (5% over the measure, as the healing states an edge its tolerance doesn't
  cover). Over the STEP corpus's 338 files read with and without their healing, 473 of 149,522 stated tolerances move:
  207 down by 1.1e-9 relative at most and 259 up by under a part in a thousand (nearly all the measure's last digits),
  five up by 0.16% to 0.56% (bug32239, trj3_s1-ct) and two of bug33261's edges by 5%. The healing and the read's own check
  use the same measure, and so do the Booleans' fitted edges (BRepLib's SameParameter) and the shape assurance's edge
  figures. The corpus gate's inputs ledger loses bug33261's two rows, all its edges now proved. The measure costs about
  9% more on corpus files (18% on the worst), and about 70% more on an edge crossing hundreds of kinked lines of a surface.

### Added (lane HMV)

- **`EdgeFigures.Of(edges, faces, budget)`: many edges' figures at once, worked out side by side** (decision 99802),
  each exactly as `EdgeFigures.Of(edge, faces, budget)` gives it, in the edges' order, the same on any number of
  threads (one in a runtime without threads). Cancellable at every edge, face and piece.
