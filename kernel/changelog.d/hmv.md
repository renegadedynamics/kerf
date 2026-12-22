### Fixed (lane HMV)

- **The every-span measure of an edge's distance from its faces no longer passes a top beside a knot line or a kink**
  (decision 99801): a peak sampled at a knot line's crossing (sampled as a pair either side of the line) was refined
  only towards the other of the pair where that one read higher by rounding, so a smooth top just before the crossing
  was passed by; and where the distance has a real kink (a knot where a curve, or a knot line where the surface, isn't
  C1) a top just before it, the distance falling into the kink and rising out, was missed by every peak of the
  samples. A peak is now refined past the pair, and a kink is also sampled a thousandth of a sample step either side.
  bug33261.stp read with its healing stated an edge at 4.69383e-6 where its curves lie 4.69398e-6 apart; it now states
  4.92868e-6 (5% over the measure, as the healing states an edge its tolerance doesn't cover). Over the STEP corpus's
  336 files read with and without their healing, 163 of 149,522 edge tolerances move: 156 by under a part in a
  thousand (mostly the measure's last digits), 5 up by 0.16% to 0.56% (bug32239, trj3_s1-ct) and bug33261's edge
  (two of them) by 5%; the healing and the read's own check use the same measure, and so do the Booleans' fitted edges (BRepLib's
  SameParameter) and the shape assurance's edge figures. The corpus gate's inputs ledger loses
  bug33261's two rows, all its edges now proved. The extra samples cost the measure about 8% on corpus files, and
  about 40% on an edge crossing hundreds of kinked knot lines of a surface.

### Added (lane HMV)

- **`EdgeFigures.Of(edges, faces, budget)`: many edges' figures at once, worked out side by side** (decision 99802),
  each exactly as `EdgeFigures.Of(edge, faces, budget)` gives it, in the edges' order, the same on any number of
  threads (one in a runtime without threads). Cancellable at every edge, face and piece.
