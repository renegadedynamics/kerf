- **Results change: were wrong. `Fillet` and `Chamfer` on a straight edge wider than a wall beside it cut through the
  wall, with a warning, `fillet.through-wall`; over a hole in a face beside the edge, the round is the one the hole cuts
  through; and a fillet or chamfer whose face passes through another part of the result fails `fillet.self-intersecting`**
  (Kerf decisions 90601 to 90605). A shelled box 2 thick rounded 7 on its outer top edge was valid and 0.507 low, its
  round running through the cavity; a block's R4 over a hole of radius 3 was 2.237 high, a patch on the hole's rim. Both
  were successes without a word; both are now exact.
