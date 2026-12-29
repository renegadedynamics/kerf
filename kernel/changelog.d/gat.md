### Fixed: a fillet or chamfer of one size could delete or cut what stands past its edge's end (lane GAT)

- **Fixed: a lug, tab or plate at the end of the edge, flush with a face beside it or on a rounded corner, was taken away whole or in part
  without a word** by a constant radius or a chamfer (decision 88401; as in 0.13). Taken whole, it is now refused, `fillet.reaches-feature`. Taken in
  part, the result is as it was, with the warning `fillet.past-edge-end`.
- **New warnings on results that don't change:** a fillet or chamfer deeper than a step past the edge's end goes on over the step's lower part, and one
  past a notch over the notch's far side. It now says so (`fillet.past-edge-end`), as fillets of varying radius did. Kerf can't tell a step meant to be
  rounded from a lug that isn't. A fill in an inside edge says so where it goes on over a lug flush with the floor.
- **Fixed: a slanted hole across an edge's end could be filled in** where most of it, not all, was in the round. Refused.
- **Also with more than one edge asked:** a second edge that meets the first at a corner doesn't hide what the first takes past its other end, nor does one on the lug itself or on the end face, nor a post or pin at the edge's own end (decision 88406). A gusset
  whose slope starts at the edge's own end is said to be cut where it's narrower than the blend. A wider one is a slanted end, and the blend goes through it with
  no warning (decision 88404).
- **Fixed: a fillet could run for minutes and not stop when cancelled**, where the Boolean that puts a hole or a pin back on the blended part was tried with a
  fuzzy value nearly as large as the part. The points it then finds on one line are counted, and too many refuse it. The loop, and the walks along a blend, stop when cancelled (decision 88405).
- **Fixed: a small blend on a lug and a large one on the edge it stands at the end of**, asked together where the algorithm fails and the blend is cut as a region, could take a large notch out of the part (231 of 96,000), with only
  `fillet.through-wall` said. Refused (decision 88407).

### Fixed: every edge of a bar with a round boss as wide as it, rounded in one call (lane GAT, after RCF)

- **Results change** where the boss's rim is among the edges and its seam meets the foot (decision 95003): the gallery's cast bearing unit now
  has a volume of 74743.729, and not 74746.670, which was valid and wrong, without a warning, at the four places where the boss's wall runs into
  the bar's sides.

### Fixed: rounds and chamfers refused for a crossing or an overlap that isn't theirs (lane GAT, after RCF)

- **A body of a compound can be blended where it already overlapped another**, a solid, an open shell or a sheet (decision 95001). It was refused as crossing
  the other body. A blend that newly runs into a body is still refused, also where the two already overlapped somewhere else.
- **A convex and a concave blend near each other build where a corner's blend ends one before it reaches the other** (decision 95002): a rib's foot, its
  upright and a hole's rim level with it, chamfered together, or edges of a slot's floor that meet at an angle.
- **An edge beside a narrow flat that bends by a few degrees is rounded and chamfered over the bend as before** (decision 95004): the check of what a blend takes refused it.
- **Fixed: the check for crossing faces could end the program** (stack overflow) on shelled parts with spline sides (decision 95005).

### New: a warning where a fillet or chamfer runs on into an edge nobody asked for (lane GAT)

- A blend carries on along the chain of edges while the faces beside it meet within 0.1 radians, as before. Where it goes over a join of 0.01 radians
  (0.57 degrees) or more into an edge that wasn't asked for, it now says so, `fillet.runs-on`, with the join's angle and the edge, once for each chain (decision 95006).
  No result changes; ask for that edge too and nothing is said.

### New: a round whose ball rests on a hole's rim says so (lane GAT)

- An inside edge's fillet that reaches a little way over a hole or a pocket in the wall beside it is the ball's own round, which rests on the rim there and
  fills less than rounding first and drilling afterwards. It now says so, `fillet.rests-on-rim`, an information (decision 95007). No result changes.

### New: a fillet or chamfer that goes on past a round notch into the rest of its edge says so (lane GAT)

- Where a notch breaks an edge in two and the blend of one piece reaches further in than the notch, it goes on behind it and takes the other piece too. That
  was said at square and slanting notches and is now said at round ones, `fillet.past-edge-end` (decision 95008): the result is much more than the blend of
  the piece asked for, 18.922 for 4.311 in the plainest case. Results are unchanged, but one that would take the whole of a face there is refused.

### Fixed: a false warning on a rim with a notch across it (lane GAT)

- `fillet.past-edge-end` was given for a rim with a keyway where the blend reaches the keyway's walls or floor, though the result was right. It isn't now (decision 95009). No result changes.
- Such a chamfer that is too large was refused with `fillet.too-large` and a limit that was too small: 1.604, where 1.89 builds right. It is now refused with `fillet.off-round` or `fillet.failed`, without a limit.
