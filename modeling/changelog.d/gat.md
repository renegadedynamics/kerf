### Fixed: a fillet or chamfer could delete or cut what stands past its edge's end (lane GAT)

- `Fillet` or `Chamfer` took a lug, tab or plate at the end of the edge, flush with a face beside it or on a rounded corner, without a word. Taken
  whole, it now fails with `modeling.fillet-failed` or `modeling.chamfer-failed` (the kernel's `fillet.reaches-feature`). Taken in part, it builds as
  before with the warning `fillet.past-edge-end` (kernel decision 88401).
- The same warning now comes with a fillet or chamfer deeper than a step past the edge's end, which goes on over the step. The result is as before.
- A gusset whose slope starts at the edge's own end gives the warning where it's narrower than the blend. A wider one counts as a slanted end, and the blend goes
  through it with no warning (kernel decision 88404).

### New: a warning where a fillet or chamfer runs on into an edge nobody asked for (lane GAT)

- A blend carries on along the chain of edges while the faces beside it meet within 0.1 radians, as before. Where it goes over a join of 0.01 radians
  (0.57 degrees) or more into an edge that wasn't asked for, it now says so, `fillet.runs-on`, with the join's angle and the edge, once for each chain (kernel decision 95006).
  No result changes; ask for that edge too and nothing is said.

### New: a round whose ball rests on a hole's rim says so (lane GAT)

- An inside edge's fillet that reaches a little way over a hole or a pocket in the wall beside it is the ball's own round, which rests on the rim there and
  fills less than rounding first and drilling afterwards. It now says so, `fillet.rests-on-rim`, an information (kernel decision 95007). No result changes.

### New: a fillet or chamfer that goes on past a round notch into the rest of its edge says so (lane GAT)

- Where a notch breaks an edge in two and the blend of one piece reaches further in than the notch, it goes on behind it and takes the other piece too. That
  was said at square and slanting notches and is now said at round ones, `fillet.past-edge-end` (kernel decision 95008): the result is much more than the blend of
  the piece asked for, 18.922 for 4.311 in the plainest case. Results are unchanged, but one that would take the whole of a face there is refused.

### Fixed: a false warning on the rim of a shaft with a keyway (lane GAT)

- A fillet or chamfer of a rim with a keyway across it warned `fillet.past-edge-end`, though the result was right: near the keyway's full depth where its floor
  is flat, and from less than half of it where it is round. It says nothing now (kernel decision 95009).
- Such a chamfer that is too large was refused with a limit that was too small: 1.604, where 1.89 builds right. It is still refused, now without a limit.
