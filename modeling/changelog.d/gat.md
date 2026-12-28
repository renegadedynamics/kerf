### Fixed: a fillet or chamfer could delete or cut what stands past its edge's end (lane GAT)

- `Fillet` or `Chamfer` took a lug, tab or plate at the end of the edge, flush with a face beside it or on a rounded corner, without a word. Taken
  whole, it now fails with `modeling.fillet-failed` or `modeling.chamfer-failed` (the kernel's `fillet.reaches-feature`). Taken in part, it builds as
  before with the warning `fillet.past-edge-end` (kernel decision 88401).
- The same warning now comes with a fillet or chamfer deeper than a step past the edge's end, which goes on over the step. The result is as before.
- A gusset whose slope starts at the edge's own end gives the warning where it's narrower than the blend. A wider one counts as a slanted end, and the blend goes
  through it with no warning (kernel decision 88404).
