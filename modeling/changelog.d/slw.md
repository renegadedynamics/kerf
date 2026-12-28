### Fixed: a false `modeling.sweep-tilted` warning on closed paths (lane SLW)

- **Fixed: `Sweep` along a closed path said a section was "90 degrees off square" when it was drawn square to the edge that
  ends at the path's start** (kernel decision 89211). The sweeps were right. A section at a corner is now judged against both
  edges meeting there. One that leans from both is still warned about.
- **Faster:** `Add` on a long modelled thread and `Subtract` on a long thin ring with rounded edges (kernel decisions 89212 to
  89214), with the same results, and a cancel or time limit is heard sooner in both (89215).
