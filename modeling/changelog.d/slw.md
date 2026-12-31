### Fixed: a false `modeling.sweep-tilted` warning on closed paths (lane SLW)

- **Fixed: `Sweep` along a closed path said a section was "90 degrees off square" when it was drawn square to the edge that
  ends at the path's start** (kernel decision 4092). The sweeps were right. A section at a corner is now judged against both
  edges meeting there. One that leans from both is still warned about.
- **Faster:** `Add` on a long modelled thread and `Subtract` on a long thin ring with rounded edges (kernel decisions 4093 to
  4095), with the same results, and a cancel or time limit is heard sooner in both (4096).
- **Faster and closer:** the area and volume of long spline faces, and of faces cut along very long fitted curves (kernel decisions 4097
  and 4098). Their figures move in the last digits.
