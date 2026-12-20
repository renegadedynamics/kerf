### Added: Figure.Measured and Figure.RoundingAllowance (lane MSR)

- **`Figure.Measured(largest, scale)` states a densely measured figure with its rounding allowance**, and
  `Figure.RoundingAllowance(largest, scale)` is the allowance alone: `RoundingUnits` (32) machine epsilons of the scale
  (the largest coordinate magnitude of what was measured) plus `RoundingRelative` (8) of the figure (decision 98701).
  Every `Measured` figure in Kerf is stated through it.

### Changed: measured figures include their rounding (lane MSR)

- **`GordonSurface.Deviation` is raised by its rounding allowance** (32 ε of its poles' largest coordinate, decision
  98701): far from the origin an exact Gordon surface states its rounding (7e-9 mm at 1e6 mm) rather than less than
  another measure of it reads. The same for the edge distance the shape assurance reads where it states an edge's
  tolerance as measured.
