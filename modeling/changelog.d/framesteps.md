- **`PlacementAt` on a `Curve` or `Wire` whose B-spline knots crowd at one place no longer throws "Failed to find point
  on curve"** (decision 90521). Where projecting the position's point back onto the wire's curve misses, its parameter is
  found by arc length and checked against the point; any other failure names the position and the point.
- **`PlacementAt` on a polyline with a repeated point no longer crashes Swarf with a stack overflow** (decision 90523).
  Away from the point the frames are as without it; at the point the frame is the incoming segment's. `Sweep` along
  such a curve now refuses (`construction.sweep-folds`) where it crashed.
- **`PlacementAt` on a B-spline whose knots crowd at the end of its range no longer crashes Swarf with a stack
  overflow** (decision 90524). Placements there are on the curve at the length asked for, z along its tangent.
