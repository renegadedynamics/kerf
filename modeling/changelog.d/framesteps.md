- **`PlacementAt` on a `Curve` or `Wire` whose B-spline knots crowd at one place no longer throws "Failed to find point
  on curve"** (decision 90321). Where projecting the position's point back onto the wire's curve misses, its parameter is
  found by arc length and checked against the point; any other failure names the position and the point.
