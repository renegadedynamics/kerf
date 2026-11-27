- **A mesh's warning says whether the mesh is off or only may be** (kernel decision 11301): `meshing.deflection-exceeded`,
  passed on by the exports, `Tessellate`, `Triangulate` and `TriangulateTree`, has the value `proven`, 1 where a point is
  proven further from the surface than the tolerance and 0 where only the bound couldn't confirm it within.
- **Breaking: a point or shape just inside a solid is no distance from it** (kernel decision 11302): `DistanceTo` and
  the kernel's `Distance` gave a vertex up to 0.001 inside a solid its distance to the boundary (up to 0.00099); it is 0
  now, and shapes overlapping by that little are inner. A distance whose vertex near a solid's boundary couldn't be
  classified raises `measurement.distance-unproven` to `Warnings`.
- **An approximation kept further off than its tolerance is said** (kernel decision 11303): the kernel's operations
  succeed with `geometry.conversion-inexact` (values `largest` and `tolerance`) where the engine keeps an approximation
  past its tolerance with no exact form, and Kerf.Modeling passes it on where it passes on the kernel's warnings. The
  kernel now proves an approximation's distance rather than sampling it (kernel decision 11306): `largest` is a bound
  the result may be off by, and where none can be proved (a projected curve) the warning says so and has no `largest`.
- **A distance in closed form is proved to the model's tolerance** (kernel decision 11305): the kernel's
  `DistanceResult.Allowance`, which `Distance` documents, is 2e-7 for a pin in a hole or two boxes, 1e-7 for a line over
  a plane, and keeps a thousandth of the value only where a search or an iteration proves only that (spline and
  free-form faces, most pairs with a cone, skew circles).
