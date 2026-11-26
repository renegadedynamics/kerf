- **A mesh's warning says whether the mesh is off or only may be** (kernel decision 11301): `meshing.deflection-exceeded`,
  passed on by the exports, `Tessellate`, `Triangulate` and `TriangulateTree`, has the value `proven`, 1 where a point is
  proven further from the surface than the tolerance and 0 where only the bound couldn't confirm it within.
- **Breaking: a point or shape just inside a solid is no distance from it** (kernel decision 11302): `DistanceTo` and
  the kernel's `Distance` gave a vertex up to 0.001 inside a solid its distance to the boundary (up to 0.00099); it is 0
  now, and shapes overlapping by that little are inner. A distance whose vertex near a solid's boundary couldn't be
  classified raises `measurement.distance-unproven` to `Warnings`.
