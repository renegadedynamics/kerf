- **A mesh's warning says whether the mesh is off or only may be** (kernel decision 11301): `meshing.deflection-exceeded`,
  passed on by the exports, `Tessellate`, `Triangulate` and `TriangulateTree`, has the value `proven`, 1 where a point is
  proven further from the surface than the tolerance and 0 where only the bound couldn't confirm it within.
