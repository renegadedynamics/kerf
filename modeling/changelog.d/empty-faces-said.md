- **Breaking (behaviour): `Triangulate()` of a part none of whose faces meshes throws** (the kernel's decision 5201),
  `ModelingException` with `meshing.failed`, where it returned an empty mesh without a word (the revolved offset of a
  cusp). A face that meshes to no triangles, or to triangles of no area though it is wider than the deflection (absolute
  or relative), beside others is said, `meshing.faces-not-meshed` raised into `Warnings`, naming it; `ExportStl`,
  `Export3mf` and `ExportGltf` say it too, and refuse a part none of whose faces meshes with `meshing.failed`.
  **What a caller does:** catch the exception where it triangulates parts that may be damaged, or give tolerances
  that mesh the face. **Meshes that move:** none.
- **An export of a part with no faces says nothing of it is written** (the kernel's decision 5202):
  `exchange.part-not-written` on `ExportStl`, `Export3mf` and `ExportGltf` of a wire or an edge.
