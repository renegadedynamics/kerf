- **A closed mesh is a solid Kerf's Booleans cut and join, and its measures are exact for its triangles** (Swarf's
  request 38; decisions 3800 to 3805). New: `TriangleMesh.ToSolid(MeshSolidOptions?)`, a `Result<Shape>`: the solid (a
  compound for several pieces, a piece inside another its cavity) of flat faces, the triangles in one plane to within
  `TriangleMesh.PlanarTolerance` (2^-22 of the mesh's size, at least 1e-7; for an STL at least 2^-22 of its largest
  coordinate, as its corners are single precision) merged into one face, its edges shared
  by index so nothing is sewn, its vertices' and edges' tolerances holding how far they are off their faces' planes, and
  checked valid and of the mesh's volume before it is returned. `MeshSolidOptions { PlanarTolerance, MemoryLimit }`
  (a gibibyte by default, about 500,000 faces). New: `TriangleMesh.Area`, `TriangleMesh.Bounds` (the points' box,
  exactly) and `TriangleMesh.Measure(Dimension)`, area or volume with centre and inertia in closed form, and
  `MassProperties.Error`, the bound on a mesh measure's rounding (null for an integrated one). New: `TriangleMesh.Of(Shape)`,
  the triangles of a shape of mesh-only faces (null for any other). New codes, `MeshDiagnostics`: errors `mesh.open`,
  `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate`, `mesh.self-intersecting` (checked exactly, every
  time), `mesh.nested` (a piece inside another facing the same way) and `mesh.limit-exceeded`; warnings `mesh.flipped`
  and `mesh.inside-out`, the triangles turned round to face out, and `mesh.faces-merged`, saying the planar tolerance
  where a merged face's tolerance is past 1e-7. A compound holding a mesh beside other shapes measures it by its
  triangles. **A behaviour change:** a mesh-only face's (an STL's) `IntegrateVolume`, `IntegrateArea`, `MassProperties` and
  `Measure` read its triangles: its volume is the one they enclose, or a failure (`mesh.open`, …) where they enclose
  none; its area the triangles'; and `BoundingBox` reads the triangles whether asked to or not.
