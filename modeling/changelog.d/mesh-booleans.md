- **An STL is cut, joined and measured as a solid is** (Swarf's request 38; the kernel's decisions 3800 to 3805). A
  shape of mesh-only faces (what `ImportStl` gives) takes part in `Cut`, `Fuse`, `Intersect` and the algebra's
  `Add`, `Subtract` and `Common` (and their operators) as the solid its triangles bound, made by the kernel's
  `TriangleMesh.ToSolid` with its flat triangles merged; one that bounds none fails the operation with the kernel's
  code (`mesh.open`, `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate`, `mesh.self-intersecting`,
  `mesh.limit-exceeded`), and triangles turned round to face out are warned of (`mesh.flipped`, `mesh.inside-out`) in
  the operation's `Result`. New: `Operations.MeshToSolid(IShape, MeshSolidOptions?)`, the solid as a `Part`, to keep.
  **A behaviour change:** a mesh's `Volume` is the volume its triangles enclose (a 10 × 20 × 30 box's STL: 6000), and
  `Center()` its centre, where they were 0 and the face's; a mesh that doesn't close has no volume, and `Volume` throws
  `ModelingException` with `mesh.open` rather than give 0. `Area` is the triangles' whether it closes or not. A compound holding an STL beside parts counts its volume (an open
  one fails). An STL's sketch refuses its own algebra (`Subtract` and the rest throw `ArgumentException` pointing to
  `Operations.MeshToSolid`), as its result would be a sketch holding a solid; the shape's `Cut`, `Fuse` and `Intersect`
  and a part's algebra take it.
- **A mesh anywhere in a shape** (beside a part in a compound, deeper, or split over several faces) counts in `Volume`,
  `Center()` (each kind), `Area` and `Bounds()`, and takes part in every Boolean, the algebra and `Split` as its solid,
  or fails with its own code naming `Operations.MeshToSolid` (the kernel's decision 3806).
- **Two closed STLs side by side act as two solids**, and a mesh's `Distance` and the shape queries take it as its solid
  (the kernel's decision 3807). `ExportStep` of an STL writes its solid, or fails with the mesh's code; `MeshToSolid` of
  several closed meshes gives a compound of their solids.
- **Separate closed outward meshes are separate solids and their volumes sum, overlapping, apart or one inside another,
  as solids in a compound do; inward pieces are cavities of what surrounds or touches them** (the kernel's decisions 3807 and 3808). New: `Operations.MakeMeshSolids`, each mesh's solid with what merging
  did (the kernel's `MeshSolid`), so the figures under the warning's threshold are reachable from here; `MeshToSolid`
  is built on it.
- **An STL's pieces nest as a solid's shells do** (the kernel's decision 3809): within one STL they are one object's
  (overlapping pieces are refused, a piece inside another facing the same way is `mesh.nested`); separate STLs' outward
  pieces are separate solids whose volumes sum; an inward piece is a cavity of the smallest piece holding it.
