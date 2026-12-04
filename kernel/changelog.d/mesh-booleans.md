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
- **A mesh anywhere in a shape is measured, bounded and cut by its triangles** (decision 3806). New: `MeshParts.Of(shape)`
  (`Mesh`, `Rest`, `Problem`, `HasMesh`, `ToSolid()`), the one resolver every measure, box and Boolean asks: an STL
  beside a part in a compound, one compound down, or a mesh split over several faces counts by its triangles, its box
  joins the rest's, and a Boolean takes it as its solid or fails with its own code. New error `mesh.mixed`
  (`MeshParts.Mixed`): a shell or solid holding both faces of triangles and faces with surfaces. An STL's precision
  floor is fixed when it is read, from the file's own coordinates, wherever it is placed after.
- **Each closed mesh in a shape is a solid of its own, and every consumer takes a mesh as its solid** (decision 3807).
  **Breaking:** `MeshParts.Mesh` is `MeshParts.Meshes`: each mesh-only face that closes alone, and one of those that
  don't. Two closed meshes side by side measure and cut as two solids do. `Distance`, `ClassifyPoint` (a point inside a
  mesh is `In`), `IsOnFace`, `Intersect` with a line and `ShapeProjections.Project` take a mesh as its solid, or fail with
  its code. `Step.Write` writes a mesh as its solid, or fails with its code (it wrote an empty part); `Brep.Write` refuses
  a mesh without its triangles; `ModelNode.ToShape` holds mesh parts as their faces (they were left out). A shell holding
  a mesh face beside faces with surfaces has an area. New: `TriangleMesh.MakeSolid`, the solid with what merging did
  (`MeshSolid`: `PlanarTolerance`, `LargestTolerance`, `RaisedFaces`); `MeshSolidOptions.MergeWarningThreshold` (0.001 by
  default), past which `mesh.faces-merged` is given.
- **Separate closed outward meshes are separate solids and their volumes sum; inward pieces are cavities of what they
  meet** (decision 3808). A closed face facing in is gathered with every closed face whose box meets or touches its own,
  so a cavity written as its own face or glTF primitive is the cavity of the mesh around it (a 10 mm box with a 4 mm
  cavity: 936), one poking out is `mesh.self-intersecting` and one touching at a point `mesh.non-manifold`; a lone
  inward mesh is turned round with its warning. A closed face facing out is never gathered.
  New: `MeshParts.SolidOf(shape)`, the shape with its meshes made solids, kept for the same shape placed the same way, so
  classifying, measuring the distance to or cutting the same shape again doesn't make its solid (or its classifier) again.
  `ClassifyPoint` and `Intersect` with a line document the `ArithmeticException` they throw for a mesh that bounds no
  solid.
- **A mesh's pieces are shells in a containment tree** (decision 3809). All of a shape's mesh faces are one mesh of units
  (each face that closes alone, and the faces open alone gathered), each unit one object; each closed piece a shell.
  Shells of one object are checked against each other and nested as one object's (a piece inside another facing the
  same way: `mesh.nested`); shells of different objects are judged together only where one faces in, so outward meshes
  of different objects are separate solids whose volumes sum. Each shell's parent is the smallest shell holding it; its
  facing should alternate with depth, and one facing the other way is turned round with `mesh.inside-out`. Each shell
  merges at its own planar tolerance. `MeshParts.Meshes` holds one mesh of all the shape's mesh faces.
- New warning `mesh.cavity-ambiguous` (`MeshDiagnostics.CavityAmbiguous`): a cavity inside several outward solids of
  other objects at once, which overlap there, made the cavity of the smallest alone (decision 3809).
