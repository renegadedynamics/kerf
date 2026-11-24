- **A mesh file's triangles are a value of their own, `TriangleMesh`, and every mesh writer writes one exactly**
  (Swarf's request 48; decision 4801). New: `TriangleMesh` (`Kerf.Meshing`), points in double precision and three point
  indices a triangle, kept as given and in order: `new TriangleMesh(positions, corners)`, `Positions`, `Corners`,
  `PointCount`, `TriangleCount`, `GetPoint(i)`, and `ToFace()`, a face holding the triangles with no surface, whose mesh
  is those triangles on those points in that order; and `ShapeMesh.ToTriangleMesh()`, a shape's triangles on its shared
  points (null for none). The constructor refuses no triangle, a buffer whose length isn't a multiple of three, a
  coordinate that isn't finite, an index that isn't a point's and a triangle with two corners at one index
  (`ArgumentException`, naming it). **Breaking:** `Stl.Read` and `Stl.ReadAsync` give a `Result<TriangleMesh>` (was
  `ShapeMesh`); `Stl.Write` and `Stl.WriteAsync` take a `TriangleMesh`; `ModelNode.Mesh` is a `TriangleMesh` and
  `ModelNode.Part` takes one; `ShapeMesh.TriangulatedShape` is gone, and a `ShapeMesh` always has its shape. A caller
  writes `Stl.Write(mesh.ToTriangleMesh()!, stream)` for `Stl.Write(mesh, stream)` and `ModelNode.Part(mesh.ToTriangleMesh()!)`
  for `ModelNode.Part(mesh)`, which write the same triangles as before (STL, 3MF and OBJ); takes `read.Value.ToFace()`
  for `read.Value.TriangulatedShape`; reads `PointCount` and `Corners` for a read mesh's `NodeCount` and `Triangles`,
  and its normals from `Mesher.Mesh(read.Value.ToFace())`. A glTF of a mesh part is one primitive on its points (it was a
  primitive per face of a `ShapeMesh`); a part read from glTF is one `TriangleMesh` of its primitives, and one with no
  triangles is an empty assembly.
- **STL that can't be read is refused, naming the line, never read in part** (Swarf's request 50; decision 4802).
  **Breaking:** text STL with a vertex line that isn't `vertex` and three numbers (a word, a decimal comma such as
  `1,5`, a line cut short), a facet without its `outer loop`, `endloop` or `endfacet` (a fourth vertex among them), or
  text ending inside a facet fails with `exchange.malformed` and its `line` value, from 1; binary data ending before
  the triangles its header counts fails with the first missing `triangle`. Each was read as the triangles before it,
  with success, and `vertex 10 20 1,5` as the corner (10, 20, 1). Blank lines between facets are now passed over.
  New warning: `exchange.unterminated` (`Stl.Unterminated`), text ending without `endsolid`, its last `line`.
- **A triangle the STL reader leaves out is said** (decision 4803). New warning: `exchange.triangles-dropped`
  (`Stl.TrianglesDropped`), for triangles with two corners at one point, left out as before, its first `triangle` and
  the `count`; glTF's reader gives it too, for a triangle with an index repeated. **A behaviour change:** such a read now
  warns. A triangle with three corners in a line is kept, as before.
- **A STEP length unit with an empty name is a unit** (Swarf's request 51; decision 4804). `CONVERSION_BASED_UNIT('', …)`
  was left out of `ModelNode.FileUnits` and warned of as missing (`exchange.unit-missing`, "read as millimetres"),
  though its lengths were converted by its factor, rightly. **A behaviour change:** it is in `FileUnits` as `""`, and
  the new warning `exchange.unit-unnamed` (`Step.UnitUnnamed`) names its parts with its size as `millimetres`.
