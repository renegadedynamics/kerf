- **`ImportStep` names the file's units** (Swarf's request 49; the kernel's decisions 4704 and 4804). New:
  `ModelShape.FileUnits`, the length units the STEP file declares, by its names (`""` for one it converts without
  naming), on the root `ImportStep` returns; kept as the object is moved, labelled or coloured, empty on what an
  operation that changes its geometry makes of it, and empty for an object not read from STEP. The reader's unit
  warnings came with the model already (`exchange.unit-missing`, `exchange.units-mixed`), and now
  `exchange.unit-unnamed`.
- **`ImportStl` refuses text it can't read, naming the line, and says the triangles it leaves out** (the kernel's
  decisions 4802 and 4803, Swarf's request 50). **Breaking:** text STL with a vertex line that isn't three numbers (a
  word, `1,5`, a line cut short), or a facet without its lines, fails with `exchange.malformed` and the `line`, where it
  was imported as the triangles before it; warnings: `exchange.triangles-dropped` and `exchange.unterminated`. The face
  is the kernel's `TriangleMesh.ToFace()` of what `Stl.Read` gives, the same face as before.
- **`ImportGltf` gives each part a face of its triangles** (the kernel's decision 4801), where it gave a compound of a
  face per primitive.
- **`ModelShape.FileUnits` is cleared by a mirror**, as by every operation that builds new geometry; moves, turns and
  locations keep it. `ImportStl` past the limits fails with `exchange.limit-exceeded`, as documented (was
  `exchange.malformed`).
