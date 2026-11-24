- **A closed solid's mesh is closed wherever it is placed, and every mesh file of it too** (Swarf's request 47;
  decision 4701). A Join or Cut of parts moved before the Boolean, then turned, meshed open: its faces gave an edge's
  points through their own placements, rounded apart by about 1e-15, and the STL, 3MF, OBJ and glTF written from it were
  open along those edges. The mesher now shares each vertex's and each edge's points between the faces meeting there, by
  the shape's topology (never by distance), and applies a shape's own rigid placement last, once, in double precision.
  New public API: `ShapeMesh.Points`, `NodePoints`, `PointCount`, `GetPoints()` and `GetPointTriangles()` (the
  triangles on the shared points, those of no area at a pole left out). **Breaking:** a placed shape's `Positions` and
  `FaceMesh.GetNodes()` change in the last digits, each node now its point's numbers, and a shape moved, turned or
  mirrored meshes as its as-drawn mesh moved, where it was meshed placed (a few such shapes get other diagonals);
  counts and layout are unchanged. A caller comparing a placed mesh with a stored one takes the new one. New warning:
  `meshing.points-unshared` (`Mesher.PointsUnshared`), from `Mesh` and the writers given a shape, naming edges whose
  points couldn't be shared (a face without the edge's polygon, or polygons of different lengths), where the mesh may be
  open.
- **The mesh writers mesh to a distance and an angle, and nothing else** (Swarf's request 16; decision 4702).
  **Breaking:** `StlWriteOptions`, `ThreeMfWriteOptions`, `ObjWriteOptions` and `GltfWriteOptions` lose `Mesh` (a
  `MeshOptions`, which could be relative) for `Tolerance`, the most a facet may stand off the surface in the model's
  units, and `Angle`, in radians, with `MeshOptions.Default`'s numbers (0.001 and 0.5). A caller writes
  `new ThreeMfWriteOptions { Tolerance = 0.01, Angle = 0.2 }` for `{ Mesh = new MeshOptions { LinearDeflection = 0.01,
  AngularDeflection = 0.2 } }`; one that meshed relative to each edge's size works out the distance it wants, or meshes
  itself with `Mesher.Mesh` and writes the mesh.
- **The writers write meshes already made, mark their files, and write STL themselves** (decision 4703). New:
  `Stl.Write(ModelNode)` (every part's triangles, shapes meshed, meshes as they are); `ThreeMf.Write(IReadOnlyList<ModelNode>)`,
  each node a build item and an object named by its name, a mesh's at no transform; `Producer` on each writer's
  options, "Kerf" by default, null for none: the binary STL's header, 3MF's `Application`, glTF's generator, OBJ's
  first comment. **Breaking:** `GltfWriteOptions.Generator` is `Producer`; `StlWriteOptions.Producer` refuses a mark
  longer than 80 characters, not printable ASCII, or beginning "solid". STL is written by Kerf, not OCCT's
  `StlAPI_Writer`: the same triangles but those of no area at a sphere's pole, its header the mark, and ASCII numbers
  the shortest that read back the same. A 3MF's vertices are in single precision and its numbers never have an
  exponent; a mesh part is one object whose triangles share its vertices (it was a face's nodes apart, open by index);
  OBJ shares a part's vertices between its faces (`f v//vn`).
- **A STEP or 3MF file in another unit holds its lengths converted** (Swarf's request 40; decision 4704). New:
  `StepWriteOptions.FileUnit` and `ThreeMfWriteOptions.FileUnit`, the file's unit (null: the shapes' own `Unit`).
  New: `ModelNode.FileUnits`, the length units a STEP file read declares for its parts and assemblies, by its names,
  on the model's root; and the warnings `exchange.unit-missing` (a part whose context declares none, named, read as
  millimetres; `Step.UnitMissing`) and `exchange.units-mixed` (parts in more than one unit; `Step.UnitsMixed`). **A
  behaviour change:** such a read now warns.
- **A binary STL is read as binary by its length; a corner that isn't finite is refused** (Swarf's request 39;
  decision 4705). A binary STL of 10,800 triangles of small coordinates under a header of zeros read as no triangles,
  taken for text; data whose length is 84 bytes and 50 for each triangle it counts is now binary, whatever its first
  bytes. **Breaking:** a corner holding NaN, an infinity or text such as `1e999` fails with `exchange.not-finite`
  (`Stl.NotFinite`), and one further than `Stl.MaxCoordinate` (1e9, a thousand kilometres in millimetres) from the
  origin with `exchange.out-of-range` (`Stl.OutOfRange`, carrying the `limit`), each with its `triangle` value, the
  first such triangle from 1; such data was read, or threw `ArgumentException` from the mesh's normals. A caller that
  wants such data repairs it first. A mesh's normals no longer overflow, whatever its size: a large triangle (5e9 and
  more) threw "input vector has zero norm".
