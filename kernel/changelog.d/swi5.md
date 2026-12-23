### Fixed: a point lost by STEP, and glTF contents passed over in silence (lane SWI5)

- **`Step.Write` lost a point nested in a compound with a face or a curve**, with nothing said (GitHub issue 129,
  decision 83501). It is now written. A piece with no STEP form, such as an edge with no curve, is still left out, and
  now said with the warning `exchange.part-not-written`. The points are written as a set of their own, as they are where
  they aren't nested, so a shape read back with one is an assembly of its curves or faces and its points, which carry no
  colour.
- **`Gltf.Read` says what it passes over** with the new warning `exchange.content-skipped`: copies placed by
  `EXT_mesh_gpu_instancing`, skins, morph targets in use, hidden nodes, and extensions it doesn't know (GitHub issue 126,
  decision 83507).
- **`ReadLimits.MaxTriangles` counts a glTF mesh at every place it stands**, not once. **A file whose copies pass the limit
  is now refused**, where it was read; the default is 50 million. Raise `GltfReadOptions.Limits`'s
  `MaxTriangles` to read such a file (GitHub issue 126, decision 83507).
