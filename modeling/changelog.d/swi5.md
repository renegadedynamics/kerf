### Changed

- **Fixed: `ExportStep` lost a point nested in a compound with a face or a curve**, with no warning (GitHub issue
  129, kernel decision 83501).
- **`ImportGltf` says what it passes over** (instances, skins, morph targets, hidden nodes, unknown extensions), and
  `ReadLimits.MaxTriangles` counts a shared mesh at every place it stands, so **a file whose copies pass the limit is now
  refused** (GitHub issue 126, kernel decision 83507).
