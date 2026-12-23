### Changed

- **Fixed: `ExportStep` lost a point nested in a compound with a face or a curve**, with no warning (GitHub issue
  129, kernel decision 83501).
- **Fixed: `Edge.Reversed(true)` of an edge that was already reversed ran the same way as the edge it was given** (GitHub
  issue 124, kernel decision 83504). **This changes its result for such edges**; a forward edge's is the same.
- **Fixed: `TangentAt` could give a direction made of rounding** where a curve comes to a stop, such as the free end of a
  `Spline` through two points with a tangent at the other alone. It now fails with `modeling.not-measurable`, as it did
  where the speed came out exactly nought (GitHub issues 124 and 128, kernel decision 83503).
- **`ImportGltf` says what it passes over** (instances, skins, morph targets, hidden nodes, unknown extensions), and
  `ReadLimits.MaxTriangles` counts a shared mesh at every place it stands, so **a file whose copies pass the limit is now
  refused** (GitHub issue 126, kernel decision 83507).
- **New warnings, on models that are built as before** (GitHub issues 123, 124, 125 and 128):
  - `Sweep` of a section that starts more than 1° off square to its path (`modeling.sweep-tilted`, kernel decision 83502);
  - `ConnectEdges` given a branch or an edge twice (`modeling.edges-branch`, `modeling.edges-repeated`), `Trace` of a line
    that leaves its plane (`modeling.trace-not-flat`), and a `Polyline` that doubles back or crosses itself
    (`modeling.polyline-crosses-itself`; kernel decision 83503);
  - `Thicken` with a `NormalOverride` that doesn't say which side is up (`modeling.thicken-side-unclear`, kernel decision
    83505);
- **New note, which needs no attention**: a `Spline` through two points with a tangent at one stands still at the other
  (`modeling.spline-end-stops`, kernel decision 83503).
- **New note, which needs no attention**: a `SurfaceLoft` between two points is a closed shell
  (`modeling.loft-surface-closed`, kernel decision 83505).
