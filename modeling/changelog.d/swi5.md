### Changed

- **Fixed: `ExportStep` lost a point nested in a compound with a face or a curve**, with no warning (GitHub issue
  129, kernel decision 83501). Such a part reads back as an `Assembly` with its points as a part without a colour, as it
  did where the point wasn't nested; it read back as a `Curve` or `Sketch`, without the point.
- **Fixed: `Edge.Reversed(true)` of an edge that was already reversed ran the same way as the edge it was given** (GitHub
  issue 124, kernel decision 83504). **This changes its result for such edges**; a forward edge's is the same.
  If you turned such an edge a second time to work round it, drop that second turn.
- **Fixed: `TangentAt` where a curve comes to a stop at its end** gave a direction made of rounding, or failed with
  `modeling.not-measurable` where the speed came out exactly nought: the free end of a `Spline` through two points with a
  tangent at the other alone, or of a `Bezier` whose last two control points are one. It is now the direction the curve
  comes to there, so a piece trimmed from such an end and a sketch filleted there are right (GitHub issues 124 and 128,
  kernel decision 83503).
- **Fixed: `Trace` of a path that starts along Z** threw out of the operation. Its faces now lie in the path's own
  plane, or the XZ plane for a straight line.
- **`ImportGltf` says what it passes over** (instances, skins, morph targets, hidden nodes, unknown extensions), and
  `ReadLimits.MaxTriangles` counts a shared mesh at every place it stands, so **a file whose copies pass the limit is now
  refused**; raise `MaxTriangles` in the read's limits to read it (GitHub issue 126, kernel decision 83507).
- **New warnings, on models that are built as before** (GitHub issues 123, 124, 125 and 128):
  - `Sweep` of a section that starts more than 1° off square to its path (`modeling.sweep-tilted`, kernel decision 83502);
  - `ConnectEdges` given a branch or an edge twice (`modeling.edges-branch`, `modeling.edges-repeated`), `Trace` of a line
    that leaves its plane (`modeling.trace-not-flat`), and a `Polyline` that doubles back or crosses itself
    (`modeling.polyline-crosses-itself`; kernel decision 83503);
  - `Thicken` with a `NormalOverride` that doesn't say which side is up (`modeling.thicken-side-unclear`, kernel decision
    83505);
  - a 2D `Chamfer` of a smooth joint, where it cuts a flat (`modeling.chamfer-smooth-joint`, kernel decision 83510).
- **New note, which needs no attention**: a `Spline` through two points with a tangent at one stands still at the other
  (`modeling.spline-end-stops`, kernel decision 83503).
- **New note, which needs no attention**: a `SurfaceLoft` between two points is a closed shell
  (`modeling.loft-surface-closed`, kernel decision 83505).
- **Failures that were exceptions** (GitHub issue 128): `Offset` and `Hollow` with `JoinKind.Tangent`
  (`offset.join-refused`), `Extrude` along the profile's own X direction (`construction.no-volume`, as for any other
  direction in its plane), and `Text` with no file at
  its `FontPath` (`modeling.text-failed`, where `new Text` threw `FileNotFoundException` and now throws
  `ModelingException`: catch that instead, whose inner exception is still the other; kernel decisions 83508 to 83511).
- **A 2D `Chamfer` given a circle's one vertex leaves it alone**, as `Fillet` does, so a sketch with round holes can be
  chamfered at all its vertices (GitHub issue 128, kernel decision 83510).
