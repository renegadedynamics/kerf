### Fixed: a slight bend in a thickened sheet was closed by a tolerance (lane THK)

- **Fixed: `Thicken` of a shell mitres bends of under 5.7° beside curved faces** (decision 88802). They were taken for smooth and the gap
  between the offset faces covered by the edge's tolerance (0.092 for a flat and a cylinder of 10 bent by 5°, 1 thick). Where a bend runs
  out to nothing along its edge that is still so.
- **`Thicken` of a shell can carry `offset.tolerance-grown`,** as `Offset` and `Hollow` do.
