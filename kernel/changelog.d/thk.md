### Fixed: a slight bend in a thickened sheet was closed by a tolerance (lane THK)

- **Fixed: `Thicken` of a shell mitres bends of under 5.7° beside curved faces** (decision 88802). They were taken for smooth and the gap
  between the offset faces covered by the edge's tolerance (0.092 for a flat and a cylinder of 10 bent by 5°, 1 thick). Where a bend runs
  out to nothing along its edge that is still so.
- **Fixed: a thickening could come back inside out,** with a negative volume and valid: a capped cylinder cut askew, thickened outwards. It
  is refused now (88807).
- **Fixed: `Thicken`, `Offset` and `Hollow` could throw `NullObjectException`** where the result has a face that comes to a pole or a
  tip (88809).
- **Fixed: a shell could be thickened to a solid whose end folds flat over a wall beside it,** valid and of the right volume. `Thicken` refuses it
  now, `offset.faces-meet` (88806).
- **`Thicken` of a shell can carry `offset.tolerance-grown`,** as `Offset` and `Hollow` do.
