- **A box that falls back is measured from a fine mesh** (the kernel's decision 5501; the owner's ruling of 6 December
  2026). `CheckedBounds()` gives a `ShapeBox` of the new kind `Measured` where the box asked fell back and a fine mesh of
  the faces that fell back keeps to its deflection: a size to within its `Tolerance`, with the note
  `measurement.box-measured` as its `Reason`. Known boxes don't change.
- **Breaking (behaviour): `Bounds()` gives a measured box**, a size to within its tolerance, and raises
  `measurement.box-measured` each time it is asked, where it gave the enclosure or the whole space (±1e100) and raised
  `measurement.box-fallback`; it still does where the box can't be measured. **What a caller does:** one that looked for
  `measurement.box-fallback` after `Bounds()` looks for `measurement.box-measured` too, or asks `CheckedBounds()`.
- **Breaking (behaviour): `Operations.BoundingBox` builds a box only of a size** (the kernel's decision 5503): a known box,
  or a measured one, with `measurement.box-measured` on the result. It refuses a box that is only an enclosure with the
  new failure `modeling.box-not-known` (`ModelingDiagnostics.BoxNotKnown`), where it built the enclosure, larger than the
  part by an amount nobody knows (the boxes review's offset across an apex: 2.7 by 2.4 by 2.7); a box not finite is
  refused as before (`modeling.box-not-finite`). **What a caller does:** handle the failure as `modeling.box-not-finite`
  is handled, or give the part a box of its own.
- `MeshTolerances.For` (and so `Triangulate()` with no tolerances) takes 0.1% of a measured box's diagonal, raising
  `meshing.deflection-estimated` saying it was measured, as it does for an enclosure.
