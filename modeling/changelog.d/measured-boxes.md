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
  new failure `modeling.box-not-known` (`ModelingDiagnostics.BoxNotKnown`) where it couldn't be measured: the mesh failed,
  missed its deflection, or couldn't be kept to a hundredth of the face's size (the owner's ruling: a box looser than that
  is no usable size to set a part on the bed or space a pattern by, so "size unknown" is said instead), where it built the enclosure, larger than the
  part by an amount nobody knows (the boxes review's offset across an apex: 2.7 by 2.4 by 2.7); a box not finite is
  refused as before (`modeling.box-not-finite`). **What a caller does:** handle the failure as `modeling.box-not-finite`
  is handled, or give the part a box of its own.
- **`Bounds()` and `CheckedBounds()` can take time, and be cancelled, where a box falls back:** the first read of such a
  shape meshes the faces that fell back (about 0.13 to 0.26 s for a thickened cone's tip; up to seconds for a face whose mesh
  is then refused), kept with the shape so later reads cost nothing; under an ambient cancellation they now throw
  `OperationCanceledException`, which a box read never did. A known box costs what it did.
- **`Operations.BoundingBox` of an object whose box is empty** (it has nothing to bound, as the corpus's
  `bug27063_emptyedge.brep`) throws `ArgumentException`, "… has nothing to bound: its box is empty", the documented misuse,
  where reading the empty box's corner threw `InvalidOperationException`. Each `measurement.box-measured` note on its result
  names its object (`Shapes`).
- `MeshTolerances.For` (and so `Triangulate()` with no tolerances) takes 0.1% of a measured box's diagonal, raising
  `meshing.deflection-estimated` saying it was measured, as it does for an enclosure.
