- **A box that falls back is measured from a fine mesh** (decision 5501; the owner's ruling of 6 December 2026).
  `ShapeBox` has a fourth kind, `ShapeBoxKind.Measured`: where a face's box falls back (an offset whose apex isn't
  proved off the face, a surface that can't be evaluated where its box reads it), `CheckedBoundingBox` meshes the faces
  that fell back at a ten-thousandth of their size and gives the box of the mesh grown by the deflection the mesh is kept
  to, a size to within `ShapeBox.Tolerance` on each side of the tight box, holding the shape (a loose box may lie further
  past it on the large side, as a known loose box does, never short); its `Reason` is the new warning
  `measurement.box-measured` (`MeasureOperations.BoxMeasured`), saying the tolerance, the faces measured and whether
  the mesh's distance from the surface is proven, with the fallback's reason. Where the mesh fails, leaves a face without
  triangles, is or may be further from the surface than its deflection, or can't be kept to a hundredth of the face's
  size (the owner's ruling: a box looser than that is no usable size), the box stays an enclosure or unknown, as before.
  A face whose mesh's distance from its surface is bounded by sampling rather than proven (an offset) is measured, as the
  owner ruled, its note saying "not proven" (value `proven` 0). An offset of a cone, a whole turn from its apex (a thickened
  cone's tip), was an enclosure 2.58 by 2.58 by 2.29; it is now measured 1.415 by 1.415 by 0.292 to within 0.00043.
  **Known boxes don't change**, to the bit, and cost nothing more. **The cost where a box falls back:** measuring meshes
  each fallen face once or twice, once for the shape's geometry (kept, as the box is): about 0.13 to 0.26 s and 30 to 40 MB
  for the thickened tip the first time, nothing after; a face whose mesh is then refused can take 1 to 4 s first (rational
  domes in the review's probe), its refusal kept too. The read can now be cancelled by an ambient cancellation, which
  throws `OperationCanceledException` and keeps nothing.
  - **New:** `ShapeBoxKind.Measured` (appended), `ShapeBox.Tolerance` (0 where known, the measured box's, infinite for an
    enclosure or unknown box), `MeasureOperations.BoxMeasured`.
  - **Breaking (behaviour): `ShapeBox.Box` and `TryGetBox` give a measured box** (a size, to its tolerance), where they
    threw or gave nothing for an enclosure or unknown box. `IsKnown` is still only `Known`. **What a caller does:** one
    that needs an exact box reads `IsKnown`; one that takes a size reads `Box` and, where `Kind` is `Measured`, says the
    `Reason`; a `switch` on `Kind` adds `Measured`.
  - Kerf's meshing defaults (`Renderer.DefaultMeshOptions`, `Mesher.EstimatedDeflection`) take a thousandth of a measured
    box's diagonal, with `meshing.deflection-estimated` saying it was measured. The mesh writers judge a measured part by
    its box, as an enclosure within their limit.
- **In relative mode, a face whose box is open is asked a share of its mesh's extent** by the rule for faces meshed to no
  area (decision 5502; the empty-faces review's SHOULD 1): it was asked a share of the whole space, about 1e99, so the
  rule passed it whatever its mesh.
