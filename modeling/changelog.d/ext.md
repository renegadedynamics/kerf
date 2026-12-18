### Fixed: nearest points on B-spline faces (lane EXT)

- **`Face.NormalAt(point)`, `Face.PlacementAt(point)` and the kernel's `Surface.Project` find the surface's nearest point
  where the kernel's projection gave a far one** (kernel decision 94801): a point on or near a B-spline, Bézier or offset
  face's boundary could take its normal or frame from a point up to millimetres away. Results where the projection was
  right are unchanged.
