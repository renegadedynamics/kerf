### Fixed

- **`Patch` and `NetworkSurface` asked tangent or curvature continuous no longer understate how far they are from a
  narrow feature** (kernel decision 96601): a tooth of a few short knot spans on a boundary edge or an inner curve,
  falling between the 128 even points the measures took, was stepped over, and the patch was built stating 5.5e-7 or
  less where it was 1.3e-3 from the curve. Every measure (the boundary's deviation both ways, the tangent angle, the
  curvature error, the inner curves' deviation) is now taken on every knot span of the curves and surfaces it runs along,
  every local largest refined, never more thinly than before; a rational span is parted until each piece is short in
  space, and the boundary is measured from its own points onto the surface too. Such loops are now refused
  (`modeling.patch-inexact`, `modeling.network-inexact`) with about the tooth's height. The figures are the largest
  found by this sampling, not bounds.
