### New: curvature-continuous patches

- **`PatchOptions.CurvatureTo`** (kernel decisions 93101 to 93104): `Patch` made G2 to the faces round a loop, bending as
  they bend along its edges. Loops of three to eight sides, through the variational fill with a third-order energy. The
  curvature is measured along every edge asked, over every direction, relative to the larger curvature and one over the
  loop's size, and held to `PatchOptions.CurvatureTolerance`, **1e-3 by default**: an approximating fill can't reach the
  1e-6 that lofts and bridge curves are held to (the tests' holes reach 6e-7 to 3e-4). `PatchReport.CurvatureError`, and
  each edge's with the point where it is largest (`PatchEdgeReport.CurvatureError`, `CurvatureErrorAt`), say the figure.
  A patch past its tolerance, or a loop the fill doesn't take, is refused
  (`modeling.patch-not-curvature-continuous`); so is a corner where two faces asked bend differently (a filleted box's
  corner), or where an edge bends or twists unlike the face it meets (`modeling.patch-corner-overconstrained`, reasons 3
  and 4). About 0.4 to 2.7 s a patch.

### Results change: patches

- **A four-sided loop asked tangent (`TangentTo`) is the variational fill**, not the degree-3 plate (decision 93102):
  `Report.Construction` is `Variational`. On square holes in quadratics it is 10 to 100 times tighter in angle (1.6e-5°
  to 3.9e-5° against 0.00014° to 0.00185°), and slower: 0.8 to 1.4 s against 65 to 470 ms. A loop the plate refused as
  unsettled (a cylinder's seam wing with a bowed edge) is made. The plate is tried only where the fill refuses, never
  because of the time taken (97505).
- **Fixed: a `Patch` asked tangent could understate how far it is from a narrow feature** (decision 96601): a tooth of a
  few short knot spans on a boundary edge fell between the 128 even points the measures took, and the patch was built
  stating 5.5e-7 or less where it was 1.3e-3 from the edge. Every measure is now taken on every knot span; such loops are
  refused (`modeling.patch-inexact`) with about the tooth's height.
