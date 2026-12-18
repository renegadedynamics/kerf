### New

- **Curvature-continuous patches** (`PatchOptions.CurvatureTo`; kernel decisions 93101 to 93104): `Patch` made G2 to the
  faces round a loop, bending as they bend along its edges (Class-A style transitions). Loops of three to eight sides,
  through the variational fill with a third-order energy (least variation of curvature). The curvature is measured
  densely along every edge asked, over every direction, relative to the larger curvature and one over the loop's size
  (Kerf's continuity rule's formula), and held to `PatchOptions.CurvatureTolerance`: **1e-3 by default, the patch's own
  figure**, as its tangency is held to `AngularTolerance`. An approximating fill can't reach the 1e-6 that lofts and
  bridge curves are held to: the tests' holes reach 6e-7 to 3e-4. `PatchReport.CurvatureError`, and each edge's with
  the point where it is largest (`PatchEdgeReport.CurvatureError`, `CurvatureErrorAt`), say the figure. Refused, with
  the figures: a patch past its tolerance, or a loop the fill doesn't take (`modeling.patch-not-curvature-continuous`;
  curvature is never left to the plate); a corner where two faces asked bend differently (a filleted box's corner asked
  curvature continuous to its fillets) or where an edge bends unlike the face it meets
  (`modeling.patch-corner-overconstrained`, reasons 3 and 4). About 0.4 to 2.7 s a patch.

### Results change

- **A four-sided loop asked tangent (`TangentTo`) is the variational fill**, not the degree-3 plate (decision 93102):
  `Report.Construction` is `Variational`. Measured on square holes in quadratics, 10 to 100 times tighter in angle
  (1.6e-5° to 3.9e-5° against the plate's 0.00014° to 0.00185°), and 0.8 to 1.4 s against 65 to 470 ms. A loop the
  plate refused as unsettled (a cylinder's seam wing with a bowed edge) is made. Where the fill declines the loop, the
  plate is tried as before.

### Breaking changes

- `PatchReport` and `PatchEdgeReport` gain trailing parameters (`CurvatureError`; `CurvatureError`,
  `CurvatureErrorAt`), optional, so their constructors take the old arguments; deconstruction into the old number of
  parts no longer compiles.
