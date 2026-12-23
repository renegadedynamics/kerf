### New: network surfaces

- **`NetworkSurface`** (kernel decisions 92902 to 92914): one face through a grid of curves, `sections` across and
  `rails` along (build123d's `make_gordon_surface`), in any order and either way round; closed sections make a tube.
  Each section must cross each rail once: a double crossing (`modeling.network-not-grid`), a gap past a tenth of the
  tolerance (`modeling.network-curves-miss`) and closed curves whose seams don't line up
  (`modeling.network-seams-misaligned`, 93402) are refused before building, every bad pair at once, with indexes, the
  gap and a point.
- **The surface is measured and proved.** It is measured against every curve, on every knot span, both ways (95404,
  95406, 96102), and refused past its tolerance (`modeling.network-inexact`); proved free of folds and self-crossings by
  the kernel's `Surfaces.Folds` (93001), and one the proof can't settle is refused (`modeling.network-folds`,
  `modeling.network-not-proved`), never built unproved; a cell bulging past a quarter of its diagonal from its Coons
  patch is warned of (`modeling.network-ripples`). `Report` gives the deviation, corner gap, ripple, poles, and each
  curve's place and direction.
- **`NetworkSurfaceOptions.Fit`** (95405): `NetworkFit.Exact` (the default), at the curves' own degree for lines and
  splines (95901) and for arcs of one kind (98001), and exact for mixed weights too, at a higher degree (96101): a 6 x 6
  network of 11-point splines is 48 x 48 poles of degree 3, about 0.15 s. `NetworkFit.WithinTolerance` (95401 to 95404)
  refits each curve on knots its family shares: 27 x 15 poles, about 50 ms, warned `modeling.network-approximate` with
  the measured figure. `NetworkFit.ExactElseApproximate` fits only where the exact construction misses a family.
- **Tangent or curvature continuous at its boundary** (93401): `TangentTo` and `CurvatureTo`, faces along the boundary
  curves. The surface is then the variational fill of the four boundary curves through the inner ones: approximate
  (`Report.Exact` false), held within the tolerance of every curve, its angle and curvature error measured along each
  boundary curve; not met, it is refused (`modeling.network-not-continuous`). A closed network, or one whose boundary
  isn't four curves meeting at their ends, is refused. About 1 to 2 s for a 4 x 4 network closing a gently curved hole,
  4 to 16 s for strongly curved ones.
- **Networks too large to build** (more than 250,000 poles) are refused, `modeling.network-too-complex`: at once where a
  lower bound shows it (93403), otherwise after building. A cancel or a time limit stops the build (93404).
