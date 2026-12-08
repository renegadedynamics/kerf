- **New warning `construction.loft-knots-merged`** (`ConstructionDiagnostics.LoftKnotsMerged`, decision 7901): a loft whose surface has
  far more knots than its sections' edges (sections interpolated with different parameters, whose knots the loft merged)
  says so, with `surface-knots` and `section-knots`; everything done with such a loft is ten to twenty times slower.
- **A loft's noise weights are dropped** (decision 7902): a smooth loft of sections without weights came back rational,
  its weights 1 ± 1e-11 from OCCT's fit; `Sweeps.Loft` now makes those faces and edges polynomial, the same poles and knots,
  each moved by under 1e-8 mm (proved), and the tolerances of the edges on them grown by the moves, so the shape passes the
  validity check wherever it did; the loft and everything done with it evaluate faster (the jacket's volume and area
  about 40% quicker). A volume changes by at most the solid's area × 1e-8 (proved): about 1e-12 relative on the lane's
  sweep, 2e-10 relative on a loft 1e6 from the origin. The ported `ThruSections` is unchanged.
- **The loft's zero-volume check is exact where it can be** (decision 7903): a loft whose faces are polynomial B-spline
  patches over their whole parameter box and planes of polynomial sides is integrated exactly, per knot span, and decided
  by that when it's clear of the line; otherwise it's measured as before. The verdict the true volume gives: the same as
  before wherever the confirmed figure wasn't within its own error of the line. The perf repros' jacket, a loft of 28
  sections, 1.22 s to 0.31 s, and on chord-length sections 19.2 s to 2.1 s.
