- **New warning `construction.loft-knots-merged`** (`Sweeps.LoftKnotsMerged`, decision 7901): a loft whose surface has
  far more knots than its sections' edges (sections interpolated with different parameters, whose knots the loft merged)
  says so, with `surface-knots` and `section-knots`; everything done with such a loft is ten to twenty times slower.
- **A loft's noise weights are dropped** (decision 7902): a smooth loft of sections without weights came back rational,
  its weights 1 ± 1e-11 from OCCT's fit; `Sweeps.Loft` now makes those faces and edges polynomial, the same poles and knots,
  moved by under 1e-8 mm (proved), so the loft and everything done with it evaluate faster
  (the jacket's volume and area about 40% quicker). Volumes change in the last
  digits (at most about 1e-12 relative). The ported `ThruSections` is unchanged.
- **The loft's zero-volume check is exact where it can be** (decision 7903): a loft whose faces are polynomial B-spline
  patches over their whole parameter box and planes of polynomial sides is integrated exactly, per knot span, and decided
  by that when it's clear of the line; otherwise it's measured as before. The same verdicts; the perf repros' jacket, a loft of 28
  sections, 1.22 s to 0.31 s, and on chord-length sections 19.2 s to 2.1 s.
