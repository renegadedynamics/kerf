### New

- **`NetworkSurface`** (kernel decisions 92902 to 92909): one face through a grid of curves, `sections` across and
  `rails` along (build123d's `make_gordon_surface`), in any order and either way round; closed sections make a tube.
  Each section must cross each rail once: a double crossing (`modeling.network-not-grid`) and a gap past a tenth of the
  tolerance (`modeling.network-curves-miss`) are refused before building, every bad pair at once, with indexes, the gap
  and a point. The surface is measured against every curve both ways and refused past its tolerance
  (`modeling.network-inexact`); two sections or two rails meeting but at their ends, a surface that folds, and one that
  passes through itself between its curves are refused (`modeling.network-folds`); a cell bulging past a quarter of its
  diagonal from its Coons patch is warned of (`modeling.network-ripples`). `AllowApproximate` fits rational curves of
  mixed weights (where the exact construction misses a family, as on a sphere of great circles) and says so with the
  measured figure (`modeling.network-approximate`). `Report` gives the deviation, corner gap, ripple, poles, and each
  curve's place and direction. G0 at the boundary only. A 6 x 6 network of lines takes about 45 ms; one of independent
  splines about 0.9 s (the kernel's surface is 270 x 270 poles of degree 9).
