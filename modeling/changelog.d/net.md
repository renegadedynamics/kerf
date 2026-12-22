### New

- **`NetworkSurface`** (kernel decisions 92902 to 92909): one face through a grid of curves, `sections` across and
  `rails` along (build123d's `make_gordon_surface`), in any order and either way round; closed sections make a tube.
  Each section must cross each rail once: a double crossing (`modeling.network-not-grid`) and a gap past a tenth of the
  tolerance (`modeling.network-curves-miss`) are refused before building, every bad pair at once, with indexes, the gap
  and a point. The surface is measured against every curve both ways and refused past its tolerance
  (`modeling.network-inexact`); two sections or two rails meeting but at their ends, a surface that folds, and one that
  passes through itself between its curves are refused (`modeling.network-folds`); the surface is proved free of folds
  and self-crossings by the kernel's `Surfaces.Folds` (kernel decision 93001), and one the proof can't settle is refused
  (`modeling.network-not-proved`), never built unproved; a cell bulging past a quarter of its
  diagonal from its Coons patch is warned of (`modeling.network-ripples`). `NetworkFit.ExactElseApproximate` fits rational curves of
  mixed weights (where the exact construction misses a family, as on a sphere of great circles) and says so with the
  measured figure (`modeling.network-approximate`). `Report` gives the deviation, corner gap, ripple, poles, and each
  curve's place and direction. G0 at the boundary only. A 6 x 6 network of lines takes about 45 ms; one of independent
  splines about 0.9 s (the kernel's surface is 270 x 270 poles of degree 9).

### Changed

- **`PatchOptions.Tolerance` and `NetworkSurfaceOptions.Tolerance` are `double?`; a tolerance you give is used as given**
  (decision 92912). Left null (the default), it is `DefaultTolerance` (1e-4 mm) or 1e-5 times the loop's or network's
  size if smaller, as before. Before, a given tolerance was capped the same way, so `Tolerance = 0.1` on a 10 mm loop
  applied 1.4e-4: **`Patch` results change** where a tolerance larger than that was given (a gap it should have closed
  was refused). `Report.AppliedTolerance` says what was applied. Code reading `options.Tolerance` as a `double` needs
  `?? PatchOptions.DefaultTolerance`.

### Fixed (fix-up 2)

- `NetworkSurface`: closed rails with the first section repeated as the last at their seam (the only form the exact
  construction builds closed rails in) build, where they were refused as two sections running together (decision 92913).
- `NetworkSurface`: curves meeting at a tip (rails on to a nose) are refused as the kernel's failure at the tip
  (`modeling.network-failed`, value `tip` 1), not as a fold (decision 92914).
- `NetworkSurface`: `modeling.network-inexact` names rational curves as the cause only when there are some.
