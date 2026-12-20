### Fixed: thin sweeps and lofts refused as crossing themselves where they don't (lane SWX)

- **Fixed: `Sweep` or `Loft` of a thin section along a bent path could be refused as crossing itself where it doesn't**
  (`construction.sweep-folds`, `construction.loft-folds`; kernel decision 98401): a square of 0.2 offset 0.6 along a closed
  spline was refused at tolerances 5e-6 and 1.5e-6 and built at the others, and 37 of 450 such sweeps (seven sections,
  offsets 0.5 to 0.7, tolerances 1e-7 to 1e-4, sizes 1e-3 to 1e3) were refused so. A crossing found on the faces' coarse
  grids now stands only where the surfaces themselves meet inside both faces, away from the edges they share by more
  than those edges' tolerances; all 450 build, valid, and real crossings are refused as before.
