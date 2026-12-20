### Fixed: thin sweeps and lofts refused as crossing themselves where they don't (lane SWX)

- **Fixed: a sweep or a loft of a thin section along a bent path could be refused as crossing itself where it doesn't**
  (`construction.sweep-folds`, `construction.loft-folds`; decision 98401): a square of 0.2 offset 0.6 along a closed
  spline was refused at tolerances 5e-6 and 1.5e-6 and built at the others, and 37 of 450 such sweeps (seven sections,
  offsets 0.5 to 0.7, tolerances 1e-7 to 1e-4, sizes 1e-3 to 1e3) were refused so, as were 24-gons at 1e-4. A crossing
  found on the faces' coarse grids is now confirmed on the surfaces: it stands where they meet inside both faces, away
  from the edges they share, or where one passes from one side of the other to the other by more than the faces' and
  edges' tolerances. All of them build, valid; the real crossings tried (tubes and polygons reaching the next coil of a
  helix, lofts through circles along it, paths crossing themselves) are refused as before. The crossing check now stops
  at a cancel or a time limit (`Cancellation.Within`): a thin 64-gon along a closed spline spent minutes in it.
