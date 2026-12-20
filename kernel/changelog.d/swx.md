### Fixed: thin sweeps and lofts refused as crossing themselves where they don't (lane SWX)

- **Fixed: a sweep or a loft of a thin section along a bent path could be refused as crossing itself where it doesn't**
  (`construction.sweep-folds`, `construction.loft-folds`; decision 98401): a square of 0.2 offset 0.6 along a closed
  spline was refused at tolerances 5e-6 and 1.5e-6 and at the tolerance policy's default, and built at the others; 37 of
  450 such sweeps (seven sections, offsets 0.5 to 0.7, tolerances 1e-7 to 1e-4, sizes 1e-3 to 1e3) were refused so, as
  were 24-gons, L and U sections. A loft through circles along a helix, clear of the next coil by 4e-5 to 1.2e-3
  (measured), was refused too, at clear places. A crossing found on the faces' coarse grids is now confirmed on the
  surfaces: it stands where they meet inside both faces away from the edges they share, or where one passes to the other
  side of the other near there or along the band where they nearly touch, by more than the tolerance policy's value for
  the shape (1e-9 of its size, at least 1e-7) and the faces' and edges' tolerances. All of these build, valid; real
  crossings tried are refused (tubes and polygons reaching the next coil of a helix, lofts through circles overlapping it
  by 3.9e-5 or more, paths crossing themselves). The check remains a search where the grids' triangles cross: an overlap
  far from any such place can still be missed (as before). The crossing check now stops at a cancel or a time limit
  (`Cancellation.Within`): a thin 64-gon along a closed spline spent minutes in it.
