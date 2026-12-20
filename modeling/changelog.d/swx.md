### Fixed: thin sweeps refused as crossing themselves where they don't (lane SWX)

- **Fixed: `Sweep` of a thin section along a bent path could be refused as crossing itself where it doesn't**
  (`construction.sweep-folds`; kernel decision 98401): a square of 0.2 offset 0.6 along a closed spline was refused at
  tolerances 5e-6 and 1.5e-6 and built at the others, and 37 of 450 such sweeps (seven sections, offsets 0.5 to 0.7,
  tolerances 1e-7 to 1e-4, sizes 1e-3 to 1e3) were refused so, as were 24-gons, L and U sections; the square at the
  tolerance policy's default too. All of them build, valid; real
  crossings tried (a tube or polygon reaching the next coil of a helix, a path crossing itself) are refused. Only
  `Sweep` is affected: `Loft` is Kerf.Modeling's controlled loft, which has its own checks. A sweep's crossing check now
  stops at a cancel or a time limit (`Cancellation.Within`): a thin 64-gon along a closed spline spent minutes in it.
