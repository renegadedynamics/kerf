### Fixed: sweeps through several sections, and along a rail, that came out wrong with nothing said (lane SWI3)

- **Fixed (results change): a `Sweep` through several discs along a turning rail was thinner between them** (kernel
  decision 83201; issue 118): two discs of radius 5 under a rail turning 30° made 2251.0 for a cylinder of 2356.2. So did
  discs whose own seams were turned against each other, in any frame. Three or more discs in a row with their seams apart
  may now have fewer faces, and some that were refused (`construction.sweep-folds`) build.
