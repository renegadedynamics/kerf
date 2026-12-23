### Fixed: sweeps through several sections, and along a rail, that came out wrong with nothing said (lane SWI3)

- **Fixed (results change): a `Sweep` through several discs along a turning rail was thinner between them** (kernel
  decision 83201; issue 118): two discs of radius 5 under a rail turning 30° made 2251.0 for a cylinder of 2356.2. So did
  discs whose own seams were turned against each other, in any frame. Three or more discs in a row with their seams apart
  may now have fewer faces, and some that were refused (`construction.sweep-folds`) build.
- **Fixed (results change): a `Sweep` with `Multisection` filled its sections' holes** (kernel decision 83205; issue 114):
  a tube of 4 and 2 came out a full bar. Each hole is now swept through its partners in every section. Sections whose holes
  differ in number, or a section with holes running to a point, are refused (`modeling.sweep-holes-differ`), as are holes
  that can't be told apart, or that wind round a closed path into each other's places (`modeling.sweep-holes-ambiguous`).
  **Some sections with holes that swept before, as solid bars, are now refused** with `construction.sweep-failed`: where a
  hole runs into another or out through the side between the sections, and, round a closed path, where the holes come too
  near each other or the side to be shown apart, by four times the error the swept surfaces' fit reached.
- **New warning `modeling.sweep-runs-on`** (kernel decision 83202; issue 116): a sweep through several sections runs on past
  its first and last to the path's ends, and now says how far at each. The shape is as it was.
- **New warnings along a rail** (kernel decision 83204; issue 117): `modeling.sweep-tilted`, with the angle, where a `Rail`
  leans the section by more than 1°, as under `Up`; and `modeling.sweep-turns-over` where the rail passes so near the path
  that the section turns by 90° or more within a length of path as long as it reaches. The shapes are as they were.
- **New warning `modeling.sweep-overshoot`** (kernel decision 83203; issue 115): a sweep through several sections swells past
  the larger of two neighbors, or narrows below the smaller, by more than 5%, or by more than 1% where a rail's or an up
  direction's frame turns between two alike, with the size and where; or a wall between the outline and a hole, or two
  holes, thins by more than 5%. The shape is as it was. Circles that had to be swept with their seams as given (issue 118)
  always say how far they swell or thin.
- **New warning `modeling.sweep-creases`** (kernel decision 83206; issue 121): a sweep through several sections round a
  closed path creases where the path starts and ends, and its shape depends on where that is; past 0.1° it now says so,
  with the angle. The shape is as it was.
