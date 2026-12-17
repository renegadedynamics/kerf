### Fixed: a sweep whose section reaches a bend's centre (lane SWP)

- **`Sweeps.Measure` tells a section reaching a bend's centre from one past it** (decision 92701): within
  `Precision.Confusion` of the centre, either side, is a touch (`SweepBend.Touches`, ratio 1), judged on the sections'
  exact support, not on their polygons, which stood up to a millionth of the reach above it. A section a millionth inside
  the centre now measures under 1.
- **The sweep's fold check takes a torus whose tube reaches its axis to within the tolerance as a horn torus** (decision
  92701), not a spindle: the three-point arc's radius 1e-15 short of the disc's had failed SolidCraft's case 50.
- **A sweep of a line section starting on the sweep's axis** (a corner on a bend's centre) makes a cone with its apex
  there, where it failed on a direction of zero length, as OCCT does (decision 92701).
- **A sweep whose section has a corner within a hair of the sweep's axis builds** (decision 92701), where the second face
  read the degenerate edge of the corner's tiny path and failed as `engine.null-object`. The corner's vertex holds the
  path whole (its tolerance 1.1 times the path's chord, or round a closed bend its diameter), up to 1e-4; past that the
  sweep fails with `construction.sweep-failed`.
