### Fixed: Gordon surfaces were creased between their curves (lane NSF)

- **Fixed: `Surfaces.Gordon` left a crease along every inner curve** where curves cross the others at different fractions
  of their lengths (decision 84101; issues 151, 152). Every curve was met, but between them the surface's normal jumped: by
  0.112° on the guide's network of splines, 1.12° on a car's nose. An offset of such a face was refused
  (`offset.c0-geometry`), and a fillet beside it held to a smaller radius. Where the turn would be 0.003° or more the
  surface is now smooth, as exactly through its curves, at twice their degree (6 for cubics).
- **Results change, and there is no switch back:** such surfaces change between their curves: by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm; over 527 networks drawn as a user might, by 0.07% of the size at the median, 0.36% for 95 in 100, and 0.74%
  at most (0.94% over 398 more).
  They have 1.6 to 4 times the poles, so take longer to mesh, and up to 3.4 times as long
  to make (9 to 32 ms, 5 x 5 Bezier curves). Where the smooth surface is made and given up (reason 2), up to 4.2 times (20 to 84 ms).
- **Left creased, as before, with a new warning, `construction.gordon-creased`** (provisional: it may change), whose value
  `reason` says why: 1 the smooth surface would take over four times the poles (every uneven network of about 8 x 8 curves
  or more), 2 it would bend much more sharply somewhere, or fold (the less even ones; decision 84107), 3 it couldn't be made, or failed a check of the
  caller's, 4 curves made in
  pieces, as arcs of 150° or more are, join there, 5 a curve given turns a corner on the same line, and the surface turns there by
  more than the corner does, 6 the surface is closed.
  It also gives the largest turn (`angle`, degrees), the point and the line (`u` or `v`).
- **Networks of polylines alone:** most now warn (reason 5) where their crossings are uneven: 208 of 285 tried, and 2 of 99 with
  even crossings. Between the curves their surfaces turn by more than 1.5 times the corners given. The surfaces are as they were, to the bit.
- **A small edit can switch a network** between the smooth surface and the creased one, and at the very limit so can
  rounding, so between platforms: it then moves between its curves by up to 1.46 mm on a car-like body of 200 mm, 0.87 mm on a
  nose-like shape of 120 mm, and 1.6% of the size of a strongly curved patch (the largest found).
- **Unchanged, to the bit:** networks creased by less than 0.003°, or not at all.
- **New, provisional: `GordonSurface.Creased()`** gives the creased surface that a smooth one took the place of, or null, for a caller
  whose own checks the smooth one fails (decision 84110).
