- **A point's distance to a face whose extrema OCCT samples is searched to the end** (decisions 10601 to 10605). OCCT's
  grid (`Extrema_GenExtPS`) stepped over narrow basins: a rational curve (weights 20) revolved about an axis it
  touches gave 2.1429 for a point 0.00046 from it, without a word; a sweep of 1,605 points found 18 such, on
  revolutions and extrusions of curves with weights of 20 or more, up to 2.34 too far. A vertex's distance to a
  B-spline or Bézier face, a revolution or extrusion of a spline, or an offset of one is now proved by branch and bound
  over the face's parameters with bounds from its poles, and a point nearer than OCCT's replaces it. Planes,
  cylinders, cones, spheres, tori and sweeps of lines and conics, solved in closed form, aren't searched. On ordinary
  parts it costs 0 to 3% bytes; on a lone rational or trimmed face measured from close by, up to 2.2 times the bytes.
- **New: `MeasureOperations.DistanceUnproven` (`measurement.distance-unproven`), a warning on a distance that isn't
  proved the least**, with the values `found` (the distance returned, which two real points are apart) and `lower` (the
  least it may be), where a face near enough to be nearer couldn't be searched to the end: a periodic B-spline, an
  offset seen from between it and its basis, a surface without poles to bound it, or a search that didn't settle.
  What a caller does: nothing, unless it needs the least rather than a bound; then it reads the warning.
- An edge's or face's distance to a face is still OCCT's, isn't proved and says nothing: a ball touching a revolved
  spline was given 0.12 apart (decisions 10603, 10605).
