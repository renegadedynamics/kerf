- **Breaking: `Edge.TrimToLength` past the edge's end fails** (kernel decision 6009) with `measurement.length-past-end`,
  naming the length asked and the edge's: a spline gave its whole rest, shorter than asked, without a word, and a line
  or an arc ran on past the edge. Up to the end, and back to the start with a negative length, it trims as before; a
  closed circle or periodic spline may wrap round its seam, up to its whole length. `Edge.PositionAt` past 1 still gives
  the end of a spline (the full round reads it so).
- **From the kernel** (decisions 6001 to 6006): meshes of bent polyline edges within their deflection, NaN and infinite
  weights refused, every crossing found by `FindIntersections` after a failed solve, cones with leaning seams meshed.
