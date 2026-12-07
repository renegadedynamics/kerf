- **Breaking: `Edge.TrimToLength` past the edge's end fails** (kernel decision 6009) with `measurement.length-past-end`,
  naming the length asked and the edge's: a spline gave its whole rest, shorter than asked, without a word, and a line
  or an arc ran on past the edge. Up to the end, and back to the start with a negative length, it trims as before; a
  closed circle or periodic spline may wrap round its seam, up to its whole length. `Edge.PositionAt` past 1 still gives
  the end of a spline (the full round reads it so).
- **A shell whose kernel offset comes out open says where** (kernel decision 6008): `Offset` with openings fails with
  `modeling.offset-failed` saying the shell its walls were glued into is open along so many edges and near where, with the
  kernel's `offset.shell-open`, where it said the result came out in 2 solids. The loft's chamfer by 0.05 is now ChFi3d's
  own, 740.85236, on Windows as it was on Linux and macOS (kernel decision 6003).
- **From the kernel** (decisions 6001 to 6006): meshes of bent polyline edges within their deflection, NaN and infinite
  weights refused, every crossing found by `FindIntersections` after a failed solve, cones with leaning seams meshed.
