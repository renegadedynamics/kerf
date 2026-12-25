### Fixed: sound sweeps round corners that were refused (lane SWC)

- **Fixed: `Sweep` refused sound parts at corners** (kernel decisions 84601 to 84605, 84608 and 84609; issues 197, 200, 203 and 204): gutters and
  frames round a closed path, made in one place and refused in another, or refused where the path began along a side; a
  half-round gutter rounded one way and not the other; a section with its flat side or its seam on the corner's axis; and
  a rounded corner beside an arc.
- **Fixed: a corner inside one edge of a sweep's path wasn't seen as a corner** (kernel decision 84606; issue 197). A
  `ProjectedCurve` of several legs, or legs joined into one spline, is now cut at its corners, and
  `ModelSweepOptions.Corners` says what is done there as between two edges. `ProjectedCurve` still gives one edge.
- **Results change:** such a path under the default `SweepCorners.Refuse` is refused as `modeling.sweep-corner`, naming the edge
  and the place, where it was `construction.sweep-folds`, or was built with its corner smoothed over (a line and an arc
  turning 30° came out 0.21 % short, with nothing said). Turns of up to 1e-5 radians are swept through as before.
- **`SweepCornerReport.Join`** is, for a corner inside an edge, that edge's index.
- **Fixed: a mitered ellipse or closed spline could come out up to 9% too small and pass as valid** (kernel decision 84607). It is refused
  now, as `construction.sweep-failed`. Many other mitered ellipses are refused as before.
- **Fixed: a sweep whose rounded corner runs into another part of it, its own start for one, was given as valid** (kernel decision 84610).
  It is refused as `construction.sweep-folds`.
