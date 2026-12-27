### Fixed: sound sweeps round corners that were refused (lane SWC)

- **Fixed: `Sweep` refused sound parts at corners** (kernel decisions 84601 to 84605, 84608 and 84609; issues 197, 200, 203 and 204): gutters and
  frames round a closed path, made in one place and refused in another, or refused where the path began along a side; a
  half-round gutter rounded one way and not the other; a section with its flat side or its seam on the corner's axis; and
  a rounded corner beside an arc.
- **Fixed: a corner inside one edge of a sweep's path wasn't seen as a corner** (kernel decision 84606; issue 197). A
  `ProjectedCurve` of several legs, or legs joined into one spline, is now cut at its corners, and
  `ModelSweepOptions.Corners` says what is done there as between two edges. `ProjectedCurve` still gives one edge.
- **A slight corner inside an edge is still swept through, and now says so**: up to 5.7° under the default `SweepCorners.Refuse`,
  and up to 10.3° under the others wherever cutting it fails or would be slow (beside a curved leg, and for some curved sections). The sweep is smoothed over there, by about half
  the square of the turn times the section's reach (1.6e-4 of it at 1°); past the sweep's tolerance the warning
  `geometry.conversion-inexact` gives the place, the turn and the distance, where nothing was said.
- **Results change:** a path with a sharper corner inside an edge is refused under `SweepCorners.Refuse` as `modeling.sweep-corner`,
  naming the edge and the place, where it was `construction.sweep-folds`, or was built with its corner smoothed over (a
  line and an arc turning 30° came out 0.21 % short, with nothing said).
- **`SweepCornerReport.Join`** is, for a corner inside an edge, that edge's index.
- **Fixed: a mitred ellipse or closed spline could come out up to 9% too small and pass as valid** (kernel decision 84607). It is refused
  now, as `construction.sweep-failed`. Many other mitred ellipses are refused as before.
- **Fixed: a sweep whose rounded corner, or the tip of whose mitred one, runs into another part of it, or whose path runs back along itself, was given as valid** (kernel decision 84610).
  It is refused as `construction.sweep-folds`.
