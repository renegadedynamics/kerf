### Fixed: sweeps reaching a bend's centre (lane SWP)

- **A sweep whose section reaches the centre of a bend, and not past it, builds** (kernel decision 92701), where it was
  refused as `modeling.sweep-too-tight`: a disc round a bend of its own radius is a horn torus there, valid, its volume
  and area Pappus's (SolidCraft's oracle case 50, which native OCCT builds). Within 1e-7 of the centre, either side, is
  at it, and `SweepReport.TightestRatio` is 1; past it by more is still refused. A section a millionth inside the centre,
  which was refused too, builds.

  | Section and bend | Before | Now |
  |---|---|---|
  | Disc of radius 5 round SC4-50's bend of radius 5 | `sweep-too-tight` | builds, 3758.44 = π r² L |
  | Disc, off-centre disc, diamond reaching the centre of a bend of radius 10, 45° to 360° | `sweep-too-tight` | builds, Pappus |
  | Diamond's corner 1e-8 to 1e-6 inside the axis, or 1e-7 past it | `engine.null-object` (past: `sweep-too-tight`) | builds, Pappus |
  | Disc 1e-6 inside the centre | `sweep-too-tight` | builds |
  | Disc 3e-7, 1e-6 or 1e-3 past the centre | `sweep-too-tight` | `sweep-too-tight` |
  | Rectangle with its side on the axis, an open bend | `sweep-too-tight` | fails building (`construction.sweep-failed`), as it does 1e-6 off the axis |
