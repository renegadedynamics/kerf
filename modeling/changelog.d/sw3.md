- **Fixed: a kernel loft or sweep whose surface pinches or folds exactly on a row of the fold check's samples was made
  silently** (kernel decision 93801). A sweep through `Sweep` now fails with `construction.sweep-folds` there (except with
  transformed corners, which warn as before).
  `Loft` (`ControlledLoft`) has its own proof and is unchanged.
- `FillOutline` and `FindRegions` with a curve given more than once (a circle twice or reversed, a circle in arcs with
  the whole circle, a square twice) are pinned by tests: one face of the right area (kernel decision 93803; fixed by
  92204).
