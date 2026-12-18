- **Fixed: a kernel loft whose surface pinches or folds exactly on a row of the fold check's samples was made
  silently** (kernel decision 93801). It now fails with `construction.loft-folds`. Kerf.Modeling's `Loft`
  (`ControlledLoft`) has its own proof and is unchanged.
- **Fixed: a multi-section `Sweep` whose side folds through itself past an end section was made silently** (kernel
  decision 93802): a square to a circle along a path ending in the circle's plane held 6.981 where 23.862 is right. It
  now fails with `construction.sweep-folds`.
- `FillOutline` and `FindRegions` with a curve given more than once (a circle twice or reversed, a circle in arcs with
  the whole circle, a square twice) are pinned by tests: one face of the right area (kernel decision 93803; fixed by
  92204).
