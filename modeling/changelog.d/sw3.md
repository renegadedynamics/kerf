- **Fixed: a kernel loft whose surface pinches or folds exactly on a row of the fold check's samples was made
  silently** (kernel decision 93801). It now fails with `construction.loft-folds`. Kerf.Modeling's `Loft`
  (`ControlledLoft`) has its own proof and is unchanged.
- **Fixed: a `Sweep` or kernel loft whose side passes through one of its own planar caps was made silently** (kernel
  decision 93802). A guided multi-section sweep of a square to a circle whose side poked 0.005 through the circle's face
  now fails with `construction.sweep-folds`. A sweep whose side folds through itself without passing through a cap (a
  square to a circle along a path ending in the circle's plane, 6.981 held where 23.862 is right) is still made, as in
  0.12.0.
- **Fixed: a multi-section `Sweep` of a face and a point dropped the point without a word**, sweeping a cylinder (785.4)
  where the cone (261.8) was asked (kernel decision 93804). The point is now the sweep's tip at its start or end. A
  point anywhere else, with curve sections, or in a sweep that isn't multi-section, throws an `ArgumentException`
  (curves with a point threw the kernel's "The shape is null").
- `FillOutline` and `FindRegions` with a curve given more than once (a circle twice or reversed, a circle in arcs with
  the whole circle, a square twice) are pinned by tests: one face of the right area (kernel decision 93803; fixed by
  92204).
