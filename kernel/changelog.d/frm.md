### Added: a local frame for operations on parts placed far off (lane FRM)

- **New: `LocalFrame`** (`Kerf.Construction`; decision 87701). `LocalFrame.For(shapes)` gives a frame where shapes were drawn near
  the origin and placed further from it than 1,024 times their size, and null anywhere else. Move everything an operation is
  given by its `Into`, run it, and take what it makes out by `frame.MovedBack(shape)`, which gives it the placement it would have had
  if the work had been done where the shapes are; a face left alone is the same face (decision 87707). `LocalFrame.PlacedAt` is for work
  that puts something drawn elsewhere at a place it met. The modelling layer's operations do so themselves; the kernel's work where the shapes are, as before.
  `frame.Use()` makes the messages written meanwhile give their points where the shapes are, and `LocalFrame.InWorld` does the
  same for a caller's own.
