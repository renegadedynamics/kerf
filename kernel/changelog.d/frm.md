### Added: a local frame for operations on parts placed far off (lane FRM)

- **New: `LocalFrame`** (`Kerf.Construction`; decision 87701). `LocalFrame.For(shapes)` gives a frame where shapes were drawn near
  the origin and placed further from it than 1,024 times their size, and null anywhere else. Move everything an operation is
  given by its `Into`, run it, and move what it makes by its `Back`: both are placements, so nothing is copied, and a face left
  alone is the same face. The modelling layer's operations do so themselves; the kernel's work where the shapes are, as before.
  `frame.Use()` makes the messages written meanwhile give their points where the shapes are, and `LocalFrame.InWorld` does the
  same for a caller's own.
