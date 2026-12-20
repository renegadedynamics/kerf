### Changed: the face fold proof counts its own rounding rigorously (lane RND2)

- **`Surfaces.Folds` (the proof that a face neither folds nor crosses itself) now bounds its floating point rounding
  rigorously** (decision 98201), where it used estimates of a thousand times a typical rounding and a margin of 1e-9 of
  the size: extreme rational weights, deep subdivision and faces far from the origin are covered by the bound. Where the
  bound is wider than the old margin a face is not proved (loud), never proved wrongly.
- **The whole rectangle asked about is proved.** A rectangle whose bound lay within 1e-9 of a knot was cut at the knot,
  leaving a strip unproved: a sheet whose cusp lay in that strip was proved free of folds. The proof now covers the strip.
