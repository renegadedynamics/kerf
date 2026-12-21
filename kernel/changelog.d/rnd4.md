### Changed: the face fold proof's conversion and the STEP end isoline bound count their rounding (lane RND4)

- **`Surfaces.Folds` finds a self-crossing again where a surface's knots lie 1e-10 apart** (decision 99002): a
  non-periodic surface is cut into its Bézier patches by Kerf's own knot insertion, each pole's rounding bound carried
  beside it, instead of a bound counting a level for every knot. Such a face crossing itself was refused as not proved;
  it is now said to cross itself, and a near miss is proved.
- **The STEP reader's test that a whole closed B-spline face's ends meet** (decision 99003) computes its bound upward from
  the end rows, so it holds the exact distance, not only to nearest.
