### Fixed

- **A sound loft was refused as folding, or built, by the last bits of a sine** (kernel decision 99701). Where a point
  of one section pairs with a point of another within a millionth of the way round of a knot of its spline, the loft's
  face now starts at the knot. Before, it started with a span so thin that rounding could turn the surface over in it, so
  the same loft could be built on Windows and refused on Linux (`construction.loft-folds`), or the other way round.
