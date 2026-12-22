### Fixed

- **A sound loft was refused as folding, or built, by the last bits of a sine** (kernel decision 99701). Where a point
  of one section pairs with a point of another within a millionth of the way round of a knot of its spline, the loft's
  face now starts at the knot. Before, it started with a span so thin that rounding could turn the surface over in it, so
  the same loft could be built on Windows and refused on Linux (`construction.loft-folds`), or the other way round.
  The move is at most a millionth of the section's length, and `LoftReport.Seams` and `Connectors` state the point the
  solid has.
- **A sound loft along a centerline, far from the origin, was refused for straying from its rail** (kernel decision
  99704). The rail's deviation could be overstated by the rounding of coordinates of 10,000 mm and more, from twice to
  hundreds of times. Every deviation Kerf states or judges by the same dense measure (patches, networks, sections,
  projections, lofts) is now free of it.
