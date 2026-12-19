### Fixed

- **A wall too thin is refused** (kernel decision 96401): `Hollow`, `Offset` and a repaired shell no longer pass with a
  wall half as thick as asked. A plate 10 by 10 by 1 hollowed outwards by 1 with its top open, every face within 1 of the
  opening, passed the repair's check with the wall made by 0.5 and only the warning `offset.unverified`; now its wall is
  tried near the opening and its volume held to at least the thickness times its planar faces' area. Faces of a wall
  none of whose points can be tried for being within reach of an opening are named in `offset.unverified`.
