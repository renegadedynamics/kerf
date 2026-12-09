- **Hidden-line drawings hide lines behind B-spline faces that were drawn visible** (decisions 59001, 59002): the
  exact hidden-line method took a B-spline face for a surface of no known type, sampled it 10 by 10, and over part of
  its range sampled it 5 by 5 whatever its size (a sign wrong in OCCT 8.0.1). A STEP part with 72 B-spline faces drew
  10 lines, 201 long, visible behind its faces from the right; they are hidden now. B-spline faces keep their type
  and are sampled by their knots and degree, and a part of the range by its share, as in OCCT after 8.0.1 (upstream
  `ec0167b409` and `8f817f5da5`). Only faces sampled more than 10 times in a direction can draw differently: B-splines,
  larger Bezier patches, and surfaces of revolution and extrusion along their profile.
- **The point-to-curve extrema package `ExtremaPC` is gone** (decision 59003): OCCT 8's new extrema package, internal
  in Kerf, had no caller in OCCT 8.0.1 or in Kerf, and its port had defects upstream has since reworked. Nothing public
  changes; point-to-curve distances go through `Extrema_ExtPC`'s port, as before.
