- **Hidden-line drawings of parts with B-spline faces get a few more lines right** (decisions 59001, 59002, 59004):
  the exact hidden-line method took a B-spline face for a surface of no known type, sampled it 10 by 10, never asked
  whether it was seen edge-on, and over part of its range sampled it 5 by 5 whatever its size (a sign wrong in OCCT
  8.0.1). B-spline faces now keep their type, are sampled by their knots and degree (a part of the range by its share)
  and are known when seen edge-on, as in OCCT after 8.0.1 (upstream `ec0167b409` and `8f817f5da5`). Drawings of
  B-spline faces, and of other faces sampled more than 10 times in a direction (larger Bezier patches, surfaces of
  revolution and extrusion along their profile), can change: of the 1,272 drawings of the public test data's STEP
  files, 21 look different, each with lines once drawn visible behind faces now hidden or lines once hidden where
  nothing covers them now visible; none looks worse. Unlike OCCT, an edge between a face seen edge-on and a face that
  turns both ways without an outline isn't hidden before the hiding runs: OCCT dashes the sides of thin tabs seen
  edge-on there, where nothing covers them.
  The finer sampling costs time on some parts: with the hiding's B-spline evaluations made cheaper to the same bits
  (decision 59005), the drawing of the public test data it slows most, `ec_turbine-A.stp` from the front, takes 2.4
  times as long as before these changes, the next 1.7 times, and the 39 it slows most together 1.4 times; others are much
  faster (`bug32239.STEP`, past 300 s a file, takes 6 to 11 s a view), and every drawing of 200 ms or more together
  takes 0.7 times as long. Measured on a machine shared with other work.
- **The point-to-curve extrema package `ExtremaPC` is gone** (decision 59003): OCCT 8's new extrema package, internal
  in Kerf, had no caller in OCCT 8.0.1 or in Kerf, and its port had defects upstream has since reworked. Nothing public
  changes; point-to-curve distances go through `Extrema_ExtPC`'s port, as before.
