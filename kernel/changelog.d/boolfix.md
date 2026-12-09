- **A tapered boss on a torus overlaps it** (decision 51001): an `ExtrudeUntil` boss tapered 4 degrees from under a
  halved torus came back as the torus and the whole prism at every height (889.82 to 890.13 where 889.77 is right),
  valid and unrefused (decision 43002's known issue). The line where a slender cone meets a torus had its first point's
  parameter on the cone taken from its second (OCCT's `ToSmooth`, meant for the apex), and its curves were 0.035 off.
  The boss is right at every height, and 19 Booleans of slender cones with a torus that were refused
  (`kerf.invalid-result`) are right. Kerf differs from OCCT 8.0.1 here.
- **`ExtrudeUntil`'s fallback and check use the prism whole** (decision 51002): the prism they ran Kerf's own Booleans
  with was read half written by the feature's Boolean, an open shell, so they took it and the shape as apart. The cuts
  through all and to the end under the halved torus, refused before, are right, and so are seven pockets to the end
  that failed `feature.no-parts`. Of 630 draft prisms swept near the torus's spot, 47 were wrong (20 silently) or
  refused; all are right.
- **A Boolean whose intersection walked round a closed line again and again returns** (decision 51003): the cut of two
  lofts of 12 sections ran 418 s, as the walk went round the line where their sides cross 47.7 times, to 250,000
  points, and every later step measured the curve made of it at a resolution of 1e-18. The walk is cut to its first
  round and closed; the cut fails `kerf.invalid-result` as before, in 7.5 s. Kerf differs from OCCT 8.0.1 here.
