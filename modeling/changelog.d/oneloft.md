- **Breaking: by arc length throughout, reparametrized sections are fitted within 1e-8 mm, not composed exactly**
  (decision 90101). `LoftPairing.ArcLengthThroughout` still pairs within 1e-5 of a face, but a section's curve run
  evenly is now a B-spline fitted within a proved 1e-8 mm of it, at the face's own degree where that serves, rather
  than the exact composition at three times the curve's degree (9 or 12 across a conic). Such lofts have new poles:
  a quarter to nine tenths as many, often of a lower degree, the surfaces within 1e-8 mm of before. Lofts that fell
  back to uneven pairing because the composition passed degree 25 (Bézier sections of degree 9) or wasn't shown free
  of folds far from the origin now pair evenly.
