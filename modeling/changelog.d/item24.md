- **`Operations.ControlledLoft` can pair its sections by arc length exactly, within 1e-5 of a face's width:
  `LoftPairing.ArcLengthThroughout`, asked for** (decisions 62001 to 62005 and 62104). By `LoftPairing.ArcLength`, the
  default and unchanged, the sections are paired by arc length between the joined points and, within each face, by their
  exact curves' parameters, up to 29% off equal arc length for an ellipse, warned past 1e-3. By arc length throughout,
  where a face's sections' exact curves don't run evenly together (an ellipse, a turned or squashed conic, an uneven
  spline, against a circle or one another), some of them are reparametrized by composition with a strictly increasing C2
  cubic, the same curves to 1e-8 mm, so the surface rules points at the same fraction of arc length on each (turned
  ellipses 3334.07 where by arc length 3635.03, an ellipse to a circle 3593.58 for 3686.14, the spike's handle 6347.61 for
  6434.39); lofts of lines, circles and anything already even are the same either way. The faces' degree rises (to 9 or
  12 across a conic), and with it the cost: roughly 4× to 36× the loft's time and memory on the cases it changes, and up
  to 75× as long for later Booleans on the result (decisions 62103 and 62104).
- **By arc length throughout, `modeling.loft-pairing-approximate` fires past 1e-5, only where the tolerance couldn't be
  met**: a curve approximated as made (an offset, a rational B-spline), a composed degree past 25, or a reparametrized
  loft that was refused (most often as not proved free of folds), which is then built with its curves as made, exactly
  as by arc length, and warned once, saying why (its value `fell-back` 1; decision 62105).
  `LoftReport.PairingDeviation` reports the departure as built, and `LoftReport.Pairing` the pairing asked.
