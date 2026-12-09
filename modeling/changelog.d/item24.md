- **`Operations.ControlledLoft` with `LoftPairing.ArcLength` (the default) pairs its sections by arc length exactly,
  within 1e-5 of a face's width** (decisions 62001 to 62005): where a face's sections' exact curves don't run evenly
  together (an ellipse, a turned or squashed conic, an uneven spline, against a circle or one another), some of them are
  reparametrized by composition with a strictly increasing C2 cubic, the same curves to 1e-8 mm, so the surface rules
  points at the same fraction of arc length on each. Before, they were paired by their curves' parameters, up to 29% off,
  and warned past 1e-3. **Results change where the sections didn't run evenly: the surface between them, and its volume**
  (turned ellipses 3635.03 to 3334.07, an ellipse to a circle 3686.14 to 3593.58, the spike's handle 6434.39 to 6347.61,
  a vase 9196.55 to 9203.84); lofts of lines, circles and anything already even are bit-identical. The faces' degree
  rises (to 9 or 12 across a conic) and so does their cost, 3.5× to 36× the bytes and 4× to 28× the time on the cases changed (decisions 62005 and 62103).
- **`modeling.loft-pairing-approximate` fires past 1e-5 (was 1e-3), only where the tolerance couldn't be met**: a curve
  approximated as made (an offset, a rational B-spline), a composed degree past 25, or a reparametrized loft that couldn't
  be proved free of folds, which is then built as before (its curves as made) and warned. `LoftReport.PairingDeviation`
  reports the departure as built.
