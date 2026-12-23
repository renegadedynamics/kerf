- **Fixed: the length of a B-spline with knot spans only a few units in the last place wide was wrong, silently**
  (decision 92101): a degree-9 wave on knots crowded toward 1 measured 1.2% long, and every point by length past such
  spans moved with it. Such spans are now evaluated from their start knot, and lengths, points and placements by length
  are right to 1e-9 (points to the nearest parameter the curve has), on periodic B-splines and offsets of B-splines too,
  and at large knot values. Points by length on a periodic B-spline with such spans were 2e-3 off and are now right. An
  edge with no 3D curve whose 2D B-spline has such a span (a line 13 long measured 8) is refused with
  `measurement.accuracy-unconfirmed`, as is an offset whose direction is undefined in one; the curve evaluators'
  `Length` throws that refusal as a `ResultFailureException` carrying its diagnostic. A rail sweep's guide and a sweep
  path's placement of its sections on such a spline are measured the same way.
- **Changed: the point classification queries refuse a NaN or infinite point (or one past 2e100) and a NaN tolerance**
  (a face's parameters no face can have stay `Out`) with an `ArgumentException` naming the argument, on every kind of
  shape (decision 92102). A NaN tolerance threw only on a shape with a loose face, and a point at 1e300 threw a
  zero-norm direction from inside the classifier.
- **Results change: were wrong. The length along a periodic curve over a range outside its period**
  (`Curve3D.LengthBetween`, the curve evaluators' `LengthBetween`) is now measured turn by turn (decision 92103). A
  periodic B-spline measured 0 for a whole turn over [1.5, 2.5], half a turn over [0.5, 1.5], and 4% short on knots
  crowded toward 1; ranges within the period are unchanged.
