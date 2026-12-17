- **Fixed: the length of a B-spline with knot spans only a few units in the last place wide was wrong, silently**
  (decision 92101): a degree-9 wave on knots crowded toward 1 measured 1.2% long, and every point by length past such
  spans moved with it. Such spans are now evaluated from their start knot, and lengths, points and placements by length
  are right to 1e-9 (points to the nearest parameter the curve has). A narrow span of a periodic B-spline or of an
  offset of one is refused with `measurement.accuracy-unconfirmed` (from the curve evaluators' `Length`, an
  `InvalidOperationException` with that message), naming the span.
- **Changed: the point classification queries refuse a NaN or infinite point (or one past 2e100) and a NaN
  tolerance** (a face's parameters no face can have stay `Out`) with an `ArgumentException` naming the argument, on every kind of shape (decision 92102). A NaN tolerance
  threw only on a shape with a loose face, and a point at 1e300 threw a zero-norm direction from inside the classifier.
