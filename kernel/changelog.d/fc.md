- A point by length on a stiff spline (one with a span whose speed has a kink or comes near zero: a curve that doubles back, a
  control point next to its end, an edge onto a face of extreme weight) is found
  span by span over the subintervals its length settled on, not by OCCT's search: milliseconds a call, not up to a
  second, and closer to the true point (decision 90341). Other curves' answers are unchanged, bit for bit.
- A frozen shape's pole bounds are kept with it, so a distance to a B-spline of many poles no longer cuts it into its
  patches at every call (decision 90342).
- A frozen curve keeps its stiffness verdict, so a point by length on an ordinary spline no longer integrates its spans
  at every call (decision 90343). A length however small, other than zero, is now walked to on a stiff curve.
