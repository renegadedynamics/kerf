- **Fixed: `Length`, `PositionAt` and `PlacementAt` on a spline whose knots crowd within a few units in the last place
  (toward 1, or about 0.5) were silently wrong** (kernel decision 92101): 1.2% of the length on a degree-9 wave, and
  0.325 mm along a line joined after it. They are now right, on periodic splines and offset curves too (`PositionAt` on
  a periodic one was 2e-3 off), as is a `Rail` sweep's guide on such a spline. An
  edge with no 3D curve with such spans is refused with a `ModelingException`, saying which span.
