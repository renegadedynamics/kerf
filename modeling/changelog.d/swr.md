- **Fixed: `Length`, `PositionAt` and `PlacementAt` on a spline whose knots crowd within a few units in the last place
  (toward 1, or about 0.5) were silently wrong** (kernel decision 92101): 1.2% of the length on a degree-9 wave, and
  0.325 mm along a line joined after it. They are now right; a periodic spline or an offset curve with such spans is
  refused, saying which span.
