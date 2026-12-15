- `CorrectedFrenet` (and `CurveFrameMode.MinimalTwist`, which uses it) ends on a curve whose tangent turns sharply within
  one unit in the last place, where OCCT's sampling looped forever; it is also capped, failing loudly (decision 90322).
- `Frenet` (and `CorrectedFrenet`, `CurveFrameMode.MinimalTwist`) no longer overflows the stack on a curve that stands
  still over a span, such as a polyline with a repeated point: the frame there is the one where the curve last moved,
  and the recursion that looked for it is bounded (decision 90323).
- `Frenet`'s singular branch no longer overflows the stack where a singular point's neighborhood is narrower than an ulp
  (knots crowded at the end of the range): its side probe steps to the next parameter that differs and counts towards
  the same depth cap as 90323 (decision 90324).
