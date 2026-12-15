- `CorrectedFrenet` (and `CurveFrameMode.MinimalTwist`, which uses it) ends on a curve whose tangent turns sharply within
  one unit in the last place, where OCCT's sampling looped forever; it is also capped, failing loudly (decision 90322).
- `Frenet` (and `CorrectedFrenet`, `CurveFrameMode.MinimalTwist`) no longer overflows the stack on a curve that stands
  still over a span, such as a polyline with a repeated point: the frame there is the one where the curve last moved,
  and the recursion that looked for it is bounded (decision 90323).
