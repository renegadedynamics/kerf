- `CorrectedFrenet` (and `CurveFrameMode.MinimalTwist`, which uses it) ends on a curve whose tangent turns sharply within
  one unit in the last place, where OCCT's sampling looped forever; it is also capped, failing loudly (decision 90322).
