- **Breaking: a piece of a periodic curve or surface too short to resolve is refused, not made whole** (decision 12001).
  `Edge.FromCurve`, `Edge.Arc` and `Face.FromSurface` took a range on a periodic curve or surface spanning less than
  `Tolerances.Parametric` (1e-9) of its parameter for the whole period, as OCCT does, so 5e-10 of a circle was the whole
  circle, with nothing said. They now fail with `construction.piece-too-short` (`ShapeFactory.PieceTooShort`, new), as
  does STEP reading of such an edge. A range that is empty, or a whole number of periods, within rounding is still the
  whole curve; a piece just short of the whole turn was and is that piece; curves that aren't periodic are unchanged.
  **What a caller does:** nothing, unless it asked for pieces that short, which it now gets refused rather than whole.
