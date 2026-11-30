- **Breaking: a piece of a periodic curve or surface too short to resolve is refused, not made whole** (decision 12001).
  `Edge.FromCurve`, `Edge.Arc` and `Face.FromSurface` took a range on a periodic curve or surface spanning less than
  `Tolerances.Parametric` (1e-9) of its parameter for the whole period, as OCCT does, so 5e-10 of a circle was the whole
  circle, with nothing said. They now fail with `construction.piece-too-short` (`ShapeFactory.PieceTooShort`, new). The span
  is judged as asked, before it is brought into the period: the same parameter twice is the whole curve, as is a turn or
  more, even one over by rounding; a piece just short of the whole turn was and is that piece; curves that
  aren't periodic are unchanged. A trimmed curve or surface keeps the span it was asked for where bringing large
  parameters into the period widened it to a whole period (3.5e-10 at 1e5·2π was the whole circle). `Step.Read` of a
  file with such an edge succeeds with the warning `construction.piece-too-short` naming it, the edge as the file gives
  it.
  **What a caller does:** nothing, unless it asked for pieces that short, which it now gets refused rather than whole.
