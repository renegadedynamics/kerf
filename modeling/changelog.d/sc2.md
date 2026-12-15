- **Results change: were refused. A chamfer whose length is exactly the radius of a convex arc beside its edges is built,
  the arc's edge on that face closing to a point** (Kerf 0.13.0, decision 90701). A cube with its upright edges rounded 5, its bottom
  loop chamfered 5, builds 25094.395102, the closed form (SolidCore's fixture 9522); it failed "can't be built yet: try
  a slightly smaller length". At the radius the corner collapsed is the only answer, so this needs no
  `TightCorners.Collapse`; past the radius the default still refuses, saying what fits. `FindMaximumChamferDistance` gives
  the limit itself there (1.7 for a prism with corners of 1.7, where it gave 1.6999998). Chamfers that built before are
  the same to the bit.
