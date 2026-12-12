- `EdgeCurve.LargestCurvature(first, last)`: the largest curvature of an edge's curve between two parameters, the
  sweep's own measure (decision 89804): exact on lines, conics, B-splines and Béziers, a bound on parabolas and
  hyperbolas, sampled elsewhere.
- `EdgeCurve.FrameLaw(law)` and `CurveFrameLaw`: a frame law set up once on an edge's curve, to evaluate at many
  parameters in turn; its frames are those of `EdgeCurve.Frames`, to the bit (decision 89806).
