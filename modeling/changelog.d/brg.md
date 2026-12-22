### New

- **`BridgeCurve`** (replaces `BlendCurve`; kernel decisions 92401 to 92406): a G0, G1, G2 or G3 curve between any two
  points on curves (edges, wires or curve objects, at a fraction of their length or a point on them, ends or anywhere
  inside). At an end of a curve it carries on outward; inside one it follows the curve's direction, or the other way with
  `Flip`. `Weight` is a geometric tension (a multiple of the chord), the same however the curves are parametrized.
  `Report` measures both joins (gap, tangent angle, curvature and its rate of change), the largest curvature and the
  inflections. Refused, each with its code and figures: a point off its curve, an end with no direction or a corner or
  curvature break for the order asked, ends at one point, `Flip` at a curve's end, a bridge that crosses itself or has
  a cusp, and a join that misses Kerf's G2 rule (the loft's, now shared). About 0.6 ms a bridge.

### Breaking changes

- **`BlendCurve` is `BridgeCurve`**, with no alias: `new BlendCurve(c0, c1, Continuity.C2, endPoints, weights)` is
  `new BridgeCurve(new BridgeEnd(c0, 1.0) { Weight = w0 }, new BridgeEnd(c1, 0.0) { Weight = w1 })`. C0, C1 and C2 are
  `GeometricContinuity.G0`, `G1` and `G2`, `endPoints` are the fractions 0 or 1, and a weight now multiplies the chord,
  not the curve's derivative. `BlendCurve`'s default `endPoints` were the closest pair of the two curves' vertices, so
  `BridgeEnd(c0, 1.0)` and `BridgeEnd(c1, 0.0)` stand for the default only where c0's end and c1's start are that pair;
  otherwise give the fractions of the closest ends. `docs/name-map/renames/0.13.0.tsv` lists it.

### Results change

- **Fixed: `BlendCurve` was silently wrong in two ways** (kernel decision 92401). Given curve0's start or curve1's end,
  it ran back along the curve, a 180° cusp in the chain. With weights other than 1, it wasn't C2 (G2): the curvature at
  each end was off by the weight squared. `BridgeCurve` leaves outward at a curve's end and keeps G2 (and G3) at every
  weight, measured. Its curves differ from `BlendCurve`'s even at the default ends, as the tension is now geometric.
