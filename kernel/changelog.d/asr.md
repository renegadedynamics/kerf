### New: an edge's distance from its faces, proved or measured

- **`EdgeFigures.Of(edge, faces)`** gives a `Result<EdgeFigure>` (decisions 98301, 98302, 98603, 98901 to 98906): the
  largest distance between the edge's 3D curve and its curves on its faces, the distance its tolerance claims, as a
  `Figure`. It is `Proved` within the edge's tolerance by Taylor models, every operation rounded outward, for lines,
  conics, B-splines and offset curves on planes, quadrics, tori, B-spline surfaces and surfaces of extrusion, revolution
  and offset; `AtLeast`, at a distance proved reached, where the tolerance understates it (`IsUnderstated`); otherwise
  `Measured` on every knot span with every peak refined, with the reason it wasn't proved. Computed only when asked: it
  costs about the operation that made the edge. An edge with nothing to audit (degenerated, no 3D curve, no curve on one
  of its faces, a range that reaches infinity) gives a figure that states nothing, with the reason (99304).
- **`EdgeFigures.Of(edges, faces, budget)`** (decision 99802): many edges' figures at once, worked out side by side, the
  same on any number of threads. Cancellable at every edge, face and piece.
