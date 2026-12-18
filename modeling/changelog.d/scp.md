- **Results change: were refused. `Chamfer(part, edges, length, angle, reference)` whose length runs past the reference
  face's end onto a round tangent to it is built, the angle measured from the reference face** (Kerf decision 93501).
  On a straight edge between planes whose flat ends at a straight edge along it onto a convex round, the chamfer's face
  goes through the contact on the round at the angle from the flat. It failed `modeling.chamfer-failed`; elsewhere it
  still does. The guide's chamfer section says so.
- **Results change: were silently wrong. A `ChamferMode.RollingBall` chamfer whose ball runs past a flat onto a round
  tangent to it rolls on** (Kerf decision 93502): on a wall 4 thick rounded 3 on its far top edge, a ball of 1.5 builds
  SolidCore's 1454.709780, where it built 1476.7835. Where the ball can't roll on (no smaller than the round, both
  sides past their flats) it fails, saying why.
