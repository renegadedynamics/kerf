- **Results change: were refused. A chamfer whose length is exactly the radius of a convex arc beside its edges is built,
  the arc's edge on that face closing to a point** (decision 90701). A cube with its upright edges rounded 5, its bottom
  loop chamfered 5, builds 25094.395102, the closed form; it failed "can't be built yet: try
  a slightly smaller length". At the radius the corner collapsed is the only answer, so this needs no
  `TightCorners.Collapse`; past the radius the default still refuses, saying what fits. `FindMaximumChamferDistance` gives
  the limit itself there (1.7 for a prism with corners of 1.7, where it gave 1.6999998). Chamfers that built before are
  the same to the bit.
- **Results change: were refused. A chamfer by distances on a straight edge between a plane and a hollow cylinder along
  it (or two cylinders along it), its ends square, is built where OCCT's chamfer fails: above all the knife edge where a
  round wall runs out tangent into a flat face** (decision 90702). OCCT's chamfer can't start there at any length, so
  Kerf cuts the section's prism and checks it against the section's closed form. Chamfers that built before are the same
  to the bit. The guide now says how a chamfer's distances are measured, and how a ball-radius chamfer converts (leg = r
  · tan(θ / 2) between planes; the two contacts at a knife edge). It builds the same whichever of the edge's two faces
  comes first in the part: where the wall came first, OCCT's chamfer made a broken shape and the chamfer (and a
  `RollingBall` one) was refused.
- **New: a chamfer by a ball's radius, `Chamfer(part, edges, r, new ChamferOptions { Mode = ChamferMode.RollingBall })`**
  (decision 90703). The chamfer's face goes through the contacts of a ball of radius r rolled along the
  edge: r · tan(θ / 2) on both faces between planes, two contacts at a knife edge, and on an edge whose angle changes
  along it, Kerf's fillet of r with each section's arc replaced by its chord. A second length or an angle is refused.
  The guide's chamfer section says how the two conventions relate.
- **New: `OffsetFaces(part, faces, distance)` and its shorthand `part.OffsetFaces(faces, distance)`, some of a part's
  faces moved along their normals** (decision 90704). Other CAD systems' Offset Face, a push or pull: the faces beside
  them follow along their own surfaces, a round beside a moved face keeps its radius, and the rest stay where they were.
  A boss's wall moved out 1 takes the round at its foot with it (27863.065452, the closed form). What can't be built is
  refused, saying why; a face of another part is the selection's fault. On a part of several solids it moves the one the
  faces are on and keeps the others; its distance must be more than 1e-7 from zero. A `RollingBall` chamfer's failures
  give limits as the ball's radius.
