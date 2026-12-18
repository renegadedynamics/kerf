- **Results change: were refused. A chamfer whose length is exactly the radius of a convex arc beside its edges is built,
  the arc's edge on that face closing to a point** (Kerf 0.13.0, decision 90701). A cube with its upright edges rounded 5, its bottom
  loop chamfered 5, builds 25094.395102, the closed form (SolidCore's fixture 9522); it failed "can't be built yet: try
  a slightly smaller length". At the radius the corner collapsed is the only answer, so this needs no
  `TightCorners.Collapse`; past the radius the default still refuses, saying what fits. `FindMaximumChamferDistance` gives
  the limit itself there (1.7 for a prism with corners of 1.7, where it gave 1.6999998). Chamfers that built before are
  the same to the bit.
- **Results change: were refused. A chamfer by distances on a straight edge between a plane and a hollow cylinder along it
  (or two cylinders along it), its ends square, is built where OCCT's chamfer fails: above all the knife edge where a round
  wall runs out tangent into a flat face** (Kerf 0.13.0, decision 90702). OCCT's chamfer can't start there at any length, so Kerf
  cuts the section's prism and checks it against the section's closed form. SolidCore's fixture 851 (a ball-radius
  chamfer, given in Kerf as the ball's two contacts) builds all nine of its values to 1e-6. Chamfers that built before
  are the same to the bit. The guide now says how a chamfer's distances are measured, and how a ball-radius chamfer
  converts (leg = r · tan(θ / 2) between planes; the two contacts at a knife edge). It builds the same whichever of
  the edge's two faces comes first in the part: where the wall came first, OCCT's chamfer made a broken shape and the
  chamfer (and a `RollingBall` one) was refused.
- **New: a chamfer by a ball's radius, `Chamfer(part, edges, r, new ChamferOptions { Mode = ChamferMode.RollingBall })`**
  (Kerf 0.13.0, decision 90703). The chamfer's face goes through the contacts of a ball of radius r rolled along the
  edge: r · tan(θ / 2) on both faces between planes, two contacts at a knife edge, and on an edge whose angle changes
  along it, Kerf's fillet of r with each section's arc replaced by its chord. A second length or an angle is refused.
  The guide's chamfer section says how the two conventions relate.
- **New: `OffsetFaces(part, faces, distance)` and its shorthand `part.OffsetFaces(faces, distance)`, some of a part's
  faces moved along their normals** (Kerf 0.13.0, decision 90704). Other CAD systems' Offset Face, a push or pull: the
  faces beside them follow along their own surfaces, a round beside a moved face keeps its radius, and the rest stay
  where they were. A boss's wall moved out 1 takes the round at its foot with it (SolidCore's fixture 3468, 27863.065452,
  the closed form). What can't be built is refused, saying why; a face of another part is the selection's fault.
- **Review fixes to the above (Kerf 0.13.0, lane SC2's review 1).** `OffsetFaces` on a part of several solids moves the
  one the faces are on and keeps the others, where it threw; its distance must be more than 1e-7 from zero, as the
  kernel's. A RollingBall chamfer honors `ChamferOptions.Timeout`, and its failures give limits as the ball's radius.
