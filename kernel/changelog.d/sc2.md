- **Results change: were refused. A chamfer whose length is exactly the radius of a convex arc beside its edges is built,
  the arc's edge on that face closing to a point** (decision 90701). A cube with its upright edges rounded 5, its bottom
  loop chamfered 5, builds 25094.395102, the closed form (SolidCore's fixture 9522); it failed "can't be built yet: try
  a slightly smaller length". At the radius the corner collapsed is the only answer, so this needs no
  `TightCorners.Collapse`; past the radius the default still refuses, saying what fits. `FindMaximumChamferDistance` gives
  the limit itself there (1.7 for a prism with corners of 1.7, where it gave 1.6999998). Chamfers that built before are
  the same to the bit.
- **Results change: were refused. A chamfer by distances on a straight edge between a plane and a cylinder along it
  (or two such cylinders), its ends square, is built where OCCT's chamfer fails: above all the knife edge where a round
  wall runs out tangent into a flat face** (decision 90702). OCCT's chamfer can't start there at any length, so Kerf
  cuts the section's prism and checks it against the section's closed form. SolidCore's fixture 851 (a ball-radius
  chamfer, given in Kerf as the ball's two contacts) builds all nine of its values to 1e-6. Chamfers that built before
  are the same to the bit. The guide now says how a chamfer's distances are measured, and how a ball-radius chamfer
  converts (leg = r · tan(θ / 2) between planes; the two contacts at a knife edge).
- **New: `ChamferMode.RollingBall`, a chamfer by the radius of a ball rolled along the edge** (decision 90703). The
  chamfer's face goes through the ball's two contacts, as SolidCore's and some other CAD systems' chamfers do. Where
  every section of the edge is the same (two planes, a rim about its faces' axis, a straight edge between a plane and a
  cylinder along it) it's the chamfer by the contacts' distances, found in closed form: r · tan(θ / 2) on both faces
  between planes, and the knife edge's two contacts. Elsewhere it's built from Kerf's fillet of that radius, each
  section's arc replaced by its chord, and checked against the segments' volume, integrated. A second distance or an
  angle is refused; fillet faces that meet one another (a chain, a corner) fail, saying so, unless every edge converts
  in closed form.
- **New: `shape.OffsetFaces(faces, distance)`, some of a solid's faces moved along their normals** (decision 90704). The
  faces beside them extend or trim along their own surfaces to meet them; a round beside a moved face (a cylinder, torus
  or sphere tangent to it and one other face) is taken off, and put back at its radius once the faces have moved. Each
  moved face is checked at the distance from where it was, and the volume against the moved faces' areas; a tangent face
  that isn't a round, a face moved through the solid, and a round that no longer fits are refused, saying which.
  SolidCore's fixture 3468, a boss's wall moved out 1 with the round at its foot following, builds 27863.065452, the
  closed form.
