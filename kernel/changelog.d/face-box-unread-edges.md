- **A face with an edge that has no pcurve on it is bounded by what holds it** (decision 12602). Such a face (on a
  surface other than a plane, in a damaged shape, which the shape check reports) is bounded in part by that edge's 3D
  curve alone, but its range of parameters was read from its other pcurves, so its boxes fell short of it without a
  word: `BoundingBox()` by up to 19 on a spline face and 2.6 on a sphere's, `BoundingBox(optimal: true)` (and modeling's
  `Bounds()`) by up to 0.17. Such a face is now bounded by its edges and the surface over the range its other pcurves
  reach where its surface is ruled (a cylinder, cone, extrusion, a ruled spline), and otherwise by its surface's whole
  range with its edges, which on an unbounded surface is an open box. The offset size check refuses such a face on a
  spline continued past its knots, where its box can't be proved, and the distance and classification proofs that read
  a face's range give way to their general paths on any such face. **What a caller sees:** larger boxes for these
  faces only, as far as they were short; valid shapes' boxes are unchanged.
- **A torus face's optimal box holds it far from zero** (decision 12602). Over angles more than a turn from zero it
  drifted as the loose boxes did before decision 12601 (0.39 short over u in [1e12, 1e12 + 0.5]); its range is now
  moved into a turn by the same rule, widened by the error that may make. A range given high to low, which gave the
  whole space, is the same patch as low to high.
