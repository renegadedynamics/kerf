- **A face's optimal box holds the face its pcurves trim, where a side is taken from its edges** (decision 12505; Swarf's
  request 65). An edge's 3D curve may part from its pcurve on the surface by up to the edge's tolerance (more on a damaged
  shape), and the optimal box (`BoundingBox(optimal: true)`, modeling's `Bounds()`) read the 3D curves alone wherever it
  took a face's box from its edges: a face bounded by its edges (planes, cylinders, cones, extrusions, ruled splines) or
  a side cut back to the edges. So it fell short of the face by up to that gap: NIST CTC-02's face 368 by 2.3e-5 in y at
  tolerances of 7.4e-3, NIST FTC-07's sphere face by 0.0013. Each edge is now read both ways, its 3D curve and its pcurve
  on the surface. **What a caller sees:** where the two lie together (shapes Kerf made) the box is as before, to rounding;
  where they part, the box holds the face, larger than before by at most the gap.
