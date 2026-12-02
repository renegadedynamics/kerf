- **A face's optimal box reads its boundary both ways, its pcurves on the surface as well as its edges' 3D curves**
  (decision 12505; Swarf's request 65). An edge's 3D curve may part from its pcurve on the surface by up to the edge's
  tolerance (more on a damaged shape), and the optimal box (`BoundingBox(optimal: true)`, modeling's `Bounds()`) read
  the 3D curves alone wherever it took a face's box from its edges (a face bounded by its edges, or a side cut back to
  them), and no pcurve of a face it took for its surface's whole range: NIST CTC-02's face 368 was 2.3e-5 short in y at
  tolerances of 7.4e-3, NIST FTC-07's sphere face 0.0013. Every face's optimal box now ends by joining its boundary, each
  edge's 3D curve and its pcurve's image on the surface, as far as OCCT's numerical search of each finds them (sampled,
  then refined; not a proved bound). A face is taken for its surface's whole range only where each pcurve is proved on a
  bound, and the loose box of a sphere's face whose pcurves run past a pole is the whole sphere's. **What a caller sees:**
  where a shape's 3D curves lie on their pcurves the box is as before, to rounding; where they part, the box holds the
  face and its 3D curves, larger than before by at most the gap.
