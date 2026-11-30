- **An offset or shell of a solid is refused as too large only where a box that encloses it reaches past its input's**
  (decision 12101). The size check read loose boxes, which bound a face by its surface's poles: an inward shell of a
  solid turned from a spline, whose inner wall the offset makes a B-spline of three rational arcs about the axis, has a
  loose box twice its radius out on one side, so a right shell was refused `result.invalid` ("it reaches … past its
  input's box and more"): build123d's tea cup's bowl shelled 3 inwards, and other spline bowls shelled open at one or
  both ends. The loose boxes are still read first; where they fail, each face of the result past the limit is bounded
  again by its control hull, split by knot insertion until it fits (B-spline surfaces, surfaces of revolution of a
  B-spline or Bézier, planes by their edges, and offsets of these), and the result is refused where that enclosure reaches past the input's tight box
  grown by a hundredth of its diagonal. **What a caller sees:** those shells build, within 2.4e-8 of an independent
  figure; a refusal reads "it reaches past its input's box grown by" the allowance. The public API is unchanged.
