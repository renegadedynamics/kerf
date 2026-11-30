- **An offset or shell of a solid is refused as too large only where its tight box reaches past its input's** (decision
  12101). The size check read loose boxes, which bound a face by its surface's poles: an inward shell of a solid turned
  from a spline, whose inner wall the offset makes a B-spline of three rational arcs about the axis, has a loose box
  twice its radius out on one side, so a right shell was refused `result.invalid` ("it reaches … past its input's
  box"): build123d's tea cup's bowl shelled 3 inwards, and other spline bowls shelled open at one or both ends. The
  loose boxes are still read first; where they fail, the tight boxes decide, with an allowance of a hundredth of the
  input's diagonal. **What a caller sees:** those shells build, within 2.4e-8 of an independent figure; a refusal's
  reach is the tight one. The public API is unchanged.
