- **A face with an edge it can't read is bounded by what holds it** (decision 12602). Such a face (on a surface other
  than a plane, in a damaged shape, which the shape check reports: an edge with no pcurve on the face, or a seam with
  one pcurve where it needs two) is bounded in part by that edge's 3D curve alone, but its range of parameters was read
  from its other pcurves, so its boxes fell short of it without a word: `BoundingBox()` by up to 19 on a spline face
  and 2.6 on a sphere's, `BoundingBox(optimal: true)` (and modeling's `Bounds()`) by up to 0.17; 0.024 on a spline
  face whose edge runs past its knots where the surface continued peaks, and 0.038 on a trimmed sphere's face that
  runs past its trim. Such a face is now bounded by its edges and the surface over the range its other pcurves reach
  where its surface is ruled (a cylinder, cone, extrusion, a ruled spline), and otherwise by its surface over its
  whole range (read through any trim) with its edges, which on an unbounded surface is an open box; on a spline
  continued past its knots the edge's 3D curve is projected on the surface to find its reach, and where that projection
  doesn't hold the box is the whole space. A damaged shape's 3D curves are trusted to lie within their tolerance of
  the face. The offset size check accepts such a face only where its box is an enclosure by its kind (a ruled surface,
  an untrimmed sphere, torus or offset sphere) and refuses it otherwise, and the ray classification proof gives way to
  its general path on any such face. **What a caller sees:** larger boxes for these faces only, as far as they were
  short, or the whole space.
- **A revolution's or extrusion's box reaches past its curve's trim** (decision 12602). It clamped its range to a trimmed
  meridian's or section's trim, as OCCT does, though the surface runs on past it, so a face whose pcurves overshoot the
  trim (as STEP files' often do) had a box cut short there. It now boxes the curve beneath the trim; a range within the
  trim is boxed as before. A range past an offset of a spline curve's knots is no longer clamped either, as a spline's
  is not.
- **A torus face's optimal box holds it far from zero** (decision 12602). Over angles more than a turn from zero it
  drifted as the loose boxes did before decision 12601 (0.39 short over u in [1e12, 1e12 + 0.5]); its range is now
  moved into a turn by the same rule, widened by the error that may make. A range given high to low, which gave the
  whole space, is the same patch as low to high.
