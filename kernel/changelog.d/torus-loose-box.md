- **The loose boxes of tori, spheres past a pole and cones ending by their apex hold their surfaces** (decision 12601).
  A torus's loose box (`BoundingBox()` of a torus face or a shape holding one, and of an offset of a torus) took the
  tube's cross-section at its eight 45° points, on the circle, so it fell short of a tilted torus: 0.185 at radii 10 and
  3 tilted π/8 (0.212 the worst over twenty frames), 0.22 for a horn torus, and up to 2.0 for a spindle torus (major radius below the minor), which it
  bounded as if its axis were the world's z. It now encloses the tube's arc by a polygon circumscribed about it, cut to
  the arc's own box, and sweeps each corner round the axis as before, so it holds every torus, ring, horn or spindle,
  over any range. A sphere's box over a range of v past a pole read the parallel there the wrong way (0.15 short at
  radius 5); it is now the sphere the range covers, for every caller, an offset sphere's face's too. A cone's end
  circle within 1e-7 of its apex was taken for its centre (8.9e-8 short); it is now boxed as an arc. **What a caller
  sees:** a tilted or spindle torus face's loose box is larger, as far as it was short; an axis-aligned torus face's is
  unchanged where its range of v is whole, and otherwise tighter (OCCT also took eighths of the tube outside the range,
  the one past its end among them); a sphere face whose pcurves run past a pole has a loose box no larger than the sphere it
  covers, where it was the whole sphere's. The offset size check (decision 12101), which takes these boxes as
  enclosures, can no longer pass a tilted torus face that reaches past its limit, and a face's optimal box leaves out
  a torus's pcurve images, and a sphere's past its pole, wherever their proved bound shows they can't enlarge it.
  An arc's or an analytic patch's loose box over angles more than a turn from zero (circles, ellipses, cylinders, cones,
  spheres and tori, in 3D and 2D) reduced them by the double 2π and fell short there: a torus over u in
  [1e12, 1e12 + 0.5] by 1.9e-4, a 2D circle's arc by 0.051. Such a range is now moved exactly to within half a turn of
  zero and widened by the error that can make; boxes over angles within a turn of zero are unchanged. A face flagged a
  natural restriction is taken for its surface's whole range only where every edge has a pcurve proved within its
  bounds.
  **Figures that move:** meshes of tilted tori, and of shapes holding them, at a relative deflection (BRepMesh takes
  each edge's deflection from a box about it: MODERN_Sink_1_opened's by up to 3.2e-10 relative), and at an absolute
  one wherever a caller derives it from the loose box; OCCT's
  test bugs/step/bug32239, whose loose box is now 0.077 tighter in x and 0.054 looser in y than OCCT's, both holding
  the shape; edge/face intersections near tori report a different least distance where they find no common part,
  and B-spline edges on planes bounded by arcs past a turn cross them up to 4.2e-7 further along. No Boolean result
  in the corpus or the tests changed its verdict.
