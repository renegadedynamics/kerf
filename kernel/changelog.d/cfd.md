- **Fixed: distances to a face with a corner line inside it, or to an edge with a corner inside it, could be silently
  too long** (decision 83601). It concerned faces extruded or turned from one spline with corners, B-spline faces with a
  knot as deep as their degree, and spline edges with corners, against points, edges and faces. About 5% of the points
  and 13% of the edges and faces tried on such shapes were too long, by up to 1.3 on shapes about 100 across, and stated
  as proved. Shapes without such corners give the same distances as before, to the bit. `ClassifyPoint` on a face that
  isn't part of a solid uses the same search: within the tolerance of such a corner it could say `Out` for `On`, and no
  longer does.
