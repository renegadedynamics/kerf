- **Fixed: a distance to an edge on a closed (periodic) B-spline is no longer too long where the edge starts elsewhere than
  the spline does** (decisions 83101 and 83102). Where such an edge's range ran past the spline's last knot, or lay in
  another period, `Distance` could be silently too long: mostly for splines of degree 1, by up to the size of the curve, and
  now and then at the others. STEP files can hold such edges. `ProjectPointOnCurve`, in space and in the plane, had it too.
  A distance from such an edge to another edge or a face no longer warns `measurement.distance-unproven` without cause.
- **Fixed: the end point of a 2D periodic B-spline over a range that ends a whole number of periods up** (decision 83103)
  was far off the curve in the adaptor that searches along the curve use.
