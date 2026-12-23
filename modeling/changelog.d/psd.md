- **Fixed: distances to an edge on a closed (periodic) spline that starts elsewhere than the spline does** (the kernel's
  decisions 83101 to 83104). `DistanceTo` could be silently too long, mostly for closed polylines held as splines, as some
  STEP files have them. A distance from such an edge to another edge or a face no longer raises
  `measurement.distance-unproven` without cause.
  From a point to such an edge of a few spans, `DistanceTo` takes up to 3.7 times as long (0.12 ms for 0.03 ms), as it is
  now proved like any other edge's.
