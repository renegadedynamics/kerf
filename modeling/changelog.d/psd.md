- **Fixed: distances to an edge on a closed (periodic) spline that starts elsewhere than the spline does** (the kernel's
  decisions 83101 to 83103). `DistanceTo` could be silently too long, mostly for closed polylines held as splines, as some
  STEP files have them. A distance from such an edge to another edge or a face no longer raises
  `measurement.distance-unproven` without cause.
