- **A loft no longer crashes on a centerline that stops or on knots a few ulps apart** (decisions 90501 to 90503). A
  centerline whose poles coincide (it stops) threw "vector has zero norm"; it is now refused as a corner
  (`modeling.loft-centerline-corner`, with its angle) where it leaves the stop in another direction, and as a stop
  (`modeling.loft-centerline-ambiguous`) where it goes on the same way, whether it stops at a knot or between knots. A high-degree centerline with knots a few ulps
  apart threw from the curvature bound; it now builds. Any other exception from inside a loft or surface loft is a failed
  result, `kerf.engine-fault`, not a crash; misuse still throws.
