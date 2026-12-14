- **A loft no longer crashes on a centerline that stops or on knots a few ulps apart** (decisions 90301 to 90303). A
  centerline whose poles coincide (it stops) threw "vector has zero norm"; it is now refused as a corner
  (`modeling.loft-centerline-corner`, with its angle) where it leaves the stop in another direction, and as a stop
  (`modeling.loft-centerline-ambiguous`) where it goes on the same way. A high-degree centerline with knots a few ulps
  apart threw from the curvature bound; it now builds. Any other exception from inside a loft or surface loft is a failed
  result, `kerf.engine-fault`, not a crash; misuse still throws.
- **A rail's or section's arc length is inverted to 1e-9 of its length, or the loft fails loudly** (decision 90304). On a
  degree-1 rail whose speed jumps inside one of its table's cells the inversion could miss by 0.05 mm with no error.
