- **Fixed: a cut that never ended and couldn't be cancelled** (decisions 89401, 89402; SolidCore's rig, case 23062). A
  notch of radius 0.05 cut into the rounded rim of a thin ring of radius 500 was still running after 330 s, and went
  on after its cancellation. Against a cylinder, a long narrow face was stepped across its narrow way by the share its
  long way set: 1.2 million points on a section 0.11 long, then removed one at a time. Each parameter now takes its own
  share, the removal is one pass, and every loop of the walking against a quadric checks for cancellation: the cut takes
  about 5 s, with the right volume, and a cancelled cut ends within about 0.2 s (measured on lines of 12 million points).
  Results don't change; sections of cylinders with long narrow spline faces carry fewer points.
