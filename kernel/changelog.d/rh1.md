- **Fixed: a cut that never ended and couldn't be cancelled** (decisions 89401, 89402; SolidCore's rig, case 23062). A
  notch of radius 0.05 cut into the rounded rim of a thin ring of radius 500 was still running after 330 s, and went
  on after its cancellation. Against a cylinder, a long narrow face was stepped across its narrow way by the share its
  long way set: 1.2 million points on a section 0.11 long, then removed one at a time. Each parameter now takes its own
  share, the removal is one pass, and every loop of the walking against a quadric checks for cancellation: the cut takes
  about 5 s, with the right volume, and a cancelled cut ends within about 0.2 s (measured on lines of 12 million points).
  Results don't change; sections of cylinders with long narrow spline faces carry fewer points.
- **Fixed: a boss lost in silence where two rounds touch** (decision 89403; SolidCore's rig, repro S1). A pocket's floor
  loop and the foot of a boss on that floor, rounded together where the two rounds touch at one point, came back valid
  with the boss gone and 242 of volume less. The face builder took a hole for outside its face because the middle of the
  hole's edge was on the face's boundary; a point on the boundary now decides nothing and other points are asked. That
  fillet is now refused (`fillet.failed`); a thousandth apart it builds, as before. This is in the face builder all
  Booleans use: no result of the Boolean, intersection, fillet or chamfer corpora changed.
- **Changed: a fillet's or chamfer's result is held to the way its edges can move the volume** (decision 89404). Rounds
  and chamfers on concave edges only add material, on convex edges only take it; a result that lost volume under edges
  that can only add, or gained under edges that can only take, by more than 1e-4 of the part, is refused
  `kerf.invalid-result` ("can only add to it"). Before, one loose bound served both ways and a lost boss passed it.
