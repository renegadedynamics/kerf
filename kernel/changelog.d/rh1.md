- **Fixed: a cut that never ended and couldn't be cancelled** (decision 89402; SolidCore's rig, case 23062). A notch of
  radius 0.05 cut into the rounded rim of a thin ring of radius 500 was still running after 330 s, and went on after
  its cancellation. Against a cylinder, a long narrow face is stepped across its narrow way by the share its long way
  sets (decision 2653): 1.2 million points on each of two lines for a section 0.11 long, most of them nearer each other
  than the confusion, and OCCT removes such points one at a time, moving the rest of the line each time. The removal
  is now one pass that keeps the same points, and every loop of the walking against a quadric checks for cancellation (as now do the proved bounds of pcurves and
  the integration of a volume over a face, which the same cut showed deaf for seconds; and the least gap between a spline's knots, read for every volume
  measured, no longer copies the knots at each one):
  the cut ends (14 s on a copy of the case; 95 s on the rig's own, whose input is looser: the price of walking every
  point, see decision 89401), with the right volume, and a cancelled cut ends within a fraction of a second. No result
  changes: the walking and the points it keeps are what they were, and only the time is different. (A step for each
  parameter, which would spare the points, was tried and withdrawn: decision 89401. It made cuts of ordinary long
  parts with curved tops loose or wrong.)
- **Fixed: a boss lost in silence where two rounds touch** (decision 89403; SolidCore's rig, repro S1). A pocket's floor
  loop and the foot of a boss on that floor, rounded together where the two rounds touch at one point, came back valid
  with the boss gone and 242 of volume less. The face builder took a hole for outside its face because the middle of the
  hole's edge was on the face's boundary; a point on the boundary now decides nothing and other points are asked. That
  fillet is now refused (`fillet.failed`); a thousandth apart it builds, as before. This is in the face builder all
  Booleans use, and it changes a result only where a hole's edge has its middle on the boundary of the face it lies in:
  no case of the Boolean, intersection, fillet, chamfer or feature corpora does.
- **Changed: a fillet's result is held to the way its edges can move the volume** (decision 89404). A round on a concave
  edge only adds material, on a convex edge only takes it; a result that lost volume under edges that can only add, or
  gained under edges that can only take, by more than 1e-4 of the part, is refused `kerf.invalid-result` ("can only add
  to it"). Before, one loose bound served both ways and a lost boss passed it. A chamfer is held the same way only on
  edges between two planes: between curved faces its flat cut can rightly take material on a concave edge, and there
  the bound is the one it was.
