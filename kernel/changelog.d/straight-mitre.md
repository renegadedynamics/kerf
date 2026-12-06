- **Changed, a behaviour change: a mitred offset of a curved face is the straight mitre** (decision 5001, the owner's decision
  9). `Offset`, `ThickSolid`, `Hollow` and `Thicken` with `JoinKind.Intersection` carry each face on along its tangent past
  its edge until it meets its neighbour's offset, as flat faces are mitred; OCCT carried it on round its own curve. **Results
  change:** every mitred offset or thick solid of a curved face whose offset is carried on past an edge where it parts from
  its neighbour moves, by up to a few parts in a thousand: the revolved ogive (0, 10), (6, 6), (10, 0) offset +1 is
  2221.4875532 (was 2221.1773625), a hemisphere of radius 10 on its flat +1 is 3167.7725924 (was 3166.7253948: the band
  below its equator is now a straight cylinder), a quarter cylinder `Cylinder(10, 10, π/2)` +1 is 1416.3981333 (was
  1416.0340447). Round joins are unchanged. A face tangent to its neighbours (a fillet) keeps its own surface.
- **New: `offset.mitre-not-straight` (`OffsetOperations.MitreNotStraight`)** (decision 5003). A mitred offset whose straight
  mitre can't be built exactly is refused before anything is made, naming the face and the edge: a face curved across an edge
  that isn't one of its own lines (a sphere cut by an oblique plane, a freeform face cut by a Boolean, a skewed spline's
  side), or a surface of revolution carried on towards its axis (a sphere zone above its equator, which built OCCT's curved
  mitre before). Round joins build them. **Breaking for callers that mitred such shapes:** use round joins.
- **Fixed: a pointed face whose point is a hair off its axis** (a meridian starting 1e-9 or 1e-8 from the axis, closed by
  tolerance) offset with mitred joins ran for minutes and said nothing; it is now refused at once (`offset.cone-apex`), as
  its offset isn't whole at the point (decision 5002). Cancel now reaches the curve and surface intersection's long loops.
- **Fixed: the bend rule reads each knot span of a spline** (decision 5004): a dimple between the 64 points it read, a turn
  one way and back tighter than the offset, was let through and built wrong, silently; it is now found, and the offset
  refused (`offset.cone-apex`).
- **Fixed: a cone whose reference radius is at its apex** (`Solid.Cone(0, r, h)`, tip down) is offset, hollowed and
  thickened as the upright cone is, exactly, where it failed (`result.invalid`) with mitred joins either way and inwards with
  round joins (decision 5005). **Results change:** those calls now succeed.
- **Fixed: two faults became coded failures** (decision 5005): a cone made by revolving a line thickened either way with
  mitred joins, and a lemon (a face of revolution with two points) eroded or offset, failed with `engine.fault` (a null
  reference, an invalid cast); they now fail as `result.invalid`, carrying what was made.
