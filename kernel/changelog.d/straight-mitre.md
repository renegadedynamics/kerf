- **Changed, a behaviour change: a mitred offset of a curved face is the straight mitre** (decision 5301, the owner's decision
  9). `Offset`, `ThickSolid`, `Hollow` and `Thicken` with `JoinKind.Intersection` carry each face on along its tangent past
  its edge until it meets its neighbour's offset, as flat faces are mitred; OCCT carried it on round its own curve. **Results
  change:** every mitred offset or thick solid of a curved face whose offset is carried on past an edge where it parts from
  its neighbour moves, by up to a few parts in a thousand: the revolved ogive (0, 10), (6, 6), (10, 0) offset +1 is
  2221.4875532 (was 2221.1773625), a hemisphere of radius 10 on its flat +1 is 3167.7725924 (was 3166.7253948: the band
  below its equator is now a straight cylinder), a quarter cylinder `Cylinder(10, 10, π/2)` +1 is 1416.3981333 (was
  1416.0340447). A face tangent to its neighbours (a fillet) keeps its own surface. Round joins build as before, but for a
  pointed face a hair off its axis (below), which they built wrong and is now refused.
- **New: `offset.mitre-not-straight` (`OffsetOperations.MitreNotStraight`)** (decision 5303). A mitred offset whose straight
  mitre can't be built exactly is refused before anything is made, naming the face and the edge: a face curved across an edge
  that isn't one of its own lines (a sphere cut by an oblique plane, a freeform face cut by a Boolean, a skewed spline's
  side), or an analytic sphere or torus carried on towards its axis (a sphere zone above its equator, a domed button:
  OCCT's curved mitre before, 9187.3413152 for the straight 9188.3985857 for a dome r 15 +1). A surface of revolution of a
  spline meridian carried on towards its axis is built, exactly (OCCT's continuation of a spline was already straight there,
  and the base exact: a spline ring +0.3 3425.6024771). Round joins build them. **Breaking for callers that mitred such shapes:** use round joins.
- **Fixed: a pointed face whose point is a hair off its axis** (a meridian starting 1e-9 or 1e-8 from the axis, closed by
  tolerance): offset with mitred joins it ran for minutes and said nothing, and with round joins it was built wrong,
  silently (+0.3: 1512.2828140 for 1511.9933346; +1: 2167.7989504 for 2166.1862450); with either join it is now refused at
  once (`offset.cone-apex`), as its offset isn't whole at the point (decision 5302). Cancel now reaches the curve and surface
  intersection's long loops.
- **Fixed: the bend rule reads each knot span of a spline** (decision 5304): a dimple between the 64 points it read, a turn
  one way and back tighter than the offset, was let through and built wrong, silently; it is now found, and the offset
  refused (`offset.cone-apex`).
- **Fixed: a cone whose reference radius is at its apex** (`Solid.Cone(0, r, h)`, tip down) is offset, hollowed and
  thickened as the upright cone is, exactly, where it failed (`result.invalid`) with mitred joins either way and inwards with
  round joins (decision 5305). **Results change:** those calls now succeed.
- **No longer faults: two cases became coded failures** (decision 5305): a cone made by revolving a line thickened either
  way with mitred joins, and a lemon (a face of revolution with two points) eroded or offset, failed with `engine.fault` (a null
  reference, an invalid cast); they now fail as `result.invalid`, carrying what was made.
- **Fixed: a mitred offset of a face whose curve has a C1 knot** (a degree-2 spline, or a degree-3 one with a double knot:
  a sketch's spline, or arcs and lines made one curve) came out wrong, silently, by up to a few parts in a thousand where the
  face is carried on straight (a prism of such a spline +1: 1370.6458574 for 1366.0332862); it is now exact, and a face
  carried on straight is built exactly, or within the offset's tolerance with the warning `geometry.conversion-inexact`
  where it has no exact form, or refused (`offset.mitre-not-straight`), never on an approximation past its tolerance
  unsaid (decision 5306). Revolved spline profiles, whole turns and sectors, mitred outwards, which came out wrong by up
  to 1e-4 on the base (OCCT's mitre) or by 5e-5 or failed on the branch before, are exact.
- **Fixed: thick solids and hollow solids with an opening** carried a wall that must reach the opening past its edge round
  its own curve with mitred joins, silently (a sphere from its pole to 60° hollowed −1 through its top: 2505.0673948 for the
  straight 2502.3466957); such a wall is now carried on straight or refused (`offset.mitre-not-straight`), and one whose
  offset reaches past the opening is built, exact (the same sphere thickened +1: 2775.1839254, its outer face still a
  sphere) where it was refused (decision 5307).
- **Fixed: Cancel reaches the checks after an offset**, and a mitred offset of a loft to a point that ran without end in its
  crossing check is refused at once (decision 5308).
- **Changed: an analytic face carried on straight is a B-spline** (decision 5301): a cylinder, cone, sphere or torus face of
  a mitred offset curved across an edge where it parts from its neighbour comes back as a B-spline (a sector) or a surface
  of revolution (a whole turn), as one face holds both the surface and its straight continuation; within the face's old
  bounds it is the analytic surface to 1e-12. A face that needs no continuation (a cup's wall, a sphere cut by an opening it
  reaches past, a fillet) keeps its type.
