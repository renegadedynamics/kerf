### Fixed: `OffsetFaces` changed parts the move doesn't reach, and refused many it could make (lane OFB)

- **Fixed: `OffsetFaces` could lose the edge where two bores cross off centre, though neither was moved** (issue 231, decision
  86601). The solid was valid, its volume wrong (13.1947 too small in the issue's example) and nothing was said. The faces moved, and
  the edges and corners on them, are now moved in place, and all else in the solid is left as it was.
- **Fixed: a flat face with a ball's dimple or dome in it, or with a bore broken out of it, moved past the round's middle** carried the round
  face on straight. It now runs on round, as does a groove's: an O-ring's groove in a plate, its top moved 1, was 7.63 too small. Where a
  round face would still be carried on straight, the move is refused.
- **Fixed: the underside of a box couldn't be moved once three or four of its top edges were rounded** (issue 240).
- **Fixed: a ring, cylinder, cone or ball cut through its seam** mostly couldn't have a face moved, and some moves came out wrong with no
  warning. Nearly all are now right.
- **Many moves that were refused are made:** any face of a block with a boss or notch over its edge, of a solid with a shut cavity, or of a D-shaped
  bar, and a block's outside with a thread in its bore.
- **A flat face moved exactly level with the next that looks the same way becomes one with it** (decision 86602): a step brought
  up to the next, a pocket's floor to the top, a boss's top down to the plate. It was refused.
- **Refusals say where the move stopped,** naming the faces at the edge or corner, and why each way of making it failed.
- **Whether a moved face meets another is settled faster** where one is a torus, or a slanting bore is inside a round wall (decision
  86604): often in under a second where it took 4 to 20, and with no warning that it couldn't be told.
- **Results change:** a moved edge or corner is *modified* in the history, where it was *generated*. Faces that aren't reached are the input's
  own shapes. An edge between two curved surfaces may be a different spline of the same curve.
- **Figures:** of 6,361 random moves held to the same part drawn afresh, 3,706 are now right where 1,712 were, and 2,537 are refused where
  4,582 were. On 3,216 more, on parts mirrored, scaled, or with tori and round grooves, 1,471 are right where 510 were. 32 of them all were
  wrong with no warning, and none is now. No move that was right is lost; those took a third as long or less.
- **Known misses:** two in three of the random moves on parts with tori are still refused (19 in 20 before), as are a wall of a stepped bore or shaft
  moved level with the next, some free-form sides and some roofs with a valley. `Fillet` can round a foot wrongly beside a smaller round that overlaps
  it, with no warning (decision 86603).
