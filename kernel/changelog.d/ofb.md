### Fixed: `OffsetFaces` changed parts the move doesn't reach, and refused many it could make (lane OFB)

- **Fixed: `OffsetFaces` could lose the edge where two bores cross off centre, though neither was moved** (issue 231, decision
  86601). The solid was valid, its volume wrong (13.1947 too small in the issue's example) and nothing was said. The faces moved, and
  the edges and corners on them, are now moved in place, and all else in the solid is left as it was.
- **Fixed: a flat face with a ball's dimple or dome in it, or with a bore broken out of it, moved past the round's middle** carried the round
  face on straight. It now runs on round.
- **Many moves that were refused are made:** any face of a block with a boss or notch over its edge, of a solid with a shut cavity, or of a D-shaped
  bar, and a block's outside with a thread in its bore.
- **A flat face moved exactly level with the next that looks the same way becomes one with it** (decision 86602): a step brought
  up to the next, a pocket's floor to the top, a boss's top down to the plate. It was refused.
- **Refusals say where the move stopped,** naming the faces at the edge or corner.
- **Results change:** a moved edge or corner is *modified* in the history, where it was *generated*. Faces that aren't reached are the input's
  own shapes. An edge between two curved surfaces may be a different spline of the same curve.
- **Figures:** of 6,361 random moves held to the same part drawn afresh, 3,698 are now right where 1,712 were, and 2,546 are refused where
  4,582 were. 20 were wrong with no warning and are now right. No move that was right is lost. Those took 0.44 times as long in all.
- **Known misses:** a wall of a stepped bore or shaft moved level with the next, some free-form sides and some roofs with a valley are
  still refused. `Fillet` can round a foot wrongly beside a smaller round that overlaps it, with no warning (decision 86603).
