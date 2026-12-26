### Fixed: `OffsetFaces` changed parts the move doesn't reach, and refused many it could make (lane OFB)

- **Fixed: moving a face could change another part of the solid without a word** (issue 231; kernel decision 86601): two bores that
  cross off centre lost the edge between them when a post elsewhere was moved. What the move doesn't reach is now left as it was.
- **Fixed: a flat face with a dimple or a dome in it** no longer carries the round face on straight past its middle, nor
  does one with an O-ring's groove. Where a round face would still be carried on straight, the move is refused.
- **Fixed: the underside of a box couldn't be moved once three or four of its top edges were rounded** (issue 240).
- **More moves are made:** faces of a block with a boss or notch over its edge, of a solid with a shut cavity, of a D-shaped bar, and of a block
  with a thread in its bore.
- **A flat face can be moved exactly level with the next that looks the same way,** and becomes one with it (kernel decision 86602).
- **Figures:** of 6,361 random moves held to the same part drawn afresh, 3,705 are now right where 1,712 were, and 2,538 are refused where
  4,582 were. On 3,216 more, on parts mirrored, scaled, or with tori and round grooves, 1,459 are right where 510 were. 32 of them all were
  wrong with no warning, and none is now. No move that was right is lost; those took a third as long or less.
