### Fixed: a moved side could round edges that weren't rounded

- **`OffsetFaces` on a block with rounded top edges, one side moved, also rounded the two sharp uprights at that side**, with only
  `offset.unverified` said: the round put back ran on down them. It's now refused (decision 195601).
- **`OffsetFaces` on a block notched in one end, its top edges rounded and the top moved, lost one of the end's two rounds**, with nothing said
  (9,463.93 for 9,459.91; 0.13.1 too). It's now refused, as is any move after which a round beside the moved faces doesn't come back (decision 195601).
