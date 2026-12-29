### Fixed: a moved side could round edges that weren't rounded

- **`OffsetFaces` on a block with rounded top edges, one side moved, also rounded the two sharp uprights at that side**, with only
  `offset.unverified` said: the round put back ran on down them. It's now refused (decision 95601).
