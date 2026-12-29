### Fixed: a hollow with edges off its faces came out valid and wrong

- **`Hollow`, `ThickSolid` and `Offset` refuse a result with an edge that really lies off a face it bounds**, though the edge's own tolerance hides it
  (`kerf.invalid-result`, with the values `gap` and `tolerance`; decision 89901). The public `OffsetVolumes.Check` and `CheckFaces` ask the same, for what a
  repair makes of an offset. Two
  bosses of radius 10, 15 apart on a block, hollowed by 4.9 with mitred joins and the bottom open, came back from the repair as 148136.25 where
  141290.22 is right. 0.13.1 refused it. An edge with a large tolerance that does lie on its faces is still only warned of.
