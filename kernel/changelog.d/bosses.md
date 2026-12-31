### Fixed: a hollow with edges off its faces came out valid and wrong

- **`Hollow`, `ThickSolid` and `Offset` refuse a result with an edge that really lies off a face it bounds**, though the edge's own tolerance hides it
  (`kerf.invalid-result`, with the values `gap` and `tolerance`; decision 189901). The public `OffsetVolumes.Check` and `CheckFaces` ask the same, for what a
  repair makes of an offset, and the new `OffsetVolumes.CheckEdges(input, distance, result, operationName)` asks only that. Two
  bosses of radius 10, 15 apart on a block, hollowed by 4.9 with mitred joins and the bottom open, came back from the repair as 148136.25 where
  141290.22 is right. 0.13.1 refused it. An edge with a large tolerance that does lie on its faces is still only warned of.
- **An offset with no join at a sharp corner where a face meets itself is refused too**, with the corner's place and what to do: draw the closed curve as
  two edges that meet at the corner. A prism on a closed B-spline with a corner of 90 degrees at its seam, offset by 0.3, came back as 60.2212 where 60.3085
  is right, in 0.13.1 as well; its side face alone by 0.3 or -0.3 likewise (decision 189901).
