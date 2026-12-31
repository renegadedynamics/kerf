### Fixed: a hollow of two overlapping bosses came out valid and wrong

- **`Hollow` and `Offset` refuse a result with an edge that really lies off a face it bounds**, and say how far and where (`kerf.invalid-result`;
  kernel decision 189901). Two bosses of radius 10, 15 apart on a block, hollowed by 4.9 with `JoinKind.Intersection` and the bottom open, gave
  148,136.25 where 141,290.22 is right, with only the warning `kerf.tolerance-grown`. 0.13.1 refused it.
- **Results change: an offset of a solid or sheet with a sharp corner where a face meets itself, at a closed curve's seam, is refused where no join was made
  there**; 0.13.1 gave a solid without the join. The error says where the corner is. Draw the closed curve as two edges that meet at the corner.
