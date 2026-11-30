- **A face's box holds the face across the seam of a periodic B-spline surface** (decision 12401; the owner's "wrong must
  be loud"). A face whose range crosses the seam (u from −0.5 to 0.5 on a surface periodic over [0, 8], kept as
  [7.5, 8.5]) or lies past the stored period was bounded by a grid of samples, which the surface bulges past: a
  rational one's box fell 0.015 short of a face 5 across. Such a range is now bounded by the hull of the poles acting
  over it, read by whole periods. The loose box feeds the distance between shapes' pruning, the Booleans and the offset
  size check, so each could have missed what lay outside it. **What a caller sees:** `BoundingBox()` of such a face
  holds it; boxes inside the period are unchanged.
- **A face on part of a Bézier surface is bounded by the hull of that part's own poles** (decision 12402), where it was
  a grid of samples that could miss the surface's extreme between them. Its box can be a little larger than before,
  and now holds it.
- **The offset size check refines a face across the seam of a periodic B-spline surface** (decision 12404), from the
  two parts of its range either side of the seam, where it kept the loose box and could refuse a right result.
- **The optimal box of a face on an offset of a ruled B-spline or Bézier surface is no longer the box of its edges**
  (decision 12405): the offset bulges past them (by 0.17 in one case). It is bounded as other curved faces are.
- **Known gaps:** a trimmed curved face's optimal box (`BoundingBox(optimal: true)`) can still fall short of the face
  where it is cut back to the box of the face's edges (decision 12403), and an optimal box's numerical search can fall
  short at extreme weights (decision 12406). Both are OCCT's behaviour, kept until unit K-40b makes the optimal box
  enclosing and tight.
- **A periodic B-spline's box over a range too many periods from its stored one to move exactly is the hull of every
  pole** (decision 12401): it holds the surface, where moving the range could round its way to the wrong poles. A
  range inside the stored period is read there, however large its parameters.
