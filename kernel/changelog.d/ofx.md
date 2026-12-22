- **Fixed: OCCT's CHE900 part is hollowed wherever it is and whatever its size** (decision 99601). The round join's 3D
  offset made a vertex of a point found on a stretch where two section edges are one curve fitted twice, by the noise of
  their fits; the vertex left two faces untrimmed and the offset was lost. The part hollowed by 5 mm built at its own
  place and was refused moved by 0.1 mm at a hundred times the size; it now builds at thirty sizes and places (a
  ten-thousandth to a hundred thousand times its size; as it is, moved 0.1, moved ten sizes). Shown for that part, and
  for three simple ones that never depended on their place (an L prism, a box with a boss, two cones at a waist); other
  parts with round joins weren't run at other places. Of the points found on a stretch two edges run together on, only
  those that mark something now make a vertex: none where the two are one curve joined at an end or only touch along
  it, one where they cross, however long they run together first, and the point by a parting or by an edge's end
  otherwise. Read from the edges' own tolerances, not the tolerance asked. On the round join's path only. A known difference from OCCT, which still turns on the noise.
- **Changed: the scaled retry of a failed offset runs at every size** (decision 99602; `offset.scaled`). A part of any
  size whose `Offset`, `ThickSolid` or `Hollow` failed for a reason of accuracy is made again on a copy scaled by a power
  of two to between 400 and 800 mm across (it was 100 to 200 for small parts), large parts scaled down as small ones were scaled up, and scaled back. A
  66 km copy of the CHE900 part, not valid before, is hollowed. Only after a failure, and only where the failure isn't
  known for a refusal of principle (one the engine reports as `offset.failed`, as a sphere of 50 moved in by 60 is, gets
  the retry too); a failure at an ordinary size costs one more run: measured on five refused hollows, the whole call takes 2.0 to 2.25
  times its first run (a letter of 8, 84 and 840 mm, 5 to 7 s a run; a shaft with a flat at 22 and 2200 mm, 20 ms).
- **Changed: a thick solid's failure says which offset faces were left without a boundary** (decision 99603): how many,
  whether faces' offsets or round joins, and where the first is; value `faces-without-loops`, on `offset.failed` (an
  input given back, or an offset the engine made nothing of) and on `offset.shell-open`.
- **Removed: the retries of a thick solid with closer pipes** (decision 99604, withdrawing 98502). With the cause cured
  they change no result of the offset corpus or of the CHE900 part at thirty sizes and places.
