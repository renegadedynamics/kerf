- **Fixed: a hollow or thick solid no longer builds or fails by where the part is** (decision 99601). The 3D offset took a
  point on a stretch two section edges share for a crossing, by the noise of their fits; the vertex it made left two faces
  untrimmed and the offset was lost. OCCT's CHE900 part hollowed by 5 mm built at its own place and was refused moved by
  0.1 mm at a hundred times the size. Such points are now told from crossings by the geometry, within the offset's
  tolerance. A known difference from OCCT, which still turns on the noise.
- **Changed: the scaled retry of a failed offset runs at every size** (decision 99602; `offset.scaled`). A part of any
  size whose `Offset`, `ThickSolid` or `Hollow` failed for a reason of accuracy is made again on a copy scaled by a power
  of two to between 400 and 800 mm across (it was 100 to 200 for small parts), large parts scaled down as small ones were scaled up, and scaled back. A
  66 km copy of the CHE900 part, not valid before, is hollowed. Only after a failure; a failure at an ordinary size costs
  one more run.
- **Changed: a thick solid's failure says which offset faces were left without a boundary** (decision 99603): how many,
  whether faces' offsets or round joins, and where the first is; value `faces-without-loops`.
- **Removed: the retries of a thick solid with closer pipes** (decision 99604, withdrawing 98502). With the cause cured
  they change no result of the offset corpus or of the CHE900 part at thirty sizes and places.
