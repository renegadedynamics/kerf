### Fixed: offsets, shells and thick solids

- **A thick solid that came out as its input is no longer a success** (decision 98501). OCCT's 3D offset took a thick
  solid with as many faces as its input for a null offset and gave the input back: on OCCT's CHE900 part it returned the
  part itself, and 38 thick solids of its offset corpus did so. It is refused (`offset.failed`). One made outwards with
  as many faces as its input is no longer inside out (a box's bottom made a wall by +3 was volume -300; it is +300).
- **OCCT's CHE900 part is hollowed wherever it is and whatever its size** (decision 99601). The round join's 3D offset
  made a vertex of a point found, by the noise of their fits, on a stretch where two section edges are one curve fitted
  twice. Shown for that part at thirty sizes and places. A known difference from OCCT, which still turns on the noise.
- **A failed offset is made again on a scaled copy** (decisions 99201, 99602; the info `offset.scaled`, values
  `exponent` and `factor`): where `Offset`, `ThickSolid` or `Hollow` fails for a reason of accuracy, the part is scaled
  by a power of two to between 400 and 800 across, offset, scaled back and checked at its own size. The engine's
  tolerances are absolute, so a small part was worked on far more coarsely than a large one. A failure costs one more
  run: 2.0 to 2.25 times.
- **An offset or shell many times too thick or half as thick as asked is refused** (decisions 95801, 96401;
  `kerf.invalid-result`): the added or removed material is held to the distance times the area of the faces bounding it,
  from above, and from below for round joins and planar faces. A result with faces in no solid of it is refused too. Not
  bounded from below: mitred joins, and results with no planar face. Faces of a wall none of whose points can be tried
  are named in `offset.unverified`.
- **A solid whose side is one closed B-spline face with a seam shells** as the same shape cut in two does (decision
  95501), where its surface doesn't read closed: it failed with "The thick solid isn't valid: Intersecting wires".
- **A thick solid's failure says which offset faces were left without a boundary** (decision 99603): how many, whether
  faces' offsets or round joins, and where the first is; value `faces-without-loops`.
- **The arc join's pipes are fitted to the offset's tolerance where it is tighter than OCCT's 1e-4** (decision 97811).
- **Known fault, not new, and silent: walls that don't fit a gap can pass through each other, or through themselves.** An
  example: a pocket 1.5 below the top of a box, hollowed by 1 on both sides of that gap.
- **Known fault, not new, and silent:** offsetting a sweep whose path comes to rest in its middle can leave edges further
  from their faces than their tolerance says (0.1 off at a distance of 0.05).
