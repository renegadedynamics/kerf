### Fixed: shells, offsets and hollows

- **A shell the kernel made as its input, inside out, or many times too thick or too thin is right, or refused** (kernel
  decisions 98501, 95801, 96401). Seven ellipses lofted to square ends, hollowed outwards by 0.3 with the top open, came
  back as a valid solid of 7891 where the wall is 849.6; a plate 10 by 10 by 1 hollowed outwards by 1 passed with a wall
  half as thick as asked, with only the warning `offset.unverified`.
- **OCCT's CHE900 part is hollowed wherever it is and whatever its size** (kernel decision 99601): it was refused moved by
  0.1 mm at a hundred times the size. Shown for that part at thirty sizes and places.
- **A failed shell or offset is made again on a scaled copy** (kernel decisions 99201, 99602): 400 to 800 across, a small
  part scaled up and a large one down by a power of two, then scaled back and checked at its own size; the info
  `offset.scaled` says so. A box 1e-3 mm across hollowed by a tenth of its side failed, and now builds. Every shell that
  builds at its own size is unchanged.
- **`Hollow`, and `Offset` with openings, of a solid whose side is one closed B-spline face with a seam** (from files,
  mostly) failed "The thick solid isn't valid: Intersecting wires", and now shells as the same shape cut in two does
  (kernel decision 95501).
- **Known fault, not new, and silent: walls that don't fit a gap can pass through each other, or through themselves.** An
  example: a pocket 1.5 below the top of a box, hollowed or thickened by 1 on both sides of that gap. Check that every gap
  and inside radius is wider than the walls that grow into it.
