- **Fixed: a thick solid that came out as its input is no longer a success** (decisions 98501, 98502). OCCT's 3D offset
  took a thick solid with as many faces as its input for a null offset and reported success, giving the input back: on
  OCCT's CHE900 part (`offset/shape/A1`, a 5 mm wall inwards) it returned the part itself. It is now refused
  (`offset.failed`; Draw's `ERROR. offsetperform operation not done.`) and first made again with the arc join's pipes
  fitted more closely, a decade at a time below the first fit (1e-5, 1e-6, 1e-7 at the default 1e-4), which on that part gives the 5 mm wall (2.12816e6, valid). The public
  `Hollow` and `ThickSolid` already refused that result when checking its volume; now they build it, checked or not.
  Across OCCT's offset corpus 38 thick solids gave their input back this way; the rest stay refused. Other results are
  unchanged: the second attempt runs only where the first gave the input back.
