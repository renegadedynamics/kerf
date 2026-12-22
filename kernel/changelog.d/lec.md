### Fixed: lofts overlapping themselves at an edge, a corner or a crease built valid (lane LEC)

- **Fixed: a loft whose parts press into each other along an edge could build valid, without a word**
  (`construction.loft-folds`; decision 82401). These were the known misses listed under lane SFO: a smooth loft whose
  sections have a corner at their seam pointing at another part of the loft (valid at overlaps up to 2.9e-2 of its
  size), a ruled loft whose legs touch at the circles between its faces (up to 2.9e-3), a loft that closes in a sharp
  crease and crosses itself right beside it, and a loft whose end ring presses into another turn of it. A checked loft
  is now also tested along every edge between its faces and every seam: the edge against the other parts of the result
  near it, and the two sheets either side of a crease against each other. Each of the four is refused at every overlap
  tried above the tolerance, at the size and a thousand times it, and says which: "passes into another part of itself
  at an edge" or "passes through itself beside the edge it closes at", with what to do about it.
- **Results change: some lofts that built are refused.** Of 8,000 random lofts closing in a crease 33 more are refused
  (each crosses itself beside the crease, by 3.6e-7 to 4.5e-4 of its size on slices across it); of 560 with cornered
  sections 24 more (22 measured overlapping, one crossing beside its seam, one folded at its end ring). No loft of 600
  with sections that come close to themselves at a notch, a slit or a thin wall changed, and none of 400 round ones but
  the three with contact.
- **Cost:** a checked loft takes 1.04 to 1.38 times as long (round sections 1.04 to 1.09; sections with corners and
  ruled lofts 1.13 to 1.38); the lofts of the kinds fixed, up to 1.6 times. A ruled loft of 40 edges and 80 sections takes about 1.6 times as long and
  allocates as much as before.
- **Known misses, not new** (decision 82401): two kinds of contact can still build valid, without a word. A flat end of
  a loft pressed onto a flat side of the same loft builds up to 1.0e-3 deep on a loft 16 long (it built up to 3.2e-3
  before), and near that depth the verdict can change with where the loft is placed. A loft to a point can push its tip
  into its own side by up to 1.8e-3 at size 16.5, as before. Leave such ends more room than that.
- **The advice beside a crease** says to open the angle or use fewer sections: more sections make such a crossing
  worse. The same message covers a side that overshoots an end section and a section that crosses itself.
- **Not covered:** sweeps (`construction.sweep-folds`) are checked as before.
