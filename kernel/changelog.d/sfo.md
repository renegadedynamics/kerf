### Fixed: a loft whose legs overlap along its seam built; the crossing check costs less (lane SFO)

- **Fixed: a loft or a sweep crossing itself along the seam of a closed face could build valid**
  (`construction.loft-folds`, `construction.sweep-folds`; decision 99901): a loft through circles along a hairpin has its
  seam along the line where its two legs touch, and legs overlapping by 4e-5 of the size (1.5e-4 at 1e3 times the size)
  built. The crossing check took the heights of one part of a face above another within stretches of the face that
  stopped at its seam; they now go on across it. They go on only where the
  surface does (its normals either side within 60°), so a loft closing on itself in a sharp crease builds as it did.
  The smooth hairpin loft of round sections is refused at every overlap tried that is more than the tolerance, at 1e-3
  to 1e3 times the size and up to 1e6 from the origin, with its seam on the line of contact or turned off it; its clear
  neighbours build.
- **Known miss, not new: a ruled loft's overlapping legs can still build valid, without a word** (decision 99901):
  the ruled loft through circles along the same hairpin (20 long, its legs 2 apart), the circles turned 37° so that its seam
  is off the line where the legs touch, builds with its legs overlapping by up to a measured 2.9e-3, and is refused at
  9.9e-3; the same in proportion at a thousandth and a thousand times the size. With its seam on that line it is refused
  from the least overlap tried, 6e-6. A smooth loft can miss too where the parts touch along a corner of its section or
  at its end ring: sections with a corner at their seam pointing at the other leg built overlapping by up to 2.9e-2.
  So can one that closes on itself in a sharp crease (120° or more) and crosses itself right beside it.
  Leave parts of such lofts that run beside each other more room than that.
- **Faster: the crossing check on a thin section's sweep** (decision 99902): the finer triangles that confirm a
  crossing are made once a cell and tested only where their boxes touch, and the pair loop tests boxes first. The same
  pairs are tried in the same order, and every verdict is unchanged. On sweeps of thin sections along a closed
  spline the check now makes a sweep a median 1.28 times as long as before lane SCX's check (1.85 times before this; by
  section a median of 1.1 to 1.7, the triangle most; the worst single sweep 3.2 times by the median of its
  readings, which reach 5.5).
