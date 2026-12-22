### Fixed: a loft whose legs overlap along its seam built; the crossing check costs less (lane SFO)

- **Fixed: a loft or a sweep crossing itself along the seam of a closed face could build valid**
  (`construction.loft-folds`, `construction.sweep-folds`; decision 99901): a loft through circles along a hairpin has its
  seam along the line where its two legs touch, and legs overlapping by 4e-5 of the size (1.5e-4 at 1e3 times the size)
  built. The crossing check took the heights of one part of a face above another within stretches of the face that
  stopped at its seam; they now go on across it. The hairpin is refused wherever its legs overlap by more than the
  tolerance, at 1e-3 to 1e3 times the size and up to 1e6 from the origin, with its seam on the line of contact or turned
  off it; its clear neighbours build.
- **Faster: the crossing check on a thin section's sweep** (decision 99902): the finer triangles that confirm a
  crossing are made once a cell and tested only where their boxes touch, and the pair loop tests boxes first. The same
  pairs are tried in the same order, and every verdict is unchanged. On a sweep of a thin section along a closed
  spline the check now makes the sweep about 1.3 times as long as before lane SCX's check (1.9 times before this; by
  section 1.1 to 1.7 times, the triangle most).
