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
- **The misses this left are fixed by lane LEC** (decision 99901; kernel decision 82401, placeholder): a ruled loft whose legs
  overlap at the circles between its faces, a smooth loft whose parts touch along a corner of its section or at its
  end ring, and one that closes in a sharp crease and crosses itself beside it, which all built valid after this fix,
  are now refused. What still builds is listed there: a flat end pressed onto a flat side, and the tip of a loft to a
  point pushed into its own side.
- **Faster: the crossing check on a thin section's sweep** (decision 99902): the finer triangles that confirm a
  crossing are made once a cell and tested only where their boxes touch, and the pair loop tests boxes first. The same
  pairs are tried in the same order, and every verdict is unchanged. On sweeps of thin sections along a closed
  spline the check now makes a sweep a median 1.28 times as long as before lane SCX's check (1.85 times before this; by
  section a median of 1.1 to 1.7, the triangle most; the worst single sweep 3.2 times by the median of its
  readings, which reach 5.5).
