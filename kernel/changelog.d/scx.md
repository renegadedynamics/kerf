### Fixed: self-crossing lofts built far from the origin, at large sizes, through many sections and across strands (lane SCX)

- **Fixed: a loft or a sweep crossing itself could build valid, depending on its size and place**
  (`construction.loft-folds`, `construction.sweep-folds`; decision 99401): a loft through 33 circles along a helix
  reaching its next coil by 2e-3 to 2.5e-2 was refused at the origin and built 1e6 from it, and at 1e3 times the size;
  through 65 circles (smooth and ruled), and two strands crossing by 1e-3 of their tubes, it built. The crossing check now
  samples a face by its shape rather than its knots, finds its feet within the rounding of the coordinates, tests the
  cells along a face's seam, and asks cells whose triangles come within their distance from the surface of each other
  whether the surfaces cross, by the least height of one above the other. The lofts and sweeps tried (along helices,
  through many sections, strands crossing, a thin section along a closed spline) are refused at 1e-3 to 1e3 times the
  size and up to 1e6 from the origin, along an axis and diagonally; their clear neighbours build. The check costs
  about 1.6 times as much on a sweep of a thin section along a closed spline (497 to 791 ms on average).
- **Known:** a loft through circles along a hairpin whose legs run side by side can still build at 1e3 times the size
  where its legs overlap by about 1e-4 of the size, as before.
