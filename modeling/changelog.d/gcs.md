### Fixed: an edge's distance to a curved face could be too great (lane GCS)

- **Distances between an edge and a B-spline, Bézier or other curved face are now the least ones** where the kernel's
  curve/surface search used to stop at a further pair (kernel decision 96201): on random cubic curves against bicubic
  patches, 21 of 150 least distances were too great, by up to 2.37, and two curves crossing a patch were reported 0.39
  and 0.16 apart. Booleans gain the same way: an edge that touches a face within tolerance, which the search missed, is
  now found (one more vertex where it splits the edge).
