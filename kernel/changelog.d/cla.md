### Fixed: points that classified on the wrong side of a solid (lane CLA)

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, where the line that decides it
  missed a crossing on a surface of revolution (decision 3803), crossed inside the tolerance of a loose edge or
  vertex (decision 3804), or crossed an edge just behind the point (decision 3805). `Distance` gave the wrong side at such a point, and Booleans were refused, or gave a wrong
  result, on five parts of OCCT's corpus. Crossings with surfaces of revolution and extrusion are now proved along the
  swept curve, for every line and any distance from the origin (decision 3806). A point beside a very loose edge may now be undecided, `measurement.classification-unknown`, where it was
  answered before: 2 of 868,000 tried.
