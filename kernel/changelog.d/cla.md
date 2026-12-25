### Fixed: a part of a sphere read from STEP as the rest of the sphere (lane CLA)

- **Fixed: a face on a sphere whose boundary passes both poles could be read from a STEP file as the rest of the
  sphere**, valid and with no diagnostic (decision 78001). It happened where the boundary doesn't run along the sphere's
  own seam twice and has several edges between the poles. Three files of OCCT's corpus had it: a hollow half ball of
  volume 23,631 was read as 881,147, and points well outside it classified as inside. Of 356 STEP files compared
  before and after with `Step.Read`, only those three read differently; read into a document, `trj4_s1-ai-214.stp` now
  has its 8 solids where it had 10. Read a STEP file again if a part made of spheres came in too large.
### Fixed: points that classified on the wrong side of a solid (lane CLA)

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, where the line that decides it
  missed a crossing on a surface of revolution (decision 78002), crossed inside the tolerance of a loose edge or
  vertex (decision 78003), or crossed an edge just behind the point (decision 78004). `Distance` gave the wrong side at such a point, and Booleans were refused, or gave a wrong
  result, on five parts of OCCT's corpus. Crossings with surfaces of revolution and extrusion are now proved along the
  swept curve, for every line and any distance from the origin (decision 78005). A point beside a very loose edge may now be undecided, `measurement.classification-unknown`, where it was
  answered before: 2 of 868,000 tried.
