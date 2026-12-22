- **Fixed: a distance to a face no longer takes a foot outside the face for inside** (decision 89552). `Distance` could be
  silently too short where the foot lay just past the end of one of the face's edges: on curved faces from about 65 m
  across, and at any size where two of the face's edges meet with a gap of 2e-5 or more within their vertex's tolerance.
- **Fixed: a distance to a face with a loose tolerance, or to a large sphere, cylinder, cone or torus, no longer reads too
  long near the face's boundary** (decision 89553). A point on a sphere of radius 30 with a face tolerance of 0.01 read
  0.27 from it. Where the side of the boundary can't be told finely enough, the stated uncertainty covers it. Results
  change: a distance may list one more nearest pair, at the same value, where the nearest point lies by an edge.
- **New warning: a distance to a curved face more than 1 km across is given as unproved**
  (`measurement.distance-unproven`, decision 89554), as the side of its boundary isn't always told right at such sizes.
