- **Fixed: a distance to a face no longer takes a foot on one side of the face's boundary for the other** (decisions
  89552, 89555 and 89556). `Distance` could be silently wrong, too long or too short, where the line from the foot to
  one of the face's edges passed within about 2e-5 of a corner: at any size, on ordinary parts too. 1 mm over an
  L-shaped plate 100 mm across, a few points read 18.028, 12.042 or 10.05. Also where edges meet with a gap or an
  overlap within their vertex's tolerance, where one edge has a sharp corner inside it, on surfaces whose two parameters
  differ in size by a million times, on curved faces from about 65 m across, and where an edge crosses an infinite
  plane. Where the side can't be told, the distance is the boundary's and the uncertainty, or the warning
  `measurement.distance-unproven`, says so.
- **Fixed: a distance to a face with a loose tolerance, or to a large sphere, cylinder, cone or torus, no longer reads too
  long near the face's boundary** (decision 89553). A point on a sphere of radius 30 with a face tolerance of 0.01 read
  0.27 from it. Where the side of the boundary can't be told finely enough, the stated uncertainty covers it. Results
  change: a distance may list one more nearest pair, at the same value, where the nearest point lies by an edge.
