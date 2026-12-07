- **Faster point classification in solids with B-spline faces** (decisions 6301 and 6302): the solid classifier's explorer
  keeps each face's point-surface extrema, whose sample grid of the whole surface it rebuilt for every face and every
  point, for the face's next point (a frozen shape's, up to 2^19 grid nodes, about 32 MiB, an explorer, and 2^22, about
  256 MiB, across the process; past those, as before), and BRepExtrema's
  distance from a C0 edge to a face keeps one face extrema for all the edge's interval ends. Results are unchanged, bit
  for bit. The Boolean check's classification of points, `ClassifyPoint` and everything that classifies against such a
  solid gain: classifying 20,000 points in the perf repros' operands took about half the time, and a planar section of the
  repros' jacket, whose Boolean check classifies points, under two fifths of it.
