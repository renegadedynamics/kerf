- Results change: silent wrong results now fail. `BooleanOperations.Split` proves its pieces are the solids it was
  given, divided: each solid's pieces, as they lie in the result, must sum to its volume (to 2e-6 of it) with none
  inside out; every solid of the result must be a piece of one given; and no piece may lie on both sides of a plane
  face of the tools that covers it (an unbounded plane, or a face of a plane or of a flat B-spline surface, of any
  outline, that holds the piece's shadow with no edge in it). A split that breaks one fails with
  `kerf.invalid-result`, carrying the pieces for `TryGetInvalid`. The case found: a plane through a torus's axis
  within a few tolerances of its seam gave one valid solid of half the torus, or a half torus back whole with the
  plane's half discs inside it, each a success. The same happened to cones, spheres and revolved splines a few
  tolerances from their seams. They fail now; they aren't made right (decisions 90301, 90303, 90304 and 90305).
  Not judged: a curved splitting face, or a plane face that doesn't cover the piece, is judged by the volumes only.
- New: `BooleanOperations.CheckSplit(arguments, tools, split)`, that check, for a caller that splits with
  `CheckResult = false` (decision 90301).
