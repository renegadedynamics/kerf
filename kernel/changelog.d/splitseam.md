- Results change: silent wrong results now fail. `BooleanOperations.Split` proves its pieces are the solids it was
  given, divided: each solid's pieces must sum to its volume (to 1e-5 of it) with none inside out, and no piece may lie
  on both sides of a plane face of the tools that covers it (an unbounded plane, or a convex face of straight edges
  around the piece's box). A split that breaks either fails with `kerf.invalid-result`, carrying the pieces for
  `TryGetInvalid`. The case found: a plane through a torus's axis within a few tolerances of its seam gave one valid
  solid of half the torus, or a half torus back whole with the plane's half discs inside it, each a success. The same
  happened to cones, spheres and revolved splines a few tolerances from their seams. They fail now; they aren't made
  right (decisions 90301 and 90303).
- New: `BooleanOperations.CheckSplit(arguments, tools, split)`, that check, for a caller that splits with
  `CheckResult = false` (decision 90301).
