- Results change: silent wrong results now fail. `BooleanOperations.Split` proves its pieces are the solids it was
  given, divided: each solid's pieces, as they lie in the result, must sum to its volume (to 2e-6 of it) with none
  inside out, and they must close where the split changed them (a piece missing a face fails); every solid of the
  result must be a piece of one given, held once; no piece may lie on both sides of a plane face of the tools that
  covers it (an unbounded plane, or a face of a plane or of a flat B-spline surface, of any outline, that holds the
  piece's shadow with no edge in it); and no other face of the tools may pass through a piece uncut (inside it as an
  internal face that reaches past it all round, or with points either side of it inside the piece). A split that breaks one fails with
  `kerf.invalid-result`, carrying the pieces for `TryGetInvalid`. The case found: a plane through a torus's axis
  within a few tolerances of its seam gave one valid solid of half the torus, or a half torus back whole with the
  plane's half discs inside it, each a success. The same happened to cones, spheres and revolved splines a few
  tolerances from their seams, and to a large cylinder's side through a torus's or a sphere's axis near its seam,
  which left the solid whole. These fail now where the seams moved first (below) don't make them right (decisions 90301, 90303, 90304, 90305 and 90306).
  Not judged: the plane rule samples the piece's boundary, and a curved splitting face, or a plane face that doesn't
  cover the piece, is tried at nine points of it; elsewhere such a face is judged by the volumes only.
- New: `BooleanOperations.CheckSplit(arguments, tools, split)`, that check, for a caller that splits with
  `CheckResult = false` (decision 90301).
