- **Breaking: `Edge.Trim` refuses a piece of a periodic curve too short to resolve** (kernel decision 12001). A piece of
  a circle, ellipse or periodic spline spanning less than 1e-9 of its parameter came back as the whole curve (span 6.28
  for 5e-10 of a circle, at any radius), and `Trim(0.3, 0.3)` was the whole circle too. Both now fail with
  `construction.piece-too-short`, saying how much the piece spans; `Edge.MakeCircle` with angles that close does too. A
  piece just short of the whole turn is that piece, as before.
- **`Wire.Trim` keeps a short piece of a long edge** (decision 12001): it left out a piece shorter than 1e-6 of the edge's
  length, so on a wire of two lines 1e5 long a trim ending 1e-3 into the second ended 1e-3 short. It now leaves out only
  a piece shorter than the tolerance, 1e-6.
- **`Operations.FullRound` keeps a leftover piece down to the kernel's own limit** (decisions 11701 and 12001): it refused
  a neighbour's piece beyond the round spanning less than 2e-9 of its curve's parameter, and now refuses only one spanning
  less than 1e-9, the edge builder's limit, so a stub 1.1e-6 long on sides of radius 1e3 is kept, where it was refused.
  Its check that the arc meets each neighbour with one tangent now also checks the way the arc leaves it, which a cusp
  passed. Its check that the round stays within the face is made on the face's boundary, not by a boolean, which at
  sides of radius 1e5 and 1e6 took a sound round for one reaching outside; and the limit applies to periodic neighbours
  only, as the kernel's does.
