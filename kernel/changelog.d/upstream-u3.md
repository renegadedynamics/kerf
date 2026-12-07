- **A bent degree-1 B-spline edge is meshed within its deflection** (decision 6001; upstream's 4dbfdcc448). Its polyline
  was one chord wherever every sample's angle was under the angular deflection: a face bounded by one bent 0.05 over
  1000 was meshed 5 times past a deflection of 0.01, saying nothing. Each sample must now lie within the deflection of
  the chord too. A curve that kept its deflection is sampled exactly as before. **What a caller does:** nothing.
- **A rational weight must be positive and finite** (decision 6002). A Bézier curve or surface took a NaN weight and
  dropped its weights, a polynomial curve for the rational one asked; every rational type took an infinite weight and
  gave NaN points. The makers and copies of all six rational types (`BezierCurve3D`/`2D`, `BezierSurface`,
  `BSplineCurve3D`/`2D`, `BSplineSurface`, their `WithWeight` and `WithPole`) now refuse both. **What a caller does:**
  nothing, unless it passed such weights.
- **2D curve intersections find every crossing after a failed solve** (decision 6003; upstream's 3270746444). One failed
  solve made every later candidate point be skipped: two B-splines crossing 9 times gave 4, as a success. Reached by
  `Curve2D.Intersect`, face classification, 2D offsets and HLR. The chamfer by 0.05 of a loft from a square to a circle
  is now ChFi3d's own (valid, its contacts at the length), where ChFi3d failed for a missing crossing and Kerf's bands
  built it. **What a caller does:** nothing.
- **A cone whose seam's pcurves lean by 1e-8 or more meshes** (decision 6004; upstream's b98a5bf471). It failed with
  `meshing.failed` (`meshing.faces-not-meshed` in a solid). **What a caller does:** nothing.
- **Joined Béziers keep a cusp where their tangents reverse** (decision 6005; upstream's 3270746444): approximated
  section and projected curves no longer smooth it away.
- **`Offset2D` of one circle or arc goes to the side asked, and a wire offset on a plane face keeps its sign** (decision
  6006; #1760, upstream's da3425a05d). A circle on a plane facing −Z went to the wrong side, and `Offset2D(wire,
  distance, plane)` gave an open result on one side for both signs and refused a closed one for one sign
  (`offset.wrong-side`): 12 silent and 8 refused of upstream's matrix. The side is now stated in offsets-features.md:
  outwards for a positive distance on a closed wire, to the right as it runs on an open one. **What a caller does:**
  nothing; a caller that flipped the sign to get round it should stop.
- **SVD skips a zero Givens pair** (decision 6007; upstream's 88cc61507b), where it would divide by zero; no Kerf input is
  known to reach it.
- **A thick solid whose glued shell is open fails, saying where** (decision 6008; upstream's 88cc61507b): `ThickSolid`
  and `Hollow` fail with `offset.shell-open` (`OffsetOperations.ShellOpen`, new), naming how many free edges the shell
  has and near where one is, where OCCT made a solid marked closed that isn't one. A letter "h" tapered and shelled 0.1
  with round joins is one such: it came out in 2 solids, which Kerf.Modeling's shell check refused; the kernel now
  refuses it itself. **What a caller does:** nothing; read the new code where an offset's failure is read.
