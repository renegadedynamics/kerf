### New: a fillet or chamfer that leaves an arc in a straight line says so (lane AEW)

- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; kernel decision 95501). The round edge of a shaft with a flat, or of a bore with a
  keyway, is an arc. Where the size reaches the depth of that cut, the blend leaves the arc in a straight line and doesn't take all it should: 1.4 % too little on
  a shaft of radius 10 with a flat 1 deep, chamfered 1.5, and 55 % too little with six such flats. Nothing said so, as nothing does in OCCT. The results are
  unchanged. A size below the cut's depth, or blending the edge before making the cut, gives the right shape. An arc that meets a wall at a slant says it too,
  and so do two rounded lobes whose rounds meet all along the neck between them (3.5 % too little on discs of radius 10 and 6, 15 apart, rounded by 2).
- **The largest size `FindMaximumFilletRadius` and `FindMaximumChamferDistance` find on such an edge is now the largest that comes out right**, and so can be less
  than before: 1.000 for 1.900 on a shaft of radius 10 with a flat 1 deep, 1.000 for 4.359 with six flats, and 2.959 for 3.076 for a chamfer of a bore of
  radius 4.2 with a keyway 2.8 deep.
