### New: a fillet or chamfer that leaves an arc in a straight line says so (lane AEW)

- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; decision 95501). The round edge of a shaft with a flat, or of a bore with a
  keyway, is an arc. Where the size reaches the depth of that cut, the blend leaves the arc in a straight line and doesn't take all it should: 1.4 % too little on
  a shaft of radius 10 with a flat 1 deep, chamfered 1.5, and 55 % too little with six such flats. Nothing said so, as nothing does in OCCT. The results are
  unchanged. A size below the cut's depth, or blending the edge before making the cut, gives the right shape. An arc that meets a wall at a slant says it too,
  and so do two rounded lobes whose rounds meet all along the neck between them (3.5 % too little on discs of radius 10 and 6, 15 apart, rounded by 2).
