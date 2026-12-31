### Fixed: a fillet or chamfer of a round edge that ends at a flat or a keyway (lane AEW)

- **The round edge of a shaft with a flat, or of a bore with a keyway, is now blended all the way** (kernel decision 95502). Where the size reached the depth of
  that cut, the blend left the arc in a straight line and left material: 1.4 % too little was taken on a shaft of radius 10 with a flat 1 deep, chamfered 1.5,
  and 55 % too little with six such flats. OCCT does the same. It is now what blending the edge before making the cut gives, and larger sizes that failed build too.
- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; kernel decision 195501), where that can't be done, as at a wall that an arc meets at a slant or a rib on the flat:
  the result is as before, and leaves material. A smaller size, or blending the edge before adding the wall, gives the right shape.
- **The largest size `FindMaximumFilletRadius` and `FindMaximumChamferDistance` find on such an edge has changed**: up to where the end face or the wall is used
  up, 10.000 for 1.900 on a shaft of radius 10 with a flat 1 deep, and 11.993 for 3.076 for a chamfer of a bore of radius 4.2 with a keyway 2.8 deep. At a wall it
  is the largest that comes out right, and so can be less than before.
