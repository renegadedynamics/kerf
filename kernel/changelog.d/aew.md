### Fixed: a fillet or chamfer of a round edge that ends at a flat or a keyway (lane AEW)

- **The round edge of a shaft with a flat, or of a bore with a keyway, is now blended all the way** (decision 95502). Where the size reached the depth of
  that cut, the blend left the arc in a straight line and left material: 1.4 % too little was taken on a shaft of radius 10 with a flat 1 deep, chamfered 1.5,
  and 55 % too little with six such flats. OCCT does the same. It is now what blending the edge before making the cut gives, and larger sizes that failed build too.
- **New warning, `fillet.past-arc-end`** (`FilletDiagnostics.PastArcEnd`; decision 195501), where that can't be done, as at a wall that an arc meets at a slant or a rib on the flat:
  the result is as before, and leaves material. A smaller size, or blending the edge before adding the wall, gives the right shape.
