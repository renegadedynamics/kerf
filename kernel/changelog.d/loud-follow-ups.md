- **A surface approximation within its tolerance is said to be within** (decision 11306, amended): the approximators'
  `Deviation` is the proved bound alone, no longer the larger of it and AdvApp2Var's own figure, which overstated a fit
  0.00845 off as 0.021 against a tolerance of 0.01. A healing or conversion that kept such a fit as past its tolerance,
  or warned, now keeps it as within.
- **The classifier's winding number skips only meshes that can't fit** (decision 11307, amended): its estimate of the
  mesh's triangles is a lower bound from the mesher's own steps, within twice the real count on spheres, tori, cones and
  cylinders, where it was up to 35 times too high on a holed block; and it reads only a mesh whose every face is proved
  within its deflection.
- Of two `geometry.conversion-inexact` warnings an operation run inside another meets, the result keeps the worse.
