- Results change: `Operations.Split` by a plane, face or shell within a few tolerances of a torus's, cone's,
  sphere's, cylinder's or revolved profile's seam, which kernel decision 90301 made fail, now gives the right pieces
  whichever side is kept, as does a sphere split through its poles by a planar B-spline face, which was silently
  wrong. The pieces' faces on the surface whose seam was moved carry the history of the faces given (kernel
  decisions 90321 to 90324, placeholders).
- Results change: a subtraction, intersection or union with a part whose plane face runs a few tolerances from a torus's,
  cone's or revolved profile's seam is right; at small scales it silently lost the sliver between them (kernel decision
  90322, placeholder).
