- Results change: `Operations.Split` by a plane, face or shell within a few tolerances of a torus's, cone's,
  sphere's, cylinder's or revolved profile's seam, which kernel decision 90301 made fail, now gives the right pieces
  whichever side is kept, as does a sphere split through its poles by a planar B-spline face, which was silently
  wrong. The pieces' faces on the surface whose seam was moved carry the history of the faces given (kernel
  decisions 90321 to 90324, placeholders). Not yet for a part whose curved faces share an edge round one axis (a
  cylinder with a filleted or chamfered rim, a stepped shaft from `Revolve`), nor for any part beside one in the same
  operation: the split is made as before; at scale 1e-3 within 1e-4 rad of its seams its pieces keep an edge grown over
  the sliver by the old seam, and measure right (kernel decision 90321's known limit).
- Results change: a subtraction, intersection or union with a part whose plane face runs a few tolerances from a torus's,
  cone's or revolved profile's seam is right; at small scales it silently lost the sliver between them (kernel decision
  90322, placeholder). The seam moved first is the old seam's image in the history, so `Select.New` and `Select.Last`
  name only the edges the operation made, as where the seam is left in place, and `VerticesMadeBy` and `EdgesMadeBy`
  credit each moved rim vertex and seam to the step that made it (kernel decision 90325).
- Failures change: a fault of Kerf's own (`kerf.engine-fault`) met while a subtraction, intersection or union is made
  again with its spheres turned, or with its volume checked, fails the operation with that fault; the first result was
  kept, silently, or the first one's error given. A cap on a quadric (`Patch`) and a tapered extrusion's shell fail
  with such a fault rather than trying the next surface or the kernel's offset. Only a fault met turning the seams or
  spheres does this (it carries the value `turning` = 1); a fault met in the Boolean itself is handled as before.
