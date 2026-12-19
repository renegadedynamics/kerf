### Fixed

- **Simplifying faces on a closed rational B-spline surface whose end weights differ gives the right face, where it
  was refused** (decision 96501): a loft joined round its loop (end weights 1 and 3.06) cut in two and fused again was
  refused as not valid ("Unorientable shape", decision 95702's known limit); so were the same fuses cut by a slab, a
  wedge about the seam or along the other axis, and spheres and tori on such surfaces cut and fused ("Not closed").
  `UnifySameDomain` (`Simplify`, and the simplify after a Boolean) now merges such faces into one face on the surface
  as it is, with its seam: the fuse is the loft (three faces, volume to 1e-14). Surfaces that can be made periodic
  (equal end weights, polynomial) are merged as before; the surface is never reparametrised.
