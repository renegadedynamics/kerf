- **Booleans no longer warn "Unable to orient the shape correctly" where an argument touches a degenerated edge**
  (decision 65001): a sphere's pole, a cone's apex or a revolved profile's end on its axis touching the other argument
  (a box less the sphere touching its faces, TooTallToby's LightCap). The warning came from OCCT's orientation check,
  which can't compare degenerated edges; a split of such an edge now takes the edge's orientation in the wire's image,
  where it was the wrong way before wherever the edge is reversed in its wire (one of a sphere's two poles,
  for one). Results are unchanged to the byte; only the warning goes.
