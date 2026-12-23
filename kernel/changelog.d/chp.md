- **Results change: a chamfer along an edge whose curve isn't C2 is the same however the curve is parametrized, and on
  its distance** (decisions 96901-96902). ChFi3d keeps a chamfer's distance from its guide, which it made C2 by moving
  it off the edge by up to a tenth of the edge's length: a tube's rational cap ellipse chamfered by 0.3 had its contacts
  0.297 to 0.300 (weights as usual) or 0.297 to 0.315 (weights scaled) from the edge, and its volume 0.014 wrong either
  way. The public chamfer now measures every stripe's contacts on every knot span with each peak refined; one off by
  more than 0.2% of its length and the edge's tolerance is built again along guides kept to their edges, and refused at
  once with the new `fillet.off-distance` if that fails, is off too, or isn't valid (decision 96905). The tube's chamfer
  is now within 1e-5 of the volume worked out apart at every parametrization, and one that was refused ("Unorientable
  shape") is built.
