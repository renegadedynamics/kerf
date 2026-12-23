- **Fixed: `DistanceTo` a face or an edge with a corner inside it could be silently too long** (the kernel's decision
  83601), such as a face extruded or revolved from a single spline with corners. Shapes without such corners give the
  same distances as before.
