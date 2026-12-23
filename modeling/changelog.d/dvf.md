- **Fixed: distances to a face near its boundary or past a corner** (the kernel's decisions 89552, 89553, 89555 and
  89556). `DistanceTo` and the other distances could be wrong, too long or too short, on ordinary parts: 1 mm over an
  L-shaped plate, a few points read 18.028. They could also be too long near the edge of a face with a loose tolerance.
  Where the kernel can't tell which side of a boundary the nearest point is on (rare: a face with arcs of radius 10 km
  or more, say), the warning `measurement.distance-unproven` is raised as any other: thrown as `ModelingException`
  outside a step. The kernel's `Distance` gives the value with it.
