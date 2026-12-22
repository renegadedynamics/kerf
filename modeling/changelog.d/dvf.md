- **Fixed: distances to a face near its boundary** (the kernel's decisions 89552 and 89553). `DistanceTo` and the other
  distances could be too short where the nearest point of the face's surface lay just past the end of an edge (curved faces
  from about 65 m, or edges that meet with a gap), and too long near the edge of a face with a loose tolerance.
