### Fixed: faces the mesher left out or open (lane MSH2)

- **Fixed: a flat face with internal edges a hair inside its outline was left out of the mesh** (kernel decision 84450), with
  `mesh.faces-not-meshed`.
- **Fixed: the ring between a post and a cap a hair smaller was left out at many deflections** (issue 237; kernel decision 84451). The
  issue's part is now written closed at every setting tried, as are a slot and an oval that touch their round foot's outline (issues 245 and 251).
- **Fixed: a round post touching the side of its round foot was open there at most deflections** (issue 251; kernel decision 84451).
- **Fixed: an oval or a round post that touches its foot's outline was still open at some settings** (issues 245 and 251; kernel decision 84452).
- **Fixed: a narrow ring that can't be meshed kept every other in the shape open** (kernel decision 84454). The others are now mended, where the work allowed is enough.
- **Changed: a flat face with internal edges that was left out of the mesh, as its triangles fold, now keeps them** if their area is within 2%
  of the face's own (kernel decision 84453). `mesh.faces-not-meshed` still says so each time. A part tried had been 17% short in volume.
- **Changed: a narrow ring that can't be meshed whole is less often filled as the disc it goes round** (kernel decision 84455), which put up to
  twice the volume in a part's mesh, with `mesh.open`. It is still open, and said, but its volume is near the part's in most of those tried.
