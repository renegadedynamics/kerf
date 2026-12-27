### Fixed: faces the mesher left out or open (lane MSH2)

- **Fixed: a flat face with internal edges a hair inside its outline was left out of the mesh,** with `mesh.faces-not-meshed`, though its
  triangles were sound (decision 84450). Two prisms fused end to end, one 4.9e-5 narrower than the other, had one such face.
- **Fixed: the ring between a post and a cap a hair smaller was left out at many deflections,** with `mesh.faces-not-meshed` (issue 237;
  decision 84451). The issue's oval post with a cap 0.0005 to 0.05 smaller is now written closed at all 36 settings tried (22 before). A slot and
  an oval that touch their round foot's outline are written closed at all 14 each (issues 245 and 251).
- **Fixed: a round post touching the side of its round foot was open there at most deflections,** 3 or 6 sides, with `mesh.open` (issue 251;
  decision 84451). Posts of 5 and 9 on a foot of 10, and of 6 on one of 25, are written closed at all 14 settings tried each.
- **Fixed: an oval or a round post that touches its foot's outline was still open at some settings,** with `mesh.open` (issues 245 and 251;
  decision 84452). Of 917 meshes of the parts of issues 237, 245 and 251 and others like them 2 are now open, and say so (214 before this lane).
- **Fixed: a narrow ring that can't be meshed kept every other in the shape open** (decision 84454). It is now left as the first mesh has it, said,
  and the others are mended, where the work allowed is enough.
- **Changed: a face whose mesh folds about its internal edges and can't be made again keeps the folded triangles where it would have none
  without them,** if their area is within 2% of the face's own (decision 84453). It is always said with `mesh.faces-not-meshed`.
- **Changed: a narrow ring that can't be meshed whole is less often filled as the disc it goes round** (decision 84455). Two parts of several tiers, each a
  hair narrower than the last, had meshes of 1.5 and 2.2 times their volume, with `mesh.open`; at three of the four settings tried they are now
  within 0.1%, still open and said.
