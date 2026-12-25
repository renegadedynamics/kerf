### Fixed: BREP data that mirrors inside a solid (lane MFB)

- **Fixed: `Brep.Read` of a solid whose shell or faces the file places by a mirror gave a negative volume** with
  `IsValid` true and the warning `exchange.mirror-inside` (issue 155; decision 79201). Where the solid was mirrored too,
  which cancels it, 0.12.1 read it right and 0.13.0 didn't. A mirror at any level (compound, solid, shell, face), any
  number deep, is now made part of the geometry, as `Moved` and `Located` do, and faces and edges that were shared stay
  shared. A closed solid with a mirror inside it is read facing out, whether or not its writer had allowed for the mirror.
- **Fixed: `Moved` and `Located` by a mirror left meshes stored on the faces inside out** (a BREP file's triangles, or an
  STL's joined to surfaces; decision 79202). The solid itself was right. **As before**, a face mirrored alone, in no
  shell, keeps its orientation while its surface turns over, so a new mesh of it faces the other way from the one stored
  on it. Mirror the shell or the solid.
- **Results change:** `exchange.mirror-inside` now says one of two things. Nothing tells which side of a shell's
  mirrored faces is outside: a shell of the solid isn't closed, or is inside a void, or its faces don't all join, or
  their edges say both ways, or the solid wouldn't be valid so turned; that shell is read as the data holds it, as
  before, and every other mirror is settled. Or the file places a whole solid by a mirror and reverses it to allow for
  that: it is read inside out, as in 0.13.0, which said nothing. Reverse it.
- **Fixed: The check of a solid threw a `NullReferenceException`** for some solids with two shells facing out and more after
  them, as a box, two voids and a lump beside it (decision 79205). Such a solid isn't valid, and the check now says so.

### Fixed: a face lost from a mesh where a boss is flush with a block (lane MFB)

- **Fixed: a face with an internal edge could be left out of the mesh** (`mesh.faces-not-meshed`), as where a round boss
  flush with a block's side is fused through a tube's wall (issue 150; decision 79203). The solid was right: the lone
  line in the face is where the boss touches it, joined to the outline at a vertex. Such a face could also have a hole in
  its mesh with nothing said. The hole is mended where joining the line to the outline does it, and else the face is
  named in `mesh.faces-not-meshed`.
- **Fixed: `mesh.volume-short` was never given for a solid with a line inside one of its faces**, however much of its volume a
  coarse mesh lost (decision 79209).
