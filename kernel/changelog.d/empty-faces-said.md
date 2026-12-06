- **Breaking (behaviour): a face that meshes to nothing is never passed in silence** (decision 5201). A face left
  without triangles, or with triangles of no area though it is wider than the deflection asked (at a relative
  deflection, its share of the face's size, not the face's own, which the mesher raises to its edges' tolerances), now
  counts as not meshed whether or not a step of the mesher said so: the revolved offset of a cusp meshed to no
  triangles, and three torus faces of the OCCT corpus's `shading_170` (area up to 891) to strips of no area, without a
  word, at an absolute or a relative deflection. A face of no area, or a sliver no wider than the deflection, meshed to
  no area is meshed as it is. `Mesh`, `Render`, `ModelNode.ToScene()`, the polygonal drawing and the STL, glTF, 3MF and
  OBJ writers now say it,
  `meshing.faces-not-meshed`, which names the faces (`Shapes`, and their places among the shape's faces in the message;
  STL puts the part's name before it, as the other writers name it);
  beside a cube in one compound, every format wrote the cube's 12 triangles alone with no warning. A shape none of whose
  faces is meshed fails with `meshing.failed`, naming them, in `Mesh` and `ToScene` (an empty mesh, as
  a success, before) and in every mesh writer (3MF, glTF and OBJ wrote an empty file; STL refused it as
  `exchange.write-failed`). **What a caller does:** treat `meshing.failed` from such a part as the mesh it couldn't
  make (`TryGetInvalid` still carries the edges' polylines); give it another deflection or mend the face. **Meshes that
  move:** none; only what is said, and whether a shape none of whose faces is meshed succeeds. The winding-number
  classifier (a Boolean's last resort for a point it can't otherwise place) refuses a mesh with such a face, as it does
  one with faces the mesher reported.
- **A mesh writer says a part it writes nothing of** (decision 5202): a part with no faces (a line, an edge, a wire)
  carries the new warning `exchange.part-not-written`, naming it, where 3MF, glTF and OBJ wrote it as nothing, and beside
  other parts every format left it out, without a word. STL with nothing at all to write still refuses.
- **A glTF, 3MF or OBJ write that stops at a part keeps the warnings it had collected** for the parts before it
  (decision 5203), as its out-of-range failure did.
