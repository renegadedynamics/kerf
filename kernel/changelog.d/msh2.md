### Fixed: faces the mesher left out or open (lane MSH2)

- **Fixed: a flat face with internal edges a hair inside its outline was left out of the mesh,** with `mesh.faces-not-meshed`, though its
  triangles were sound (decision 84450). Two prisms fused end to end, one 4.9e-5 narrower than the other, had one such face.
