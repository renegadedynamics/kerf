### Results change

- **A sewn edge off only along itself is raised, not refused** (kernel decision 97101): where the sewing's curve on a
  face runs at another pace than the edge's 3D curve (a disk sewn to a network tube, rational since the mixed-network
  fix), its same-parameter deviation can pass the sewing tolerance while the edge lies along its 3D curve within it (its
  curve on the face traces the same curve at another pace).
  `Enclose`, `Sew` and the sheet operations now raise such an edge to 1.1 times that deviation and count it in
  `modeling.sew-tolerance-raised`'s new value `along` (with `past-asked`, how far past the tolerance asked it is raised), instead of refusing `modeling.sew-inconsistent`.
