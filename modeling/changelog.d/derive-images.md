- **A behaviour change: every kind of copy answers "derived from" alike, as what it copies placed again** (the owner's
  image rule, 28 November 2026; decision 32716). A move or transformation (`Pos * a`, `Moved`, `Located`,
  `part.Mirror(plane)`, `part.Scale`, `Rotate(…, transform: true)`), `Ops.Mirror` and a pattern (`locations * part`)
  now follow one rule. `Ops.Scale` doesn't: it keeps no record, so every answer about what it made is loud
  (`modeling.made-by-unknown`, `modeling.derivation-unrecorded`), as before. Asked of an earlier object, a copy stands for its original: a round on a copy's edge is derived from
  the original's edge, in one generation, and `ParentsOf` gives the original's edge. Asked of an object that holds the
  copy (a join of a box and its copy), the copy's sub-shapes are its own: a round on the copy's edge is the copy's edge's,
  not the original's. What changes for a pattern's and `Ops.Mirror`'s copies, which were derived from what they copy:
  `FacesDerivedFrom`, `EdgesDerivedFrom` and `VerticesDerivedFrom` asked of the source no longer find the copies' own
  faces, edges and vertices, and `ParentsOf` gives none for them; asked of a join holding the source and its copy, a
  round on the copy is no longer the source edge's; `ParentsOf` of a round on a copy, asked of the source, gives the
  source's edge, where it gave none; a copy of an extrusion's side is derived from the sketch's edge directly, not from
  the extrusion's side. A caller who found copies by "derived from" finds them by who made them:
  `FacesMadeBy(source, MadeByIncluding.Copies)`, unchanged. Where copies are joined over each other, so that one
  sub-shape is the image of several originals, the answer names them all, or is `modeling.derivation-ambiguous` where
  which came with which isn't kept. No public signature changes; a copy now keeps nothing on its step.
