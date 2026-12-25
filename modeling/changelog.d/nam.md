### Added: tags last through operations (lane NAM)

- **Added: a tag on a vertex, edge or face is carried through every operation that keeps a record of what it made**
  (kernel decisions 77001 to 77005): Booleans, holes, fillets, chamfers, extrusions, revolutions, lofts, sweeps, thickening,
  mirrors, even scales, drafts, offsets, shells and `Clean`. Every piece of a split face has its
  tag, a merged face the tags of all its parts, and a face made from an edge the edge's: tag a sketch's edge "front" and
  `TaggedFace("front")` is the extrusion's side. A cut's tool gives its tags only to what it made.
- **Added: warnings when a tag can't be followed.** `modeling.tag-lost` says an operation left nothing of what had the
  tag. `modeling.tag-unknown` says it can't tell what became of it. So far that is the answer after `Split`, `Hollow`,
  `Operations.Scale` and an uneven scale.
- **Added: `Clean(mergeTagged: true)`.** `Clean()` now keeps tagged faces, edges and vertices apart from others; this
  merges them as before. A part without tags is cleaned exactly as it was.
- **Breaking: `ModelingDiagnostics.TagUnknown` (`modeling.tag-unknown`) replaces `TagNotCarried`
  (`modeling.tag-not-carried`).** To upgrade, rename it. Code that expected a refusal after a Boolean, a fillet or an
  extrusion now gets the tagged face, and an object with tags can carry the two new warnings.
- **Fixed: `Select.New` after thickening faces that don't meet, one way, gives the new faces and edges** (kernel decision
  77010). It said it didn't know.
