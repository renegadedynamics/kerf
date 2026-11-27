- **A behaviour change: a shell's walls offset from the walls it keeps are its own** (the owner's rule B; decision
  32715). A face, edge or vertex made from one of its own kind belongs to the step that made it wherever the one it was
  made from is still in the result, and stands for it, keeping its maker, where that is gone. So `FacesMadeBy(shell)` on
  a box shelled inwards with its top open gives the 5 inner walls and floor, where it gave none, matching `Select.Last`;
  the box keeps its 6 faces (the walls kept and the rim), 11 with `MadeByIncluding.Generated`; and the inner edges and
  corners are the shell's. Outwards, the shell makes its outer walls, the rounds between them, and the rim round each
  opening, which lies beside the opening and is derived from it (the owner's exception to rule B for outward shells),
  so `Select.New` counts the rim too. A solid's `Offset` is unchanged.
- **What each new face, edge and vertex was derived from: `FacesDerivedFrom`, `EdgesDerivedFrom`,
  `VerticesDerivedFrom` and `ParentsOf`** (the owner's K-26; decision 32716). New public API on every object
  (`ModelShape`), and the new `DerivationKind` (`OfItsKind`, `OfAnotherKind`, `Intersection`, `Between`). Each new sub-shape keeps,
  as keys holding no geometry, the sub-shapes its operation made it from, so `part.FacesDerivedFrom([arc], sketch)`
  finds the face an extrusion made from a sketch's arc through any number of later steps, and still finds it after the
  sketch is edited and the part rebuilt. A sub-shape a later step keeps or trims is the same sub-shape, not one derived
  from it. Where an operation didn't say what it made something from, the answer is the new failure
  `modeling.derivation-unrecorded` (`ModelingDiagnostics.DerivationUnrecorded`) carrying it, never a guess: a fillet's,
  chamfer's, offset's, shell's or draft's new vertices and the edges between two of its new faces, a 2D fillet's arcs.
  A moved copy's sub-shapes and the pieces of a split edge are sub-shapes of their own: asked of an object that holds the
  copy they are the copy's, and asked of one made before the copy they are the original's moved, as a pattern's copies
  are. An answer is
  given only where the history proves it; where a sub-shape asked about might be a parent but isn't proved to be (a piece
  of a face split after something was made from the whole, the same object given twice), the answer is the new failure
  `modeling.derivation-ambiguous` (`ModelingDiagnostics.DerivationAmbiguous`), never one of them chosen.
- **Breaking: `Extrude(Shape, …)`, `Revolve(Shape, …)` and `Thicken(Shape, …)` take an `IShape`, and
  `Loft(IEnumerable<Shape>, …)` takes an `IEnumerable<IShape>`** (decisions 32716 and 32719), so an object given brings
  its record and its result knows what each face came from; `Revolve` and `Sweep` of objects bring theirs too, and a loft
  through objects of different kinds (`Loft([rectangle, circle])`) brings each. A list of kernel shapes goes to the
  generic `Loft<T>`, unchanged; `Loft([])` is still refused. A caller passing an object or a kernel shape needs no change;
  a null object is now refused as `ArgumentNullException` naming the parameter (`toExtrude`, `toThicken`, `profile`),
  where the conversion to a shape named `model`.
  New: `ControlledLoft<T>(IEnumerable<T>, LoftOptions?)`, which brings the objects given.
- **A behaviour change: an extrusion, revolution, loft, sweep or thickening of an object is known to have been made
  through it**, so `FacesMadeBy(sketch)` asked of it answers none (it made everything), where it failed with
  `modeling.not-in-history`.
- **A behaviour change: `Loft` keeps a record** (decision 32719): `Faces(Select.New)` gives its sides, and `Edges(Select.New)`
  its edges along, where both gave everything; each side is derived from one edge of each section and each edge along from
  a corner of each, and its caps are its end faces. A loft of faces with holes, or one recovered, keeps the record from
  nothing it had.
- **A behaviour change: `MakeFace` and `MakeRegions` give their sketch a lineage** (decision 32719): `FacesMadeBy`,
  `EdgesMadeBy` and `VerticesMadeBy` answer for it (all of it is the step's own, derived from nothing) where they failed
  with `modeling.no-history`, and "derived from" can be asked about its edges of whatever is made from it.
  `Select.New` still fails, as they keep no record.
- **A fillet's, chamfer's, draft's, offset's and shell's new edges where a new face meets one it kept are derived from both
  faces** (decision 32717), `DerivationKind.Between`; edges between two new faces and their new vertices stay unrecorded.
