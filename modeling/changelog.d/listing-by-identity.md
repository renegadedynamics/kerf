- **A shape's sub-shapes are listed by identity, so none goes missing** (kernel decision 11501): `Edges()`, `Faces()`,
  `Vertices()`, `Wires()`, `Shells()`, `Solids()` and `Entities` listed each sub-shape once by its hash alone, and a
  TShape's hash is 31 bits drawn at random, so two different sub-shapes shared one about once in 2³¹ pairs and one of them
  was quietly left out: a different count from run to run (an imported plate once listed 18 of its 19 edges), and a
  selection, fillet or chamfer that missed an edge. They are now listed once each by `IsSame` (the same TShape at the same
  location), in the same order and with the same orientation as before; a compound of 150,000 edges lists all 150,000.
  Nothing a model is made of follows the hashes either: its faces, edges and vertices come out the same, in the same
  order, whatever hashes are drawn.
