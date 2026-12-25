### Patches that fold, and tangency along part of an edge (lane PAT)

- **Fixed: `Patch` could make a four-sided patch that passes through itself, valid and without a word** (issue 135,
  decision 84302), such as a wall wound a little more than once round. It is now refused, `modeling.patch-folds`, with
  where, unless a plate can be made of the loop instead.
- **A Coons patch that turns back over itself without touching is said**: past a corner that turns in, the patch runs on
  beyond its loop and comes back over itself. It is made as before, with the warning `modeling.patch-folds` giving where,
  the normal's turn (`angle`) and how far over itself it lies (`distance`).
- **Fixed: `TangentTo` and `CurvatureTo` refused an edge along part of a face's edge** (`edge.Trim(0, 0.5)`; issue 164,
  decision 84303). Such an edge is now matched, reported `PatchTangentMatch.Coincident`. **Results change** where a
  loop's edge lay along part of an edge of a face given and wasn't noticed: the patch is now tangent there too.
- **Fixed: a loop with a network surface's exact edge was declined by the variational fill** (issue 166, decision 84304)
  where the edge's curve changes speed at its knots.
- **A fill refused for its accuracy says what would do** (issue 165, decision 84305): the message ends with the
  `Tolerance`, `AngularTolerance` and `CurvatureTolerance` that its finest grids would have met.
- **A plate refused for being off its boundary names a tolerance that would do** (issue 136, first item), such as for a
  point raised in the middle of a square.
