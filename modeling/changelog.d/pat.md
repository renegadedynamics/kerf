### Patches that fold, and tangency along part of an edge (lane PAT)

- **Fixed: `Patch` could make a four-sided patch that passes through itself, valid and without a word** (issue 135,
  decision 84302), such as a wall wound a little more than once round. It is now refused, `modeling.patch-folds`, with
  where, unless a plate can be made of the loop instead.
- **A Coons patch that turns back over itself without touching is said**: past a corner that turns in, the patch runs on
  beyond its loop and comes back over itself. It is made as before, with the warning `modeling.patch-folds` giving where,
  the normal's turn (`angle`) and how far over itself it lies (`distance`).
- **Fixed: a variational fill could pass through itself within its loop without a word** (decision 84306), as a wall
  wound more than once round with bent ends did. A plate is made instead where one can be. A crossing smaller than a cell
  of the grid it is looked for on, 96 by 96 over the fill, can still be missed. A fill that comes within its tolerance of
  itself, but doesn't touch, is made as before, now with the warning `modeling.patch-folds` saying where and how near.
- **Upgrading: such loops used to build and can now fail.** Where no plate can be made either, `Patch` fails with
  `modeling.patch-folds`, giving where the surface meets itself, and then the plate's own reason. The patch made before was
  not a sound face. Instead, wind the loop less far, or divide it with curves across it and patch each part (each is then
  sound alone, though parts of a wall that winds past its own start still pass through each other). A wound loop that
  doesn't reach itself is made as before.
- **Fixed: a patch's `Report.Deviation` could be stated about 1 % low** (decision 84307), where its largest lies just beside
  a knot of the loop. A patch that was within its tolerance only by that error is now refused or made finer.
- **Fixed: `TangentTo` and `CurvatureTo` refused an edge along part of a face's edge** (`edge.Trim(0, 0.5)`; issue 164,
  decision 84303). Such an edge is now matched, reported `PatchTangentMatch.Coincident`. Beside an edge matched to that face
  whole it is still passed over, as before: holding it there changes patches made today, and is the owner's to decide.
- **Fixed: a loop with a network surface's exact edge was declined by the variational fill** (issue 166, decision 84304)
  where the edge's curve changes speed at its knots.
- **Upgrading: some loops with such an edge change from a plate to a fill** where a plate could be made of them before. The
  shape differs a little: on a loop whose edge's speed jumps by 1.1 to 2.5 times, the area went from 137.873 to 137.835
  mm², 0.03 % less. `Report.Construction` says which was made.
- **A fill refused for its accuracy says what would do** (issue 165, decision 84305): the message ends with the
  `Tolerance`, `AngularTolerance` and `CurvatureTolerance` that its finest grids would have met.
- **A plate refused for being off its boundary names a tolerance to try** (issue 136, first item), such as for a point
  raised in the middle of a square, where that is under a hundredth of the loop's size. It may not be enough: on random
  loops raised at a point it worked for 20 of 20 with four sides and 1 of 5 with five.
- **Nothing changes yet for patches of arcs.** The exact Coons patch of sides that are arcs is written and tested behind an
  internal switch that is off (decision 84301). It ends the jump in area as a wide arc passes 150° or 300° (issue 137),
  but moves the inside of ordinary patches with arcs, so turning it on is the owner's to decide. Loops all of splines,
  or of splines and lines, whose opposite sides have unlike knots are blended by control points with it on too, and still
  aren't the Coons formula (up to 1.3 mm off, 13 of 102 random loops of mixed sides). **For the upgrade note, once it is
  on:** a loop whose exact patch folds or passes through itself still builds, by the older blend, with the warning
  `modeling.patch-folds`. Such a loop's shape can jump from that of a loop a little different: 0.4 to 2.1 mm on seven random loops about 40 across.
