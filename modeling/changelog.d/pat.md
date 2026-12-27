### Patches that fold, and tangency along part of an edge (lane PAT)

- **Fixed: `Patch` could make a four-sided patch that passes through itself, valid and without a word** (issue 135,
  decision 84302), such as a wall wound a little more than once round. It is now refused, `modeling.patch-folds`, with
  where, unless a plate can be made of the loop instead.
- **The check is the same far from the origin as near it.** It looks at the patch as moved to its own middle; the patch is
  made, and stays, where its loop is.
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
  decision 84303). Such an edge is now matched, reported `PatchTangentMatch.Coincident`, also beside an edge matched to that
  face whole, where it was passed over without a word and left a crease.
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
- **Fixed: a patch's shape jumped as a wide arc among its four sides passed 150° or 300°** (issue 137, decision 84301).
  Such a patch is now the exact Coons patch of its sides.
- **Upgrading: patches with arcs among their four sides change shape** (arcs of circles or ellipses, and other rational
  curves), where nothing is asked tangent and no point given.
  - They become the exact Coons patch of their sides. The boundary stays exact and the inside moves: by about 1 % of the
    loop's size at the median, 11 % at worst, on random loops. No loop made before was lost, of 1843.
  - Loops with two straight sides opposite each other, joined to arcs of unlike angles, still jump at 150° and 300°, by up
    to 0.13 mm.
  - A loop whose exact patch folds or passes through itself is made by the older blend, with the warning
    `modeling.patch-folds`. Its shape jumps from that of a loop a little different, by 0.18 to 4.8 mm on random loops 30 to
    40 across, up to 12.7 % of the size. About 1 random loop in 100 is made so.
  - Near the bow at which that blend itself comes to cross, a loop can be made or refused by turns, in a band about a
    ten-thousandth of the bow wide. What is made there is sound. If yours is one, patch it in parts.
  - Some loops refused as folded, with or without arcs, whose normal only turns sharply (corrugated roofs), are now made:
    the proof decides, not the grid of normals (decision 84302).
  - Such patches take about half as long to make as in the release before at the median, 1.95 times at worst. `Hollow` of a
    solid with one takes 2.1 to 2.7 times as long in total where all four sides are arcs (4.4 for one solid), 1.0 to 1.6
    with fewer (2.5).
  - `Hollow` can refuse a solid it took before: 1 of 309 tried, and none of the 147 ordinary ones.
  - Splines whose opposite sides have unlike knots are blended by control points as before, up to 1.9 mm off the Coons
    formula.
- **Upgrading: some patches asked `TangentTo` or `CurvatureTo` a face change shape,** those with
  one edge along part of an edge of the face and another along the whole of one of its edges.
  - The partial edge is held to the face too, where it was passed over without a word: creases of up to 30° go to 0.01° or
    less. The patch moves by 0.03 to 0.13 mm at the median, by kind, and 0.46 mm at worst, up to 2.6 % of the loop's size.
  - Where the edge can't be held, the patch is as before, with the new warning `modeling.patch-tangent-face` naming the
    edge, and its crease stays (up to 45° on the loops tried). It can't be held where the loop's next edge leaves the face
    at its end; the warning gives by how much, to compare with `AngularTolerance`. No loop made before was refused.
  - Two such edges that can't be held together are both passed over, each with the warning, even where one alone could be
    held (two of 20 raised loops between a U's walls).
  - Asked `CurvatureTo`, such an edge is passed over too where the next edge only bends differently from the face. The
    warning says so, and that `TangentTo` can hold it there.
  - `NetworkSurface` asked `TangentTo` or `CurvatureTo` still passes such an edge over, without a word.
  - Plates seldom hold such an edge (none of the five tried did): they pass it over, with the warning, and the crease stays.
  - Loops with two such edges take longer: raised ones between a U's walls 1.2 to 1.6 times at the median and 5.4 at
    worst, flat ones 2.5 times (4 to 11 ms). Loops with one take as long as before at the median, 2.4 times at worst.
