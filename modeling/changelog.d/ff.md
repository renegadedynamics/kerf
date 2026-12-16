- **Results change: were wrong. `Fillet` and `Chamfer` on a straight edge wider than a wall beside it cut through the
  wall, with a warning, `fillet.through-wall`; over a hole in a face beside the edge, the round is the one the hole cuts
  through; and a fillet or chamfer whose face passes through another part of the result fails `fillet.self-intersecting`**
  (Kerf decisions 90601 to 90605). A shelled box 2 thick rounded 7 on its outer top edge was valid and 0.507 low, its
  round running through the cavity; a block's R4 over a hole of radius 3 was 2.237 high, a patch on the hole's rim. Both
  were successes without a word; both are now exact.
- **Results change: were refused. `Fillet` and `Chamfer` past the end of one face beside a straight edge or a rim (a
  fin's top, a pocket's rim, a thin disc's rim) are built as if the face went on, cut where the part is, with a warning,
  `fillet.past-face-end`; a chamfer over a pin's hole that ChFi3d failed is built** (Kerf decisions 90609 to 90615).
- **`FindMaximumFilletRadius` and `FindMaximumChamferDistance` find the largest size built without a warning**: on a
  shelled box's top edge they gave 42, the side, which cuts through the 2 mm wall; now 6.81 and 3.98, under 4 + 2√2 and
  4. **A fillet's or chamfer's failure off the edge's round now says so first** (`fillet.off-round`), once.
- **Results change: were refused. `Chamfer` by two lengths, or by a length and an angle, whose other side runs past a
  face's end is built as if the face went on, with `fillet.past-face-end`**; a size beyond a limit is now refused or built
  with that warning, both carrying `DiagnosticValue.Limit` (Kerf decision 90609).
- **Results change: were wrong. `Fillet` over a shallow notch beside a straight edge (a blind hole breaking out through
  the end face, its floor within the round's depth) fails `fillet.off-round`** (Kerf decision 90623): a 10 cube's edge
  rounded 2.5 over one was 0.1868 high, without a word.
- **Results change: were wrong. `Chamfer` by a distance and an angle whose distance runs off its reference face onto a
  tangent round fails `modeling.chamfer-failed`, giving how far from the edge the face meets it** (Kerf decision 90626):
  it was measured from the round, 25.7 mm³ off on a fin, without a word; it's no longer tried again by two distances,
  which built the chord chamfer, its face at 42.5° for 45°. On a straight edge or a whole circle (a tube's rim beside a
  rounded rim) wherever along the edge it leaves the face. A chamfer's distance is documented as a chord (90625).
- **Results change: were wrong or silent. `Fillet` and `Chamfer` past the end of a face whose far edge isn't straight
  along the edge (tapered, an arc) are built as if the face went on with `fillet.past-face-end`, or refused past both
  faces** (Kerf decision 90623): a fin whose far edge is a concave arc was 0.67 and 3.22 high at R2 and R2.5, without a
  word; a hole in a tapered fin's top under a chamfer past its far edge was deleted (C2, 2.11 of symmetric difference),
  without a word; now the chamfer less the hole, warned.
- **Results change: were wrong. `Chamfer` by a length and an angle over a blind pocket or hole beside the edge keeps
  it** (Kerf decision 90615): it was filled in, without a word (a block's 2 @ 45° over a blind slot 3920.0 for 3860.6).
- **Results change: were wrong. `Fillet` and `Chamfer` whose contact leaves a face beside the edge only in a short stretch
  (past a V notch's tip, onto a narrow notch's rounded rim) are warned or refused** (Kerf decision 90623), and one that
  deletes a feature away from a curved or concave edge fails (Kerf decision 90615); both were silent.
- **Results change: were wrong. `Fillet` and `Chamfer` whose contact is off a face partly over a notch and partly past the
  face's end are warned `fillet.past-face-end`, or refused past both faces' ends** (Kerf decision 90623); they were silent.
  A shallow dimple wholly inside a round or chamfer on a curved edge, a loop or a variable radius is built again (90615).
