### Changed: an outside edge's chamfer on a face too narrow for it is refused by default (lane CRN2; breaking)

- **`Chamfer` refuses an outside edge's chamfer where a face beside its edge is too narrow for it anywhere along the edge** (`fillet.too-large`, with the edge, the face, where it
  runs out and the most that fits; kernel decisions 89621 and 89624). They were built past the face's end, with `fillet.past-face-end` or without a word. To
  build them, pass `options: new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }`. The guide's chapter on fillets and chamfers has the rule.
- **An inside edge's chamfer, as at the foot of a boss, is still built there**, now with the warning `fillet.past-face-end` (kernel decision 89625).
- **Not judged**, and built or refused as before: modes other than `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes,
  cylinders and cones, some chamfers by an angle, and what lies past a seam that a face carries on smoothly over (kernel decision 89621).
- **`FindMaximumChamferDistance` stops at the width of the faces beside the edges** in every such case, but for inside edges.
- **`Chamfer` warns with `fillet.through-wall` where it goes through the wall of a pocket beside the edge** (kernel decision 89623).
