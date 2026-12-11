- Results change: silent wrong results now fail. A common, cut or fuse of closed solids whose result lost an edge where a
  face of an object crosses a face of a tool at an angle, inside both, now fails with the new error
  `boolean.section-edge-lost` (`BooleanDiagnostics.SectionEdgeLost`), naming the two faces and where they cross, where it
  was a success with a piece missing. The case found: a thin bowl's rim cut by a box whose top lies in the rim's plane,
  tilted 0.001 degree across the rim's seam, lost the sliver above the rim, a quarter to a half of the cut, saying only
  `boolean.empty-result` or `boolean.made-again-closed` (BOOLFLOOR review, S1). A checked Boolean is first made again the
  usual ways, and one of those that keeps its edges is the result: the swept tubes' fuse that failed `kerf.invalid-result`
  is now made right. Breaking: `CheckResult = false` no longer means a Boolean never fails for a wrong result. The check
  runs there too, as such a result is wrong, not merely unproven, and the Boolean fails with `boolean.section-edge-lost`,
  carrying the result as made for `TryGetInvalid`. It costs about 0.6% of the builder's time on an ordinary
  Boolean and 1% to 2% on large ones, such as a plate with 900 holes (decision 89101).
- Results change: OCCT #344's fuse and common, made right before by swapping their inputs (their volumes right to 1e-6),
  now fail `boolean.section-edge-lost` both ways round: each lacks a side of a sliver up to 5e-4 thick where two nearly
  tangent faces of the plates cross (decision 89101).
- Not seen by that check: material thinner than about ten tolerances where the faces cross, as a crossing with another
  face of the same solid that near isn't looked at. A plate 2e-7 to 5e-7 thick under a tilted box, or a tube with a wall
  of 5e-7, whose common is wrongly empty, is still a silent success when unchecked; checked Booleans and Kerf.Modeling's
  still fail it with `kerf.invalid-result` (decision 89101).
