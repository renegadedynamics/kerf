- Results change: silent wrong results now fail. A common, cut or fuse of closed solids whose result lost an edge where a
  face of an object crosses a face of a tool at an angle, inside both, now fails with the new error
  `boolean.section-edge-lost` (`BooleanDiagnostics.SectionEdgeLost`), naming the two faces and where they cross, where it
  was a success with a piece missing. The case found: a thin bowl's rim cut by a box whose top lies in the rim's plane,
  tilted 0.001 degree across the rim's seam, lost the sliver above the rim, a quarter to a half of the cut, saying only
  `boolean.empty-result` or `boolean.made-again-closed` (BOOLFLOOR review, S1). A checked Boolean is first made again the
  usual ways, and one of those that keeps its edges is the result: the swept tubes' fuse that failed `kerf.invalid-result`
  is now made right. The check also runs where the result isn't checked (`CheckResult = false`), as such a result is
  wrong, not merely unproven; there it fails carrying the result as made. It costs about 0.6% of
  the builder's time on a Boolean that keeps its edges (decision 89101).
