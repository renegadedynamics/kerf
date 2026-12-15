- Results change: were wrong. A face turned or extruded from a trimmed B-spline or Bézier whose face reaches past the
  curve's trim is written to STEP whole (decision 91151; Swarf's request 67). The writer cut the curve to its trim, so the
  surface read back stopped short of the face: Swarf's turned bowl came back with edges 3.57 mm off its surface
  (tolerances of 6.78), valid, its loose box 2.98 mm short at each end and, trimmed narrower, its volume 2.1% large, all
  unsaid. A trimmed Bézier basis was also put on [0, 1] again, moving every pcurve written on it. Other files are written
  as before.
- New warning `exchange.tolerance-grown` (`ExchangeDiagnostics.ToleranceGrown`, decision 91152): a STEP read whose edges
  or vertices came out with tolerances above the read's largest (1 mm), as where the file's edges lie that far off its
  surfaces, names the parts and the largest tolerance, with `count`, `largest` and `limit`.
