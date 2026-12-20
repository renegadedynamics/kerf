### Results change

- **The healing's edge fix no longer states curves closer than they are** (decision 98101): ShapeFix_Edge's
  FixSameParameter kept the edge's curves on faces at ShapeAnalysis's 23-even-point deviation, so a feature between the
  points (a tooth, a kink, a curve the healing itself had moved) was flagged SameParameter at the edge's old tolerance.
  It now measures both candidates on every knot span with every peak refined, keeps the closer, and states it; a curve
  straying further than ten times the edge's size is left not SameParameter instead of stated at that distance. In the
  STEP corpus read with its healing, 10,848 edges in 161 of 319 files stated less than their curves lie apart (by up to
  3.15e6 times, 0.315 mm stated 1e-7); now none does. Tolerances grow accordingly (an edge's, by up to 0.3 mm), and in
  a few files past the read's largest, said by `exchange.tolerance-grown`.

### Added

- **`exchange.tolerance-raised` and `exchange.tolerance-understated`** (`ExchangeDiagnostics.ToleranceRaised`,
  `ExchangeDiagnostics.ToleranceUnderstated`, decision 98102): `Step.Read` measures every edge flagged SameParameter
  (its curves on faces, and its projection on a plane holding none) on every knot span, raises the tolerance of each it
  finds understated to 5% over its measure within the read's largest tolerance, and says so, naming the parts and edges,
  the count and the largest ratio; past the read's largest it leaves the edge and says that instead. With the healing on
  the corpus has nothing left to raise; with `Heal` off, 1,538 edges in 40 of 319 files are raised.
