### Results change

- **The healing's edge fix no longer states curves closer than they are** (decision 98101): ShapeFix_Edge's
  FixSameParameter kept the edge's curves on faces at ShapeAnalysis's 23-even-point deviation, so a feature between the
  points (a tooth, a kink, a curve the healing itself had moved) was flagged SameParameter at the edge's old tolerance.
  It keeps the curves OCCT keeps and states them by their distance measured on every knot span with every peak
  refined; curves straying further than ten times the edge's size and than 1 are left not SameParameter instead (the STEP
  reader projects such a curve again, as OCCT does one stated past its precision, and the healing's own uses of the fix
  take such an edge as failed, never as fixed at the tolerance it had), and said, `exchange.curve-off-edge`. In the
  STEP corpus read with its healing, 10,848 edges in 161 of 319 files stated less than their curves lie apart (by up to
  3.15e6 times, 0.315 mm stated 1e-7); now none does. Tolerances grow accordingly (an edge's, by up to 0.3 mm), and in
  a few files past the read's largest, said by `exchange.tolerance-grown`.
- **Reads that move with the honest statement** (decision 98101): r0901_ec.stp reads with one degenerated edge fewer (its
  faces and vertices unchanged, all valid); 98 of the STEP corpus's writes after a read carry other tolerances (mostly
  only the uncertainty written) or, in about twenty, other curves the healing kept or fitted at them; bug30790.step's
  read reports 224 invalid faces where it reported 82: 142 faces whose short edge's curve on the face the healing
  fitted 479.7 off are no longer stated valid at that tolerance.

### Added

- **`exchange.tolerance-raised` and `exchange.tolerance-understated`** (`ExchangeDiagnostics.ToleranceRaised`,
  `ExchangeDiagnostics.ToleranceUnderstated`, decision 98102): `Step.Read` measures every edge flagged SameParameter
  (its curves on faces, and its projection on a plane holding none) on every knot span, raises the tolerance of each it
  finds understated to 5% over its measure within the read's largest tolerance, and says so, naming the parts and edges,
  the count and the largest ratio; past the read's largest it leaves the edge and says that instead. With the healing on
  the corpus has nothing left to raise; with `Heal` off, 297 edges in 24 of 319 files are raised. The edges are measured
  side by side on several threads (the same figures on any number).
- **`exchange.curve-off-edge` and `exchange.curve-on-face-missing`** (`ExchangeDiagnostics.CurveOffEdge`,
  `ExchangeDiagnostics.CurveOnFaceMissing`, decision 98104): `Step.Read` says which edges bounding faces it leaves not
  SameParameter (their tolerance no figure for their curves on faces: a read with `Heal` off, or a curve the healing
  leaves straying past ten times its edge's size and 1), with the furthest measured at the same parameter, and which
  edges have no curve on a face that isn't a plane (a read with `Heal` off of a file giving only 3D curves). Both shapes
  check invalid; before, such reads said nothing (trj9_c2-pe-203 with `Heal` off: four edges 6.2e4 to 1.24e5 mm off
  their face at the same parameter, stated 1e-7).
