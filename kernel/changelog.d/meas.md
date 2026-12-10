- **Measuring rational B-spline faces is faster, every figure the same bit for bit** (lane MEAS, decision 61001): a
  rational surface's first derivatives through its span cache no longer work out the mixed derivative nobody reads, and
  wide polynomial columns are evaluated a vector at a time, each multiply and add apart as before. A trimmed B-spline
  jacket's volume at 1e-6 takes about 0.7 s where it took 1.3 s.
- **A face whose first boundary arc lies along an isoline is no longer refined to the limit** (decision 61003): an arc is
  held to no less than the face's own size at the precision asked, worked out only where an arc would be split, and kept
  only where the face's figure bears it out. A mitred shell of a lofted cup measures its volume in 8 ms where it took 72
  to 95 ms. Figures move within the tolerance wherever an arc's target is raised: about 0.7% of the figures of OCCT's
  test shapes, up to 2e-7 relative at 1e-6, not nearer the true figure more often than not; the cup's volume
  1010.18617537736 is 1010.1861753774537 (Pappus: 1010.1861797). No measure that succeeded fails.
- **A measure at `MassOptions.Tolerance` 0 says it is unchecked** (decision 61004): an area, volume or centre asked for at 0
  (OCCT's fixed Gauss points) carries the warning `measurement.accuracy-unchecked`
  (`MeasurementDiagnostics.AccuracyUnchecked`) where a face isn't a plane, cylinder, cone, sphere or torus or is bounded by
  a B-spline or Bézier edge, with the values `faces` and `tolerance` and the faces. The figure is unchanged. A tolerance
  of 1 or more is the same fixed points and warns the same way (decision 61006).
- **No silent miss at a large tolerance** (decision 61006): from 1e-3 up OCCT's integration isn't adaptive, and planes,
  cylinders, cones, spheres and tori went unconfirmed there; they are now confirmed as every other face is, by an
  adaptive pass (at 9e-4 at the coarsest), whose figure is kept where the two agree. A torus's volume at 0.1 was 12.7%
  out, a plane bounded by a Bézier's area at 0.1 nought and an extruded ellipse's area from 0.05 up 20.6% out, all
  silently; every measure in the reviewers' corpora and the sweep now meets its tolerance or says it can't. Figures move
  only at tolerances of 1e-3 and above, where they are now the adaptive figures. A measure from 0.01 up costs 2.2 to 2.9
  times what it would confirmed by fixed points (the jacket's volume at 0.01, 350 ms to 1024 ms). Below 1 nothing is
  warned: `measurement.accuracy-unchecked` is raised only at a tolerance of 0 and of 1 or more.
