- **Measuring rational B-spline faces is faster, every figure the same bit for bit** (lane MEAS, decision 61001): a
  rational surface's first derivatives through its span cache no longer work out the mixed derivative nobody reads, and
  wide polynomial columns are evaluated a vector at a time, each multiply and add apart as before. A trimmed B-spline
  jacket's volume at 1e-6 takes about 0.7 s where it took 1.3 s.
- **A face whose first boundary arc lies along an isoline is no longer refined to the limit** (decision 61003): an arc is
  held to no less than the face's own size at the precision asked, worked out only where an arc would be split. A mitred
  shell of a lofted cup measures its volume in 8 ms where it took 72 to 95 ms. Figures move within the tolerance where an
  arc stopped sooner: the cup's volume 1010.18617537736 is 1010.1861753774537 (Pappus: 1010.1861797), and the two
  `front_before` operands' volumes at 1e-9 by 8.2e-10; every other figure measured is the same.
- **A measure at `MassOptions.Tolerance` 0 says it is unchecked** (decision 61004): an area, volume or centre asked for at 0
  (OCCT's fixed Gauss points) carries the warning `measurement.accuracy-unchecked`
  (`MeasurementDiagnostics.AccuracyUnchecked`) where a face isn't a plane, cylinder, cone, sphere or torus or is bounded by
  a B-spline or Bézier edge, with the values `faces` and `tolerance` and the faces. The figure is unchanged.
