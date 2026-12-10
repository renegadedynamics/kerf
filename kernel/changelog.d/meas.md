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
  cylinders, cones, spheres and tori went unconfirmed there; they are now confirmed as every other face is. A torus's
  volume at 0.1 was 12.7% out and a plane bounded by a Bézier's area at 0.1 nought, both silently. From 0.01 up the pass
  that confirms a face is OCCT's fixed points too, and two such passes can agree far from the integral (an extruded
  ellipse's area 20.6% out from 0.05 to 0.999), so a measure there carries `measurement.accuracy-unchecked` unless every
  face is a plane bounded by lines; give a tolerance below 0.01 for a figure confirmed adaptively. Figures move only at
  tolerances of 1e-3 and above. Measuring an elementary shape from 1e-3 up costs 2 to 5 times what it did (a torus's
  volume at 0.1 up to 44 times, from 0.006 ms to 0.27 ms).
