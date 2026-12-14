- **Raising a B-spline's knots to a multiplicity keeps knots a few ulps apart apart** (decision 90302).
  `BSplineCurve3D` and `BSplineCurve2D`'s `IncreaseMultiplicity` matched two distinct knots a few ulps apart below 0.25 as
  one (OCCT's absolute `Epsilon(1.0)`), so the Bézier conversion of such a curve read past its poles and threw
  (`Geom_BSplineCurve::Pole`). Each knot is now raised at itself.
