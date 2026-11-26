- **New: `Edge.FromCurves`, an edge carrying its curve on several surfaces, so faces built on them share it with no
  sewing**, and its failure `construction.curves-apart` (`ShapeFactory.CurvesApart`) where a curve on a surface strays
  from the edge's curve past its tolerance (decision 3208). A surface given twice is a seam.
- **New: `ConversionOptions.Parametrization`** (`ConicParametrization`: `HalfAngleTangent`, the default and OCCT's;
  `QuasiAngular`, one span of degree 6 smooth throughout; `RationalC1`) for how `ToBSpline` converts a circle or an
  ellipse exactly (decision 3214). The default's spans meet at knots of full multiplicity, a curve only C0 as a B-spline,
  which a surface made from it carries into the kernel's offset as a refusal.
