- **New: `Edge.FromCurves`, an edge carrying its curve on several surfaces, so faces built on them share it with no
  sewing**, and its failure `construction.curves-apart` (`ShapeFactory.CurvesApart`) where a curve on a surface strays
  from the edge's curve past its tolerance (decision 3208). A surface given twice is a seam.
