- **`BoundingBox()` holds a face whose range reaches past its spline surface's knots** (kernel decisions 12501 to
  12503). Faces read from files often have pcurves a rounding or 1e-8 past their B-spline surface's knots; their loose
  and optimal boxes, and so a whole part's, could fall short of the face there (the loose box by 0.063 on a NASA CRM-HL
  fuselage face). They now hold it; a face inside its surface's knots is bounded as before, to rounding.
