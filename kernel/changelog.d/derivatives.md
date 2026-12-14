- **Results change: were wrong. Derivatives of Bezier and B-spline curves and surfaces of span degree 15 and up, and
  of rational spans of degree 6 to 14 whose weights spread past 4, by the geometry and through an adaptor (its cache,
  the point included), are right** (decisions 90220 to 90224). OCCT's algorithm loses about 3^degree of the rounding,
  more with spread weights: a degree-20 face with weights 1 .. 10^4 .. 1 had S_uu 1e-4 and S_uv 1.2e-3 off and its
  cached point 2.3e-6 off, so lofts built G2 to it, projections, meshes and normals read a wrongly evaluated face.
  Non-rational spans of degree 14 and under, and weights within 4, are OCCT's to the bit, as before (OCCT's error
  stays there: up to about 1e-10 non-rational at degree 14, 4e-9 with weights within 4). The adaptors' cache holds such
  spans in Bernstein form, and the geometry evaluates Bezier spans in it directly (decision 90226): by the geometry, Bezier
  curves and faces of high degree take 0.1 to 0.3 of the old time and B-spline spans up to 1.33 times it; through an
  adaptor, curves take 1.0 to 1.5 times the old time and surfaces 1.0 to 1.7 times it. Accuracy (decision 90228),
  relative to the largest derivative of the same or lower order: the geometry and the adaptors' D0 to D2 within about
  1e-12 inside the domain; the adaptors' third derivative up to about 1e-11 (1e-10 on periodic curves with spread
  weights); extrapolated, the geometry about 3e-11 and the adaptors about 1e-11 (off a span held in Bernstein form,
  an adaptor evaluates the curve or surface itself, decision 90230). Rational spans of degree 6 to 14 with any weight
  at zero or below (a `Segment` reaching past a pole of the curve makes them) take the stable path too (decision
  90227).
- **Results change: were wrong. `Segment` of a Bezier curve or surface on the same spans is right** (decision 90225):
  OCCT's power basis put a degree-25 piece 0.41 off; blossoming keeps it to 1e-12.
- **Results change: were wrong. Through an adaptor or a grid evaluator, the second and third derivatives of high-degree
  and steeply weighted B-splines on spans much shorter than their neighbors are right** (decision 90231). The cache
  differenced the span's Bezier poles, which a short span holds close together: up to 1.6e-4 off (D3, degree 12, spans
  1000 times apart), where OCCT's own path was right. It now takes each order from the exact poles, within about 5e-12.
  The surface cache's points near a large parameter on a short span were up to 1.2e-10 off in D2 (the span's middle
  rounded); now within 1.4e-12. Off the domain, grid evaluators evaluate such spans by the geometry, as the adaptors do.
  Only spans with a knot interval more than 3 times their length take the exact poles (their cache builds cost up to about
  3 times more); a curve's third derivative always does. Elsewhere evaluation costs what it did.
