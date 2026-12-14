- **Results change: were wrong. Derivatives of Bezier and B-spline curves and surfaces of span degree 15 and up, by the
  geometry and through an adaptor (its cache, the point included), are right** (decisions 90220 to 90223). OCCT's
  algorithm loses about 3^degree of the rounding, more with spread weights: a degree-20 face with weights 1 .. 10^4 .. 1
  had S_uu 1e-4 and S_uv 1.2e-3 off and its cached point 2.3e-6 off, so lofts built G2 to it, projections, meshes and
  normals read a wrongly evaluated face. Degree 14 and under are OCCT's to the bit, as before; there, with weights spread
  by 100 or more, OCCT's error stays (up to 3e-9 at degree 12, 7e-7 at a spread of 10^4).
