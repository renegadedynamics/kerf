- **A box holds a face whose range reaches past its B-spline or Bézier surface's knots** (decisions 12501 and 12502; the
  owner's "wrong must be loud"). A face's range comes from its pcurves, which in files often reach past the surface's
  knots, by a rounding or by 1e-8. Past the knots the surface is its end span continued, which is what evaluating it
  there gives, but each box took the range its own way: the loose box (`BoundingBox()`) took the poles alone within
  1e-9 past the knots and sampled a grid beyond, the optimal box (`BoundingBox(optimal: true)`) clamped the range to the
  knots, the proved core of K-40b lost the range's side past the knots, and `BRepTools.UVBounds` clips a pcurve that
  crosses the knots back to them. Each fell short: NASA CRM-HL's body01 face 6 (u from −2.9e-8 on knots from 0) by 0.063
  loose, a CRM-HL wing face by 0.003 of its own pcurves, the proved core by 1.436 mm on NASA nlgr01's face 1 (2.5e-13
  past) with every side said tight. Every box now bounds the continuation by the hull of its own poles, cut out by
  blossoming, whatever the overhang, over the range the face's pcurves reach; B-spline and Bézier curves' boxes (3D and
  2D), surfaces of revolution and extrusion of them, and the offset size check's enclosure (decision 12101) alike.
  **What a caller sees:** a box of a range inside the knots is unchanged; past them it holds the face, a little larger
  than before. A rational surface whose continuation runs through a zero of its weight has no finite bound there: its
  loose box is then the whole space, never short.
