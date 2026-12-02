- **A box holds a face whose range reaches past its B-spline or Bézier surface's knots** (decisions 12501 to 12503; the
  owner's "wrong must be loud"). A face's range comes from its pcurves, which in files often reach past the surface's
  knots, by a rounding or by 1e-8. Past the knots the surface is its end span continued, which is what evaluating it
  there gives, but each box took the range its own way: the loose box (`BoundingBox()`) took the poles alone within 1e-9
  past the knots and sampled a grid beyond, the optimal box (`BoundingBox(optimal: true)`) clamped the range to the
  knots, the proved core of K-40b lost the range's side past the knots, and `BRepTools.UVBounds` clips a pcurve that
  crosses the knots back to them. Each fell short: NASA CRM-HL's body01 face 6 (u from −2.9e-8 on knots from 0) by 0.063
  loose, a CRM-HL wing face by 0.003 of its own pcurves, the proved core by 1.436 mm on NASA nlgr01's face 1 (2.5e-13
  past) with every side said tight. Every box now bounds the continuation by the hull of its own poles, cut out by
  blossoming, whatever the overhang, over the range the face's pcurves reach; B-spline and Bézier curves' boxes (3D and
  2D), surfaces of revolution and extrusion of them, and the offset size check's enclosure (decision 12101) alike.
  Unclamped knots are read from the surface's bounds, a Bézier part from below 0 is cut from below (a thin one gave
  1e17), surfaces of revolution and extrusion of spline curves and offsets of splines are continued at the face too, and
  the distance's pole bounds carry their end patches on (decision 12503). **What a caller sees:** a face inside its
  surface's bounds is bounded as before, to rounding; past them its box holds it, a little larger than before. A rational surface
  whose continuation runs through a zero of its weight has no finite bound there: its loose and optimal boxes are then
  the whole space, never short.
- **A loose box over a range past its knots by no more than the parameter's rounding is OCCT's, where its growth is
  proved to hold the sliver** (decision 12504). A range written to a file and read back often ends a unit or two of the
  last place past a knot; where the overhang is within 64 of them and every pole of its continuation lies within half
  the box's growth, the box is taken as on the knot, bit for bit as OCCT's, so shapes read from files keep the boxes
  they had. Anything further, or a sliver the growth can't be proved to hold, is continued as before. A
  pcurve's own box, grown by nothing, takes such an overhang as on the knot as OCCT does, so `UVBounds` is OCCT's
  again; Kerf's proofs over a face's range read one that holds the pcurve past its knots.
