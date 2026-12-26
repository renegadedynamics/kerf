### Fixed: a cone or cylinder whose seam is a segment in its parameters couldn't have its faces moved (lane LCN)

- **Fixed: `OffsetFaces` and hollows refused a sound cone or cylinder for how its seam was written** (issue 226; decision
  86401). Where the seam's curve in the face's parameters was a segment (a Bezier or B-spline of degree 1, as lofts and
  some files have) rather than a line, moving the side, or a face beside it, was refused ("the moved faces don't make one
  solid"), and so was hollowing it with a branch or a bore. Such a segment is now read as the line it is. Shapes already
  saved, and STEP files, with such seams work too.
- **Fixed: the same for the kernel's ruled lofts** (`Sweeps.Loft` with `Ruled`; decision 86403), of circles, and of outlines
  with lines and arcs: their edges from section to section are now lines run by their length, as a primitive's are. Drafts
  of such lofts build too. **Results change:** the parameter of such an edge runs from 0 to its length, where it ran from
  0 to 1; its points are the same.
- **Fixed: cones and cylinders on one axis that meet at under 5.7° are offset exactly** (issue 249; decision 86404), whatever made them. Hollows,
  mitred offsets and moved faces of such posts were refused, or built with a tolerance grown to the gap between their offset
  sides. **Results change:** the volume by up to a few millionths, to the exact one; a wall round a slight dent has a narrow round
  face there; the `offset.tolerance-grown` warning goes. The inner edge of a pot that
  bends slightly now lies where its walls cross, so its inner wall is meshed within the deflection (issue 246's pot).
- **Fixed: a draft of a face that runs smoothly into one not drafted with it could be wrong, and said nothing** (decision 86405),
  where their edge isn't marked smooth: the face beside stood past the drafted one. It is now refused
  (`feature.draft-face-failed`), naming both faces. Draft the faces it runs into along with it.
- **Fixed: a draft of a side made of bands in one plane, or on one cylinder or cone, marked smooth where they join, was refused**
  (decision 86407). The bands are drafted as one, and the joints stay in their planes.
- **Fixed: a draft of a shape with some hundreds of smooth sides ended the process with a stack overflow** (decision 86408), such as
  an extrusion of 700 sides. Any number of sides is drafted now, and `Cancellation` stops a long draft.
- **New: `HealingOperations.MarkSmoothEdges(shape, tolerance)`** (decision 86406): the shape with its edges marked smooth where
  their two faces run on into each other within an angle all along it (1e-12 radians by default): proved, not
  sampled, for planes, cylinders, cones, spheres and B-splines along a line of their parameters; any other edge is left. Drafts go on over such an edge, and drawings
  give it as `LineKind.Smooth`, or `Seam` between two pieces of one surface.
