- **Breaking: one loft.** `Operations.ControlledLoft` is now `Operations.Loft`, and `ControlledSurfaceLoft` is
  `SurfaceLoft` (decision 90103); the old `Loft(sections, ruled, clean)` and `Loft<T>`, over the kernel's `Sweeps.Loft`
  (ThruSections), are gone (the kernel's `Sweeps.Loft` stays). Callers of the old `Loft`: `ruled: true` is
  `new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }`; `clean` has no counterpart, as the loft's faces
  are one for each pair of neighboring joined points; a closed loop joined at its seam alone is cut in two, so a loft
  of circles has two side faces (and each end two edges) where the old loft made one face with a seam; the result is a `Result<LoftedPart>`, its `Part` the solid and its
  `Report` what was joined and how. A null or empty section is refused with an `ArgumentException`, where the old loft
  built nothing from it. Faces with holes, points at the ends and open sections (by `SurfaceLoft`) are all lofted.
  Messages and documentation say "loft", not "controlled loft". A new overload, `Loft(IEnumerable<IShape>, options)`,
  takes objects of different kinds together (a rectangle to a circle). An object of several faces given alone is lofted
  through its faces in order (as build123d's loft of a sketch); among other sections it is refused with an
  `ArgumentException`, where the old loft lofted its faces side by side. Points or an open curve given as an object
  are refused as having no faces (`NoFaces`), as before. Sections without corners (slots, ellipses) are
  paired by arc length from their seams, not edge for edge: `CornerPairing.DrawingOrder` (below) joins them as the old
  loft did.
- **Breaking: corners matched by shape between sections with as many corners** (decision 90104). The loft's chosen
  corner joins between consecutive sections with as many corners were made in order from the seams, so the loft could
  change with where an outline was drawn from or with mirroring; they are now matched as where the counts differ, over
  every rotation, each corner to the nearest in place and in how sharply it turns, and a reflex corner's join to a
  convex one left out (exact mirror-image ties, a square to a square turned 45°, still go by the drawing). Some lofts between differently shaped sections change their twist (an L to a stretched hexagon
  15°, was 13°; a U to an octagon gains 0.6% of its volume), and a 2:1 rectangle to itself turned 120° now twists
  as its mirror image turned 60° does (30°, was −60°); most others are unchanged. The new
  `ModelLoftOptions.CornerPairing = CornerPairing.DrawingOrder` joins as drawn instead: each section's seam at its
  first vertex and, between sections with as many vertices, vertex to vertex in order, smooth joins included, as
  build123d's loft does.
- **Breaking: by arc length throughout, reparametrized sections are fitted within 1e-8 mm, not composed exactly**
  (decision 90101). `LoftPairing.ArcLengthThroughout` still pairs within 1e-5 of a face, but a section's curve run
  evenly is now a B-spline fitted within a proved 1e-8 mm of it, at the face's own degree where that serves, rather
  than the exact composition at three times the curve's degree (9 or 12 across a conic). Such lofts have new poles:
  a quarter to nine tenths as many, often of a lower degree, the surfaces within 1e-8 mm of before (so, on a part a
  thousandth of a millimeter across, up to about a millionth of its size; NoOvershoot lofts move by up to 6e-6 of
  their volume, as their limiter acts on the poles). Lofts that fell
  back to uneven pairing because the composition passed degree 25 (Bézier sections of degree 9) or wasn't shown free
  of folds far from the origin now pair evenly.
