- **Breaking: one loft.** `Operations.ControlledLoft` is now `Operations.Loft`, and `ControlledSurfaceLoft` is
  `SurfaceLoft` (decision 90103); the old `Loft(sections, ruled, clean)` and `Loft<T>`, over the kernel's `Sweeps.Loft`
  (ThruSections), are gone (the kernel's `Sweeps.Loft` stays). Callers of the old `Loft`: `ruled: true` is
  `new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }`; `clean` has no counterpart, as the loft's faces
  are one for each pair of neighboring joined points; the result is a `Result<LoftedPart>`, its `Part` the solid and its
  `Report` what was joined and how. A null or empty section is refused with an `ArgumentException`, where the old loft
  built nothing from it. Faces with holes, points at the ends and open sections (by `SurfaceLoft`) are all lofted.
  Messages and documentation say "loft", not "controlled loft". A new overload, `Loft(IEnumerable<IShape>, options)`,
  takes objects of different kinds together (a rectangle to a circle).
- **Breaking: by arc length throughout, reparametrized sections are fitted within 1e-8 mm, not composed exactly**
  (decision 90101). `LoftPairing.ArcLengthThroughout` still pairs within 1e-5 of a face, but a section's curve run
  evenly is now a B-spline fitted within a proved 1e-8 mm of it, at the face's own degree where that serves, rather
  than the exact composition at three times the curve's degree (9 or 12 across a conic). Such lofts have new poles:
  a quarter to nine tenths as many, often of a lower degree, the surfaces within 1e-8 mm of before. Lofts that fell
  back to uneven pairing because the composition passed degree 25 (Bézier sections of degree 9) or wasn't shown free
  of folds far from the origin now pair evenly.
