### New

- **`BooleanOperations.SectionCurves(Face first, Face second, options, cancellationToken)`** (decision 92501): the
  section of two faces as geometry, `Result<SectionCurves>`, without building a shape. Each `SectionCurve` has its 3D
  curve and range, its curves in both faces' parameters (`OnFirst`, `OnSecond`) and a `Tolerance` that covers all
  three; each `SectionPoint` is a point where the faces only touch, with its parameters on both. Faces bounded by their
  own parameter ranges (`Face.FromSurface`'s, an extruded sketch curve) are intersected directly, analytic pairs in
  closed form, several times faster than `Section` (figures in decision 92501). Trimmed or coincident faces, faces whose
  edges lie on or touch each other, and any answer the direct way can't stand behind go the section's way. Either way
  `Section`'s checks apply, with its codes (`result.invalid` for a curve that stops inside the faces,
  `boolean.section-contact-missed` for a tangential contact not traced). On the surface/surface corpus it passes 87 of
  119 against `Section`'s 83: it finds loops of 1e-4 to 1e-7 that the section's 1e-7 vertices lose, and it is wrong
  silently nowhere that `Section` is right or loud.
