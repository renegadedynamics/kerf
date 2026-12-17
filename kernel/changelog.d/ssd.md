### New

- **`BooleanOperations.SectionCurves(Face first, Face second, options, cancellationToken)`** (decision 92501): the
  section of two faces as geometry, `Result<SectionCurves>`, without building a shape. Each `SectionCurve` has its 3D
  curve and range, its curves in both faces' parameters (`OnFirst`, `OnSecond`) and a `Tolerance` that covers all
  three; each `SectionTouch` (in `Touches`) is a point where the faces only touch, with its parameters on both. Pairs of planes,
  cylinders, cones, spheres and tori bounded by their own parameter ranges (`Face.FromSurface`'s, an extruded line or
  arc) are intersected directly in closed form where the curves are lines and conics, about twice as fast as
  `Section` (a plane and a sphere 0.33 ms against 0.73). Each direct curve is cut exactly to both faces' parameter
  ranges, so it stays on both faces and ends on a boundary. Faces with a B-spline or other surface, trimmed or coincident faces,
  faces with an edge lying on the other's surface (over all or part of it), and any answer the direct way can't stand
  behind go the section's way, at its cost. Either way
  `Section`'s checks apply, with its codes (`result.invalid` for a curve that stops inside the faces,
  `boolean.section-contact-missed` for a tangential contact not traced). On the surface/surface corpus it passes 87 of
  119 against `Section`'s 83: it finds loops of 1e-4 to 1e-7 that the section's 1e-7 vertices lose. On the corpus and
  the review's 23 analytic pairs under five placements it gives the section's answer, except where the section loses
  those loops or a point where two curved faces touch.
