- **A section that misses a tangential contact on a B-spline face is refused** (decisions 91201 to 91204):
  `BooleanOperations.Section` of faces one of which isn't elementary (B-spline, Bezier, offset, extruded or revolved)
  now fails as `boolean.section-contact-missed` (new, `BooleanDiagnostics.SectionContactMissed`), carrying the section
  for `TryGetInvalid`, where the faces are proved to touch, inside both and clear of their edges, at a point no edge or
  vertex of the section comes near. Before, such a section was a success: a tangent line as its two ends, a touch point
  as nothing (16 cases of jyviko's SSI corpus). The message names the point; the value `contacts` counts the pairs of faces that touch so. A section
  of elementary faces only costs nothing more. Booleans are unchanged: on the same contacts they keep the right volume and
  solid count but lack the shared contact edge or vertex (0.13.0, with tracing the contacts).
