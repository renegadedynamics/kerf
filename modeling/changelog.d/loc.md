### Changed: a loft through circles is one face round (lane LOC)

- **Breaking (face counts): a loft whose closed sections have no corners has one side face round, with a seam edge**
  (decision 94601), as OCCT's ThruSections and other CAD systems make it, where 0.12.0 cut it into two faces at least
  (decision 2712). Circles, ellipses, closed splines and a circle drawn as arcs qualify; so does each hole of a face
  section, and each band of a `Straight` or `NoOvershoot` loft. The face is the split faces' surfaces joined exactly
  (each step the same surface, no fitting), so the shape, its volume and its validity are the same; each section is one
  edge round it. A loft of two circles has 3 faces, 3 edges and 2 vertices (4, 6 and 4 in 0.12.0). A section with a
  corner or a smooth join where its shape changes (a rounded rectangle, a slot), a connector other than the seam, or
  faces that meet at a slight crease between sections (turned ellipses, a spline blob to a circle, paired at different
  paces) keep a face between each two breakpoints, as before: the joined face is smooth (C1) across, so it offsets and
  shells as the faces did. Swarf's saved models that name such a loft's faces or edges by
  index need to be made again.
- **Coaxial circles give the exact cylinder, cone or surface of revolution** (decision 94602): where every section is a
  circle on one axis and the loft joins them without twist, its side face lies on the exact surface (a `Straight` loft's
  band between two circles a cylinder or cone, a `Smooth` loft's a cylinder or cone where it is straight, else a surface
  of revolution of its seam's curve), checked against the B-spline loft within 1e-8 mm, and each section's edge is its
  circle. A `Straight` loft of circles made two half cylinders or cones in 0.12.0 (decision 3377); a `Smooth` one was a
  B-spline.
- `LoftReport.LateralFaces` (new, `LoftLateralFaces`: `Split`, `Joined`, `Revolved`) says which happened, and `HoleChain.LateralFaces` for
  each hole. `LateralFaceCount` is 1 where the faces are joined.
