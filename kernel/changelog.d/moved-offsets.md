- **Fixed, a behaviour change: offsets and thickenings of moved or turned pointed cones, hemispheres and spheres are built,
  and exactly** (decision 6803). They were refused with `offset.bad-normals` ("A face's normal is undefined somewhere."),
  as OCCT's check of the input read each face's surface without its location; where the same shape unmoved built, it now
  builds moved the same. Mending that found three silent wrong answers, now fixed: a moved cone's offset met its apex
  where the unmoved cone's is (a valid solid of the wrong volume, `Solid.Cone(10, 0, 20)` moved and offset by −1 with
  mitred joins: 1221.59 for 1233.38); the round join's sphere at a whole cone's tip was turned by rounding wherever the
  cone's axis isn't along z (failing, or a valid solid of the wrong volume, 1664.08 for 1665.55, with or without a
  location); and a face placed by a reflection came out inside out. **Results change:** an offset or thickening of a
  moved, turned or tilted cone or sphere that failed now succeeds, and a tilted cone's round-joined tip that came out
  wrong now comes out right. **Breaking:** `Offset`, `Thicken`, `ThickSolid` and `Hollow` refuse a shape with a face
  placed by a reflection (a mirroring `Placement` given to `Moved` or `Located`) with `input.invalid`, naming the face.
  **What a caller does:** mirror with `ShapeTransforms.Mirrored`, which mirrors the geometry, not with a mirroring
  placement.
- **Changed: a pointed cone's side thickened towards its axis is built, where it was refused** (decision 6804, amending
  2582). Split in two halves along the cone, as outwards (decision 6801), the thickening is the cone carried down its
  axis by the thickness over the sine of its half-angle (1168.6218053 for `Cone(10, 0, 20)` thickened by −2), with either
  join, checked as any thickening is. Past the thickness where the wide end's rim reaches the axis (its radius over the
  cosine of the half-angle) it is refused with `offset.too-large`, saying the most that fits and carrying it as a
  `DiagnosticValue.Bound`; where the halves fail too (half a cone's side), with `offset.too-large` and no size. **What a
  caller does:** nothing; a caller that relied on the refusal gets the solid.
- **Fixed: an offset of a solid with a cone's apex could be a valid solid whose faces cross** (decision 6803). A rounded
  taper (Kerf.Modeling's) offset whole with mitred joins came out 0.4% too big, its offset cones running on past the
  floor, and every check passed it. `Offset`, `ThickSolid` and `Hollow` of a solid with a cone closed at its apex now
  check the result for faces that cross, failing with `result.invalid` and carrying it. **What a caller does:**
  nothing; a result that was wrong now fails.
