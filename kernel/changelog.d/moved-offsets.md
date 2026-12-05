- **Fixed, a behaviour change: offsets and thickenings of moved or turned pointed cones, hemispheres and spheres are built,
  and exactly** (decision 6803). They were refused with `offset.bad-normals` ("A face's normal is undefined somewhere."),
  as OCCT's check of the input read each face's surface without its location; where the same shape unmoved built, it now
  builds moved the same. Mending that found three silent wrong answers, now fixed: a moved cone's offset met its apex
  where the unmoved cone's is (a valid solid of the wrong volume, `Solid.Cone(10, 0, 20)` moved and offset by −1 with
  mitred joins: 1221.59 for 1233.38); the round join's sphere at a whole cone's tip was turned by rounding wherever the
  cone's axis isn't along z (failing, or a valid solid of the wrong volume, 1664.08 for 1665.55, with or without a
  location); and a face placed by a reflection came out inside out. **Results change:** an offset or thickening of a
  moved, turned or tilted cone or sphere that failed now succeeds, and a tilted cone's round-joined tip that came out
  wrong now comes out right.
- **Fixed, a behaviour change: a shape placed by a reflection** (a mirroring `Placement` given to `Moved` or `Located`,
  its own or a compound's part's) **is offset as its mirror image** by `Offset`, `Thicken`, `ThickSolid` and `Hollow`,
  as `ShapeTransforms.Mirrored` would make it, with its history and the faces a diagnostic names its own (decision
  6803). It came out inside out (−2.3e102) or wrong. A face on its own placed so is thickened as that face mirrored on
  its own. **Breaking:** a face placed by a reflection inside a shell or solid (its own placement, as `Shell.Create` of
  such faces makes) is refused with `input.invalid`, naming it. **What a caller does:** mirror the faces or the shell
  with `ShapeTransforms.Mirrored` before building the shell.
- **Changed: a pointed cone's side thickened towards its axis is built, where it was refused** (decision 6804, amending
  2582). Split in two halves along the cone, as outwards (decision 6801), the thickening is the cone carried down its
  axis by the thickness over the sine of its half-angle (1168.6218053 for `Cone(10, 0, 20)` thickened by −2), with either
  join, checked as any thickening is; part of a turn is its part of that (half a cone's side by −2: 584.3109027). A
  thickening is the solid bounded by the face, its offset and the strips joining their edges, not every point its
  normals sweep (the owner's ruling): near the tip the normals cross the axis. Past the thickness where the wide end's
  rim reaches the axis (its radius over the cosine of the half-angle) it is refused with `offset.too-large`, saying the
  most that fits and carrying it as a `DiagnosticValue.Bound`; where the halves fail, with `offset.cone-apex`, naming
  the face, with no size. **What a caller does:** nothing; a caller that relied on the refusal gets the solid.
- **Fixed: a face whose normal points towards the axis of a cone it comes to was offset the wrong way at the apex**
  (decision 6805). OCCT's offset took a positive offset as away from every cone's axis, whatever the face's normal, so
  a shell or solid turned round or mirrored, a solid with a drill-pointed hole, or a solid turned inside out, offset or
  thickened with round joins, came out the mitred solid or otherwise wrong, nothing said: `Solid.Cone(10, 0, 20)`'s
  closed shell turned round and thickened by −2, 2579.50 for 2573.77; two half-cone faces sewn into a shell and
  thickened by 2, 1671.28 for 1665.55; a cylinder with a drill-pointed hole offset by 0.3, 3480.52174 for 3480.52241.
  Each face is now offset the way its own normal points, in any shell or solid: a shape turned round gives the same
  solid as the shape thickened the other way, and a pointed hole shrunk with round joins gets its spherical tip. Where
  such an offset can't be built (a pointed hole grown, or offset with mitred joins, where the hole's cone was made tip
  down; a cone made as a surface of revolution, towards its axis) it fails, as before or where it was wrong. **What a
  caller does:** nothing; results that were wrong are right or fail.
- **Fixed: a face that comes to a point on its axis other than a cone's apex (a surface of revolution's pole, a loft to a
  point) was offset the wrong way there, or cut short of the axis** (decision 6805, review 3). Its way at the point is
  now read at the point itself, from the limit of the face's normal there; a crater whose meridian rises from its apex and
  then falls (a revolved Bezier (0, 10), (3, 13), (10, 0) offset by 0.3 with round joins: 1894.5747 for 1894.5776,
  nothing said) is now refused, and the same crater turned inside out is exact again. Where the way can't be read soundly
  (the face turns over within the offset's reach of the point, leaves it along its axis, or has no single normal there)
  `Offset`, `ThickSolid`, `Hollow` and `Thicken` fail with `offset.cone-apex`, naming the face and where its point is,
  rather than guess. Where such a face's offset is cut at the axis, it is cut where the offset meets the axis, not where
  the tangent at the point does (a loft of a point and four circles offset by 0.3, round: 1910.98965 for 1910.98963; it
  was 1910.98383 with faces crossing). The check for faces crossing (decision 6803) now covers every face whose offset
  is cut at a point it comes to, not only cones; its failure there reads "… its faces cross each other near a point a
  face comes to.".
  **Results change:** such offsets that were wrong are right or fail; a few that built may now fail with
  `offset.cone-apex`. **What a caller does:** nothing; a refusal names the face, which can be offset in parts or made
  with its point's region rounded.
- **Changed, a behaviour change: an offset or thickening across a point other than a cone's apex is built only where that
  point is provably round** (decision 6805, review 4). OCCT caps or cuts such a point (a surface of revolution's pole, a
  loft to a point) as if its offset were a circle about the axis there, and offsets the face near it as it is: a ruled
  loft of a point and a 10 × 6 ellipse offset by 0.3 with round joins came out 1487.0831 for 1487.0102, an oblique cone
  and a revolved rational meridian with a weight near nought likewise, and a tip flaring outwards more tightly than the
  offset kept a fold, all valid, nothing said, and several refused before. `Offset`, `ThickSolid`, `Hollow` and `Thicken`
  now build across such a point only where the face is a cone, a surface of revolution about an axis through the point,
  or a B-spline or Bézier surface whose normals round the point all make one angle with an axis through it (a loft of
  coaxial circles), and, where the offset goes away from that axis, where the face bends nowhere across it more tightly
  than the offset (read at 64 points across, halving where the tangent turns by more than 0.02 rad between two of them:
  an S-shaped dimple narrower than that spacing can be missed, as decision 2580's sampling can miss one elsewhere).
  The rest fail with `offset.cone-apex` before the offset runs, naming the face: "… a face comes to a
  point at (x, y, z) that isn't round enough for an offset across it …". **Results change:** such offsets that were wrong
  fail; a few that were right fail too (a tip bending more tightly than the offset, whose fold the round join's cap
  swallowed). **What a caller does:** make the thick shape as one shape less another, or round or cut off the point first.
- **Fixed: a mitred offset or thickening across a point other than a cone's apex, where the offset goes away from the
  axis, could be a valid solid whose faces cross** (decision 6805, review 4): a loft of a point and coaxial circles offset
  by 0.3 came out 1767.06, faces crossing, on the base too. It is checked for faces crossing, as the other way is, and
  fails with `result.invalid`, carrying what was made. A thick solid's or hollow's openings, which aren't offset, are no
  longer checked so. **What a caller does:** nothing.
- **Changed: where an offset across a point is cut at the axis, every part of the cut lands on the face's side of the
  axis** (decision 6805, review 4), with the vertex there covering it. OCCT's check of that cut face for crossing itself
  still turns on rounding there: a loft crater's offset, exact, is refused in some placements and not others (moved, moved
  far from the origin, scaled by 1000), loud, never wrong.
- **Fixed: the history of `Offset`, and of `ThickSolid` with no openings, of a shape placed by a reflection named faces
  that weren't in the result** (decision 6803): every face was recorded as modified into its mirror copy. It now answers
  as the mirror image's history does. **What a caller does:** nothing.
- **Fixed: a pointed cone's side thickened towards its axis by exactly the most that fits failed** (decision 6804),
  with `offset.cone-apex`, where a billionth either side built: within the face's tolerance of the limit it builds.
- **Fixed: an offset of a solid with a cone's apex could be a valid solid whose faces cross** (decision 6803). A rounded
  taper (Kerf.Modeling's) offset whole with mitred joins came out 0.4% too big, its offset cones running on past the
  floor, and every check passed it; its shell thickened by 0.3 came out 148.82 for 145.95. `Offset`, `ThickSolid`,
  `Hollow` and `Thicken` of a shape with a cone closed at its apex now check the faces near the cone's offset for faces
  that cross, failing with `result.invalid` and carrying what was made. **What a caller does:**
  nothing; a result that was wrong now fails.
