- **Fixed, a behaviour change: `Offset` and `Thicken` of a `Cone`, `Sphere` or hemisphere build where they failed** (kernel
  decisions 6803 and 6804). `Cone`, `Sphere` and the like are centred, so moved, and the kernel's offset refused a moved
  pointed cone or sphere (`offset.bad-normals`); `Cone(5, 0, 5)` offset by ±0.3 now gives the exact solid with either join
  (192.6410664 round, 196.4208556 mitred outwards; 81.8580216 inwards), and a pointed cone's side thickened inwards is
  built (its sharp inner tip, 1168.6218053 for `Solid.MakeCone(10, 0, 20)`'s side by −2) up to where its wide end's rim
  reaches the axis, past which it is refused saying the most that fits; part of a cone's side (half, a quarter, a
  rounded taper's corner) is built inwards too, its part of the whole. A part placed by a mirroring placement is offset
  as its mirror image. **What a caller does:** nothing; results that failed now succeed.
- **Fixed: a rounded taper offset whole with the intersection join was a valid solid of the wrong volume** (kernel decision
  6803, amending 3228). The kernel's offset left each round's offset cone running on past the floor, faces crossing,
  a solid 0.4% too big (741.08 for 738.19, a 10 × 10 square widening 10° over 5,
  rounded, offset by 0.3), with nothing said. The kernel now checks such a result for crossing faces, so `Offset` fails with
  `modeling.offset-failed`, saying the solid has rounded corners the kernel's offset can't move. **What a caller does:**
  offset a taper with sharp corners, or shell it with a cap open, which is built exactly.
- **Fixed: an offset of a part with a drill-pointed hole, or of a shell turned round, came out wrong at a cone's apex**
  (kernel decision 6805): the kernel's offset took every cone's face as offset away from its axis, whatever the face's
  normal. Each face is now offset the way its normal points; where that can't be built (a pointed hole grown) the
  offset fails rather than giving the wrong solid. **What a caller does:** nothing.
- **Fixed: a revolved or lofted part coming to a point on its axis (not a cone) was offset the wrong way at its point**
  (kernel decision 6805): a crater whose profile rises from its point and then falls, offset outwards with round joins,
  came out slightly too small, nothing said. It is now read at the point itself; where the kernel's offset can't be built
  there, or the way there can't be told for sure, the offset fails rather than giving the wrong solid. **What a caller
  does:** nothing.
- **Changed: a pointed part that isn't round at its point is refused by `Offset` and `Thicken`** (kernel decision 6805):
  a loft of a point and an ellipse (an elliptic cone), a loft of a point and a circle off its axis, a revolved profile
  with a near-corner or a tip bending more tightly than the offset came out a valid solid of the wrong size, nothing said.
  The kernel's offset now builds across such a point only where it can be made right (an S-shaped dimple in the profile
  narrower than the kernel's 64 samples across it can still be missed, as before), and otherwise fails, saying
  the point isn't round enough for an offset across it (the kernel's `offset.cone-apex`, naming the face); a cone, a revolved part and a loft of coaxial circles build as before. **What a
  caller does:** make the thick part as one part less another, or round or cut off the point first.
