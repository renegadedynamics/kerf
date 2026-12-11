- **Results change: were wrong. Booleans with the `Offset` or `Hollow` of a part turned (or extruded) from a `Bezier` or
  an arc are right, and the result keeps the tolerance asked outwards** (Kerf 0.12.0, decision 81001; since 0.10.0). A
  box placed on the floor of a bowl turned from a Bézier and shelled outwards lost the floor's slab: `Intersect` gave
  -71.37 where the shell (7126.21) is the answer, an arc side -200.69, all successes. The shells' edges were 0.83 loose
  where 1e-4 was asked.
- **Results change: convention.** Such shells' volumes move by parts in 1e7 to 1e6, as the wall past the rim is carried
  on exactly; they were right before to within that.
- **New warnings:** `offset.tolerance-grown` from `Offset` and `Hollow` where the result is far looser than the tolerance
  asked, and `boolean.loose-input` from `Add`, `Subtract` and `Intersect` (not `Split`) where an input is loose beside its size: the result may be wrong
  within ten times that tolerance of the inputs' surfaces, which the check can't see (decisions 81002 and 81003).
- **Results change: were wrong.** A Boolean of loose inputs whose result only the loose tolerance could excuse, and one
  whose result holds a solid turned inside out, fail with `kerf.invalid-result` (decision 81004). `Offset` of a
  `Cylinder` with its top and side open, intersected with a box over half of it, gave an empty part, a success, where
  314.16 is right; a shell less a box whose top was 1e-5 below its rim gave a part of volume -0.0316.
