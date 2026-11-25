- **A thread cut from a part in one `Subtract`, with its lead-in cone in the same cut, no longer fails** (kernel
  decision 9601; Swarf's request 44 and fault U2). A part less a screw whose faces are ruled between one-turn helices,
  with its core, bore and cone, failed "The cut's result isn't valid: Unorientable shape" at some sizes, depths and
  hands (M5 through 10 mm with no allowance; left-hand blind holes at M3, M6 and M10; every right-hand through hole
  three or four diameters deep with the cone), and a caller had to make the screw again another way or cut the cone by a
  second `Subtract`. Each now cuts first time. **What a caller does:** nothing; a retry or a second cut kept for this can go.
- **A Boolean whose clean was proved wrong no longer returns its result as made unless that is valid** (kernel decision
  9602). A sphere of radius 25, 1e-5 off a box over half of it, was cut into an invalid whole sphere (a vertex of 49.9);
  its clean was valid and proved wrong, and the result as made, which no point of the check could see past, was returned
  as a success. It is now made again, and right. **What a caller does:** nothing.
- **A cut that left a piece of its object inside one of its tools, as a solid of its own, no longer succeeds** (kernel
  decision 9603). A 20 × 20 × 8 box less an M3 screw and its core, moved 1e-6 or 2e-6 along their axis, kept a column
  of the box inside the core, 3158.163 for 3147.060, valid and with no diagnostic. It is now made again and right, with
  the warning `boolean.fuzzy-value`. **What a caller does:** nothing.
