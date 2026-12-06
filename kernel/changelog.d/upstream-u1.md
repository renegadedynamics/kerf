- **A loft whose last section is its first builds, where it killed the process** (decision 5601; OCCT #1783, upstream's
  f24a3e5ecc). `Sweeps.Loft` through sections of different edge counts, the last the first's own wire (a ring of a
  capsule, an upright circle and the capsule moved), overflowed the stack, which no caller can catch. It now builds,
  valid, with the first section's history (each of its edges generates faces); the matching of sections can no longer
  recurse, and a cycle in its history would fail the loft loudly. **What a caller does:** nothing.
- **A Boolean whose result says one input lies inside the other is checked at that input's faces** (decision 5602; OCCT
  #1766). Two spheres of radius 100, 1e-3, 1e-4 or 1e-5 apart along x: `BooleanOperations.Cut` succeeded empty (31.42,
  3.14 and 0.31 should be left) and `Common` with the whole first sphere, with warnings alone. `BooleanVolumes.Check`
  now proves such a result wrong (`result.invalid`) where a point of the input it says is inside lies outside the other
  by more than ten times their tolerances: an empty cut, a common or a fuse as large as one input. A right Boolean asks
  no more points than before (none of OCCT's corpus's 3803 is refused by it). The Boolean is then
  made again the ways a wrong result is: the common and fuse of those spheres come back made the other way round, the
  lens and the union to the result's tolerance; spheres of radius 1, 1e-4 apart, are made right with their crossings
  held apart; the cut of the large spheres fails, saying it is empty though the object reaches past the tool. Solids
  within ten times their tolerances of each other are one solid to the check, as before. **What a caller does:**
  nothing; a cut that came back empty there now fails.
- **A Boolean whose result's tolerance grew far past its inputs' says so** (decision 5605): the warning
  `boolean.tolerance-grown` (`BooleanOperations.ToleranceGrown`, new) on a checked `Cut`, `Common` or `Fuse` whose
  result's exact edges' (lines, circles, conics) tolerance is at least 300 times its inputs' and 1e-7 of its size, naming both ("5e-4, grown from its
  inputs' 1e-7"): its faces meet, and its volume and area are sure, only to within it. `BooleanOperations.ToleranceGrowth`
  (new) gives it for a result made otherwise. It is on none of the 3803 Booleans of OCCT's corpus; a T of two cylinders,
  whose crossings' vertex grows, and a hole widened from a tube's bore, whose B-spline sections are approximated to
  1.3e-4, say nothing. **What a caller does:**
  nothing; read it where a near-coincident Boolean's figures matter.
- **The wire correction after a Boolean measures the shorter edge at a vertex** (decision 5603; upstream's 3f3d32d9f3),
  so a wire that crosses itself near a vertex isn't hidden under a grown vertex tolerance.
