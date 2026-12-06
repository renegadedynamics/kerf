- **Booleans of spheres crossing near their poles are right** (decision 5901; OCCT #1766). Two spheres of radius 100,
  1e-3 to 1e-5 apart along x: the cut was refused (decision 5602) and the common and fuse right only to a tolerance grown
  5000 times; along y every Boolean was refused or, at 1e-4 and 1e-5, the common was the whole first sphere. The poles
  and seam of a sphere are only where its parameters close, and near the crossing of near-coincident surfaces they lay on
  the other surface within its tolerance, which OCCT took as part of the section. Such a Boolean, wrong, invalid, or
  right only to exact edges grown past ten times its inputs' tolerance, where a pole lies on the other input within ten
  tolerances, is now made again with those spheres turned (the same solids, their poles and seam away from the
  crossing): right to the crescent's closed form, with the inputs' tolerance, along x, y and posed, for whole spheres and
  a sphere cut by a plane, with the new warning `boolean.spheres-turned` (`BooleanOperations.BuiltWithSpheresTurned`)
  and the history from the inputs as given. `BooleanOperations.Turned` (new) does it for a result a caller made and
  checked itself. The result's spherical faces lie on the turned spheres. Ordinary Booleans cost the same. **What a
  caller does:** nothing; a near-pole cut that failed now succeeds.
