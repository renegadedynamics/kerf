- **`Subtract`, `Common` and `Add` of spheres crossing near their poles are right** (kernel decision 5901; OCCT #1766):
  spheres of radius 100, 1e-3 apart, subtracted to a failure, and their common and union were right only to a tolerance
  grown 5000 times, with `boolean.tolerance-grown`. Each is now made with the spheres turned, their poles away from the
  crossing, right to the crescent's closed form, with the warning `boolean.spheres-turned` in the `Result`'s
  `Diagnostics` (raised to `Warnings` from the others).
