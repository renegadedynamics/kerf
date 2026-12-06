- **`Loft` of sections whose last is the first (a ring) builds where it killed the process** (kernel decision 5601; OCCT
  #1783): `Loft([slot, circle, slot, slot])`, the last the first's own object, overflowed the stack.
- **`Subtract`, `Common` and `Fuse` of nearly coincident solids are right or fail** (kernel decision 5602; OCCT #1766):
  spheres of radius 100 1e-3 apart subtracted to nothing, a success, and their common was the whole first sphere. The
  subtraction now fails with `result.invalid`, saying why; the common is the lens.
- **A Boolean whose result's tolerance grew far past its inputs' says so** (kernel decision 5605): the warning
  `boolean.tolerance-grown` in the `Result`'s `Diagnostics` of `Add`, `Subtract` and `Common` (and raised to `Warnings`
  from the others), naming both tolerances: two spheres of radius 100 1e-3 apart have a common right only to 5e-4.
