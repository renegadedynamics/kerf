- **`Loft` of sections whose last is the first (a ring) builds where it killed the process** (kernel decision 5601; OCCT
  #1783): `Loft([slot, circle, slot, slot])`, the last the first's own object, overflowed the stack.
- **`Subtract`, `Common` and `Fuse` of nearly coincident solids are right or fail** (kernel decision 5602; OCCT #1766):
  spheres of radius 100 1e-3 apart subtracted to nothing, a success, and their common was the whole first sphere. The
  subtraction now fails with `result.invalid`, saying why; the common is the lens.
