- **`ImportBrep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 5100 to
  5106, Swarf's request 70). It passed neither its limits (but the bytes) nor its token to the kernel's read, which
  ignored Cancel; it passes both now. **New: `ImportLimits.MaxPlacementItems`**, 2,000,000 by default, the items a BREP
  file's table of placements makes, and **`ImportLimits.MaxWalkSteps`**, 200,000,000, the steps of the read's walks
  where the file lists shapes, curves or faces many times over; `ImportLimits.MaxExpandedShapes` now also bounds the
  copy of a BREP shape whose root placement has a scale. Past any of them, `exchange.limit-exceeded`, naming the limit
  as `ImportLimits` has it. A BREP placement that isn't rigid (a shear, a scale that differs along its axes) is refused
  with `exchange.malformed` rather than squared up, as is one holding an item to a power past the 2,147,483,647 an
  item holds (each item is counted by its power's bits, so any power an item holds is read), and a root scaled past what
  the geometry holds is a failure, not an exception. **Breaking:** `ImportLimits`' constructor gains two
  parameters, `MaxPlacementItems` and `MaxWalkSteps`, with their defaults: source that calls it compiles unchanged, and
  a program built against the old constructor is built again (binary); a deconstruction of `ImportLimits` gains the two
  too (source). BREP data past the new limits, or holding a placement that isn't rigid, which was read, is refused.
