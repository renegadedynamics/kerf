- **`ImportBrep` bounds the sub-shapes a BREP file's table lists** (the kernel's decision 6201). **New:
  `ImportLimits.MaxSubShapes`**, 10,000,000 by default: every shape each entry of the table lists as part of it, in
  every entry, counted as the table is read, before each is built; past it, `exchange.limit-exceeded` naming
  `ImportLimits.MaxSubShapes`. A shell naming one face 20,000,000 times, a few hundred kilobytes zipped, held 4 GB.
  Cancel is heard within one entry of the table. A root placed with a scale is read with the kernel's warning
  `exchange.root-scaled`, giving the `scale` (decision 6205), and nothing is written to the console (decision 6204).
  **Breaking:** `ImportLimits`' constructor gains a parameter, `MaxSubShapes`, with its default: source that calls it
  compiles unchanged, and a program built against the old constructor is built again (binary); a deconstruction of
  `ImportLimits` gains it too (source). BREP data listing more than 10,000,000 sub-shapes, which was read, is refused.
