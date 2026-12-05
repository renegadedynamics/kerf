- **`ImportStep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 7001 to
  7007, Swarf's request 70): `ImportLimits.MaxNodes` now bounds a STEP file's nodes (each shared assembly or part
  counted at every place it is placed, before any is built), and the new `ImportLimits.MaxExpandedShapes`, 2,000,000 by
  default, the sub-shapes copied to give a mapped item a scale; past either, `exchange.limit-exceeded`. A file of a few
  kilobytes that places a shared assembly in a shared assembly many deep is refused in a quarter of a second, where it
  took seconds to minutes and gigabytes. **Breaking (binary):** `ImportLimits`' constructor gains a sixth parameter,
  `MaxExpandedShapes`, with its default; source that calls it compiles unchanged and gets the default, and a program
  built against the old constructor is built again. `ImportLimits.MaxNodes` now refuses a STEP file of more than a
  million nodes, which was read: a caller reading larger assemblies raises it. Damaged STEP data no longer throws
  from `ImportStep`: a damaged colour, name or property is left out and named in `exchange.entity-skipped`.
