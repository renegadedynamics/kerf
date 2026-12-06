- **`ImportStep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 7001 to
  7008, Swarf's request 70): `ImportLimits.MaxNodes` now bounds a STEP file's nodes (each shared assembly or part
  counted at every place it is placed, before any is built), and the new `ImportLimits.MaxExpandedShapes`, 2,000,000 by
  default, the sub-shapes copied to give a mapped item a scale; past either, `exchange.limit-exceeded`. A file of a few
  kilobytes that places a shared assembly in a shared assembly many deep is refused in a quarter of a second, where it
  took seconds to minutes and gigabytes, and one past the kernel's own guards on a shape is refused whole, where it
  gave "Nothing was read or written" or a near-empty model. A file past a limit is said to be past the import's limits,
  naming the limit as `ImportLimits` has it ("Could not import STEP data: it is past the import's limits. … more than
  the limit of 1000000 (ImportLimits.MaxNodes)…"), where it said "it isn't readable STEP data" and named the kernel's
  `ReadLimits`. **Breaking:** `ImportLimits`' constructor gains a sixth parameter, `MaxExpandedShapes`, with its
  default: source that calls it compiles unchanged and gets the default, and a program built against the old
  constructor is built again (binary); a deconstruction of `ImportLimits` (`var (bytes, entities, depth, triangles,
  nodes) = limits`) no longer compiles, as `Deconstruct` gains the sixth too: add it (source).
  `ImportLimits.MaxNodes` now refuses a STEP file of more than a million nodes, which was read: a caller reading larger
  assemblies raises it. Damaged STEP data no longer throws from `ImportStep`: a damaged colour, name or property is
  left out and named in `exchange.entity-skipped`.
