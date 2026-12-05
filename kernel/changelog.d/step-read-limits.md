- **A STEP read is bounded by what the data makes it do, and hears Cancel throughout** (decisions 7001 to 7007, Swarf's
  request 70). Data of a few kilobytes placing a shared assembly in a shared assembly many deep (52 KB, 11 million nodes:
  6.5 s and 4 GB; 25 KB of mapped items: 154 s and 14 GB) is refused in about 0.25 s and 3 MB, however its records are
  spelt (short names, subtypes of `MAPPED_ITEM`, padded entity numbers), as Kerf counts the nodes of the model it will
  build, over the shared structure, before building any. **`ReadLimits.MaxNodes` now bounds STEP too** (it was glTF's
  alone), 1,000,000 by default: the model's nodes, each shared assembly or part counted at every place it is placed;
  past it, `exchange.limit-exceeded` with the `count` and the `limit`. **New: `ReadLimits.MaxExpandedShapes`**, 2,000,000
  by default: the sub-shapes a read copies to give a mapped item or a placement a scale (each counted at every place it
  is used), counted before each copy; past it, the same failure (28 KB of scaled mapped items made 100,000 boxes in 20 s
  and 7.5 GB; now refused at 2.6 s). Files within the limits read as before to the bit (OCCT's 336 STEP test files
  compared, every coordinate), faster where they share: a million-node assembly reads in 0.25 s and 3 MB, not 1 s and
  359 MB, and products given one shared representation read it once (6.2 s and 3.5 GB for six of them on 111,111
  mapped boxes, now 0.24 s). Cancel is heard within tens of milliseconds where it waited seconds. **Breaking:** a STEP
  model of more than a million nodes, which was read, is refused: a caller reading larger assemblies raises `MaxNodes`;
  and the model holds one node for a shared assembly or part, in every place it is placed (the same in value;
  `ReferenceEquals` of two placings' children is now true), so a caller that kept something by node identity keys it
  by path instead.
- **`Step.Read` no longer throws on damaged data** (decision 7005): a colour, name, validation property or layer whose
  records refer to one missing, of the wrong kind or in a ring (about 1 in 50 of Swarf's mutations of OCCT's files threw
  a `NullReferenceException`, and an overriding style overriding itself overflowed the stack and ended the process) is
  passed over and named in `exchange.entity-skipped`, and the shapes are read; any other fault of the reader's own is a
  failed `Result` with `engine.fault`, never an exception.
