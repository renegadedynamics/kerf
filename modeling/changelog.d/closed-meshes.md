- **Exported meshes are closed wherever a part is placed** (the kernel's decision 4701, Swarf's request 47): a Join of
  parts moved before it, then turned, exported to STL, 3MF and glTF open along the edges where its faces' placements
  met. Every part is meshed as drawn and placed last, its faces sharing their edges' points.
- **The mesh exports' tolerance is a distance in millimetres** (the kernel's decision 4702, Swarf's request 16).
  **Breaking:** `StlExportOptions`, `ThreeMfExportOptions` and `GltfExportOptions` lose `LinearDeflection` and
  `AngularDeflection`, which were relative to each edge's size as build123d's, for `Tolerance`, the most a facet may
  stand off the surface in millimetres, and `Angle`, in radians; the defaults are 0.01 mm and 0.1 rad, where they were
  0.001 of each edge and 0.1. A caller writes `new StlExportOptions { Tolerance = 0.02 }`; one that passed a relative
  number multiplies it by the part's size, or keeps the default. Each takes a `Producer`, "Kerf.Modeling" by default,
  null for none, written as the file's mark (decision 4703): printable ASCII of at most 80 characters (an STL's not
  beginning "solid"), refused with `ArgumentException` as it is set. `ExportStl` of an assembly writes each part placed.
- **`ExportStep` and `Export3mf` in another unit write it** (the kernel's decision 4704, Swarf's request 40).
  **Breaking:** `StepExportOptions.Unit` and `ThreeMfExportOptions.Unit` are the unit the file is written in, the
  model's millimetres converted (a 10 mm box in inches holds 0.3937); they wrote the millimetres labelled as inches, a
  part 25.4 times too large. A caller who relied on the label moves nothing: the file is now what it says. An imported
  STEP file declaring no unit, or several, warns (`exchange.unit-missing`, `exchange.units-mixed`).
- **`ImportStl` reads a binary STL by its length, and refuses a corner that isn't finite** (the kernel's decision 4705,
  Swarf's request 39): `exchange.not-finite`, where a NaN was read, and `exchange.out-of-range` past 1e15 mm, where it
  threw. A STEP file whose parts declare no unit, or several, warns, naming them.
