### Fixed: parts far from the origin (lane FAR)

- **Fixed, for parts far from the origin** (kernel decisions 83011 to 83019): parts made by `Add` and `Subtract` of parts
  placed 100 m off and more mesh again; a part's principal moments and `Bounds` are right however far off it was drawn;
  `IsValid` doesn't refuse a sound part placed kilometres off; and `ExportStep` keeps every digit of its coordinates.
- **New warning, `exchange.precision-lost`:** `ExportStl` and `ExportThreeMf` say when a part is so far off that the
  format's seven digits spoil its mesh. Write the part near the origin, or as STEP. `ExportGltf` needs no warning: a part
  far from its own origin is written near it, with the distance on its node.
- **The guide** says how `placement * frame` differs from moving a frame with a part (`frame.Transformed(placement.Transform)`),
  and that a viewer's buffers are in single precision: triangulate a far part without its placement.
