### Fixed: mirrored placements and open solids (issues 109 and 110, lane SWI2)

- **`Moved`, `Located` and `placement * shape` with a placement that mirrors give a sound part** (kernel decision 82904), with
  the original's volume, not its negative: the faces are mirrored, as `Mirrored` mirrors them. Tags and what made each face are
  kept. The copy's geometry is its own, no longer shared with the original.
- **`Volume`, `Center` and the moments of a solid whose openings face each other fail** (kernel decision 82903), such as a pipe
  without its ends, where they gave a figure; as those of a solid open on one side did. Unsewn faces that meet still have a volume.
