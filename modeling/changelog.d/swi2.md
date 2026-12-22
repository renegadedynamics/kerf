### Fixed: mirrored placements and open solids (issues 109 and 110, lane SWI2)

- **`Volume`, `Center` and the moments of a solid whose openings face each other fail** (kernel decision 82903), such as a pipe
  without its ends, where they gave a figure; as those of a solid open on one side did.
