### Fixed: `Sweep` could run out of memory checking its result (lane FHM)

- **Fixed: `Sweep` round rounded corners could take gigabytes or never come back** where a long flat side of it lay beside a small
  corner (kernel decision 84701): a thin gutter round a gentle bend, or a rectangle with one side close to the path. The
  check of the result now takes little memory whatever the sizes, and is faster on most sweeps. `Loft` uses the same check.
- **Every other answer is the same.** A shape too crowded for the check to finish is now refused, saying so, never passed as
  sound (kernel decision 84703).
