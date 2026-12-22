### Changed

- **Fixed: `Subtract` could run without end, deaf to cancellation, on a small round hole through the rounded rim of a
  large thin ring** (kernel decisions 89401, 89402). It now finishes in seconds with the right result, and stops within
  a fraction of a second of `Cancellation` being asked.
