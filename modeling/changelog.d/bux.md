### Fixed: a bent wire sunk into a ring wasn't joined to it (lane BUX, issue 207)

- **Fixed: `Add` of a curved round wire sunk part way into a `Torus` could give two solids and the sum of the volumes**, valid
  and with nothing said, and `Subtract` could take nothing off (kernel decision 84801). Both are now right.
- **A union, cut or split whose faces cross but aren't divided there now fails** (`boolean.section-edge-lost`; kernel
  decision 84802), where it could be returned as good before.
