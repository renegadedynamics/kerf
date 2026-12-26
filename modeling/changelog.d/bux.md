### Fixed: a wire sunk into a ring, or through it, wasn't joined to it (lane BUX, issues 207 and 224)

- **Fixed: `Add` of a curved round wire sunk part way into a `Torus` could give two solids and the sum of the volumes**, valid
  and with nothing said, and `Subtract` could take nothing off (kernel decision 84801). Both are now right.
- **Fixed: a straight wire through a `Torus` could be left out of the union, or its hole not cut**, where the ring's seam runs
  through the crossing; and with a second wire that was joined, nothing was said (kernel decisions 84801, 84804 and 84805).
- **A union, cut or split whose faces cross but aren't divided there now fails** (`boolean.section-edge-lost`; kernel
  decision 84802), where it could be returned as good before. If one of yours does, its earlier result was most likely
  wrong: compare its volume with what you expect, then see the upgrade note in the kernel's changelog: move one part
  a little where the message says the faces cross, or heal a loosely toleranced import first.
- **A Boolean can carry a new warning, `boolean.section-edge-undecided`**, where what may be missing is too thin to tell.
