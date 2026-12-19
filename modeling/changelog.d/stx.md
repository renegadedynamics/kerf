### Fixed

- **A joined loft exported to STEP and imported again was another solid, silently** (kernel decisions 95701, 95702): a
  loft joined round its loop has a rational side face whose weights end in another ratio than they start, and the
  kernel's STEP reader rebuilt its last span as though they agreed (6583.89 for 6470.58, +1.75%). It now reads it as
  written. The kernel's simplify, merging such a face across its seam, no longer rebuilds it that way and reports the
  result as not valid rather than giving another solid.
