- Results change: silent wrong results now fail. A Boolean of solids (`Subtract`, `Intersect`, `Fuse`, `-`, `&`, `+`)
  whose kernel result lost an edge where the inputs' faces cross is made again as the kernel makes a checked one, and fails
  with `boolean.section-edge-lost` if none of those ways keeps it, where it was a success with a piece missing: a thin
  bowl's rim (an offset or turned shell) cut by a box whose top lies in the rim's plane, tilted 0.001 degree across the
  rim's seam, lost the sliver above the rim (kernel decisions 89101 and 89102).
