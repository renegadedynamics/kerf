### Added: `SewOptions.RefitEdges` (lane patch-seam)

- **`SewOptions.RefitEdges`**, false by default: `HealingOperations.Sew` fits an edge again, closer, where its own fit left the
  edge further from its faces than the tolerance asked, though the two edges sewn meet (an arc and a rational B-spline of the
  same arc, say). It can take several times as long. Without it, sewing gives what it gave (decisions 95351 to 95354).
