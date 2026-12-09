- **A mesh short of its solid's volume by more than 5% says so** (the kernel's decisions 54001, 54002): `Triangulate`,
  `Tessellate` (to `Warnings`) and `ExportStl`, `ExportGltf` and `ExportThreeMf` (in their results) give the kernel's
  `mesh.volume-short` for a closed solid whose mesh holds noticeably less than it, as at the default deflection, a
  thousandth of the diagonal, a part thin against it can (a ruled loft of ellipses 5 × 0.5 over a ring of 100 is 12.8%
  short). The gallery's models and ordinary parts don't warn at the defaults. What a caller does: mesh finer where it's
  said, with the deflection the warning suggests.
