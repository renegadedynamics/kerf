### New: a proof that a face neither folds nor crosses itself

- **`Surfaces.Folds(Face)` and `Surfaces.Folds(Surface, bounds)`** (decision 93001) prove a face's surface over its
  parameter box. The result, `SurfaceFoldProof`, is `Proved`, `Folds`, `CrossesItself` or `NotProved`, with where and why.
  It never says `Proved` wrongly: a fold or a crossing anywhere, however small or near the boundary, keeps it from being
  proved, and its rounding is bounded rigorously (98201, 99002). Seams of closed faces and poles are proved across; a box
  wider than a period, or outside the surface, is not proved. The work is bounded, and a cancel throws
  `OperationCanceledException` (97502). A 900-patch surface of degree 9 is proved in about 20 ms.

### Changed: proofs count their own rounding rigorously

- **The ray proof behind point classification and the cones behind the Booleans' tangential-contact check bound their
  rounding** (decision 97701), where they used margins chosen as many times a typical rounding: extreme rational
  weights, knots very close together and lines far from the origin are covered. A ray that grazes such a face is said
  unproved and another is tried, never a wrong side. `kernel/docs/proof-inventory.md` lists every proof, what it claims
  and how it treats rounding.
