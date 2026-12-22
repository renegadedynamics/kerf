### Added: a proof that a face neither folds nor crosses itself (lane SFP)

- **`Surfaces.Folds(Face)` and `Surfaces.Folds(Surface, bounds)`** prove a face's surface over its parameter box
  (decision 93001). The result, `SurfaceFoldProof`, is `Proved`, `Folds` (its normal seen to vanish and turn back
  across), `CrossesItself` (a point confirmed on two separate parts of it, to 5e-14 of its size) or `NotProved`, with
  where and why.
  - It never says `Proved` wrongly: a fold or a crossing anywhere, however small or near the boundary, keeps it from
    being proved. That includes a flat bow-tie and a pinch on what a sample would take as a row.
  - Seams of closed faces and poles (a sphere's) are proved across. A box wider than a period, or outside the surface,
    is not proved.
  - The work is bounded, and the proof can be cancelled.
  - A 900-patch surface of degree 9 is proved in about 20 ms.
- The sampled check that kernel lofts and sweeps use is unchanged.
