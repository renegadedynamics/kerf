### New: faces split by curves or shapes, a sheet extended, a face untrimmed (lane SUR)

- **New: `Kerf.Features.FaceSplits.SplitFaces(shape, faces, by)`** (decision 189501): some of a shape's faces divided by
  curves lying on them or by another shape's faces. Every piece of the cut must have two different pieces of its face
  beside it, their areas must sum to the face's, and a solid must keep its volume; anything else is refused.
  New codes: `feature.not-split`, and the warning `feature.face-not-split`. A crossing that the kernel's section loses
  between free-form faces is looked for from the surfaces alone, found again from smaller pieces, or refused (189504).
- **New: `Kerf.Construction.SurfaceExtend.ExtendSheet(sheet, edge, distance)` and `.UntrimFace(shape, face, holes)`**
  (decisions 189502, 189503): a sheet carried on along its surface past a free edge, and a face's holes filled along its
  surface. New codes: `construction.extend-failed` and `construction.untrim-failed`.
- **Pieces that meet along a seam are made one face** in the surface's parameters, their edges' curves moved by whole
  periods, for these operations alone; `Split` and the Booleans are as they were.
- **No result of an existing operation changes, and none takes longer:** nothing they run was altered.
