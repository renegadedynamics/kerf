### Changed: a loft through coaxial circles is one face round, on its exact surface (lane LOC)

- **Breaking (face counts): a loft whose sections are circles on one axis, each band straight along the loft (two
  circles, or a `Straight` loft of circles), has one side face round on the exact cylinder or cone, with a seam line**
  (decisions 94601, 94602, 94604), as OCCT's ThruSections and other CAD systems make it, where 0.12.0 cut it into two
  faces at least (decision 2712); each section's edge is its circle, holes of such sections too. A loft of two circles
  has 3 faces, 3 edges and 2 vertices (4, 6 and 4 in 0.12.0), and a box cut from it takes a fifth of the time. Swarf's
  saved models that name such a loft's faces or edges by index need to be made again.
- Other loops without corners (ellipses, offset circles, closed splines, smooth lofts of coaxial circles, whose exact
  surface would be a surface of revolution: a Boolean on it can cost three times as much) can be joined into one B-spline face exactly
  (each step the same surface, no fitting, smooth across), but that is held back in 0.13.0 (decision 94603): the
  kernel's shell can't yet open some such faces with `Hollow`, so they keep 0.12.0's faces.
- `LoftReport.LateralFaces` (new, `LoftLateralFaces`: `Split`, `Joined`, `Revolved`) says which happened, and
  `HoleChain.LateralFaces` for each hole. `LateralFaceCount` is 1 where the faces are one round.
- New info `modeling.loft-faces-split`: a loft whose joined faces didn't make a valid result is made split, and says so.
- The pairing warning `modeling.loft-pairing-approximate` now says where as "between joined points N and N + 1 … of the
  width between them" (was "in face N … of the face's width").
