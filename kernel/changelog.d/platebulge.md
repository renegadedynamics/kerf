- **Breaking (a silent result made loud):** `Surfaces.Fill` fails `construction.fill-undetermined`, carrying the face,
  where its boundary doesn't determine its plate: on or near a circle or other conic at the default degree 3 (on or
  near a line at degree 2), the plate's free polynomial is left to rounding, and the face fails where it leans on it by
  more than ten times `Tolerance3D` across itself. OCCT returned such faces as done; a saddle ring over a circle had its
  middle 12.7 below the ring, where symmetry puts it at 0. A flat circle, or a symmetric ring, which doesn't pull the
  plate that way, still fills. The failure's values are `realized` (how far the face lies along the free polynomial),
  `spread` (how far another surface as good lies from it, at least), `tolerance` and `allowed`. To fill such a boundary, set `FillOptions.Degree = 2`, or add a tangency along an edge or a point
  inside (decisions 89001, 89002).
