- **Breaking (a silent result made loud):** `Surfaces.Fill` fails `construction.fill-undetermined`, carrying the face,
  where its boundary doesn't determine its plate: on or near a circle or other conic at the default degree 3 (on or
  near a line at degree 2), the plate's free polynomial is left to rounding, and the face fails where it leans on it by
  more than ten times `Tolerance3D` across itself. OCCT returned such faces as done; a saddle ring over a circle had its
  middle 12.7 below the ring, where symmetry puts it at 0. A flat circle, or a symmetric ring, which doesn't pull the
  plate that way, still fills. The failure's values are `realized` (how far the face lies along the free polynomial),
  `spread` (how far another surface as good lies from it, at least), `tolerance` and `allowed`. To fill such a boundary, set `FillOptions.Degree = 2`, or add a tangency along an edge or a point
  inside (decisions 89001, 89002).
- **Breaking (results change, now rotation-invariant):** the plate behind `Surfaces.Fill` and fillet corners where
  three or more edges meet takes its radial kernel over one length in u and v, where OCCT stretched each axis to the
  points' box, so a plate no longer depends on how its parameter plane is turned. Fillet corners move slightly; long
  or narrow fills change shape most (an ellipse's degree-2 saddle middle moved from 0 to -2.03, the rotation-invariant
  plate's). Results no longer match native OCCT's to the bit (decision 89005).
- **Breaking (a silent result made loud):** a fill whose plate is singular to working precision, and whose
  regularised solution misses its constraints past `Tolerance3D`, fails `construction.fill-ill-conditioned` (values
  `residual`, `tolerance`); OCCT returned it. A fillet corner whose plate misses past the tolerance it widens to fails
  as a corner the fillet couldn't build (decision 89006).
- **Breaking (a silent result made loud):** a plate of degree 3 or more refuses a joint of two C0 boundary edges
  that goes on straight in the plate's parameters (on the initial surface, given or computed) within tolerance while
  the edges bend apart there: a smooth plate has no finite-energy answer. `Surfaces.Fill` fails
  `construction.fill-slope-kink` (values `bend`, `turn`, `spacing`, `tolerance`); the engine's `MakeFilling`, DrawLite
  and ChFi3d corners with sharp G0 sides report not done. Fill it at degree 2, give the edges a tangency, or smooth the
  joint. The check is narrow: a joint that turns a little more passes, however steep the surface it forces
  (decision 89007).
- `Surfaces.Fill` warns `construction.fill-unmeasured`, and fills, where its plate can't be measured for how well the
  boundary determines it; a diagnostic's `spread` is left out when unbounded (decision 89002).
