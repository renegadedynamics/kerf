### Fixed: a point's nearest point on a B-spline, Bézier or offset surface could be a far one (lane EXT)

- **The point/surface extrema now add the nearest point where every extremum OCCT's search found is further than a
  point of the surface already sampled** (decision 94801). OCCT refines each sampled minimum by looking for a zero of the
  distance's gradient, which from a sample near a minimum on the surface's parameter boundary can climb to a saddle or
  stop at the boundary short of the minimum. The nearest point was then a far one: on a fillet's corner filling, 1.7e-3
  away where the surface passes within 1.5e-11; on the oracle's random surfaces up to 9 units further than the nearest.
  Every caller that takes the nearest extremum gains: `Surface.Project`/`TryProjectNearest`, `Face.NormalAt(point)` and
  `PlacementAt(point)` in Kerf.Modeling, the Boolean's vertex-on-face and point-in-face tests and tolerances, face
  classification by a point's foot, and the measures of fillings and offsets.
- **Nothing else changes.** Where OCCT's nearest extremum was right, the extrema are OCCT's, bit for bit; where a nearer
  point is found it is added after OCCT's, so their order and the ones a caller reads by index are kept. The oracle
  compares every value as before and checks each added point apart from native (on the surface, in the range, nearer than
  native's nearest): 227 of 2,186 random projections through `ExtPS`, 201 through `ProjectPointOnSurf`, and 3 of 18,678
  points on the corpus's faces.
- **A fillet corner's end projected onto an extended face reads the nearest projection, and fails loudly where there is
  none** (decision 94802). OCCT read the first extremum, unchecked, and kept stale parameters where the search wasn't
  done. On the fillet corpus the path runs three times, each with one extremum: statuses are unchanged. A corner
  OCCT would build from those unverified parameters now fails (`NotDone`) instead.
- **How common the far foot was:** for points just outside a face's parameter box, near its boundary, native's nearest
  was the far one in most cases tested (23,009 of 24,060 on one Bézier patch, e.g. 1.905e-4 for a point 1e-4 from the
  corner), so tolerance tests near a face's edges (`IsValidPointForFace` among them) could answer wrongly before.
- **ShapeAnalysis's `ValueOfUV` keeps native's answer unless the nearer foot's is nearer** (decision 94803): it refines
  from OCCT's nearest extremum as well as from the added one, so it is never further than before (at 3 corpus points it
  is nearer, by up to 2.7e-6; elsewhere native's).
- Not changed: the curve/surface extrema (`GenExtCS`) share the defect (15 of 150 random curve/patch pairs gave a least
  distance up to 2.17 too far); a follow-up.
