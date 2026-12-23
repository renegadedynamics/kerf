### New

- **A closed loft that must twist back says so** (kernel decision 83303): `modeling.loft-ring-twists-back`, a warning,
  where the last gap of a `Closed` loft turns over 10° further than its two sections would alone, with both twists: four
  squares each 22.5° further round twisted back 67.5° in the last gap, which lost a fifth of its volume, and nothing
  said so. The loft is as it was.
- **`Thicken` says where faces meet at a corner it doesn't join** (kernel decision 83304):
  `modeling.thicken-corner-not-joined`, a warning with the edges, a point, and the gap outside the corner or how far the
  slabs' ends stick out inside a sharp one. The result is as it was.
- **`Offset` says where a sketch's faces grow into each other** (kernel decision 83308):
  `modeling.offset-faces-overlap`, a warning with the faces, the area they share pair by pair, and that of the gaps an
  outline closed round. The dot and stem of an i did so, and the gap an e's mouth closes round, which is a face, not a
  hole. The result is as it was. A sketch with a great many such pairs is told the least there is.

### Fixed

- **A loft to a point follows a rail wherever it leaves the section** (kernel decision 83301). One that met it between
  two corners was left out, 2.86 mm from the loft in one case, and its report said a `Deviation` of 0. **Such lofts
  change**: they now run through the rail. The same goes for tags on a loft from one section to a point. A lone rail at
  a smooth place of the section (a circle, or where a rounded rectangle's side runs on into its corner) reaches half way
  round it there too, as between two sections; where the section already had a joint or its seam there, it reached all
  round.
- **A rail the loft doesn't run along is refused, never reported as followed** (kernel decision 83302):
  `modeling.loft-inexact`, with how far off the nearest edge starts.
- **`Offset` of a sketch keeps every side and closes every corner, whatever order its edges are given in** (kernel
  decisions 83306 and 83307). A profile with a Bézier or B-spline side could lose it, or come out with a gap as wide as
  the distance, and be called valid. Such results change; what can't be made whole is refused, `offset.incomplete`. With
  `JoinKind.Intersection` such profiles now offset outwards too, where they mostly failed. A few inward offsets that
  were right are refused too. **Still wrong with nothing said, as before:** a sketch offset inwards until a hole closes
  round part of it loses that part (a plate with a C cut out of it, by more than half the C's mouth, loses what is
  inside the C); and with `JoinKind.Intersection`, a corner of arcs whose circles don't meet past it, which has no sharp
  corner to make, can be off by a good part of the distance.
- **`ExportStl` and `ExportThreeMf` warn of an open surface, and `ExportGltf` draws one from both sides** (kernel
  decision 83305): `exchange.surface-not-closed`. Closed solids are written as before.
