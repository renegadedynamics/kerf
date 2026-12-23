### Fixed

- **A loft to a point follows a rail wherever it leaves the section** (kernel decision 83301). One that met it between two corners was
  left out, 2.86 mm from the loft in one case, and its report said a `Deviation` of 0. **Such lofts change**: they now run
  through the rail. The same goes for tags on a loft from one section to a point. A lone rail on a section without corners (a
  circle) reaches half way round it there too, as between two sections; where it met the circle's seam it reached all round.
- **A rail the loft doesn't run along is refused, never reported as followed** (kernel decision 83302): `modeling.loft-inexact`, with
  how far off the nearest edge starts.
