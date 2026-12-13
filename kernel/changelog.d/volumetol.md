- **Results change: were wrong. The volume, area, centre and moments of a shape whose edges' tolerances grew are right,
  and the same whatever point they're taken about** (decisions 90401 and 90402). A face is integrated within its curves
  on its surface; where a Boolean or split grew an edge's tolerance, the two faces' boundaries along it part by up to that
  tolerance, the faces don't close, and the figure moved with the point it was taken about. A plate of 20 by 20 holes at a
  scale of 1e-3, split, cut or intersected by a tilted plane (edges 1.85e-5), gave pieces 5e-4 to 9e-4 low, its area
  2.6e-5 high and its centre 7.6e-5 of its size out, all successes. Each edge use above 1e-7 is now closed by the strip
  from the face's boundary to the edge's curve, integrated to the tolerance asked. Shapes whose edges are within 1e-7
  measure as before, to the bit; the Boolean check's figures and cost are unchanged.
- **Results change: were wrong. `IntegrateVolume` (and `Measure`/`MassProperties` of volume) of a shape holding a solid
  or a closed shell beside faces that don't close fails `measurement.accuracy-unconfirmed`** (decision 90403). NIST's
  CTC-05 imports as its solid and a loose face; the face's cone about the origin was counted, 1.06% of the part
  (12,828,983.9 for 12,694,908.9). A shape of open faces or shells alone keeps OCCT's convention, as before.
- **Results change: were wrong.** In a shape under 1 across, a face's curves on its surface that end apart at a vertex by
  more than 1e-7 of the shape's size are joined, at any vertex, as decision 2257 joins them past 1e-7 at a vertex whose
  tolerance grew (decision 90401): at a scale of 1e-3 a common of two cylinders, its curves ending 4.8e-8 apart, measured
  2.9e-6 off. Shapes from 1 across measure as before, to the bit.
