- **Breaking: a silent result made right. `IsOnFace` and `ClassifyPoint` on a face no shell holds (a face alone, or a
  compound's loose faces) now read the point's distance from the face against the tolerance asked** (decision 89201).
  OCCT's solid classifier, which they used, walks only the faces of shells, so for a loose face it called a point on the
  face only within an edge's or vertex's own tolerance or within 1e-12 of the surface, whatever tolerance was asked: a
  point 1e-9 off a cylindrical face was off it at a tolerance of 1e-3, and at sizes of 1e4 and more a face's own points
  (`PositionAt`, its centre) could be off it from rounding alone. Now a point within the tolerance of the face, its
  boundary included, is on it (`ClassifyPoint` gives `On`), and any other point is `Out` (a face bounds nothing). A
  point within an edge's or vertex's own tolerance is still on. A compound of solids and loose faces is classified as
  before, with a point on a loose face `On`; solids and shells are classified as before. Where the test can't settle a
  point it falls back on the distance from the point to the face (`Distance`), and where that fails or is warned unproved
  either side of the tolerance, the result is the usual `measurement.classification-unknown`, never a guess. On a
  face with holes, a point by a seam or a hole's rim is placed by the side of the nearest edge, where OCCT's 2D
  classifier is unsure across a band as wide as 1e-2 on a large cylinder (decision 89203). Costs per point on a face
  already met: a plane, cylinder or torus about 1 to 3 µs (2 to 7 times faster than before), a holed plane about the
  same; a holed cylinder's points on it about 20 µs (up to 2.3 times), its worst case 0.1 ms where it was 0.1 s; a
  B-spline loft about 1.0 to 1.5 times at the median and 1.5 at the 95th percentile. Solids and shells are unchanged.
- An inward offset or shell of a solid with flat faces now says `offset.faces-meet` where two of its faces facing each
  other meet, far from the origin as near it (decision 89202). Its check carried a face's centre across to the face
  facing it and asked whether it landed on that face alone, which, by the fault above, was off it wherever rounding put
  the point more than 1e-12 off: a 10 × 10 × 1 plate turned and placed at (2e5, 1e5, 5e4), offset by -0.6, failed
  `modeling.offset-failed` ("Another kind of join may work"), and now fails `offset.faces-meet` saying they meet at 0.5.
