- **Breaking: a silent result made right. `IsOnFace` and `ClassifyPoint` on a face no shell holds (a face alone, or a
  compound's loose faces) now read the point's distance from the face against the tolerance asked** (decision 89201).
  OCCT's solid classifier, which they used, walks only the faces of shells, so for a loose face it called a point on the
  face only within an edge's or vertex's own tolerance or within 1e-12 of the surface, whatever tolerance was asked: a
  point 1e-9 off a cylindrical face was off it at a tolerance of 1e-3, and at sizes of 1e4 and more a face's own points
  (`PositionAt`, its centre) could be off it from rounding alone. Now a point within the tolerance of the face, its
  boundary included, is on it (`ClassifyPoint` gives `On`), and any other point is `Out` (a face bounds nothing). A
  point within an edge's or vertex's own tolerance of that edge or vertex is still on, even where that is wider than the
  tolerance asked (a face made by `ToSplines` at 1e-3 has edges of tolerance 3.5e-4). A compound of solids and loose
  faces is classified as before, with a point on a loose face `On`; solids and shells are classified as before, and so
  is a face wrapped in a shell of its own: `IsOnFace` on a one-face shell keeps the old test, so it and the same face
  alone can differ by up to the tolerance. Where the test can't settle a point the result is the usual
  `measurement.classification-unknown` (a failed result, `ClassifyPoint`'s `Unknown`), never a guess: the distance from
  the point to the face isn't asked, as it misses a point of the face next to its boundary (decision 89204). An infinite
  tolerance holds every point at a finite distance, a negative one is taken as none, and NaN throws
  `ArgumentException`. A tolerance finer than four units in the last place of the point's coordinates (1e-7 at 3e9)
  leaves a point by the face undecided rather than off, as rounding there can't tell its distance from the tolerance.
  An INTERNAL edge has the face on both sides and an EXTERNAL one bounds nothing. On a face whose boundary isn't an iso line of its surface (a cylinder or loft cut slanted, a
  hole), or by a seam, a point near the boundary is placed by the side of the nearest edge, where OCCT's 2D classifier
  is wrong across its polygons' sag and unsure across a band as wide as 1e-2 on a large cylinder (decision 89203).
  Costs per point on a face already met, interior points: a plane, cylinder or torus about 1 to 3 µs (3 to 6 times
  faster than before), a holed plane or holed cylinder about the same or faster, a B-spline loft about 20 µs (8 times
  faster: a sampled surface's extrema now refine only the minimum from the nearest point of a tree of its grid). Points
  by the edges of trimmed faces: their totals fall (to a tenth or less on most, the base's worst calls of 0.1 to 0.4 s
  gone), but the median rises where the base was quickest and wrong: a cylinder cut slanted from about 1.6 to 2.7 µs to
  4 to 10 µs, a cone by its apex from about 1 µs to 6 µs, a loft cut slanted at 1 from about 30 to 150 µs with
  tolerance 1e-7 (it is searched, where the base asked the distance). Solids and shells are unchanged.
- An inward offset or shell of a solid with flat faces now says `offset.faces-meet` where two of its faces facing each
  other meet, far from the origin as near it (decision 89202). Its check carried a face's centre across to the face
  facing it and asked whether it landed on that face alone, which, by the fault above, was off it wherever rounding put
  the point more than 1e-12 off: a 10 × 10 × 1 plate turned and placed at (2e5, 1e5, 5e4), offset by -0.6, failed
  `modeling.offset-failed` ("Another kind of join may work"), and now fails `offset.faces-meet` saying they meet at 0.5.
