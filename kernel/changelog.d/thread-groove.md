- **A point near a B-spline or Bézier face is classified on its side: the solid classifier can no longer miss where its
  line crosses such a face** (decision 9501; Swarf's request 43; the owner's "wrong must be loud"). The classifier reads
  the nearest crossing of a line from the point with the solid's faces, and found a free-form face's crossings from a
  polyhedron of it; a line grazing a thin face (a thread's flank, at 5°) passed between its facets, the crossing was
  missed, and the point was put on the wrong side. Each B-spline or Bézier face's crossings nearer than the one that
  decided are now proved from the surface's poles (Bézier patches halved until each is clear of the line or shown to
  cross it once, then Newton's method). **Behaviour changes, each a wrong answer that is now right:** on a plate tapped
  M5 (faces ruled between helices, as Swarf cuts a thread), `ClassifyPoint` of a point 0.01 into the groove was IN and
  is OUT, and one exactly on a flank was OUT and is ON; `Common` of the plate and a bolt through it with a 0.1 gap
  failed ("The common's result is wrong: it's empty, but the point … and others are inside both inputs") and now
  succeeds, empty, and `Cut` likewise. **New answer:** where every line the classifier tries touches such a face too
  closely to prove (tangent to it, or lying in it), `ClassifyPoint` and `Classify` return `Containment.Unknown`, where
  before they gave an answer that might be wrong; a point outside a solid's box is still `Out`. No test Kerf runs
  reaches it. **Cost,** measured: nothing on solids of planes and quadrics; on B-spline solids up to 27% more bytes per
  point classified (a helical thread of 174 faces), times within noise to +9%; the Booleans of a tapped plate and its
  bolt within 6%, or, where they were refused, +38% bytes for the right result. Faces of other free-form kinds (offset,
  extrusion, revolution) are classified as before. No public API changes.
