### Fixed (lane KNT)

- **Smooth B-splines (degree 5 and up with simple knots) are sampled on every knot span** (decisions 83401, 83402). Their
  adaptors call them CN whole, as OCCT's do, and give one interval however many spans they have, so code that samples
  each interval looked at a curve of 200 spans in a few places. The measure of an edge's distance from its faces read 0
  where the two were 0.0055 apart, and `SameParameter` stated a tolerance under it; the kernel's internal lengths were up
  to 2% out; a fillet could take an edge's bend, and the tangency of its faces, from too few places; and a bumped surface
  could be taken for a plane. The adaptors' answers about continuity are unchanged. Splines of degree 4 and less, and
  single-span ones, give the same results at the same cost.
- **Cost**: the measure on a smooth spline of many spans now takes what a degree 4 spline of as many spans always took:
  0.22 ms rather than 0.007 for a degree 5 curve of 200 spans, 1.9 ms rather than 0.011 for a degree 9 one of 1,000.
- **Known limit**: `TangentialDeflection` and `QuasiUniformDeflection` can still pass by a bump a few spans wide on an
  otherwise straight spline, of any degree.
