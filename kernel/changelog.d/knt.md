### Fixed (lane KNT)

- **Smooth B-splines (degree 5 and up with simple knots) are sampled on every knot span** (decisions 83401, 83402). Their
  adaptors call them CN whole, as OCCT's do, and give one interval however many spans they have, so code that samples
  each interval looked at a curve of 200 spans in a few places. The measure of an edge's distance from its faces read 0
  where the two were 0.0055 apart, and `SameParameter` stated a tolerance under it; a fillet could take an edge's bend,
  and the tangency of its faces, from too few places; and a bumped surface could be taken for a plane. The adaptors' answers about continuity are unchanged. Splines of degree 4 and less, and
  single-span ones, give the same results at the same cost.
- **A loft between sections with such a spline, cut on one and whole on the other, matches them where they are cut**
  (decision 83403). It could cut a corner far from its place and give a wall 0.07 off and a volume 0.1% out, or an extra
  face, valid and with no warning: the edge's length and a wire's centre were taken from too few points.
- **Cost**: the measure on a smooth spline of many spans takes at degree 5 about what a degree 4 spline
  of as many spans always took, 0.22 ms rather than 0.007 for a curve of 200 spans, and up to about 8 times that at
  degree 25. Reading or sewing a part with such edges takes 2 to 4 times as long, by some milliseconds a part. Whether a
  spline surface is a plane is settled from its poles where they prove it (decision 83404), in about 2 ms at 600 by 600
  spans; one a little over the tolerance, or an offset of one, takes up to seconds, as at degree 4.
- **Known limits**: the lengths some of the kernel's own algorithms take of such a spline (fillet spines, sewing; no longer lofts) can be
  up to 2% out at 200 spans, as before; the public lengths are right. `TangentialDeflection` and
  `QuasiUniformDeflection` can still pass by a bump a few spans wide on an otherwise straight spline, of any degree.
