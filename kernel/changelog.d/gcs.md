### Fixed: a curve's least distance to a B-spline, Bézier or other sampled surface could be too great (lane GCS)

- **The curve/surface extrema now add the nearest pair where every extremum OCCT's search found is further than a pair
  already in hand** (decision 96201). OCCT refines its particle swarm's least sampled pair by looking for a zero of the
  distance's gradient, which from a start near a minimum at an end of the curve or a side of the surface can climb to a
  saddle or stop at the bound short of the minimum; and the swarm follows one basin. On random cubic curves against
  bicubic patches, 21 of 150 least distances were too great, by up to 2.37, two of them curves crossing the patch reported
  0.39 and 0.16 apart. Now none of them is. Callers that take the nearest extremum gain: `ExtremaCurveSurface`'s
  `LowerDistance` and nearest points, `DistanceShapeShape` on an edge and a face, the Booleans' edge/face intersector
  (touches and common parts it missed), and a curve's projection onto a surface (`CompProjectedCurve`), which gave up as
  "too far" from the wrong least distance.
- **Nothing else changes where OCCT was right:** its extrema are kept bit for bit and in order; a nearer pair is added
  after them.
