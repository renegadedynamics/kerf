- **Reference points** (decisions 84001 and 84002; the guide's section 3, "Wireframe"): `ReferencePoints.Along(edge or
  wire, fraction)` by arc length (0 and 1 the ends exactly), `Between(curve, from, to, fraction)` either way along an
  open curve and across a closed one's start, `OnFace(face, u, v)` (fractions of the
  parameter box, checked inside the trimmed face), `Cylindrical` and `Spherical` about an axis (quarter turns and poles
  exact) and `Intersection(edge, face)`, the one point they meet in. Failures are results with the cause as values:
  `modeling.point-not-on-curve` (`distance`), `modeling.point-outside-face`, `modeling.intersection-count` (`count`,
  `stretches`: an edge lying in the face along a stretch is found however narrow the face, a line on a planar face
  exactly), `modeling.intersection-unsettled` where a place the edge runs along the face can't be settled as a touch or
  a stretch, or it can't be shown that every place they meet has been found, and `modeling.intersection-failed` where
  the kernel can't intersect them or gives a point it can't bring onto the surface. That every place is found is proved
  by a bound on how fast the edge's distance from the face can change, not left to the kernel's intersection.
- **Splines with conditions on their tangents** (decision 84003): `new Spline([new SplinePoint(p) { Tangents = [...],
  Weight = w }, ...])`, each point free or holding every condition at once: `SplineTangent.Along` a direction,
  `PerpendicularTo` a plane (along its +normal), `TangentTo` a plane, `TangentToFace`. Each is measured on the curve
  to 1e-9 rad; conditions that can't all hold fail, `modeling.spline-tangents-conflict` (`point`, `angle`) or
  `modeling.spline-tangent-undefined`, and points in a row within 1e-6 fail `modeling.spline-points-coincident`.
  `Weight` is the tangent's length scale (not a NURBS weight); left out, the kernel's length, as before. `Spline.Points` and `IsPeriodic` give what it
  was made from. Splines through free points are made exactly as before.
- **Breaking: `Spline(points, tangents, tangentScalars, periodic)` and `Spline.Make(points, tangents, tangentScalars,
  periodic)` are removed** (decision 84004). Put each tangent on its point: `new Spline(points, [t0, t1])` is
  `new Spline([new SplinePoint(p0) { Tangents = [new SplineTangent.Along(t0)] }, p1, …, new SplinePoint(pn) { Tangents =
  [new SplineTangent.Along(t1)] }])`; a tangent at every point goes on every point; a scalar s is that point's
  `Weight = s`. The curves are the same. `new Spline(points)`, `new Spline(points, periodic: true)` and their `Make`s
  are unchanged.
- **Curves joined smoothly** (decision 84005): `Curve.Join(elements, smoothAt)` joins lines, arcs, splines and other
  curves end to start (their ends within their vertices' tolerances, as `Wire.FromEdges` joins them) into one `Curve`, bending the splines beside each join in `smoothAt` to meet their neighbours
  smoothly; fixed curves must already meet within the angular tolerance, else `modeling.join-not-smooth` (`join`,
  `angle`). `curve.Joins()` reports every join of a curve that is one chain: the index in `Edges()` of the edge it
  ends, its point, the angle it turns through, and whether that is smooth.
- **Tagged points along an edge** (decision 84006): `curve.WithTag("drill", edge, 0.25)` tags a point part of the way
  along an edge; `TaggedPoint(tag)` and `TaggedPoints(tag)` give the points a tag names (`TaggedPoint`: the point, its
  vertex or its edge and fraction), vertices included. Moves keep them, and `FindRegions` and `FillOutline` carry them
  to the piece of their edge that holds them. Tables without such points behave exactly as before.
- **Breaking: `BlendCurve`'s `tangentScalars` is renamed `weights`** (decision 84003), in the constructor and `Make`:
  `new BlendCurve(c0, c1, tangentScalars: (2, 0.5))` is now `new BlendCurve(c0, c1, weights: (2, 0.5))`; positional calls
  are unchanged, and so is the curve. A weight there, as on a `SplinePoint`, is a tangent's length scale, not a NURBS
  (rational) weight.
