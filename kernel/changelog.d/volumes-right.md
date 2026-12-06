- **An area, volume, centre, inertia or length over a spline with a short span or an extreme weight is right, or fails
  saying so** (decisions 5401 to 5405). The adaptive integration put no point in a span short beside its neighbours, or
  near the end of a rational span whose weights differ widely, and its two Gauss orders, and the confirmation's finer
  integrations, agreed without it: a prism of a cubic with the span 0.995 to 1 measured 2.3% low, a revolved polyline with
  a span of 1e-5 79% low, a quintic's edge length 20% short, a conic of weight 1e8 12% low, each a success. It now breaks
  at every knot of a face's surface or its basis (an extrusion's, revolution's or offset's), at points graded towards the
  ends of such a rational span, and where a face's boundary crosses the surface's spans; an edge's length breaks at the
  curve's knots; a swept or offset face is integrated with as many points as its basis's degrees ask; a face's inertia is
  confirmed as its mass and centre are; and a measure whose faces' differences from the figures that confirmed them could
  add up to more than half its tolerance of the whole is measured again finer (a loft crater's offset was 2.1e-6 out at the
  default 1e-6), failing with `measurement.unconfirmed` where that doesn't settle it. `IntegrateVolume`, `IntegrateArea`,
  `CentreOfArea`, `MassProperties`, `Measure`, `IntegrateLength` and `Kerf.Modeling`'s measures move where they were out,
  and in their last bits on extrusion, revolution and offset faces of splines, rational ones and faces whose boundary
  crosses a B-spline surface's knots; the Booleans', offsets', sweeps', chamfers' and fillets' checks read the new figures.
  The weight-1e-8 revolved conic of offsets2's review (1807.46 for 1864.01) was the measure, not the solid.
- **`UseTriangulation` measures a face that carries no mesh as `Tolerance` says** (decision 5404): it took OCCT's fixed
  Gauss points for those faces, up to 76% out on a spline with an extreme weight, so with a tolerance it can now fail
  with `measurement.unconfirmed` as any confirmed measure can. A face with a mesh is still measured on it, and
  `Tolerance = 0` is still OCCT's fixed points, unchecked: it can be far out on such splines (decision 5406).
- **Lengths along a curve and points by length are right on such splines, and never past the curve's end** (decision
  5409): `EdgeCurve.Length`, `EdgeCurve.LengthBetween`, `WireCurve`'s, `Curve3D.LengthBetween` and `ParameterAtLength`
  were up to a fifth short on a quintic with a short span, and `ParameterAtLength` could return a parameter past the end,
  so Kerf.Modeling's positions by length and `TrimToLength` landed wrong. A length within the curve now always gives a
  parameter within its range, and a length past the end one past it, run on along the curve as before; where a spline's
  extension turns back and the search comes back within the curve, `ParameterAtLength` throws an
  `InvalidOperationException` with the new `measurement.length-past-end` (`MeasureOperations.LengthPastEnd`,
  `Diagnostic.FromException`; decision 5411), which Kerf.Modeling's positions and trims by length return as a failure. A
  walk from outside the curve's range, or along a periodic curve, is as it was. A spline's search may still be held at
  its end, as on the base, and then the end itself is returned: a length past the end isn't sure to land past it, so
  `Edge.PositionAt` past 1 and `TrimToLength` past the edge's length can give the end, shorter than asked.
