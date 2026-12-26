### Fixed: arguments at or past their limits made wrong shapes, with nothing said (lane ARG)

- **Upgrade note: a tapered `Helix` changes.** Its pitch is now measured along the axis, as its height is, so it turns
  height / pitch times whatever the cone; it was measured along the slope, and at a cone angle of 60° it turned twice as
  often. To keep a helix as it was, give the pitch times the cosine of the cone angle. A cone that narrows to its tip
  before the height is refused, with the most that fits; it ran on past the tip (issues 261 and 263; decision 87602).
- **Upgrade note: angles.** 0° and more than a full turn are refused wherever an angle is swept: `Revolve`, `CenterArc`,
  `EllipticalCenterArc`, `EllipticalStartArc`, `TangentRadiusArc` and `Circle`, as `Cylinder` always did. 361° made 1°, a
  `CenterArc` of 0° a whole circle, and `Revolve` took 720° for one turn. A full turn with a hair of rounding on it is the
  full turn. `HyperbolicCenterArc` of 0°, which was infinitely long, is refused too (issue 258; decision 87601).
- **Fixed: `SlotCurve` round a closed curve** is a ring. It was filled in (issue 257; decision 87604).
- **Fixed: `Superellipse` of a high order** follows its curve: at order 100 its area was half what it should be. Past the
  order where the spline through the points asked for strays by 1% (about 5, with 16 points) points are added until it is
  within 0.001%; below that nothing changes. Fewer than 2 points are refused (issue 259; decision 87606).
- **Fixed: `CounterBoreHole` and `CounterSinkHole`** refuse a head no wider than the hole, and a counterbore as deep, as
  `CutCounterBoreHole` and `CutCounterSinkHole` do (issue 260; decision 87603).
- **A countersink deeper than its hole is cut off at the hole's depth**, by `CounterSinkHole`, which let its tip poke out
  below, and `CutCounterSinkHole`, which refused it (decision 87603).
- **Fixed: `PolarLine`** by its run at 90°, or its rise at 0°, is refused; it was 1.6e17 long (issue 262; decision 87605).
- **Fixed: `ConstrainedLines`** gives the tangent at the point where two curves touch, and none across two that cross by a
  hair (issue 264; decisions 87608 and 87617).
- **Made at the limit:** `RectangleRounded` with a radius of half its side (round ends, or a circle), and `Extrude`
  tapered to a point (a pyramid, a cone) (issue 265; decision 87607).
- **Refusals that say why** (issues 265 and 270; decision 87610): slots too short or of no width, a `Polygon` in one line
  or whose sides cross, a `TangentArc` that is a line, a `RadiusArc` or `SagittaArc` whose ends are one point, a `Wedge`
  with its top turned over, a `Cone` of no radius, a `Revolve` across its axis, an `Offset` that leaves nothing, a `Draft` too steep (with the
  most it can be), a face moved in as far as the part is deep, and a `BSpline`'s knots that aren't numbers (it was made,
  its length NaN) or aren't as many as it needs.
- **Refused, where a wrong shape was made with nothing said** (found by going through every argument; decision 87615): a
  taper or draft (`Extrude` on either side, `Draft`, `DraftPrism`) of 90° or more (180° came out straight, 185° as 5°), a `Trapezoid`'s angle outside 0° to 180° or its
  height not above 0, a `RegularPolygon` or `Superellipse` of a negative size, arcs of a radius of 0 or infinity, a
  `Bezier` or `BSpline` through a point that isn't a number, pattern placements spaced by one, an `Airfoil` of 2 points.
- **`Text` on a path:** a `PositionOnPath` outside 0 to 1 is refused, and letters past an end of the path are a warning,
  `modeling.text-failed` (issue 270; decision 87611).
- **Drawings:** `DrawingOptions.IncludeSeams = false` leaves out the seams; SVG circles and arcs near a half turn are read
  back where they are; `CheckVisibility` passes a drawing whose covered lines lie on visible ones (issues 268 and 270;
  kernel decisions 87612 to 87614).
