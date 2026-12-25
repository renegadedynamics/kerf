### Fixed: sketches made from curves, and wrappers, say how sure they are (lane ASR)

- **Fixed: everything made from a drawn sketch read `Unverified`** (kernel decision 84501): `FindRegions` and `FillOutline`
  stated nothing. A flat face whose edges are lines and arcs lying on the curves given and meeting to rounding is now
  `Exact`, and an extrusion of it too. Anything less stays `Unverified` and its `Reason` says why: edges that only nearly
  meet, splines, a tolerance above the default, a curve off the plane, a curve so near an edge that it was taken as it. Gaps of
  more than 1e-9 in all, along a side or at a corner, never read `Exact`; smaller ones may, far from the origin or beside
  a wide arc (from 1e-13 on a sketch 10 long).
  `Verify()` then reads `Proved` where the edges are pieces of the curves given and it proves them.
- **Fixed: a wrapper lost the class** (84502). `new Part(part.Solids())`, `new Sketch(sketch.Faces())`, `new Curve(…)` and
  `new Assembly(parts)` are as sure as the least sure of the objects their shapes came from, where the list still says
  (a selection, or selections joined with `AddRange`). A shape picked out of its list, or from elsewhere, stays
  `Unverified`.
- **`Verify()` says what is missing** (84503): where something the shape was made from holds its class down, the `Reason`
  ends with "no surer than what it was made from" and that input's reason.
- **Class changes only:** no geometry changes. With `AssuranceOptions.Require`, results refused before may now pass.

### Fixed: a vertex's `Position`, overlapping parts beside a warning, a closed curve's corner (lane ASR)

- **Breaking: `Position` on a vertex is the vertex's own point** (84504), as `Center()` gives it. It was the origin of the
  shape's placement, the same for all eight corners of a box. Every other shape's `Position` is unchanged.
  *Upgrading:* code that wants the old value asks `vertex.Placement.Origin`. `WithPosition` still replaces that origin.
  `ShowTopology(showCenter: false)` of a vertex shows its point.
- **Breaking: `Assembly.FindIntersectingChildren` returns an `IntersectingChildren`** (84505) with `Intersect`, `Shapes`,
  `Volume` and `Warnings`. A pair whose check warned (a loose input, a common made again) threw the warning as a
  failure, so the assembly got no answer; now it answers, with the warnings beside it, each naming its pair. A check that
  fails still throws. *Upgrading:* **read `.Warnings`**: a caller who deconstructs the answer, or stores it in a tuple, no longer
  hears of them at all. `var (intersect, shapes, volume) = …`, `.Intersect`, `.Shapes`, `.Volume` and a tuple of the old
  type compile as before; `.Item1` to `.Item3` of the answer itself don't. Recompile.
- **New: the one corner of a single closed curve can be filleted** (84506; 2D `Fillet`, on a face, a sketch or a curve): a
  drop or a leaf drawn as one spline. It was refused, asking for the outline to be cut in two. What comes back is the
  curve, trimmed, and the arc. Chamfering such a corner is still refused.
- **Results change: some 2D fillets between two edges, one or both free-form, differ or are refused** (84508). The arc nearest
  the corner was taken, and beside a curve that comes back past its corner that could be a wrong one, valid and without a
  word: two cusps in place of the corner, an arc of more than half a turn (at worst the outline inside out), or one that cut
  through a bend of what it removed. The arc now runs on from both edges, goes no more than half round and has nothing it cuts
  away inside its circle; of several such, the one that cuts least away, though where the nearest is one of them it stays. Where
  there is none the radius is refused with `modeling.fillet-failed`, saying why; but where one edge is free-form and no circle of
  the radius is found touching both, it is refused with `modeling.no-solution` ("Unable to find a tangent arc"), as before. An
  arc that fits is sometimes not found, and the radius then refused. Those that were right are the same, and of
  3,543 random corners between lines and arcs all but one, between two wide arcs.
- **Fixed: `FindRegions` threw on a line shorter than the tolerance** (a box of 5e-8, say). It is left out, with the warning
  `modeling.curves-enclose-nothing`.

### Changed: a closed `Spline` is even all round (lane ASR)

- **Results change: a closed `Spline` through points is the same curve whichever point comes first** (kernel decision
  84507), its bend running on over the first point as over the others. It used to break there: through 5 even points on a
  circle of 12 it strayed 0.57 beside the first point and 0.11 opposite; now 0.113 everywhere.
- **What moves:** every `Spline` made with `periodic: true`, what is made from one, and `Curve.Join` of splines joined
  smooth all the way round. Few points move most: 12 round a circle of 12 by 0.037, 5 by 0.68, 3 by 3.9. Areas and
  lengths change with them (5 round: area 1.3% less, 447.9 where the circle has 452.4). With a tangent given and no
  `Weight`, the weight is now 1, so those move too, and the direction is taken however near the points beside it lie. A curve through few points far apart can bend tighter at
  the first than it did, and a sweep along it be refused as too tight. A selector or a stored figure that depended on the
  old shape needs checking.
- **Unchanged:** open splines, `BSpline`, constrained sketches, `Airfoil` and the kernel's `BSplineCurve3D.Interpolate`.
  *Upgrading:* to keep the old curve, make it with the kernel's: `new Curve(ShapeFactory.FromCurve(
  BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true, Tolerance = 1e-6 }).Value).Value)`.
  With tangents, add `ScaleTangents = false` and `Tangents`, one a point: its direction as a unit vector times its `Weight`,
  or `default` where it has none. A tangent that had no weight takes the old curve's speed there, which 0.13 gives as
  `edge.AsCurve().Derivative(t, 1).Magnitude`, `t` being the distance along the chords to the point.
  For `Curve.Join` of splines smooth all round, give every spline the old curve's direction at both its ends, beside the
  conditions and weights it has: `point.With(new SplineTangent.Along(d))`, `d` being what 0.13 gives as `TangentAt(0)` of the edge
  that starts there. That holds for one spline or several (2,388 random joins of one to six came back within 4e-13). Two
  splines of two points each, with no tangent given, have no old curve to give: 0.13 threw.
- **New refusals:** a plane or face asked to hold the tangent where the curve stops and turns straight back
  (`modeling.spline-tangent-undefined`), the same between splines joined smooth all round (`modeling.join-not-smooth`), and
  points too far apart to measure (`modeling.spline-failed`).
