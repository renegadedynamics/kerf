# The sketch model

Kerf.Sketching's model (unit 17A; decisions 2480 to 2482 and 17A's own, `kernel/docs/decisions.d/17a.md`). The
equations each constraint becomes are in [equations.md](equations.md); the solve in [solver.md](solver.md).

## A sketch is a value

`ConstrainedSketch` holds a `Frame3D` (`Frame3D.XY` if none is given), its entities and its constraints, each in the order
they were added. Every method returns a new sketch and leaves the old one as it was (decision 2039), so a sketch can be
kept, compared, shared between threads and built on:

```csharp
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1))
    .Horizontal("level", "bottom")
    .Length("width", "bottom", 40);
var wider = sketch.WithValue("width", 50);   // sketch is unchanged
```

Coordinates are the plane's local x and y, in millimetres; angles are in degrees, counter-clockwise seen from the
plane's normal (its `ZDirection`). The positions given are where the entities are *drawn*: the solve's starting point, which
it moves as little as it can.

## Entities

| Entity | Made by | Its points | Numbers |
|---|---|---|---|
| `SketchPoint` | `Point(id, position)` | itself, by its id | `Position` |
| `SketchLine` | `Line(id, start, end)` | `id.start`, `id.end` | `Start`, `End`; `Length` |
| `SketchCircle` | `Circle(id, center, radius)` | `id.center` | `Center`, `Radius` (a variable of its own) |
| `SketchArc` | `Arc(id, center, start, end)` | `id.center`, `id.start`, `id.end` | `Center`, `Start`, `End`; `Radius`, `SweepAngle` |
| `SketchEllipse` | `Ellipse(id, center, major, minorRadius)` | `id.center`, `id.major` | `Center`, `Major`, `MinorRadius` (a variable of its own); `MajorRadius` |
| `SketchEllipseArc` | `EllipseArc(id, center, major, minorRadius, start, end)` | `id.center`, `id.major`, `id.start`, `id.end` | `Center`, `Major`, `MinorRadius`, `Start`, `End`; `MajorRadius` |
| `SketchSpline` | `Spline(id, controlPoints, degree = 3)` | `id.start`, `id.p1`, …, `id.p`{n − 2}, `id.end` | `ControlPoints`, `Degree`, `Knots`, `Spans`, `Start`, `End`; `Evaluate(t)` |

An arc runs counter-clockwise from its start to its end (decision 2481): three ordinary points and one equation of its
own, |start − centre| = |end − centre|, so its radius and sweep are measured, not held. Drawn, the two distances may
differ; the solve evens them out. `Radius` is |start − centre|; `SweepAngle` is the counter-clockwise angle from start
to end, in [0°, 360°), by Kerf's own atan2 ([determinism.md](determinism.md)).

A circle's radius must be more than zero when it is drawn.

**An ellipse** (unit 19D1) is its centre, the end of its major axis, `id.major`, and its minor radius: five freedoms, the
minor radius a variable of its own as a circle's radius is. Its major radius is |major − centre|, measured; its minor
axis is a quarter turn counter-clockwise from the major. **An elliptical arc** is an arc of such an ellipse,
counter-clockwise from its start to its end, as an arc is (decision 2481), with two equations of its own, its start and
end on the ellipse: seven freedoms. Drawn, the start and end may be off the ellipse; the solve puts them on it. Why
this form, and not angles or a major vector, is decision 2612. Drawn, the axis's end must differ from the centre and
the minor radius be more than zero. The solve doesn't keep the minor radius the smaller: one made the larger is the same
ellipse with its axes' roles swapped, its edge made so, and a flip ([diagnostics.md](diagnostics.md)) where it was drawn
the smaller.

**A spline** (unit 19D2) is a non-rational B-spline of its control points, clamped, so it starts at the first and ends
at the last, leaving and arriving along its control polygon's first and last legs, with uniform knots: 0 repeated
degree + 1 times, then 1, 2, …, spans − 1, then the spans repeated degree + 1 times, spans being the control points less
the degree. Its parameter runs from 0 at the start to the spans at the end. The degree is 3 (a cubic) unless given, from
1 to 9, with at least degree + 1 control points. Its control points are ordinary points of the sketch, two variables
each and nothing else: n control points are 2n freedoms, and every point constraint applies to them. Its edge
(`SketchSolution.Edges()`) is the kernel's B-spline of the same control points, knots and degree: the same curve,
exactly. Only control-point splines are made, not splines through fit points (decision 2592), and only open ones: a
spline's start may be made coincident with its end, which closes it with a corner there, but not tangent to it.

## Reference geometry: points and edges projected from a solid (19D3)

"Sketch on this face, lined up with that edge": a sketch can hold geometry projected from a Kerf.Modeling shape onto
its plane, along the plane's normal, as **reference geometry** (`SketchEntity.IsReference`). It is fixed where it was
projected, never moved by a solve, and counts no freedoms; constraints refer to it by its id and points as to any other
entity (`Coincident`, `On`, `Distance`, `Tangent`, `Concentric`, `Collinear` and the rest). Its ids are the caller's.

| Projected | Made by | Becomes |
|---|---|---|
| A point or a vertex | `Project(id, point)`, `Project(id, vertex)` | a fixed `SketchPoint` |
| A straight edge | `Project(id, edge)` | a fixed `SketchLine`, from the edge's start to its end as the edge runs |
| A circular edge, its circle parallel to the plane | `Project(id, edge)` | a fixed `SketchCircle` (a whole circle) or `SketchArc` (counter-clockwise seen from the plane's normal, whichever way the edge's circle turns) |
| A circular edge at an angle to the plane | `Project(id, edge)` | a fixed `SketchEllipse` or `SketchEllipseArc` (counter-clockwise, as above): centred on the centre's projection, its major axis the circle's diameter along the line the two planes share (radius r, not foreshortened), its minor radius r·\|cos θ\| |
| An elliptical edge | `Project(id, edge)` | a fixed `SketchEllipse` or `SketchEllipseArc`: itself if parallel to the plane; at an angle, the ellipse its conjugate semi-diameters project to |
| Several edges | `ProjectEdges(prefix, edges)` | each as above, with the ids `prefix0`, `prefix1`… in the order given |

- **`ConstrainedSketch.OnFace(face, xDir)`** is a sketch in a planar face's plane, `Frame3D.Of(face, xDir)`: at the face's
  centre of mass, normal to it (outwards from a solid), x along its surface's x direction. `OnFace(top).ProjectEdges("top", top.Edges())`
  projects its boundary.
- **What degenerates is kept, and said:** a straight edge seen end-on (projected no longer than the tolerance) is a point;
  a circle, ellipse or arc of one seen edge-on (its projection no wider than the tolerance) is the line it covers. Each solve of the sketch
  then warns, `sketching.projection-degenerate`, naming them. A circle counts as parallel when tilting it moves its
  projection by no more than the tolerance, r·(1 − cos θ) ≤ 10⁻⁷ mm, and as edge-on when r·|cos θ| ≤ 10⁻⁷ mm.
- **What can't be projected yet throws an `ArgumentException`** saying why, as an entity of the wrong kind does: a
  B-spline, a Bézier or another curve.
- **It isn't the profile:** `SketchSolution.Edges()` leaves reference geometry out; `Edges(includeReferences: true)` puts it
  in. `Entities` has it all, with `IsReference` set.
- **It doesn't move:** `WithPoint` and `WithRadius` on it are misuse; a drag of its point leaves it where it is; a `Fix` of it
  is redundant; a constraint that would move it conflicts with it ([diagnostics.md](diagnostics.md)). `Remove` takes it out.
- **`Reference(id)`** makes a drawn entity reference geometry, fixed where it is drawn (an ellipse's minor radius with
  its points): the numbers of a projection, saved,
  make the same sketch again to the bit, where projecting again goes through Kerf.Modeling, whose numbers may differ in
  the last bits between platforms ([determinism.md](determinism.md)).

It is held by equations of its own, the rows a `Fix` of it would have, belonging to the entity as an arc's own equation
does, and is put back exactly where it was projected after the solve (decisions 2600 and 2601).

## Ids

Every entity and every constraint has an id the caller chooses. Ids are:

- unique among the sketch's entities and constraints together (one namespace, so a diagnostic's id is never
  ambiguous);
- non-empty, not only white space, and without a `.`.

An entity's points are addressed by the entity's id, a `.`, and the point's name: `start` and `end` for a line;
`center` for a circle; `center`, `start` and `end` for an arc (`"bottom.start"`, `"arc1.center"`); `start`, `p1`, `p2`,
…, `end` for a spline's control points, `p`k the one k after the start (`"top.p1"`). A point entity is
addressed by its id alone. The names are Kerf's identifiers (`Center`, as Kerf.Modeling and the kernel spell it), so
`"arc1.center"`, not `"arc1.centre"`. A reference with a `.` is always a point; one without names an entity, or a point
entity where a point is wanted.

The solution keeps the ids: `SketchSolution.Entity(id)`, `.Position("bottom.start")`, `.Edges()` (each edge with its
entity's id), `.Measure(dimensionId)`.

## Tags (decision 83006)

A tag names points and curves for later features, where an id only keys one: `Tag("seam", "bottom.start")`,
`Tag("base", "bottom")`; `Untag` removes it; `Tags` lists each tagged point or curve with its tags. A tag is 1 to 32
letters, digits, `-` and `_`, starting with a letter; it may be on many points and curves, and the same tag on a point of
each of several sketches says those points correspond. Tags change nothing in the solve. Every change keeps them, and
removing an entity removes its own and its points' tags. Tagging a constraint, or what isn't in the sketch, throws.

## Constraints

Each is added by a method of the sketch named for it, taking its id first, then the entities or points it concerns.

| Kind | Method | References |
|---|---|---|
| Coincident | `Coincident(id, point, point)` | two points |
| On | `On(id, point, curve, withinEnds = false)` | a point and a line (its infinite line), a circle, an arc (its circle), an ellipse, or an elliptical arc (its ellipse); `withinEnds` also requires the point between a line's or arc's ends; or a point and a spline, always between its ends |
| Horizontal, Vertical | `Horizontal(id, line)`, `Horizontal(id, point, point)` (and `Vertical`) | a line, or an ellipse's major axis; or two points (same y, or same x) |
| Parallel, Perpendicular, Collinear | `Parallel(id, line, line)`… | two lines, or ellipses' major axes; parallel either way round |
| Tangent | `Tangent(id, a, b)` | a line and a curve, or two curves (by their ids: circles, arcs, ellipses, elliptical arcs); or the end points of a line and an arc, or of two arcs (`"top.end"`, `"arc1.start"`), elliptical arcs among them; or a spline's end point and a line's, an arc's, an elliptical arc's or another spline's end point |
| Equal | `Equal(id, a, b)` | two lines (lengths), or two circles or arcs (radii) |
| Concentric | `Concentric(id, a, b)` | two circles, arcs, ellipses or elliptical arcs |
| Midpoint | `Midpoint(id, point, curve)` | a point and a line, an arc or an elliptical arc |
| Symmetric | `Symmetric(id, point, point, about)` | two points, about a line (its infinite line), an ellipse's major axis, or a point |
| Fix | `Fix(id, target)`, `Fix(id, point, at)` | a point or a whole entity, where it is when the fix is added (kept in `Anchor`); or a point at a given place |

**Tangency** between two entities keeps the side they are drawn on: a line stays on the side of the circle's centre it
is drawn on, and two circles stay outside each other, or one inside the other, whichever the drawing is nearer.
**Tangency at end points** says the curves are tangent there: the line along the arc's tangent at the arc's end point,
or two arcs' radii through their end points in line. Add `Coincident` for the end points to meet; the two together are
what a slot or a sketch fillet needs. **A spline is tangent at its ends only:** its end leg (from its end control point
to the next) along the line, along the arc's tangent at the arc's end, or along the other spline's end leg; it isn't
tangent along its length to anything, and `Tangent` given a spline's id is refused, saying so.

**A point on a spline** is found where along the spline as well as where: its parameter on the spline is one more
unknown of the solve, so a point held `On` a spline has the one freedom a point on a line has. The parameter is no
entity's, so `FreeEntities` names the point, not it. Once the equations hold, the solve checks the parameter is between
0 and the spans, the spline's ends: past them the point would be on the last span's polynomial carried on, not on the
spline, and the solve fails with `sketching.unsatisfied`.

**With an ellipse** (unit 19D1), its major axis is a line from its centre to `id.major` wherever a constraint takes a
line's direction (`Horizontal`, `Vertical`, `Parallel`, `Perpendicular`, `Collinear`, `Angle`, `Symmetric`'s mirror).
A line is tangent to an ellipse or elliptical arc anywhere, on the side drawn, as to a circle. **An ellipse and a circle,
an arc or another ellipse are tangent only at a point the constraints hold on both** (ends joined, or a point `On`
both): no equation of + − × ÷ and √ says where an ellipse touches a circle otherwise, so without such a point the solve
fails, `sketching.unsatisfied`, naming the tangency and saying why (decision 2616). The middle of an elliptical arc is
halfway by the ellipse's parameter: where the line from the centre through the middle of its chord meets it.

**Either way gives the same sketch** (unit 17E). Where the two curves have a point in common by the constraints (an end
of each made coincident, a point held `On` both, a line's end held on the circle), a tangency between the curves is
written at that point, as the end-point form is, so the degrees of freedom and redundancy come out the same whichever
form is used: Swarf's slot, written with `Tangent("top", "right")` and its kin, has the freedom its end-point form has.
It still keeps the side drawn: if the solve meets it on the other side, the solve fails with `sketching.unsatisfied`
naming it ([equations.md](equations.md)).

## Copies: moved, turned and offset (Swarf's request 36)

A **copy** is an ordinary entity held as an exact image of another by one constraint, so it takes part in the solve:
what is held to a copy can move its original, and a dimension on a copy can set a pattern's spacing.

| Kind | Method | Holds |
|---|---|---|
| Translated | `Translated(id, copy, original, step, k)` | every point of the copy at the same point of the original moved k times the vector of the line `step`, start to end; a radius (an ellipse's minor radius) the same |
| Rotated | `Rotated(id, copy, original, center, angle, k)` | every point turned k times the angle, counter-clockwise, about the point `center`; a radius the same |
| Offset | `Offset(id, copy, original, distance, ends = Moved)` | a line parallel at the distance, a circle or arc concentric with its radius less the distance, to the left as the original runs |

- **A copy adds no freedom.** The constraint has one equation for each of the copy's coordinates, and the copy's own
  equations (an arc's equal radii, an elliptical arc's ends on its ellipse) are left out while it holds it, as they
  follow from the original's ([equations.md](equations.md), "Copies"). Its rows are counted, named redundant or
  conflicting as any constraint's are ([diagnostics.md](diagnostics.md)).
- **Copies of one pattern share a step line**, `k` = 1, 2, …: the line's length and direction are the spacing, which
  may be dimensioned (`Length`, `Angle`, `Horizontal`) or left to the solve, so dimensioning the last copy of a row from
  the far edge sets the spacing. A copy of a copy is held to its original's place in turn. `k` is a whole number, not
  0; negative goes the other way (or clockwise).
- **Rotated's angle and Offset's distance are fixed values**: `WithValue(id, value)` changes them, the solve never does.
  They aren't dimensions (not driven, not measured). A dimension on a copy that would need them to change is a conflict,
  or a redundancy where it agrees, naming the image constraint. A solved angle or distance would need an unknown of the
  sketch they could name: not yet.
- **An offset's side**: positive to the left as the original runs, a line from its start to its end, a circle or arc
  counter-clockwise (so a positive distance shrinks a circle or arc, and takes a counter-clockwise loop inwards);
  negative to the right. **Its ends** (`SketchOffsetEnds`): `Moved` (the default), each the original's end moved along
  its normal there, so copies of curves meeting smoothly (a slot's lines and arcs) meet with no constraint; or, for an
  end that `Meets` (`StartMeets`, `EndMeets`, `BothMeet`), held only on the offset curve, free along it (one freedom), to
  be joined to a neighbour's copy at a corner with `Coincident`. A circle has no ends.
- **An offset of an arc or circle by its radius or more** would pass through its centre: the solve fails with
  `sketching.degenerate`, its ids the offset, the copy and the original.
- **Misuse** (an `ArgumentException`, when the constraint is added): a copy of another kind (a spline of another degree
  or count of control points), the copy and original the same, a copy that is reference geometry or already held by
  another image constraint, an original that is through copies a copy of the copy, `k` = 0, a step that isn't a line, a
  centre that isn't a point, an offset of a point, an ellipse or a spline (neither offset is one), ends given a circle;
  `Reference` of a copy.

## Dimensions

| Kind | Method | Measures |
|---|---|---|
| Distance | `Distance(id, a, b[, value])` | two points; a point and a line (to its infinite line); two lines (from the first's start to the second's infinite line: make them `Parallel` too) |
| HorizontalDistance, VerticalDistance | `HorizontalDistance(id, point, point[, value])` | the distance along the plane's x (or y) axis |
| Length | `Length(id, line[, value])` | a line's length |
| Radius, Diameter | `Radius(id, curve[, value])` | a circle's or arc's radius or diameter |
| MajorRadius, MinorRadius | `MajorRadius(id, ellipse[, value])` | an ellipse's or elliptical arc's major radius (centre to `id.major`) or minor radius |
| Angle | `Angle(id, line, line[, degrees])` | the angle from the first line's direction (start to end) to the second's, counter-clockwise; an ellipse's major axis is a line here |
| Sweep | `Sweep(id, arc[, degrees])` | an arc's sweep |

**With a value, a dimension drives:** it is an equation. **Without one, it is driven:** it only measures, after the
solve (`SketchSolution.DrivenValues`, in the order the dimensions were added), and never over-constrains.
`WithValue(id, value)` makes a dimension drive with that value (millimeters, or an `Angle` for an angle's; a number given
for an angle's is refused); `AsDriven(id)` makes it driven. `Measure(id)` on a solution measures any dimension, driving
or driven: a `SketchMeasure` holding a `Distance` or an `Angle`. Angles are `Kerf.Geometry.Angle`, and the solver works in
their degrees (decision 3015).

Values: lengths, distances, radii and diameters finite and not negative; an angle any finite number, taken modulo 360°;
a sweep more than 0° and less than 360°. Signed dimensions keep the side they are drawn on: a point-to-line distance
on the side of the line the point is drawn, a horizontal or vertical distance with the second point on the side of the
first it is drawn. Their measured values are never negative. An angle keeps its sense: 30° and −30° differ, and so do
30° and 210° (one line reversed). A driven angle is in (−180°, 180°].

## Misuse is an exception; a sketch's trouble is a result

Misuse throws an `ArgumentException` (or its `ArgumentNullException` and `ArgumentOutOfRangeException`), as Kerf.Modeling
does: a null; an id that is empty, has a `.` or is taken; a reference to no entity or point; an entity of the wrong kind
(a circle where a line is needed, a circle's "ends", a spline where only lines, circles or arcs are taken: `Equal`,
`Concentric`, `Midpoint`, `Length`, `Radius` and the other dimensions, `Tangent` along a spline, or at a spline's inner
control point); a constraint between a thing and itself; a spline of a degree outside 1 to 9 or with too few control points; a value that isn't finite,
a negative length, a sweep outside (0°, 360°); removing an entity that constraints or derived points still name (`Remove` them first); a constraint naming a derived
point; a derived point's fraction outside 0 to 1.

Anything a maker's sketch can cause is the `Result<SketchSolution>` of `Solve()`, never an exception.

## The solution

A success carries a `SketchSolution`:

- `Sketch`: the sketch with every entity where the solve put it, the same constraints; solving it again starts from
  there;
- `Entities`, `Entity(id)`, `Position(point)`: the solved geometry by id, as numbers;
- `Edges()`: the lines, circles, arcs, ellipses, elliptical arcs and splines as Kerf edges in the plane, in the order
  added, each with its id, for `Operations.FillOutline` and `Operations.FindRegions`, reference geometry left out
  (`Edges(true)` includes it); `Edge(id)` for one; `GlobalPoint(point)` for a point in space;
- `ToCurve()`: the same edges as one Kerf.Modeling `Curve` carrying the sketch's tags, each curve's on its edge and
  each point's on the vertices of every end at it or joined to it by `Coincident`, for `FindRegions` to carry on to the
  faces; `ToCurve(ids)` for some curves; made once, so asked again it is the same object. A tag with nothing to be on
  is a warning, `sketching.tag-not-on-curve`; `SketchEdge.Tags` gives an edge's own, only to read: `Edges()` carry
  no tags into `FindRegions`, so give it `ToCurve(ids)`; a tagged derived point (below) is a tagged point of its
  curve's edge there;
- `Position(id)` and `GlobalPoint(id)` of a derived point (`PointAlong`, `PointBetween`): where it was found on the
  solution's edge for its curve, by arc length, after the solve and taking no part in it (decision 84007); one not
  found (an end of a `PointBetween` off the curve) throws `InvalidOperationException` saying why, and the solve warned
  `sketching.derived-point-failed`; `DerivedPosition(id)` gives it as a `Result<Point2D>`, its failure the reason, without
  throwing;
- `DrivenValues`, `Measure(id)`: the dimensions' values;
- `Residuals` (by constraint id, and by arc id for an arc's own equation, in the solver's order), `MaximumResidual`,
  `Iterations`;
- `Diagnostics`: what the solve reports, the result's `Diagnostics` again, the same list in the same order (warnings, then a
  failure's error), each naming the constraints and entities it concerns in its `Ids` and carrying the numbers a program
  needs in its `Values` (`SketchValues`);
- `DegreesOfFreedom`, `IsFullyConstrained`, `FreeEntities`: how many ways the sketch can still move, and which entities
  and coordinates can ([diagnostics.md](diagnostics.md)). Rigid motions count: with nothing fixed, at least 3.

The edges are made through the kernel, whose arithmetic uses `Math` and may differ in its last bits between platforms;
the solved numbers don't ([determinism.md](determinism.md)).

## What a solve reports: the `sketching.*` codes

A failure's `Error` has one of these codes, a message naming the constraints or entities, their ids as data in its
`Ids` (Kerf's `Diagnostic.Ids`, the most concerned first), and carries the last positions reached
(`Result.TryGetInvalid`). A success may carry warnings, in `Result.Diagnostics`. The solution's `Diagnostics` are the same
diagnostics. No solve reports success for a sketch whose constraints don't hold (decision 1742), and none names what
it found only in words: every id and every number a program needs is data. [diagnostics.md](diagnostics.md) gives the
rules for each, and which values each carries.

| Code | What | From |
|---|---|---|
| `sketching.not-converged` | The constraints don't all hold within the tolerance, and no conflict is certain: the furthest are named, with how far; its ids are the constraints still unmet | 17A, 17B |
| `sketching.suspected-conflict` | Beside `sketching.not-converged`, the fewest constraints the search found the solver can't meet together, no conflict among them certain (a warning; its ids are those constraints) | K4 |
| `sketching.line-shrunk` | A line a parallel, perpendicular, collinear, angle, horizontal or vertical drawn more than 45° from holding reads, left under a quarter of its drawn length, with no `Length` of its own: met by shrinking rather than turning (a warning) | K4 |
| `sketching.side-chosen` | A distance, or a tangency written as one, that keeps the side it was drawn on, drawn on neither (a point on the line it is to be a distance from, a circle's centre on the line it is to touch, points level for a vertical distance), with a distance that isn't zero: the solve chose the side (a warning) | K4 |
| `sketching.unsatisfied` | Every equation holds but a constraint doesn't: an angle or sweep met the opposite way round, an arc's midpoint found at the opposite point, a point that must be within ends left beyond them, a tangency written at a shared point met on the other side from the one drawn (17E), a tangency of an ellipse and a curve with no point held on both (19D1) | 17A |
| `sketching.degenerate` | The solved geometry has collapsed: an offset reaching its arc's or circle's centre (request 36), a line of no length, or a line an angle reads shrunk under 10⁻³ mm and a hundredth of its drawn length (K4), a circle or arc of no radius, an arc whose ends meet, an ellipse of no major or minor radius (19D1), a spline whose first or last leg has no length (19D2) | 17A |
| `sketching.conflicting` | The smallest set of constraints found that can't all hold, named, the one that can't be met given the others first (an error) | 17B |
| `sketching.redundant` | A constraint that follows from others, named with those it follows from; of a dependent set, the last by id (a warning: the sketch is solved) | 17B |
| `sketching.flipped` | The solution reached a configuration other than the one drawn: an arc bulging the other way, a corner turning the other way, a tangency at end points on the other side, a line reversed (a warning) | 17B |
| `sketching.ambiguous` | Two tangencies touch a curve at the same point with no point held there (17E), or constraints only just hold together where curves touch or cross (17F): the positions there are less precise, and where curves cross the degrees of freedom and redundancy can't be judged for certain (a warning) | 17E, 17F |
| `sketching.other-answer-near` | With `SketchSolveOptions.AlternativeSolutionDistance`, another answer may lie within that distance, or whether one does can't be judged (a warning) | request 24 |
| `sketching.projection-degenerate` | Reference geometry whose projection degenerated: a straight edge seen end-on is a point, a circle or arc seen edge-on a line (a warning, from every solve of the sketch) | 19D3 |

A sketch whose collapse comes from constraints that conflict (horizontal, vertical and at 80°, met by a line of no
length) is reported as `sketching.conflicting`, not `sketching.degenerate`.
