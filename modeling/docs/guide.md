# Kerf.Modeling: a user guide

Kerf.Modeling is a .NET 10 CAD modelling library: build123d's API, in C#, over Kerf's kernel (a managed port of
Open CASCADE). This guide gets you from nothing to a part, a mesh and a STEP file, and covers what most often
trips people up. If you know build123d, [name-map.md](name-map.md) lists every name that changed.

Every example here was compiled and run against Kerf 0.14.0, and its volumes checked by hand.

## 1. Setting up

You need the .NET 10 SDK (`dotnet --version` shows 10.0 or later). The quickest start is a single C# file, run with
`dotnet run`: no project file needed.

```csharp
#:package Kerf.Modeling@0.14.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part plate = new Box(80, 60, 10);
plate -= new GridPlacements(60, 40, 2, 2) * new Cylinder(5, 10);
Console.WriteLine($"Volume {plate.Volume:F3}");          // 44858.407
Exporters3D.ExportStep(plate, "plate.step");
```

Save it as `plate.cs` and run `dotnet run plate.cs`. The first run restores the packages and takes a while; later
runs are quick.

- `#:property PublishAot=false` stops a file-based app from pulling in the native-compilation package, which isn't
  needed and gives a NuGet warning.
- In a project instead: `dotnet add package Kerf.Modeling --version 0.14.0`. It brings the four kernel packages with it.
- The packages carry IL only (from 0.8.0), the same on every platform, so `dotnet run` compiles Kerf with the JIT as it
  goes. For a faster start, an application sets `PublishReadyToRun` when it publishes
  (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`), which compiles Kerf ahead of time with it.
- The namespaces: `Kerf` (`Result<T>`, `Diagnostic`), `Kerf.Geometry` (`Point3D`, `Vector3D`, `Direction3D`),
  `Kerf.Topology` (the kernel's `Shape`, `Face`, `Edge`…), `Kerf.Modeling` (everything in this guide), and
  `using static Kerf.Modeling.Operations;` so that `Extrude(…)`, `Fillet(…)` and the rest read as in build123d.
- The kernel's own ways to make an edge, a wire, a face or a vertex (`Wire.FromEdges(…)`, `Edge.Line(…)`,
  `Face.FromSurface(…)`, `ShapeFactory.VertexAt(…)`) need `using Kerf.Construction;` as well: without it the compiler
  says that `Wire` has no `FromEdges`. The examples here use the usings above, and show any other they need.

## 2. The model in five rules

1. **Algebra mode only.** There's no `BuildPart`/`BuildSketch` builder mode. You combine objects with operators:
   `a + b` (fuse), `a - b` (cut), `a & b` (common). `placement * shape` places a shape (`Translation(0, 0, 7) * part`, with
   `using static Kerf.Topology.Placement;`); `placements * shape` copies it to each.
2. **Shapes never change.** Every operation returns a new shape. `part.Moved(…)`, `part.Rotated(…)`, `WithLabel(…)`
   are copies; there's no `shape.location = …`.
   **Angles are `Angle`s,** never bare numbers: `Angle.FromDegrees(30)` or `Angle.FromRadians(r)` in, `.Degrees` or
   `.Radians` out (`part.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30))`, `new Cone(10, 4, 20, Angle.FromDegrees(270))`). An
   angle reads back exactly in the unit it was made in, and the kernel's and the modelling layer's are the same type.
3. **Operations that can fail return `Result<T>`.** Every operation in `Operations` that can fail (fillet, chamfer,
   offset, hollow, loft, sweep, extrude, revolve, draft, thicken, split, project, `FillOutline`, `ConvexHull`, `Section`,
   `Trace`…), the imports and exports, and a kept `Selector`'s `Apply` return a `Result`; the few that are pure
   computations on a valid shape (`Mirror`, `Scale`, `ProjectPoints` and `ProjectWorkplane`) return the value. None
   throws for a failure a caller should expect. Check it (section 6). Only misuse throws .NET's exceptions (a null, a
   NaN, a size out of range, the wrong kind of shape), and cancellation `OperationCanceledException`.
4. **Operators, constructors and properties can't return a `Result`,** so each is a shorthand of one that does and
   throws exactly one type for its failure, `ModelingException`, carrying the `Result`'s diagnostics: `a - b` if the
   Boolean fails, `new Triangle(…)` if no triangle has those sides, `part.Volume` if it can't be confirmed. Use the
   methods `a.Subtract(b)`, `a.Add(b)` and `a.Intersect(b)`, which return a `Result<Part>` (or `Sketch`, `Curve`), each
   object's own `Make` (`Triangle.Make(…)`, `Spline.Make(…)`) and `part.Measure()`, where a failure is possible and you
   want to handle it. A question a shape's kind may have no answer to is null, never a throw: a line's `Radius`, a
   solid's `Center(CenterOf.Geometry)`.
5. **Python names become .NET names:** `fillet` → `Fillet`, `Align.MIN` → `Align.Minimum`, `edges()` → `Edges()`,
   `sort_by(Axis.Z)` → `OrderBy(Axis3D.ZAxis)`, `group_by(Axis.Z)[-1]` → `GroupBy(Axis3D.ZAxis).Last()`. See
   [name-map.md](name-map.md).

The three object kinds are `Part` (3D), `Sketch` (2D faces) and `Curve` (1D), as in build123d. `part.Shape` is the
kernel's shape underneath, when you need the kernel's own API (section 8).

## 3. Making shapes

```csharp
// Primitives: Box, Cylinder, Sphere, Cone, Torus, Wedge; holes: Hole, CounterBoreHole, CounterSinkHole
Part block = new Box(40, 30, 20);
Part withHole = block - new Cylinder(5, 20);            // 24000 - 1570.796 = 22429.204

// A sketch, extruded
Sketch outline = new Rectangle(50, 20) - new Circle(4);
Result<Part> bar = Extrude(outline, 8);                 // 7597.876

// A profile on another plane, revolved about Z
Sketch profile = Frame3D.XZ * new Rectangle(5, 10, align: new Alignment(Align.Minimum, Align.Minimum));
Result<Part> ring = Revolve(profile.Moved(Placement.Translation(10, 0, 0)), Axis3D.ZAxis);   // π(15² − 10²)·10

// A loft between sections. It's checked: one whose surface folds back on itself or crosses itself fails
// (construction.loft-folds; a sweep, construction.sweep-folds), as does a solid whose first or last section isn't planar,
// which can't be capped (modeling.not-planar)
Sketch bottom = new Rectangle(20, 20);
Sketch top = Placement.Translation(0, 0, 30) * new Circle(6);
Result<LoftedPart> loft = Loft([bottom, top]);   // .Value.Part is the solid, .Value.Report what it did

// The convex hull of points: one face for each flat side (points closer than 1e-6 count as one)
Part hull = new ConvexPolyhedron(points);
Result<ConvexPolyhedron> checkedHull = ConvexPolyhedron.Make(points);   // modeling.hull-failed if the points are flat or too few

// Patterns: spacing first, then counts
Part plate = new Box(100, 60, 5) - new GridPlacements(40, 40, 3, 2) * new Cylinder(3, 5);   // six holes
```

**Sections for a smooth loft: one parametrisation for all.** A smooth `Loft` makes its sections compatible by merging
their knots, so each section's knots become every section's. A spline through points is parametrised by chord length
unless you give it parameters (`Spline` always is; the kernel's `BSplineCurve3D.Interpolate` takes `Parameters` in its options), so sections
sampled differently each get knots of their own, and the loft's surface carries all of them: 28 sections of 72 points
made a surface with 1,136 knots round it, where the same points at shared parameters made 73. Nothing fails, and the
shape is the same to within a hair, but everything done with the loft afterwards (measuring it, cutting it, sectioning or
meshing it) is ten to twenty times slower, and `Loft`'s result warns of it (`construction.loft-knots-merged`).
Interpolate every section through the same number of points at the same parameters, `i / n`:

```csharp
// The same count of points in every section; a closed section takes n + 1 parameters, the last of them 1
Sketch Section(IReadOnlyList<Point3D> points)
{
    int n = points.Count;
    var parameters = Enumerable.Range(0, n + 1).Select(i => (double)i / n).ToList();
    var spline = BSplineCurve3D.Interpolate([.. points], new InterpolationOptions { Periodic = true, Parameters = [.. parameters], Tolerance = 1e-6 });
    return FillOutline([Kerf.Construction.ShapeFactory.FromCurve(spline.Value).Value]).Value;
}
```

The kernel's closed interpolation, used here for its parameters, guesses the first point's tangent, so its bend breaks there
a little (less, the more points); a closed `Spline` through points (`periodic: true`) is even all round, whichever comes first.

A section of several edges (an outline with corners) does the same edge by edge: each edge through the same number of
points in every section, at `i / (m - 1)` for m points.

**One loft: `Loft`.** `Loft(sections, options)` (`ControlledLoft` before 0.12; 0.11's `Loft(sections, ruled, clean)`,
over the kernel's `Sweeps.Loft`, is gone: `ruled` is `Interpolation = LoftInterpolation.Straight`, and the result is a
`LoftedPart`, whose `Part` is the solid) joins the points you name and leaves its ends as you ask. `ModelLoftOptions.Connectors` join a point of one section to a
point of the next (`SectionPoint.Vertex(i)`, counted in the wire's own order, or `SectionPoint.Near(point)`), and
`Seams` say where each section's first face starts; what you don't give is chosen, and the report says which. Chosen
corners are matched by shape (`CornerPairing.Matched`, the default): the same loft however the sections are turned,
mirrored or drawn (but for exact mirror-image ties, a square to a square turned 45°, which go by the drawing), each corner to the nearest, a reflex corner joined only to a reflex corner (an L to a hexagon leaves
the L's notch to land within a hexagon edge), and where the sections' corners differ in number, none moved more than
0.15 of a turn in place. `CornerPairing = CornerPairing.DrawingOrder` joins them
as drawn instead, each section from its first vertex and, between sections with as many vertices, vertex to vertex in
order (smooth joins too, as build123d's loft does: two slots stay slots between). A closed loft (`Closed`) pairs each gap
so in turn, and its last must bring every corner back to the one it started from: where the sections turn on the way round
by a symmetry of theirs (four squares, each 22.5° further round), the last gap turns back all the others did, and it warns,
`modeling.loft-ring-twists-back`, with that twist and what the two sections alone would have. Turn the sections so that they
come round to the first, or loft two open halves and join them. Between the
joined points the sections are paired by arc length (`LoftPairing.ArcLength`) or by each edge's parameter. `Start` and
`End` are `SectionCondition.Free`, `SectionCondition.Perpendicular(weight, taper)` (square to the section, or leaning
off square all round by a take-off or draft angle, `taper`, with an extrusion's sign: positive narrows the loft away
from the section), `SectionCondition.Along(direction, weight)` (along one direction that runs the loft's way),
`SectionCondition.Tangent(faces, weight)` (G1 to the faces the section bounds, as a handle meets its boss; the part's
every face may be given, its caps are passed over; the faces are those of the part beyond the section, and one running on
under the loft, on its own side, is passed over where a face beyond holds the same points, or else continued, over it,
each with a warning, `modeling.loft-face-under-loft`; faces holding the same points must agree there, whichever side
each lies, or the loft is refused, `modeling.loft-faces-disagree`) or
`SectionCondition.Curvature(faces, weight)` (G2: tangent to them and bending across
the section as they do, so reflections run on smoothly; Smooth or NoOvershoot lofts (NoOvershoot's
end span then a quintic, proved to keep between its sections only where its poles show it); with rails, each rail must
bend across the faces as they do at the section and not be fitted there, and rails carrying circles about their centre
must carry them as the faces bend (a surface of revolution's meridians, translates of one curve); measured, and refused
where two of the faces meet smoothly but bend differently across the section); a weight of 1 carries the
loft on at its mean speed, 0.5 half as fast (it turns sooner), 2 twice. A Curvature end given no weight builds as 1, but
where that would carry its end span past the loft's own size (the larger of its largest section and the span's length)
the loft shortens the tangent, warns `modeling.loft-end-shortened` and reports the weight used (`EndReport.Weight`); a
weight given, 1 included, is kept (decision 3206). The report's `EndReport` says how far the loft
meets each end from what was asked, and for a Curvature end how far its curvature at the section differs from the
faces' in any direction (`CurvatureFromRequested`, within 1e-6).

`Interpolation` is the loft's one rule between its sections:

- `LoftInterpolation.Smooth` (the default) bends through all its sections at once, curvature-continuous. It may bulge
  past them, most where sections lie close together beside others far apart, or an end's weight carries it out.
- `LoftInterpolation.Straight` runs straight from each section to the next, with an edge along each section within it.
  It never strays past its sections, and takes no end conditions.
- `LoftInterpolation.NoOvershoot` is smooth to the first derivative, with an edge along each section within it where
  its curvature may change, and keeps each point's way between its two sections in the loft's own frame (its first
  section's centre to its last's, turned towards the first seam). Where neighbouring sections are scaled about the
  loft's axis at one pace or moved along it, unturned and of the same kind of curve, that is proved; the guarantee
  covers those straight lofts only. Elsewhere it is measured, not proved: stretched sections (an ellipse changing its
  aspect) measure nothing to rounding; sections that twist, move sideways while they grow (5% in one case), or change
  kind (a circle beside a square, 1.4%) stray, and warn. Round a bend it can swing out (circles square to an arc at 0°,
  20° and 90°: 16% of their radius), and is measured there as Smooth is and warned past its own 1e-6, so any swing out
  warns (elbows of 5 and 9 circles over 90°: 3.5% and 0.96%). Not for a ring.

Every loft's `LoftReport.Overshoot` says how far it strays past its sections between them (`Largest`, as a share of its
largest section's size), in which span and where, and whether that is proved from its surfaces (`Proved`) or measured.
Straying is either way: narrower than both its sections (a neck between them, or a duct pinched in its plane round a
bend, as an S-bend of few sections may be) counts as much as wider.
Where neighbouring sections turn to each other (a bend, a ring), the loft is also compared with the region its two
sections sweep round the bend: the first section carried to the second by the screw motion between them, or cut across
the corner as a straight loft cuts it. That region is set by the sections alone, not by the loft's rule, and the
smaller figure stands: like sections that follow the bend measure 0, and any departure from it is measured, so a
Smooth loft that swings out round a bend (a U-bend of four circles: 26% of their radius) warns.
Past 5e-2 for Smooth, or 1e-6 for the other rules, the result warns with `modeling.loft-overshoot`, its values `largest`,
`span`, `x`, `y`, `z` and `threshold`, and for a NoOvershoot loft with an end condition, where the end span doesn't bend,
the largest weight that keeps that span within its sections (`largest-start-weight-without-overshoot`,
`largest-end-weight-without-overshoot`). A NoOvershoot loft with a Curvature end (with rails or without) can stray as far
as a Smooth loft or further, since its end span bends as the faces do: its warning names the curvature end, and gives
the largest of a half, a quarter and a tenth of the curvature ends' weights at which the loft is proved within its
sections, where one is (`start-weight-proved-without-overshoot`, `end-weight-proved-without-overshoot`; a dome lofted
NoOvershoot at weight 2 strays 21% and is proved at 0.5). It builds the loft again only while that helps: not where
the loft strays furthest in a span the curvature end doesn't reach, and no further than a trial that isn't built or
strays no less than the one before (decision 3269). A
Smooth loft with an end condition on a vase-like body bulges past 5% at any weight (7.0% square at both ends at weight
1 or 0.01, 5.8% at the start alone at 0.01): lowering the weight doesn't quiet it; NoOvershoot does. Options that can't be
built together (a ring with an end condition or NoOvershoot, a Straight loft with an end condition) fail with
`modeling.loft-options-conflict`; a direction within 1e-3 of its section's plane or against the loft's way with
`modeling.loft-direction-not-along`; a NoOvershoot loft that would stop dead at a section (it lies beyond both its
neighbours every way) with `modeling.loft-monotone-stops`; the `section` values count from 0, as the messages count
from 1. A Straight loft's creases are proved not to cross; creases that come very near each other without crossing
can't always be proved, and are refused as `modeling.loft-not-proved`.

```csharp
var duct = Loft([circle, square], new ModelLoftOptions
{
    Connectors = [new LoftConnector(0, new SectionPoint.Near(circlePoint), new SectionPoint.Vertex(0))],
    Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular(1.5),
});
LoftReport report = duct.Value.Report;   // seams, connectors (chosen or given), twist per pair, how each end was met
var vase = Loft([small, wide, wide, small], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot });
```

The sections are kept exactly (lines, arcs, ellipses and B-splines as themselves), every corner, smooth join and
connector is an edge along the loft, and the faces share their edges as built. A loop of circles on one axis whose bands
run straight between them (two circles, or a Straight loft of circles) is one side face round, with a seam line where
its first face starts, as in OCCT's ThruSections and other CAD systems: the exact cylinder or cone
(`LoftReport.LateralFaces` is `LoftLateralFaces.Revolved`), each section's edge its circle. Other loops without corners
(ellipses, offset circles, splines, a smooth loft of circles) keep a face between each two joined points in 0.13.0
(`LoftLateralFaces.Split`): joining them exactly is built, but held back until the kernel's shell opens every such face
and a Boolean on a surface of revolution costs no more. `LoftReport.LateralFaceCount` gives the count, and each hole's
`HoleChain` its own.

```csharp
var tube = Loft([Frame3D.XY * new Circle(10), Frame3D.XY.Offset(20) * new Circle(6)]).Value;
// tube.Report.LateralFaces == LoftLateralFaces.Revolved: one conical side face, two circular edges and a seam line
var funnel = Loft([Frame3D.XY * new Ellipse(12, 4), Frame3D.XY.Offset(20) * new Circle(8)]).Value;
// funnel.Report.LateralFaces == LoftLateralFaces.Split: two B-spline side faces, as in 0.12.0
```

Before it returns, the loft proves from its surfaces' poles that it doesn't fold or pinch and that its parts that don't
meet lie apart (a Straight loft's faces either side of a section meeting only along it); one that does fails with
`construction.loft-folds`, and where the end weights are the cause, its values `largest-start-weight` and
`largest-end-weight` are the largest that build, each end's with the other as asked; one it can't show free of them
(a twist within a degree of half a turn) fails with `modeling.loft-not-proved`. The proof's work grows with the number
of the surfaces' Bézier patches (sections of many points, many sections), and its budget with it, to a ceiling of a few
seconds (decision 3580); it stops when the cancellation in force is cancelled, and when the loft's work budget for its
proofs is spent (decision 3696; `ModelLoftOptions.WorkLimitScale` raises it). Where an ellipse's or a B-spline's
exact curve pairs more than a thousandth of a face away from equal arc length, the result warns with
`modeling.loft-pairing-approximate`, and the report's `PairingDeviation` says how far. Asked for,
`LoftPairing.ArcLengthThroughout` pairs by arc length within each face too, to 1e-5 of a face: such curves are
reparametrized (fitted within 1e-8 mm of the same curves run evenly, at the face's own degree where that serves), at
roughly 7 to 25 times the poles and 1 to 6 times the time of the loft by arc length, and longer for later Booleans on
it; where that can't be done, the faces are as by arc length and past 1e-5 the result warns. Connectors that cross fail
with `modeling.loft-connectors-cross`, a vertex an edit took away with `modeling.loft-no-such-vertex`, a ring whose
connectors don't come round with `modeling.loft-ring-twisted`.

Sections may be faces with holes: each hole is carried through every section as a hole through the solid, lofted by
the outer's rule, spacing and end conditions, and the caps are faces with the holes (a ring's holes run right round
it). Every section needs as many holes as the first (else `construction.loft-sections-differ`, its value `holes`
saying so). A hole's partner in the next section is the hole its centre is carried nearest by the outer wires' own
pairing, by at least twice the next nearest both ways, so holes follow an outer that moves, turns, grows or leans; two
holes that can't be told apart (turned a quarter within an unturned circle) fail with `modeling.loft-holes-ambiguous`,
and a connector between points of the two holes says which is which. `LoftReport.Holes` gives each hole's chain: its
inner wire in each face, its seams, connectors and face count.

```csharp
var tube = Loft([plate.Faces().First(), flange.Faces().First()]);   // faces with matching holes
LoftReport.HoleChain bore = tube.Value.Report.Holes[0];
```

A loft may start or end at a point: give it as a section, `ShapeFactory.VertexAt(p)`, first or last (no option names a
point). The loft closes to a tip there, every point of the section beside it running to the tip (straight, by
`Straight` or between two sections; through more sections by `Smooth`, curving as the sections ask). With no condition
at the point (`Free`) the tip is sharp, a cone's; `Perpendicular(w)` or `Along(d, w)` there rounds it into a nose square
to an axis (the loft's way at the tip, or `d`), tangent-continuous. A nose's weight is the section's own size, not the
loft's speed: by weight 1 the surface comes in to the tip as fast as the section lies from the axis, so with two sections
to a tip a tall nose and a low one are alike round (by `Smooth`, a paraboloid, half its cylinder); a larger weight is
fuller, a smaller nearer the cone. Through more sections `Smooth` may swell the body whatever the nose (unevenly spaced
sections overshoot, and warn); `NoOvershoot` keeps a body and its nose within their sections. The section next to the point must wind once round it seen along that axis (an open section closed by
its chord, which the tip mustn't lie on either; else `modeling.loft-nose-off-axis`); a point in the middle, or only
points, is an `ArgumentException`; a ring, a `Tangent` end or a connector at a point fails with
`modeling.loft-options-conflict`; a seam given for a point that isn't the point warns, `modeling.loft-seam-ignored`.

```csharp
using Kerf.Construction;   // ShapeFactory
var cone = Loft([circle, ShapeFactory.VertexAt(new Point3D(0, 0, 10))]);
var dome = Loft([circle, ShapeFactory.VertexAt(new Point3D(0, 0, 10))],
    new ModelLoftOptions { End = new SectionCondition.Perpendicular(1) });
```

**A lofted surface: `SurfaceLoft`.** Takes the same options and wires that may be open (a polyline),
or closed for a tube with no caps, single edges and curves of one (an arc, a line, a spline, each taken as the wire of
its edge), and points at either end, and returns `Result<LoftedSurface>`: one shell, as a
`Sketch`, and the report. Open and closed together fail with `construction.loft-sections-differ` (value `open`). An
open section runs from start to end or end to start, whichever pairs nearer with the one before; where neither is
nearer by twice, the loft fails with `modeling.loft-direction-ambiguous`, and a seam at the end it should start from
says which. A straight open section has no plane, so `Perpendicular` on it fails with `modeling.not-planar`.

```csharp
var hood = SurfaceLoft([lowArc, highArc]);         // two open arcs, one face
Sketch skin = hood.Value.Surface;
```

**Tags and rails on a loft.** `ModelLoftOptions.Tags` lists tags: each on one point of every section (a vertex,
or a point at a fraction along an edge, as `WithTag` puts it on a sketch or curve), and the loft joins those points
section to section, as connectors given would, with arc-length pairing between them. A point at a fraction splits the
loft's faces there, not the section's curves. Give the tagged objects themselves as the sections (a `Curve` or a
`Sketch` of one region is taken as its wire or face). A tag missing from a section fails with `modeling.tag-not-found`,
tags out of order round a section with `modeling.loft-connectors-cross`, a tag on a hole of one section and the outer
wire of the next with `modeling.loft-tag-loops-differ`, each naming the section (value `section`, from 0) and the tag.
Two tags on one vertex of a section, on two points of the section beside it, close the face between them to that
vertex: a triangle there, as from a triangle to a square; a connector from one vertex to two points does the same. At a
middle section the face closes to the vertex from both sides, so the points either side must close to it alike
(`modeling.loft-tags-collapse` if not). Where the face would leave that point flat, as a Smooth loft does through
sections mirrored about it or a NoOvershoot loft where the point lies beyond both its neighbours, it can't be proved
free of a pinch and is refused; a Straight loft builds it.

`ModelLoftOptions.Rails` are curves the loft follows exactly (`new LoftRail(curve)`, a `Spline` through points or any
joined `Curve`): each must cross every section once, within 5e-8 mm of its curve, and may run on past the first and last
sections (it is trimmed there, and the report says so). Its crossings are joined as tags' points are; give it a `Tag` and
its crossings must be that tag's points. Between rails the loft turns and scales its sections about their centres (each
section's least-squares circle's centre, carried along the loft by its rule) so that they run through every rail: one
complex multiplier per rail in the plane square to the loft's axis, which carries circles to circles and a scaled ellipse
or squircle to the scaled shape, and blends two rails' multipliers between them, a rail's alone where the two agree. A
lone rail on a section without corners reaches half way round it; a corner, or an open section's end, stops a rail's
reach too. So four rails alike round a circle make every section between them a circle, exactly, at the loft's own
poles across, and its rails' own poles along (a spline through 17 points: 19). A loft to a point (a tip) follows rails
wherever they leave its section, at a corner or between two; where rails differ, the faces beside the
odd one are three degrees higher across. `Straight` with rails is ruled except where a rail leads. Rails on a ring, or
crossing a section that isn't planar, aren't taken in this release.

The report's `Rails` say how each was followed: its `Crossings`, the loft's largest distance from it (`Deviation`,
measured; past 1e-7 mm the loft is refused), `Strain` (how much more sharply the loft bends beside it than anything it is
made from; past 5 the loft warns, `modeling.loft-rail-strained`: a ridge the rail forces), `ParameterSpread` (rails drawn
with their points spaced differently reach a height at different places along the loft, so rails of one shape are
blended as rails that differ, with many more poles; past 1e-7 of the loft's size it warns,
`modeling.loft-rail-parameters-differ`, saying how many poles the loft needs and about how many it would with the rails
on one parameter: draw them as Béziers of one degree, or BSplines with the same knots, reaching the sections at the
same parameters; a `Spline` is parametrized by its points' spacing, so splines through points at the same heights still
differ where the rails' shapes do) and
`CurvatureJump`. Where the rails' crossings aren't spaced as the sections are (three sections or more), each rail is
still followed exactly, by a map that is slope-continuous at the middle sections, and its faces are cut there: a Smooth
loft then warns of the curvature it loses, `modeling.loft-rail-curvature-break`; where they are spaced far too unevenly,
the rail is fitted to the loft's spacing within 5e-8 mm, and warned, `modeling.loft-rail-fitted` (a fitted rail is
refused at a Curvature end, which takes the rail's own bending; a rail of several curves joined smoothly isn't fitted, though a join close to the section is refused: each curve
takes an equal share of the rail's parameter, so the speed jumps there).
A loft that folds is refused, and where its builds are large (a rail fitted to the loft's spacing) the search for end
weights that would build stops at its work limit and offers none (decision 3270). A Curvature end is held to 1e-6, searched across each span, broken
wherever the section crosses a knot line of the face it lies on, and each piece at Chebyshev points in the loft's parameter
and again in the face's own, as a face whose parameter runs unevenly along the edge packs its features into a narrow stretch
of it (then about every local largest: a search, not a bound; decisions 3272 and 3273). The knots are read from
B-spline and Bézier faces and from trimmed, offset and swept faces over them; on a face whose structure Kerf can't read (a swept surface on an offset curve, or any surface known only
by evaluating it) a feature in its bending narrower than the points' spacing can pass unseen. A Curvature end on a face of
many knots costs more, as each patch the section crosses is searched. More than ten sizes from the origin, where the
coordinates' rounding moves the curvature, the end is held to 5e-7, and a loft past it is refused saying to build it
nearer the origin and move the part after (decision 3271). Where the end's faces meet along the section (a flat face
beside a blend, a plate round an insert), each holds a point only within its own boundary, so a plane doesn't take over
its neighbour's bending, and each face's corners on the section are looked at however narrow the face (decision 3274).
Once the search finds an end within 1e-6 it is proved: each span is bounded against its face over its whole length, in
pieces, against the face its run of the section carries on (and, within the hold distance of a joint, either run's face),
and `EndReport.Proved` and `CurvatureFromRequestedBound` say so (decisions 3207, 3208 and 3210). Planes, spheres,
cylinders, cones, tori and B-spline and Bézier faces are proved; on a face Kerf can't read the end keeps the search and
reports `Proved` false. A loft whose end can't be bounded within the tolerance (in 4,096 pieces) is refused with
`modeling.loft-not-proved`, naming the place (decision 3209); so is one whose proofs spend the loft's work budget
(decision 3696, in place of 3217's 20 s time limit): one budget for all the loft's proofs, its Curvature ends and its
folds and crossings, every build and weight trial they run (decision 3581), counted, not timed, so the same loft builds
or is refused alike on every machine; the values `work` and `work-limit` say how much. `ModelLoftOptions.WorkLimitScale`
(1 by default) multiplies every one of the loft's proof budgets: the work of all its proofs, the 4,096 pieces a
Curvature end may take, and the fold proof's halvings and pieces. A section lying off a B-spline or Bézier face it carries
on, within the hold distance (1e-6 · max(1, the section's size)) but further than a ten-thousandth of it, is brought onto
the face before the loft is built (decision 3221): moved within its plane where it is planar (so a solid's cap stays
flat), else to its nearest points on the face, at its own parameters, never further than the hold distance, and refitted
there; the faces it carries on are chosen first, on the section as given. A loft with rails is left as given (its rails
are drawn through the section given and must meet it within half the edges' tolerance). `EndReport.SectionMoved` says how far it moved
(0 where nothing did) and `SectionMovedAt` where. This lets the end be proved where the face's parameter runs very
unevenly (high-degree faces bunched to a near stop, small faces far out), where before it was refused
`modeling.loft-not-proved` though right (decision 3219). Sections off planes, spheres, cylinders, cones and tori aren't
moved: they are proved wherever they lie within the hold distance. A section further off than the hold distance is
refused `modeling.loft-face-off-section`, as before.
`RailsByHeight` fits every rail so its height along the loft follows the loft's, so rails of one shape drawn with
different spacing shape it alike; it costs poles along the loft (in a case measured, about four times the rails' own),
which `LoftReport.PoleCount` shows, so it doesn't lighten a loft whose rails differ (ellipse to circle: 3892 poles
against 3840; on one parameter, 140). A rail that misses a section, or crosses it twice, fails with
`modeling.loft-rail-off-section` or `modeling.loft-rail-crosses-twice` (values `rail`, `section` and `distance` or
`apart`); rails that cross with `modeling.loft-rails-cross`; a rail leaving an end with a condition other than along it,
with `modeling.loft-rail-against-end` (give the spline a tangent condition there). Beside rails, what the rails themselves
stray past their crossings isn't counted as the loft's overshoot.

```csharp
// Four rails alike round two circles: a body of revolution, circles all the way
var rails = new[] { 0.0, 90, 180, 270 }.Select(a => new LoftRail(new Spline(ProfileAt(a)))).ToList();
var bulb = Loft([lowCircle, highCircle], new ModelLoftOptions { Rails = [.. rails] });
double strayed = bulb.Value.Report.Rails.Max(r => r.Deviation.Value);   // to rounding
```

**A loft along a centerline.** `ModelLoftOptions.Centerline` holds a loft square to a curve: each section is carried
along the centerline in the frame a sweep uses (`CurveFrameMode.MinimalTwist`) and blended to the next by the loft's
rule, so every section of the loft between them lies in the plane square to the centerline there, as a multi-section
sweep's would, with the loft's own rules, ends, holes, tags and proofs. Place the sections with the centerline's
`PlacementAt`, whose frame is square to it: a section tilted past 1e-7 rad fails with
`modeling.loft-section-not-square`, saying by how much. Along lines, circular arcs and smooth chains of them (a duct)
the loft is exact; along any other curve it is fitted within 1e-9 of its size (at least 5e-8 mm, so a loft a few
thousandths of a mm across is square only to that distance), at degree 5 along the loft, the fit's error measured at
eight points a span; a fit that won't come within that in a bounded amount of work (a curve of very high degree with a
bump, say) fails with `modeling.loft-inexact` within seconds. Between sections the loft's rule runs by the centerline's length, except within an arc, where it
runs by the arc's exact rational form: within 7% of the arc's length (4% on a quarter turn). Its faces are cut where the
centerline's curvature jumps and on arcs past a third of a turn; where a line meets an arc (its curvature jumps),
sections that change size meet at a slight crease (0.4° for a circle growing from radius 1 to 2 over a 90° bend of
radius 8), and a centerline smooth in its curvature (G2) has none. End conditions keep their direction, and the
centerline sets their pace (weight 1 only). On a closed centerline the loft runs the centerline's way from the first
section, through its start if the sections lie past it; three or more sections that lie the other way round it are
followed against its way, and sections in no order either way fail with `modeling.loft-centerline-ambiguous`, as does a
loft whose last section lies where its first does (a ring). A loft that reaches past a bend's center of curvature would
fold through itself, and fails with `modeling.loft-centerline-too-tight`; reaching away from it is no fold. On a planar
centerline (conics and rational arcs, as files carry them, included) that holds however far the loft reaches away; on
one out of a plane, the reach is proved against how far the curvature's direction can turn, and a rational curve out of
a plane is held to its full reach every way. Coils that
meet fail as any loft that runs into itself; a spring within about 0.1% of touching may fail as not proved
(`modeling.loft-not-proved`). A tapered Perpendicular end leaves at its angle and the
centerline's pace. With a centerline or without, a taper narrows the loft near its end by about a quarter of the loft's
length times the taper's tangent: past the section's own size, the loft pinches through itself and fails as not proved
(`modeling.loft-not-proved`). A circle of radius 2 lofted over 50 mm builds at 5° and is refused at 10°. A ring along a
closed centerline, a Curvature end and a rounded point end aren't taken with a centerline in this release.

*Rails along a centerline.* A rail is followed where it crosses the plane square to the centerline: at each place along
the loft, the loft's section there passes through that crossing, so the loft stays square to the centerline everywhere,
and the rail shapes it as on a straight loft (the rails are applied in the centerline's frames, then carried). A straight
rail along a line and a circle about an arc's axis are followed exactly (told from the rail's own poles, so a bump on
an otherwise straight rail is never taken for a line); any other rail is fitted within half the centerline's tolerance,
smoothly across its own knots (about a pole along the loft for each span of the rail along a line, three along a curve),
and the carrying has the other half. A rail whose fit would take more than 2,500 poles along the loft, or a loft whose
rails make it more than 80,000 poles before it is carried, fails at once with `modeling.loft-inexact`, saying to draw
the rail with fewer points or knots: a line's rail through 2,000 points builds in about 7 s. A rail must run ahead along the centerline: one that
crosses a plane square to it twice (it runs back along it somewhere), or can't be shown not to, fails with
`modeling.loft-rail-crosses-twice`. `RailsByHeight` changes nothing along a centerline: it is how a rail is followed
there already. Each rail's `Deviation` is measured on the loft as made against the rail as drawn, at every span of the
loft's and of the rail's, and held to the centerline's tolerance (5e-8 mm, or 1e-9 of the loft's size past 50 mm).

*Tilted sections.* A section needn't be square to the centerline. It sits where the centerline crosses its plane,
nearest its center (a second crossing within twice that distance fails with `modeling.loft-centerline-ambiguous`), and
its tilt is blended out over the spans beside it by a cubic fall-off: every section of the loft between lies in a plane
through the centerline, and the spans between two square sections are square, as before. `CenterlineReport.Tilts`
gives each section's tilt; `LargestTilt` measures only the spans held square, `LargestBlendTilt` the spans beside a tilted
section. A tilted section keeps its own shape: a circle tilted by θ casts an ellipse r by r·cos θ on the plane square
to the centerline, so a mitre of circles narrows the duct to r·cos θ across the tilt (1.414 for a radius 2 at 45°,
14.6% less volume). For a round duct, mitre with an ellipse r by r / cos θ, its long axis the one tilted: its shadow
is the circle. Paired by arc length (the default), that ellipse's and a circle's points at one fraction of their
lengths aren't at one angle, so between them the duct bows a little inside the circle (2.000 to 1.998 at 45°);
`Pairing = LoftPairing.Parameter` pairs them at one angle, and the duct stays round. A square section with a square
crossing of its plane stays there, as before, even where a tilted crossing lies nearer its center. There is no fixed
limit on the tilt (a 45° mitre builds): a section is refused only where the loft would run
back along the centerline beside it (`modeling.loft-section-not-square`; a section reaching r from the centerline on a
span of length L runs back where 1.5·r·tan θ passes L, about, on a line), or reaches past a bend's center. Perpendicular
at a tilted section is square to the section, at the centerline's pace, and a taper leans off that. A loft with rails
takes only square sections in this release (`modeling.loft-options-conflict`).

```csharp
// A duct along lines and arcs: circle, rounded square, circle, exactly square to the path all the way
var path = new FilletPolyline([P(0, 0), P(30, 0), P(30, 30, 10), P(0, 30, 20)], 5);
Face At(double f, Sketch s) => (path.PlacementAt(f) * s).Faces()[0];
var duct = Loft([At(0, new Circle(4)), At(0.5, new RectangleRounded(7, 7, 1)), At(1, new Circle(4))],
                          new ModelLoftOptions { Centerline = path });
var how = duct.Value.Report.Centerline!;   // Fitted false; LargestTilt and Deviation to rounding
```

When neighbouring sections have different numbers of corners (a triangle to a square), the corners of the one with
fewer are each joined to a corner of the other, chosen by their places round the sections and how sharply they turn,
the leftover corners landing within the other's edges; equal numbers are joined in order, as before.

**Holes into a part: `CutHole`, `CutCounterBoreHole`, `CutCounterSinkHole`.** Each takes the part, where each hole
starts (a placement on the part's surface, its Z out of the part, as `face.PlacementAt(point)` gives), the hole's sizes
and, last, its depth. A placement gives the hole's **start plane**, through its origin and square to its Z, and its
axis, down its −Z; depths (the hole's, a counterbore's) are measured from the start plane. The hole's **start face**
is the face whose surface passes through the start and which the hole's outline meets there; the start needn't be on
the face's material, so in the mouth of an existing hole the face round it is the start face. What a hole removes:

- **Ahead of the start plane, everything inside its outline**, to its depth, or with no depth **through**: all of the
  part along its axis, on past any gap or cavity and through the material beyond, to the far side.
- **Behind the start plane, only what lies between the plane and the start face's surface**, on the material side of
  that surface, inside the outline: the wedge of a tilted or curved start face, so a hole at any angle short of lying
  along the face comes out whole. Whatever stands proud of the face is left alone: a boss or a riser beside the hole,
  even inside its mouth, the far arm across a slot or a U channel, the far wall across a tube's bore. On a flat face
  square to the axis there's no wedge, and the hole starts cleanly at the face, under the edge of a boss beside it, as
  other CAD programs cut.
- **Which faces can be started on, and at what angle.** Flat, cylindrical and spherical faces are cut at any angle. A
  cylindrical or spherical face narrower than the hole's outline (a fillet) is cut tilted where behind the start plane
  there is only it and the faces it runs smoothly into, and the hole then removes all of the part inside its outline;
  where something else stands there too, or a face beside it rises beyond its surface inside the outline (the foot of
  a boss on a rod), the hole's mouth runs off the face it starts on, and it fails: start it on the larger face beside
  it, or square to this one. A cone is cut where nothing but the cone stands behind the start plane, and square to its
  outside whatever stands there.
  A torus or a free-form face is cut where nothing of the part behind the start plane meets the face (square to it
  where it curves away, with a far arm behind left alone), and fails where something does, tilted or where it curves
  towards the plane, as on such a face what lies between the plane and the face can't be told soundly from what stands
  beyond it.
- **On a convex edge or corner** (the top and a side, or a chamfer), what lies under all the faces there: square to the
  top, the half or quarter of the hole that is there. A start in a concave corner (the foot of a boss or a riser), or
  where one face runs smoothly into another (unless square to both), has no one face to start on, and fails.

So a hole can be enlarged or counterbored from its own placement, tilted or not, and a tube bored out from its end or a
hole widened from inside its bore. Whether a hole misses is decided by what it would remove, not by where its axis
goes. A head must have a **seat**: a counterbore a flat face of the result in its floor's plane, facing the start,
within the floor's ring (partly is enough, near an edge); a countersink some of its cone's face, with the hole carrying
on below the cone, its own wall or that of a wider hole already there, which the cone meets. A counterbore as deep as
the plate, one meeting a hole as wide from the far side, and a countersink whose cone ends on the far face (a knife
edge) have none.

A hole that can't be cut as asked fails with `modeling.hole-failed`, saying which hole and what to change: it starts
inside the part, or on no face's surface (in the air off it, saying how far); in a concave corner; its Z points into
the part or lies along the face (or along a wall beside the start, in a corner); it would remove nothing; its head has
no seat (the message says why: how thick the material at the start is, or that a hole as wide as the head is already
there); it would remove all of the part; or a size is wrong (a counterbore or countersink no wider than the hole, a
blind hole no deeper than its counterbore; a countersink deeper than its hole is cut off at the hole's floor). Starting where the mouth runs off a curved
face, on a torus or a free-form face with some of the part behind the start plane meeting it, or from inside a bore
too narrow for the hole at its angle, fails too, as above. A start level with a face but over a pocket or an opening
wider than the hole's outline is on no face, and fails, as a hole placed from the stock's top before the pocket was cut
will: start it on the face it goes into, the pocket's floor (that face's `PlacementAt` gives a placement there). A cut
that takes away a whole solid of the part (a pin a through hole passes over) or splits one in two
succeeds with the warning `modeling.hole-changed-solids` in its result's diagnostics.

A countersink's angle has no default (82° is usual for imperial screws, 90° for metric), and comes before the depth,
so `CutCounterSinkHole(part, at, 2, 4, Angle.FromDegrees(90))` is a 90° countersink through the part. The hole
objects (`Hole`, `CounterBoreHole`, `CounterSinkHole`) are tools of a given depth to cut by hand; `Hole` cuts its depth
both below and above its origin, as build123d's does.

```csharp
Part plate = new Box(40, 30, 10);                                   // 12000; its top at z = 5
Placement top = Placement.Translation(0, 0, 5);
Result<Part> through = CutHole(plate, [top], 2);                    // 12000 - 40π: right through
Result<Part> blind = CutHole(plate, [top], 2, depth: 4);            // 12000 - 16π
Result<Part> bored = CutCounterBoreHole(plate, [top], 2, 4, 3);     // 12000 - 76π
Result<Part> sunk = CutCounterSinkHole(plate, [top], 2, 4, Angle.FromDegrees(90));   // 12000 - 40π - 32π/3
Result<Part> wider = CutHole(through.Value, [top], 3);              // 12000 - 90π: the hole enlarged from its mouth
Result<Part> above = CutHole(plate, [Placement.Translation(0, 0, 20)], 2);        // modeling.hole-failed: in the air, 15 from the part
Result<Part> deep = CutCounterBoreHole(plate, [top], 2, 4, 11, depth: 15);  // modeling.hole-failed: only 10 thick
```

**A drill's point, and heads on the far side.** The last argument of all three is a `ModelHoleOptions`. `DrillPoint` gives
a blind hole the point its drill leaves, an included angle (`ModelHoleOptions.UsualDrillPoint` is 118°); the depth is to
the end of the full width, as drawings give it, and the point goes on past it. Where only the point comes out of the part, or into
a hole in it, the result carries the warning `modeling.hole-point-breaks-through`, its `limit` the depth that keeps the point in, where there is one along the axis.
`FarSide` puts a counterbore or countersink where the hole's axis last leaves the part, for holes right through:

```csharp
var drill = new ModelHoleOptions { DrillPoint = ModelHoleOptions.UsualDrillPoint };
Result<Part> pointed = CutHole(plate, [top], 2, 4, drill);          // the point 1.2 longer than the 4
Result<Part> below = CutCounterBoreHole(plate, [top], 2, 4, 3, options: new ModelHoleOptions { FarSide = true });
```

**Ribs: `Rib` and `Web`.** A rib is a wall along an open line, filled out from it to the part's faces. The direction says how
it stands: in the line's plane (a gusset, its line drawn across the corner), the line is the rib's edge and the thickness is across
the plane, half each side; square to that plane (a divider in a tray, its line drawn at the rim), the wall stands on the line. `Web`
makes several at once, which may cross.

```csharp
Part bracket = Placement.Translation(22.5, 0, -2.5) * new Box(55, 40, 5) + Placement.Translation(-2.5, 0, 25) * new Box(5, 40, 50);
var edge = new Line(new Point3D(0, 0, 30), new Point3D(20, 0, 0));
Result<Part> gusset = Rib(bracket, edge, new Vector3D(-1, 0, -1), thickness: 4);          // 1200 more
```

Every part of a rib must meet the part. One that hangs past an edge, or over a hole right through, fails with
`modeling.rib-not-reached` rather than stop short; a blind hole in its way is filled to its floor. The rib ends square where its line does.
Where the wall it runs into is round or slanting, or the line stops short, `ModelRibOptions.ExtendEnds` runs the ends on to the
part's faces; an end that stops within the rib's own thickness of the part is warned of (`modeling.rib-end-short`). An end run on to something narrower than
the rib, as a thin post, is refused, since the rib would run round it and on to whatever is behind.
`BothDirections` fills both ways. `Depth` ends the rib at a distance: it may then hang past an edge, but each rib has to touch the part,
or one of a web's that does.
A rib fills straight along its direction, so it goes down a slot's neck and not into an undercut beside it.

**Pipes and boxes.** `Pipe(path, radius, wall)` sweeps a tube along a path (a rod with no wall), with the sweep's own refusals
at bends and corners. `BoundingBox(shape, margin)` is the shape's box moved out on every side: stock to cut it from.

**Placements along a curve.** `CurvePlacements.ByCount(curve, 6)` and `BySpacing(curve, 12.5)` place along a curve by length, each
turned to follow it (`rotate: false` leaves them unturned). An open curve's go from end to end; a closed one's don't repeat the
first. A pattern is its placements and one Boolean:

```csharp
var bolts = CurvePlacements.ByCount(new CenterArc(new Point3D(0, 0, 0), 12, Angle.Zero, Angle.FromDegrees(360)), 6).Value;
Part flange = new Cylinder(20, 5) - bolts * new Cylinder(2, 10);
```

**Datum planes.** `Frame3D.TangentTo(face, point)` is the plane that touches a face at a point on it, and `Frame3D.Between(a, b)` the one
midway between two flat faces, parallel or not. Both return a `Result`: a point off the face is refused
(`modeling.datum-failed`), not moved to it.

Sketch objects: `Rectangle`, `RectangleRounded`, `Circle`, `Ellipse`, `Polygon`, `RegularPolygon`, `Trapezoid`,
`Triangle`, the `Slot…` family, `Superellipse`. Curves: `Line`, `Polyline`, `CenterArc`, `ThreePointArc`,
`TangentArc`, `RadiusArc`, `Spline`, `Bezier`, `Helix`, `FilletPolyline` and others, as in build123d.

**Arguments at their limits.** One rule for every angle that is swept (`Cylinder`, `Revolve`, `CenterArc` and the other
arcs, a `Circle`'s sector): 0° and more than a full turn are refused, and a full turn with a hair of rounding on it is
the full turn. A shape at its limit is made: `RectangleRounded(20, 10, 5)` has round ends, and a square of 10 extruded 5
at a taper of 45° is a pyramid. Past the limit the refusal names the argument and the most that would do. A `Helix`'s
pitch is measured along its axis, on a cone too: it turns height / pitch times. `SlotCurve` round a closed curve is a
ring.

**`FillOutline` makes one face from one closed loop of curves,** and every curve given must be part of it. A line across
the loop, a tail or a second loop is a failure with `modeling.curves-left-out`, saying how many edges were left out and
where the first is, the edges as the error's shapes; build123d's `make_face` drops them silently. Curves that don't
close fail with `modeling.loop-not-closed`, saying where the loop is open. An edge given twice, or lying along the loop,
isn't left out. For faces from any set of curves, use `FindRegions`.

```csharp
Curve frame = new Polyline([new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 20, 0), new Point3D(0, 20, 0)], close: true);
Sketch panel = FillOutline(frame).Value;   // 800 mm²
Result<Sketch> divided = FillOutline([frame, new Line(new Point3D(25, 0, 0), new Point3D(25, 20, 0))]);   // modeling.curves-left-out: the divider
```

**An object that can't be made from its values throws `ModelingException`,** carrying the error a `Result` would
(`Error`, with its `Code`, and `Diagnostics`): no triangle has sides 1, 1 and 3, no arc of radius 1 joins points 4
apart, no spline passes through points closer than 1e-6. It's an `InvalidOperationException`. **Each object has a twin
in `Operations` returning a `Result`,** `Make` and its name, with the same parameters, for values that may not make a
shape:

```csharp
Result<Triangle> tri = Triangle.Make(sideA: 1, sideB: 1, sideC: 3);   // modeling.no-solution: No such triangle
Result<RadiusArc> arc = RadiusArc.Make(new Point3D(0, 0, 0), new Point3D(4, 0, 0), 1);   // modeling.no-solution
try { var s = new Spline(points); }
catch (ModelingException e) { Console.WriteLine(e.Error.Code); }   // modeling.spline-points-coincident
```

An argument that is wrong on its own (a null, too few points, a missing angle, a negative size the object checks before building)
is still an `ArgumentException`, from the constructor and its `Make…` alike.

Objects are centred by default, as in build123d. `align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum)` puts the
minimum corner at the origin; `GridPlacements(xSpacing, ySpacing, xCount, yCount)` takes the spacing between
centres, not the overall size.

Options are records, not keyword arguments:

```csharp
Extrude(face, 10, new ModelExtrudeOptions { BothDirections = true, Taper = Angle.FromDegrees(5) });
Extrude(face, Until.Next, target);
Edge path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 20)).Edges().First();
// The path runs along z, so up is x: an up direction along the path fails (modeling.sweep-up-along-path).
Sweep([section], path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)), Corners = SweepCorners.Mitered });
```

**An extrusion's sides.** `SecondAmount` also runs it the other way, with `SecondTaper` its own taper; `StartOffset` starts it
off the face, along the normal; up to a target, `EndOffset` ends it past the face reached, or short of it if negative.
A revolution takes a `SecondAngle` or `BothDirections`, and stops at a target as an extrusion does:

```csharp
Extrude(face, 10, new ModelExtrudeOptions { SecondAmount = 4, SecondTaper = Angle.FromDegrees(3), StartOffset = 1 });
Extrude(face, Until.Next, target, new ModelExtrudeOptions { EndOffset = -2 });      // 2 short of it
Revolve(face, axis, Angle.FromDegrees(30), new ModelRevolveOptions { SecondAngle = Angle.FromDegrees(50) });
Revolve(face, axis, Until.Next, target);
```

Each part of the profile stops at the first face it meets (`Until.Last`: the last). A target that covers only part of the
profile, or has a hole over it, fails with `modeling.extent-not-reached`, for `Extrude` and `Revolve` alike. For an extrusion,
`ExtendTarget` ends it on the face reached carried on past its edges instead, where that is a plane, cylinder, cone or sphere
(of a round one, the side that is met); a target that covers the profile gives the same with or without it. A side that ends at a target takes
no taper. Where something rests on the profile's plane along a line, the parts either side of it are two solids. A free-form target that may have an
undercut adds the warning `modeling.extent-sampled`: it was looked for by samples, so a very narrow one could be missed.

```csharp
Extrude(face, Until.Next, narrowStep, new ModelExtrudeOptions { ExtendTarget = true });      // on the step's plane, all over
```

**Thin walls.** `Thin` extrudes a wall along the profile's curves instead of filling them. The profile is open or closed curves in
a plane, or a face, whose outlines are walled, or a sketch of both:

```csharp
var line = new Polyline([new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 30, 0)]);
Extrude(line, 5, new ModelExtrudeOptions { Thin = ThinWall.Centered(2) });                    // 70 long, 2 thick, 5 high: 700
Extrude(new Rectangle(40, 30), 5, new ModelExtrudeOptions { Thin = ThinWall.Inside(2) });     // a frame, 1320
```

Inside is the side a closed curve encloses; for an open one, the left of someone walking it with the plane's normal (or `Direction`, where one is
given) pointing up, whichever way the amount's sign runs; for a face, its own side of its outlines, holes too. Corners are sharp (a free-form curve carried on along its tangent), or rounded on their open side with `Join = JoinKind.Arc`, and an
open wall ends square. A corner's arc or a short edge smaller than the wall closes up on its inner side, and the wall builds. One that would meet itself fails with `modeling.thin-wall-failed`, its `limit` the
thickest of the same proportions that builds. Curves that stand upright, with no placement to say which way they face, need a
`Direction`.

A sweep returns its shape with a report (`Sweep(…).Value.Shape`, `.Value.Report`), measured before it is built: the
largest twist of the frame, the closing twist round a closed path, the tightest bend against the section's reach, and
the corners and what was done at each. A sweep that would be wrong is refused instead: a section reaching past the
centre of a bend (`modeling.sweep-too-tight`), a corner with no rule chosen (`modeling.sweep-corner`; choose
`SweepCorners.Mitered` or `SweepCorners.Round`), two corners too close for the section
(`modeling.sweep-corner-too-tight`), an up direction along the path (`modeling.sweep-up-along-path`), or a path that
comes back through the sweep (`construction.sweep-folds`). The default frame, `ModelSweepFrame.MinimalTwist`, turns the
section no more than the path's bending makes it; `Up(axis)` suits threads and springs, `Rail(curve)` follows a curve.

With `Multisection` one solid runs through all the sections, holes and all: each hole goes through the hole that stands
in its place in the next section, and sections whose holes differ in number or can't be told apart are refused
(`modeling.sweep-holes-differ`, `modeling.sweep-holes-ambiguous`), as are holes that wind round a closed path into each
other's places. The outline and each hole are carried by themselves, so between the sections a wall can thin, which is said
past 5% (`modeling.sweep-overshoot`), or a hole can run into another or out through the side, which is refused with the
place (`construction.sweep-failed`). Round a closed path holes that can't be proved to keep apart are refused too.

```csharp
var pipe = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 30));
Sketch tube = new Circle(4) - new Circle(2);
Sketch wider = Placement.Translation(new Vector3D(0, 0, 30)) * (new Circle(6) - new Circle(3));
Sweep([tube, wider], pipe, new ModelSweepOptions { Multisection = true });
```

The sweep covers the whole path. Sections placed short of the path's ends don't end it: it runs on past them, still
changing as it was, and says how far (`modeling.sweep-runs-on`); end the path where the sections do, or put sections at
its ends.

Between the sections it runs smoothly through them all, so where their sizes change sharply it can swell past the larger
of two neighbors or narrow below the smaller: discs of 5, 5, 5, 1, 5 and 5 reach 8.4 between the last two. Past 5% that is
said, with the size and where (`modeling.sweep-overshoot`), and past 1% where a rail's frame turns between two sections
alike: sections all of one size that a rail's or an up direction's frame turns between are best swept as one section alone.
Otherwise put more sections there, or loft them along the path with `ModelLoftOptions.Centerline` and
`LoftInterpolation.NoOvershoot`.

Round a closed path the sweep runs smoothly from the path's start to its end, but not across them, so sections that differ
leave a crease there, and the shape depends on where the path starts. Past 0.1° that is said, with the angle
(`modeling.sweep-creases`). More sections, on both sides of the start, make it less.

Along a `Rail`, each point of the path faces the rail's point at the same fraction of its length. A rail shorter or longer
than the path, or bending elsewhere, leans the section off square (`modeling.sweep-tilted`, with the angle), and one that
passes close by the path turns the section over there, said where it turns by 90° or more within a length of path as long
as the section reaches (`modeling.sweep-turns-over`). Both are warnings: the shape is made
as asked.

A tapered extrusion's section is the face's outline moved in (or out) with sharp corners: each edge offset along its own
normal, and where a corner opens so that its sides must be carried on past their ends to meet, each is carried on along
its end's osculating circle: a line along itself, an arc round its circle, a free-form curve round its circle of
curvature there (so a circle gives the same taper however it is stored). Kerf follows that outline exactly from the face
to the far end, with no kernel offset, so it is right only while that keeps the outline's shape. It fails with
`modeling.taper-changes-shape`, its `bound` the length at which the outline first changes, past the length where a side
would shrink away, a free-form side's offset would fold (a convex stretch drawn in past its radius of curvature, or a
concave one moved out past its), or two parts of the outline would touch (a slot or gap closing, or a narrow neck drawn
in until the outline would pinch into two); with `modeling.taper-corner-gap`, naming the corner and the face, where
two sides carried on past their ends curve away from each other and stop meeting (two arcs meeting at a neck, drawn in,
or a tight curve turning back from a line at a sharp corner); a sharp corner that nearly turns back (about 117° to 162°)
beside a tightly curving side is refused this way almost at once, after a move of a few microns, so Liberation Sans's p,
y and 4 are refused at a taper of a degree (the p and the 4 at half a degree); where the outline can't be followed, with
`modeling.taper-not-offset`; and where the solid built can't be confirmed as the taper, with `modeling.taper-inexact`,
carrying the whole solid to look at and its volume and the taper's as the values `volume` and `expected`. Sides that are
planes, cylinders or cones along the face's normal are drafted; any others are ruled exactly, each edge joined point for
point to its own offset at the far end (a line's side a plane, an arc's a cone, a free-form edge's a ruled surface to
its offset within 1e-7 mm), and a wire whose sides can't be ruled is lofted, the words saying why. Sides that aren't
drafted are measured against the taper's: within the tolerance it is built; past it, within
`ModelExtrudeOptions.MaxTaperDeviation` (0.05 mm by default), it is built with the warning `modeling.taper-approximate`,
whose values `largest` and `mean` say how far they stray, in millimetres, for the caller to judge; past the limit, or
with its volume more than 0.1% off, it is refused.

**Rounded corners.** With `ModelExtrudeOptions.TaperCorners = TaperCorners.Rounded`,
the section is the outline's true offset instead: each corner the taper opens out (a convex corner widening, or a
concave one narrowing) is rounded about the face's vertex at the distance moved, so its round is a cone from the vertex
at the taper's own angle, tangent to both its sides along their rulings, whatever those sides are; a corner the taper
closes stays sharp, where its sides simply meet. No side is carried on past its end at a rounded corner, so such a
corner never fails with `modeling.taper-corner-gap`: the y and 4 above are built at a degree and the p at half a
degree (at a degree the p fails as a change of shape 0.618 along, where a tight curve of it folds, which the true offset
does too). `ModelExtrudeOptions.RoundedCorners` names the vertices to round, the others staying sharp (one named where the
taper closes its corner stays sharp, as the true offset is); empty, every corner the taper opens is rounded. Each round
is made from its vertex, in the record. A wire with no corner to round is tapered exactly as with sharp corners, and a
rounded taper is never drafted or lofted: where its sides can't be ruled exactly it fails with
`modeling.taper-not-offset`. A corner is kept sharp only where its sharp corner lies within 1e-7 mm of its round at the
far end; where the round would then be too small to be an edge (a spike's tip widened by a few millionths of a degree),
it fails the same way, saying so. Shelled with a cap left open, a rounded taper is recognised and built exactly, as any
taper is, with the intersection join; with the arc join where Kerf can't build it exactly (outwards, or a concave corner
kept sharp on a curved side), or offset whole with either join, it is the kernel's offset's, which can't move a cone at
its apex, and fails, saying so and, with a cap open, that the intersection join shells it exactly.

**A taper shelled.** `Offset` with `Openings`, or `Hollow`, of a solid that is a taper along its profile's normal is built
exactly, with no 3D offset: a side of constant slope moved by t along its normal is the same side moved by t / sin α
along the extrusion, so the shell's other side is the taper itself carried on past its ends and moved, cut to a floor
and a roof as thick as the walls (or to the cap's own plane, where a cap is left open). The solid is recognised from its
geometry, wherever it has been moved, by its two parallel caps and its sides of one slope, and only if the taper rebuilt
from its cap lies on it within 1e-7 mm, face for face; so a taper changed in any way is shelled as any other solid is.
Both joins are built inwards and the intersection join outwards, with either cap or both left open; the arc join rounds
a corner concave for the solid with a cylinder of the shell's thickness about the taper's corner edge, where two lines
meet there. Where the shell's other side would change shape (its outline moved in until a side shrinks away, a corner's
sides stop meeting, or a hole meets the outline), it fails as the taper would, with `modeling.taper-changes-shape` or
`modeling.taper-corner-gap`, its `limit` the most thickness that keeps its shape; a shell whose floor and roof meet,
or whose walls fill the taper, fails with `offset.too-large`, its `bound` the thickness no shell reaches where that is known. A slanted taper, a side face left open, the arc join
outwards, and a concave corner whose edge is curved (a line meeting an arc or a Bézier) with the arc join, are left to
the kernel's offset, as before.

### Regions: faces from any curves

`FillOutline` makes one face from curves that join into one closed loop. `FindRegions` takes any curves in one plane,
open or closed, crossing, overlapping, dividing one another or with tails, and gives a `Result<Sketch>` with a face for
every bounded region they enclose, as Fusion's profiles: a line across a frame makes two faces, two crossing circles
three, and a closed curve inside a region a face of its own and a hole in the one round it.

```csharp
Curve frame = new Polyline([new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 20, 0), new Point3D(0, 20, 0)], close: true);
Curve divider = new Line(new Point3D(25, 0, 0), new Point3D(25, 20, 0));
Curve tail = new Line(new Point3D(40, 10, 0), new Point3D(50, 10, 0));
Result<Sketch> regions = FindRegions([frame, divider, tail]);   // 2 faces: 500 and 300
// warning modeling.curves-enclose-nothing: 1 curve encloses nothing and was left out: curve 3, from (40, 10, 0) to (50, 10, 0).
Result<Part> left = Extrude(regions.Value.Faces().OrderBy(Axis3D.XAxis).First(), 5);   // 2500

Result<Sketch> lens = FindRegions([new CenterArc(new Point3D(0, 0, 0), 10, Angle.Zero, Angle.FullTurn),
                                   new CenterArc(new Point3D(12, 0, 0), 10, Angle.Zero, Angle.FullTurn)]);   // 224.700, 224.700, 89.459
```

- **The order is stable:** by area, largest first, then by the centre's x and then y in the plane (areas equal to a
  billionth of the largest, positions to 1e-6, count as equal), so `Faces()[i]` or a selector picks the same region
  every time.
- **A face keeps only the edges that bound it.** Curves that bound no region (tails, stray lines, a line from an outline
  to a hole in it) are left out with the warning `modeling.curves-enclose-nothing`, whose `Shapes` they are and whose
  message gives their ends; a curve part of which bounds a region (a line running on past a frame) isn't named. Edges
  on one line, circle or spline that meet where no other edge does are joined into one.
- **The plane** is found from the curves, facing up (towards +y in a vertical plane, then +x), or given:
  `FindRegions(curves, Frame3D.XZ)` gives faces whose normal is the plane's. Curves not in it fail with
  `modeling.regions-not-planar`, naming them; curves that enclose nothing fail with `modeling.no-regions`.
- **Ends meet within the curves' own tolerances** (1e-7 for curves Kerf makes), so a gap of 1e-8 closes and one of
  1e-5 doesn't: the curve that falls short is a tail, and the warning names it.
- A spline that crosses itself makes a region each side of the crossing.

### Text: embossing and engraving

`Text` is a sketch of a string's faces, the holes in letters as holes, as build123d's is. Extrude it up from a face to
emboss it, or down into one to engrave it:

```csharp
using Kerf.Fonts;   // FontStyle, TextAlign

Part plate = new Box(80, 30, 4);
Sketch label = new Text("KERF 0.5", 10, new ModelTextOptions { Font = "Liberation Sans", FontStyle = FontStyle.Bold });
Sketch onTop = label.Moved(Placement.Translation(0, 0, 2));   // on the plate's top face
Part embossed = plate + Extrude(onTop, 1).Value;                   // 9600 + 129.622 = 9729.622
Part engraved = plate - Extrude(onTop, -0.5).Value;                // 9600 - 129.622 / 2 = 9535.189

// A note in lines, its box's top left at the origin
Sketch note = new Text("Line one\nLine two", 5, new ModelTextOptions { Font = "Liberation Sans", HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Top, Align = new Alignment(Align.Minimum, Align.Maximum) });

// Along a path: each character upright on the curve
Sketch arc = new Text("ROUND THE ARC", 6, new ModelTextOptions { Font = "Liberation Sans", HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Path = new CenterArc(new Point3D(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(180)), PositionOnPath = 0.05 });
```

- The size is the font's em in model units, as in build123d: a capital is about 0.7 of it.
- The settings are a `ModelTextOptions`: `Font`, `FontPath`, `FontStyle`, `HorizontalAlignment`, `VerticalAlignment`,
  `Align`, `Path`, `PositionOnPath`, `SingleLineWidth` and `Rotation`. `text.Options` holds them as used (the family
  found, its file, the strokes' width), so `new Text(t.Content, t.FontSize, t.Options)` makes the same text.
- `PositionOnPath`, 0 to 1, is where on the path the text's insertion point goes: its start with
  `HorizontalAlignment = TextAlign.Left`, its middle with `Center`, the default. Letters past an end of an open path run on
  straight there, with a warning, `modeling.text-failed`.
- Fonts are found by family among those installed for everyone and for you, on Windows, macOS and Linux, or read
  from `FontPath`. Kerf's default is Liberation Sans, which it carries, so text that names no font is the same on every
  machine (build123d's is Arial, which most Linux machines haven't). Where a family asked for isn't installed,
  Liberation Sans, which has Arial's widths, stands in, with a warning, `font.substituted`, on the text
  (`text.Warnings`) and on `Text.Make`'s result.
- `Text.Make(…)` gives the same as a `Result<Text>`: a character the font has no glyph for fails as
  `font.missing-glyph`, naming it, where build123d draws an empty box; an empty text as `font.text-empty`.
- A single-stroke engraving font (one whose family starts with "olf " or says "SingleLine") draws its strokes at
  `SingleLineWidth`, 4% of the size by default.

### Patches: a surface across a closed loop

`Patch` spans one closed loop of edges, wires or curves with a face: a lid for an open box, a cap for a swept tube, a
surface between curves. The edges may come in any order and either way round. `Enclose` sews patches and other faces
into a solid:

```csharp
Part box = new Box(20, 20, 10);
Face top = box.Faces().MaxBy(f => f.Center().Z);
var walls = box.Faces().Where(f => !f.IsSame(top)).Select(f => (IShape)f).ToList();
var rim = top.Edges().Select(e => (IShape)e);

Patch lid = new Patch(rim);                              // a plane: lid.Report.Construction is Plane
Part closed = Enclose([.. walls, lid]).Value;             // 20 · 20 · 10 = 4000

// Four curved sides: a Coons patch, on its boundary exactly
Edge[] sides = [new Spline(new Point3D(0, 0, 0), new Point3D(5, -1, 2), new Point3D(10, 0, 0)).Edges()[0],
                new Spline(new Point3D(10, 0, 0), new Point3D(11, 5, 2), new Point3D(10, 10, 0)).Edges()[0],
                new Spline(new Point3D(10, 10, 0), new Point3D(5, 11, 2), new Point3D(0, 10, 0)).Edges()[0],
                new Spline(new Point3D(0, 10, 0), new Point3D(-1, 5, 2), new Point3D(0, 0, 0)).Edges()[0]];
Patch roof = new Patch([.. sides]);                      // roof.Report.Construction is Coons, Deviation 0

// Tangent to a cone's side along its rim: the cone itself, up to its apex (Quadric)
Part cone = new Cone(10, 5, 10);
Face side = cone.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
Edge rim2 = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
Result<Patch> dome = Patch.Make([rim2], new PatchOptions { TangentTo = [side] });
```

- **Which surface.** A loop in one plane gives a plane, exact. A loop on a sphere, or asked tangent all round to faces
  on one sphere, cylinder, cone or torus, gives that surface trimmed by the loop, exact (`Quadric`, below). A loop of
  exactly four sides (a side is a run of edges meeting smoothly) with nothing asked tangent gives a Coons patch: its
  edges are the loop's curves exactly. A loop of three or of five to eight sides, with or without faces asked tangent
  (`TangentTo`) or curvature continuous (`CurvatureTo`), or of four asked either, and no points asked, gives a
  variational fill (`Variational`): one trimmed B-spline surface of least bending over the loop, within
  the tolerance of its boundary and settled inside to half of it (it's refused, `modeling.patch-unsettled`, if it
  doesn't settle). Where the fill doesn't apply, or a patch is asked through points (`Points`), the patch is a plate:
  an approximated surface, within the tolerance of its boundary. The fill doesn't apply to two sides or more than
  eight, nor to a loop with a reflex corner, a corner turning less than 30° (nearly straight: the fill pinches there)
  or within 10° of turning right back, corners whose turns can't be compared along their sides, sides whose lengths
  make no polygon, a side whose curve over the fill's domain can't be fitted, or a fill that pinches at a corner anyway
  (curving more than 6 times as tightly close to the corner as elsewhere). Where the plate is
  refused too, the refusal carries the fill's reason as the warning `modeling.patch-fill-declined`. Irregular loops of
  five to eight sides (uneven sides, mixed corners) are mostly beyond the fill: they decline or are refused, loudly,
  rather than built. `patch.Report`
  says which (`Construction`), how many sides, the tolerance applied (`AppliedTolerance`), the largest distance from
  the loop (`Deviation`, found by sampling each edge densely and refining around every peak), and for each edge given
  the patch's edge along it, its distance, the angle it meets a `TangentTo` face at (`TangentAngle`), and the face it
  was made tangent to with how that edge was found on it (`Match`: the face's own edge, or one lying along it).
- **Tolerance.** By default 1e-5 times the loop's size, at least 1e-6 mm, with no ceiling (the patch rule, see
  [Tolerances](#tolerances-the-size-rule-scopes-and-overrides)); a `Tolerance` you give is used as given
  (`Report.AppliedTolerance` says which, and which term set it). A patch further from its boundary than that fails, `modeling.patch-inexact`, with the
  figure. One off by more than the boundary edges' own tolerance, within the patch's, succeeds with the warning
  `modeling.patch-tolerance-raised` and the figure, naming the patch's edges that carry the larger tolerance:
  everything made from them inherits it. A tolerance grown without a word is how a later Boolean goes quietly wrong,
  so every raise is said. Inside, a plate is only as true as its boundary: with no face asked tangent, it lies about
  2.5 times that distance from the plate of the exact loop at most (the most the check below lets the boundary's bend
  grow; an estimate, as the check tries one bend), which may be more than the tolerance, and the warning gives it as
  `inside`. On a quadric (below), the loop is
  held to at least its edges' own tolerance, as an exact surface can't meet an edge better than the edge lies on its
  face; `AppliedTolerance` says what was used.
- **Points.** `Points` are measured to the finished face, inside its boundary. A point further off than the tolerance
  fails `modeling.patch-inexact`; one that lies outside the loop altogether fails `modeling.patch-point-outside`,
  naming the point and its distance.
- **Tangency.** `TangentTo` makes the patch tangent (G1) to each face along the loop's edges lying on it: the face's own
  edges, or edges lying along one. An edge along part of one, such as `edge.Trim(0, 0.5)`, is taken too.
  Beside an edge that is one of that face's edges whole, such a part is held (since 0.14.0) where the patch can be made so.
  Where it can't, as where the loop's next edge leaves the face at its end, or most often where the patch is a plate, it is
  passed over and the crease there stays, with the warning `modeling.patch-tangent-face` naming the edge and giving how far
  the next edge leaves the face, to compare with `AngularTolerance`, or the crease left. Several that can't be held
  together are all passed over, though one alone might be held. Asked `CurvatureTo`, such an edge is passed over too
  where the next edge only bends differently from the face; `TangentTo` can still hold it. The report's `Edges` say
  which were held. The angle is measured with a side, from 0° (the patch carries on smoothly from the face) to 180°
  (it folds back over it), so a patch turned the wrong way is caught too. A patch that meets a face at more than
  `AngularTolerance` (0.01°) fails, `modeling.patch-not-tangent`, with the angle: a cylinder's top asked tangent to
  its side would have to turn straight down, which a plate can't, and a box's top asked tangent to itself along its
  rim would have to fold back. A corner where two such edges' faces meet at an angle (a box's top asked tangent to its
  walls) can't be tangent to both, and fails `modeling.patch-corner-overconstrained`, naming the corners.
- **Curvature (G2).** `CurvatureTo` makes the patch tangent to each face along its edges and bending as the face bends
  there: the same normal curvature in every direction, which is the same curvature across the edge (Class-A style
  transitions, a hole closed so its highlights run on unbroken). It's measured densely along every such edge, over
  every direction at each point, relative to the larger of the two surfaces' largest curvatures and one over the
  loop's size (Kerf's continuity rule's formula), and held to `CurvatureTolerance`: **1e-3 by default, the patch's own
  figure**, as its tangency is held to `AngularTolerance` rather than the loft's 1e-7 rad. The patch approximates its
  loop (within `Tolerance`), and its bending along an edge follows that approximation: a position error δ wobbling
  over a cell of size h bends the surface by about δ/h², so the 1e-6 that lofts and bridge curves are held to, being
  exact, is out of any fill's reach. The fill reaches 1e-7 to 3e-4 on the tests' holes. The report says the figure
  (`CurvatureError`, and each edge's with where it is largest, `CurvatureErrorAt`). A patch past its tolerance fails,
  `modeling.patch-not-curvature-continuous`, naming the edge, the point and both curvatures across the edge there.
  Only the variational fill is built for curvature (a plane or quadric only where the faces themselves continue on
  it): a loop it doesn't take (two sides, more than eight, points asked, a corner it declines) is refused, never left
  to the plate. A corner no surface can bend at as asked fails `modeling.patch-corner-overconstrained` before anything
  is built: two curvature edges whose faces bend differently there (a filleted box's corner asked curvature
  continuous to all three fillets: each bends across the other's axis; ask tangency instead, or blend the corner),
  or an edge meeting a curvature edge whose curve bends unlike the face along its way.

  ```csharp
  // A four-sided hole closed G2 to the faces round it
  Result<Patch> cap = Patch.Make(holeEdges, new PatchOptions { CurvatureTo = [.. faces] });
  // cap.Value.Report.CurvatureError: the largest relative curvature error measured, e.g. 3.5e-5
  ```
- **Refused before anything is built:** a loop that doesn't close (`modeling.patch-not-closed`, with the gap), isn't one
  loop (`modeling.patch-not-one-loop`), crosses or turns back on itself (`modeling.patch-loop-crosses`), or encloses no
  area (`modeling.patch-degenerate`: on a line, two edges on one another, or a sliver). Gaps under a tenth of the
  applied tolerance are closed. Small fillets and chamfers in a rim (down to 0.001 mm) are not mistaken for crossings.
- **What decides a plate's middle.** A plate held only by its boundary is shaped by its edges and nothing else. Where
  no face is asked tangent, the plate is of degree 2, which its boundary always determines, but which follows sharp
  corners less closely: a loop with corners is often refused as off its boundary (`modeling.patch-inexact`, with the
  figure). Most such loops of three or five to eight sides now go to the variational fill instead; for the rest, patch
  the loop in parts of four sides each, which are Coons patches, exact on their boundaries. Where a face is asked tangent, the plate is of degree 3, its tangency holding its shape.
  Patch checks each plate before handing it back:
  - inside its boundary, the face is compared with a far finer approximation of the same plate, and refused as inexact
    if it lies further than the tolerance from it;
  - with no tangency, the boundary is bent very slightly and the plate built again: a settled plate moves no more than
    about as far as the bend, and one that moves more than 2.5 times as far hangs on its boundary's smallest details;
  - asked tangent, the plate is built again from its boundary sampled half as finely again, and refused if its inside
    moves by more than half the tolerance. A point inside that the tangent surface doesn't pass through, such as a
    sphere's top asked of a cap tangent to the sphere, pulls the plate by an amount that depends on the sampling, and is
    caught here.

  Either of the last two fails `modeling.patch-unsettled`, with the figures. A plate that folds over on itself fails
  `modeling.patch-folds`, with where. So does a Coons patch that folds or passes through itself (a wall wound more than
  once round, its ends through each other), where no plate can be made of its loop instead. A Coons patch that turns back
  over itself without touching, as past a corner that turns in, is made, with `modeling.patch-folds` as a warning saying
  where and how far over itself it lies: look at it, and patch the loop in parts from that corner. A variational fill is
  refused the same way where it folds or passes through itself within its loop, or comes within a micron of doing so; what its surface does past the loop
  doesn't matter. One that comes within its tolerance of itself without touching is made, with the warning. The crossing is
  looked for on a grid of 96 by 96 cells over the fill, so one smaller than a cell can be missed, and a fill the check
  can't decide on is made without a word.
- **Sides that are arcs** give the exact Coons patch of them (since 0.14.0), whose shape changes smoothly as an arc widens.
  Where that patch folds or passes through itself, about 1 random loop in 100, the older blend of the sides' control points
  is made instead, if it is sound, with `modeling.patch-folds` as a warning. The shape jumps there from that of a loop a
  little different (by 0.18 to 4.8 mm on random loops 30 to 40 across, up to 12.7 % of the size). Near where the blend
  comes to cross itself too, a loop can be made or refused by turns as its bows change by a ten-thousandth; what is made is
  sound. If the shape must be steady, patch such a loop in parts. Two straight sides opposite each other, joined to arcs of
  unlike angles, still jump where a wide arc passes 150° or 300°, by up to 0.13 mm.
- **When the fill is refused for its accuracy,** the message ends with the settings its finest grids would have met (`Tolerance`, `AngularTolerance`,
  `CurvatureTolerance`): give those, if they will do, or patch the loop in parts.
- **Loops on a sphere or another quadric.** Where every edge is asked tangent to faces lying on one sphere, cylinder,
  cone or torus, the patch is that surface itself over the region the loop bounds on the side away from the faces: a
  sphere's cap, a cone's tip, a window in a tube's wall, exact and as smooth across the rim as the surface. Where nothing
  is asked tangent and the loop lies on a sphere (an octant of quarter circles, a filleted box's corner), the patch is
  the smaller of the two parts of the sphere it divides. `Report.Construction` is `Quadric`. The surface's seam and poles
  may lie inside the region (a tilted cap, a window round a sphere's pole, one across a torus's outer equator): the
  patch is still one face of the surface, measured along every piece of the loop. Where the region is truly ambiguous,
  the patch fails `modeling.patch-region-ambiguous`, naming the edge: faces asked tangent on both sides of the loop, or
  a loop that halves its sphere with nothing to say which half. Anything else that keeps the surface from being used (a
  rim that bounds no region of it, such as a cylinder's end, where the cylinder goes on; a cap that can't be made, or
  measures off the loop) leaves the loop to the Coons patch or the plate.
- **Time.** A patch has no time limit (decision 3695); its work is bounded by its own budgets (the fill's finest grid,
  the plate's degree and segments). The variational fill runs to its end and the plate is tried only where the fill
  refuses, never chosen by the clock (decision 3698), so the same loop gives the same surface on every machine. Bound
  the time with a token or `Cancellation.Within` (see *Long operations*): past it the patch throws
  `TimeLimitExceededException`.
- **`Enclose`** sews faces of any surface within its default tolerance (or `EncloseOptions.Tolerance`) into one solid, turned outward,
  and checks what it made. Faces that leave edges free fail `modeling.enclose-open`, the free edges its shapes, each
  opening listed (see *Sewing* below); an edge shared by more than two faces, `modeling.enclose-not-manifold`; faces that
  cross one another, `modeling.enclose-self-intersects`, the two faces its shapes; a solid with no volume,
  `modeling.enclose-no-volume`; a face given twice, and anything else that doesn't make one valid solid,
  `modeling.enclose-invalid`, with the reason. A closed surface of one face, a sphere or a torus, encloses its solid too.
- **Faces that go through one another** are refused by `Enclose`, `modeling.enclose-self-intersects`, also where the crossing
  touches no edge of either: two arched patches whose middles go past each other, or a bump in a floor that goes out through a wall.
  The value `depth` estimates how far, and can be far off where a face bends sharply; a crossing found by the faces' section has
  none. If the depth is more than the tolerance asked but no more than the two faces' loosest edges and corners state together, the
  part is built with the warning `kerf.faces-cross`, the depth and the two faces in it.
- **A crossing can still go unsaid:** one that lies within about 0.1% of the face's width of a side the two faces share (0.3 mm on a
  face 300 wide), or further in where the two are steep to each other there; or one narrower than about a thirtieth of the face's
  length, beside such a side too. Two were built without a word: a lid that goes 0.1 mm through the floor over 4.2 × 10.4 mm, beside
  a side they share of a 400 × 300 face; and a 40 × 30 × 10 box under a lid with 24 small bumps in a row towards a wall, 1.65 mm
  apart, one of them 0.3 mm out through it (at 1 mm it was refused). Whether such a crossing is found can depend on how the part is
  turned: the same lid can be built as drawn and refused turned. `Enclose` doesn't look for a face that goes through itself or folds
  over in its own plane, or for two that lie on each other, either. A box whose floor folds so can be refused,
  `modeling.enclose-invalid`, or built with no word of the fold: it can turn on the last digits, so on the system and on where the
  box stands. And `Sew` looks for no crossing at all. To look for one yourself:
  - **First, `Section` of the part by a plane through the place where the faces come nearest.** It gives two faces where the part is in
    one piece there, and one face where they are held a little clear. A plane beside the crossing shows nothing.
  - **The distance between the two faces** (`a.Distance(b)`), if they share no edge or corner: 0, but for rounding, where they touch or
    cross, and the gap where they are clear.
  - **The volume,** beside one worked out for the shape you meant, by a formula or another program. It shows a deep crossing only: a
    floor 0.3 mm through the wall of a 400 × 300 × 100 part is off by less than one part in a million. `Volume` beside the mesh's volume
    shows nothing, as both count the crossing alike.
  - `Validate` passes these parts, and `Intersect` and `BooleanOperations.Section` of the two faces find no crossing.
- **Faces that had to be sewn a second time,** with edges fitted closer, are the exception: `Enclose` and `Sew` then give a result only
  where every two faces are proved not to go through one another, and no face to fold or go through itself. Faces that share an edge or
  a corner can still overlap by up to twice the sewing tolerance. Where there is no proof, the failure is the first sewing's, `modeling.sew-inconsistent`.
  Parts with faces that share a curved edge lying in no plane, with offset surfaces, with a surface turned round an axis from a
  spline, or with a face that runs on past the end of its spline's knots, always keep that refusal. 0.13.1 closed some of the last kind.

### Sewing: openings, gaps and quilts

`Enclose` makes a solid of faces that close; `Sew` makes one sheet of faces that needn't (an open quilt of patches,
network surfaces, lofts' faces); `Openings` says what keeps faces from closing. Each sews within a tolerance, by default
the larger of 1e-6 mm and 1e-9 of the diagonal of the faces' box (so 1e-6 mm for anything up to 1 m across, and 1e-9
of a larger model's size: 1e-5 mm at 10 m); a tolerance you give is used as given. None grows a tolerance silently: a gap closed past the edges'
own tolerances is the warning `modeling.sew-tolerance-raised`, with the gap and where.

```csharp
Part box = new Box(20, 20, 10);
var top = box.Faces().MaxBy(f => f.Center().Z);
var walls = box.Faces().Where(f => !f.IsSame(top)).Select(f => (IShape)f).ToList();

// One opening, the rim: its loop patches it
Opening rim = Openings(walls).Value.Single();          // rim.Edges.Length 4, rim.Gap 10 (Measured), from its own other edges
Part closed = Enclose([.. walls, new Patch([rim.Loop!])]).Value;              // 4000

// The top lifted 0.03 off the walls: two openings, 0.03 apart, refused with the figure ...
var lifted = top.Moved(Placement.Translation(new Vector3D(0, 0, 0.03)));
Result<Part> open = Enclose([.. walls, lifted]);        // modeling.enclose-open: "... 0.03 mm at most from another opening's edges ..."
// ... and sewn with a tolerance past it, saying so
Result<Part> sewn = Enclose([.. walls, lifted], new EncloseOptions { Tolerance = 0.05 });   // warning sew-tolerance-raised, gap 0.03

// A quilt of any faces; the side of a slot from one of its edges
Sketch quilt = Sew([.. walls]).Value;
Part slot = Extrude(new SlotCenterToCenter(20, 6), 5).Value;
Wire rimOfSlot = TangentChain(slot, slot.Edges().Where(e => e.GeometryKind == GeometryKind.Line).MaxBy(e => e.Center().Z)).Value;   // 40 + 6π long
```

- **Openings.** An opening is a run of free edges (each on one face only) round a hole, in order: `Opening.Edges` (the
  edges you gave, so `Opening.Contains(edge)` finds the opening of a picked edge) and `Opening.Loop`, the edges as one
  closed wire, ready for `Patch` (null where they don't close into one loop). `Opening.Gap` is the farthest any point of
  its edges is from another opening's edges, at `GapAt`; for the only opening, from its own other edges. A seam left open
  shows as two openings whose gap is its width, and a slit as one opening whose gap is its width: a tolerance past it
  sews them. A missing face shows as a large gap (about half its width). It is null only for a lone round hole of one
  edge. The figure is measured along the opening's edges at every knot and several points in each span, each local
  largest refined; each distance is one between actual points. It is sampled, not proved: a feature narrower than the
  sampling on a curve without knots there could still be missed.
  `modeling.enclose-open` lists the same, and one info `modeling.enclose-opening` follows it for each opening, with its
  loop, `edges`, `gap` and the point.
- **Gaps closed.** Two edges each within its own tolerance of a curve may be the sum of their tolerances apart; a sewn
  edge made of edges further apart than that is said, `modeling.sew-tolerance-raised` (`gap`, `tolerance`, `count`,
  `x`, `y`, `z`, the sewn edges its shapes). The result carries it, and so does every part made from it.
- **Raised tolerances.** The sewing may keep an edge that lies off one of its faces by more than the tolerance it gave it
  (a wall's top with a bump, sewn to a flat top: the bump stays in the edge). Every edge sewn from two or more edges is
  measured against its own faces, as the kernel reads a tolerance (its curve against the face's surface through its
  curve on the face), and one lying further off has its tolerance raised to state it: 1.1 times its largest deviation,
  its vertices with it. The warning says how many were raised and to what (`raised`, `distance`, `raised-tolerance`).
  The faces you gave are not changed. Where 1.1 times the deviation is past the tolerance you gave, the result is
  refused, `modeling.sew-inconsistent`, unless the edge lies along its 3D curve within the tolerance asked (its curve on
  a face traces the same curve at another pace, as where a disk is sewn to a rational tube): then it is raised past
  the tolerance asked, counted `along`, and the warning says by how much (`past-asked`). **A raised tolerance is a wider fuzz:** later Booleans and checks treat
  anything within it of that edge as touching it, and **features smaller than about ten times the raised tolerance near
  that edge may be lost by later Booleans** (a notch of 0.04 cut at an edge raised to 0.0656 vanishes; the Boolean
  warns `boolean.loose-input`). Sew with the smallest tolerance that closes your gaps.
  A corner can also keep a tolerance past the one asked, though the edges there lie within it: corners of about 1e-5 were
  seen at the default 1e-6. This holds for any sewing, not only one whose edges were fitted closer (`SewOptions.RefitEdges`).
  Where `Enclose`, `Sew` or `Openings` had to sew the faces a second time, with edges fitted closer, the same warning says
  so, with the loosest corner's tolerance and the one asked (`corner-tolerance`, `asked`). Otherwise no warning need say so:
  read the vertices' `Tolerance` where it matters.

  ```csharp
  // A wall whose top has a bump of 0.05, sewn at 0.1 to a flat top: the edge keeps the bump, 0.05 off the top's plane
  Result<Part> bumped = Enclose([.. faces], new EncloseOptions { Tolerance = 0.1 });
  // warning sew-tolerance-raised: raised 1, distance 0.0597 (the spline through the bump overshoots it), raised-tolerance 0.0656
  ```
- **`Sew`** takes faces of any surface (and shapes holding them) and makes one sheet, a `Sketch` of one shell, checked
  valid with no edge on more than two faces, or fails `modeling.sheet-failed`. `SheetOptions.MergeCoplanar` merges the
  faces in one plane that touch first.
- **`TangentChain(within, picked)`** follows `within`'s edges from the picked one, at each end along the one edge whose
  tangent carries on within 0.5° (or the angle you give), and stops where none does or more than one does. A closed run
  is a closed wire.

### Wireframe: points, splines through them, curves joined

Curves in space are built from points: points found from geometry and numbers, splines through them with conditions on
their tangents, and curves joined end to end, smoothly where you ask. Each point is exact or a failure; none is
guessed.

```csharp
Edge arc = new ThreePointArc(new Point3D(0, 0, 0), new Point3D(10, 10, 0), new Point3D(20, 0, 0)).Edge;
Point3D quarter = ReferencePoints.Along(arc, 0.25).Value;                                   // (2.929, 7.071)
Point3D back = ReferencePoints.Between(arc, new Point3D(20, 0, 0), new Point3D(10, 10, 0), 0.5).Value;   // (17.071, 7.071)
Point3D p = ReferencePoints.Cylindrical(Axis3D.ZAxis, new Vector3D(1, 0, 0), 5, Angle.FromDegrees(90), 3);   // (0, 5, 3)

Spline spline = new([
    new SplinePoint(new Point3D(0, 0, 0)).With(new SplineTangent.PerpendicularTo(Frame3D.XY)),   // leaves straight up
    new Point3D(10, 5, 8),                                                                          // free
    new SplinePoint(new Point3D(20, 0, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 0))], Weight = 2 },
]);

Line line = new(new Point3D(-10, 0, 0), new Point3D(0, 0, 0));
Curve joined = Curve.Join([line,
                           new Spline(new Point3D(0, 0, 0), new Point3D(5, 4, 0), new Point3D(10, 0, 0)),
                           new ThreePointArc(new Point3D(10, 0, 0), new Point3D(15, -5, 0), new Point3D(20, 0, 0))],
                          smoothAt: [0, 1]).Value;   // the spline bent to meet both smoothly
foreach (CurveJoin join in joined.Joins().Value)
    Console.WriteLine($"{join.Index} at {join.Point}: {join.Angle.Degrees}°, smooth {join.Smooth}");
```

- **Along a curve** (`ReferencePoints.Along(edge or wire, fraction)`) is the point at that fraction of the arc length,
  as the edge runs (a reversed edge from its other end), 0 its start and 1 its end exactly. A wire's edges are walked as
  they run in it, one after another. `Between(curve, from, to, fraction)` goes by arc length from one point on the curve
  towards the other, whichever way that is on an open curve; on a closed one the way it runs, across its start if that
  is between them. A point more than 1e-6 off the curve fails with `modeling.point-not-on-curve`, saying how far.
  `edge.ParameterAtPoint(point)` is the other way round: the same arc-length fraction. The outline of a cylinder's,
  cone's or torus' side runs along its seam twice, and a curve can cross itself: `ParameterAtPoint` gives the first place
  there, and `Between`, `Trim` and `TangentAt` given a point within 1e-6 of both passes fail with
  `modeling.not-measurable`: give the position.
- **On a face** (`OnFace(face, u, v)`) takes u and v as fractions of the face's parameter box, not of its area or of
  any length; the point is then checked inside the trimmed face (a hole, or a disc's corner of its box, is outside),
  else `modeling.point-outside-face`.
- **Where an edge meets a face** (`ReferencePoints.Intersection(edge, face)`) is the one crossing or touch, else
  `modeling.intersection-count` with how many crossings, touches and stretches there are; `Intersections(edge, face)`
  gives them all, each with its extent along the edge, its side and flags (options that leave the tolerance unset keep
  1e-6). Nothing within 1e-6 of the face (its edges included) is missed, and nothing further than 1.1e-6 is given,
  except within an edge's own larger tolerance (flagged `OnBoundary`). A run along the face longer than 1e-3 is a
  stretch, its side read at its ends; an exact tangency is one touch. Lines, conics, Bézier, B-spline and offset edges
  against planes, cylinders, spheres, cones, tori, B-spline, Bézier, extruded, revolved and offset faces are certified,
  the face's own edges of those kinds too; a curve lying along a freeform face is a stretch, or where shorter than
  the stretch length a touch that may be two crossings, with a warning; other kinds fail
  `measurement.intersection-unsupported`, and work beyond the limits `measurement.intersection-unsettled`, never a
  partial answer.
- **Cylindrical and spherical** points are about an axis, from a reference direction (made square to the axis),
  turning right-handed about it; quarter turns and the poles (elevation ±90°) are exact. A negative `along` goes back
  along the axis.
- **A spline's points** are each free, or hold every condition given at once: `Along` a direction (its sign counts),
  `PerpendicularTo` a plane (along the plane's +normal; flip the frame for the other side), `TangentTo` a plane, or
  `TangentToFace` (the point must be on the face). Two planes fix their common line. Each condition is measured on the
  curve made, to 1e-9 rad; conditions that disagree fail with `modeling.spline-tangents-conflict` (its `point` and
  `angle`), a plane the curve would cross square with `modeling.spline-tangent-undefined`, and points in a row closer
  than 1e-6 with `modeling.spline-points-coincident`. `Weight` is the tangent's length, the curve's speed there: smaller
  turns tighter, larger carries the direction further; left out, it is 1 on a closed spline, and on an open one a length of about 1
  taken from the points near it, the same however the points and tangent are turned together. A weight here (and
  a `BridgeEnd`'s `Weight`) is a tangent's length scale, not a NURBS (rational) weight as `BSpline`'s and `Bezier`'s are.
- **Joined** (`Curve.Join(elements, smoothAt)`), each element starts where the one before it ends, within the larger
  of the two ends' vertex tolerances (1e-7 for curves Kerf makes), as `Wire.FromEdges` joins edges; a wider gap fails
  with `modeling.path-not-joined`, giving the distance and that tolerance and saying whether the next element reversed
  would fit. A join named in `smoothAt` (join i
  is where element i meets i + 1; the last, where the curve closes) is made smooth by bending the splines beside it,
  through their own points; lines, arcs and other fixed curves aren't changed, so two fixed curves must already meet
  within Kerf's angular tolerance, or it fails with `modeling.join-not-smooth`, giving the angle. `Joins()` reports
  every join of any curve that is one chain, with the angle it turns through, measured on the curve as it is now; each
  join's `Index` is the index in `Edges()` of the edge it ends.

Before 0.12.0, `Spline` took `tangents` (two, or one per point) and `tangentScalars`. Now each point carries its own:
`new Spline(points, tangents: [t0, t1])` is
`new Spline([new SplinePoint(p0) { Tangents = [new SplineTangent.Along(t0)] }, …, new SplinePoint(pn) { Tangents = [new SplineTangent.Along(t1)] }])`,
and a scalar s is that point's `Weight = s`. The curves are the same, except (from 0.13.0) where a tangent without a weight
lies along no axis: its length no longer depends on how the model is turned.

### Bridge curves: a smooth curve between two curves

`BridgeCurve` joins a point on one curve to a point on another with one Bézier, meeting each with the continuity you
ask: `GeometricContinuity.G0` (position), `G1` (tangent), `G2` (curvature, the default) or `G3` (curvature's rate of
change too). Each `BridgeEnd` is a curve (an edge, a wire or a curve object) and where on it: a fraction of its length
(0 its start, 1 its end) or a point on it, anywhere along it.

```csharp
var a = new CenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(90));
var b = new Spline(new Point3D(-3, 3, 0), new Point3D(-4, 5, 0), new Point3D(-2, 7, 0));
// G2 from the arc's end into the spline's start, a little tighter at the arc
var bridge = new BridgeCurve(new BridgeEnd(a, 1.0) { Weight = 0.8 }, new BridgeEnd(b, 0.0));
// G3 from the arc's start, and into the spline 30% along it, arriving against its direction
var other = BridgeCurve.Make(new BridgeEnd(a, 0.0) { Continuity = GeometricContinuity.G3 },
                             new BridgeEnd(b, 0.3) { Flip = true });
Console.WriteLine(bridge.Report.End.CurvatureError);   // measured, under 1e-6 (rounding level in practice)
```

- **Which way.** At an end of an open curve the bridge always carries on from it, outward (from a start it leaves
  against the curve's direction). Inside a curve, or anywhere on a closed one, the start leaves along the curve's
  direction and the end arrives along its curve's, so the chain runs on the curves' own way; `Flip` turns either the
  other way there. `Flip` at an end of a curve fails, `modeling.bridge-flip-at-end`, but at a G0 end, where
  direction means nothing, it is passed over.
- **Tension.** `Weight` is the bridge's speed at that end as a multiple of the chord (the straight distance between the
  ends): 1 puts a cubic's tangent pole a third of the chord out; smaller turns sooner, larger carries the curve's
  direction further. It depends on the geometry only, not on how the curve is parametrized, and every weight keeps the
  continuity asked (the curvature pole is scaled by the weight squared).
- **Degree.** One more than the two ends' orders together: a line for G0 to G0, a cubic for G1 to G1, a quintic for G2
  to G2, degree 7 for G3 to G3.
- **Measured.** After it is built, each join is measured on the bridge against the curve and held to Kerf's one rule
  for smoothness, the loft's: the gap within 1e-7, the tangent within 1e-7 rad, the curvature (and for G3 its rate of
  change) within 1e-6, relative to the larger curvature or one over the chord. `Report` gives each end's `Gap`,
  `TangentAngle`, `CurvatureError` and `CurvatureRateError` whatever was asked, the bridge's `Degree`, its
  `MaxCurvature` and its `Inflections`; a join that misses fails, `modeling.bridge-not-continuous`.
- **Refused:** a point off its curve (`modeling.point-not-on-curve`, value `distance`); an end where the curve has no
  direction or curvature to continue for the order asked (its speed stops there, a wire's corner, a B-spline knot where
  the curvature jumps, a closed curve's seam that isn't smooth to that order: `modeling.bridge-end-undefined`); ends at one point (`modeling.bridge-ends-coincide`); and a
  bridge that would cross or touch itself or stop and turn back (`modeling.bridge-loops`, with the point and `t`):
  lower a weight or move an end.

Before 0.13, this was `BlendCurve(curve0, curve1, continuity, endPoints, weights)`: its C0, C1 and C2 are G0, G1 and
G2, its `endPoints` are the ends' fractions 0 or 1 (by default it took the closest pair of the curves' ends, which are
1.0 and 0.0 only where curve0's end and curve1's start are closest), and its weights multiplied the curves' own derivatives. It ran back
along a curve from curve0's start or curve1's end (a cusp), and weights other than 1 broke its C2; both are fixed, so
those answers change.

**A bridge surface** between two faces' edges is a `SurfaceLoft` of the two edges (for a run of several, the wire of
them, `Wire.FromEdges(edges)`, which is in `Kerf.Construction`), with a `Curvature` (or `Tangent`) end on each face: G2 across both edges, measured and proved as every loft's ends are (above).
Ask `Curvature` for G2; `Tangent` gives G1 only, its curvature across the gap free (between a cylinder r = 2 and a plane,
measured from the surface itself: with `Curvature` ends, normals within 1e-16 rad and curvature within 1e-15 of the
faces' at both edges; with `Tangent` ends, the same normals but curvature 17% off the cylinder's).

```csharp
var bridgeSurface = SurfaceLoft([edgeA, edgeB], new ModelLoftOptions
{
    Start = new SectionCondition.Curvature([faceA]),
    End = new SectionCondition.Curvature([faceB]),
});
```

### Projected and section curves: curves on faces, where faces meet, and from two views

`ProjectedCurve` lays a curve onto faces; `SectionCurve` is the curve where two faces meet, or (`FromViews`) the 3D curve
that looks like one curve from one side and like another from a second side. Each is one edge, measured against the
true curve, with a `Report`.

```csharp
// A circle projected down onto a face: along a direction, or (no Direction) square to the faces
var onTop = ProjectedCurve.Make(new CenterArc(new Point3D(0, 0, 50), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)),
                                part.Faces().GroupBy(Axis3D.ZAxis).Last(), new ProjectionOptions { Direction = new Vector3D(0, 0, -1) });
if (onTop.TryGetValue(out var curve))
    Console.WriteLine($"{curve.Report.Deviation.Value:G3} mm from the true projection, {curve.Report.Start:P0} to {curve.Report.End:P0} of the circle");

// Where a plane cuts a sphere, and a path from its plan (seen down z) and its elevation (seen along y)
Result<SectionCurve> cut = SectionCurve.Make(planeFace, sphereFace);
Result<SectionCurve> path = SectionCurve.FromViews(plan, new Vector3D(0, 0, 1), elevation, new Vector3D(0, 1, 0));
```

- **Along a direction** each point of the curve goes both ways along the line through it, onto every face it meets.
  **Square to the faces** (the default) each point goes to the nearest point of the faces' surfaces, which must lie
  inside a face.
- **Where it leaves the faces** the curve ends; `Report.Start` and `Report.End` say where along the curve given (fractions
  of its length; `Start` past `End` where it runs through a closed curve's start). A projection meeting the faces nowhere,
  or only at points, fails `modeling.projection-misses`.
- **Several curves** (a line projected onto a cylinder meets its top and its bottom; a projection across a gap; two
  cylinders crossing meet in two loops): give `Near`, a point, and the curve passing nearest it is taken; without it, or
  with two equally near, it fails `modeling.intersection-count` with `branches`, each curve among the error's shapes
  after the inputs, so it can be shown and picked. Faces that don't meet fail the same way, `branches` 0.
- **Checked against the true projection.** A projected curve is a cubic B-spline through projected points, one piece per face it crosses and per edge
  of the curve given (corners kept where they meet), refined until the true projection, found afresh between every two
  of its points, is within half the tolerance, then measured at eighths between them, the largest refined to their
  peak: `Report.Deviation`; each fitted piece is then checked on its face by the kernel's certified edge × face meetings,
  so it never runs off the face (over a hole or a gap) for longer than about twice the tolerance. A section is measured
  at dense points (128 a piece and eighths of every B-spline span) by the distance to a point of the true curve that
  Newton's method finds on both faces' surfaces at once, not to each surface alone (which understates it where the faces
  cross at a shallow angle). At each point measured the figure is an upper bound; between them it is sampled. Unless the curve is the
  true one to rounding (`Report.Exact`: a line onto a plane, a plane's circle on a sphere) it warns
  `modeling.curve-approximate` with `deviation` and `tolerance`; past the tolerance it fails `modeling.curve-inexact`.
  The tolerance is `Tolerance` as given, or 1e-5 of the size, at least 1e-6 mm (the curve rule). A section of two faces
  asked tighter than it reaches (its accuracy is the kernel intersector's) but within that default is given as close as it
  reaches, with the warning `modeling.curve-tolerance-unmet`. Far from the origin no point is placed finer than the
  coordinates' rounding there, the numeric floor: 50 times the double precision of the largest coordinate (1.1e-8 mm 1e6 mm
  away, 1.1e-6 mm 1e8 mm away). A section's deviation is never stated below it, and a curve within it counts as exact (no
  warning); where a refusal's tolerance was below it, the message names the floor.
- **Touching faces.** Faces that only touch at points, lie on each other over an area (value `overlap`), meet so nearly
  tangent that the curve's place can't be measured, or are tangent along a curve, fail `modeling.intersection-tangent`:
  along a tangent curve the place across the faces can't be told from the distance, so only the kernel's closed form is
  taken (a cylinder lying on a plane gives its line).
- **Two views.** `FromViews(curveA, directionA, curveB, directionB)` projects `curveA` along `directionA` onto `curveB`
  swept along `directionB`, so it is measured, chosen among and refused as a projection is. The directions must differ,
  and no edge of `curveB` may be seen end on. `Report.Start` and `Report.End` say where along `curveA` the curve runs
  (less than all of it where the views overlap over only part of it).
- **Time.** No time limit (decision 3695): the work is capped, and a token or `Cancellation.Within` bounds the time
  (a limit reached throws `TimeLimitExceededException`).
  A circle onto a plane or a cylinder takes about 13 ms (most of it the certified check on the face), a plane through
  a sphere about 3 ms, a plan circle with an elevation line about 14 ms (a curved elevation, swept as a general
  surface, about 150 ms).
- Build123d's `project_to_shape` (Kerf's `Operations.Project` onto a plane aside) has no measured form; for a curve
  onto faces this is it.

### Network surfaces: one surface through curves in two directions

`NetworkSurface` makes one face through a grid of curves: `sections` across it and `rails` along it, as `Loft` names
them (build123d's `make_gordon_surface`, Rhino's NetworkSrf). Every section must cross every rail once. The curves may
come in any order and either way round; each is an edge, or a wire or curve object of one edge.

```csharp
// z = x y / 10 over [0, 10]²: three straight sections across, three straight rails along
var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(new Point3D(0, y, 0), new Point3D(10, y, y)));
var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(new Point3D(x, 0, 0), new Point3D(x, 10, x)));
Result<NetworkSurface> made = NetworkSurface.Make(sections, rails);
if (made.TryGetValue(out var surface))
    Console.WriteLine(surface.Report.Deviation);   // the largest distance found from any curve, "… (Measured)": rounding level here
```

Closed sections (circles, say) make a tube, closed across with a seam; capped with `Patch` faces, it sews into a solid
with `Enclose`.

What you get, and what is refused:

- The surface passes through every curve within the applied tolerance (`NetworkSurfaceOptions.Tolerance`: by
  default 1e-5 times the network's size, at least 1e-6 mm, no ceiling; a tolerance you give is used as given), **measured** both ways along every curve after it is built.
  `Report.Sections` and `Report.Rails` give each curve's place across the surface (`Order`), whether it runs against the
  surface (`Reversed`) and its own `Deviation`.
- By default only position is matched at the network's boundary (G0). To make it tangent or curvature continuous to
  the faces round a hole, see below.
- A section and a rail that meet twice or more are refused (`modeling.network-not-grid`); ones that miss each other
  by more than a tenth of the tolerance are refused (`modeling.network-curves-miss`), every such pair at once, each with
  the two indexes (from 0), the gap and a point. Smaller gaps are closed; `Report.CornerGap` says the largest.
- Curves of mixed weights (polynomial sections with rational rails, or circular arcs of different spans: great circles
  on a sphere) are built exactly through both families: the kernel lifts one family to weights that agree with the
  other's (kernel decision 3520), so the surface is of higher degree than an all-polynomial network's. Where that
  can't be done (it would pass the highest degree), or the surface is still off its curves past the tolerance, it is
  refused (`modeling.network-inexact`), saying how far off an approximation would be. With `Fit = NetworkFit.ExactElseApproximate`
  the rational curves are then fitted by polynomial ones within a twentieth of the tolerance and the surface built
  through those, measured against the curves given, and warned of (`modeling.network-approximate`); `Report.Exact` is
  false.

  ```csharp
  // A quarter cylinder: arcs (rational) across, lines (polynomial) up its side
  var arcs = new[] { 0.0, 5, 10 }.Select(z => (IShape)new ThreePointArc(new Point3D(5, 0, z),
      new Point3D(5 * Math.Sqrt(0.5), 5 * Math.Sqrt(0.5), z), new Point3D(0, 5, z)));
  var lines = new[] { 0.0, 45, 90 }.Select(a => a * Math.PI / 180).Select(a => (IShape)new Line(
      new Point3D(5 * Math.Cos(a), 5 * Math.Sin(a), 0), new Point3D(5 * Math.Cos(a), 5 * Math.Sin(a), 10)));
  var cylinder = NetworkSurface.Make(arcs, lines).Value;   // cylinder.Report.Exact: true, to rounding
  ```
- Two sections, or two rails, that meet anywhere but at their ends are refused before anything is built
  (`modeling.network-folds`, with both indexes and the point): the surface between them would pinch and fold over. A
  surface that folds (its normal turning over, or vanishing inside it) or passes through itself between its curves is
  refused too (the same code). Where the rails are all closed (circles round a tube), repeat the first section as the
  last at the rails' seam (where they start): the two are the same curve and close the surface round, the only form the
  exact construction builds closed rails in; any other two that touch are still refused. The surface is then proved
  free of folds and self-crossings by the kernel's `Surfaces.Folds` (kernel decision 3624), however small or near a
  boundary curve the fold or crossing would be: one found is `modeling.network-folds` at the point; a surface the proof
  can't settle either way (a crease sharper than it can follow, two parts too near to tell apart, its work limit) is
  refused `modeling.network-not-proved` with the proof's reason, never built unproved. A cell bulging from the Coons patch of its own four curves by more than a quarter of its
  diagonal is a warning (`modeling.network-ripples`): the surface waves between its curves while meeting them, which
  a deliberately wavy network may want. `Report.Ripple` gives the largest figure.
- The surface is smooth between its curves where they are, so most can be thickened, hollowed and offset. Not all: see the
  creases left and the arcs, below; and curves that cross the others at almost the same fractions leave a crease of under
  0.003°, too slight to smooth or to warn of, that `Thicken` still refuses. Fit such a network (below): all 26 met in one trial
  thicken so. Curves that cross
  the others at different fractions of their lengths (a body whose sections' widths don't grow alike) need twice their
  degree for that: 6 for splines, still exactly through every curve, with about one and a half to four times the poles.
- Some networks are left with a crease, and a warning says so (`modeling.network-creased`, provisional in 0.14), with the
  angle, the curve, the point and the reason (value `reason`):
  1. the smooth surface would take over four times the poles. That is every unevenly crossed network of about 8 x 8 curves
     or more, and any whose splines each go through points of their own between the crossings;
  2. it would bend more than twice as sharply as the creased one does near there, or fold: the crossings are spaced very
     unevenly;
  3. it couldn't be made, or failed a check that the creased one passes;
  4. arcs of 150° or more, which are made in pieces, cross arcs (half a torus: 11° along the joins);
  5. a curve given turns a corner (a polyline), and away from that curve the surface turns there by more than the corner
     does, or on beyond the curves next to it;
  6. a family is closed: a closed network isn't smoothed.
  Thicken, Hollow and Offset will fail on the face, and a fillet beside it may be held to a smaller radius. Without the
  warning, no crease of 0.003° or more was left but a corner of a curve given, and a turn of up to half as much
  again as far as the curves either side of that one: a surface with one can't be thickened either.
  What to do about it, by the reason:
  - 1: fit the network (below), or, with up to seven curves a family, make each family's curves through as many points,
    spaced alike: that took the crease out of 24 of 26 networks tried. With eight or nine a family it left 78 of 136 as
    they were.
  - 2: space the crossings more alike along every curve. Of 195 such networks tried, moving each crossing half way to where
    every curve crosses at the same fractions made 119 smooth, and all of those thicken. Moving them all the way left 158
    without a warning, but 26 of those can't be thickened: see the slight creases above.
  - 4: fit the network, or end the curves at the join.
  - 5: end the curves at the corner and build a surface each side of it. That works where the crossings are
    fairly even: every part thickened in 23 of 23 networks with even crossings, 19 of 20 at 5% uneven, and 10 of 18 at 15%. A
    part that can't be thickened has a crease of its own, and its warning says why.
    Rounding the corner with a line, a blend and a line takes the warning away and not the trouble: the pieces' joins are
    left in the surface, and Thicken refused all 8 tried.

  A fit has no crease, but look at it before using it: through unevenly spaced crossings it can bend many times more sharply
  between the curves, and nothing warns of that. For reason 2 most do.
- Smooth, a surface can bend more sharply near a ridge or a lip than the creased one would, without a warning: up to 5.8
  times as sharply in the worst panel found (100 x 60 mm, a 2 mm ridge, a bend of about 14 mm radius beside it). Look at the
  reflections where that matters.
- The crease warning also marks a switch between two surfaces. A small edit, as one more point on one spline or a crossing moved
  slightly, can turn a smooth network into a creased one or back, and it then moves between its curves: by up to
  1.46 mm on a car-like body of 200 mm, 0.87 mm on a nose-like shape of 120 mm, and 1.6% of the size of a strongly curved
  patch, the largest found. At the very limit rounding decides, so
  such a network can come out smooth on one kind of computer and creased on another. Few are that near: 4 of 747 uneven
  networks tried were within 1% of a limit.
- Arcs of 150° or more, and circles, can't be thickened, hollowed or offset in an exact network even without a crease (half
  a cylinder), because of the joins between their pieces. Fit the network, or use arcs under 150°. A closed one can't be
  fitted: build it in parts.
- Curves of one family that meet at a tip (rails on to a nose) aren't built: the exact construction fails there and a
  fit folds at the tip, so it is refused as the kernel's failure at the tip (`modeling.network-failed`, value `tip` 1,
  the point and two of the curves). End them short of the tip on a curve across, and close the end another way.
- More than 250,000 poles is refused (`modeling.network-too-complex`), refused before anything is built where a lower
  bound from the curves' knots is far past it, otherwise counted once built; a token or `Cancellation.Within` bounds the time.
- Closed curves of one family must start in the same place across the other: on the same curve, or between the same
  two. Otherwise the closed curves' seams don't line up, and it is refused (`modeling.network-seams-misaligned`).

**Tangent or curvature continuous to the faces round it.** Give the faces whose edges are the network's boundary curves
in `TangentTo` (G1) or `CurvatureTo` (G2), as for a `Patch`:

```csharp
// A square hole in a smooth body, its four edges `hole` (on the faces `around`), with curves across it to shape the fill
var sections = new IShape[] { hole[0], middleAcross, hole[2] };
var rails = new IShape[] { hole[3], middleAlong, hole[1] };
var made = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { CurvatureTo = [.. around] });
if (made.TryGetValue(out var surface))
    Console.WriteLine($"{surface.Report.Deviation.Value:G3} mm, {surface.Report.TangentAngle}, {surface.Report.CurvatureError?.Value:G3}");
```

- The surface is then the variational fill of the four boundary curves (`Patch`'s, decision 3522) through the inner
  curves: **approximate**, so `Report.Exact` is false. Every curve is held within the tolerance and measured both ways,
  as for the exact surface (`Report.Deviation`, and each curve's).
- The angle to each face (`AngularTolerance`, 0.01°) and the curvature error (`CurvatureTolerance`, relative, 1e-3) are
  measured densely along each boundary curve: `Report.TangentAngle` and `CurvatureError`, and each boundary curve's own.
  Past either, it is refused (`modeling.network-not-continuous`), naming the boundary curve, the point and the figure;
  an inner curve the surface can't be held to is `modeling.network-inexact`, naming it.
- The boundary must be four of the network's curves, its first and last section and rail, each ending where it meets
  the next; a closed network (a tube) is refused. Faces that bend differently at a corner are refused as for a `Patch`.
- It takes about 1 to 2 s for a 4 x 4 network closing a gently curved hole, and about 4 to 16 s for strongly curved
  holes or inner curves rising well off the faces' surface (the fill needs its finer grids); inner curves leaving the
  boundary too steeply for the fill are refused, never built off. Bound it with `Cancellation.Within`.

**Fitted within the tolerance, for previews and large networks.** The exact surface keeps every curve's knots, so
curves with knots of their own make a large, slow surface. Ask for a fitted one instead:

```csharp
var made = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.WithinTolerance });
if (made.TryGetValue(out var network))
    Console.WriteLine($"{network.Report.Deviation.Value:G3} mm from its curves, {network.Report.PoleCount} poles");
```

- Each curve is refitted as a cubic on knots its family shares, through the points where the curves meet, and the
  surface is built on those knots: it has only the fitted curves' poles (six 11-point splines each way: 17 x 15 poles of degree 3 in
  about 0.17 s, against 60 x 60 of degree 6 in about 0.23 s built exactly).
- Where the fit still takes more poles than the surface built exactly at its curves' own degree, the warning says so with
  both counts (values `poles` and `exact`; smoothed, the exact one takes up to four times `exact`): a looser `Tolerance`
  takes fewer.
- It is **measured** against the curves you gave: `Report.Deviation` (and each curve's) is the largest distance found (`Measured`: on every span of every curve and of the surface, every peak refined, its rounding included),
  `Report.Exact` is false, and `modeling.network-approximate` is always raised (value `fit` 1).
- Past the tolerance it is refused (`modeling.network-inexact`, value `fit` 1, naming the curve, the figure and the
  point), never built exactly in its place. A `Tolerance` you give is used as given: for a preview, a looser one
  (say 0.01) takes fewer poles still.
- Folds are proved absent, ripples warned of and cancellation observed, as for the exact surface. Arcs and other
  rational curves are fitted like any other, without `NetworkFit.ExactElseApproximate`.
- A network with a closed curve (a tube) isn't fitted: it is built exactly, and `Report.Exact` is true. So is one
  whose curves end on a curve across them (within the tolerance) while others of their family run on past it.
- What it refuses as `modeling.network-inexact` though the curves are sound: sections running on past the outermost
  rails **and** rails running on past the outermost sections (the corners beyond both have no curves to hold them, and
  the fitted surface strays there); crossings bunched closely together on curves of fine detail; and detail finer than
  128 spans a curve can follow at the tolerance (a tooth a thousandth of the curve's length, say). Give a looser
  `Tolerance`, trim the curves to the outermost crossings, or build exactly.
- With `TangentTo` or `CurvatureTo`, the fitted surface places the curves for the fill in place of the exact one.

Speed: a 6 x 6 network of lines takes about 45 ms. Polynomial curves (lines, splines) give a surface of their own
degree, or twice it where that takes out a crease (above); splines each with knots of their own make a larger one (six
11-point splines each way: 60 x 60 poles of degree 6, about 0.23 s with its checks), and curves sharing their knots stay small. A rational
curve (an arc, a circle) makes the surface rational. Where the arcs are of one kind, so their weights agree where they
cross (a cylinder of arcs and lines, torus or sphere patches of arcs), it keeps the curves' degree too, or the skins' (up to 3) where that is higher (a
torus patch of quarter arcs is 4 x 4 poles of degree 3; kernel decision 3549). Curves of mixed weights (above) raise
the lifted family's degree by up to 3; and in the rare network whose sum can't be taken that way, the surface is three
times the curves' degree, with about nine times the poles.

```csharp
// Six splines each way over a gently curved hull: 3,600 poles of degree 6, smooth and exact through every curve
static Point3D H(double x, double y) => new(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
double[] at = [0, 2, 4, 6, 8, 10];
var sections = at.Select(y => (IShape)new Spline([.. Enumerable.Range(0, 11).Select(k => H(k, y))]).Edges()[0]).ToList();
var rails = at.Select(x => (IShape)new Spline([.. Enumerable.Range(0, 11).Select(k => H(x, k))]).Edges()[0]).ToList();
var hull = NetworkSurface.Make(sections, rails).Value;
Console.WriteLine($"{hull.Report.PoleCount} poles, {hull.Report.Deviation.Value:G3} mm from its curves");
```

## 4. Selecting faces and edges

Selections are lists you filter, order and group, with LINQ alongside:

```csharp
Part box = new Box(30, 30, 10);
var topEdges = box.Edges().GroupBy(Axis3D.ZAxis).Last();       // the four edges at the top
var vertical = box.Edges().ParallelTo(Axis3D.ZAxis);           // the four vertical edges
Face top = box.Faces().OrderBy(Axis3D.ZAxis).Last();           // the top face
var circles = part.Edges().Where(GeometryKind.Circle);
var longest = part.Edges().OrderBy(ShapeKey.Length).Last();
var near = part.Faces().Between(Axis3D.ZAxis, 0, 5);
```

`Where(GeometryKind.…)`, `ParallelTo(…)`, `OrderBy(Axis…)` and `OrderBy(ShapeKey…)`, `GroupBy(…)`, `Between(…)` and
their `Not…`/`…Descending` forms cover build123d's `filter_by`, `sort_by`, `group_by` and `filter_by_position`.
Ordinary LINQ (`Where(e => e.Length > 5)`, `First()`, `Last()`) works too; `ToShapeList()` makes a list again.

`edge.MeetsSmoothly(other)` says whether two edges share an end and run on into each other there without a corner,
whichever way each runs: following it from edge to edge gives a tangent chain, such as the eight edges round a box's top
after its upright edges are filleted. `ConnectedEdges(parent, Continuity.C1)` finds the smooth neighbours the
same way.

### What an operation made: Select.New and Select.Last

Each object keeps the kernel's record of the operation that made it (`History`), so a selection can ask what that
operation made: `Select.New` for what existed in no input, `Select.Last` for that and what a Boolean brought in. It
picks out a feature by how it was made rather than where it is, so it still holds when sizes upstream change.

```csharp
Part block = Extrude(new Rectangle(40, 20), 10).Value;
var made = block.Faces(Select.New).Value;                  // the four sides and the top, not the profile
Part holed = block - Placement.Translation(z: 10) * new Cylinder(4, 8);
var rim = holed.Edges(Select.New).Value;                   // the circle the cut made in the top
Part rounded = Fillet(holed, rim, 1).Value;                // so the round follows the hole
```

`Faces(Select.New)` and its kin return a `Result`: a list, empty where the operation made none, or the failure
`modeling.no-history` where the object has no record, so "unknown" can't be read as "none". All of an object's faces
are `Faces()`.

What each operation records:

- **The objects** (`Box`, `Rectangle`, `Line`…): everything in them is new.
- **Booleans** (`+ - &`, `Add`, `Subtract`, `Intersect`): a cut makes new only the edges where the tool met the part; the
  tool's faces it brought in are last.
- **`Extrude`** (one way, both ways, or up to a target): the sides and the far end are new, the profile isn't. A thin wall has no record.
- **`Revolve`** (by an angle or up to a target): the sides and, short of a whole turn, the end; the start is a copy of the profile, so isn't new.
- **`Rib`, `Web`**: the edges where a rib meets the part are new, and on a web those where ribs cross; their own faces and edges are last.
  All the new edges of a rib that stands free on a plate can't be filleted at once, only its two long ones.
- **`Fillet`, `Chamfer`, `Draft`**: the rounds, flats and drafted faces.
- **`Loft`**: its sides and the edges along it; its ends are its first and last sections' faces, so aren't new. A loft of
  faces with holes, or one recovered, has a record that starts from nothing, and is all new.
- **`Offset` of a solid with no openings**: all new.
- **`CutHole`, `CutCounterBoreHole`, `CutCounterSinkHole`**: as the cut they are, through or blind: the holes' walls
  and floors are last, the rims where they meet the part new (but for a countersink's rim, the cone's own edge, which
  is last). Where something other than the start face's wedge stands behind the start inside the outline (a boss, a
  far wall), the hole starts at its start plane, and its rim there is the tool's, so last.
- **`Mirror`**: nothing new. Each face is one of the input's mirrored, which `History.Modified` gives.
- **A tapered `Extrude`, `Sweep` of a face, `Thicken`**: as an extrusion, the walls and the far end are new, the face
  they started from isn't.
- **`Offset` with openings (a shell)**: the walls offset inside (or outside) and the rounds between them are new, and so,
  outwards, is the rim round each opening, which lies beside it; the walls it keeps, the rim round each opening inwards
  (the opening trimmed) and the pieces left of an edge between two openings aren't.

These last keep what they were given in some form (a profile, a thickened face, a shell's walls), and their record
must say where every vertex, edge and face of it went; one that doesn't is dropped rather than kept. So a face
thickened both ways (it ends up inside and goes), a taper built by the loft it falls back on for any of its wires, a multi-section sweep, a
sweep of curves, an `Offset` of a sketch or curve, `FillOutline` and `FindRegions` (made from curves, so all their own), and an object given its shape
(`new Part(solid)`, an import) have no record: their `History` is null, and `Select.New` and `Select.Last` fail with
`modeling.no-history`. Moving an object keeps its record.

### What a step made, through the steps after it

`Select.New` answers only of the operation that made the object. What an earlier step made, asked of an object made
from it through any number of later steps, is `FacesMadeBy`, `EdgesMadeBy` and `VerticesMadeBy`, naming the step by
the object it made:

```csharp
Part plate = new Box(60, 40, 10);
Part boss = Extrude(Placement.Translation(z: 5) * new Rectangle(20, 10), 8).Value;
Part joined = plate + boss;
Part rounded = Fillet(joined, joined.EdgesMadeBy(boss).Value.Where(e => e.Center().Z > 12.9), 1).Value;
var bosses = rounded.FacesMadeBy(boss).Value;                                   // its four walls and its top, trimmed
var withRounds = rounded.FacesMadeBy(boss, MadeByIncluding.Generated).Value;    // and the four rounds made from its edges
```

Each object knows who made each of its faces, edges and vertices, worked out as its operation ran, so asking costs a
look-up and needs none of the objects in between. A face is credited to the step that made it, not to a Boolean that
combined it:

- A step makes what it creates from nothing and what it generates from sub-shapes of another kind (a fillet's rounds,
  from edges). What a later step keeps or rebuilds stays its maker's: the boss's walls, trimmed by the fillet, are the
  boss's.
- **A face made from one of its own kind** (an offset face) is the step's where the face it was made from is still in
  the result, and stands for that face where it is gone; edges and vertices alike. So **a solid's `Offset`** keeps each
  face its maker's, moved out, and makes the rounds at its edges and corners; **a shell** keeps the walls it doesn't open,
  and, inwards, the rim round an opening (the opening trimmed), their makers', and makes its walls offset from them, with their
  edges and corners: inwards, the inner walls and floor; outwards, the outer walls, the rounds between them and the rim
  round each opening, which lies beside the opening and is derived from it. That is
  what `Select.Last` gives on the shell itself.
- **Join and intersect** make only what they truly create, whichever operand is which: `plate + boss` and
  `boss + plate` credit the same faces to the boss.
- **Cut** makes what its tool leaves (a pocket's walls and floor); the target's faces stay the target's. The tool made
  none of the result, which is an answer: an empty list.
- **Extrude, Revolve, Loft, Sweep and Thicken** make everything of their result, the profile's own face too.
- **Mirror and patterns** make their copies, each remembering what it copies: `MadeByIncluding.Copies` adds the copies
  of what the step made. `Mirror(part, frame)` and `placements * part` (a list of placements, even of one) copy;
  `placement * part` moves, and `part.Mirrored(plane)` transforms, and what they move stays its maker's.
- **A face merged from the faces of two steps** (a boss flush with a plate's side) is left out and said, as the warning
  `modeling.made-by-shared` carrying it; `MadeByIncluding.Shared` includes it.

A feature made by several operations (an extrusion and the join that puts it on its target) is asked about all of
them: `rounded.FacesMadeBy([boss, joined])`. A failure says the answer is unknown, never an empty list:
`modeling.no-history` where an object has no record, `modeling.made-by-unknown` where the way from the step passes an
operation that recorded nothing (a sketch's offset, an import joined on), or the step asked about is one,
carrying the faces that might be the step's,
and `modeling.not-in-history` where the object isn't known to have been made through the step. An object given as a
kernel shape (`plate + (Shape)boss`) brings no record, so what came from it is unknown from there on. `Fillet`,
`Chamfer` and `Draft` take the record from the target given (`Fillet(part, edges, 1)`), or from the object the edges
or faces were selected from.

`rounded.Trace(edge, bar)` gives the edge of `bar` that `edge` came from, through every step since, where `bar`'s
step made it; tracing each of the edge's vertices tells which end is which, however the part has been turned.

### What was derived from what

A new face, edge or vertex remembers the sub-shapes its operation made it from: a fillet's round the edge it rounded, an
extrusion's side the profile's edge, a shell's inner wall the wall it was offset from, a Boolean's section edge the face
of each operand that meet there. So a selection can be kept as "the face made from this arc", and
still finds the face when the sketch is edited and the part rebuilt:

```csharp
Sketch slot = new Rectangle(20, 10) + Placement.Translation(10, 0) * new Circle(5);
Edge arc = slot.Edges().Single(e => e.GeometryKind == GeometryKind.Circle);
Part part = Extrude(slot, 5).Value;
Part rounded = Fillet(part, part.Edges().Where(e => e.Center().Z > 4.9), 0.5).Value;
var side = rounded.FacesDerivedFrom([arc], slot, directly: true).Value;    // the half-cylinder, trimmed by the rounds
var all = rounded.FacesDerivedFrom([arc], slot).Value;                     // and the round along its top edge
var from = rounded.ParentsOf(side[0], slot).Value;                         // the arc
```

`FacesDerivedFrom`, `EdgesDerivedFrom` and `VerticesDerivedFrom` follow the links through every later step (one
generation with `directly: true`); `ParentsOf` gives a sub-shape's parents, as sub-shapes of the object named, and can
be narrowed to one `DerivationKind`: `FromSameKind` (an offset, a far edge, a far cap), `FromOtherKind` (a round from an
edge, a side from a profile edge), `Intersection` (where two operands meet) or `Between` (a fillet's or chamfer's new edge,
between its new face and the face beside it). A sub-shape a later step keeps or trims
is the same sub-shape, never one derived from itself. Nothing is guessed from the geometry: where an operation didn't
say what it made something from (a fillet's new corners, the edge where two of its rounds meet, a shape joined on with no
record), the answer
is the failure `modeling.derivation-unrecorded` carrying what might be derived, never a shorter list.

Every kind of copy (a move, `part.Mirrored(plane)`, a pattern's copies, `Ops.Mirror`'s) is what it copies placed again,
never derived from it, and answers alike. **Asked of an object made before the copy** (the box itself), the copy stands
for its original: the copy's edge is the box's edge placed again, so a round on it is derived from the box's edge, and
its parent is the box's edge; a sketch moved into place and extruded is asked about as the sketch. **Asked of an object
that holds the copy** (a box joined with its copy beside it), the copy's sub-shapes are its own: a round on the copy's
edge is the copy's edge's, not the box's. So no face of a copy is derived from the original's; a copy is found by who
made it, `FacesMadeBy(box, MadeByIncluding.Copies)`. `ParentsOf` looks one step back, while "derived from" follows the
whole chain; for a round on a copy, asked of the original, both give the original's edge:

```csharp
Part box = new Box(10, 10, 10);
var copies = new PlacementList(new Point3D(0, 0, 0), new Point3D(30, 0, 0)) * box;
Part row = box + copies[1];
// The edges along the front of a part's top, from left to right
List<Edge> Fronts(Part p) => [.. p.Edges().Where(e => e.Center().Y < -4.9 && e.Center().Z > 4.9).OrderBy(e => e.Center().X)];
Part rounded = Fillet(row, [Fronts(row)[1]], 1).Value;                   // the copy's
var round = rounded.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
var ofBox = rounded.FacesDerivedFrom([Fronts(box)[0]], box).Value;      // the round: on the box's edge placed again
var ofRow = rounded.FacesDerivedFrom([Fronts(row)[0]], row).Value;      // none: in the row, the copy's edge is its own
var parent = rounded.ParentsOf(round, box).Value;                       // the box's front edge
```

Where copies are joined over each other, so that one sub-shape is the image of several originals (a box joined with its
own mirror), every answer names them all, or is `modeling.derivation-ambiguous` where the history doesn't say which
original came with which copy; never one chosen. A part moved as a whole keeps its original's record, so asked of the
moved part about what was made from the original, which of the two it was made through isn't kept: ambiguous too.

The pieces of an edge a step splits are sub-shapes of their own. Asked about a whole edge a cut later split, a round on either piece is found. An answer is given
only where the history proves it: asked about one piece of a face split after something was made from the whole (a
boss's section circle, a slot cut across the top later), where the same object is given twice, or asked of a part moved
as a whole about what was made from it unmoved, the answer is `modeling.derivation-ambiguous`, never one chosen. A
sketch made by `FillOutline` or `FindRegions` is a step of its own, all of it its own and derived from nothing, so "derived
from this edge of the sketch" can be asked of whatever is made from it; a `Loft`'s sides are derived from one edge of
each section.

### Selectors from a pick

A `Selector` is a selection written as a value, which can be kept and applied again to a changed model.
`Selector.For` finds selectors for what was picked in a viewer: one face, edge or vertex, or a set of them, all of one
kind.

```csharp
Part box = new Box(30, 30, 10);
IReadOnlyList<Selector> forOne = Selector.For(box, box.Edges()[0]);       // up to three, cheapest first
var forTop = Selector.For(box, box.Edges().GroupBy(Axis3D.ZAxis).Last().AsShapes());
Console.WriteLine(forTop[0]);                                             // Edges().GroupBy(Axis3D.ZAxis).Last()
ShapeList<Shape> again = forTop[0].Apply(new Box(40, 30, 12)).Value;      // the top edges of a bigger box
```

Every selector returned has been applied to the shape and selects exactly the picks; the list is empty if nothing of up
to `maxSteps` steps (3 by default) does. They come cheapest first: each step costs 4, plus 0 for a group at an end of
the X, Y or Z axis, 1 for a filter by type or direction, 2 for the smallest or largest area, length, radius or volume,
5 and more for a group further in, and 12 for the nearest or furthest from the origin. So two end groups
(`GroupBy(Axis3D.ZAxis).Last().GroupBy(Axis3D.XAxis).First()`) come before an inner group (`GroupBy(Axis3D.XAxis)[5]`), which a new
feature can move, and anything of end groups and filters before the distance from the origin, which moving the part
changes.

A selector's steps are `Selector.Stage` values, one for each selection that takes plain values: by geometry type
(`OfGeometryKind`, `NotOfGeometryKind`), convexity (`OfConvexity`, `NotOfConvexity`, `GroupByConvexity`), direction
(`ParallelTo`, `NotParallelTo`, `ParallelToPlane`, `NotParallelToPlane`), position (`Between`, `GroupByAxis`,
`OrderByAxis`), measure (`WithValue`, `WithoutValue`, `GroupByKey`, `OrderByKey`) and distance to a point
(`OrderByDistanceTo`). Each writes itself as the call it stands for, so a selector's text is C#:

```csharp
var pocketFloor = new Selector(ShapeKind.Edge, [new Selector.OfConvexity(Convexity.Concave), new Selector.Between(Axis3D.ZAxis, 0, 5)]);
Console.WriteLine(pocketFloor);                       // Edges().Where(Convexity.Concave).Between(Axis3D.ZAxis, 0, 5)
```

The one difference: a group step whose index is past the groups there are (`GroupBy(Axis3D.YAxis)[40]`) selects nothing,
where its text, run, throws as an index past a list's end does. A step that can't measure what it is given (the length
of a cylindrical face) fails with `modeling.selector-not-applicable`, naming the step and the shapes.

`Selector.For` searches only by end and inner groups along the axes, by type, by direction and by the smallest or
largest measure; the other steps are for selections written by hand and kept.

### Tags: marking what a feature needs

A tag is a word you put on vertices, edges or faces, so that a later feature finds them by it, not by where they are.
Several may have the same tag, and one may have several.
Tag a constrained sketch's points and curves (section 10), and the curve its solution makes carries them, and
`FindRegions` carries them on to its faces' edges and vertices:

```csharp
ConstrainedSketch sketch = rectangle.Tag("seam", "bottom.start").Tag("base", "bottom");   // a point, a curve
Curve curve = sketch.Solve().Value.ToCurve().Value;
Sketch profile = FindRegions(curve).Value;
Vertex seam = profile.TaggedVertex("seam").Value;          // (0, 0): the corner, where bottom.start and left.end meet
```

Tags travel on objects, not on kernel edges: give `FindRegions` and `FillOutline` the `Curve` (`ToCurve()`, or
`ToCurve(ids)` for some of the curves), not `solution.Edges()` or `curve.Edges()`, which carry none. A tag asked of
faces made from kernel edges says so.

Or tag an object's own vertices, edges or faces:

```csharp
Part box = new Box(30, 30, 10);
Part lidded = box.WithTag("lid", box.Faces().GroupBy(Axis3D.ZAxis).Last());
Face lid = lidded.TaggedFace("lid").Value;
ShapeList<Face> same = lidded.Faces().Tagged("lid");                 // in a selection
var rim = new Selector(ShapeKind.Edge, [new Selector.Tagged("rim")]);  // Edges().Tagged("rim"), as a selector step
```

A tag can also be on a point part of the way along an edge, where there is no vertex: `curve.WithTag("drill", edge,
0.25)`, or a sketch's point found after solving (section 10). `TaggedPoint(tag)` and `TaggedPoints(tag)` give the
points a tag is on, each a `TaggedPoint` with its position and its vertex, or its edge and the fraction along it;
`FindRegions` carries such a point to the piece of its edge that holds it, and a move with the object. `Tagged`,
`TaggedVertex` and the rest answer with vertices, edges and faces, so a tag only on such points isn't found by them, and
their message says to use `TaggedPoints`.

`Tagged(tag)` gives everything the tag is on, vertices first, then edges, then faces; `TaggedVertex`, `TaggedEdge` and
`TaggedFace` the one of that kind. A tag is 1 to 32 letters, digits, `-` and `_`, starting with a letter, and case
counts. `Selector.For` offers the tag first where one is on exactly what was picked. Tags don't change what an object
is: two objects with the same shape are equal whatever their tags.

#### Tags through operations

What an operation makes has the tags of what it was made from. Kerf reads them from the operation's own record of what
became of each vertex, edge and face, never from where things lie:

```csharp
// 1. The lid, after a hole: the top face, with its hole
Part box = new Box(20, 20, 10);
box = box.WithTag("lid", box.Faces().OrderBy(f => f.Center().Z).Last());
Part drilled = box - new Cylinder(3, 30);
double left = drilled.TaggedFace("lid").Value.Area;          // 371.726

// 2. An extrusion's side, by its sketch's edge
Sketch outline = new Rectangle(10, 6);
outline = outline.WithTag("front", outline.Edges().OrderBy(e => e.Center().Y).First());
Face front = Extrude(outline, 5).Value.TaggedFace("front").Value;

// 3. The lid cut away: a warning on the cut, modeling.tag-lost
Part cut = box - Placement.Translation(0, 0, 8) * new Box(50, 50, 10);
string said = cut.Warnings[0].Message;                       // The cut left nothing of the face tagged "lid".

// 4. Two flush tops joined: both tags find the one face
Part beside = new Box(20, 20, 10);
beside = Placement.Translation(20, 0, 0) * beside.WithTag("right", beside.Faces().OrderBy(f => f.Center().Z).Last());
Part both = box + beside;
bool one = both.TaggedFace("lid").Value.IsSame(both.TaggedFace("right").Value);   // true

// 5. A shell, then turned: the outer wall
Part walled = box.WithTag("side", box.Faces().OrderBy(f => f.Center().X).Last());
Part shell = Offset(walled, -1, new ModelOffsetOptions { Openings = [walled.TaggedFace("lid").Value] }).Value;
Face side = (Placement.Rotation(z: Angle.FromDegrees(90)) * shell).TaggedFace("side").Value;
```

- **Split or trimmed,** every piece has the tag. **Merged,** the one face has the tags of all that went into it.
- **A cut's tool** gives its tags to what it made: a hole's wall, a pocket's floor. A face the part already had gains none,
  though the tool's face lies on it.
- **Made from it,** a face has the tag of the edge it comes from, and an edge or face that of its vertex: an
  extrusion's side, a fillet's round. It never goes the other way: a tagged face's tag isn't on its edges. So
  `TaggedEdge("front")` is the sketch's edge and `TaggedFace("front")` the side made from it.
- **A mirror** keeps them, made by `Mirrored` or by a mirroring placement. Each placement by one makes geometry of its
  own, so to place a mirrored part many times, mirror it once and move that copy. Its `Placement` doesn't hold the
  mirror: a mirrored copy at `p` is `part.Located(Placement.Identity).Moved(mirror).Located(p)`.
- A shell's inner wall hasn't its outer wall's tag. An extrusion both ways puts the profile's tag on both ends.
- **`Clean()` keeps what has a tag apart:** a tagged face is merged only with one that has the same tags, and a tagged edge
  or vertex stays. `Clean(mergeTagged: true)` merges them all the same. The clean at the end of a Boolean or an
  extrusion merges, whatever has a tag.

Where a tag can't be followed, Kerf says so and doesn't guess:

- `modeling.tag-lost`, a warning on the result: the operation left nothing of what had the tag. A Boolean warns of the
  first object's tags, not of a tool's. Asking for the tag later still says which step lost it.
- `modeling.tag-unknown`: the operation doesn't say for certain what became of something with the tag. It is a warning
  on the result, and an error when the tag is asked for, even if some of its pieces are known (they are the error's
  shapes). Tag the result again to go on. So far this is the answer for every tag after `Split`, `Hollow`,
  `Operations.Scale`, an uneven scale, `ToSplines`, `Project`, `Trace`, the offset of a sketch or curve, a sweep through
  several sections, an intersection with a sketch of several faces and an assembly of
  tagged parts (its children keep theirs). It is also the answer for a few edges and corners after a fillet, chamfer,
  offset, shell or `OffsetFaces`: one of two edges in one line, for example, or a corner that two solids share. And it is
  the answer for the corner between two lines of one straight side, as a slot has, when a taper or a thickening both ways
  makes them one side.
- `modeling.tag-not-found`: no vertex, edge or face here has the tag. The message lists the tags it has, or says which
  step lost it.
- `modeling.tag-ambiguous`: `TaggedVertex`, `TaggedEdge` or `TaggedFace` of a tag on more than one of that kind; its
  value `matches` says how many. Use `Tagged`.

A tag on a sketch point with no curve's end there (a circle's center, a spline's inner control point) or on a curve left
out of the curve made is a warning from `ToCurve`, `sketching.tag-not-on-curve`.

## 5. Fillets, chamfers and shells

```csharp
Result<Part> rounded = Fillet(box, topEdges, 2);                   // 8900.059
Result<Part> chamfered = Chamfer(box, vertical, 1.5);              // 9000 − 4 · 1.5²/2 · 10 = 8955
Result<Part> cup = Offset(box, -1.5, new ModelOffsetOptions { Openings = [top] });   // 9000 − 27 · 27 · 8.5 = 2803.5
```

**A radius for each edge, or one that varies.** `EdgeFillet` (in `Kerf.Fillets`) gives an edge its own radius, and a
`RadiusLaw` runs a radius along an edge's whole chain of tangent edges, by length:

```csharp
using Kerf.Fillets;

Edge front = box.Edges().GroupBy(Axis3D.ZAxis).Last()[0];
Part each = Fillet(box, [new EdgeFillet(topEdges[0], 1), new EdgeFillet(topEdges[1], 2)]).Value;
Part straight = Fillet(box, [front], RadiusLaw.Linear(1, 3)).Value;            // from 1 to 3
Part closing = Fillet(box, [front], RadiusLaw.Linear(3, 0)).Value;             // to nothing at the corner
Part level = Fillet(box, [front], RadiusLaw.Smooth(1, 3)).Value;               // level at both ends, steepest in the middle
Part shaped = Fillet(box, [front], RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [1, 4, 1])).Value;
Part tapered = Fillet(box, [front], RadiusLaw.TaperToFit(2)).Value;            // 2, less only where 2 doesn't fit
Part wide = Fillet(box, [front], RadiusLaw.ChordWidth(2)).Value;               // 2 across from face to face
```

The law starts at the start of the first edge given on the chain (`edge.PositionAt(0)`) and ends at the chain's far end; round a
closed chain it must end at the radius it starts at (`fillet.law-not-closed`: so `new EdgeFillet(edge, 2, 5)` is refused round
a closed chain). All the edges of a chain take one law, or each its constant radius, not both (`fillet.conflicting-radii`). A law
that doesn't fit is refused (`fillet.too-large`), its message saying where along the chain, the most that fits there, and the
scale at which the whole law does (its value `scale`, a scale Kerf has built; its `limit` is the greatest radius the law then reaches, which for a
`Spline` of degree 2 or more is less than its largest control radius). Part way along a chain the round has to clear the end of
the face beside it, by the tolerance; at an open chain's end it may come just to it. `TaperToFit` makes the radius smaller where
it doesn't fit instead, with the warning `fillet.tapered-to-fit`: nowhere more than the room and nowhere less than nine tenths of
the least room, and smaller over more of the chain than where the radius doesn't fit (its law is a smooth cubic of eight spans,
so as far as a quarter of the chain either side). A fillet made by `EdgeFillet.Along` has its radius from its law alone: setting
`Radius` or `EndRadius` on it by `with` throws. A law with a corner in it (a `Spline` of degree 1, say) gives a round with a crease or a small
spherical face there, as the ball sweeps it. These results state how far each round is from the ball's surface: their
`Assurance` reads `Measured` (section 6). That goes with what is asked: a law, an end radius, or radii that differ between the
edges are measured; edges all given the one constant radius are the fillet `Fillet(part, edges, radius)` makes, stated as that
is, whichever way they were given.

**A round without a kink in its reflections.** A circular round is tangent to the faces beside it, but its curvature starts at
once, and a polished or lit part shows the line. `FilletSection.Curvature` gives a round that leaves each face with that face's
own curvature (G2), so reflections pass from the face onto the round without a kink:

```csharp
using Kerf.Fillets;   // FilletSection

Part smooth = Fillet(box, [edge], 2, new ModelFilletOptions { Section = FilletSection.Curvature }).Value;
```

**The size isn't the section's own radius.** It is the radius of the ball whose contacts the round runs between, the same two lines
the circular round of that radius ends on; between them it isn't one even swell: it is tightest in two bands, one near each face
(at a square edge about 0.60 of that radius), with a flatter strip between them (1.39 of it in the middle). Between flat faces it takes off (or, on an inside edge, adds) the same area as the circular round, so the volume is the same
at a straight edge; beside a curved face the area differs a little (2.368 against 2.250 mm² for a radius of 2 between a plate and a
pipe of radius 10 sunk 4 into it). So the size sets where the round
meets the faces, as a circular round's does, and isn't a constant radius.

**What it is built on:** straight edges between flat faces, or a flat face and the outside of a cylinder along the edge, and circular edges between a cylinder and a
flat face square to it (a hole's rim, a boss's root). Inside and outside edges both, as many as you like that don't meet, each ending on flat faces or cylinders.

**What it isn't built on yet.** Each of these is refused, most with `fillet.section-not-built` (the kernel's code under `modeling.fillet-failed`), and the message says why and what may do
instead, often the circular round:

1. **Edges that meet at a corner, or join smoothly, or turn by less than about 5.7 degrees** (0.1 radians between the faces they turn over, as the fillet runs on from one to the next): round them with the circular section, or choose edges that don't meet. Two opposite edges of a box's top can be done, but not all four;
   nor can one edge of the top of a box whose uprights are already rounded, as it runs on into the next.
2. **The next edge at a corner, after a curvature round.** This section can't be used on an edge that meets it at a sharp corner. Nor is the circular round built there at the first
   round's size or near it; a clearly smaller one may be (of 126 corners none was built at 0.75 to 1.1 of the first round's size, 27 at 0.6 and 51 at 0.4). Round such corners with the
   circular section throughout, or keep curvature rounds to edges that stand alone.
3. **Two edges asked so close that their rounds meet** or use up the face between them: both rims of a thin tube's end.
4. **Edges beside a cone, a ball, a ring or a spline face**: a dome's foot on a plate.
5. **A straight edge between two cylinders** (two bars side by side), **or with the ball inside a cylinder** (a bar cut by a flat, where this section would pass through the flat).
6. **An edge that is neither straight nor round**: the rim of a bar cut off at a slant, the line where two pipes cross, the top of a front drawn with a spline.
7. **An arc whose ends aren't on flat faces through its axis**: the rim or the foot of a boss with a flat on it.
8. **An edge that ends on anything but a flat face or a cylinder**: a rib that runs into a tapered post, a ball or another round. **Or on a cylinder that a side of it meets very nearly
   tangent, but not quite**: a bar 16 wide running into a disc of radius 8, its side 3e-10 mm off, as the rounded numbers of a file can leave it. Drawn exactly tangent it is built, also from a
   constrained sketch, and so is the circular round. **Or on a cylinder that the round's own border only just touches or cuts**, no face being near tangent: a round of 2 on a bar that runs
   into a post of radius 8, where the line 2 mm in from the edge touches the post or passes inside it by less than about 1.5% of the size (0.03 mm for a round of 2). Drawn exactly so it is refused too; a somewhat smaller
   size (1.95 there), or the circular round, may do. **Or on a cylinder whose axis runs nearly along the edge**, at less than about 12.9 degrees: a hole drilled at 12 degrees to a bar's long edge, coming out through it, or a post
   that leans as low. **Or on a flat face that runs nearly along the edge**, at less than about 2.9 degrees.
9. **Faces that meet at less than about 4 degrees**, a knife's edge, or that are within about 0.02 degrees of flat, where the circular round isn't built either.
10. **An edge of a surface that isn't a solid.**
11. **A radius that varies** along the edge.
12. **A size whose circular round is refused, comes with a warning, or uses a face up exactly.** `FindMaximumFilletRadius` gives the circular round's largest: 20 for a long edge of a 40 by
    30 by 20 box, which is refused here, where 19.99998 builds. With a hole of radius 2 through the top, 6 mm from that edge, it still says 20, and this round isn't built there however
    little less is asked: try a size that stops short of the hole. A bar drawn as one outline with a half-circle end, and a disc of the same radius joined on top, is another: the circular round
    of its top edge comes with a warning there. Draw the bar as a rectangle up to the disc's centre, and both are built.
13. **A round that comes out in more than one piece, ends on more than one face, or has its border cut into**: a hole through the line where it would meet the top face, a rib's foot that goes on
    past a boss.
14. **A corner at the rim of an opening that is itself already rounded.**
15. **Something in the space where the two rounds differ, or too near it to be sure**: a hole, a boss, a pocket's wall, another loose solid standing in an inside corner, or a thin wall that the
    edge runs into at a slant. Something that is clear may be refused too, where that can't be proved: as measured, faces and edges trimmed by splines up to about 0.01 mm away, a ball's face trimmed to a finger 1% of its border wide or less (0.007 to 0.045 mm) at any distance tried, up to 1 mm, the void
    between two very large balls at 0.04 mm, a leaning ring drawn with a spline at 0.09 mm, and a face made as the offset of a spline face, as a shelled part's inner wall may be, when the face it was made from comes nearer than the offset's own
    distance (a sheet 0.7 thick and 0.5 away was refused). So is any shape whose own tolerance is
    larger than the gap.
16. **A corner tighter than the radius, with `TightCorners.Collapse`**: the round that uses such a corner up is made with the circular section only, and where that may be built the two options asked
    together are refused, naming both. Elsewhere `TightCorners` changes nothing: the rim of a disc or a boss, which has no corner to collapse, is refused as without it, saying the most that fits.

It is never made circular without a word, and an edge you didn't ask for is never rounded (one that runs on smoothly from an edge you did ask for makes the whole call fail). Once warmed up, it takes
6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44 beside a cylinder along the edge or with ends that aren't square to it, and
44 to 97 against 23 to 33 on a plate with 100 holes. The first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores). A fine mesh of
a curvature round has many more triangles than one of a circular round. Its
`Assurance` states how far the round is from its section (`FigureReference.Section`), measured on the face as built, and the kernel's
`fillet.round-measured` how far its curvature is from the faces' where they join.

**A chamfer needs room on both faces beside its edge, all along the edge.** Where a face is too narrow for it anywhere, `Chamfer` refuses it
(`fillet.too-large`), saying which face, from where to where along the edge it runs out, and the most that fits, as `limit`, where a length just under it builds.
Where that is the depth of the pocket the edge goes round, the message says "a little under 4 (the pocket's depth)": at the depth itself the pocket's wall is used up to a line. A top 8 wide
at one end and 2 at the other takes a chamfer of 2. The face is judged along the edge itself, so a corner cut off at the edge's end makes no
difference. An acute corner has room up to its point, and one that is broken has it too where the side beyond the break turns away from the edge by 45° or
more, while a sharper corner, broken, has run out. Where the chamfer's line leaves the face and comes back, as at a hole, the lengths
off the face are added up: more than half of the line between the edge's two ends, and the face has run out; otherwise the chamfer is cut through the hole as
below. A hole at the edge's end counts the same way, and so does a hole or a slot that opens through the side there, but one that opens round a corner, through two sides or through a
curved side, or at the end of an arc, may be refused, however short: 0.13.1 built some of these, as at the foot of
half a post flush with a plate's end, and `Continue` (below) builds most of them. If a hole opens wholly past the edge's end, a tip of the face it cuts off there isn't chamfered. Where the edge goes on smoothly, as round a rounded corner, a hole inside
the face counts against the whole run, but beside a straight edge it counts by the half of that edge's own line, so a tray's thin wall is held to its width whether the corners are rounded or not. Two chamfers that face each other across a face have run it out where they would cross. Inside edges, as at the foot of a boss, are refused in the same way:
round a boss of radius 8 on a bar 17 wide, whose land beside the boss is 0.5 wide, 2 is refused, with the limit 0.5. To build past a face's end anyway, at an outside or an inside edge, ask for it:

```csharp
using Kerf.Fillets;   // ChamferOptions, NarrowFaceChamfer
Part bar = new Box(30, 4, 12);
Edge top = bar.Edges().ParallelTo(Axis3D.XAxis).GroupBy(Axis3D.ZAxis).Last()[0];
Result<Part> refused = Chamfer(bar, [top], 6);                       // 6 on a top 4 wide: refused, limit 4
Result<Part> past = Chamfer(bar, [top], 6, options: new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue });   // 960, with fillet.past-face-end
```

With `Continue` the chamfer is its own plane as if the face went on, cut where the part is. Where the face ends at a concave edge
within the chamfer's reach, as a pocket's wall at its floor or a top against a wall, an outside edge's chamfer is refused either way (an inside edge's, as round a
post's foot beside a pocket's wall, goes on over what stands there), and so is one that would take the whole of the
part's end or open a closed space inside the part. Kerf doesn't judge the room along an edge
that is neither straight nor circular, on a face that isn't flat, cylindrical or conical, past a seam where the face carries on smoothly as another, or for `ChamferMode`s other than `ByDistances`: such a chamfer may
still be built past a face's end.

**A fillet wider than a face beside its edge**, or a chamfer told to go on, runs past that face's end: on a straight edge between flat
faces, where the face ends at an edge that turns away, it's the edge's round as if the face went on, cut where the part
is, with the warning `fillet.past-face-end` (its `limit` the width that keeps the face). Past the ends of both faces at
the same place along the edge it's the same, as if both went on, the warning saying it runs past both (a fillet there was
refused in 0.13.1); one that would leave a sliver there, under a hundredth of the narrower face across, is refused. The faces past
their ends only at different places is past one at each. Past one or both, one that would take the whole of the
section beside the corner at an end of the edge (the part's end) is refused. A notch under the round, a hole or one with a shelf or floor left in it, is the round less the notch, with
no warning unless the round cuts into the notch's floor (`fillet.through-wall`), and refused where something stands
proud of the faces there. A pocket whose near wall runs along the edge counts as the face's end: `fillet.past-face-end`,
its limit the wall's distance from the edge, and for a chamfer `fillet.through-wall` too, as it opens the wall. (A chamfer is refused for a pocket only where the
pocket takes more than half of its line, as above.) For a fillet the default
will change in 0.15.0: the face's far edge will stay where it is, and today's way, where it moves in, will be an option. A wall wide enough at one end of the edge only
(2 to 6 wide, radius 4, say) is rounded rightly all along, but without the warning.

**A chamfer that opens a hidden space says so**, with `fillet.through-wall`: a closed cavity it breaks into or leaves no wall
to, a slit or pocket that leans under it, or the arm of a T slot, whose walls hide it from both faces beside the edge. An upright slit,
hole or groove it only crosses has no warning, unless the chamfer ends in its mouth, past a flat wall of it. It isn't asked of a rolling-ball chamfer, and beside an arc, or of a wall that
isn't flat, only a closed cavity that is no longer closed is seen.

**A chamfer stops where its edge ends.** Where that is at a wall, the wall's surface ends it; between two walls, the one
the edge runs into most squarely. Beside some walls it can't be stopped yet, as one that reaches less far down beside the
edge than the chamfer does: it runs on past, with the warning `fillet.past-edge-end`. Fillets and
chamfers give the same warning where they are deeper than a step past the edge's end, or a lug there flush with a face
beside the edge, and go on over it. So does one that reaches further in than a notch that breaks the edge in two: it goes on behind the notch and
takes the rest of the edge as well. What would be gone whole there is refused. A gusset whose slope starts at the edge's own
end gives the warning where it's narrower than the blend; a wider one is a slanted end, which the blend runs out through with no
warning.

**A fillet or chamfer goes on along edges that carry on from the ones asked for**, while the faces beside them meet within 0.1
radians (5.7 degrees). Where it goes over a join of 0.01 radians (0.57 degrees) or more into an edge that wasn't asked for, the
warning `fillet.runs-on` names the edge and the join's angle. Ask for that edge too and nothing is said.

**A round edge that ends at a flat or a keyway** is an arc. The blend goes on round to the cut's face, as if the edge had been
blended first and cut afterwards, whatever the cut's depth. Ask for every arc of the circle at once. A rib or a key left standing on
the cut, flush with the end face, keeps its corner: a blend that would take it gives a warning or fails. An arc that meets a wall at a
slant is another matter: from some size on, the blend leaves the arc in a straight line and leaves material there, with the
warning `fillet.past-arc-end`. So does one arc blended alone where a flat splits the circle in two. Use a smaller size, or blend
the edge before adding the wall. An arc whose end meets another edge blended with it isn't judged for this, nor are radii that vary
along an edge, and a chamfer of a ball's or a ring's rim can be up to
1.7% off there without it. `FindMaximumFilletRadius` and `FindMaximumChamferDistance` stop below that size.

**A fillet or chamfer that reaches something on a face beside its edges**: a pocket or a hole is cut through it, as if
drilled after it. Not so for the round of an inside edge that reaches a hole in the wall beside it: the ball rests on the hole's
rim, where the wall is open, and fills less there (the information `fillet.rests-on-rim` says so). For the full round, make it
before the hole. A pin or a boss has no such answer, and fails, the message naming it and, where the faces are flat or
square to one another, the size under which the blend keeps clear of it (the `limit` of the kernel's
`fillet.reaches-feature`). Use a smaller size, or add the pin after the blend. A fillet over that size can still build
beside something wide enough for the ball to rest against: near a boss of radius 3 whose foot is 0.5 from the edge, a
fillet of 3.2 rolls between the wall and the foot, a narrower round there with the boss whole. So
`FindMaximumFilletRadius` can give more than that size. A chamfer has no ball, and fails.

**Two bosses close enough for the fillets at their feet to overlap** give the two fillets joined, with a crease between them, whichever is made
first and in one call or two; so do the rims of two holes. Where the kernel can't join them the call fails, and the message says that they
overlap. That is mostly where they only just do: a radius a tenth larger often joins, and one a tenth smaller is often clear. Two cases differ
with the larger made first. Beside a wall's fillet, a bend, or a boss that hangs over the plate's edge, the smaller rolls on
up it, with no crease. And where the larger covers part of the second boss's foot, the smaller follows the edge that is left, up and over the
larger. Make the smaller first, or both in one call, to have the two joined.

**An outline offset in its plane past a curve's tightest bend is near its distance, not exact,** and says so with the
warning `offset.approximated`: where an edge other than a line or an arc bends tighter than the distance on the side
it's offset to (text drawn out, an ellipse drawn in), the kernel puts a polyline in its place, a thousandth of the
distance from the curve, so the offset there is up to about that far from its distance (Liberation Sans's S offset by
0.705, 7e-4). The warning's values `largest`, `distance` and `deflection` give the figures; `Offset` carries it in its
result and its object; `Offset2D`, whose kernel shape can't carry it, throws it, as any value that can't carry a
warning does (section 6).

A chamfer is one of three forms, told apart by their types: one distance on both faces; two distances, the first on
the reference face (the first face of each edge's by default); or a distance on the reference face and the angle the
chamfer makes with it. The angle is the one asked on every edge, whatever angle the faces meet at. **A distance is a
chord**: the straight-line distance from the edge, in the plane square to it, to where the chamfer meets that face. On a
flat face that's the distance along it; where the chamfer runs past the face's end onto a face tangent to it, as onto a
round beyond a flat, it meets that face where it is that far from the edge (OCCT's own measure, and build123d's): on a fin
2 thick whose far top edge is rounded 1, chamfering the near top edge 1.5 meets the round at (1.4943, 9.8693) from the
edge's (0, 10), 1.5 away, and the side 1.5 down (Kerf decision 3199). **An angle is measured from the reference face**:
where the distance runs off the reference face onto a round tangent to it, the chamfer's face goes through the contact
on the round at the angle from the reference face's own plane. On that fin, 1.5 at 45° from the top meets the round at
(1.4943, 9.8693) and the side 1.625 down (Kerf decision 3604). This is built on a straight edge between planes whose
reference face ends at a straight edge along it, onto a convex round. Elsewhere such a chamfer is refused
(`modeling.chamfer-failed`, with how far from the edge the face meets the tangent one as what fits; Kerf decision
3200): a whole circle's rim, a far edge at a slant, a concave round. It isn't tried again by two distances, which would
build another chamfer. Distances must be
above zero and the angle between 0° and 90°, or the call throws `ArgumentOutOfRangeException`. The angle and the angle
the faces make must also come to less than 180°, or the chamfer's face never meets the other face: on two planes that
is the failure `modeling.no-solution`, whose message gives the largest angle that fits (under 60° on a hexagonal
prism's upright edge, whose faces meet at 120°). The vertex forms, for a sketch's or a curve's corners, are the same
three with an `Edge` reference, the angle measured from it and the same at every corner, and give a `Sketch` or a
`Curve`:

```csharp
Result<Part> even = Chamfer(box, vertical, 1.5);
Face left = box.Faces().GroupBy(Axis3D.XAxis).First()[0];
Result<Part> uneven = Chamfer(box, left.Edges().ParallelTo(Axis3D.ZAxis), 1.5, 0.5, reference: left);   // edges of the reference face
Result<Part> sloped = Chamfer(box, vertical, 1.5, Angle.FromDegrees(30));
Sketch plate = new Rectangle(20, 10);
Result<Sketch> corners = Chamfer(plate, plate.Vertices(), 2);
```

**A chamfer's distances are along its faces**, as OCCT's and build123d's are: on a plane from the edge, on a curved
face the straight chord from the edge in the section square to it. Some CAD systems give a chamfer by the radius of a
ball rolled between the faces instead, the chamfer through the ball's two contacts: that's `ChamferMode.RollingBall`,
one distance on each edge (a second distance or an angle is refused). Between two planes the two agree through
leg = r · tan(θ / 2), θ the angle between the faces' normals: r on a right-angled edge, 0.577 r on a hexagonal prism's
upright edge (θ = 60°). Where a round wall runs out tangent into a flat face (a knife edge, θ = 180°), no single length
is the ball's, but the ball still has two contacts: on the flat at √(4 R r) from the edge, R the wall's radius, and on
the wall where the line through the two centres meets it. Where every section of the edge is the same (a straight edge
between planes or a plane and a cylinder along it, a circle about the axis of the faces beside it), the contacts are
found in closed form and it's the chamfer by those two distances; elsewhere (an ellipse where a slanted face cuts a
wall, say) it's built from Kerf's fillet of that radius, each section's arc replaced by its chord, and checked against
the volume between the arcs and the chords, integrated. Where the fillet's faces meet one another (a chain of edges, a
corner) and the closed form doesn't take them, it fails, saying so:

```csharp
using Kerf.Fillets;   // ChamferOptions, ChamferMode
// The knife edge where a wall of radius 21 meets the back face y = 0 tangentially at x = 62.1667, chamfered by a ball of 2
Result<Part> knife = Chamfer(part, [edge], 2, new ChamferOptions { Mode = ChamferMode.RollingBall });   // takes off 159.236 over 10 mm
// The same as its two contacts, the chamfer by distances on a straight edge between a plane and a cylinder along it
Result<Part> same = Chamfer(part, [edge], Math.Sqrt(84 * 2), 12.3851, reference: back);
```

The objects have the same operations as shorthands, in the kernel's argument order (the selection, then the sizes),
returning the object and throwing a `ModelingException` where the operation fails; a warning is on the object, as an
operation's is: `box.Fillet(topEdges, 2)`, `box.Chamfer(vertical, 1.5, Angle.FromDegrees(30))`,
`sketch.Fillet2D(sketch.Vertices(), 1)`, `curve.Chamfer2D(curve.Vertices(), 0.5)`. A kernel `Solid` or `Face` has only
the kernel's members of those names (`Kerf.Fillets`), which return a `Result`.

Pass the part as the first argument (`Fillet(box, edges, r)`): the edges alone don't know which solid they came
from. **A chamfer can't be longer than the tightest convex arc in a face beside its edges:** on that face
its edge is the outline stepped in by the length, and past the arc's radius that closes up and crosses itself. So
`Chamfer` refuses such a length at once, saying what fits (`modeling.chamfer-failed`: "… the most that fits is 1.7,
the radius of the tightest convex arc in a face beside them …"). A radius or a length wider than a face beside the edge is refused
in the same way, or is built past the face's end, with the warning `fillet.past-face-end`.
At the arc's radius itself the arc's edge closes to a point, and that is built: a 30 mm cube whose upright edges are
rounded 5, its bottom loop chamfered 5, is 25094.395 (the bottom face a 20 × 20 square, a cone from each corner up to
its round). With two lengths, or a length and an angle, it's the length on that face that counts. A chain of tangent edges is
chamfered all round, so one straight edge of a rounded outline is held to the arcs too. `FindMaximumChamferDistance(edges)`, as
`FindMaximumFilletRadius`, finds the largest single length that builds: the proved limit where it builds (1.7 on the box above, whose corners
close to a point there), or else just under it, by twice the shape's tolerance there, where that builds, and otherwise
a search to within 0.1. Both return a `Result<double>`, a failure with the fillet's or chamfer's
code where the search finds none. The kernel's `ChamferDistanceBound` and `FilletRadiusBound` (on a `Part`, its own
`part.FilletRadiusBound(edges)`) give the limit with that tolerance, without trying: an upper bound, not a size known to build. **Within that tolerance of a limit, either way (1e-7 on most parts), a radius or length is the limit,** for
fillets and chamfers alike: a chamfer of 5 + 1e-9 on the top rim of a cylinder of radius 5 gives the same cone as 5, and
10 − 1e-9 on one edge of a 10 mm cube the same half. What a failure says fits is the real limit, the less of an arc's
radius and a face's width: 4 for the top rim of a cylinder of radius 5 and height 4, and 2 with both rims. **At such a
limit a rim's chamfer is built, as its fillet is,** by turning its section about the axis and checking the volume by
Pappus: that top rim at 4 is a cone down to the bottom rim on a disc of radius 1, and both rims of a cylinder of 5 by 10
at 5 leave two cones base to base. So are two rims sharing a wall when one is convex and the other concave (a blind
hole's top and floor, a boss's top and root), a hole's rims rounded with a plate's other edges, and an L's upright edges
where they use up its arms' ends. A flat face that turns back into itself, as an L's or a T's top, limits a fillet or a
chamfer by its arms, each as wide as the parallel edges facing across it: an L's top loop, its arms 6 wide, fits 3, not
the 8 of its sides, and the fillet builds there (a chamfer there can't be built yet); a convex flat face limits a fillet
where its stepped-in contact lines close up, as it does a chamfer (below), so a hexagonal prism's top loop builds at its
apothem. Round a re-entrant corner the ball pivots, and Kerf builds that where OCCT mitres the two fillets, which takes
off a little too much (1615.236 where OCCT gave 1615.215 at 1 on an L 20 by 20 with arms 6 wide, 8 tall); it costs more
there, for now. Where Kerf's construction can't build such a corner (radii that differ there, or arcs beside it), the
fillet fails, naming the corner, rather than return OCCT's mitre: one radius, or fewer edges there, builds. Where a
convex face's contact lines don't close up together, as on a hexagon without a circle touching all six sides, a fillet's
limit is where they leave nothing of the face. On angled prisms the fillets at these limits are built: a triangular
prism's every edge to a capsule at its inradius, one top edge whose fillet ends on two faces at each end, three edges at a
corner. Two fillets or chamfers meeting at a corner whose faces meet at different angles (an upright and a top edge of a
hexagonal prism) are checked against each edge's own: where OCCT's corner comes out wrong, from 4.33 on a prism of radius
5, the chamfer is built from its planes instead, and the fillet as what its two rounds leave in common. A fillet whose
corner can't be built so fails, saying which corner and how far off it would be.

**Where four edges or more meet at a corner,** as at a pyramid's tip, every edge rounded by one radius leaves the ball's
skin; anything else leaves the mitre. The ball's skin is what a ball of that radius touches as it rolls in the corner,
and the mitre is what each round would leave alone, in common: some of the edges, or all of them with radii that differ.
A corner of three edges keeps the same rule, but for three rounds whose radii differ, which are blended into one
another. What can't be built so (a convex edge with a concave one, every edge among curved faces) is filled with a
smooth patch that is only near the round, with the warning `fillet.corner-patched`: it names the corner, and its values
`off` and `radius` say how far off the patch is. Radii less than 1e-7 apart count as one.

**Where two rounds meet at a corner of three edges that Kerf can't build exactly,** as at the root of a lofted post on a
tilted slab, the corner is filled with such a patch too, if it is within a tenth of the radius of the round, and the
result has the same warning. Further off the fillet fails, saying which corner and how far. A smaller radius helps only
where the faces there curve or a round runs past a face's end: between flat faces the patch is off by the same share of
any radius. An extruded post on a flat slab has the exact corner. Such a patch can fold slightly near its tip, where the
upright edge meets it: over up to about 4% of its area, as in 0.13.1. It stays as near the round there as the warning
says, but its normals turn over, which a mesh or a shaded view of it can show.

**Where an outside edge and an inside one end at one corner,** as a bracket's inner corner and the front edge of one of
its flats, and another edge there is left sharp, the outside edge is blended first and the inside one over it, as two
calls in that order would. A round runs on along the short edge the outside edge's round leaves on the other face, as that
edge is tangent to it: the ball rolls out over the front edge's round. A chamfer stops at the plane of the outside edge's
chamfer, as the short edge there turns a corner and wasn't asked for. Only the edges asked for are blended. Where the ball would run on along another, as from a boss's upright and one side of its foot to the
foot's other side, where a radius varies, or where the two steps can't be built, the corner is filled with a smooth
patch between the two instead. That isn't the exact shape, and the result carries the warning `fillet.corner-patched`
with the corner's place (this one has no `off`). Taking all of the corner's edges together usually gives the exact one for a fillet; for a
chamfer it gives a small face across the corner, flat where the faces there are square to one another and curved where
one leans.

**Chamfers at their limit where faces close to a point or a line** are built on a box, a prism or any convex solid of
flat faces, for one length on both faces: a 10 mm cube with every edge chamfered 5 is the octahedron of its faces'
centres (166.667), its top loop at 5 a pyramid on a 10 × 10 × 5 box (666.667), two or three edges at a corner at 10 the
rest of the cube past those planes (333.333 and 166.667), and a box's top that isn't square closes to a ridge. On a
flat face whose every edge is chamfered, the limit is where the stepped-in edges close up, which isn't always a face's
width: a regular hexagon's top closes to its centre at its apothem (4.330127019 for a hexagon of radius 5, a hexagonal
pyramid on the prism), and a triangle's at its inradius. Past that, the chamfers no longer meet the face, and `Chamfer`
refuses at once, saying what fits ("… the most that fits is 4.330127019, where its edge on a face beside them closes to
a point"), as for an arc. At a corner of three chamfered edges that aren't square to each other, OCCT fills the corner
between the chamfers' ends, and where that fill is a plane, the limit is built with it too: a hexagonal or pentagonal
prism's corner of an upright and two top edges, and every edge at half its sides' width (276.150 for a hexagonal prism
of radius 5 and height 8 at 2.5), a pyramid's base corner, a tapered box's top corner and every edge. Where OCCT fills
it with a curved surface (a triangular prism's corner, a rhombic prism's acute one), the limit still fails, saying it
can't be built yet, as does a vertex of four or more chamfered edges, such as a pyramid's apex.

```csharp
var cube = new Box(10, 10, 10);
Part octahedron = Chamfer(cube, cube.Edges(), 5).Value;                         // 4/3 · 5³ = 166.667
Part hipped = Chamfer(cube, cube.Edges().GroupBy(Axis3D.ZAxis).Last(), 5).Value;      // 500 + 100 · 5/3 = 666.667
Part hex = Extrude(new RegularPolygon(5, 6), 8).Value;
double most = hex.FindMaximumChamferDistance(hex.Edges().GroupBy(Axis3D.ZAxis).Last()).Value;        // 4.330127019, the apothem
```

Where two cylinders meet and turn tangent, as in a tee of equal cylinders, the fillet narrows to nothing at
those points; Kerf builds it where OCCT's fails, and checks it by rolling the ball over it. A shell is `Offset` with `Openings`, negative to go inwards. 2D offsets of sketches and curves are `Offset`
too, with `Join` (`JoinKind.Arc`, `JoinKind.Intersection`) and `Side` in `ModelOffsetOptions`.
With `JoinKind.Intersection` a side of a sketch runs on to the corner as itself if it is a line or an arc, and along its
tangent, by a straight edge, if it is any other curve. A solid's wall always runs on along its tangent, an arc's too (decision
2893). An outline is offset whole or not at all: one that would have a gap between two of its
sides, or lack a side it should have, is refused, `offset.incomplete`, saying where.

**Some faces moved.** `OffsetFaces(part, faces, distance)`, or `part.OffsetFaces(faces, distance)`, moves only the faces
given along their normals, out of the material when positive (other CAD systems' Offset Face, a push or pull). The faces
beside them extend or trim along their own surfaces to meet them, and the rest stay where they were. A round beside a
moved face (a cylinder, torus or sphere tangent to it and to one other face) keeps its radius: Kerf takes it off, moves
the faces, and rounds the edge again at that radius with its fillet's checks. Every moved face is checked to lie at the
distance from where it was, and the volume against what the moved faces' areas on the way account for. A face
that meets a moved one tangentially and isn't such a round (a slot's round end beside its flat side) is refused, as is
a round the fillet can't put back or a face moved through the solid, each saying which (a round
past one face's end, or both, is put back as the fillet builds it there, with a `fillet.past-face-end` warning).

```csharp
// A 60 x 40 x 10 box with a boss of radius 10 on it, its foot rounded 2: the boss's wall out 1, the round following
Part grown = OffsetFaces(boss, [boss.Faces().Where(GeometryKind.Cylinder).Single()], 1).Value;   // 27863.0655 (Pappus)
```

A flat face can be moved exactly level with the next that looks the same way: a step brought up to the one above it, a
pocket's floor to the top, or a block's side out to the plate's becomes one face with it, and the walls between them go.
Faces and edges that the move doesn't reach are the part's own, not remade.

A face can't be moved through, or onto, any other it isn't beside: a pocket's floor through the bottom doesn't make a hole, it is
refused with `offset.faces-meet`, naming the face reached and, where Kerf can prove it, how far the face can go (the value
`limit`). Cut the hole instead. It can be moved right past a smaller feature on a face beside it: a boss's wall grown over a
pin lower than the boss takes the pin in. A moved or drafted face carries on what the solid shows, so a cut that ended in the
air goes on through the new material, and a tool that never touched the part isn't known. A hollow goes on past what the part
shows of it, between the walls it does show: where a pocket's floor lay wholly inside a groove cut across it, nothing of that floor
is left on the part, and a side moved out has the pocket going on past where its floor was. To end it there, cut the pocket again after
the move. Where Kerf can't tell whether two faces meet (they lie within about their
tolerances, 2e-7 on most parts, of each other), or whether a feature that is gone was passed over whole, the part carries an
`offset.unverified` warning naming the faces.

**Faces divided, extended and untrimmed.** `SplitFaces(part, faces, by)` divides the faces given and changes nothing
else, neither shape nor volume: by curves lying on them, or by the faces of anything else, where they meet as they stand.
A curve must run right across a face or close on itself; one that ends inside it, or passes over it without lying on it,
is refused (`modeling.not-split`), saying where. A shape that only touches a face, as a rod lying on it does, doesn't cut it.
A face beside the cut whose edge the cut ends on is a new face of the same shape, with the same tags. A given face that isn't divided while another is keeps whole, with the warning `modeling.face-not-split`.
Where a round face's seam lies makes no difference: one line along a tube doesn't divide its side, two do.
Kerf looks for every crossing of free-form faces apart from the cut it makes, and refuses the split where it can't find them all. A cut thousands of times
smaller than the faces can still be lost beside a good one where both faces are planes or round, as a post of radius 1e-4 through a rod of radius 10 was. A body given
to split by that crosses a face and cuts nothing of it is warned of (`modeling.face-not-split`, saying which body and where). Not warned of: one body that crosses a face in
several places and loses only a tiny one of them, or some very small cuts. Lost without a word in tests were cuts up to about 0.000006 across
inside a face, and up to about 0.00002 across, or reaching no more than about 0.0000015 in, over its edge. Where only a corner or tip of a body pokes into a
round face, the size grows with the part: found up to 0.0008 across on a rod of radius 10, and 0.0012 on a ball of radius 1,500. These are the largest found,
not bounds. Where such a cut matters, split by that body alone: that is refused if it cuts nothing.
A face fitted closely to many points can take long and then be refused: a post through a sheet of 25 x 25 points took 22 to 28 s, and a sheet of 130 spans
20 to 110 s. Fit such a face more loosely, or split it by curves drawn on it.
To draft one side of a parting line, split the face there and draft that piece alone. For a part read back from STEP, `Clean()` it and split its face again first: without that every piece
leans, and nothing says so. (Splitting it again without `Clean()` is refused.) A draft of all the pieces of a flat face together, or of whole faces
beside a divided one, is refused today (`modeling.draft-failed`). All the pieces of a round face together (a rod's side, a tube's) are drafted as one
face: the part is right, and the split is gone. To keep the pieces either way, draft first, and split after.
A face drafted in past a step or pad beside it that wasn't picked leaves it hanging out past the face, with the warning
`offset.left-hanging`: pick the step's or pad's faces too, or draft less far. Where the faces beside a drafted face now run over the whole of it, so
that no part of it is left, the part is given with the warning `offset.face-gone`: draft less far to keep it.

`ExtendSheet(sheet, edge, distance)` moves a free edge of a sheet out, its face going on along its own surface: a
cylinder's end along its axis, its side round it. It takes the edges all of whose points can go the same length: a
straight edge of a plane, an edge round the axis of a round surface, one along a cylinder, and an end or a side of a
surface extruded square to its section. `UntrimFace(sheet, face)` fills a face's holes along its surface, all of them or
those with an edge given. A hole whose edge another face uses, as every hole of a solid is, can't be filled in place:
`UntrimFace(face)` gives a copy of the face on its own, filled.

```csharp
Part block = new Box(40, 30, 10, align: Align.Minimum);
Face top = block.Faces().OrderBy(Axis3D.ZAxis).Last();
Part marked = SplitFaces(block, [top], Placement.At(new Point3D(20, 15, 10)) * new Curve(new Circle(5).Edges())).Value;   // 7 faces, 12000
Sketch sheet = new Rectangle(20, 10);
Sketch longer = ExtendSheet(sheet, sheet.Edges().OrderBy(Axis3D.XAxis).Last(), 5).Value;                 // area 250
Sketch holed = new Rectangle(20, 20).Subtract(new Circle(5)).Value;
Sketch whole = UntrimFace(holed, holed.Faces()[0]).Value;                                           // area 400
```

**A curved face can't be thickened past the centre it curves about.** Thickening a cylinder's round face inwards by
its radius or more would carry it through its axis, where it turns inside out, and OCCT (and build123d) quietly made a
tube of the wrong size from that. `Thicken` refuses it at once, saying what fits (`modeling.thicken-failed`, with the
kernel's `offset.too-large`: "The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits
is less than 5, where it closes up on its axis."). The same holds for a hole's wall thickened into the hole, a sphere
inwards (its radius), a torus's tube inwards (its minor radius) and its inside outwards (the major less the minor
radius, where it reaches the torus's axis), and a cone towards its axis (its narrow end's radius over the cosine of its
half-angle; one that comes to a point is built in two halves, see below, up to where its wide end's rim reaches the axis). Where the face closes up whole, as a
cylinder's does, the limit can't be built either, and within the face's tolerance of it (1e-7 on most parts) is at it;
where only an edge or a point closes up, as a cone's narrow end or a horn torus's middle, the limit builds. A freeform
face (a B-spline, an extrusion, a surface of revolution) is held to the tightest bend found at points across it, so a
thickness past that is refused, saying where; a sharper bend between those points isn't caught. A shell with `Offset`
and `Openings`, or an `Offset` of a solid, can rightly lose a face that closes up, as a box's rounded edges go when it's
offset inwards by more than their radius (its corners come out sharp); one that keeps such a face, as a cylinder hollowed
inwards by more than its radius did, fails with `offset.too-large`, carrying what was made.

**A solid can be offset past the radius of a hollow bend.** Moved out of a dip in a spline's side by more than the
bend's radius, the face folds over itself; OCCT returns it so, with points nearer the part than asked. `Offset` and
`Hollow` cut the fold away, leaving a sharp crease where the two sides of the dip meet, on extruded, revolved and doubly
curved shapes. Where it can't be cut away (a dish round both ways alike, two folds that run into each other, most mitred
joins) the offset is refused with `offset.too-large`, which names the face, the place and the bend's radius (the value
`radius`): an amount under that radius doesn't fold. `Thicken` still refuses such a face.
`Offset` of a shell by itself cuts the fold away too. `Offset` of a single `Face` throws there, as the crease parts it into
two faces: the kernel's `face.AsShape().Offset(distance)`, in `Kerf.Offsets`, returns both, as a `Result`.

**Faces thickened together are one sheet.** `Thicken` joins faces that meet at bends: outside a bend the two far sides run on straight
to where they meet (a mitre, which on a bend of φ adds thickness² × tan(φ/2) for each mm of it), and at a corner of three
faces to their common point. The sheet's free edges get walls square to their own face. Faces needn't share the edge they
meet at: lying edge to edge, within the sewing tolerance, is enough. Thickened one way, each face goes the way its own normal
says: where two at a bend disagree they go to opposite sides, aren't joined, and `modeling.thicken-corner-not-joined` says so. Turn one
over, or give a `NormalOverride`. With `BothDirections` it doesn't matter which way they look.

```csharp
var box = new Box(20, 20, 20);
var corner = Thicken(box.Faces().Where(f => f.Center().Z > 9 || f.Center().X > 9), 2).Value;   // one L, its outside corner sharp
double volume = corner.Volume;   // 1680: two slabs of 800, and 20 × 2 × 2 at the corner
```

Two warnings say where that wasn't so. Where curved faces bend askew to their own lines (two crossing pipes), or their bend
runs out to nothing (the rounds of a filleted lid), no mitre can be built, and the bend is round outside:
`modeling.thicken-corner-rounded`. Where the sheet couldn't be built as one, runs into itself, or has more than two faces at an edge,
each face is a slab of its own and a wedge may be missing between them: `modeling.thicken-corner-not-joined`, with the
edges, a point, how wide the gap is, and why.

**A pointed cone's side thickened outwards.** Thickening the side of a cone that comes to a point outwards gives a thick
cone whose outer side runs on to its own tip, the thickness divided by the sine of its half-angle beyond the first
(1671.28 for `new Cone(10, 0, 20)`'s side thickened by 2). The kernel's offset can't close a whole turn of a cone
at its tip with the sharp joins `Thicken` uses (it left the outer cone open, a solid reaching the whole space), so
Kerf builds it in two halves split along the cone and joins them. A thickening that still comes out reaching further
than its shape allows fails, with the kernel's `offset.cone-apex` where it was at a cone's apex, naming the face and
its apex, and `kerf.invalid-result` otherwise. Inwards it is built the same way: the cone carried down its axis by the
thickness over the sine of its half-angle (1168.62 for the same side thickened by −2), up to where the normal at its
wide end's rim reaches the axis (its radius over the cosine of the half-angle, 11.18 there), past which it is refused
with `offset.too-large`, saying so. Part of a cone's side, half or a quarter, is built inwards the same way, its part of
the whole: a thickening is the solid the face, its offset and the strips joining their edges bound, so near the tip,
where the normals cross the axis, it holds nothing past the strips. A `Cone`, being centred, is moved, and is offset and
thickened exactly as one made where it stands; a shape placed by a mirroring placement is offset as its mirror image.

**A shell too thick for the solid.** Hollowing a box 20 tall and 30 wide by 16 with its top open makes walls that meet:
the two sides 30 apart meet at 15. It fails with the kernel's `offset.faces-meet`, naming the two faces and carrying 15
as its `bound` value ("… two faces facing each other 30 apart meet at 15, so no more than that can fit, and less may
not either."), where it was a `kerf.invalid-result` about volumes. A bound, not a limit: no wall past 15 can be made, but
the check of a wall can't see a cavity under a ten-thousandth of the volume, so 14.99 fails too (saying the faces "come
within 0.02 of each other"). A face moved to an opening facing it (the bottom of a box 10 tall, hollowed by 11 with its
top open) says the same. A box shrunk until its top and bottom meet (`Offset` by −11 of a box 20 tall) carries 10 as
its `limit`: every face flat, the box convex and holding a ball of radius 10 between them, so every smaller distance
leaves a solid (9.999 builds). Where the solid goes on past the two faces (an L's thin arm, past which its block is
offset on) no size is carried at all, and with a curved face only a bound. Only planar faces facing each other across
the solid are looked for, and only once the result is known to be wrong or not made, so a shell too thick for curved
walls still fails as before. Once a pair that holds the whole solid between it has met, that pair is named, as it says
why nothing is left: the L by −11 names its block's faces 20 apart, carrying 10 as its `bound`, not its arm's.

**A shell checked.** Every shell the kernel's offset makes (`Hollow`, or `Offset` with `Openings`) is checked before it
is returned: it must be one solid where its input was, and points inside each face it made must lie at the thickness
from the input's surface (exactly, with the arc join; with the intersection join, where the nearest point is by an edge
or a vertex, no nearer, as the faces' offsets carried on to meet at a corner lie further), measured by Kerf's proved
distances, within the tolerance asked or, by default, the offset rule's (decision 3710: the rolling faces of the arc join
are fitted to it too). A small face the offset left out isn't seen by it: the kernel's
`offset.face-left-out` covers that.
One that isn't fails with `modeling.offset-failed`, its values `largest` and `thickness`. The check samples sixteen
points a face, so a shell it passes isn't proved right.

**What a shell holds.** Every point of a wall lies between the input's surface and its offset, the thickness apart, so a
wall (`Hollow`, `Offset` with openings, `Thicken`) holds no more than its thickness times the area of its own faces, and
what a whole `Offset` adds or takes away no more than the distance times the input's area and the result's together. A
right thin wall holds about half that. A result past it, or one with faces beside its solid, fails as the size check does
(`kerf.invalid-result`), and so does a repair of an invalid shell that comes out so:

```csharp
// The kernel's shell of a joined loft, open at the top, wasn't valid; repaired, it was a solid of 7891 and a loose shell
// beside it, where the wall holds 849.6 and its faces (5678.2) times 0.3 allow 1703.5: now refused
var made = Operations.Hollow(loft, 0.3, new ModelOffsetOptions { Openings = [top] });
// made.IsSuccess is false, or (where the offset builds the shell valid) made.Value.Volume is about 849.59
```

**A small part's shell, or a huge one's.** The kernel's tolerances are absolute (its confusion, 1e-7, above all), so a
part a tenth of a millimetre across is worked on far more coarsely, for its size, than one of some hundreds of mm, and
one of 60 km more finely than doubles resolve. Where a `Hollow`, a `Shell` or an `Offset` of a part of any size fails
for a reason of accuracy, or comes out not valid, it is made again on a copy scaled by the power of two, up or down,
that brings it (its box's diagonal) to between 400 and 800, the thickness and the tolerance scaled with it, and the
result scaled back: exactly, as a power of two changes only the exponents. It is checked at the
part's own size as any shell is, its history refers to the part's own faces, and the info `offset.scaled` among the
step's warnings says so, with the power (`exponent`) and `factor`. A refusal the kernel knows for one of principle
isn't retried (faces that meet, a join it doesn't build, a mitre that isn't straight, a distance within the tolerance).
A failure it can't tell from one of accuracy is: a sphere of radius 50 moved in by 60 fails with `offset.failed`, as a
lost face does, and is tried once more on its copy before it is refused. Where the copy fails too the first failure
stands, the info after it saying the retry failed too:

```csharp
using Kerf.Construction;   // Transformed

// A box 1e-3 across, its top open, hollowed by 1e-4: failed at its own size, built on a copy scaled by 2^18
var box = new Part(new Box(10, 10, 10).Shape.Transformed(Transform3D.Scale(new Point3D(0, 0, 0), 1e-4), copyGeometry: true).Value.Shape);
var top = box.Faces().MaxBy(f => f.Center().Z)!;
var made = Operations.Hollow(box, -1e-4, new ModelOffsetOptions { Openings = [top] });
// made.Value.Volume is 4.24e-10 (424 at 10); made.Diagnostics holds offset.scaled, exponent 18
```

**An offset that left a face out.** OCCT's offset can drop a face whose offset meets none of the others and hand back a
valid solid of a believable size, which every other check passed: a box 40 × 30 × 20 with a hole of radius 1.5 along
it, 4 below the middle, shrunk by 9, came back as the box shrunk to 22 × 12 × 2 with no hole, where the grown hole takes
everything from about 7.88 on; a plate with 50 fins shrunk by 2.6 left 48 slivers where nothing should be. So each
`Offset`, shell and thickening is checked at points of the input's faces (up to nine a face) and, for an offset, of the
edges between faces (three an edge), along the normal from just behind the face to 2% short of the distance:

- moved inwards, the result may have no face that close, nor hold the point just behind the face, and must hold a point a
  little past the distance wherever that point is shown to be further than the distance from every face of the input
  (with round joins; with mitred joins only on a solid with no concave edge, as a mitre rightly takes more at one). A plate
  60 × 40 × 5 with four holes of 3.2 near its corners, shrunk by 2 with mitred joins, came back as one corner sliver of
  0.44 where 1866.1 is right, and now fails;
- moved outwards, the result may have no face that close, and must hold the point just behind the face;
- a wall (`Hollow`, or `Offset` with openings) and a thickened face or shell must have its faces along that way where the
  input has them and nowhere else, and not hold the point just behind the face. A shell folded at an acute angle is
  crossed by its own other face, and that is right.

A result found wrong fails with the kernel's `offset.face-left-out`, naming the faces or edges of the input concerned
("The thick solid is wrong: it keeps material 4.5 from a cylindrical face of radius 1.5, nearer than the 9 it was moved
inwards, so that face's offset was left out."), carrying what was made and no size, behind `offset.faces-meet` where two
flat faces have met too. Every point found on the wrong side is classified again before that, so a failure is a proof. A
pass is not: a feature between the points tried, material missing near a freeform face or within the distance of a face,
and material kept further than the distance outside an offset outwards can still pass. A face that rightly goes, as a
rounded box's edges do or a fin thinner than twice the distance, passes. Where nothing at all could be tried (a distance
no more than about 120 times the faces' tolerance) the operation succeeds with the warning `offset.unverified`, raised
in the warnings scope, rather than as if it had been checked.

An edge of the result with a tolerance larger than the distance is measured against the faces it bounds, and one that really
lies off them fails with `kerf.invalid-result`, saying how far and where (kernel decision 3777). Two bosses on a block, their
centres 1.5 radii apart, hollowed by 4.9 with mitred joins came back as 148,136.25 where 141,290.22 is right. A tolerance that
large on an edge that does lie on its faces is no fault, and only warns (`kerf.tolerance-grown`).

**A room filled in.** The kernel's offset can also lose a whole room, and hand back a valid solid without it: a rod of
radius 11 with a square hole across it, closed, came back with two of its four rooms. So a result is searched for a point that
is further than the thickness from every face kept, and yet is filled in; one is enough to refuse it (`offset.face-left-out`,
saying where), unless another way of making it, tried as after any failure, gives a right one. The search is made where the offset threw a piece away, where the result was repaired or made another way,
and where two faces that aren't neighbors lie within a little more than twice the thickness of each other.

Where the search can't tell, the result comes with the warning `offset.unverified`: Kerf couldn't check whether a small gap was filled in. The warning says why
(the search ran out of the work it is allowed, or a face that may itself be a little out lies beside the point) and, where it is known, the
place and the depth. Look at that place in a section before you rely on the part. What the search can still miss, with nothing said:

- a room less than a hundred-thousandth of the thickness deep;
- a room up to a thousandth of it deep, with a face right beside it that is itself out of its place;
- a room so narrow that none of the search's points leads to it;
- a room filled in just beneath a flat opening with rounded edges, between the opening and the thickness below it.

So where a part has several small rooms, or such an opening, compare the volume with the one you expect, or cut a section.

**An opening with a face across from it.** A face you open stays open, even where a face kept lies across from it nearer than the
thickness, as the other side of a narrow slot does, or the roof over an undercut pocket's floor. Behind the opening's plane that face has no wall, and
the room comes up to the opening. A block 34 × 33.5 × 18.5 has a round hole 5 across that widens to 13 at its foot, 2 high. Hollowed by 5 with
round joins and the hole's floor open, its wall is 16,151.05. If the roof of the wide part had a wall behind the floor as well,
the opening would be shut and the wall would be 17,064.91.

**A hollow in several solids.** Open the face round a blind pocket and nothing joins the pocket's lining to the walls: a block 60 × 40 × 30
with a pocket 24 × 16, 16 deep, hollowed by 3 with its top open, is its walls (22,428) and a cup (6,396) hanging clear of them. Both are in the
result, with the warning `offset.not-connected-shell`, whose value `solids` is their number. Make the pocket deeper, or bore from its
floor to the bottom, and the cup is joined to the floor again. Solids that would only touch are refused, and so is a wall outwards that would be several solids.

What gets lost is often a small room of its own, cut off from the rest where a hole's wall all but reaches a corner. With `JoinKind.Intersection`
the same hollow with `JoinKind.Arc` may keep it. Where a corner's round is exactly as large as the wall is thick and a hole cuts off that corner of the room,
the hollow is refused with both joins. With `Arc` a slightly different wall gets past it; with `Intersection` the small room can be lost at other
walls too.

A wall ends at its openings, so its points are tried only where their way along the normal stays clear of each opening:
of a flat opening's plane, of any other opening's box grown by the thickness. A wall around a flat opening is tried
however near the opening (a plate 1 thick hollowed by 1 with its top open, every face within 1 of the opening); faces
none of whose points could be tried for being within reach of an opening, flat or not, are named in `offset.unverified`.
And with round joins, a wall or what an offset adds or takes away must hold at least the distance times the area of its
flat faces that distance from what they offset (each sweeps a prism of that volume back to it), less 2%: a wall half as
thick as asked fails with `kerf.invalid-result` ("… it holds 78.9012, less than its distance, 1, times the area of its
planar faces that distance from its input, 140, holds …"). A wall's face counts only where its prism stays behind every
opening's plane (a side meeting the opening at an acute angle runs past it). That bound is of the whole, not of each
face, and isn't tried with mitred joins, an opening that isn't flat, or no such flat face (kernel decision 3693).

**Chamfers past tight corners** (a Kerf addition: build123d and OCCT have nothing like it). A chamfer longer than the
radius of a convex arc on its face can't step that arc in, and is refused. With
`new ChamferOptions { TightCorners = TightCorners.Collapse }` the corner collapses to a point instead: the straight
edges' insets meet, and the chamfer over the arc is a cone from there, tangent to the planes beside it, as the convex
hull a user would otherwise build by hand. It's built for whole loops of a planar face, their sides square to it or
drafted by one angle (the end of a rounded prism, a housing, a moulding), with the length down a drafted side measured
along its slope: tight arcs beside lines or convex arcs (a convex arc's end beside the corner runs to its point too),
corners of several arcs together, and corners that are B-splines or ellipses where the collapse swallows them whole. A
tight arc beside a concave arc, a curve the corner swallows only in part, and sides drafted by different angles are
refused, saying why:

```csharp
using Kerf.Fillets;   // ChamferOptions, TightCorners
Part block = new Box(40, 30, 30);
Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
Result<Part> refused = Chamfer(body, end, 3);                        // longer than the 1.7 corners
Result<Part> past = Chamfer(body, end, 3, options: new ChamferOptions { TightCorners = TightCorners.Collapse });   // 35336.538
```

Below every corner's radius the option changes nothing. `FindMaximumChamferDistance` and the kernel's `ChamferDistanceBound` take no options
and give the default's limit, the arcs' radius; with `Collapse` the arcs set no limit, and what fits is set by the
face's width, which they don't work out.

**Fillets past tight corners** (a Kerf addition too). A fillet round a flat face can't have a radius larger than a convex
corner round's, and is refused. With `new ModelFilletOptions { TightCorners = TightCorners.Collapse }` it's built: the
corner's arc is used up, the rounds of the two walls beside it are carried on until they meet, and the round over the arc
runs up to the point where they do, tangent to all of them. It's built for a box's top and for a pocket's floor, all the
way round or along part of it with square ends, where the walls are straight or arcs and stand square to the face and
the edges asked for meet others asked for only along the chain. A drafted wall, a tight corner beside another arc, a wall
too short for the rounds to meet over it, and anything of the part in their way are refused, saying why. So is a corner to
collapse with `Section` at `FilletSection.Curvature`, which is made with the circular section only:

```csharp
using Kerf.Fillets;   // TightCorners
Part block = new Box(40, 30, 30);
Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
Result<Part> tooLarge = Fillet(body, end, 3);                        // more than the 1.7 corners
Result<Part> round = Fillet(body, end, 3, new ModelFilletOptions { TightCorners = TightCorners.Collapse });   // 35668.013
```

`FindMaximumFilletRadius` answers for the default, as the chamfer's does. The shapes are in the kernel's
`docs/fillet-corners.md`.

**A fillet or chamfer whose edges meet** where no vertex is, or run along each other (the surfaces run through each
other where two fillets' ends meet: OCCT #1570's part at 5.5), is a failure with the kernel's code
`fillet.self-intersecting`, carrying the shape in `TryGetInvalid` and naming the edges, though the shape passes
`IsValid`; a smaller size is clean, and `FindMaximumFilletRadius` stops below it. Where they only touch, because the fillet's face
narrows to a point between them (its line just reaching a notch, or its edge's faces tangent at a point), the fillet
is built, its face in two meeting at that point.

**A chamfer OCCT can't build** at a corner of B-spline faces, as on a loft from a square to a circle, where its side
faces turn tangent at the top, is built Kerf's own way and checked by its volume, in seconds rather than OCCT's fraction of
one (that loft with every edge chamfered: about 5 s at 0.05, 11 to 14 s at lengths near 0.01). Its work has a budget
(decision 3697), counted in steps, not timed, so a chamfer builds or fails alike on every machine: past it the chamfer
fails with `modeling.chamfer-failed`, saying it couldn't be built within its work budget of so many steps, and the
kernel's `fillet.work-limit-reached` among the diagnostics (values `steps` and `work-limit`), followed by OCCT's own
failure. `ChamferOptions.WorkLimitScale` (1 by default) multiplies the budget. There is no time limit (decision 3695): a
token, `Cancellation.Use` or `Cancellation.Within` stops it, as a cancellation.

```csharp
using Kerf.Fillets;   // ChamferOptions
Sketch square = new Rectangle(10, 10);
Sketch circle = Placement.Translation(0, 0, 10) * new Circle(4);
Part loft = Loft([square, circle]).Value.Part;
var more = Chamfer(loft, loft.Edges(), 0.05, options: new ChamferOptions { WorkLimitScale = 4 });
using (Cancellation.Within(TimeSpan.FromMinutes(2)))
{
    var bounded = Chamfer(loft, loft.Edges(), 0.05);   // TimeLimitExceededException past two minutes
}
```

**Chamfer edges before filleting what they run into.** A chamfer runs on along the edges tangent to its own, as a
fillet does. A box's vertical edges, after its top edges were filleted, are tangent at the top to the mitre between two
fillets, so each chamfer runs on up the mitre to where it meets the top, and there the faces beside it meet smoothly:
the vertex's other edges are the fillets' tangent seams. Neither OCCT nor Kerf can end a chamfer at such a vertex, so it
fails with `modeling.chamfer-failed`, naming the vertex and how many more there are and saying another length is
unlikely to help, with the kernel's `fillet.tangent-end` among the diagnostics. A length or two may build by chance
(0.5 and 0.6 on this box, as in OCCT). Chamfer the vertical edges first and fillet the top after, or round them with a
fillet instead.

```csharp
Part block = new Box(30, 20, 10);
Part rounded = Fillet(block, block.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Result<Part> runsOn = Chamfer(rounded, rounded.Edges().ParallelTo(Axis3D.ZAxis), 1);       // fails: fillet.tangent-end
Part first = Chamfer(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1).Value;
Part then = Fillet(first, first.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;          // builds
```

## 6. Results, failures and warnings

An operation that can fail gives a `Result<T>`:

```csharp
Result<Part> tooBig = Fillet(box, topEdges, 20);
if (tooBig.IsFailure)
    Console.WriteLine(tooBig.Error);
// error modeling.fillet-failed: The fillet with a radius of 20 is too large for these 4 edges: the most that fits is
// 10, where it uses up the whole width of a face beside the edge. …

if (Fillet(box, topEdges, 2).TryGetValue(out Part? part)) { /* use part */ }
Part p = Fillet(box, topEdges, 2).Value;    // throws InvalidOperationException, with the error, if it failed: your choice
```

- `IsSuccess`, `IsFailure`, `Value`, `TryGetValue`, `GetValueOrDefault`, `Error` (the first error) and `Diagnostics`
  (every error and warning). `Map`, `Bind` and LINQ's `from … select` chain results.
- **Read the error's message:** it says what failed and usually why (here, the largest radius that fits). Its `Code`
  is stable, for code to test: `modeling.fillet-failed`, `modeling.offset-failed`, `mesh.failed` and so on.
- **A program reads the code, the shapes and the values, not the words,** which may be reworded. `Shapes` are the
  sub-shapes concerned (here the edges that don't fit, on the layer's error and on the kernel's `fillet.too-large`
  after it), and `Values` the numbers, by name: `limit` where Kerf knows the most that fits (a size a thousandth
  under it builds, none beyond it can: `fillet.too-large`, often `offset.faces-meet`), `bound` where it knows only that
  nothing beyond can work (less may still fail: offer less, never present it as what fits), and the failing step's
  index, a whole number, as `step` on `modeling.selector-not-applicable`. **Empty `Shapes` means not known which,**
  never "none": Kerf names only what it knows. [diagnostics.md](../../kernel/docs/api/diagnostics.md) lists what each
  code carries.

```csharp
using Kerf.Fillets;   // FilletDiagnostics
var tooLarge = tooBig.Diagnostics.First(d => d.Code == FilletDiagnostics.TooLarge);
if (tooLarge.TryGetValue(DiagnosticValue.Limit, out double most))
    Console.WriteLine($"At most {most} mm, on {tooLarge.Shapes.Length} edges");   // At most 10 mm, on 4 edges
```
- **A success can carry warnings** in `Diagnostics`, for example when a result was built a different way from the
  one asked. Check them when a result matters.
- **Kerf doesn't report success for a result it knows is wrong.** A Boolean, offset or fillet whose result fails its
  checks (wrong volume, not a valid solid) is a failure, not a broken shape. `TryGetInvalid` gives the broken shape,
  if one was made, to look at.
- **A Boolean whose volume proves it wrong, or whose result isn't valid, is made again before it fails:** with its
  inputs the other way round, then with a fuzzy value of ten times their largest tolerance, then a thousand times, then
  with each crossing near a vertex given a vertex of its own, then with several tools taken in turn, then with the seams of
  its curved faces moved away from where they cross. A retry that passes is the result, with the warning
  `boolean.retried-with-inputs-swapped`, `boolean.retried-with-fuzzy-tolerance` (which names the value),
  `boolean.retried-with-separate-crossing-vertices`, `boolean.retried-one-after-another` or `boolean.retried-with-seams-turned`: in
  `Diagnostics` from `Add`, `Subtract` and `Intersect`, and on the object made by them and by the operators
  (`Warnings`).
  A retry is checked as the first attempt was, at the fuzzy value you asked for (none by default), so a fuzzy value
  that only hides what was wrong doesn't make it a success.
- **A Boolean whose result's exact edges' tolerance grew far past its inputs' says so** with the warning `boolean.tolerance-grown`
  (kernel decision 2955), naming both tolerances: its faces meet, and its volume and area are sure, only to within it.
  Nearly coincident inputs make such results (two spheres of radius 100, 1e-3 apart: 5e-4 from 1e-7). It's in
  `Diagnostics` from `Add`, `Subtract` and `Intersect`, and on the object made (`Warnings`), as the retries' warnings are.
- **A Boolean that had to be made again to close its faces says so** with the warning `boolean.made-again-closed`
  (kernel decision 3022): its first result's faces had more gaps in their boundaries inside a vertex's tolerance than
  its inputs' had, so the kernel made it again with its crossings held apart, up to four ways, each checked and measured,
  which can take a minute on smooth parts. The message counts the gaps and says whether that closed them. A face crossed
  almost tangentially, as a thin band grazing a curved face, is the usual cause; moving it clear, or overlapping it
  decisively, avoids it. It's in `Diagnostics` from `Add`, `Subtract` and `Intersect`, and on the object made
  (`Warnings`). Its value `exact` says without the words whether the result can be trusted as fully as a Boolean that was
  never made again (kernel decision 3088): 1 where one of those ways is the result and its faces have no gap at all,
  0 where the first result stands or gaps remain. The value describes the Boolean as the kernel made it, from the
  inputs as given (or with their spheres turned, where `boolean.retried-with-spheres-turned` says so). Where the part
  is made again after it (with its spheres turned, or because its own check found it wrong), it can carry more than
  one of these warnings, so trust `exact` 1 only where none of them says 0. It also carries `gaps` (the first
  result's), `input-gaps` and `gaps-left` (the result's):

  ```csharp
  bool doubtful = part.Warnings.Any(d => d.Code == BooleanDiagnostics.MadeAgainClosed
      && !(d.TryGetValue("exact", out double exact) && exact == 1));
  ```
- **A Boolean whose result's faces don't close fails,** even where every point of it is near where it should be: the
  faces then bound no definite solid, and its volume depends on where it's measured from. It's made again first, as
  above, and fails with `kerf.invalid-result` only if nothing closes it; `TryGetInvalid` gives what was made. This is
  checked only where surfaces nearly touched (a result's tolerance over 1e-5, 64 faces or fewer). A gap inside a
  vertex's tolerance isn't one: `Volume`, `Area` and the check read a face's boundary straight across it, as the
  mesh does.
- **`Volume`, `Area`, `Center` and the moments are right to their precision, or throw:** each face that isn't a plane,
  cylinder, cone, sphere or torus is checked against an integration ten times finer, and a figure that can't be
  confirmed throws `ModelingException` with `measurement.accuracy-unconfirmed`, naming the face and why. It's rare: one measure
  in about 1,600 over OCCT's test shapes, at a precision far tighter than these use. They are shorthands of
  `part.Measure()`, which returns the mass properties as a `Result` and that failure as a failed one.
  Where an operation grew an edge's tolerance (a split or Boolean of a small part, an import), the faces are closed
  across it, from their boundaries to the edge's curve, so the figures are those the edges bound, whatever point they're
  taken about (Kerf decisions 3407 and 3408).
- `part.IsValid` checks any shape, as build123d's `is_valid`. Check what you import.
- **An object carries its warnings.** What an operation warned of is on its `Result` (`Diagnostics`) and on the object
  it made (`Warnings`), the same warnings; an object made from warned objects carries theirs too, earlier steps first,
  each once, so the last part of a model says what the steps that made it warned of. That holds where each step was
  given objects: an object converted to a kernel `Shape` before a call (parts given to an `IEnumerable<Shape>` overload)
  is a kernel shape there, and its earlier warnings stay on the object, not on what is made. `WarningHistory` gives them
  as a tree: `Own`, the step's (empty where it warned of nothing), and `Inputs`, the steps before. A warning names the sub-shapes it was about when it was raised,
  which a later step may have cut away. A mesh carries its own (`ViewerMesh.Warnings`, `Tessellate`'s result).
  **A warning with nowhere to go is thrown:** a measure, a point or a kernel shape can't carry one, so where one warns
  (the volume of a mesh with a triangle turned round), it throws the warning as a `ModelingException`, never a figure
  given without it.

```csharp
var mesh = part.Tessellate(0.005, Angle.FromRadians(0.5));
foreach (Diagnostic w in mesh.Diagnostics)
    Console.WriteLine($"{w.Code}: {w.Shapes.Length} shapes");   // mesh.deflection-exceeded: 1 shapes
var cut = part - hole;
foreach (Diagnostic w in cut.Warnings)                          // the Boolean's warnings, and part's and hole's
    Console.WriteLine(w);
```

`Tessellate`'s first number is relative to each edge's size, not a distance: 0.005 on an edge 40 long allows 0.1 to 0.4,
depending on the size of the whole part.
To mesh to a distance in the model's units, use `part.Triangulate(0.005)`.

### How sure a stated figure is: Figure and FigureBasis

A report that states how far a result is from what was asked (a patch's `Deviation`, a loft's `PairingDeviation`, an
opening's `Gap`) gives a `Figure`: the number, `Value`, and how it was obtained, `Basis` (a `FigureBasis`). Read the
basis before you trust the number:

- `Exact`: exact by construction, up to rounding (a closed form; nothing moved, so 0).
- `Proved`: an upper bound proved over the whole result, its rounding counted: the truth is no more than the value.
  Nothing says this yet. Kerf's existing proofs are being audited for rounding first, and until then their figures say
  `Measured`.
- `Measured`: the largest a dense measure found, on every knot span of every curve and surface involved, with every
  local peak that could reach the largest refined (each report's documentation says its floor). It is checked, but it
  isn't a guarantee: a feature narrower than the samples could be missed.
- `AtLeast`: the largest a coarser search found (even samples, a fixed grid, a capped count, only the largest peaks
  refined). The true largest may be larger.
- `Estimate`: a heuristic or a ratio of sampled figures, an indication only.

`IsBound` is true only for `Exact` and `Proved`. `Max` gives the larger of two figures on the less sure basis, as the
figure of a whole from its parts'. `default(Figure)` states nothing (`IsStated` false) rather than an exact 0.

```csharp
Figure off = roof.Report.Deviation;           // the Coons roof of "Patches" above
Console.WriteLine(off);                       // 0 (Measured): the largest found, not a bound
if (off.IsBound && off.Value <= 1e-6) { /* a promise */ }
else if (off.Basis is FigureBasis.Measured && off.Value <= 1e-6) { /* checked densely, not proved */ }
```

An edge's tolerance (how far its 3D curve may be from each of its faces) is checked by a proof where the kernel can
model the edge's curves and its faces' surfaces, so the assurance layer can state it `Proved` (or, where a point lies
beyond it, `AtLeast` that distance: the tolerance understates). Modelled: lines, circles, ellipses, hyperbolas,
parabolas, B-spline and Bézier curves (rational or not, periodic or not) and offset curves; planes, cylinders, cones,
spheres, tori, B-spline and Bézier surfaces (periodic or not), surfaces of extrusion and of revolution, and offset
surfaces. An edge on any other kind, or one the proof can't settle within its budget (a tolerance whose margin is under the
rounding, the neighborhood of a cusp of an offset), keeps the tolerance as `Measured`.

Diagnostic values stay plain numbers (`deviation`, `gap`, `largest`) and carry no basis: where a report states the same
figure, read its basis there. A figure evaluated at a point, or at a few named points (a bridge's `Gap` at its end, a
patch's `PointDeviations`), stays a `double`: there is nothing to sample, and its basis would always say exact. A
smallest figure (a sweep's `TightestRadius`) stays a `double` too, as `Proved` and `AtLeast` read the other way round
for it.

**A measured figure covers its own rounding** (decision 3515). Every `Measured` figure is the largest the measure found
plus an allowance for the rounding of the points it was taken between: 32 ε of the largest coordinate of what was
measured (its poles, or its box) plus 8 ε of the figure itself, ε = 2⁻⁵². Near the origin that is invisible (a 100 mm part:
about 7e-13 mm); 1e6 mm from the origin it is about 7e-9 mm, the size of the rounding there. So an exact result far from
the origin states a few nanometres, not 0, and another measure of the same thing at the same places, which rounds as
much, doesn't read more than the figure for rounding alone. (Measured is still not a proof: a feature narrower than the
samples can be missed.) Your own measures can use the same rule: `Figure.Measured(largest, scale)` states a figure through it, and
`Figure.RoundingAllowance(largest, scale)` is the allowance alone. A curvature figure's rounding grows with how short
its spans are and how slowly its curve runs (a second derivative over a span's length squared, or over the speed squared
where a short bridge weight crowds its poles), so its allowance is larger there: a bridge with a weight of 0.01 states its
largest curvature with an allowance of order 1e-10 per mm where a weight of 1 states 1e-11.

```csharp
var far = Figure.Measured(0, 1e6);              // 7.1e-09 (Measured): rounding at 1e6 mm from the origin
double near = Figure.RoundingAllowance(0, 100); // 7.1e-13 mm for a part within 100 mm of the origin
```

Since 0.13.0 every figure that was `AtLeast` because its sampling was coarse is `Measured` (decision 3516): projected and
section curves, the loft's pairing, rail, centerline, overshoot and moved-section figures, a bridge's largest curvature
and a network surface's deviations and ripple. Two stay `AtLeast`, and say so: an opening's gap where sewing's sampling of
an edge was capped (its message says "at least: its sampling was capped"), and an edge's distance from its faces where a
point was proved beyond its tolerance (the distance proved reached, a lower bound by nature).

### Tolerances: the size rule, scopes and overrides

Every default tolerance in Kerf.Modeling comes from one rule per type of operation (decision 3700):

```text
tolerance = max(Floor, 50 ε × largest coordinate, min(PartFactor × part size, FeatureFactor × feature size))
```

The **feature** is what the operation makes: a fillet's radius, a sweep's reach from its path, a patch's loop, an offset's
thickness. The **part** is what it is made on: the solid filleted, its box's diagonal. With the part factor a hundredth of
the feature's, an ordinary 100 mm part is fitted to 1e-5 mm by the part term, and only a feature under a hundredth of the
part tightens that. The **floor** keeps small parts above what the kernel resolves; the **numeric floor** (50 ε, about
1.1e-14 of the largest coordinate) keeps parts far from the origin above what doubles resolve. There is **no ceiling**: a
10 m part's default is large, and a default over 1e-3 mm comes with the warning `modeling.tolerance-large`
(`ModelingTolerances.WarningThreshold`), unless the result shows it didn't need it (decision 3725). A patch states a
`Measured` deviation, so a large patch is warned of only where its deviation is past 1e-3 mm too: a 200 mm plane patch,
given 2.8e-3 mm, reaches 2.8e-14 and says nothing. A network, projected or section curve states a `Measured` figure too
(since decision 3516), so it is judged the same way. Every operation that states no deviation (fillet, chamfer, sweep,
loft, offset, sewing) is warned of past the threshold as before, and so is any failure. A tolerance given is
never warned of. The warning names the deviation reached, and carries it as the value `deviation`.

```csharp
var large = Patch.Make(square200);                       // a plane, 200 mm across
// large.Value.Report.AppliedTolerance: 2.83e-3 mm (the feature term), over the threshold
// large.Value.Report.Deviation: 2.8e-14 (Measured): no modeling.tolerance-large
var curve = SectionCurve.Make(sphere, cylinder, new SectionCurveOptions { Near = near });   // faces over 100 mm
// curve.Report.Deviation: about 5.4e-08 (Measured): no modeling.tolerance-large
```

| Rule (`ModelingTolerances.…`) | Used by | Feature / part | Factors (feature, part), floor |
|---|---|---|---|
| `Sewing` | `Enclose`, `Sew`, `Openings` | the faces' diagonal / none | 1e-9, 1e-6 |
| `Fillet` | `Fillet` | the radius / the shape | 1e-5, 1e-7, 1e-7 |
| `Chamfer` | `Chamfer`: the guide kept to its edges where the chamfer is built again along them | the edges / the shape | 1e-9, 1e-9, 1e-7 |
| `Sweep` | `Sweep` | the sections' reach / path and sections | 1e-5, 1e-7, 1e-6 |
| `Patch`, `Network`, `Curve` | `Patch`, `NetworkSurface`, `ProjectedCurve`, `SectionCurve` | the loop's, network's or curve and faces' diagonal / none | 1e-5, 1e-6 |
| `Offset` | `Offset` (solids), `Hollow`, `Thicken` | the thickness / the shape | 1e-5, 1e-7, 1e-6 |
| `Loft` | the loft's inner fits | the sections' diagonal | 1e-9, 1e-7 |
| `Query` | `WithValue`, `ParallelTo`, box predicates, `IsInside`, `Touch`, `ConnectEdges` | what is queried | 1e-9, 1e-6 |
| `ExportDeflection` | STL, glTF, 3MF | the diagonal | 1e-5, 0.01 mm |
| `Search` | `FindMaximumFilletRadius`, `FindMaximumChamferDistance` | the size found | 1e-3, 1e-6 |

Booleans have none: they are exact.

**Overrides.** A tolerance given to a call always wins (`ModelFilletOptions.Tolerance`, `ModelOffsetOptions.Tolerance`,
`ModelLoftOptions.Tolerance`, `PatchOptions.Tolerance`, `ChamferOptions.Tolerance`, a query's `tolerance` parameter). Below that, a scope sets the rules
for a block of code, on its flow and in the tasks it starts, as `Cancellation.Use` does; other threads never see it:

```csharp
// A model in metres: fit and sew looser, and warn only past 0.01 mm
var metres = ModelingTolerances.Default with
{
    Fillet = new ToleranceRule(1e-5, 1e-6, 1e-6),
    Sewing = new ToleranceRule(1e-8, 1e-8, 1e-5),
    WarningThreshold = 0.01,
};
using (ModelingTolerances.Use(metres))
{
    var rounded = Operations.Fillet(part, edges, 50).Value;   // the scope's rule
    var fine = Operations.Fillet(part, edges, 50, new ModelFilletOptions { Tolerance = 1e-6 }).Value;   // the call's
}
```

A scope is an input the call doesn't show: an application that caches results by their arguments should
pass explicit tolerances rather than rely on one.

**What was applied.** A report says it: `PatchReport.AppliedTolerance`, `SweepReport.AppliedTolerance`,
`LoftReport.AppliedTolerance` and the others are an `AppliedTolerance(Value, Term)`, the term `Given`, `Floor`,
`NumericFloor`, `Inputs` (the inputs' own tolerances raised it), `Part` or `Feature`. An operation without a report
(fillet, chamfer, offset, hollow, thicken, sewing) states a default it applied in the info `modeling.tolerance-applied`.
What it states is the tolerance asked of the operation's fits, not a bound on the result: an offset's or hollow's section
edges, which the kernel's intersections make, may reach more (about 4.5e-5 on B-spline faces), and state that as their
own tolerances (decision 3710). A result's own figures (a report's `Deviation`, an edge's `Tolerance`) are what it reached:

```csharp
var made = Operations.Fillet(box, edges, 1);
if (made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.ToleranceApplied) is { } info)
    Console.WriteLine(AppliedTolerance.From(info));   // "1.73E-06 mm (the part term)" for a 10 mm box
```

### How sure is a result: assurance and Verify

Every object carries how sure it is, `shape.Assurance` (a `ShapeAssurance`), the way it carries its warnings: the
class of the step that made it, from what that step already worked out, and its inputs' (decisions 3430 to 3432).
Reading it costs nothing.

| Class | Means | Made by |
|---|---|---|
| `Exact` | exact by representation, up to rounding | primitives of lines, planes, conics and quadrics; an untapered, unfused extrusion along a line (a tapered one, one up to a shape, or two halves fused, state nothing: Unverified); a revolution; the flat faces `FindRegions` and `FillOutline` make of lines and arcs that meet to rounding (below); rigid moves and a uniform scale (its figures scaled) |
| `Proved` | every figure exact or proved, rounding counted | `Verify()` of a Boolean, an import or a sketch made from curves whose edges it proves |
| `Measured` | its figures are the largest a dense measure found (every knot span, every peak refined): **checked, not guaranteed** | Booleans (their new edges' tolerances as measured), patches, Gordon networks, fillets by a radius law, a radius to an end radius, or radii that differ between the edges (their rounds against the surface the ball sweeps), lofts without rails (their figures measured on every span, decision 3516) |
| `Unverified` | a figure coarser than that, or none stated | lofts with rails (a rail's `Strain` is an estimate), imports until verified, sketches made from splines or from curves that only nearly meet, until verified, and every operation that states no figures yet (fillets of one radius, chamfers, offsets, sweeps, sewing) |

The class is the weakest of the step's own (`StepClass`, with its `Reason`) and its inputs' (`Inputs`): a Boolean of an
imported part reads `Unverified`. A step's figures are in `Faces` (a `FaceFigure` per face that isn't exact: its
`Deviation`, a `Figure` with its basis, and what it is measured `Against`), its tolerances in `Tolerances` (each an
`AppliedTolerance` naming the term of its rule that set it) and the checks it passed in `Checks` (each an
`AssuranceCheck`: the code it refuses with and whether it is `Proved`, `Measured`, `Sampled` or a `Refutation`, a check
that can only find the result wrong). A kernel shape passed where an object goes (a face selected from a part, an imported
face) carries no class, so the result reads `Unverified` however exact the operation: pass the object itself (the
`Rectangle`, the `Line`, the `Part`) to carry its class on. Nothing reads surer than its weakest input: copies, moves,
labels and colours keep the class; a matrix or spline transformation states nothing and reads `Unverified`.

**A sketch made from curves** (`FindRegions`, `FillOutline`; decision 3769) is judged by the faces that came out against
the curves given. It is `Exact` where every edge is a line or an arc lying all along lines or arcs given, ends at its
corners, lies in its flat face, and has no tolerance above the default 1e-7, each to rounding (50 ε of the coordinates, a
wide arc's centre and radius among them, and 1e-9 at most), not to a tolerance. So a gap past 1e-9 that the operation closes
makes it `Unverified`, and on a sketch of 10 at the origin one past 1.1e-13 does. So do a spline, a loose curve, and a curve
so near an edge (2e-6) that it may have been taken as it, with a `Reason` saying which. Where its edges are still pieces of the curves given, `Verify()` proves them and reads `Proved`;
where they were made anew (a gap in a side bridged, a spline's pieces joined again) it stays `Unverified`.

**A wrapper** (`new Part(solids)`, `new Sketch(faces)`, `new Curve(edges)`, `new Assembly(parts)`; decision 3770) is as sure
as the least sure of the objects its shapes came from. An assembly has the objects; the others are told by the list, so
pass the selection itself: `new Part(part.Solids())`, or `a.Solids().AddRange(b.Solids())` for several. A shape picked out
of a list, or a list made afresh (`[solid]`, LINQ's `Select`), has lost its object and reads `Unverified`, as one from
elsewhere does. The same goes for a list of edges given to `FindRegions` or `FillOutline`: `circle.Edges()` carries the
circle's class.

`Verify()`'s `Reason` says what is missing where an input holds the class down (decision 3771): "an extrusion: exact by
representation; no surer than what it was made from: …", with that input's own reason.

```csharp
var drilled = new Box(20, 20, 10).Subtract(new Cylinder(4, 30)).Value;
Console.WriteLine(drilled.Assurance.Class);          // Measured: the Boolean's section edges as it measured them
var audit = drilled.Verify();                        // the independent audit, only when asked; cached
Console.WriteLine(audit.Value.Class);                // Proved: every edge's distance from its faces proved
foreach (var edge in audit.Value.Edges)
    Console.WriteLine(edge.Distance);                // "1.0E-07 (Proved)" ...
```

**The general checks** (kernel decisions 3795 to 3799). Besides an operation's own checks, a few that suit any result are made
on what the outermost operation gives:

| Code | Looks for | If found |
|---|---|---|
| `kerf.outline-open` | a face whose outline doesn't close | the operation fails, with the shape attached (`TryGetInvalid`) |
| `kerf.tolerance-grown` | edges or corners looser than a thousandth of the part's size and than ten times those of what it was made from | a warning |
| `kerf.faces-cross` | two faces of one solid that pass through each other, at least one of them new (which `Validate()` passes); each solid is asked by itself, and faces that share a corner, or that came as they were from one part, aren't asked, which the check's `Note` says; `kerf.crossing-undecided` where it can't be told | the operation fails, with the shape attached; undecided, or in a sheet that bounds no solid, a warning |
| `mesh.volume-mismatch` | a mesh that holds more or less than its deflection allows; asked when the part is meshed | a warning on the mesh |

A fault that what you gave already had is a warning, not the operation's failure. For a crossing, Kerf looks for one in what you gave: at the place, near it (within a tenth of the part's size), or anywhere between
the same two faces or what became of them. One it finds nowhere there is the operation's, and refused; where whose it is can't be told, it is a warning too. So a crossing your part had that was too shallow to see,
and that an operation makes deeper, can still be laid to the operation.

**Shallow crossings can be missed**, as Kerf looks for them with a mesh. A box's corner coming out of a face is seen at 1/333 of the part's size and missed at 1/1,000; a ball or a ring coming out of a flat face is
first seen somewhere from 1/10,000 to 1/1,000. Flat faces through flat ones, and a round wall through a face along its length, are seen at a millionth. One that is found, but no deeper than ten times the
looseness of the two faces' edges, is the warning `kerf.crossing-undecided`: the two may only touch.

`Assurance.Checks` lists those
passed, each with a `Note` of what it left out, if anything, and `Assurance.NotChecked` the rest, each an `AssuranceNotChecked` with a `Reason` and a `Kind`: `NotRun` (nobody looked),
`Undecided` (Kerf looked and couldn't tell) or `NotNeeded` (how the shape was made can't give the fault: a box, a wedge,
a cylinder, cone, ball or ring, whole or swept from 1° to 359°, a rectangle, circle or ellipse, and a straight extrusion of one of those three, at sizes from 0.001 to 100,000; and, for `kerf.faces-cross` alone, any other straight extrusion of flat faces, text for one, whose outlines were checked). One that found something is
in neither: the part's `Warnings` say it. A rigid move or an even scale keeps its part's lists; a shape no operation made
(`new Part(solid)`) has all of them `NotRun`, and so has an assembly, which only holds objects that each say their own.

```csharp
var bracket = new Box(20, 20, 10).Subtract(new Cylinder(4, 30)).Value;
foreach (var check in bracket.Assurance.Checks)
    Console.WriteLine($"{check.Code}: passed ({check.Basis})");
foreach (var check in bracket.Assurance.NotChecked)
    Console.WriteLine($"{check.Code}: {check.Kind}, {check.Reason}");
```

**`Verify()`** proves every edge's distance from its faces (Taylor models, decision 3434) where it models the curves
and surfaces (the kinds listed under "How sure a stated figure is" above), measures the rest on every knot span (and says so: `modeling.assurance-downgraded` gives how many edges
weren't proved and why, a near-tangent section, a surface the proof doesn't model, a spent budget), and measures every face figure again by other code. It covers every edge of the shape that bounds a face with a surface and has a 3D curve; an edge on no face (a wire),
one with no 3D curve or whose faces have no surface (an STL mesh's), or one with nothing that can be measured (a range at
the kernel's infinity, a curve on a face that isn't there) can't be audited, and then a Boolean or an import keeps
its class as made, saying why; a degenerated edge (a pole) is audited at its vertex. Every edge end (of its 3D curve and of
its curves on faces, a seam's both) and a degenerated edge along its length are checked against their vertex's tolerance.
An edge or vertex past its tolerance by more than rounding (a millionth of it and 50 ε of the largest coordinate) is
understated; past it by less, it reads `Measured`, not `Proved`. A figure measured again by other code (a face's) is
allowed 1e-9 of the part's size besides, as two measures differ; and a shape the kernel's check finds invalid reads
`Unverified` (`modeling.assurance-invalid`). It upgrades what
it settles (a Boolean or an import with every edge proved: `Proved`; a figure stated "at least" and now measured
densely: `Measured`) and is loud about what it refutes: a figure found understated, or an edge proved further from a face
than its tolerance, is the warning `modeling.assurance-understated` and makes the class `Unverified`. An operation that
states no figures stays `Unverified`: its edges being right doesn't show its faces are. It costs about the operations
that made the shape again, hears `Cancellation.Use`, and is cached on the object; `Assurance` itself never changes. Its
edges are proved side by side on the machine's threads (each edge's figure in its own place, so the result is the same on
any number of threads); on a large import most of the time is a few edges whose tolerance is their own largest distance,
each proved down to rounding before it is read `Measured`.

**Requiring a class.** In an `AssuranceOptions.Use` scope, an operation whose result is weaker than `Require` is refused
with `modeling.assurance-below-required` (values `class` and `required`) instead of returned; only the outermost
operation is judged, and a result holding kernel shapes (a list of wires, a record of edges) is judged Unverified. **A bare constructor isn't judged** (`new Patch(…)`, `new Box(…)`: its object isn't complete when
its step ends); its `Make` form is (`Patch.Make(…)`, a `Result` refused as any operation's), so under a requirement use
`Make`:

```csharp
using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Measured }))
{
    var cut = box.Subtract(hole);                    // Measured: returned
    var rounded = Operations.Fillet(box, edges, 1);  // Unverified: a failure, modeling.assurance-below-required
}
```

**For an application.** Show the class beside each result (none for `Exact`, a check for `Proved`, "≈" for
`Measured`, an amber "?" for `Unverified`), and the figures with their basis in words: "≤ 1.2e-6 mm, proved", "1.2e-6 mm,
largest measured", "≥ 3e-4 mm, at least", "about 2e-5 mm, estimate". Never word `Measured` as guaranteed. A verified
assurance is the application's to keep: Kerf doesn't persist it (BRep and STEP carry no assurance), so an imported shape
reads `Unverified` again when read again, until verified.

## 7. Meshing

Two ways in. For a quick look, the modelling layer's `Triangulate`:

```csharp
var mesh = rounded.Value.Triangulate(0.05);   // linear deflection 0.05, angular 0.2 rad
// mesh.Faces[i].NodePositions, .Normals, .Triangles; mesh.Edges[i].Positions; in the order of Faces() and Edges()
```

`Triangulate` throws `ModelingException`, with the mesher's diagnostics, if the shape can't be meshed. **When meshing might fail, or you
need to know which faces did, use the kernel's mesher,** which returns a `Result`:

```csharp
using Kerf.Meshing;

Result<Kerf.Meshing.ShapeMesh> result = part.Shape.Mesh(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) });
if (result.IsFailure) Console.WriteLine(result.Error);           // mesh.failed: why
foreach (var d in result.Diagnostics) Console.WriteLine(d);      // mesh.faces-not-meshed: which faces were left out
var m = result.Value;                                            // NodePositions, Normals, Triangles, Faces, Edges
```

- **Deflection is a distance in the model's units,** the most a triangle may be from the surface. Pick it from the
  part's size: `MeshOptions.For(part.Shape)` gives 0.1% of the bounding box's diagonal. Where the box isn't known (a
  damaged face, whose box is the whole space: `part.CheckedBounds()` says so), it takes 0.1% of the box measured from a
  fine mesh (`ShapeBoxKind.Measured`, a size to within its `Tolerance`), of a box that holds the part, or of its edges'
  extent, and warns `mesh.deflection-estimated`; where neither has a size it throws
  `mesh.deflection-unknown`, so give tolerances. `Renderer.DefaultMeshOptions` does the same as a result. A tiny deflection on a
  large part asks for millions of triangles. `MeshOptions.MaxTriangles` (10 million by default) refuses a mesh it
  expects to go past the limit, as `mesh.too-large`.
- `MeshOptions { IsRelative = true }` makes the deflection a proportion of each edge's size, as OCCT's relative mode.
- **A closed solid's mesh is closed, wherever it is placed** (the kernel's decision 2704): the faces either side of an
  edge share its points (`m.PointPositions`, and `m.ToPointTriangleArray()` for the triangles on them), and a part
  moved or turned meshes as it does where it was drawn, moved, the same triangles.
- Exports mesh for you: `ExportStl`, `ExportGltf` and `ExportThreeMf` take a `LinearDeflection`, the most a facet may stand
  off the surface in millimetres, and an `AngularDeflection` (0.01 and 0.1 rad by default; before 0.10 the tolerance was
  relative to each edge's size). A mesh you have made already is written as it is with the kernel's writers
  (`Kerf.Exchange.Stl.Write(mesh, stream)`, `ThreeMf.Write([ModelNode.Part(mesh, "name")], stream)`).
- **A mesh further from the surface than the deflection says so,** with the warning `mesh.deflection-exceeded`:
  every face's mesh is bounded once made, whatever its surface (planes, spheres and cylinders exactly, other surfaces by
  a grid's points plus the interpolation's error from their second derivatives, proven from the poles on B-splines and
  Béziers, sampled on offsets and said so), spheres and tori are refined as
  they're meshed until they keep to it, and a face whose bound is past it is left as it is and named, the bound, the
  furthest point measured and the tolerance in the warning's values `largest`, `measured` and `tolerance`, and
  `proven` 1 where a point is proven past the tolerance (the mesh is off) or 0 where the bound alone couldn't confirm
  it within (it may be). A B-spline
  extrusion meshed at 0.001 mm is 0.0107 mm off, and the warning says so. The
  exports give it in their results' `Diagnostics`; `Triangulate` and `TriangulateTree` on their meshes' `Warnings`,
  `Tessellate` on its result (section 6); the kernel's `Mesh` in its `Diagnostics`, with the faces in `Shapes`.

```csharp
using Kerf.Meshing;   // Mesh, MeshOptions
Part rod = new Cylinder(10, 40);
Part pin = Fillet(rod, rod.Edges().GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
var meshed = pin.Shape.Mesh(new MeshOptions { LinearDeflection = 0.005, AngularDeflection = Angle.FromRadians(0.5), IsRelative = true });
foreach (var d in meshed.Diagnostics) Console.WriteLine(d);               // warning mesh.deflection-exceeded: Face 2 is … 1.032 times the deflection
```

## 8. Import and export

```csharp
using Kerf.Exchange;   // the write options, ReadLimits, LengthUnit
Exporters3D.ExportStep(part, "part.step");
Exporters3D.ExportStl(part, "part.stl", new StlWriteOptions { LinearDeflection = 0.01 });     // millimetres
Exporters3D.ExportGltf(part, "part.glb", new GltfWriteOptions { Binary = true });
Exporters3D.ExportThreeMf(part, "part.3mf");
Exporters3D.ExportBrep(part, "part.brep");

Result<ModelShape> step = Importers.ImportStep("part.step");     // assemblies, labels and colours
Result<ModelShape> brep = Importers.ImportBrep("part.brep");     // a Part, Sketch or Curve by what it holds
Result<ModelShape> mesh = Importers.ImportStl("part.stl", LengthUnit.Millimeter, new ImportOptions { Limits = new ReadLimits { MaxTriangles = 1_000_000 } });
```

An STL is measured, cut and joined as a solid is. Its `Volume` is the volume its triangles enclose,
exactly for them, and `Area`, `Bounds()` and `Center()` read them too; in a Boolean it takes part as the solid of flat
faces its triangles bound, its flat triangles merged into one face each, and `Operations.MeshToSolid` gives that solid
as a `Part` to keep (an STL's sketch refuses the sketch algebra, whose result would be a sketch holding a solid: take
the part, or the shape's `Cut`). A mesh that bounds no solid is refused saying why, never measured as 0 or cut quietly wrong:
`mesh.open` (a hole), `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate` (a triangle of no area),
`mesh.self-intersecting` (always checked, exactly), `mesh.nested` (a piece inside another facing the same way) or `mesh.limit-exceeded` (about 500,000 faces by default, set by
memory: `MeshSolidOptions.MaxMemoryBytes`). Triangles wound the wrong way are turned round and warned of (`mesh.flipped`,
`mesh.inside-out`) in the operation's `Result`. A mesh of 100,000 triangles that don't merge (a scan) takes a few
seconds to make a solid and cuts slowly for now; a mechanical part's flat faces merge and cut quickly.

```csharp
ModelShape stl = Importers.ImportStl("bracket.stl").Value;
double volume = stl.Volume;                                       // throws ModelingException (mesh.open) if it has a hole
Result<Part> holed = Operations.MeshToSolid(stl).Value.Subtract(new Cylinder(2, 100));
```

An open surface has no inside to print: `ExportStl` and `ExportThreeMf` write it as it is and warn,
`exchange.surface-not-closed`, naming the part and how many of its faces enclose nothing. `ExportGltf` gives such faces a
material drawn from both sides (`doubleSided`), as a viewer otherwise shows them from in front only.

STL and 3MF hold a mesh's points in single precision, about seven digits: a kilometre from the origin a point is moved by
up to 0.05 mm. Where that is more than the deflection asked, `ExportStl` and `ExportThreeMf` warn,
`exchange.precision-lost`, saying how far the points were moved: write the part near the origin, or as STEP, which keeps
every digit. The same goes for one part of two pieces a kilometre apart: write each to a file of its own. STL has nowhere to
keep a placement, so it warns of a part placed far off too; 3MF writes a part's own placement apart. `ExportGltf` writes a
part far from its origin about a point near it, its node holding the way back, and gives solids far apart a node each; it
warns only of a solid too long for its deflection.

A closed part's mesh is written closed, wherever it is placed: in 3MF the faces share their edges' vertices, so a
slicer reads it as one watertight mesh; in glTF and STL a vertex shared by faces has the same coordinates in each (since
0.5.1, and for parts placed after a Boolean of moved parts since 0.10). `ExportStep` and `ExportThreeMf` in inches write
inches, the model's millimetres converted (before 0.10 they wrote the millimetres labelled as inches). A STEP file read
names the units it declares, and warns of a part that declares none (`exchange.unit-missing`, naming it).

Every exporter and importer returns a `Result`, and every importer a `Result<ModelShape>`: a `Part`, `Sketch` or
`Curve` by what was read (an STL's triangles are a sketch of one face), or an `Assembly` where it has children. Each
takes an `ImportOptions` (the `ReadLimits`, and for STEP a `Name` for the data in its messages) and the cancellation
token last. A missing folder or file is `DirectoryNotFoundException` or `FileNotFoundException`, as everywhere in .NET;
data past the limits (size, nesting) fails with `exchange.limit-exceeded`. A STEP import that had to leave entities out, a
reference to something that isn't in the file say, succeeds with a warning in its `Diagnostics`
(`exchange.entity-skipped`) that names them. A face that loses one of its bounds that way is left out and named with
them, never imported as its whole surface (since 0.11); so is a curve, point or surface placed straight in a shape
representation, which STEP readers don't read outside a geometric set. One that reads nothing at all, from data that parsed (no product or shape
representation in it, every entity of a type Kerf doesn't support, or every part lost), fails with
`exchange.nothing-done` (the kernel's `ExchangeDiagnostics.NothingDone`), saying which, with that warning beside it: an empty model is
never a success (since 0.10).

A STEP import checks the faces it may have read wrongly: those its healing changed (a seam added, a wire reversed, an
edge fixed), those with a vertex off its edge's curve, and slivers bounded by two edges or fewer. Where one is invalid, the import succeeds with the warning
`exchange.invalid-face`, which says how many faces and which STEP faces they were read from. The model holds them as
read. To refuse such a model, test for the code (the kernel's `ExchangeDiagnostics.InvalidFace`); to check every face, which costs
about a fifth of a read, read the shape's `IsValid`:

```csharp
using Kerf.Exchange;   // ExchangeDiagnostics
Result<ModelShape> step = Importers.ImportStep("part.step");
if (step.Diagnostics.Any(d => d.Code == ExchangeDiagnostics.InvalidFace))
    throw new InvalidDataException(step.Diagnostics.First(d => d.Code == ExchangeDiagnostics.InvalidFace).Message);
```

A STEP import states honest edge tolerances (since 0.13). Each edge's tolerance says how far its curves on faces may
lie from its 3D curve; files and the healing often state less than that. The import measures every edge on every knot
span of its curves and says what it found, in its `Diagnostics`:
- `exchange.tolerance-raised`: edges stated less than they lie off, and were raised to 5% over the measure (`count`,
  `ratio`, the worst measure over the tolerance stated, and `largest`, in mm). The model is right; the file wasn't.
- `exchange.tolerance-understated`: the same, past the read's largest tolerance (`limit`), so left as read. Measures,
  Booleans and fillets near those edges may be wrong by as much.
- `exchange.tolerance-grown`: tolerances past the read's largest came out of the read (`largest`, `limit`).
- `exchange.curve-off-edge`: edges whose curves on faces aren't held to their 3D curves at all (not SameParameter), so
  their tolerance says nothing (`count`, `faces`, and `largest`, the furthest at the same parameter). `ImportStep`
  heals what it reads, which leaves only curves further off than ten times their edge's size and 1 mm, rather than
  state such a tolerance; the kernel's `Step.Read` with `StepReadOptions { Heal = false }` leaves every curve the file
  gives so. The shape checks invalid.
- `exchange.curve-on-face-missing`: edges with no curve on a face they bound that isn't a plane (`count`, `faces`):
  files that give only 3D curves, read by `Step.Read` with `Heal = false`. The shape checks invalid.

```csharp
using Kerf.Exchange;   // ExchangeDiagnostics
Result<ModelShape> read = Importers.ImportStep("part.step");
foreach (Diagnostic d in read.Diagnostics.Where(d => d.Code == ExchangeDiagnostics.ToleranceRaised))
    if (d.TryGetValue("largest", out double largest) && largest > 0.01)
        Console.WriteLine($"edges up to {largest} mm off their faces: {d.Message}");
bool trusted = !read.Diagnostics.Any(d => d.Code == ExchangeDiagnostics.ToleranceUnderstated
                                       || d.Code == ExchangeDiagnostics.CurveOffEdge
                                       || d.Code == ExchangeDiagnostics.CurveOnFaceMissing);
```

**Async forms.** Every importer and exporter, and `ExportDxf.Write`, has an async form named `…Async`, taking a
`CancellationToken` and returning a `Task<Result>` or `Task<Result<…>>`; so do the kernel's readers and writers
(`Step.ReadAsync`, `Stl.WriteAsync`, `Svg.WriteAsync`, `Png.WriteAsync`, `Font.ReadAsync` and the rest). Only the I/O
is asynchronous: parsing and building a file are CPU work, which Kerf doesn't hide in a task.

```csharp
Result<ModelShape> read = await Importers.ImportStepAsync("part.step", cancellationToken: token);
Result written = await Exporters3D.ExportStepAsync(part, "part.step", cancellationToken: token);
```

- A reader reads the whole file or stream into memory without blocking a thread, then parses it on the thread the
  read finished on. In a UI, call it inside `Task.Run` to keep the parsing off the UI thread.
- A writer builds the file in memory on the calling thread, then writes it without blocking one, and flushes the
  stream. Nothing is written if it fails.
- The results, diagnostics and bytes are the synchronous forms'. The cost is memory: the file's bytes, held while it
  is parsed (STEP's synchronous reader parses as it reads) or before it is written. For the largest STEP file of
  OCCT's test data, 22 MB, that is 22 to 26 MB more allocated beside the 2.3 GB that reading it allocates.
- A missing file or folder, or a unit that isn't a length, throws before the task starts, as the synchronous forms
  throw; a cancelled token cancels the task.

### Drawings: hidden lines and SVG

build123d's `ExportSVG` class isn't ported (`ExportDxf` is, below), but the kernel's `Kerf.Drawing` does the same job: a hidden-line
projection of any shape through a camera, written as SVG with the hidden lines in their own dashed layer.

```csharp
using Kerf.Drawing;

Result<LineDrawing> drawing = part.Shape.ProjectLines(Camera.Isometric);   // or Top, Front, Right, Camera.LookAt(...)
using (var file = File.Create("part.svg"))
    Console.WriteLine(Svg.Write(drawing.Value, file));                       // a Result

string front = Svg.WriteToString(part.Shape.ProjectLines(Camera.Front).Value,
                                 new SvgOptions { IncludeHidden = false, Margin = 2 });
```

- The page is full size in millimetres with a 5 mm margin unless `SvgOptions` says otherwise (`PageWidth`,
  `PageHeight`, `Scale`, `Unit`, `VisibleStyle`, `HiddenStyle`, `Background`).
- `DrawingOptions` chooses the method (exact, or the faster polygonal one) and whether hidden lines are computed at all.
- `new DrawingOptions { IncludeSeams = false }` leaves out the seams, such as the line up a cylinder's side.
- `DrawingOperations.ProjectLines(shapes, camera)` draws several shapes together, each hiding the others' lines.
- OCCT's exact hiding occasionally draws a line visible behind the part or hidden with nothing in front.
  `new DrawingOptions { CheckVisibility = true }` checks each line by its sight line to the eye; a drawing it finds
  wrong is a failure, `drawing.visibility-wrong`, and `TryGetInvalid` still gives you the drawing. A covered line that
  lies on one rightly visible draws the same, so it passes. The check is off by
  default because it adds about a fifth to a drawing's time.

### DXF: for other CAD programs and laser cutters

`ExportDxf` is build123d's `ExportDXF`: layers with colours, line types and weights, then shapes or drawings on them.

```csharp
using Kerf.Exchange;   // LengthUnit
using Kerf.Drawing;    // ProjectLines, Camera
// A sketch's outline to cut, and a hole's to engrave, in millimetres
Result written = new ExportDxf(new DxfWriteOptions { Unit = LengthUnit.Millimeter })
    .WithLayer("cut", ColorIndex.Red)
    .WithLayer("engrave", ColorIndex.Blue, lineWeight: 0.25)
    .WithShape(new Rectangle(50, 20) - new Circle(4), "cut")
    .WithShape(Placement.Translation(18, 0) * new Circle(2), "engrave")
    .Write("plate.dxf");

// A drawing: the visible lines on "visible", the hidden ones on "hidden" (grey, dashed)
Result<LineDrawing> drawing = part.Shape.ProjectLines(Camera.Isometric);
new ExportDxf().WithDrawing(drawing.Value).Write("part.dxf");
```

- **Each call returns a new exporter;** chain them, or keep the result: `dxf.WithShape(s);` on its own adds nothing.
- Edges are drawn in the XY plane: lines, circles, arcs, ellipses and splines exactly (a rational spline with its
  weights), anything else as a polyline within `tolerance` (1e-3). An edge off the plane is projected onto it, and
  `Write` warns (`modeling.dxf-not-planar`). Coordinates aren't scaled: `unit` names them in the header.
- `new ExportDxf(new DxfWriteOptions { Version = DxfVersion.R12 })` writes the old R12 format, which some laser cutters' software reads better:
  ellipses and splines become polylines, and the header has no units.
- A layer must be added before a shape goes on it; `""` is the default layer, `"0"`. Line weights are DXF's standard
  ones (0.05, 0.09, 0.13 … 2.11 mm).
- `Text`'s faces are written as their edges, as any other shape's. A drawing's notes (next) are written as closed
  polylines of their outlines by default, filled in DXF 2013 by a solid HATCH under each letter's contours (holes
  kept), so they look as in the SVG; `new ExportDxf(new DxfWriteOptions { FillOutlines = false })` writes the contours alone, for a laser cutter
  to engrave the outlines, say. R12 has no HATCH: its notes are their contours either way. Or notes can be TEXT, with
  `new ExportDxf(new DxfWriteOptions { TextOutput = TextOutput.Text })`.

### Drawing sheets

A sheet is paper of a standard size with a border, a title block and views of a part at chosen scales: a `Kerf.Drawing`
addition, as build123d has no drawing sheets (its `TechnicalDrawing` is a sketch of a frame and text faces). The sheet
is a line drawing in millimetres, so it goes to SVG and to DXF as any drawing does.

```csharp
using Kerf.Drawing;
using Kerf.Fonts;   // TextAlign, for notes

Part plate = new Box(30, 20, 10) - new Cylinder(4, 10);
var sheet = new Sheet(PageSize.A4)          // landscape by default; ISO A0 to A10, Letter, Legal, Ledger, ANSI C to E
{
    TitleBlock = new TitleBlock { Title = "Plate", PartNumber = "KF-0001", Date = "2026-11-09", Author = "Kerf" },
    Views =
    [
        new SheetView(plate.Shape.ProjectLines(Camera.Top).Value, new Point2D(90, 140), 2),    // 2:1, centred there
        new SheetView(plate.Shape.ProjectLines(Camera.Front).Value, new Point2D(200, 140), 2),
        new SheetView(plate.Shape.ProjectLines(Camera.Isometric).Value, new Point2D(90, 60), 1),
    ],
};
LineDrawing drawn = sheet.Draw().Value;      // a Result: it warns of a view or an entry that doesn't fit
File.WriteAllText("plate.svg", Svg.WriteToString(drawn, sheet.ToSvgOptions()));   // a page of the paper's size
new ExportDxf().WithDrawing(drawn).Write("plate.dxf");                             // millimetres from its corner

// A note on any drawing: text at a point, set in a font
DrawingNote note = DrawingNote.Make("Ø8 through", new Point2D(20, 15), new NoteStyle { Size = 3.5 }).Value;
LineDrawing annotated = plate.Shape.ProjectLines(Camera.Top).Value.WithNotes(note);
string asText = Svg.WriteToString(annotated, new SvgOptions { TextOutput = TextOutput.Text });
new ExportDxf(new DxfWriteOptions { TextOutput = TextOutput.Text }).WithDrawing(annotated).Write("plate-top.dxf");
```

- **Text is outlines by default,** in both formats: SVG fills each note's glyph outlines, DXF writes each contour as a
  closed polyline within the exporter's `tolerance` and, in DXF 2013, fills it with a solid HATCH (`fillOutlines:
  false` for the contours alone), so the file looks the same everywhere and a laser cutter can engrave it. **`TextOutput.Text`** writes text instead: SVG's `<text>` in the font's family, DXF's TEXT with a text style for
  each font (`LiberationSans-Regular.ttf`), smaller and editable but drawn in whatever font the reader has. R12's text is
  ASCII, so a note that isn't is written as outlines there, with a warning (`modeling.dxf-text-as-outlines`).
- A note's size is the font's em, as `Text`'s is; `NoteStyle` sets the font, the alignment on the note's position
  (`TextAlign.Left`, `Center`, `Right`; `Bottom`, `Center`, `Top`, `TopFirstLine`) and a rotation, an `Angle`.
  `DrawingNote.Make` fails as `Text.Make` does (`font.missing-glyph`, `font.text-empty`).
- The title block's fields are plain text the caller fills: title, part number, scale (the views' own, `2:1`, or `As shown`
  when they differ, unless given), units (`mm`), date, author and sheet (`1 of 1`). Nothing reads the clock, so the same sheet is the same file.
- A view is placed by the centre of its drawing's extent, at a scale of paper millimetres to the model's unit; a view
  outside the border or over the title block, or an entry too long for its cell, is a warning (`drawing.sheet-overflow`).
- `ExportDxf.WithDrawing` puts notes on a layer `"notes"` (`notesLayer:` to change it, null to leave them out);
  `WithNotes(notes, layer)` adds notes alone.

### Pictures: shaded PNG

```csharp
using Kerf.Drawing;
using Kerf.Meshing;

var mesh = part.Shape.Mesh(Renderer.DefaultMeshOptions(part.Shape).Value).Value;
var scene = new Scene(new SceneItem(mesh), new SceneItem(pinMesh, new Color(0.2, 0.4, 0.8)));
Result<RgbaImage> image = Renderer.Render(scene, Camera.Isometric, new RenderOptions { Width = 640, Height = 480 });
using (var file = File.Create("part.png"))
    Console.WriteLine(Png.Write(image.Value, file));
```

- A `SceneItem` has a colour, colours for single faces (`WithFaceColor`) and a `Transform`.
- `RenderOptions` sets the size, the background (an opacity of 0 makes it transparent), flat or smooth shading, the
  lights and which edges are drawn over the faces.
- A colour with an opacity under 1, `new Color(0.2, 0.5, 0.9, 0.35)`, makes an item (its faces and edges) see-through,
  whatever the order of the items.

## 9. Running operations in parallel

The modelling operations have no async forms: they're CPU work, and you choose the threads they run on. Reading and
writing files have async forms (section 8).

- **Shapes and parts are immutable,** so one can be shared between threads without a lock: every thread can measure
  it, select from it, fillet it, cut from it, mesh it, draw it or export it at once, and gets what it would alone. The
  options records, locations, meshes, drawings, fonts and exporters (`ExportDxf`) are immutable too.
- **Operations run on many threads at once,** each giving exactly what it gives on one: the same parts to the bit,
  the same meshes and the same files. Kerf's tests build parts with fillets, chamfers, shells, extrusions,
  revolutions, lofts, sweeps, hulls and text on several threads, and mesh, draw, render and export them, against the
  same run on one thread.
- **What Kerf keeps between operations is safe too.** A solid's measured volume and the faces a check found valid are
  kept with the shape's immutable data, for the next Boolean on it: two threads reading or keeping them at once
  get the same answers, and the worst a race does is measure or check something again. Nothing kept changes a
  result, and nothing keeps a shape alive.
- Independent parts are the natural unit of work: one part a thread. Meshing, and a few of the kernel's algorithms,
  use .NET's thread pool themselves; many parts at once share the pool rather than multiply its threads.

```csharp
int[] sizes = [40, 50, 60, 70];

// Each part built and written on a thread of its own
Parallel.ForEach(sizes, size =>
{
    Part plate = new Box(size, 30, 8) - new GridPlacements(size / 2.0, 15, 2, 2) * new Cylinder(3, 8);
    Part part = Fillet(plate, plate.Edges().GroupBy(Axis3D.ZAxis).Last(), 1.5).Value;
    Exporters3D.ExportStep(part, $"plate-{size}.step");
});

// Or as tasks: each part built on the thread pool, then written asynchronously
Result[] written = await Task.WhenAll(sizes.Select(async size =>
{
    Part part = await Task.Run(() => (Part)(new Box(size, 30, 8) - new Cylinder(3, 8)));
    return await Exporters3D.ExportStepAsync(part, $"block-{size}.step");
}));
```

**Parts built in parallel pay** (decision 2080): the blade bumper enclosure's 13 parts built with `Parallel.For`, the
shared sections in `Lazy<T>` built once by whichever part needs them first, came out the same to the bit, for the same
bytes, in 1.5 to 1.7 times less wall time on 4 processors (a loaded machine; the largest part bounds it on more).
Keep what the parts share in `Lazy<T>` (thread-safe by default) or build it first; don't keep the part being built in a
static the parts read, such as a size chosen by a setter: give each part what it needs.

**One large part on an idle processor: parallel volumes** (decision 2092). Measuring a volume, which every Boolean does to
check its result (section 6) as well as `Volume` and the mass properties, can integrate the faces on several threads,
where a shape has 16 faces or more that aren't flat. The figures are the same to the bit either way. It's off by default:

```csharp
using Kerf.Booleans;   // BooleanOperations, BooleanOptions

// Everything inside: operators, Volume, and the tasks and loops started in it
using (ParallelVolumes.Use())
{
    Part enclosure = BuildEnclosure();
}

// Or one kernel Boolean
Shape plate = BooleanOperations.Cut([block], holes, new BooleanOptions { ParallelVolumes = true }).Value.Shape;
```

- **Turn it on** for one large part built by one caller, on a machine whose other processors are otherwise idle: the
  blade bumper enclosure built alone on a quiet machine took about 20% less wall time, for 40% to 65% more processor
  time (decision 2088).
- **Leave it off** where parts are already built side by side (`Parallel.For` over parts, a server computing many
  workbooks at once): they keep the processors busy themselves, and the extra threads only cost processor time and
  waits (the Bento examples' parallel round waited twice as often). Off is also right for small parts, which gain
  nothing.
- The kernel's `BooleanOptions.ParallelVolumes` and `MassOptions.ParallelVolumes` override the scope for one call
  either way (`false` keeps it on one thread inside a scope); operators, `Volume` and the other mass properties follow
  the scope.

**The runtime's settings belong to your application** (`.csproj` or `runtimeconfig.json`), and matter once many
operations run at once:

- **`TieredPGO` off and `CallCountingDelayMs` 0** cut the processor time of a parallel run of Kerf by 35% to 45%,
  whichever collector, and suit any application that runs Kerf for more than a moment (kernel README, "Runtime
  settings for a host").
- **The server collector** (`ServerGarbageCollection`, with DATAS left on) does half the collections and, on a machine
  the application has to itself, took a parallel round from 1,862 to 546 ms with the settings above. **On a machine
  other busy processes share** (a build agent, a desktop running other heavy work), its pauses ran to 5 to 14 s a
  round, once 118 s, as each heap's thread waits for its own processor; the workstation collector's stayed under 1.5 s.
  There, keep the workstation collector (the default), or try `GCNoAffinitize`.
- `GCConserveMemory` and a heap mask over part of the processors didn't help.

**Long operations: cancellation, time limits and budgets** (decisions 3694 to 3699). Kerf has no time limits of its
own: a result depends only on its inputs, never on how busy the machine is. Long work is bounded by **work budgets**,
counted (pieces, halvings, steps), the same on every machine; one spent is a loud refusal that names the budget and how
much it was (a loft's `modeling.loft-not-proved` with `work` and `work-limit`, a chamfer's `fillet.work-limit-reached`),
and the operation's `WorkLimitScale` raises it for one call (`ModelLoftOptions.WorkLimitScale`,
`ChamferOptions.WorkLimitScale`; the kernel's `MeetingOptions.WorkLimit` is a count). **Time is the caller's to bound**:

- `using (Cancellation.Use(token)) { … }` with a token the caller cancels (a "Stop" button), or
- `using (Cancellation.Within(TimeSpan.FromSeconds(30))) { … }`, which cancels after the time. Past it the operation
  running throws `TimeLimitExceededException`, an `OperationCanceledException` that names the limit, so a limit reached is
  loud and told apart from a user's cancel (a plain `OperationCanceledException`). Scopes nest; the earliest limit stops
  the work. `Cancellation.ThrowIfRequested()` does the same in a script's own long loops.

A cancelled or time-limited operation changes nothing and has no result: **never cache it** as a failure, since the same
call may finish given longer or on a quieter machine. An application should run long work off its UI thread, cancel
it on each edit, and show a soft "still working… Stop?" prompt after a few seconds rather than cutting work off by time.

```csharp
try
{
    using (Cancellation.Within(TimeSpan.FromSeconds(30)))
    {
        var part = Loft([square, circle]).Value.Part;
    }
}
catch (TimeLimitExceededException limit)
{
    Console.WriteLine($"Stopped after {limit.Limit.TotalSeconds} s; nothing was changed.");
}
```

**Cancellation and `ParallelVolumes` follow the flow of control,** on a thread and through `await` alike (each
keeps its state in an `AsyncLocal`):

- `using (Cancellation.Use(token)) { … }` and `using (ParallelVolumes.Use()) { … }` apply to the code inside: on its thread, after its `await`s, and in the tasks
  and `Parallel` loops it starts. A token passed to an operation overrides the one in force, as `parallelVolumes` does
  the scope's. (`SkipClean`, the ambient switch for the Booleans' clean, is gone in 0.10: a Boolean always cleans, and
  an operation that offers not to takes `Clean` in its options.)
- Other callers don't see them: one of two cells computed at once on two threads that is canceled doesn't change the
  other, and each cell's objects carry their own warnings.
- A scope collects the warnings of a `Parallel` loop started inside it, from every thread. A cancelled operation in
  a loop's body throws `OperationCanceledException`, which `Parallel` gathers into an `AggregateException`.
- An `async` method's scopes end with it, even one it never disposed: its caller doesn't see them.
- **A scope lasts from its opening until it is disposed, wherever the `Dispose` runs.** Disposed in another task, it
  ends on the flow that opened it too. A task started inside a scope that outlives it doesn't keep it: once the
  scope is disposed the task cleans again, obeys the token outside, and its warnings go to the enclosing scope still
  open, if any. So await what you start inside a scope before it ends, if it's to apply to them; `using` does the
  rest.

**In a browser** (a `browser-wasm` application; decisions 2474 to 2478). A single-threaded build, the default, runs
every operation on the calling thread, as on one processor. For threads:

- Build with `<WasmEnableThreads>true</WasmEnableThreads>` and serve the page cross-origin isolated
  (`Cross-Origin-Opener-Policy: same-origin` and `Cross-Origin-Embedder-Policy: require-corp`), which threads in a
  browser need. Kerf finds the threads itself when the application starts; meshing and the Booleans then use them,
  with the same results to the bit, on at most four threads for now. Measured interpreted in Chrome, a mesh took about
  half the time and a Boolean about as long as on one thread.
- Call Kerf from `Main`, an `async` `[JSExport]` method or a task, not from a synchronous `[JSExport]` call: with
  `jsThreadBlockingMode` set to `ThrowWhenBlockingWait` or `WarnWhenBlockingWait`, the thread serving a synchronous call
  may not wait for others, so Kerf runs its loops on that thread alone, as a single-threaded build does.
- On .NET 11.0.0 our multithreaded test application hung with the runtime's default pool of web workers, before it
  reached Kerf; with `dotnet.withConfig({ pthreadPoolInitialSize: 40 })` (more workers than the processors the browser
  reports) it ran. .NET 10 didn't need it.

## 10. Constrained sketches (Kerf.Sketching)

Kerf.Sketching is a 2D constraint solver, as a CAD program's sketcher has: you draw points, lines, circles and arcs
roughly, each with an id you choose, say how they relate (coincident, horizontal, tangent, equal…) and how big they
are, and the solve moves them to the nearest positions that meet every constraint. The solution comes back as numbers
by id and as Kerf edges, which `FillOutline` and `FindRegions` take. build123d has no solver (its sketches are built from
exact positions), so nothing here has a build123d counterpart. Its own documentation is in
[sketching/docs](../../sketching/docs/model.md).

The examples in this section were run against Kerf.Sketching 0.14.0's packages, and their numbers checked by hand.

### The package

Kerf.Sketching is a package of its own, versioned with Kerf from 0.8.0, its first release. It depends on Kerf.Modeling,
which it brings with it, with the kernel's packages.

```csharp
#:package Kerf.Sketching@0.14.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;     // Point2D
using Kerf.Topology;     // Shape
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;
```

In a project: `dotnet add package Kerf.Sketching --version 0.14.0`. Each Kerf.Sketching names the Kerf.Modeling
it was built and checked with as the least it takes; to use a later Kerf.Modeling, reference that too.

### The model

A `ConstrainedSketch` is an immutable value in a `Frame3D` (`Frame3D.XY` if none is given): each method adds or changes
something and returns a new sketch, leaving the old one as it was, so a sketch can be kept, shared between threads and
built on. Coordinates are the plane's local x and y, in millimetres, written `new(x, y)` (a `Point2D`); angles are
`Angle`s, counter-clockwise seen from the plane's normal. The positions you give are where things are **drawn**: the
solve starts there and moves them as little as it can.

| Entity | Made by | Its points |
|---|---|---|
| Point | `Point(id, position)` | itself, by its id |
| Line | `Line(id, start, end)` | `id.start`, `id.end` |
| Circle | `Circle(id, center, radius)` | `id.center` (the radius is a variable of its own) |
| Arc | `Arc(id, center, start, end)` | `id.center`, `id.start`, `id.end` |
| Ellipse (0.9.0) | `Ellipse(id, center, major, minorRadius)` | `id.center`, `id.major` (the minor radius is a variable of its own) |
| Elliptical arc (0.9.0) | `EllipseArc(id, center, major, minorRadius, start, end)` | `id.center`, `id.major`, `id.start`, `id.end` |
| Spline (0.9.0) | `Spline(id, controlPoints, degree = 3)` | `id.start`, `id.p1`, `id.p2`, …, `id.end` (below) |
| Reference geometry (0.9.0) | `Project(id, edge)`, `ProjectEdges(prefix, edges)`, `Project(id, point)`; `Reference(id)` of any of the above | those of the entity it is, fixed (below, "Sketching on a solid") |

- **An arc runs counter-clockwise from its start to its end.** It is three ordinary points kept at one radius, so its
  radius and sweep are measured, not held: draw the ends roughly and the solve evens them out.
- **Ids** are yours: one namespace for entities and constraints together, each unique, not empty, without a `.`. An
  entity's points are its id, a `.` and the point's name: `"bottom.start"`, `"hole.center"`, `"arc1.end"`. The names are
  Kerf's identifiers, so `center`, not `centre`. A reference with a `.` is always a point.

### Constraints

Each is a method named for it, taking its own id first, then the ids it concerns:

| Constraint | Takes |
|---|---|
| `Coincident(id, point, point)` | two points |
| `On(id, point, curve, withinEnds: false)` | a point on a line (its infinite line), circle or arc (its circle); `withinEnds: true` also keeps it between a line's or arc's ends; or on a spline, always between its ends |
| `Horizontal(id, line)`, `Vertical(id, line)` | a line; or two points, level or one above the other |
| `Parallel`, `Perpendicular`, `Collinear` | two lines |
| `Tangent(id, a, b)` | a line and a circle or arc, or two circles or arcs; or **at end points**: `Tangent("t1", "bottom.end", "right.start")`, a spline's among them |
| `Equal(id, a, b)` | two lines (lengths), or two circles or arcs (radii) |
| `Concentric(id, a, b)` | two circles or arcs |
| `Midpoint(id, point, curve)` | a point at the middle of a line or arc |
| `Symmetric(id, point, point, about)` | two points mirrored about a line or a point |
| `Fix(id, target)`, `Fix(id, point, at)` | a point or a whole entity held where it is when fixed; or a point held at a place |

- **Tangency at end points** puts the line along the arc's tangent at the arc's end, or two arcs' radii in line there.
  It doesn't join them: add a `Coincident` for the ends as well. The two together make a slot's or a fillet's joint.
- **Either form gives the same sketch:** where the curves share a point by the constraints (joined ends, a point `On`
  both), `Tangent("t1", "bottom", "right")` is written at that point, as the end-point form is, so the degrees of
  freedom come out the same (`sketching/docs/equations.md`).
- **What the drawing decides:** a line tangent to a circle stays on the side it is drawn on; two tangent circles stay
  outside each other, or one inside the other, whichever the drawing is nearer.

### Dimensions: driving and driven

`Distance` (two points, a point and a line, or two parallel lines), `HorizontalDistance`, `VerticalDistance`, `Length`,
`Radius`, `Diameter`, `Angle` (from one line's direction to another's, counter-clockwise) and `SweepAngle` (an arc's).

- **With a value, a dimension drives:** it is a constraint. `Length("width", "bottom", 40)`.
- **Without one, it is driven:** it only measures, after the solve, and never over-constrains.
  `Length("inside", "wall")`, then `solution.Measure("inside")`, or all of them in `solution.DrivenValues`: each a
  `SketchMeasure` with a `Distance` (millimetres) or an `Angle`.
- `WithValue(id, value)` makes a dimension drive with a new value (a number of millimetres, or an `Angle` for an angle's);
  `AsDriven(id)` makes it driven. Each returns a new sketch.
- A distance from a point to a line, and horizontal and vertical distances, keep the side drawn; an angle keeps its
  sense, so 30°, −30° and 210° are different angles. Measured values are never negative.

### Solving

`Solve()` gives a `Result<SketchSolution>`. Here a 40 × 20 rectangle, drawn roughly, fully constrained:

```csharp
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1))
    .Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21))
    .Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top")
    .Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40)
    .Length("height", "left", 20)
    .Fix("origin", "bottom.start")
    .Distance("diagonal", "bottom.start", "top.start");   // no value: driven

Result<SketchSolution> solved = sketch.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
Point2D corner = solution.Position("top.start");                   // (40, 20)
double diagonal = solution.Measure("diagonal").Distance!.Value;                     // 44.721
var bottom = (SketchLine)solution.Entity("bottom");                 // (0, 0) to (40, 0), Length 40

// A new value: a new sketch, solved from where the last solve left it
SketchSolution wider = solution.Sketch.WithValue("width", 50).Solve().Value;   // top.start (50, 20)
```

- **The nearest solution:** the solve moves the sketch from where it was drawn to the nearest positions that meet every
  constraint, by Levenberg–Marquardt and then minimum-norm steps. Draw roughly the shape you mean: where a sketch has
  more than one solution (a tangent line either side of a circle), the drawing picks.
- **One tolerance,** `ConstrainedSketch.Tolerance`, 1e-7 mm: a solve succeeds only when every constraint holds within
  it, angles measured as lengths. The rectangle above holds to about 1e-15 mm, in 6 steps.
- **The same numbers everywhere,** to the bit: on Windows, Linux and macOS, and in the browser, interpreted or AOT, and
  whatever order the sketch was built in. The edges made from them go through the kernel, which may differ in the last
  bits between platforms.
- **The solution:** `Sketch` (the sketch with everything where the solve put it, the same constraints: solve it again
  and it starts there), `Entities`, `Entity(id)` and `Position(point)` (the geometry by id), `Edges()` and `Edge(id)`,
  `GlobalPoint(point)` (a point in space), `DrivenValues` and `Measure(id)`, `Residuals`, `MaximumResidual`,
  `Iterations` and `Diagnostics`.

### Into faces: FillOutline and FindRegions

`solution.Edges()` gives the lines, circles and arcs as Kerf edges in the sketch's plane, in the order they were added,
each a `SketchEdge` with its entity's id. `FillOutline` makes one face from one closed loop; `FindRegions` a face for
every region any set of curves encloses, holes included (section 3). `solution.ToCurve()` gives the same curves as one `Curve`
carrying the sketch's tags (`Tag`; section 4, "Tags").

```csharp
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;   // the rectangle: 800 mm²
Part plate = Extrude(face, 5).Value;                                   // 4000
```

A plate with a hole, placed by dimensions, gives two loops, which is `FindRegions`' work:

```csharp
static ConstrainedSketch Plate(Frame3D frame) => new ConstrainedSketch(frame)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start")
    .Circle("hole", new(21, 9), 4)
    .Diameter("bore", "hole", 10)
    .HorizontalDistance("holeX", "bottom.start", "hole.center", 20)
    .VerticalDistance("holeY", "bottom.start", "hole.center", 10);

SketchSolution solution = Plate(Frame3D.XY).Solve().Value;
Result<Sketch> regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge));   // 721.460 (the plate), 78.540 (the hole)
Part plate = Extrude(regions.Value.Faces()[0], 5).Value;                              // 3607.301
// FillOutline refuses the same edges: modeling.curves-left-out, the hole being a second loop

SketchSolution upright = Plate(Frame3D.XZ).Solve().Value;
Point3D corner = upright.GlobalPoint("top.start");    // (40, 0, 20): the same numbers, in the XZ plane
Result<Sketch> uprightRegions = FindRegions(upright.Edges().Select(e => (Shape)e.Edge), Frame3D.XZ);
```

**Kerf.Sketching has no construction geometry the solve moves:** every line, circle, arc, ellipse and spline is an
edge, unless it is fixed reference geometry (below). Leave guides out of what
you give `FillOutline`, by id (the hexagon below), or give everything to `FindRegions` and choose the faces you want.

### The classic sketches

**A slot:** two lines and two arcs, tangent where they meet. The arcs run counter-clockwise, so the right one goes up
its right side and the left one down its left:

```csharp
var slot = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(1, -4), new(29, -5))
    .Arc("right", new(31, 1), new(29, -5), new(30, 6))
    .Line("top", new(30, 6), new(0, 4))
    .Arc("left", new(0, 0), new(0, 4), new(1, -4))
    .Coincident("c1", "bottom.end", "right.start").Tangent("t1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start").Tangent("t2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Tangent("t3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start").Tangent("t4", "left.end", "bottom.start")
    .Horizontal("level", "bottom")
    .Equal("same", "left", "right")
    .Fix("origin", "left.center")
    .Radius("radius", "left", 5)
    .Distance("centres", "left.center", "right.center", 30);
// right: centre (30, 0), radius 5, sweep 180°; the face 378.540 (30 × 10 + 25π)
```

**An L bracket,** with driven dimensions, then one made to drive:

```csharp
var bracket = new ConstrainedSketch(Frame3D.XY)
    .Line("base", new(0, 0), new(58, 1)).Line("toe", new(58, 1), new(59, 11))
    .Line("ledge", new(59, 11), new(11, 9)).Line("wall", new(11, 9), new(9, 39))
    .Line("cap", new(9, 39), new(1, 41)).Line("back", new(1, 41), new(0, 0))
    .Coincident("c1", "base.end", "toe.start").Coincident("c2", "toe.end", "ledge.start")
    .Coincident("c3", "ledge.end", "wall.start").Coincident("c4", "wall.end", "cap.start")
    .Coincident("c5", "cap.end", "back.start").Coincident("c6", "back.end", "base.start")
    .Horizontal("h1", "base").Horizontal("h2", "ledge").Horizontal("h3", "cap")
    .Vertical("v1", "toe").Vertical("v2", "wall").Vertical("v3", "back")
    .Fix("origin", "base.start")
    .Length("width", "base", 60).Length("height", "back", 40)
    .Length("thickness", "toe", 10).Length("wallThickness", "cap", 10)
    .Length("inside", "wall")      // driven: 30
    .Length("shelf", "ledge");     // driven: 50
SketchSolution solution = bracket.Solve().Value;                                     // the face 900
SketchSolution taller = solution.Sketch.AsDriven("height").WithValue("inside", 50).Solve().Value;
// height now measures 60; the face 1100
```

**A hexagon from one radius and equal sides:** the corners on a circle of radius 20, the sides equal, one side level.
The circle only guides the corners, so it is left out of the face:

```csharp
var hexagon = new ConstrainedSketch(Frame3D.XY)
    .Circle("pitch", new(0, 0), 19)
    .Line("s1", new(-9, -18), new(11, -17)).Line("s2", new(11, -17), new(21, 1))
    .Line("s3", new(21, 1), new(10, 18)).Line("s4", new(10, 18), new(-11, 17))
    .Line("s5", new(-11, 17), new(-20, -1)).Line("s6", new(-20, -1), new(-9, -18))
    .Coincident("c1", "s1.end", "s2.start").Coincident("c2", "s2.end", "s3.start")
    .Coincident("c3", "s3.end", "s4.start").Coincident("c4", "s4.end", "s5.start")
    .Coincident("c5", "s5.end", "s6.start").Coincident("c6", "s6.end", "s1.start")
    .On("o1", "s1.start", "pitch").On("o2", "s2.start", "pitch").On("o3", "s3.start", "pitch")
    .On("o4", "s4.start", "pitch").On("o5", "s5.start", "pitch").On("o6", "s6.start", "pitch")
    .Equal("e2", "s1", "s2").Equal("e3", "s1", "s3").Equal("e4", "s1", "s4")
    .Equal("e5", "s1", "s5").Equal("e6", "s1", "s6")
    .Fix("centre", "pitch.center")
    .Horizontal("flat", "s1")
    .Radius("size", "pitch", 20)
    .Distance("acrossFlats", "s1", "s4");   // driven: 34.641
SketchSolution solution = hexagon.Solve().Value;
Sketch face = FillOutline(solution.Edges().Where(e => e.Id != "pitch").Select(e => (Shape)e.Edge)).Value;   // 1039.230 (600√3)
// FindRegions of every edge: 7 faces, the hexagon and the six pieces of circle round it
```

**A rounded rectangle:** four sides and four corner arcs, each joint coincident and tangent. A loop adds the joints,
since a sketch is a value like any other:

```csharp
var rounded = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(5, 0), new(54, 1)).Arc("br", new(55, 6), new(54, 1), new(60, 6))
    .Line("right", new(60, 6), new(61, 34)).Arc("tr", new(55, 34), new(61, 34), new(55, 40))
    .Line("top", new(55, 40), new(6, 41)).Arc("tl", new(5, 35), new(6, 41), new(0, 35))
    .Line("left", new(0, 35), new(1, 5)).Arc("bl", new(6, 6), new(1, 5), new(5, 0));
string[] chain = ["bottom", "br", "right", "tr", "top", "tl", "left", "bl"];
for (int i = 0; i < chain.Length; i++)
{
    string from = $"{chain[i]}.end", to = $"{chain[(i + 1) % chain.Length]}.start";
    rounded = rounded.Coincident($"joint{i}", from, to).Tangent($"smooth{i}", from, to);
}
rounded = rounded
    .Horizontal("h1", "bottom").Horizontal("h2", "top")
    .Vertical("v1", "left").Vertical("v2", "right")
    .Equal("e1", "bl", "br").Equal("e2", "bl", "tr").Equal("e3", "bl", "tl")
    .Radius("corner", "bl", 5)
    .Fix("origin", "bl.center", new(5, 5))
    .HorizontalDistance("width", "left.start", "right.start", 60)
    .VerticalDistance("height", "bottom.start", "top.start", 40);
SketchSolution solution = rounded.Solve().Value;
// the face 2378.540, as RectangleRounded(60, 40, 5); WithValue("corner", 10): 2314.159
```

### Ellipses and elliptical arcs

New in 0.9.0. An ellipse is its centre, the end of its major axis (`id.major`) and its minor radius: five freedoms. Its
major radius is |major − centre|, and its minor axis a quarter turn counter-clockwise from the major. An elliptical arc
is an arc of that ellipse, counter-clockwise from its start to its end, which the solve keeps on the ellipse: seven
freedoms. Here an elliptical slot, two half-ellipses 6 across and 5 up joined by lines tangent at the ends of their
minor axes:

```csharp
var slot = new ConstrainedSketch(Frame3D.XY)
    .EllipseArc("right", new(20.4, 0.3), new(26.2, 0.1), 4.8, new(20.2, -5.1), new(19.8, 5.2))
    .Line("top", new(19.8, 5.2), new(0.3, 4.8))
    .EllipseArc("left", new(0.2, -0.1), new(-5.7, 0.4), 5.3, new(0.3, 4.8), new(-0.2, -4.9))
    .Line("bottom", new(-0.2, -4.9), new(20.2, -5.1))
    .Coincident("c1", "bottom.end", "right.start").Tangent("t1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start").Tangent("t2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Tangent("t3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start").Tangent("t4", "left.end", "bottom.start")
    .Horizontal("level", "bottom").Horizontal("hl", "left").Horizontal("hr", "right")   // their major axes
    .Fix("origin", "left.center", new(0, 0))
    .MajorRadius("al", "left", 6).MinorRadius("bl", "left", 5)
    .MajorRadius("ar", "right", 6).MinorRadius("br", "right", 5)
    .Distance("centres", "left.center", "right.center", 20);
SketchSolution solution = slot.Solve().Value;                          // fully constrained: 0 freedoms
var right = (SketchEllipseArc)solution.Entity("right");                // centre (20, 0), major (26, 0)
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;   // 294.248: 20 × 10 + π·6·5
Part bar = Extrude(face, 3).Value;                                     // 882.743
```

- **What takes them:** `On` (a point on the ellipse; with `withinEnds`, between an arc's ends); `Tangent` with a line,
  anywhere (on the side drawn) or at a shared point; `Tangent` at end points with a line, an arc, another elliptical
  arc or a spline (its end leg along the ellipse's tangent there); `Coincident` at an arc's ends; `Fix`; `Concentric` with circles, arcs and ellipses; `Midpoint` of an elliptical
  arc (halfway by the ellipse's parameter); and **the major axis as a line**, from the centre to `id.major`, for
  `Horizontal`, `Vertical`, `Parallel`, `Perpendicular`, `Collinear`, `Angle` and `Symmetric`.
- **Dimensions:** `MajorRadius(id, ellipse[, value])` and `MinorRadius(id, ellipse[, value])`, driving or driven.
  `Radius`, `Diameter`, `Equal` and `SweepAngle` stay circles' and arcs'.
- **An ellipse and a circle, arc or another ellipse are tangent only at a point the constraints hold on both:** ends
  joined (`Coincident`), or a point `On` both. No equation of the solver's arithmetic says where an ellipse and a circle
  touch otherwise, so without one the solve fails, `sketching.unsatisfied`, saying so.
- **The same bits everywhere,** as before: a point is on the ellipse when it is on the circle of radius a in the
  ellipse's frame stretched along its minor axis by a/b, and a line is tangent when it is tangent to that circle there,
  all with + − × ÷ and √.
- **The edges** are the kernel's ellipse of those radii (`Ellipse3D.FromRadii`) and its arcs, so a face of one extrudes to an elliptical cylinder of volume π·a·b·h: the
  ellipse of a = 10 and b = 4 at 30°, its face 125.664 (40π), extruded by 5 is 628.319. An elliptical arc's ends are
  the ellipse's points at its start's and end's parameters, which are its solved points within the solve's residual.
- **A minor radius made larger than the major** is the same ellipse with its axes' roles swapped: its edge is made so,
  and the solve warns (`sketching.flipped`) where it was drawn the other way round.

### Splines

`Spline(id, controlPoints, degree = 3)`, new in Kerf.Sketching 0.9.0, adds a spline controlled by its points, as a CAD sketcher's control-point
spline: a B-spline of degree 3 (a cubic) unless given otherwise, from 1 to 9, clamped, so it starts at the first
control point and ends at the last, leaving and arriving along the first and last legs of its control polygon, with
uniform knots. Its control points are ordinary points of the sketch, `id.start`, `id.p1`, `id.p2`, …, `id.end`: the
solve moves them, and every point constraint takes them (`Coincident`, `Fix`, `Distance`, `Horizontal`, `On` a line…).
Its edge is the kernel's B-spline of the same control points, knots and degree, so it goes into `FillOutline`,
`FindRegions` and `Extrude` as the other curves do. Here a rectangle's top is a spline tangent to its sides, its inner
control points 10 above its ends, with a point on it halfway across:

```csharp
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(39, 1))
    .Line("right", new(39, 1), new(40, 19))
    .Spline("top", [new(40, 19), new(41, 31), new(-1, 29), new(1, 21)])
    .Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h", "bottom").Vertical("v1", "right").Vertical("v2", "left")
    .Length("width", "bottom", 40).Length("height", "left", 20).Length("height2", "right", 20)
    .Tangent("t1", "top.start", "right.end").Tangent("t2", "top.end", "left.start")
    .Distance("rise1", "top.start", "top.p1", 10).Distance("rise2", "top.end", "top.p2", 10)
    .Fix("origin", "bottom.start")
    .Point("peak", new(19, 28)).On("on", "peak", "top").HorizontalDistance("middle", "bottom.start", "peak", 20);

SketchSolution solution = sketch.Solve().Value;
var top = (SketchSpline)solution.Entity("top");   // (40, 20), (40, 30), (0, 30), (0, 20); knots 0 0 0 0 1 1 1 1
Point2D peak = solution.Position("peak");          // (20, 27.5): the top's middle, 20 + 30·t(1 − t) at t = ½
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;   // 1040 mm²: 800 and 240 under the curve
Part block = Extrude(face, 10).Value;                                   // 10400 mm³
```

- **Tangent at its ends:** `Tangent("t1", "top.start", "right.end")` lays the spline's end leg along the line, along an
  arc's or elliptical arc's tangent at its end, or along another spline's end leg. Add `Coincident` for the ends to meet, as for an
  arc. A spline isn't tangent along its length: `Tangent` given a spline's id throws, saying so.
- **On a spline,** a point's place along it is found too: its parameter is one more unknown, so the point keeps the one
  freedom a point on a line has, and it must end between the spline's ends (else `sketching.unsatisfied`).
- **Freedoms:** two for each control point; `Fix("f", "top")` fixes them all. `FreeEntities` names a spline's free
  control points' coordinates (`top.p1.y`). Dragging a control point drags it, as any point.
- **Not supported**, refused when the sketch is built: splines through fit points (draw the control points instead),
  a spline closed smoothly on itself (its start may be `Coincident` with its end, a corner there), dimensions of a
  spline (its length, a distance to it) and `Equal`, `Midpoint` or `Concentric` with one. A spline whose first or last
  leg collapses to nothing fails as `sketching.degenerate`.

### Points found after solving

`PointAlong(id, curve, fraction)` and `PointBetween(id, curve, from, to, fraction)` (0.12.0) add a point found after
each solve on a curve of the sketch, by arc length, as `ReferencePoints.Along` and `Between` find it on the solution's
edge for that curve (a circle from the point on the sketch's +x side of its centre, counter-clockwise; an ellipse from
the end of its major axis). It takes no part in the solve, so constraints can't name it and the solve is the same with
it or without it; `solution.Position(id)` and `GlobalPoint(id)` give it, and a tag on it is a tagged point of the curve
`ToCurve()` makes, carried on by `FindRegions`:

```csharp
ConstrainedSketch holes = rectangle.PointAlong("third", "bottom", 1.0 / 3).Tag("hole", "third");
SketchSolution solved = holes.Solve().Value;
Point2D third = solved.Position("third");                                          // (13.333, 0)
Point3D hole = FindRegions(solved.ToCurve().Value).Value.TaggedPoint("hole").Value.Point;
```

A `PointBetween` whose `from` or `to` isn't on the curve once solved isn't found: the solve warns
`sketching.derived-point-failed`, and `Position` or `GlobalPoint` of it throws `InvalidOperationException`, saying why.
`solved.DerivedPosition(id)` asks without throwing: a `Result<Point2D>` whose failure says why, for asking during a
drag. A curve or point a derived point names
can't be removed before it.

### When a sketch can't be solved

Misuse throws an `ArgumentException`, as in the rest of Kerf: a null, an id that is empty, has a `.` or is taken, a
reference to nothing (`"nowhere.start"`), the wrong kind of entity, a negative length. **What a sketch itself can do is
the `Result`,** never an exception. A failure's `Error` has one of these codes and a message naming the constraints or
entities, and the constraints and entities it concerns as data, in its `Ids`, the most concerned first; it carries the
positions the solve reached (`TryGetInvalid`), whose `Diagnostics` are the result's diagnostics again, so an application can
show how far it got and where. A solve obeys cancellation (`Solve(options, cancellationToken)`, or the cancellation in
force), at every step, and is then stopped with an `OperationCanceledException`:

| Code | When |
|---|---|
| `sketching.conflicting` | Some constraints can't all hold: the smallest such set is named, with how near they come |
| `sketching.not-converged` | The constraints don't all hold within the tolerance, and no conflict among them is certain; the furthest are named, with how far. Where the search found the fewest constraints the solver can't meet together, a warning beside it, `sketching.suspected-conflict`, names them |
| `sketching.unsatisfied` | Every equation holds, but a constraint doesn't: an angle or sweep met the opposite way round, an arc's midpoint at the opposite point, a point that must be within ends left beyond them, a tangency on the other side from the drawing |
| `sketching.degenerate` | The solved geometry has collapsed: a line of no length, a circle or arc of no radius, a spline's end leg of none |

```csharp
Result<SketchSolution> conflict = sketch.Length("topLength", "top", 41).Solve();   // the bottom is 40
// sketching.conflicting: The constraints 'c1', 'c2', 'c3', 'c4', 'h2', 'topLength', 'v1', 'v2' and 'width' conflict:
// they can't all hold near the drawing. The nearest they come leaves 'width' 0.125 mm from holding; remove or change
// one of them.
Console.WriteLine(string.Join(", ", conflict.Error!.Ids));   // width, c1, c2, c3, c4, h2, topLength, v1, v2
conflict.Error.TryGetValue(SketchValues.Residual, out double residual);   // 0.125: how far 'width' is from holding
```

- **An under-constrained sketch solves:** what nothing holds stays as near the drawing as it can, and the solution says
  what is still free (below).
- No solve reports success for a sketch whose constraints don't hold.

### What a solve tells you

A solution reports how finished the sketch is, so an application can colour free geometry and warn about the rest:

- **`DegreesOfFreedom`:** 0 when the sketch is fully constrained (`IsFullyConstrained`). Moving or turning the whole
  sketch counts, so one with nothing fixed has at least 3.
- **`FreeEntities`:** each entity that can still move, with the coordinates that can (`left.start.y`, `rim.radius`).
- **Warnings** in the `Result`'s `Diagnostics` (the solution's `Diagnostics` are the same list), each with its `Ids`:
  `sketching.redundant`, a constraint that follows from others, named with them, with how many of its equations follow
  as values (`SketchValues.Equations`, `SketchValues.RedundantEquations`: fewer than all, and it still takes a freedom
  away); `sketching.flipped`, where the solve turned part of the sketch the other way from the drawing (a mirrored
  triangle, an arc bulging the other way); `sketching.ambiguous`, where curves that only touch leave a position that
  can't be judged exactly, with how precisely it is known (`SketchValues.Within`, in millimetres); `sketching.side-chosen`,
  a distance met on a side the solve chose, as nothing was drawn on either (a point drawn on the line it is then to be
  5 mm from); `sketching.line-shrunk`, a line the solve shrank under a quarter of its drawn length to meet an angle drawn
  far from holding (two lines drawn nearly parallel and made perpendicular), where turning it was meant.

```csharp
// The rectangle without its height: the left and right sides' lengths, and the top with them, are free
SketchSolution loose = withoutHeight.Solve().Value;
// loose.DegreesOfFreedom == 1; FreeEntities: left (left.start.y), right (right.end.y), top (top.start.y, top.end.y)

// A third length that follows from the others solves, with a warning:
// sketching.redundant: 'width' is redundant: it follows from 'c1', 'c2', 'c3', 'c4', 'topLength', 'v1' and 'v2'.
// The sketch is solved; remove 'width' or make it a driven dimension.
```

Of constraints that depend on one another, the last by id is the one named, so the answer doesn't depend on the order a
sketch was built in. Tangency may be written between the curves (`Tangent("t1", "top", "right")`) or at their shared
ends (`"top.end"`, `"right.end"`): either gives the same sketch and the same degrees of freedom.

### Dragging

To follow a point dragged in a view, solve with it pulled towards the pointer: it goes as near as the constraints allow,
and everything else moves as little as it can from where it was. A point the constraints hold doesn't move, and the
solve still succeeds.

```csharp
var frame = withoutHeight.Solve(new SketchSolveOptions { Drags = [new SketchDrag("top.start", new Point2D(45, 25))] });
// top.start goes to (40, 25): only the free height can change
```

- Solve each frame from the last frame's `solution.Sketch`: a structure kept with it makes a re-solve cheap, with
  exactly the numbers a solve from scratch gives. A 200-entity sketch re-solves in a few milliseconds.
- A drag frame reports the degrees of freedom, what's free, redundancy and flips; it leaves out the search for a
  conflict's smallest set. `Diagnose = false` leaves out every diagnostic (`DegreesOfFreedom` is -1), for the cheapest
  frames; solve once more without the drag when it ends.

### Sketching on a solid: projected geometry

To sketch on a face of a part, lined up with its edges, project them into the sketch. A projected vertex, edge or point is
**reference geometry**: fixed where it was projected, never moved by the solve, counting no freedoms, and left out of
`Edges()`, but referred to by constraints as any entity is, by the id you give it. `ConstrainedSketch.OnFace(face)` is a
sketch in a planar face's plane, `Frame3D.Of(face)`.

| Projected | Becomes |
|---|---|
| `Project(id, vertex)` or `Project(id, point)` | a fixed point |
| `Project(id, edge)`, a straight edge | a fixed line, from the edge's start to its end |
| `Project(id, edge)`, a circular edge parallel to the plane | a fixed circle, or an arc running counter-clockwise seen from the plane |
| `Project(id, edge)`, a circular edge at an angle, or an elliptical edge | a fixed ellipse or elliptical arc: a circle of radius r tilted by θ is an ellipse of radii r and r·\|cos θ\| |
| `ProjectEdges(prefix, edges)` | each as above, with the ids `prefix0`, `prefix1`… |

A ring about a plate's hole and a tab in its corner, placed by the projected edges alone, then extruded onto the plate:

```csharp
Shape plate = Kerf.Booleans.BooleanOperations.Cut([Kerf.Construction.Primitives.Box(40, 30, 10).Value.Shape], [Kerf.Construction.Primitives.Cylinder(4, 10, Frame3D.XY.WithOrigin(new Point3D(20, 15, 0))).Value.Shape]).Value.Shape;
Face top = plate.Faces().OrderBy(Axis3D.ZAxis).Last();
Edge rim = plate.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis).First();   // the hole's rim, underneath
Edge back = top.Edges().Where(GeometryKind.Line).OrderBy(Axis3D.YAxis).Last();
Edge right = top.Edges().Where(GeometryKind.Line).OrderBy(Axis3D.XAxis).Last();

var sketch = ConstrainedSketch.OnFace(top)                                  // origin at the face's centre, (20, 15, 10)
    .Project("hole", rim).Project("back", back).Project("right", right)
    .Circle("outer", new(1, 1), 7).Circle("inner", new(0.5, 0), 3)
    .Concentric("k1", "outer", "hole").Concentric("k2", "inner", "hole")
    .Equal("e", "inner", "hole").Diameter("d", "outer", 16)
    .Line("a", new(11, 14), new(19, 14)).Line("b", new(19, 14), new(19, 11))
    .Line("c", new(19, 11), new(11, 11)).Line("dd", new(11, 11), new(11, 14))
    .Coincident("j1", "a.end", "b.start").Coincident("j2", "b.end", "c.start")
    .Coincident("j3", "c.end", "dd.start").Coincident("j4", "dd.end", "a.start")
    .Collinear("on1", "a", "back").Collinear("on2", "b", "right")
    .Parallel("p1", "c", "back").Parallel("p2", "dd", "right")
    .Length("w", "a", 10).Length("h", "b", 5);

SketchSolution solution = sketch.Solve().Value;          // DegreesOfFreedom 0; a.end at (40, 30, 10) in space
// solution.Edges(): outer, inner, a, b, c, dd (Edges(includeReferences: true) adds the three projected)
Sketch regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge), solution.Frame).Value;   // 50, 50.265, 150.796
var ring = regions.Faces().Single(f => Math.Abs(f.Area - 48 * Math.PI) < 1e-6);
var tab = regions.Faces().Single(f => Math.Abs(f.Area - 50) < 1e-6);
Shape whole = Kerf.Booleans.BooleanOperations.Fuse([plate], [Extrude([ring, tab], 5).Value.Shape]).Value.Shape;   // 12501.327, one solid
```

- **It doesn't move.** A constraint that would move it conflicts with it, as with a fix:
  `sketch.Distance("far", "hole.center", "back", 12)` fails, `sketching.conflicting`: "The constraint 'far' conflicts with
  the projected geometry 'back' and 'hole', which doesn't move: they can't all hold. Where the projected geometry stays,
  'far' is 3 mm from holding and can't be brought nearer; remove or change 'far'." `WithPoint` on it is misuse, and a
  drag leaves it where it is.
- **What degenerates is kept, and said:** a straight edge seen end-on is a point, a circle seen edge-on the line it
  covers, and every solve warns, `sketching.projection-degenerate`: "Projected geometry degenerated: 'post', a straight
  edge seen end-on, is a point."
- **At an angle:** a circle tilted from the sketch's plane projects to an ellipse, and is one: its major axis the
  circle's diameter along the line the two planes share, its minor radius r·|cos θ| (radius 5 at 60°: 5 and 2.5). An
  arc of it is an elliptical arc, and an elliptical edge the ellipse or arc it projects to; seen edge-on, either is the
  line it covers. **Not yet:** splines and other curves are refused with an `ArgumentException` saying so.
- **The same numbers everywhere, from the projection on:** the solve given the projected numbers is the same on every
  platform, but the projection starts from Kerf.Modeling's geometry, whose last bits may differ between platforms (an
  arc's ends, `OnFace`'s origin, which is a centre of mass). To rebuild a sketch to the bit anywhere, save the projected
  numbers and make them again, `Line("back", start, end).Reference("back")`: `Reference(id)` makes a drawn entity
  reference geometry.

## 11. Common mistakes

- **Not checking a `Result`.** `.Value` on a failure throws; use `IsFailure` or `TryGetValue` and print `Error`.
- **`Shape` is ambiguous** if another library you use has one: Kerf's is `Kerf.Topology.Shape`.
- **Points and vectors are different types.** `new Point3D(x, y, z)` for a position, `new Vector3D(x, y, z)` for an
  offset or direction; tuples don't convert.
- **`==` on points, placements, frames and axes is exact.** `a.IsNear(b)` is the tolerant test: positions within a
  distance (`Constants.NearTolerance`, 1e-5, or the tolerance given), directions within an angle
  (`Constants.NearAngularTolerance`, 1e-5 radians), so 1.0000049999 and 1.0000050001 are near. It isn't an equality and
  can't key a set: `PointComparer.Rounded` and `PlacementComparer.Rounded` key a set or a dictionary by the components
  rounded to five decimal places.
- **A fillet, chamfer or draft takes its part first:** `Fillet(part, edges, r)`. The forms without it, which found the
  part from where the edges were selected and failed once a LINQ step had lost that, are gone in 0.10.
- **Edges, faces or vertices from another copy of the part.** A selection belongs to the shape it was taken from: an
  equal box made again, or the part moved or rebuilt, has edges of its own. `Fillet`, `Chamfer`, `Draft` and
  `Offset`'s `Openings` given another copy's fail with `modeling.foreign-selection`, carrying them, and so do a 2D or
  1D fillet or chamfer of another copy's vertices, `Hollow`'s openings (the shorthand throws it as a
  `ModelingException`) and `FindMaximumFilletRadius`'s and `FindMaximumChamferDistance`'s edges; select again from the part.
- **Extruding a sketch with no faces.** `Extrude`, `Revolve`, `Sweep`, `Thicken` and `Loft` of a sketch of points, or
  a curve, fail with `modeling.no-faces` ("There's nothing to extrude: no faces were given, only 1 vertex."); a fillet
  or chamfer of a sketch whose faces have loose points beside them fails with `modeling.mixed-dimensions`. An empty
  sketch still gives an empty part.
- **Angles are `Angle`s** in objects, operations and mesh options alike (`Rotation`, `Revolve`, `Taper`,
  `AngularDeflection`): `Angle.FromDegrees(…)` or `Angle.FromRadians(…)`, never a bare number.
- **Parts far from the origin.** A coordinate is rounded to about 2.2e-16 of its size: 1e8 mm away that is 2.2e-8 mm,
  a fifth of the kernel's 1e-7. A part drawn near the origin and placed further from it than 1,024 times its size keeps
  its digits: Booleans, `Split`, `Clean`, `Offset`, `Hollow`, `Extrude`, `Revolve`, `Rib`, `Chamfer` and `Fillet` work on it near the
  origin and move the result back; its `Placement` is what it would have been anyway. Of one of its edges, apply the
  placement `TryGetLocalCurve` gives with the curve; `TryGetCurve` and `TryGetSurface` give the world's coordinates. A part whose geometry was drawn far off has lost them. Fillets and sweeps of such a part are
  worked out near the origin and moved back (the history and the diagnostics' shapes are the part's own; a message
  says the shift and what to add to a point in it); where the result moved back isn't valid with the tolerances it
  had near the origin, they are raised to the numeric floor there (50 times the double precision of its largest
  coordinate) with the warning `construction.tolerance-grown`, or it is given as not valid. A section far off is
  measured no finer than that floor and refuses a tolerance below it. So draw near the origin, and place the part:

  ```csharp
  var box = new Box(10, 10, 10);
  Part rounded = Fillet(box, box.Edges(), 1).Value;           // near the origin
  Part placed = Placement.Translation(1e8, 0, 0) * rounded;   // then moved; what is done to it now keeps its digits too
  ```
- **`placement * frame` moves a frame along the frame's own axes,** not the world's: `Placement.Translation(0, 0, 5) *
  Frame3D.XZ` is 5 along the XZ plane's normal, which is -Y. To move a frame as a part is moved, so that it stays with the
  part, write `frame.Transformed(placement.Transform)`.
- **A viewer's buffers are single precision.** `ViewerMesh`'s `NodePositions` (and the kernel's `ShapeMesh`'s) hold global
  coordinates in seven digits, so a part a kilometre away shakes by 0.05 mm on the screen. Triangulate the part without
  its placement (`part.Shape.Located(new Placement())`), and give the renderer `part.Placement` as the model's matrix.
- **Input that builds, but likely not what was meant,** is a warning with the result, new in 0.13.0: a `Sweep`'s section
  that starts off square to its path (`modeling.sweep-tilted`; draw it on `path.PlacementAt(0)`), a `Polyline` that
  crosses itself or doubles back (`modeling.polyline-crosses-itself`), `ConnectEdges` given a branch or an edge twice
  (`modeling.edges-branch`, `modeling.edges-repeated`), a `Trace` that leaves its plane (`modeling.trace-not-flat`),
  `Thicken` with a `NormalOverride` the face looks both ways along (`modeling.thicken-side-unclear`) and a 2D `Chamfer`
  at a smooth joint, where it cuts a flat (`modeling.chamfer-smooth-joint`; give it only the corners).
- **Not ported yet:** builder mode, `import_svg`. SVG drawings come from `Kerf.Drawing`, DXF from `ExportDxf`
  (section 8). [name-map.md](name-map.md) lists the rest.

## 12. Coming from build123d

```python
# build123d
with BuildPart() as p:
    Box(30, 30, 10)
    fillet(p.edges().group_by(Axis.Z)[-1], radius=2)
export_step(p.part, "part.step")
```

```csharp
// Kerf.Modeling
Part box = new Box(30, 30, 10);
Part part = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Exporters3D.ExportStep(part, "part.step");
```

Kerf differs from build123d on purpose where build123d is wrong or unclear; those are listed under "Deliberate
differences" in [name-map.md](name-map.md). Where a result differs from OCCT's, Kerf's decision log
(`kernel/docs/decisions.md`) says why.
