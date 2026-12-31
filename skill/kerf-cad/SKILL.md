---
name: kerf-cad
description: Build CAD models in C# with Kerf.Modeling, the .NET port of build123d: parts, meshes, STEP/STL files, drawings. Use for any 3D modelling, or when build123d or OCP fails.
---

# Kerf.Modeling

Kerf.Modeling is build123d's API in C# (.NET 10), over Kerf's kernel, a managed port of Open CASCADE 8.0.1. Same
objects and operations as build123d, .NET names, algebra mode only. Packages are on nuget.org (`Kerf.Modeling`,
0.14.0).

**Read the user guide before writing anything beyond a few lines:** [references/guide.md](references/guide.md). For
any build123d name you need, look in [references/name-map.md](references/name-map.md). Read them; don't guess names.
What an error or warning code means: [references/diagnostics.md](references/diagnostics.md). Code written for Kerf
0.13: [references/renames-0.14.0.tsv](references/renames-0.14.0.tsv) lists every name 0.14.0 renamed or removed, old to new.

## Setup: a single file, run with `dotnet run`

Work in a folder of your own. Write `model.cs`:

```csharp
#:package Kerf.Modeling@0.14.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

Part box = new Box(30, 30, 10);
Result<Part> rounded = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2);
if (!rounded.TryGetValue(out Part? part))
{
    Console.Error.WriteLine(rounded.Error);   // says what failed and why
    return 1;
}
Console.WriteLine($"Volume {part.Volume:F3}, valid {part.IsValid}");
Console.WriteLine(Exporters3D.ExportStep(part, "part.step"));
return 0;
```

Run it with `dotnet run model.cs`. The first run restores packages (slow); later runs are quick. `#:property
PublishAot=false` avoids an unneeded package and its NuGet warning. Needs the .NET 10 SDK (`dotnet --version`).
The kernel's own makers (`Wire.FromEdges`, `Edge.Line`, `Face.FromSurface`, `ShapeFactory`) also need `using Kerf.Construction;`.

## Rules that matter

1. **Algebra mode only:** no `BuildPart`/`BuildSketch`. `a + b`, `a - b`, `a & b`; `placement * shape` places
   (`Placement.Translation(x, y, z)`, `Placement.At(…)`); `new GridPlacements(xSpacing, ySpacing, xCount, yCount) *
   shape` patterns (spacing, not overall size). Axes and planes are the kernel's: `Axis3D.ZAxis`, `Frame3D.XY`.
2. **Check every `Result`.** Fillet, chamfer, offset, extrude, revolve, loft, sweep, draft, thicken, imports, exports
   and the kernel mesher return `Result<T>`. Use `IsFailure`/`TryGetValue` and print `Error`, whose message says what
   went wrong. `.Value` on a failure throws. A success can carry warnings: read the result's `Diagnostics`, or the
   object's `Warnings` (an object carries its own warnings and those of what it was made from).
3. **Operators and constructors throw `ModelingException`** (an `InvalidOperationException` carrying the `Error` a
   `Result` would) when a Boolean fails or an object can't be made from its values. Where that might happen, use
   `a.Subtract(b)`, `a.Add(b)`, `a.Intersect(b)`, and each object's `Make` (`Box.Make(…)`, `Triangle.Make(…)`,
   `Text.Make(…)`, `ConvexPolyhedron.Make(points)`, …), which return a `Result` (`var`: a `Result<Box>` is not a
   `Result<Part>`). A plainly wrong argument (null, too few points, out of range) is an `ArgumentException`.
   `FillOutline(curves)` makes a face from one closed loop and fails `modeling.curves-left-out` if any curve given isn't
   in it; for faces from any curves in a plane (crossing, dividing one another, with tails) use `FindRegions(curves)`,
   a `Result<Sketch>` with a face for every enclosed region.
4. **Shapes are immutable.** Every operation returns a new shape: `Moved`, `Rotate`, `WithLabel` are copies.
5. **Pass the part to fillet and chamfer:** `Fillet(part, edges, radius)`; a chamfer is `Chamfer(part, edges,
   distance)`, `Chamfer(part, edges, d1, d2, reference: face)` (edges of that face; d1 is measured on it) or
   `Chamfer(part, edges, distance, Angle.FromDegrees(30))`. A shell is `Offset(part, -thickness, new
   ModelOffsetOptions { Openings = [face] })`. A chamfer too large for the tightest convex arc it meets is refused
   with the most that fits; `part.FindMaximumChamferDistance(edges)` (and `FindMaximumFilletRadius`) finds it
   beforehand. One wider than a face beside its edge, anywhere along the edge, is refused too; to build it as if the face went
   on, pass `options: new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }`. To go past tight arcs anyway, `Chamfer(part, edges, length, options: new ChamferOptions { TightCorners
   = TightCorners.Collapse })` collapses them to a point, and `Fillet(part, edges, radius, new ModelFilletOptions {
   TightCorners = TightCorners.Collapse })` does the same for a fillet round a flat face with upright walls. Where OCCT's chamfer fails, Kerf's own construction runs
   under a counted work budget (raise it with `new ChamferOptions { WorkLimitScale = 4 }`); Kerf has no time limits, so
   bound the time with `using (Cancellation.Within(TimeSpan.FromSeconds(20))) { … }`, which throws
   `TimeLimitExceededException` past it. `ChamferOptions` and
   `TightCorners` need `using Kerf.Fillets;`.
6. **Options are records:** `new ModelExtrudeOptions { BothDirections = true, Taper = Angle.FromDegrees(5) }`,
   `new ModelSweepOptions { … }`, `new ModelTextOptions { … }`.
7. **Angles are `Angle`s:** `Angle.FromDegrees(30)` or `Angle.FromRadians(0.3)`, read back with `.Degrees` or
   `.Radians`; never a bare number. Points and vectors differ: `new Point3D(x, y, z)` for positions,
   `new Vector3D(x, y, z)` for offsets; no tuples.
8. **Compare with tolerance:** `==` on placements, frames and axes is exact, and an object's `==` counts orientation.
   Use `IsNear` for "the same within 1e-5", and `IsSame` for "the same shape whichever way round".
9. **Tag what you will need again:** `part = part.WithTag("lid", face)`, then `part.TaggedFace("lid")` (a `Result`) finds
   it after later cuts, joins, fillets, extrusions and moves. A tag on a sketch's edge finds the extrusion's side. Prefer it
   to picking the face again by position. The warning `modeling.tag-lost` means an operation removed it;
   `modeling.tag-unknown` that Kerf can't tell (after `Split`, `Hollow` and an uneven scale, say): pick and tag it again.
   `Clean()` keeps tagged faces unmerged; `Clean(mergeTagged: true)` merges them.
10. **Verify results by number,** not by "it ran": print `Volume`, `Area`, `IsValid`, face and edge counts
   (`part.Faces().Count`) and compare with what the geometry should give. `Volume`, `Area`, `Center` and the moments
   are confirmed on swept, offset and B-spline faces; a figure that can't be confirmed throws `ModelingException` with
   `measurement.accuracy-unconfirmed`, naming the face (rare). Treat it like a failed `Result`, not as a bug to work
   round.

## Extrusions, ribs, holes and fillets beyond the plain ones

All are in `Operations`, return a `Result`, and have an example in the guide:

- `Extrude(profile, amount, new ModelExtrudeOptions { SecondAmount = …, SecondTaper = …, StartOffset = …, Thin = ThinWall.Centered(2) })`: two sides, and a
  thin wall along open curves. `Extrude(profile, Until.Next, target)` stops at a face; `ExtendTarget = true` where the face is smaller than the profile.
- `Revolve(profile, axis, angle, new ModelRevolveOptions { SecondAngle = … })`, and up to a face with `Until.Next`.
- `Rib(part, line, direction, thickness)`, `Web(part, lines, direction, thickness)`, `Pipe(path, radius, wall)` (the part is `.Value.Shape`).
- `CutHole(part, at, radius, depth, new ModelHoleOptions { DrillPoint = ModelHoleOptions.UsualDrillPoint })`; `FarSide = true` puts a head on the far side.
- `CurvePlacements.ByCount(path, 6)` and `BySpacing(path, 12.5)` give placements along a curve, for a pattern in one Boolean.
- `Fillet(part, edges, RadiusLaw.Linear(1, 3))` varies the radius (`using Kerf.Fillets;`), and `Fillet(part, [new EdgeFillet(a, 1), new EdgeFillet(b, 2)])` gives each edge its own.

## Surfaces and curves between parts

Read the guide's section 3 before using one. Each has a `Make` returning a `Result`, and a `Report` with
how close it came.

```csharp
var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(new Point3D(0, y, 0), new Point3D(10, y, y)));
var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(new Point3D(x, 0, 0), new Point3D(x, 10, x)));
Result<NetworkSurface> net = NetworkSurface.Make(sections, rails);   // one face; every section crosses every rail once

var arc = new CenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(90));
var line = new Line(new Point3D(-3, 3, 0), new Point3D(-4, 5, 0));
Result<BridgeCurve> bridge = BridgeCurve.Make(new BridgeEnd(arc, 1.0), new BridgeEnd(line, 0.0));   // curvature continuous

Part block = new Box(40, 40, 10);
Result<Part> taller = OffsetFaces(block, block.Faces().GroupBy(Axis3D.ZAxis).Last(), 2);   // only the faces given move
Sketch sheet = new Rectangle(20, 10);
Result<Sketch> longer = ExtendSheet(sheet, sheet.Edges().OrderBy(Axis3D.XAxis).Last(), 5);     // a free edge moved out along the surface
```

- `Patch.Make(edges, new PatchOptions { CurvatureTo = [face, …] })` closes a loop, bending as its neighbours do;
  `TangentTo` asks only for tangency.
- `ProjectedCurve.Make(curve, [faces])`, `SectionCurve.Make(faceA, faceB)` and `SectionCurve.FromViews(…)` make curves on
  faces, where faces meet, and from two views.
- `SplitFaces(part, faces, by)` divides faces by curves lying on them or by another shape's faces where they meet (a body that
  crosses a face and cuts nothing of it is warned of, `modeling.face-not-split`), and
  `UntrimFace(sheet, face)` fills a face's holes along its surface (`UntrimFace(face)` on a copy of a solid's face).
- `Openings(faces)` finds the holes left in a set of faces, `Enclose` sews faces into a solid, and `TangentChain(part,
  edge)` follows the smooth run of edges through one.

## How sure a result is

```csharp
var drilled = new Box(20, 20, 10).Subtract(new Cylinder(4, 30)).Value;
Console.WriteLine(drilled.Assurance.Class);        // Exact, Proved, Measured or Unverified
Console.WriteLine(drilled.Verify().Value.Class);   // an independent audit of every edge; costs about what the part did
```

`Unverified` means the result isn't shown to be right, not that it is wrong. Fillets, imports and sketches made from
splines read so; `Verify()` can raise an import or such a sketch, but an operation that states no figures stays
`Unverified`. It doesn't replace checking `Volume` and `IsValid`.

## Constrained sketches

For a sketch drawn roughly and solved from constraints and dimensions (horizontal, tangent, a length of 40, ...), add
`#:package Kerf.Sketching@0.14.0` and build a `ConstrainedSketch(Frame3D.XY)`; `Solve()` returns a
`Result<SketchSolution>` whose `Edges()` feed `FillOutline` or `FindRegions`
(`FillOutline(solution.Edges().Select(e => (Shape)e.Edge))`), and which reports the degrees of freedom, what's free,
and conflicting or redundant constraints by name. Lines, circles, arcs, ellipses and splines; `Project(id, edge)`
brings a solid's edges and vertices in as fixed reference geometry (`ConstrainedSketch.OnFace(face)` sketches on a
planar face). Read the guide's section 10 before writing one.

Fillets and chamfers may be set at their limiting size (a cube filleted 5 on every edge of 10 is a ball); a size past
it fails, saying the most that fits.

## Meshing (where build123d often fails)

Use the kernel's mesher: it returns a `Result` and says which faces it couldn't mesh.

```csharp
var mesh = part.Shape.Mesh(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) });
if (mesh.IsFailure) Console.Error.WriteLine(mesh.Error);          // mesh.failed, mesh.too-large: why
foreach (var d in mesh.Diagnostics) Console.WriteLine(d);         // mesh.faces-not-meshed: which faces
var m = mesh.Value;   // m.NodePositions, m.Normals, m.Triangles, m.Faces, m.Edges, m.TriangleCount
```

- The deflection is a distance in model units: pick it from the part's size (`MeshOptions.For(part.Shape)` gives
  0.1% of the bounding box's diagonal). Too fine a deflection on a big part asks for millions of triangles.
- A mesh that stays further from a face than its deflection succeeds with the warning `mesh.deflection-exceeded`,
  naming the faces and the distance; the exporters' results carry it.
- `part.Triangulate(0.05)` is the modelling layer's quick mesh; it throws if meshing fails.
- To write a mesh: `Exporters3D.ExportStl(part, "p.stl", new StlWriteOptions { LinearDeflection = 0.01 })`, also
  `ExportGltf` and `ExportThreeMf`. The write options and `LengthUnit` need `using Kerf.Exchange;`.

## Text

`new Text("KERF", 10, new ModelTextOptions { Font = "Liberation Sans" })` is build123d's `Text`: a sketch of the
letters' faces (holes as holes), the size the font's em. Extrude it from a face to emboss or into one to engrave
(guide section 3, "Text"). Liberation Sans ships with Kerf and is the default, so text comes out the same everywhere;
a font that isn't installed falls back to it with a warning. `Text.Make(…)` returns a `Result` (`font.missing-glyph`
for a character the font lacks). Needs `using Kerf.Fonts` for `FontStyle` and `TextAlign`.

## Drawings and pictures: hidden lines, SVG, DXF and PNG

build123d's `ExportSVG` isn't ported; the kernel's `Kerf.Drawing` does the job (guide section 8):

```csharp
using Kerf.Drawing;
Result<LineDrawing> d = part.Shape.ProjectLines(Camera.Isometric);   // Top, Front, Right, Camera.LookAt(eye, target, up)
using (var f = File.Create("part.svg")) Console.WriteLine(Svg.Write(d.Value, f));
string svg = Svg.WriteToString(d.Value, new SvgOptions { IncludeHidden = false });
```

Full size in millimetres by default; hidden lines dashed in their own layer. `DrawingOperations.ProjectLines(shapes,
camera)` draws several shapes together. `new DrawingOptions { CheckVisibility = true }` checks every line by sight
lines and fails with `drawing.visibility-wrong` where one is drawn visible behind the part or hidden in the open: use it
when the drawing's hidden lines matter.

DXF, build123d's `ExportDXF`, for other CAD programs and laser cutters. **Each call returns a new exporter: chain them**
(`dxf.WithShape(s);` on its own adds nothing):

```csharp
Result written = new ExportDxf(new DxfWriteOptions { Unit = LengthUnit.Millimeter })   // LengthUnit: using Kerf.Exchange
    .WithLayer("cut", ColorIndex.Red)
    .WithShape(new Rectangle(50, 20) - new Circle(4), "cut")
    .Write("plate.dxf");
new ExportDxf().WithDrawing(d.Value).Write("part.dxf");   // visible and hidden lines on their own layers
```

Shapes are drawn in the XY plane. DXF 2013 by default; `new DxfWriteOptions { Version = DxfVersion.R12 }` for older
laser-cutter software.

Drawing sheets (`new Sheet(PageSize.A4) { TitleBlock = …, Views = [new SheetView(drawing, centre, scale), …] }`, then
`sheet.Draw()`, a `Result`) give a bordered page with a title block, and `DrawingNote.Make(text, point, style)` with
`drawing.WithNotes(note)` puts text on any drawing; both go to SVG and DXF. Text is filled outlines by default;
`TextOutput.Text` writes editable text instead. Copy the guide's "Drawing sheets" example.

Shaded pictures (PNG) come from the same namespace:

```csharp
var mesh = part.Shape.Mesh(Renderer.DefaultMeshOptions(part.Shape).Value).Value;          // needs using Kerf.Meshing
var scene = new Scene(new SceneItem(mesh), new SceneItem(otherMesh, new Color(0.2, 0.4, 0.8)));
Result<RgbaImage> image = Renderer.Render(scene, Camera.Isometric, new RenderOptions { Width = 640, Height = 480 });
using (var f = File.Create("part.png")) Console.WriteLine(Png.Write(image.Value, f));
```

`SceneItem` takes a colour, per-face colours (`WithFaceColor`) and a `Transform`; `RenderOptions` sets size,
background (transparent with opacity 0), flat or smooth shading, lights and which edges are drawn. A colour's fourth
value is its opacity: `new Color(0.2, 0.5, 0.9, 0.35)` draws a see-through part, with what's behind it showing.

## Files and threads

- Imports and exports have async forms (`ImportStepAsync`, `ExportStepAsync`, `ExportStlAsync`, `ExportDxf.WriteAsync`,
  …); modelling operations don't: they're CPU work.
- Shapes are immutable and safe to share: build independent parts on several threads (`Parallel.ForEach`), each giving
  exactly what it would on one. Guide section 9 has the pattern and the runtime settings that help.
- One big Boolean or volume can use several threads: `using (ParallelVolumes.Use()) { … }` around the work (or, for
  one kernel Boolean, `new BooleanOptions { ParallelVolumes = true }`, in `Kerf.Booleans`). Results are identical to
  serial.

## When something fails

- Read the error's message first: Kerf's failures name the cause (for a fillet, the largest radius that fits).
- Kerf doesn't report success for a result it knows is wrong; a failure is often the honest answer. Change the input
  (a smaller radius, fewer edges at once, a different order of operations) rather than retrying the same call.
- **Known to be wrong with no warning in 0.14.0.** Check these by volume, by a section or by looking:
  - `Thicken`, `Hollow` and `Offset` where two walls grow into a gap too narrow for both: most are refused, but a shallow crossing can be missed.
  - A tube or ball shell moved inwards by just over half its wall comes back as a thin solid, where nothing should be left.
  - A chamfer whose edge ends in a nook, a wall on each side, or at a leaning or overhanging post can run on past the wall.
  - Several parts joined in one call can lose part of one: join them one at a time, and count the solids.
  - A cut through a spline face can miss a crossing a few millimetres wide that touches none of the face's edges.
  - An `Offset` of a sketch inwards can lose a piece inside a C-shaped cut; with `JoinKind.Intersection` it can be wrong
    where two arcs meet: use `JoinKind.Arc`.
  - `Project` of a face that crosses the workplane keeps only the part on one side.
  - STEP files from other systems can be read wrong where a closed surface (a stretched sphere, a turned part) has no
    seam edge. In an assembly, `Distance` can report a clash that isn't there for a few imported solids.
- **Some moves and drafts of faces beside several pockets, ribs or notches are refused.** Move or draft the plain part first, and cut the pockets after.
- **Read the warnings on a fillet or chamfer:** `fillet.past-edge-end`, `fillet.past-arc-end` and `fillet.corner-patched` mean the shape may not be what was meant.
  `fillet.reaches-feature` is a refusal: a pin or boss stands in the way, so take a smaller size or add it afterwards.
- Hulls of points: `new ConvexPolyhedron(points)` throws when the points have no volume (all coplanar, say);
  `ConvexPolyhedron.Make(points)` returns a `Result` instead.
- Check imported shapes with `IsValid`. `Importers.ImportStep(path)` returns a `Result<ModelShape>`.
- Not ported: builder mode, SVG import. (SVG and DXF drawings: see above.)
- If you believe Kerf itself is wrong (a valid-looking result with the wrong volume, a crash, a hang), stop and report
  it to the user with a minimal script that reproduces it. Don't work around it silently.
