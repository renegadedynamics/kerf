### One shape for an operation (unit OPS-A)

- **Fixed: a chamfer by a distance and an angle has the angle asked on every edge** (decision 66002). It was made as
  a chamfer by two distances, the second `distance·tan(angle)`, which is the asked angle only where the edge's faces
  meet at 90°: on a 60° edge, asking 30° gave 35.1°. It is now the kernel's chamfer by an angle. **Results change on
  edges whose faces don't meet at a right angle**; on right-angled edges they are the same, bit for bit. Where OCCT's
  chamfer by an angle fails on an edge between two planes (it did on an equilateral prism's upright at 30°, at some
  lengths and not others), the same chamfer is built by its two distances, the second
  `distance·sin(angle) / sin(opening + angle)`.
- **Fixed: a 2D chamfer by a distance and an angle has the angle asked at every corner** (decision 66002). The second
  distance was `distance·tan(angle)` at every corner, so at a parallelogram's 60° corner 30° asked gave 35.10°, and at
  its 120° corner 21.21°. It is now `distance·sin(angle) / sin(corner + angle)`, the corner the angle its edges make.
  Where the other edge is an arc or another curve, the chamfer's line is drawn at the angle from the point at the
  distance along the reference, and the second distance is the length along the curve to where it meets it (40° asked
  on a circular segment's corner gave 52.77° by the tangent). **Results change at corners that aren't right angles**;
  at right-angled corners they are the same, bit for bit. Corners of different angles are chamfered one group after
  another.
- **Fixed: a 2D chamfer is made at the corner asked** (decision 66011). On a face whose two edges meet at both ends
  (a circular segment), `Chamfer` of a `Sketch`'s or `Curve`'s vertex chamfered the other corner, silently, by one
  distance, two distances or an angle alike. It now chamfers the vertex given. The 2D fillet was right already.
- **Breaking: a 2D chamfer by an angle from a curved edge is refused** (decision 66002): an angle from a curve is no one
  direction, so `Chamfer(sketch, vertices, distance, angle, reference)` fails with `modeling.no-solution` where a
  corner's reference edge (by default its first) is curved, saying to give two distances there. Before, it was built at
  an angle by the tangent. Give a straight edge as the reference, or two distances.
- **Breaking: a chamfer's angle that can't close is refused** (decision 66002). Where the angle and the angle the faces
  (between two planes) or the corner's edges make reach 180°, the chamfer's face or line never meets the other at any
  length: `Chamfer` fails with `modeling.no-solution`, saying the largest angle that fits there, and the shorthands throw
  it as a `ModelingException`. Before, it was built at another angle (60° asked on a hexagonal prism's upright, whose
  faces meet at 120°, made a chamfer at 38.8°), or, in 3D since this unit's first change, failed saying to try a
  smaller length. A chamfer at an angle that fails otherwise no longer says to try a smaller length, as a smaller one
  isn't known to build. Ask an angle under the one the message gives.
- **Breaking: a chamfer is one of three forms** (decision 66001, 66003). `Operations.Chamfer(target, edges, distance)`,
  `Chamfer(target, edges, distance, secondDistance, reference?)` and `Chamfer(target, edges, distance, angle,
  reference?)` replace the one form with `secondLength:`, `angle:` and `reference:`, which refused both at once at run
  time; the vertex forms are the same three with `Edge? reference`. `length` is `distance`, `secondLength` is
  `secondDistance`. A distance that isn't finite and above zero, an angle outside (0°, 90°), or an empty selection throws
  `ArgumentOutOfRangeException`.
- **Breaking: a fillet's radius and selection are checked before anything is built** (decision 66003):
  `Fillet(target, edges | vertices, radius)` and the `Fillet`/`Fillet2D` shorthands throw `ArgumentOutOfRangeException`
  for a radius that isn't finite and more than zero, or no edges or vertices. Before, the radius went to the kernel or
  the 2D fillet, which refused it as their own failure or exception (a `Result` failure for a radius of 0 or less on a
  part). Give a radius above zero and at least one edge; check those before calling where they come from a user.
- **Breaking: the vertex forms are typed by their target:** `Fillet`/`Chamfer` of a `Sketch`'s vertices is a
  `Result<Sketch>`, of a `Curve`'s a `Result<Curve>`, of any other `IShape` a `Result<ModelShape>` as before.
- **Breaking: a single edge or vertex form is gone:** `Fillet(part, edge, r)` is `Fillet(part, [edge], r)`.
- **Breaking: the shorthands are on objects only, and carry their warnings** (decision 66003).

| Before 0.11 | Now |
| --- | --- |
| `part.Fillet(r, edges)` (a kernel `Shape`) | `part.Fillet(edges, r)`, a `Part` |
| `part.Chamfer(d, d2, edges, face, options)` | `part.Chamfer(edges, d, options)`, `part.Chamfer(edges, d, d2, reference, options)` or `part.Chamfer(edges, d, angle, reference, options)`, a `Part` |
| `face.Fillet2D(r, vertices)`, `wire.Chamfer2D(…)` on kernel shapes | `sketch.Fillet2D(vertices, r)`, `sketch.Chamfer2D(vertices, d, d2?, reference?)`, a `Sketch`; on a `Curve`, a `Curve` |
| kernel `Shape`/`Solid`/`Face`/`Wire` `.Fillet`, `.Chamfer`, `.Fillet2D`, `.Chamfer2D` | internal: wrap the shape (`new Part(solid)`, `new Sketch(face)`, `new Curve(wire)`), or use the kernel's `FilletOperations` and `Fillet2DOperations`, which return a `Result` |
| a shorthand threw each warning as an error | its object carries the warnings; it throws only a failure, with that failure's warnings |
| `Operations.Chamfer(t, edges, length: 1, angle: Angle.FromDegrees(30))` | `Operations.Chamfer(t, edges, 1, Angle.FromDegrees(30))` |
- **Breaking: one set of forms per operation** (decision 66004). `Mirror`, `Scale`, `Split`, `Offset`, `Project`,
  `BoundingBox`, `Sweep`, `FillOutline`, `FindRegions`, `Trace`, `Revolve`, `Extrude` and `Thicken` each take kernel
  shapes in any list (`Op<T>(IEnumerable<T>) where T : struct, IShape`), a mixture (`IEnumerable<IShape>`), objects of
  one class (`IEnumerable<Part>`, `<Sketch>`, `<Curve>`) where the result's class follows, one shape (`IShape`) and one
  object. A `List<Box>` mirrored is a `Part` now, not a `ModelShape`; `BoundingBox(part)` is a `Result<Part>`. Code
  that passed a `List<Shape>`, a `List<Face>` or one shape compiles as before; `Sweep(face, …)`, `Sweep(edge, …)`,
  `Sweep(wire, …)` and `Sweep(shell, …)` now return `Result<ModelShape>`, not `Result<Part>`/`Result<Sketch>`: wrap
  the section as an object (`Sweep(new Sketch(face), …)`, `Sweep(new Curve(wire), …)`) for the typed result, or read
  `.Value` as the base kind.
- **Breaking: `ShapeList<T>.Upcast()` is `AsShapes()`**, on any sequence of shapes, keeping a `ShapeList`'s `Origin`.
- **Breaking: a revolve's axis is required, and `clean` is `ModelRevolveOptions.Clean`** (decision 66005).
- **Breaking: `Mirror`'s and `Split`'s plane, and `Scale`'s factor, are required** (decision 66006); write the old
  default, `Frame3D.XZ`, where it was left out (`Mirror(part)` → `Mirror(part, Frame3D.XZ)`), and `Scale(…, 1)` did
  nothing.
- **Breaking: `Thicken`'s list forms refuse a thickness of 0, NaN or an infinity** (decision 66004) with
  `ArgumentOutOfRangeException`, as its single forms did: a list of faces used to go to the kernel with it. Give a
  thickness other than zero.
- **Breaking: `Project(null)` throws `ArgumentNullException`** (decision 66004), not a `NullReferenceException` or a
  failure from inside; give the shapes to project.
- **Breaking: parameters renamed** (decision 66006): `toExtrude` → `profile`/`faces`, `toThicken` → `sheet`/`faces`,
  `bisectBy` → `plane`/`tool`, `sectionBy` → `plane`/`planes`. Only named arguments are affected.
- **Breaking: `Text` takes a `ModelTextOptions`, and its font is Liberation Sans by default** (decision 66007). Text
  that named no font was Arial where Arial is installed, Liberation Sans with a `font.substituted` warning elsewhere; it
  is Kerf's own Liberation Sans on every machine now, even where another copy is installed, so its shape changes where
  Arial was installed (Windows, macOS), and is the same everywhere. Name
  `Font = "Arial"` for the old look. `Text.Options` holds the options as used, in place of `FontName`, `FontPath`,
  `FontStyle`, `TextAlign`, `Align`, `TextPath`, `PositionOnPath` and `SingleLineWidth`. `Text.Path` is the path where
  the text is now, turned by its rotation and moved, located and mirrored with it, as `Polygon.Points` are (decisions
  67007, 67008); `Options.Path` is the path as given, so the options make the same text again.
- **Breaking: `ExportDxf` takes a `DxfWriteOptions`** (decision 66008); its `DefaultLayer` is a `DxfLayer`, and one not
  named `"0"` is refused.
- **Breaking: `Wedge` takes its top face's corners as `(X, Z)` pairs** (decision 66009), `TopMinimum` and `TopMaximum`,
  in place of `XMin`, `ZMin`, `XMax` and `ZMax`.
- **Breaking: typed values** (decision 66010): `CurveExtent.Target` is internal (read `Kind` and `TryGet`);
  `PlacementList` has one constructor per kind of value, and a face that isn't planar is the failure
  `modeling.not-planar`; `Face.Geometry` is `Face.PolygonKind`; `Face.TryGetPlane` gives a `Frame3D`, `default` when
  false; `VertexOperators` is gone, and so are the operators `+`, `-` and `&` on kernel shapes that a program outside
  Kerf could still compile and that then threw `MethodAccessException` when run (they were internal since ERR, but the
  compiler bound them): `v1 - v2` of two vertices, or `solid + solid`, is now a compile error, as ERR meant. Use the
  objects' operators (`new Part(solid) + other`) or the kernel's Booleans, which return a `Result`.

| Before 0.11 | Now |
| --- | --- |
| `Mirror(part)`, `Split(part)` | `Mirror(part, Frame3D.XZ)`, `Split(part, Frame3D.XZ)` |
| `Split(part, bisectBy: Frame3D.YZ)`, `Split(part, bisectBy: face)` | `Split(part, plane: Frame3D.YZ)`, `Split(part, tool: face)` |
| `Scale(shapes)` | `Scale(shapes, 1)` (it did nothing) |
| `Revolve(profile)`, `Revolve(profile, axis, angle, clean: false)` | `Revolve(profile, Axis3D.ZAxis)`, `Revolve(profile, axis, angle, new ModelRevolveOptions { Clean = false })` |
| `Extrude(toExtrude: s, 5)`, `Thicken(toThicken: f, 1)` | `Extrude(profile: s, 5)`, `Thicken(sheet: f, 1)` |
| `Section(part, sectionBy: Frame3D.XY)` | `Section(part, plane: Frame3D.XY)` (`planes:` for a list) |
| `Sweep(face, path)` gave `Result<Part>` | `Sweep(new Sketch(face), path)` for `Result<Part>`; `Sweep(face, path)` is a `Result<ModelShape>` |
| `edges.Upcast()` | `edges.AsShapes()` |
| `new Text("Kerf", 10, "Arial", null, FontStyle.Bold, (TextAlign.Left, TextAlign.Bottom), align, path, 0.5, null, rot)` | `new Text("Kerf", 10, new ModelTextOptions { Font = "Arial", FontStyle = FontStyle.Bold, HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Align = align, Path = path, PositionOnPath = 0.5, Rotation = rot })` |
| `t.FontName`, `t.TextAlign`, `t.TextPath` | `t.Options.Font`, `t.Options.HorizontalAlignment`/`VerticalAlignment`, `t.Options.Path` |
| `new ExportDxf(DxfVersion.R12, LengthUnit.Inch, ColorIndex.Red, tolerance: 0.01)` | `new ExportDxf(new DxfWriteOptions { Version = DxfVersion.R12, Unit = LengthUnit.Inch, DefaultLayer = new DxfLayer("0", ColorIndex.Red, null, null), Tolerance = 0.01 })` |
| `new Wedge(10, 5, 8, 2, 2, 8, 6)` | `new Wedge(10, 5, 8, (2, 2), (8, 6))` |
| `extent.Target is Axis3D a` | `extent.TryGet(out Axis3D a)` or `extent.Kind == CurveExtentKind.Axis` |
| `new PlacementList(points.Cast<object>())`, a mixed list | `new PlacementList(points)`; one list per kind |
| `face.Geometry == "RECTANGLE"` | `face.PolygonKind == PolygonKind.Rectangle` |
| `face.TryGetPlane(out var plane)` then `plane!.Value` | `face.TryGetPlane(out var plane)` then `plane` |
| `a + b` or `a - b` of vertices (compiled until now, and threw `MethodAccessException` when run) | `ShapeFactory.VertexAt(a.Point + (b.Point - Point3D.Origin))`; `a.Point - b.Point` is a `Vector3D` |
| `solid + other`, `face - face`, `a & b` on kernel shapes (the same) | `new Part(solid) + other`, `new Sketch(face) - face`, or the kernel's `BooleanOperations.Fuse`, `Cut` and `Intersect`, which return a `Result` |
