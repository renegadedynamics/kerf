# Python → .NET name map

**Names: [`docs/name-map/public.tsv`](../../docs/name-map/public.tsv)** (its `build123d` column), kept current by tests since 0.11 (unit R1); 0.11's renames are [`docs/name-map/renames/0.11.0.tsv`](../../docs/name-map/renames/0.11.0.tsv). This page explains the differences in behavior and idiom.

The port uses .NET naming: PascalCase members, properties for values, and methods for computations.
The tables below list only names that differ in more than case. A Python member that changes the
object has an immutable counterpart that returns a new value (see [design.md](design.md)). They map Python build123d
to Kerf.Modeling's names after unit 10M2, which redesigned the API for .NET (design.md, "The .NET API"); 10M2's own
changes are listed for Bento in [10m2-bento.md](10m2-bento.md).

## Enums

Members are PascalCase: `Align.MIN` → `Align.Minimum`, `Unit.MM` → `LengthUnit.Millimeter` (the kernel's, since 0.11; `LengthUnit.Millimeter.Symbol()` gives `"mm"`). `Intrinsic.XYZ` and
`Extrinsic.ZYX` are the kernel's `EulerSequence.IntrinsicXYZ` and `EulerSequence.ExtrinsicZYX` (one enum; its `default` is
`IntrinsicXYZ`).

| Python | .NET |
|---|---|
| `Align2D`, `Align3D` (an `Align` or a tuple of them) | `Alignment`: an `Align` converts implicitly; `new Alignment(x, y)` or `new Alignment(x, y, z)` |
| `Mode.ADD`, `SUBTRACT`, … (`mode=` on objects and operations) | Not ported: algebra mode only, combined with operators |
| `SortBy.LENGTH`, … | `ShapeKey.Length`, … |
| `FontStyle.BOLD`, `TextAlign.TOPFIRSTLINE`, … | The kernel's `Kerf.Fonts.FontStyle.Bold`, `Kerf.Fonts.TextAlign.TopFirstLine`, … (`using Kerf.Fonts;`) |
| `to_align_offset(min, max, align, center)` | `Alignment.Offset(min, max, center)` |

## Geometry

| Python | .NET |
|---|---|
| `TOLERANCE`, `TOL` | `Constants.Tolerance`, `Constants.LooseTolerance` |
| `VectorLike` tuples, `(x, y, z)` | `new Point3D(x, y, z)` for a position, `new Vector3D(x, y, z)` for an offset (no conversion from tuples) |
| `Vector`, `Vector(X=…)`, `vector.X = …` | The kernel's `Point3D`, `Vector3D`, `Direction3D`, with `PointExtensions` (unit 10Q2); constructor arguments, as they are immutable |
| `vector == other` (a tolerance) | `a.IsNear(b)` (a distance, 1e-5 by default); `PointComparer.Rounded` for sets; the kernel's `==` is exact |
| `vector.to_pnt()`, `.to_dir()`, `.wrapped` | `ToPoint()`, `ToDirection()`, `ToVector()` (they are the kernel's values) |
| `abs(vector)` | `vector.Magnitude` |
| `round(vector, n)` | `vector.Round(n)` |
| `format(v, ".3f")` | `v.ToString("F3")`: .NET's numeric formats |
| `Axis(origin, direction)` | `Axis3D.Through(origin, direction)` (the kernel's `Axis3D`) |
| `Axis.X`, `Axis.Y`, `Axis.Z` | `Axis3D.XAxis`, `Axis3D.YAxis`, `Axis3D.ZAxis` |
| `Axis(origin, end_point=…)` | `Axis3D.FromPoints(origin, endPoint)` |
| `Axis(edge)` | `Axis3D.Of(edge)` |
| `axis & shape`, `plane.intersect(shape)`, … | `axis.Intersect(shape)`, `plane.Intersect(shape)`: a `ShapeList<Shape>` |
| `repr(vector)`, `repr(plane)`, `repr(location)` | `ToString()` (the kernel's text, for logs) |
| `axis.position = …`, `axis.direction = …` | `axis.WithOrigin(…)`, `axis.WithDirection(…)` |
| `axis & other` (returns a union of types) | `axis.Intersect(other)`: an `IGeometry?`; pattern-match with `is Vector v` |
| `Location`, `Pos(x, y, z)`, `Rot(x, y, z)` | The kernel's `Placement`: `Placement.Translation(x, y, z)`, `Placement.Rotation(x, y, z)` with `Angle`s (`Translation(…)` and `Rotation(…)` with `using static Kerf.Topology.Placement;`), `Placement.At(p, x, y, z)` |
| `Location(plane)` | `Placement.FromFrame(frame)`; `frame * shape` places a shape on it |
| `location.position`, `.orientation` | `placement.Origin`, `placement.ToEulerAngles()` (three `Angle`s) |
| `location.position = …`, `.orientation = …` | `WithOrigin(…)`, `WithEulerAngles(x, y, z)`; on a shape `WithPosition(…)`, `WithEulerAngles(…)` |
| `location == other` (rounded to five places) | `placement.IsNear(other)` (a distance and an angle; `==` is exact); `PlacementComparer.Rounded` for sets |
| `location ** n` | `placement.Power(n)` |
| `location.wrapped` | the placement itself; `placement.Transform` (a `Transform3D`) |
| `RotationLike` tuples, `rotation=(x, y, z)` | `Placement.Rotation(Angle.FromDegrees(x), …)` |
| `Plane(origin, x_dir, z_dir)` | `Frame3D.At(origin, xDir, zDir)` (the kernel's `Frame3D`; there is no `Plane` type) |
| `Plane(origin, x_dir, y_dir=…)` | `Frame3D.FromXAndYDirections(origin, xDir, yDir)` |
| `Plane([p0, p1, p2])` | `Frame3D.ThroughPoints(p0, p1, p2)` |
| `Plane.XY`, `.XZ`, `.back`, `.isometric`, … | `Frame3D.XY`, `Frame3D.XZ`, `Frame3D.Back`, `Frame3D.Isometric`, …; `Plane.top`, `.front` and `.right` are `XY`, `XZ` and `YZ` |
| `plane == other` (rounded to five places) | `frame.IsNear(other)` (`==` is exact) |
| `plane.origin = …`, `.x_dir = …`, `.y_dir = …` | `WithOrigin(…)`, `WithXDirection(…)`, `WithYDirection(…)` |
| `plane.move(loc)` | `frame.Moved(placement)` |
| `plane.wrapped`, `.to_gp_ax3()`, `.to_gp_ax2()` | the frame itself (a `Frame3D`); `new CoordinateSystem(frame)`, `new Plane3D(new CoordinateSystem(frame))` |
| `plane.shift_origin((x, y))` (local coordinates) | `ShiftOriginBy(x, y)`; `ShiftOrigin(point)` takes a global point |
| `Matrix([[…], …])` | `GeneralTransform3D.FromValues(new double[,] { … })`, with `TransformExtensions` (unit 10Q2) |
| `matrix[r, c]`, `a * b` | `matrix.At(r, c)`, from zero; `a.Compose(b)` |
| `matrix.rotate(axis, angle)` | `matrix.Rotated(axis, angle)` |
| `matrix.wrapped` | Nothing: it is the kernel's |
| `BoundBox`, `BoundBox(bnd_box)` | The kernel's `BoundingBox`, with `BoundingBoxExtensions` (unit 10Q2); `BoundingBox.Empty` for the box of nothing |
| `box.add(x, tol)`, `box.intersects(o)` | `box.Including(p)`, `box.Union(o)`; `box.IntersectsNear(o)` |
| `BoundBox.find_outside_box_2d`, `.is_inside` (deprecated) | Not ported; use `Contains`, `Within` |
| `Color(color_like=…)`, tuples | Constructor overloads |
| `tuple(color)` | `color.R`, `.G`, `.B`, `.A`, or deconstruction |
| `color.wrapped` | `ToKerfColor()` |
| `Color.categorical_set(n, starting_hue=0xff0000)` | `Color.CategoricalSet(n, new Color(0xff0000))` |
| `GeomEncoder` (JSON) | Not yet ported |
| `Vector(vertex)` | `vertex.Point` |
| `Plane(face)`, `BoundBox(shape)` | `Frame3D.Of(face)`, `shape.Bounds()` |
| `plane.to_local_coords(shape)` | `frame.ToLocalCoordinates(shape)` (keeps the shape's class) |

## Topology

| Python | .NET |
|---|---|
| `Shape`, `Vertex`, `Edge`, `Wire`, `Face`, `Shell`, `Solid`, `Compound` | The kernel's `Kerf.Topology` structs, with extension members; they are made by the kernel's factories, `ShapeFactory.VertexAt(…)`, `ShapeFactory.FromEdges(…)`… (unit 10Q; 0.11, decision 3039) |
| `Mixin1D`, `Mixin2D`, `Mixin3D` | The kernel's `IShape1D`, `IShape2D`, `IShape3D` |
| `Part`, `Sketch`, `Curve` | `Part`, `Sketch`, `Curve`, over `ModelShape` |
| `Line`, `Polyline`… (an `Edge`, a `Wire`) | `Line`, `Polyline`… (a `Curve` holding one) |
| `shape.wrapped` | `model.Shape`; a kernel shape is itself |
| `shape.label`, `.color` on a topological shape | `shape.WithLabel(…)`, `.WithColor(…)` give the object of its dimension, which has them |
| `shape.topo_parent` | `list.Origin`; what needs a parent takes it (`box.ConvexityOf(edge)`, `Fillet(box, edge, r)`) |
| `edge.is_interior`, `shape.convexity` | `parent.ConvexityOf(edge) == Convexity.Concave`; `face.Convexity` |
| `shape.is_null`, `bool(shape)` | `IsEmpty` |
| `vertices()`, `edges()`, … `solids()` | `Vertices()`, `Edges()`, … `Solids()`, a selection, on an object (taking `Select`) or a struct alike. The kernel\'s array, with degenerate edges, is `AllEdges()` and so on |
| `vertex()`, `edge()`, `wire()`, `face()`, `shell()`, `solid()`, `compound()` | `SingleVertex()`, `SingleEdge()`, … `SingleCompound()` (a method can't share its type's name) |
| `locate(loc)`, `move(loc)`, `shape.location = …` | `Located(placement)`, `Moved(placement)`, `Located(placement)`: copies |
| `shape.label = …`, `.color = …` | `WithLabel(…)`, `WithColor(…)` |
| `relocate`, `clean()`, `fix()`, `mirror()`, `rotate()`, `scale()`, `translate()` | `Clean()`, `Fix()`, `Mirror()`, `Rotated()`, `Scale()`, `Translated()`: copies of the caller's class |
| `a + b`, `a - b`, `a & b` on a Part, Sketch or Curve | The same operators, typed (`Part + Shape` is a `Part`), or the methods `Add`, `Subtract`, `Intersect`, which give a `Result<T>` |
| `a + b`, `a - b`, `a & b` on a Solid, Face, Edge… | The same operators, giving the kernel's result as a `Shape` (one solid or a compound, a wire or a compound); `Fuse`, `Cut`, `Intersect` as in Python |
| `shape + None` | Not allowed: a null operand throws `ArgumentNullException`; add nothing with an empty list |
| `loc * shape`, `[locs] * shape` | The same operators, keeping the shape's class |
| `shape.split(tool, keep=Keep.TOP)` | `Split(tool, Keep.Top)`, returning a `ShapeList` (empty for nothing); `Keep.BOTH` is `SplitBoth(tool)` |
| `edge @ u`, `edge % u`, `edge ^ u` | `edge.PositionAt(u)`, `TangentAt(u)`, `PlacementAt(u)` (on curves too) |
| `edge.trim(a, b)` with floats or points | `Trim(a, b)`: each a `CurvePosition`, from a `double`, a `Vector` or a `Vertex` |
| `ShapeList.first`, `.last`, `shapes[-1]` | LINQ's `First()`, `Last()`; `shapes[^1]` |
| `filter_by(lambda)`, `sort_by(lambda)` | LINQ's `Where(e => …)`, `OrderBy(e => …)` (then `ToShapeList()` for a list) |
| `filter_by(GeomType.LINE)`, `filter_by(Axis.Z)`, `filter_by(Plane.XY)`, `reverse=True` | `Where(GeometryKind.Line)`, `ParallelTo(Axis3D.ZAxis)`, `ParallelTo(Frame3D.XY)`; `WhereNot(…)`, `NotParallelTo(…)` |
| `filter_by(Edge.is_closed)` (a `property`, or its name) | `Where(e => e.IsClosed)`; names aren't taken (unit 10M2) |
| `filter_by_position(Axis.Z, min, max, inclusive=(a, b))` | `Between(Axis3D.ZAxis, min, max, includeMinimum: a, includeMaximum: b)` |
| `sort_by(Axis.Z)`, `sort_by(SortBy.AREA)`, `reverse=True` | `OrderBy(Axis3D.ZAxis)`, `OrderBy(ShapeKey.Area)`; `OrderByDescending(…)` |
| `sort_by_distance(other)` | `OrderByDistanceTo(other)`, `OrderByDescendingDistanceTo(other)` |
| `group_by(Axis.Z)`, `group_by(SortBy.LENGTH)`, `group_by(lambda)` | `GroupBy(Axis3D.ZAxis)`, `GroupBy(ShapeKey.Length)`, `GroupByValue(e => …)`: a `ShapeGroups<T, TKey>`; `GroupByConvexity()` for the enum |
| `list > Axis.Z`, `list < Axis.Z`, `list | GeomType.LINE`, `list >> Axis.Z`, `list << Axis.Z` | `OrderBy(Axis3D.ZAxis)`, `OrderByDescending(Axis3D.ZAxis)`, `Where(GeometryKind.Line)`, `GroupBy(Axis3D.ZAxis).Last()`, `GroupBy(Axis3D.ZAxis).First()` |
| (none: a Kerf addition) | `Selector`, a selection as a value (`Edges().GroupBy(Axis3D.ZAxis).Last()`) that applies to a changed model; `Selector.For(shape, picked)` finds selectors for a picked face, edge or vertex, or a set of them (the guide's section 4) |
| (none: a Kerf addition) | Tags: `part.WithTag("lid", face)` names vertices, edges or faces of an object, kept by its placed copies; `Tagged("lid")`, `TaggedFace("lid")` and kin find them, `list.Tagged("lid")` in a selection, `Selector.Tagged` as a selector step; a constrained sketch's `Tag`, carried by `ToCurve` and `FindRegions` (the guide's section 4, "Tags"; decisions 3400 to 3405) |
| `list + list`, `list - list`, `list & list` | `AddRange`, `Except`, `Intersect` (a `ShapeList`) |
| `compound.get_type(Solid)` | `ElementsOfType<Solid>()` |
| `Compound(children=[…])` | `new Assembly([…])`; children hold no parent link |
| `Shape.cast(topods)` | Nothing: it is the kernel's shape; `ModelShape.For(shape)` for an object |
| `SkipClean()` context | `using (new SkipClean()) { … }` |
| (none: OCP integrates on one thread) | `using (ParallelVolumes.Use()) { … }`, or `parallelVolumes: true` on `cut`, `fuse`, `intersect` and `compute_volume`: volumes integrated on several threads, the same figures (guide, section 9) |
| `warnings.warn` | `obj.Warnings` (and a result's `Diagnostics`): carried by what each operation made, not global |
| `topo_explore_connected_edges`, `edges_to_wires`, … | `edge.ConnectedEdges`, `edge.ConnectedFaces`, `Operations.ConnectEdges`, …; `edge.FindCommonVertex(other)` |
| `topo_distance_to(shapes)` | Internal |
| `show_topology("Face")` | `ShowTopology(ShapeKind.Face)` |
| `filter_by_value(Edge.length, 3)` | `WithValue(e => e.Length, 3)` or `WithValue(ShapeKey.Length, 3)`; `WithoutValue(…)` for the rest |
| `ShapeHistory.merge` (in place), on `ModelHistory` | `Merge` returns a new record |
| `shape.mesh(tol)` (in place) | Not ported: a shape holds no mesh; `Triangulate` gives one (unit 10M1) |
| (ocp-tessellate, for viewers) | `Triangulate(…)` returns a `ShapeMesh` (faces, edges and vertices in the shape's order); `TriangulateTree()` a `MeshNode` tree for assemblies |
| `make_constrained_arcs(a, b, radius=r)`, `(a, b, c)`, `(a, center=p)`, `(a, radius=r, center_on=c)` | `new ConstrainedArcs(…)` (`ConstrainedArcs.Make(…)` as a result), its constructors, each target a `Tangent` (from an `Edge`, `Axis`, `Vector` or `Vertex`, or `new Tangent(edge, Tangency.Enclosing)`) |
| `make_constrained_arcs(a, b, center_on=c)` | `ConstrainedArcs.CenteredOn(a, b, c)` (`MakeCenteredOn` as a result): three targets would be ambiguous with the three-tangent form |
| `Face.make_gordon_surface(profiles, guides, tolerance=…)` | `new NetworkSurface(sections, rails, options)` (`NetworkSurface.Make(…)` as a result; 0.13, decision 3530): the profiles are `sections` and the guides `rails`, as in `Loft`. Each section must cross each rail once, within a tenth of the tolerance, or it is refused; the surface is measured against every curve, and `Report` says how far it is (a `Figure`, its value and how it was obtained: `Measured`, decision 3483) and where each curve lies on it. build123d returns the OCCT surface unchecked |
| `make_constrained_lines(a, b)`, `(a, axis, angle=…)`, `(a, axis, direction=…)` | `new ConstrainedLines(…)` (`ConstrainedLines.Make(…)`), its constructors |

## Objects

| Python | .NET |
|---|---|
| `Box(1, 2, 3, align=…, rotation=…)` | `new Box(1, 2, 3, placement: …, align: …)`, a placement applied after the alignment (it may move the box too); `align: null` is the object's default, `Align.None` no alignment |
| `rotation=(x, y, z)` | `placement: Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(y), Angle.FromDegrees(z))` |
| `mode=Mode.PRIVATE` | Not ported |
| `box.box_height`, `rect.rectangle_height` | `Height`, `Height` (as Python names them) |
| `Line(p1, p2)`, `Polyline(*pts, close=…)` | `new Line(p1, p2)`, `new Polyline(pts, close: …)` or `new Polyline(p1, p2, …)` |
| `CenterArc(c, r, start, arc_size)` with a float or a limit (`Shape`, `Axis`, …) | Two overloads: `double arcSize`, or a `CurveExtent` (from a shape, axis, location, plane or point); the same for `TangentRadiusArc`, the conic arcs and `PolarLine`'s length |
| `BlendCurve(curve0, curve1, continuity=ContinuityLevel.C2, end_points=…, tangent_scalars=…)` | `new BridgeCurve(new BridgeEnd(curve0, 1.0), new BridgeEnd(curve1, 0.0))` (0.13, decision 3442; build123d's default `end_points` are the closest pair of the curves' vertices, so 1.0 and 0.0 stand for it only where curve0's end and curve1's start are that pair, else give the closest ends' fractions): each end a curve and a fraction of its length (0 its start, 1 its end) or a point on it, anywhere along it, with `Continuity` (`GeometricContinuity.G0` to `G3`, default `G2`; build123d's C0, C1, C2 are G0, G1, G2), `Weight` (the tension: the speed as a multiple of the chord) and `Flip` (inside a curve). At an end of a curve the bridge always leaves outward, where Kerf's `BlendCurve` (0.12 and earlier, ported from build123d's) ran back along the curve from curve0's start or curve1's end, and its weights broke C2; `Report` measures both joins |
| `Edge.project_to_shape(target, direction=…)`, `Wire.project_to_shape(…)` | `ProjectedCurve.Make(curve, faces, new ProjectionOptions { Direction = … })` (0.13, decision 3719): one edge on the faces, along the direction (both ways) or, with none, square to them; where build123d returns every piece OCCT's projection makes, Kerf traces the projection into branches and takes one (`Near`) or refuses them, trims it where it leaves the faces (`Report.Start`, `Report.End`) and measures it against the true projection (`Report.Deviation`, a `Figure` whose basis, `AtLeast`, says the truth may be larger: decision 3483) |
| `Face.intersect(face)` as a curve, OCCT's `BRepAlgoAPI_Section` of two faces | `SectionCurve.Make(faceA, faceB)` (0.13, decisions 3637, 3719): the curve where two faces meet, as one edge, measured against both; `SectionCurve.FromViews(curveA, directionA, curveB, directionB)` for the two-view curve. "Section" is Kerf's word for where shapes meet; "intersect" is the Boolean common |
| `ConstrainedArcs(…, selector=lambda arcs: …)` | `new ConstrainedArcs(…, selector: arcs => …)`, the selector returning edges; `center_on` with two targets is `ConstrainedArcs.CenteredOn(…)` |
| `GridLocations(…) * Circle(1)`, `Locations(…)` | `new GridPlacements(…) * new Circle(1)`, `new PlacementList(…)`: the word is Placement |
| `Text(txt, font_size, font=, font_path=, font_style=, text_align=(h, v), align=, path=, position_on_path=, single_line_width=, rotation=)` | `new Text(txt, fontSize, font, fontPath, fontStyle, textAlign: (h, v), align, path, positionOnPath, singleLineWidth, rotation)`; `Operations.MakeText(…)` for a `Result<Text>` (unit 13E) |
| `text.txt`, `.font_size`, `.font`, `.font_path`, `.text_path`, … | `Content`, `FontSize`, `Font`, `FontPath`, `TextPath`, …: the font and path used, as build123d resolves them (`FontPath` null for Kerf's own Liberation Sans) |
| `Compound.make_text(…)` | `Text.Make(…).Value.Shape`: the text's compound |
| `FontManager().available_fonts()`, `find_font(name, style)`, `register_font(path)` | The kernel's `FontLibrary.System.Fonts`, `FontLibrary.System.Find(name, style)`, `FontLibrary.Scan(folders)` or `Font.Read(stream)` (`Kerf.Fonts`) |
| An object that can't be made from its values (`ValueError`, `RuntimeError`, an OCCT error: `Triangle(a=1, b=1, c=3)`, `RadiusArc` too small, a `Spline` through points too close) | `ModelingException` (an `InvalidOperationException`), carrying the error a `Result` would: `Error`, with its `Code`, and `Diagnostics`. An argument wrong on its own (a null, too few points, a missing angle) stays an `ArgumentException` (kernel decision 2013) |
| (none: a Kerf addition) | Each object's constructor as a factory returning its `Result`: `Box.Make(…)`, `Spline.Make(…)`, `Triangle.Make(…)`, …, with the constructor's parameters (0.11, decision 3037); `ConstrainedArcs.CenteredOn` is `MakeConstrainedArcsCenteredOn`. A `Result<Part>`, `Result<Sketch>` or `Result<Curve>`, holding the object |

## Operations

| Python | .NET |
|---|---|
| `extrude(face, 5)`, `fillet(edges, 1)`, … | `Operations.Extrude(face, 5)`, `Operations.Fillet(edges, 1)`, …; with `using static Kerf.Modeling.Operations;` just `Extrude(face, 5)` |
| `extrude(…, dir=, both=, taper=, clean=)` | `Extrude(face, amount, new ExtrudeOptions { Direction = …, Both = …, Taper = …, Clean = … })` |
| `extrude(…, until=Until.NEXT, target=t)` | `Extrude(face, Until.Next, t, options)` |
| `extrude` of a wire then `offset`, by hand (a Kerf addition) | `Extrude(curves, amount, new ModelExtrudeOptions { Thin = ThinWall.Centered(2) })`; also `SecondAmount`, `SecondTaper`, `StartOffset`, `EndOffset` and `ExtendTarget` |
| (none: a Kerf addition) | `Revolve(profile, axis, Until.Next, target)`, and `ModelRevolveOptions { SecondAngle, BothDirections }` |
| (none: a Kerf addition) | `Rib(part, line, direction, thickness)`, `Web(part, lines, direction, thickness)`, `Pipe(path, radius, wall)`, `BoundingBox(shape, margin)`, `Chamfer(part, vertices, distance)` for a solid's corners |
| `Locations` along `edge.locations(…)` | `CurvePlacements.ByCount(curve, n)` and `BySpacing(curve, d)`, spaced by length, a closed curve's first not repeated |
| (none: a Kerf addition) | `ModelHoleOptions { DrillPoint, FarSide }` on the `Cut…Hole` operations; `Frame3D.TangentTo(face, point)`, `Frame3D.Between(face, face)` |
| `sweep(…, multisection=, is_frenet=, transition=, normal=, binormal=, clean=)` | `Sweep(sections, path, new SweepOptions { … })` |
| `offset(…, openings=, kind=, side=, closed=, min_edge_length=)` | `Offset(obj, amount, new OffsetOptions { Openings = [..], Kind = …, … })`; `Kind.Arc` or `Kind.Intersection`: `Kind.TANGENT` has no counterpart (it gave the mitre's result or nothing in 2D, and 3D offsets refused it; kernel decision 1982) |
| `thicken(…, normal_override=, both=, clean=)` | `Thicken(faces, amount, new ModelThickenOptions { … })` |
| A failure (`ValueError`, `RuntimeError` from fillet, chamfer, offset, loft, draft) | A failed `Result<T>` with a code (`ModelingDiagnostics`) from the operation (`Fillet`, `Extrude`, …; unit 10M3) |
| `DraftAngleError` | A failed `Result<Part>`, code `modeling.draft-failed`, the face as the diagnostic's shape |
| A union return (`Part \| Sketch \| Curve \| Compound`) | Typed for a Part, Sketch or Curve given (`Mirror(part)` is a `Part`); `Compound` for a mix, a `Part`, `Sketch` or `Curve` at run time by Python's dimension rule |
| `chamfer`/`fillet` of edges, of vertices | `Part`, and `ModelShape` (a `Sketch` or `Curve`) |
| (none: a Kerf addition) | `Chamfer(…, options: new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue })`: a chamfer past the end of a face too narrow for it, as if the face went on; refused by default (the kernel's `docs/api/fillets.md`) |
| (none: a Kerf addition) | `Chamfer(…, options: new ChamferOptions { TightCorners = TightCorners.Collapse })`: a chamfer past corners tighter than its length, collapsing them to points (the kernel's `docs/chamfer-corners.md`) |
| (none: a Kerf addition) | `Fillet(…, options: new ModelFilletOptions { TightCorners = TightCorners.Collapse })`: a fillet past corners tighter than its radius, using them up (the kernel's `docs/fillet-corners.md`) |
| (none: a Kerf addition) | `Chamfer(…, options: new ChamferOptions { WorkLimitScale = 4 })`: how much more work than its counted budget Kerf's own construction may do where OCCT's chamfer fails (1 by default; time is bounded with `Cancellation.Within` instead; the guide's section 5) |
| (none: build123d has no equivalent; a Kerf addition) | `FindRegions(curves, frame)`: a face for every bounded region of curves in one plane, crossing, overlapping or with tails, as Fusion's profiles, in a stable order; a `Result<Sketch>` warning of curves that enclose nothing (the guide's section 3) |
| (none: build123d has no constraint solver; a Kerf addition) | `Kerf.Sketching`, a package of its own over Kerf.Modeling: `new ConstrainedSketch(frame)`, its points, lines, circles and arcs drawn roughly with ids, constraints and driving or driven dimensions, then `Solve()`, a `Result<SketchSolution>` whose `Edges()` `FillOutline` and `FindRegions` take (the guide's section 10) |
| `project(points, workplane)` | `ProjectPoints(points, workplane)`, returning the points |
| `make_face(edges)` | `FillOutline(edges)`: one face from one closed loop; a curve given that isn't part of the face (a line across it, a tail, a second loop) throws `ModelingException` with `modeling.curves-left-out`, where build123d keeps the first wire and drops the rest silently (decision 2471). Faces from any set of curves: `FindRegions` |
| `full_round` (scipy's Voronoi) | `FullRound`: the exact circle touching the edge and both neighbours (closed form for lines and arcs, Newton's method from the Voronoi estimate for other curves), where build123d's is the Voronoi estimate itself; refused with `modeling.no-solution` where no such circle fits (kernel decision 2749) |
| `insert`, `add`, `make_brake_formed`, sheet-metal `thicken` | Not yet ported (builder mode; sheet metal in phase 7) |

## Import and export

| Python | .NET |
|---|---|
| `import_brep(path)` | `Importers.ImportBrep(stream or path, limits, token)` |
| `import_step(path)` | `Importers.ImportStep(stream or path, limits, token)`: the file's tree, assemblies as compounds with `AssemblyChildren`, labels and colours; natively one shape, or a compound of the file's shapes |
| `import_stl(path, model_unit)` | `Importers.ImportStl(stream or path, modelUnit, limits, token)`: a `Face` holding the triangles |
| (none) | `Importers.ImportGltf(stream or path, modelUnit, limits, token)`: parts and assemblies with names and colours |
| `export_brep(shape, path)` | `Exporters3D.ExportBrep(shape, stream or path)` |
| `export_step(shape, path, unit, write_pcurves, precision_mode, timestamp=…)` | `Exporters3D.ExportStep(shape, stream or path, StepWriteOptions, token)`: a `string` time stamp (`datetime.isoformat()`'s); assemblies, product names and colours on the the kernel backend, natively the shape's compound alone |
| `export_stl(shape, path, tolerance, angular_tolerance, ascii_format)` | `Exporters3D.ExportStl(shape, stream or path, StlWriteOptions, token)` |
| `export_gltf(shape, path, unit, binary, linear_deflection, angular_deflection)` | `Exporters3D.ExportGltf(shape, stream or path, GltfWriteOptions, token)`; to a stream, a `.gltf` embeds its buffer |
| `Mesher(unit).add_shape(shape, linear_deflection, angular_deflection)` then `write("x.3mf")` | `Exporters3D.ExportThreeMf(shape, stream or path, ThreeMfWriteOptions, token)` |
| `ExportDXF(version=DXF2013, unit=Unit.MM, color, line_weight, line_type)` | `new ExportDxf(DxfVersion.R2013, Unit.Millimeter, color, lineWeight, lineType, tolerance)`: immutable, each `Add…` returning a new exporter; `DxfVersion.R12` as well (kernel decision 2011) |
| `exporter.add_layer(name, color=, line_weight=, line_type=)` | `WithLayer(name, color, lineWeight, lineType)`; a duplicate name, a forbidden character or a weight DXF hasn't got is `ArgumentException` |
| `exporter.add_shape(shape or shapes, layer="")` | `WithShape(shape, layer)`, `WithShape(shapes, layer)`; the layer must have been added (`""` is `"0"`) |
| `ExportDXF().add_shape(drawing.visible_lines).add_shape(drawing.hidden_lines, layer=…)` | `WithDrawing(lineDrawing, visibleLayer, hiddenLayer)`, from `Kerf.Drawing`'s `ProjectLines` |
| `exporter.write(path)` | `Write(stream or path, token)`: a `Result`, warning `modeling.dxf-not-planar` of edges off the XY plane; `WriteToString()` |
| (none: text in an exported drawing) | `Kerf.Drawing`'s `DrawingNote.Make(text, position, NoteStyle)` and `LineDrawing.WithNotes(…)`; `ExportDxf(textOutput: TextOutput.Text)` or `ExportDxf(fillOutlines: false)` (unit 13N), `WithDrawing(…, notesLayer)`, `WithNotes(notes, layer)` (unit 13F2) |
| `TechnicalDrawing(designed_by, design_date, page_size, title, sub_title, drawing_number, sheet_number, drawing_scale, …)` | `new Sheet(pageSize, orientation) { TitleBlock = new TitleBlock { Title, PartNumber, Scale, Units, Date, Author, Sheet }, Views = [new SheetView(drawing, center, scale)] }.Draw()`: a `LineDrawing` in millimetres with the views on it, not a sketch of faces (`Kerf.Drawing`, unit 13F2) |
| `PageSize.A4`, `PageSize.LETTER`, `LEGAL`, `LEDGER` | `Kerf.Drawing.PageSize.A4`, `Letter`, `Legal`, `Ledger`; and `AnsiC`, `AnsiD`, `AnsiE` (`AnsiA` is `Letter`, `AnsiB` `Ledger`) |
| `LineType.HIDDEN`, `LineType.ISO_DASH`, … | `LineType.Hidden`, `LineType.IsoDash`, …; the DXF name from `Export2D.LineTypeDefinition(type).Name` |
| `ColorIndex.RED`, … `LIGHT_GRAY` | `ColorIndex.Red`, … `LightGray` |
| `Export2D.LINETYPE_DEFS`, `LTYPE_SCALE`, `DEFAULT_LINE_WEIGHT`, `PARAMETRIC_TOLERANCE` | `Export2D.LineTypeDefinition(type)`, `LineTypeScale(unit)`, `DefaultLineWeight`, `ParametricTolerance` |
| (none: async I/O) | `Importers.ImportBrepAsync`, `ImportStepAsync`, `ImportStlAsync`, `ImportGltfAsync`, `Exporters3D.ExportBrepAsync`, `ExportStepAsync`, `ExportStlAsync`, `ExportGltfAsync`, `ExportThreeMfAsync` and `ExportDxf.WriteAsync`, by stream or path, with a token: the file read into memory asynchronously, then parsed, or made in memory, then written asynchronously (unit 14G; guide.md section 8). The modelling operations have no async forms (guide.md section 9) |
| `ValueError` from a reader | `ArgumentException`; past an `ReadLimits` limit, `InvalidDataException` |
| `FileNotFoundError` (no file, or `export_stl`'s missing folder) | `FileNotFoundException`, `DirectoryNotFoundException` (every exporter) |

## Not yet ported

- Builder mode (`BuildLine`, `BuildSketch`, `BuildPart` and the objects' and operations' builder behaviour): phase 5.
- The drafting module's sketch objects (`Draft`, `DimensionLine`, `ExtensionLine`, `Arrow`, `ArrowHead`, and
  `TechnicalDrawing` as a sketch of traced lines and text faces): `Kerf.Drawing`'s `Sheet` makes a sheet as a line drawing
  instead.
- `export_obj`, `export_to_pcbway`, `Mesher` as a class (its metadata, `read`, STL through lib3mf), `import_svg` and
  `ExportSVG` (the kernel's `Kerf.Drawing` projects hidden lines and writes SVG, guide.md section 8); `ExportDXF`'s
  binary DXF (`write(…, ascii_format=False)`); STEP's names, colours and assemblies natively (XCAF isn't bound); the glTF
  export's UVs and PBR materials.

## Deliberate differences

- `Text` (unit 13E; the kernel's decisions 2020 to 2024): a character the font has no glyph for fails, naming it, where
  build123d draws the font's empty box; an empty text fails where build123d gives no faces, and a size of 0 fails where
  build123d crashes the process. Kerning is GPOS's where a font has it, which FreeType, and so build123d, ignores; a tab's
  stops are at whole multiples of eight; a synthesised italic is a 10° shear, not also 1.5% smaller; a character of
  several faces follows a path as one, where build123d turns each face to the tangent at its own centre; a font missing
  is Liberation Sans, with a warning; a single-stroke font is known by its name ("olf …", or "SingleLine"), not by being
  build123d's bundled one; and the outlines are the font's exactly, not FreeType's 26.6 pixels (the same to 1e-13 on a
  TrueType font of 2,048 units to the em, 2e-6 on others).
- `ExportDxf` writes splines exactly, rational ones with their weights, where build123d's `to_splines` makes every
  spline a polynomial cubic within 1e-3; scales line types to the unit, where build123d's are 10 times too long in
  inches and 2.54 times or more in centimetres and metres; projects edges off the XY plane (a tilted circle is an
  ellipse) where build123d drops Z; and refuses a shape on a layer that wasn't added (kernel decision 2010).

- `Color(0)` (black as a hex code) is black. build123d treats the 0 as "no colour code" and
  returns white.
- Python's FutureWarning for `Plane.shift_origin((x, y))` isn't ported. That warning covers a
  change in meaning, and the port has only ever had the new meaning: a 2-tuple is a local coordinate.
- Run-time argument-type checks (for example `Rotation("text")` raising TypeError) have no
  counterpart, because the compiler rules those calls out.
- Exceptions: a failure a caller should expect (a fillet, chamfer, offset, loft, draft or spline that can't be
  built, a Boolean that fails, a file that can't be read) is a failed `Result<T>` with diagnostic codes; the operators
  and constructors, which can't return one, throw `ModelingException`, an `InvalidOperationException` carrying the same
  error (unit 10M3; kernel decision 2013), and each object has a `Make…` operation returning the `Result`. Misuse
  stays .NET's: `ValueError` becomes `ArgumentException` (`ArgumentNullException` for a missing input), except where
  the shape being operated on is empty, which throws `InvalidOperationException` (the object's state, not an argument,
  is at fault). `RuntimeError` becomes `InvalidOperationException`. The messages are .NET sentences (unit 10M2).
- `ConvexPolyhedron` merges points closer than 1e-6, leaves out a corner within 1e-6 of the hull of the others where
  it would make a face thinner than that, and builds each flat side (corners within 5e-8 of one plane) as one face;
  build123d makes a face of each of Qhull's triangles and cleans. A set with no volume throws `ModelingException`
  (`modeling.hull-failed`), where SciPy raises `QhullError`. `ConvexPolyhedron.Make` gives the same as a
  `Result<Part>` (kernel decisions 1993, 1996 and 2013).
- `Hole`, `CounterBoreHole` and `CounterSinkHole` always take a depth: build123d's go through the builder's part when
  given none, and Kerf has no builders, so a hole given none threw `ArgumentException` "No depth provided", as
  build123d's does outside a builder. A hole into a part, through or blind, is `CutHole`, `CutCounterBoreHole` or
  `CutCounterSinkHole`, which take the part and the holes' locations. Through, they cut all of the part ahead of the
  start plane along the hole's axis, and behind it only what lies between the start plane and the surface of the face
  it starts on (the wedge of a tilted or curved start face), where build123d's plain `Hole` reaches its builder's
  largest size both ways and its counterbore and countersink as far behind; a hole that starts inside the part, on no
  face's surface or in a concave corner, points into it, removes nothing, has no seat for its head or removes it all
  fails with `modeling.hole-failed`; and `CutCounterSinkHole`'s angle has no default and
  comes before the depth, where build123d's `CounterSinkHole` defaults it to 82 after the depth (decision 2946).
- `Polygon` (the object) closes a polygon whose ends are 1e-7 to 1e-6 apart, which build123d leaves open
  (kernel decision 1994).
- `Operations.ConvexHull` samples curves to a deflection, not 2 / tolerance points an edge, and makes each joining line
  touch its curves, so its hull is exact where build123d's is within half a sample's spacing (kernel decision 1997).
- `FillOutline` fails, with `modeling.curves-left-out`, when an edge it was given isn't part of the face it makes;
  build123d's `make_face` takes the first wire the edges join into and drops the rest without a word, so which face
  comes out depends on the order. An edge given twice, or lying along the loop, isn't left out (decision 2471).
- `Extrude`, `Revolve`, `Sweep` and `Thicken` of something that has no faces but isn't empty (a sketch of points, a
  curve) fail with `modeling.no-faces`, and `Loft` with a section of that kind, where build123d gives an empty part
  (its loft, as Kerf's did, says more than one wire is required); a `fillet` or `chamfer` of a shape of mixed
  dimensions fails with `modeling.mixed-dimensions` where build123d raises "Invalid object dimension"; and edges or
  faces given to `Fillet`, `Chamfer` or `Draft`, or as `Offset`'s openings, that aren't the shape's own fail with
  `modeling.foreign-selection`, where build123d's offset leaves such an opening out without a word (Swarf's request 12).
- `draft` of a face that isn't a plane, cylinder or cone fails with `modeling.draft-failed`, naming the faces, where
  build123d raises `ValueError` "Draft not supported on face(s) with geometry: SPHERE"; `loft` through sections with
  different numbers of holes fails with `construction.loft-sections-differ`, naming them, where build123d raises
  `ValueError`; a 2D or 1D `fillet` or `chamfer` of another copy's vertices fails with `modeling.foreign-selection`,
  where build123d's 2D one leaves those corners as they were and its 1D one finds them by position (Swarf's request 14).
- A 1D `fillet` or `chamfer` of a curve of several separate pieces edits each piece at its own vertices; build123d
  edits the first wire and drops the others (decision 2471).
- Positions along a reversed wire follow its orientation (decision 3418): `PositionAt`, `TangentAt`, `PlacementAt`,
  `ParameterAt`, `ParameterAtPoint`, `StartPoint`, `EndPoint`, `Trim` and kin walk a wire as `Edges()` gives its edges,
  each the way it runs in the wire, so a reversed open wire starts at its other end and a reversed closed one runs the
  other way round. build123d's `position_at`, `start_point` and kin turn a reversed wire's position round and then walk
  edges that already run reversed, so its reversed open wire starts where the forward one does, and its reversed closed
  wire starts at another corner but runs the same way round, against its own `edges()`. Forward wires and edges agree
  with build123d.
- A `Vertex` given as a constrained-arc target or centre is its point. build123d adds the vertex's
  position to its point, which counts the position twice for a moved vertex.
