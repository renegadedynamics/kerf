- **One way to fail** (batch A1 of the 0.10 API review; kernel decisions 4101 to 4112). An operation whose failure a
  caller should expect returns a `Result<T>` with a code, the shapes concerned and numbers as values; exceptions are for
  misuse (a null, a NaN, a value out of range, the wrong kind of input) and cancellation; a member that can't return a
  `Result` (a constructor, an operator, a property) is a documented shorthand of one that does and throws only
  `ModelingException`, with that result's diagnostics; a query a shape's kind may have no answer to is null. The breaks
  below each say what a caller does.
- **Breaking: `Selector.Apply(Shape)` returns `Result<ShapeList<Shape>>`,** a failure with
  `modeling.selector-not-applicable` (the step as its `step` value, the shapes it couldn't measure) where it threw that as
  a `ModelingException` (decision 4101). Inside, a step's measure throws the layer's own failure, which is caught by its
  type, where five of .NET's exception types were caught to find out. **What a caller does:** read the result
  (`TryGetValue`, `IsFailure`, `Error`) in place of catching; `.Value` throws as any failed result's does.
- **Breaking: queries with no answer for a shape's kind are null, never a throw** (decision 4102). An edge's or wire's
  `Radius` is `double?`, null where the curve isn't a circle (it threw `InvalidOperationException` "Shape could not be
  reduced to a circle"), as a face's already was. `Center(CenterOf)` is `Point3D?`: null for a solid's or a compound's
  `CenterOf.Geometry` (it threw `ArgumentException`) and a shell's but by its `BoundingBox` (it threw
  `NotSupportedException`); a vertex's is its point, whichever is asked (it threw). A face's `Length` and `Width` are
  null for a cylindrical face (they threw `NotImplementedException`), as for other faces that aren't planes. **What a
  caller does:** test for null (`edge.Radius is { } r`), or `.Value` where the kind is known; drop the catches.
- **The centre of mass of a compound of vertices is their mean point** (decision 4102), where `Center()` threw
  `NotSupportedException`.
- **Breaking: sorting or grouping by a measure a shape hasn't throws `ModelingException` with the new
  `modeling.not-measurable`** (`ModelingDiagnostics.NotMeasurable`), naming the shape (decision 4102): `GroupBy`,
  `OrderBy`, `OrderByDescending` by `ShapeKey.Radius` over straight edges, by `ShapeKey.Length` over vertices. They threw
  a plain `InvalidOperationException` "a vertex has no length". **What a caller does:** catch `ModelingException`, or
  filter first (`Where(GeomType.Circle)`).
- **New: `ModelShape.Measure(Dimension?)`, the mass properties as a `Result`** (decision 4102): a part's volume, centre
  and moments, a sketch's area's, a curve's length's, to the precision `Volume` and `Area` use, failing with the
  kernel's `measurement.unconfirmed` where they throw it. `Volume`, `Area` and `Center()` are its shorthands.
- **Breaking: a warning an operation's result carries no longer reaches the `Warnings.Capture()` scopes too** (decision
  4103; Swarf's request 14 follow-up, the review's row 3(a)). A scope collects what no result carries: the shorthands'
  warnings, `Tessellate`'s, and those of an operation that then failed. So a caller reading both the
  result and the scope sees each warning once, where it saw it twice. An operation inside another (a hole's Boolean)
  hands its warnings to the outer result. **What a caller does:** read an operation's warnings from its result; drop
  any de-duplication of the scope against it.
- **Breaking: `ModelingDiagnostics.TryGetInvalid(Exception, out Shape)` is removed** (decision 4104). **What a caller
  does:** `catch (ModelingException e) when (e.TryGetInvalid(out var invalid))`, which is the same.
- **Breaking: `Operations.MakeFace`, `MakeHull`, `FullRound`, `Section` and `Trace` return `Result<Sketch>`** (decision
  4105), so every operation in `Operations` that can fail returns a result (the pure computations `Mirror`, `Scale`,
  `BoundingBox`, `ProjectPoints` and `ProjectWorkplane` return the value). `MakeFace` of curves that don't close fails with the new
  `modeling.loop-not-closed` (`ModelingDiagnostics.LoopNotClosed`), saying where the loop is open and carrying the
  curves, where it threw `ArgumentException` "Face can only be created with closed wires"; `modeling.curves-left-out`
  and `modeling.loop-touches-itself` are failures, where they were thrown. `FullRound` where the geometry takes no full
  round (an edge without a neighbour at each end, an arc that can't end on one) fails with `modeling.no-solution`, where
  it threw `ArgumentException`. A null argument throws `ArgumentNullException` (it was `ArgumentException`). **What a
  caller does:** read the result; `MakeFace(curves).Value` where the curves are known to close.
- **New: `Operations.Hollow(Part, double, OffsetOptions?)`, a hollow part as a `Result`** (decision 4106), the faces in
  `Openings` left open, with no openings a closed hollow solid. `shape.Hollow(…)` is its shorthand, and throws only
  `ModelingException`: where the kernel made no shape it threw a plain `InvalidOperationException` "hollow Error", and
  now `modeling.offset-failed`.
- **Breaking: `Offset3D` leaves the public API** (decision 4106): it is `Operations.Offset` of a part with
  `OffsetOptions.Openings`. **What a caller does:** `Offset(part, thickness, new OffsetOptions { Openings = [..faces] })`.
- **Breaking: `MaxFillet` and `MaxChamfer` return `Result<double>`** (decision 4107): a failure with
  `modeling.fillet-failed` or `modeling.chamfer-failed` where no size that builds was found within the halvings (they
  threw `InvalidOperationException` "Failed to find the max value…"), and with `modeling.foreign-selection` where an edge
  isn't the shape's own (they threw it as a `ModelingException`). New: `Part.FilletSizeLimit(edges)` and
  `Part.ChamferSizeLimit(edges)`, the kernel's limit from the geometry without trying, on a part. **What a caller
  does:** `.Value`, or read the result.
- **Breaking: the importers take an `ImportOptions` and the cancellation token last, and all return
  `Result<ModelShape>`** (decision 4108). New: `ImportOptions` (`Limits`, and `Name`, what STEP's messages call the
  data). `ImportStep(Stream, ImportLimits?, CancellationToken, string name)`, whose token came before the name while
  `ImportStepAsync`'s came after, is `ImportStep(Stream, ImportOptions?, CancellationToken)`; every importer's
  `ImportLimits? limits` is `ImportOptions? options`. `ImportBrep` returns a `Part`, `Sketch` or `Curve` by what was read
  (it returned a `Shape`), and `ImportStl` a `Sketch` of the one face holding the triangles (it returned the `Face`).
  **What a caller does:** pass `new ImportOptions { Limits = …, Name = … }`; take the shape as `read.Value.Shape`, an
  STL's face as `read.Value.SingleFace()`.
- **Breaking: the forms of `Fillet`, `Chamfer` and `Draft` without a target are removed** (decision 4109):
  `Fillet(IEnumerable<Edge>, double)`, `Fillet(IEnumerable<Vertex>, double)`, `Chamfer(IEnumerable<Edge>, …)`,
  `Chamfer(IEnumerable<Vertex>, …)` and `Draft(IEnumerable<Face>, Plane, double)` found the target from where the
  selection was made, which any LINQ step lost, and then threw `ArgumentException`. **What a caller does:** pass the
  part first: `Fillet(part, part.Edges()…, r)`.
- **Breaking: `SkipClean` is removed** (decision 4110), an ambient switch beside each operation's `Clean`. A Boolean
  always cleans (a clean that would spoil or change its result is still left out, with `modeling.not-cleaned`).
  **What a caller does:** where an operation offers it, `Clean = false` in its options.
- **`Face.IsInside` reads the kernel's `IsOnFace` result** (decision 4111): it throws `ModelingException` with
  `modeling.classification-unknown` where the point can't be decided, as before, without catching the kernel's
  `ArithmeticException`.
- **The shorthands' failures are `ModelingException`:** `Triangulate`'s was already (the guide said
  `InvalidOperationException`); `Offset3D`'s and `Hollow`'s "made no shape" were plain `InvalidOperationException`s
  (decision 4106). `MakeHull` of edges along one line (one, or several whose hull runs there and back) fails with
  `modeling.hull-failed`, where it threw `ArgumentException` "Face can only be created with closed wires" or succeeded
  with a face of no area; of edges of next to no size, with `modeling.hull-failed` where it failed with the kernel's
  `engine.null-object`.
- **Breaking: more failures that threw .NET's exceptions are coded** (decisions 4105 and 4113). New:
  `modeling.not-planar`, `modeling.face-failed`, `modeling.extrude-failed`, `modeling.path-not-joined`
  (`ModelingDiagnostics.NotPlanar`, `FaceFailed`, `ExtrudeFailed`, `PathNotJoined`).
  - `MakeFace` of a closed loop that isn't planar fails with `modeling.not-planar`; `Face.Make` throws it as a
    `ModelingException` (it threw `ArgumentException` "wires not planar"), and `modeling.face-failed` where the wires
    bound no single face or don't lie on the surface (it threw `ArgumentException` or `InvalidOperationException`).
    `Face.MakeSurface`, `MakeSurfacePatch`, `MakeHoles` and `SewFaces` throw `modeling.face-failed` too, and
    `MakeSurfacePatch` given no constraints throws `ArgumentException` (misuse; it threw `InvalidOperationException`).
  - `Extrude(…, Until, target)` fails with `modeling.limit-not-reached` where the extrusion misses the target or the
    surface it reaches doesn't cut it (it threw `ArgumentException`), and `modeling.extrude-failed` where it made nothing.
  - `Sweep` along edges that don't join end to end fails with `modeling.path-not-joined` (it threw `ArgumentException`).
  - `Solid.Draft` of a face that isn't a plane, cylinder or cone throws `modeling.draft-failed` as a `ModelingException`.
  - An edge's or face's parameter search that doesn't converge (`ParamAtPoint`, the projection) throws the kernel's
    `numerics.not-converged` as a `ModelingException`; a polyline whose segments don't make one wire,
    `modeling.object-failed`; `ConstrainedLines`' no-solution, `modeling.no-solution`; a 2D offset that collapses,
    `modeling.offset-failed`.
  **What a caller does:** read the result, or catch `ModelingException`.
- **Breaking: more queries with no answer are null** (decision 4113): `Edge.ArcCenter` is `Point3D?` (null for an edge
  that isn't on a circle or ellipse; it threw), a non-planar face's `AxesOfSymmetry` is empty (it threw),
  `ConvexityOf(Edge)` is `Convexity?` (null for an edge on one face only or on more than two; it threw), and a curve's
  `Normal()` is `Vector3D?` (null for a curve not in a plane, a helix; it threw). An empty edge's or wire's `Radius` is
  misuse, `InvalidOperationException`, as its `Center` is. **What a caller does:** test for null.
- **`Vertex & Vertex` is defined** (decision 4113): the vertex where they meet, or nothing; it threw
  `NotSupportedException`.
- **Misuse throws before an operation runs** (decision 4113): `Hollow` (both forms) of a thickness that is zero or not a
  number throws `ArgumentOutOfRangeException`, and of an empty part `InvalidOperationException` (they failed with
  `kernel.invalid-argument` or `modeling.offset-failed`); `Trace` of a width that isn't positive throws
  `ArgumentOutOfRangeException` (zero threw `ArgumentException`, a negative width succeeded). `Part.FilletSizeLimit` and
  `ChamferSizeLimit` of another copy's edges throw `ModelingException` with `modeling.foreign-selection`, as `Fillet`
  fails, rather than the kernel's argument error.
- **Breaking: edges that don't join fail once, in `Wire.Make`, with `modeling.path-not-joined`** (decision 4114), where
  it threw `ArgumentException` "Edges are disconnected": every `Sweep` form and `Offset` of a curve fail with it.
  **What a caller does:** read the result, or catch `ModelingException`.
- **Breaking: `Split` and `Project` return results** (decision 4114). `Split` by a face or shell that doesn't divide an object
  keeps it, or leaves it out, by the side of the face's surface where it lies wholly on one side, as before, with the new
  warning `modeling.not-split` (it was quiet); where the face's surface meets or passes through it (a face too small, or
  beside it on its mid-plane), it fails with `modeling.not-split` (Top gave nothing, Bottom and All the whole object,
  silently). Each solid of a part is judged alone, as a list of them is, and a curved splitter that doesn't divide a solid
  fails, as its surface's sides can't be told reliably (decision 4116). A splitter that divides a solid but leaves every
  piece on one side (a closed one, a sphere's face) fails with `modeling.not-split` too, where `Keep.Bottom` gave nothing
  (older than this branch), and the words name which solid of a part by where it is, "the solid at (30, 0, 0)" (decision 4117).
- **`Hollow` of a part holding loose faces, shells or curves beside its solids fails with `modeling.mixed-dimensions`**,
  and an opening that is no solid's face with `modeling.foreign-selection` (decision 4117), where both were dropped
  without a word. `Project` projects a sketch's or curve's faces and
  edges (it passed over them) and fails with the new `modeling.nothing-projected` where nothing projects from what was
  given (a part's solids, or edges alone), where it gave an empty assembly or curve. **What a caller does:** `.Value`, or
  read the result; project a part's faces.
- **`MaxFillet`/`MaxChamfer` of no edges throw `ArgumentException`** (it was the kernel's internal argument exception),
  **a closed `Hollow` of a part (an object holding one solid) is built** (it failed with `result.invalid` "from a solid it
  made a Shell", where the bare solid worked; older than this branch), **`Hollow` too thick for a convex round face fails with the kernel's `offset.too-large`**, naming the face, its radius
  (the most that fits) as its `limit` value (it said the kernel made no shape, or only that it couldn't be built), and **`Thicken` of zero or not a number throws `ArgumentOutOfRangeException`**
  (it failed with `kernel.invalid-argument`) (decision 4114).
- **`Selector.For` passes over a selector it found that then doesn't apply** (decision 4101), where it threw: it gives
  the others.
- **The API record prints generic constraints, tuple element names and a type parameter's `?` exactly** (decision 4112):
  `Result<T>.Value` is `T`, not `T?`; `IsInside<TSelf>(…) where TSelf : IShape3D`; `(double Major, double Minor)? Radii`.
  No API changed with it.
