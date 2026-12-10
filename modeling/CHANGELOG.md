# Changelog

All notable changes to the Kerf.Modeling package (until 0.2.0 the build123d.NET packages). Versions follow [SemVer](https://semver.org); before
1.0 a minor version may break the API.

## 0.11.0

0.11.0 is the API release, the one rename before 1.0. The public names follow one set of rules (the full list, old to
new, is `docs/name-map/renames/0.11.0.tsv`; nothing that is persisted changes), Kerf.Modeling's twins of kernel types
are gone for the kernel's (`Placement`, `Frame3D`, `Axis3D`, `Continuity`, the export options, …), every angle is an
`Angle`, each object makes itself (`Box.Make`), and objects carry their warnings in place of the capture scope.
Beside the names, more results that came back as a success while wrong are now right or fail, and checked operations
are quicker with the same results. To upgrade, rebuild against the new names (`kerf-rename rewrite-twins` and
`wrap-angles` rewrite much of it), check each `==` on placements, frames, axes and objects, and read the new codes and
warnings. The kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In detail" names
its decision.

### New

- **Each object makes itself:** `X.Make(…)`, one for each constructor of the 48 objects, returning a `Result<X>`
  (`Box.Make`, `Text.Make`, `ConstrainedArcs.MakeCenteredOn`, …); `Operations` holds operations only, among them
  `FillOutline`, `ConvexHull`, `FindRegions`, `MeshToSolids`, `ConnectEdges`, `Sew` and `Interpolate`.
- **Angles:** `Kerf.Geometry.Angle`, made by `Angle.FromDegrees` or `FromRadians` and read by `.Degrees` or `.Radians`,
  for every angle the layer takes or gives; a sketch or part made in degrees computes with the same numbers, to the bit.
- **One set of frames:** the kernel's `Placement`, `Frame3D`, `Axis3D` and `EulerSequence`, with the layer's behavior as
  extension members; the part objects take `placement:`; `PlacementList`, `GridPlacements`, `PolarPlacements` and the
  other placement families.
- **Objects carry their warnings:** `obj.Warnings`, the same as its operation's `Result.Diagnostics` after any its
  inputs carried, and `WarningHistory` (`Own`, `Inputs`); alike warnings one step met are one, with `Diagnostic.Count`;
  `Diagnostic.Whose(exception)` says whose an exception is.
- **Tolerant comparisons:** `IsNear` is a distance and an angle, with `Constants.NearTolerance` and
  `NearAngularTolerance` (both 1e-5) by default; `PointComparer.Rounded` and `PlacementComparer.Rounded` key sets;
  `ParallelTo` and `NotParallelTo` of a frame take a `planarTolerance`.
- **Lofts paired by arc length exactly:** `LoftPairing.ArcLengthThroughout` for `ControlledLoft`, within 1e-5 of a
  face's width, asked for (the default is unchanged), with `LoftReport.PairingDeviation` and `Pairing` and the warning
  `modeling.loft-pairing-approximate`.
- **New warnings and codes:** `boolean.made-again-closed` (read `exact`), `construction.loft-knots-merged`,
  `mesh.volume-short`, `modeling.sweep-frame-changed`, `modeling.sheet-failed` and `modeling.nothing-exported`.

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- **Chamfers by an angle:** a 3D chamfer by a distance and an angle was made by two distances, the second
  `distance·tan(angle)` (30° asked on a 60° edge gave 35.1°), and a 2D one likewise (35.10° at a parallelogram's 60°
  corner, 21.21° at its 120°; 52.77° for 40° beside an arc); an angle that can't close was built at another (60° on a
  hexagonal prism's upright gave 38.8°). Each has the angle asked, or is refused. A 2D chamfer on a face whose two edges
  meet at both ends chamfered the other corner.
- **Stored positions:** after a move, turn or mirror, `Polygon.Points`, `SlotCurve.Curve`, `SlotCenterPoint`'s points,
  `TangentRadiusArc`'s points, `Airfoil.CamberLine` and `Triangle`'s edges and vertices stayed where the object was
  built, and a `Polygon`, `SlotCurve` or `SlotCenterPoint` built with a rotation gave the points before the turn; an
  assembly's children stayed put under its mirror, scale and other transforms.
- **Drafts and pockets:** `DraftPrism` through all or up to a face from a profile off the part cut short or nothing (a
  square at 3 above a block of 1, nothing), and a taper left a skin across the hole's bottom; a pocket whose cut took
  nothing away was valid. `Draft`, `DraftPrism` and `SplitByPerimeter` wrong by a large part of the part, and fillets
  and chamfers likewise, fail `kerf.invalid-result`; fillets ending on a seam are right.
- **Split:** by a face or shell, `Keep.Inside` and `Keep.Outside` returned every piece, and `Keep.All` returned pieces
  that weren't valid or didn't sum to the solid.
- **Comparisons:** `IsNear` was a five-place rounding, so points 2e-10 apart could be apart and 1.7e-5 apart near, and
  a point mirror was near the identity; `Edge.IsGeometricallyEqual` rounded too. `ParallelTo(frame)` ignored the angle
  for a line or a conic and read its degrees as millimeters for a spline. A selector's axis a few millionths off Z was
  saved as `Axis.Z`, which selected other faces.
- **Warnings dropped:** `Split`, fillets, chamfers, drafts, cleans and `FindRegions` dropped their kernel step's
  warnings, and some warnings (`modeling.not-cleaned`, the measured-box warnings, a loft's) went only to a capture
  scope; each now reaches the result and its object.
- **Lofts and imports:** a ruled `Loft` through three circles named a section's circle as a lateral edge;
  `ImportStep` read a face whose bound isn't in the file as its whole surface, now left out and named.

### Breaking changes

These no longer compile or link; each says what to do instead.

- **The names:** `docs/name-map/renames/0.11.0.tsv` has every one, old to new. Kerf.Modeling's twins go for the
  kernel's: `Location` (`Placement`), `Plane` (`Frame3D`), `Axis` (`Axis3D`), `RotationOrder` (`EulerSequence`),
  `ContinuityLevel`, `FrameMethod`, `Kind`, `PrecisionMode`, `Transition`, `Unit`, `ImportLimits`, the export options,
  `MeshTolerances` and `OrientedBoundBox`; constructors become factories (`Placement.At`, `Frame3D.Of`,
  `Axis3D.Through`). `kerf-rename rewrite-twins` rewrites a project.
- **Angles:** every angle is an `Angle`: write `Angle.FromDegrees(d)`. `AngleInDegreesTo` and `SignedAngleInDegreesTo`
  (and its hidden −Z reference) go for `AngleTo` and `SignedAngleTo(other, reference)`.
- **Factories:** `Operations.Make…` go for `X.Make(…)`, and the static factories on kernel shapes (`Solid.MakeBox`,
  `Edge.MakeLine`, `Wire.Make`, `Face.Make`, …) go, each with a public route in the kernel; a `Result<Box>` is not a
  `Result<Part>`: write `var` or `.Map(b => (Part)b)`.
- **Warnings:** `Warnings.Capture()`, `WarningScope`, `Warnings.Warn` and `Note` are gone: read `obj.Warnings` or the
  result. `Bounds()` and `Tessellate` return results; `Face.OuterWire()` is the kernel's `Result<Wire>`.
- **Kernel shapes:** Booleans and operators on kernel shapes (`shape.Cut`, `a + b`, `a - b`, `a & b`) and their
  `Fillet`, `Chamfer`, `Fillet2D` and `Chamfer2D` shorthands are gone (they compiled, then threw
  `MethodAccessException`): wrap the shape (`new Part(solid)`) or call the kernel's operations, which return a `Result`.
- **Operations' forms:** a chamfer is one of three forms (a distance; two; a distance and an angle); the single edge or
  vertex forms of `Fillet` go; vertex forms are typed by their target; each of `Mirror`, `Scale`, `Split`, `Offset`,
  `Project`, `Sweep`, `Revolve`, `Extrude`, `Thicken` and the rest has one set of forms. `Mirror`'s and `Split`'s plane,
  `Scale`'s factor, a revolve's axis and `Mirrored`'s plane are required. `Text` takes a `ModelTextOptions`,
  `ExportDxf` a `DxfWriteOptions`, `Wedge` its top corners as `(X, Z)` pairs; `Face.Geometry` is `PolygonKind`,
  `TryGetPlane` gives a `Frame3D`, `Upcast()` is `AsShapes()`, and some parameters are renamed.
- **`Diagnostic.Whose`** replaces `IsKernelFailure`, `IsKernelArgumentError`, `FromException` and `IsKernelBug`.
- **Removed, one member per job:** `Cross`, `Distance` (`DistanceTo`), `ComputeVolume`, `ShapeOf(IShape)`,
  `ModelShape.AsShape()`, `Center()` on a point or a box, `Vector3D.Rotated(Axis, double)`, the vectors' `IsEqual`
  (`IsNear`, another test), the twins' formatted text and conversions.

These compile but behave differently; each says what to do.

- **Equality:** the kernel's `==` on placements, frames and axes is exact, where the twins rounded to five places; use
  `IsNear` for a tolerance. An object's `==` counts orientation: use `IsSame` where it shouldn't. Pairs within a hair of
  1e-5 apart may answer `IsNear` differently; `Touch` may list an edge twice.
- **Boxes:** `Bounds`, `CheckedBounds` and `OrientedBounds` are tight by default (a torus's oriented diagonal 34.176
  where it was 36.949), and a box not known fails `measurement.box-unknown`.
- **Exports:** an export's `Unit` is the shapes' unit, so another is refused: set `FileUnit` for the file's. A field
  left unset is the layer's default; `Producer = ""` writes no mark.
- **Warnings and errors:** a warning with nowhere to go is thrown as a `ModelingException`; an argument out of range is
  an `ArgumentException` from a constructor and `Make` alike (as are a fillet's radius, `Thicken`'s list of thickness 0
  and `Project(null)`); a kernel failure where no operation is round it is a `ModelingException`, where it was the
  kernel's `ArithmeticException`.
- **Chamfers:** results change on edges and corners that aren't right angles; an angle from a curved edge, or one that
  can't close, fails `modeling.no-solution`; a chamfer has no time limit by default (set `Timeout` for the old 20 s).
- **Types and defaults:** `Scaled`, `TransformGeometry`, `TransformShape` and `ToSplines` return the base kind (a
  `Box` scaled is a `Part`); `Sweep` of a kernel face is a `Result<ModelShape>`; text is Liberation Sans unless a font
  is named; `Continuity` refuses G1, G2, C3 and CN where C0, C1 or C2 were taken.
- **Lofts, sheets and splits:** a solid loft whose end section isn't planar fails `modeling.not-planar`; faces that
  don't sew fail `modeling.sheet-failed`; `Split` by a face or shell refuses `Keep.Inside` and `Keep.Outside`, and
  `Keep.All` returns the pieces where their sides can't be told, checked.
- **Selectors:** `ParallelTo(frame)` judges every edge by the angle; a negative angle throws; `Selector.Apply` fails
  where it threw. Text saved from 0.10 (`GroupBy(Axis.Z)`) doesn't parse.
- **Placements and figures:** frames aren't rounded to 14 places, so some edges come out exact (intersecting pipes,
  114 edges where there were 107); the BRep text of a turned part object changes; a moved copy's `Volume` may differ
  by a few ulps from 0.10.0's.

### Performance

- **Quicker, with the same results:** `Hollow`, and `Offset` with `Openings`, check their shells in about half the time
  of 0.10.0 (Bento's bottle example); checked Booleans share their faces' work within the check and within an operation,
  and read a moved part's volume once; the controlled loft's fold check allocates half to four fifths less (125 MB to
  27 MB); lofts and what's done with them are faster; `FilletRadiusBound` beside a wall of revolution cut at a tilt is
  3 to 11 times faster (4.2 s to 0.41 s).
- **Slower, asked for:** `LoftPairing.ArcLengthThroughout` costs roughly 4 to 36 times the loft's time and memory on
  the lofts it changes, and up to 75 times as long for later Booleans on the result.
- **Against 0.10.0, users' cases** (`release-check.ps1`, JIT against JIT, the same results): the two fused parts 9%
  quicker; the large enclosures and the shaft gauge 1% to 3% quicker and 4% smaller; the four chamfer cases 9% to 17%
  slower and 9% to 15% more bytes, each chamfer now checked by its volume (decision 3085). Bento's examples: see the
  kernel's CHANGELOG.

### In detail

- **Breaking: `Face.OuterWire()` is the kernel's, a `Result<Wire>`** (the kernel's decision 3009): the kernel's `Face`
  has an `OuterWire()` method now, which hides this layer's extension of the same name, so the extension is gone (one
  name per concept). Read `.Value`, or `.TryGetValue`. An empty face's still throws "An empty Face has no outer wire."
- Kernel members this layer calls that return a result since 0.11 (`IntegrateVolume`, `Bounds`, `ParameterAtLength`, …,
  decision 3008) fail as before where an operation is round them: their failure is said in its context ("volume failed:
  …"), with the same diagnostics, as when the kernel threw it. **A fit kept past its tolerance there, which the kernel
  threw, is now its warning `geometry.conversion-inexact`, on the result of the operation round it** (and, since ERR,
  on the object it makes: `obj.Warnings`; ERR removed the `Warnings.Capture()` scope), and the value is used.
- **Breaking: where no operation is round such a call, its failure is a `ModelingException`** (an
  `InvalidOperationException`) where the kernel's `ArithmeticException` was thrown: `Shape1D.Length`, a shape's measures
  by dimension, a face's surface. A caller that caught `ArithmeticException` there (an unconfirmed length) catches it as
  `ModelingException` now, with the same code and message.
- `Kerf.Topology.Shape.Bounds()` is the kernel's, a `Result<BoundingBox>`; this layer's `ModelShape.Bounds()` stays a
  `BoundingBox`, failing as its operations do. One concept, two receivers: the layer's says its failure (and raises its
  warnings) as every member of this layer does, the kernel's returns it; batch ERR takes them together. (ERR did: the
  layer's `Bounds()` forwards to the kernel's and is a `Result<BoundingBox>` too; see below.)
- **Booleans say when they were made again to close their faces:** the warning `boolean.made-again-closed` (kernel
  decision 3022), in `Diagnostics` from `Add`, `Subtract` and `Intersect` and in the made object's `Warnings` from the
  others (ERR removed the capture scope it was raised to), where the first result had gaps in its faces' boundaries
  inside a vertex's tolerance and the kernel made it again, up to four ways, which is slow. A face crossed almost tangentially, as a thin band grazing a curved face, is the usual cause.
- A Boolean's check reads the volume of an object or tool measured before at any rigid placement, and `Volume` of a part
  that isn't placed reads what the kernel measured of it (a Boolean's result, a loft), rather than integrating again
  (kernel decision 3020): the same figures, quicker on chains of Booleans and on parts moved about.
- **`Hollow`, and `Offset` with `Openings`, check their shells faster, with the same results** (the kernel's decisions 3024
  and 3025): the shell check no longer proves a plane's edge gaps again for every point, and it builds each face's
  classifier once for the check, not once a point, and keeps none after it. Bento's bottle example recalculates in about
  half the time it took in 0.10.0. Each result is the same, bit for bit, and a held result keeps no more memory than in
  0.10.0.
- **Checked Booleans are quicker, with the same results** (the kernel's decisions 3028 and 3029): the check of a
  Boolean's result builds the work it does for each face once for the check, where the inputs' and the result's
  classifiers each built it for a face they share. Each result, warning and error is the same, bit for bit, and a held
  result keeps no more memory.
- **The controlled loft's fold check costs a fraction of what it did on faces of high degree, with the same results**
  (decisions 3047 to 3049): it keeps each patch's box and halves once made instead of making them again for every
  other patch, finds its binomials in a table, and inserts knots into arrays made once. It makes the same tests in the
  same order, so it refuses and proves exactly what it did, and every loft is bit-identical. On the lofts
  `LoftPairing.ArcLengthThroughout` reparametrizes, the bytes allocated fall by half to four fifths (the spike's handle
  125 MB → 27 MB); they remain several times the loft by `LoftPairing.ArcLength`, mostly in the faces' own degree and
  poles (decision 3049), which is why arc length throughout is asked for and not the default (decision 3050).
- **`Operations.ControlledLoft` can pair its sections by arc length exactly, within 1e-5 of a face's width:
  `LoftPairing.ArcLengthThroughout`, asked for** (decisions 3075 to 3079 and 3050). By `LoftPairing.ArcLength`, the
  default and unchanged, the sections are paired by arc length between the joined points and, within each face, by their
  exact curves' parameters, up to 29% off equal arc length for an ellipse, warned past 1e-3. By arc length throughout,
  where a face's sections' exact curves don't run evenly together (an ellipse, a turned or squashed conic, an uneven
  spline, against a circle or one another), some of them are reparametrized by composition with a strictly increasing C2
  cubic, the same curves to 1e-8 mm, so the surface rules points at the same fraction of arc length on each (turned
  ellipses 3334.07 where by arc length 3635.03, an ellipse to a circle 3593.58 for 3686.14, the spike's handle 6347.61 for
  6434.39); lofts of lines, circles and anything already even are the same either way. The faces' degree rises (to 9 or
  12 across a conic), and with it the cost: roughly 4× to 36× the loft's time and memory on the cases it changes, and up
  to 75× as long for later Booleans on the result (decisions 3049 and 3050).
- **By arc length throughout, `modeling.loft-pairing-approximate` fires past 1e-5, only where the tolerance couldn't be
  met**: a curve approximated as made (an offset, a rational B-spline), a composed degree past 25, or a reparametrized
  loft that was refused (most often as not proved free of folds), which is then built with its curves as made, exactly
  as by arc length, and warned once, saying why (its value `fell-back` 1; decision 3051).
  `LoftReport.PairingDeviation` reports the departure as built, and `LoftReport.Pairing` the pairing asked.
- **`Loft` says when its sections' knots were merged** (`construction.loft-knots-merged`, kernel decision 3082), and its
  result carries the kernel's warnings: sections interpolated by their own chord lengths (`Spline`, `MakeSpline`) give
  the loft every section's knots, which makes everything done with it slower; interpolate them through the same
  parameters (`BSplineCurve3D.Interpolate(points, new InterpolationOptions { Parameters = … })`, then
  `ShapeFactory.FromCurve`; `Edge.MakeSpline`'s `parameters` until D3 removed it).
- Smooth lofts are polynomial where OCCT's fit left noise weights, and their check that they enclose something is exact
  where their faces allow it (kernel decisions 3083, 3084): the same shapes to under 1e-8 mm, volumes changed by at most
  the area × 1e-8 (about 1e-12 relative on lofts near the origin), lofts and what's done with them faster.
- **`Operations.Split` by a face or shell refuses `Keep.Inside` and `Keep.Outside`** (the kernel's decision 3087) with
  `ArgumentException`, as a plane does: they returned every piece, as `Keep.All` would. Both forms now say "Inside is
  invalid: a split keeps Top, Bottom, Both or All."
- **`Keep.All` with a face or shell fails `kerf.invalid-result` where a piece isn't valid or the pieces don't sum to the
  solid** (decision 3087), where it returned them silently: a loft at a scale of 1000 split by a crossing sphere.
- **`Operations.Split` by a curved face or shell with `Keep.All` returns the pieces where their sides can't be told**
  (decision 3087): a closed splitter (a sphere's face inside a box) or one touching the solid tangentially (a sphere
  inscribed in a cylinder; Swarf's Up to a face, a prism of radius 10 against a sphere's face of radius 10) failed
  `modeling.not-split` for every keep, though the pieces were right. `Keep.All` needs no sides; its pieces are checked
  valid and summing to the solid's volume (`kerf.invalid-result` if not). `Keep.Top`, `Bottom` and `Both` still fail there,
  now saying the sides can't be told and that `Keep.All` returns the pieces. The docs say "Top" is the side a curved
  face's normal points to.
- **Fillets and chamfers** take the kernel's check by volume and its right fillets at seams (decisions 3085 and 3086).
- The warning `boolean.made-again-closed` carries the value `exact` (kernel decision 3088): 1 where the Boolean was
  made again and its result closed, as sure as one never made again, and 0 where the first result stands or gaps remain;
  with `gaps`, `input-gaps` and `gaps-left`, the counts its message gives. Read it with `TryGetValue("exact", ...)`.
- **A mesh short of its solid's volume by more than 5% says so** (the kernel's decisions 3095, 3096): `Triangulate`,
  `Tessellate` (since ERR on `Triangulate`'s mesh's `Warnings` and `Tessellate`'s `Result`) and `ExportStl`, `ExportGltf`
  and `ExportThreeMf` (in their results) give the kernel's `mesh.volume-short` for a closed solid whose mesh holds
  noticeably less than it, as at the default deflection, a thousandth of the diagonal, a part thin against it can (a
  ruled loft of ellipses 5 × 0.5 over a ring of 100 is 12.8% short). The gallery's models and ordinary parts don't warn
  at the defaults. What a caller does: mesh finer where it's said, with the deflection the warning suggests.
- `Volume` of a solid moved or turned (not mirrored), and the volumes `CombinedCenter` weighs by, read the figure the
  kernel keeps for the solid in its own frame, the one its Boolean check reads (kernel decisions 3020 and 3097), rather
  than integrating each copy again: parts moved about, as in an assembly, are measured once. A moved copy's volume may
  differ by a few ulps from 0.10.0's (up to 99 ulps, 2e-14 relative, for a torus moved 1.6e4 mm; 410 ulps, 7e-14, for
  a 0.32 mm³ slice placed some 400 mm from the origin, where the figure in place was the further from the true one, as the owner ruled on 9 December 2026); it is now the same bits
  as the original's wherever it is placed. A reversed solid's is the forward one negated; a mirrored placement is measured
  as placed, as before. `Area` and `Center` are unchanged.
- **Operations whose Booleans are checked several times are quicker, with the same results** (the kernel's decisions
  3124 to 3126): each operation's Boolean checks (of the result as cleaned and as made, of each Boolean made again
  after a check failed, of each of several Booleans in one call) hand each other the work they built for each face,
  and drop it when the operation returns. Each result, warning and error is the same, bit for bit, and a held result
  keeps no more memory. A call that makes one Boolean, checked once, is unchanged.
- **`Loft(ruled: true)` and `Solid.MakeLoft(..., ruled: true)` through four or more circles or ellipses are built**
  (kernel decision 3129): they failed `engine.no-such-object`; with three, the loft's history named a section's circle
  as a lateral edge. What a caller does: nothing.
- **`Importers.ImportStep` no longer imports a face whose bound isn't in the file as its whole surface** (the kernel's
  decision 3135): it is left out, and the import's `exchange.entity-skipped` warning names it; a file left with nothing
  fails, as any import that reads nothing does. A curve, point or surface placed straight in a shape representation,
  which isn't read, is named in the same warning (decision 3136).
- The import's `exchange.entity-skipped` warning lists the entities the reader refused first and says whose its reason is
  ("The first (#n) says: …"), so a face left out is found by its number (the kernel's decision 3135).
- **`DraftPrism` through all, or up to a face, goes through from a profile off the part and with a taper** (the
  kernel's decision 3138): a profile above or below the part cut short or nothing (a square of 0.5 at 1.5 above a
  block of 1 cut half through; at 3 above, nothing), and a taper left a skin across the hole's bottom; each result was
  valid.
- **`Draft`, `DraftPrism` and `SplitByPerimeter` take the kernel's check by volume** (decision 3139): a result wrong by
  a large part of the part fails `kerf.invalid-result`, where only its validity was checked; and a `DraftPrism`
  pocket whose cut took nothing away is made right where Kerf's own Boolean can make it, or fails so.

### The public rename (unit R1)

The public names follow one set of rules (the rename specification, `docs/name-map/`): American spelling, one name per
concept, no OCCT protocol or abbreviation, `Minimum`/`Maximum` for a value's extremes, `…Kind` for classifying enums,
participles for copies, and one holder per area for the diagnostic codes, each code's string its holder's prefix and its
name in kebab case. **Nothing that is persisted changes:** no file format holds a Kerf name; Swarf's files hold its own keys.
The full list, old to new, is `docs/name-map/renames/0.11.0.tsv` (parameters included); the table below has this package's
types, members, enum members and codes. Every public name is in `docs/name-map/public.tsv`, with OCCT's and build123d's.

What changes behavior, not only a name:

- **Kerf.Modeling's twins of kernel types are gone** for the kernel's: `ContinuityLevel` (`Continuity`; G1, G2, C3 and CN
  are refused where C0, C1 or C2 were taken), `FrameMethod` (`CurveFrameMode`), `Kind` (`JoinKind`), `PrecisionMode`
  (`StepUncertainty`), `TightCorners`, `Transition` (`TransitionMode`, `Right`/`Round` now `RightCorner`/`RoundCorner`),
  `Unit` (`LengthUnit`; the mass units go), `ImportLimits` (`ReadLimits`), the export options (`StlWriteOptions`,
  `GltfWriteOptions`, `ThreeMfWriteOptions`, `StepWriteOptions`), `Operations.ChamferOptions` (the kernel's, whose `Mode` and
  `CheckResult` are now honored), `MeshTolerances` (`MeshOptions`, `MeshOptions.For(shape)`) and `OrientedBoundBox`
  (`OrientedBox`, with `DistinctCorners`, `Plane` and `Location` from Kerf.Modeling; `Frame` and `Placement` since R2).
- **An export's `Unit` is the shapes' unit**, as the kernel's: the modeling layer's shapes are millimeters, so another
  `Unit` is refused, naming `FileUnit`, which is the file's unit (before, `Unit` was the file's). Exports without options
  keep the modeling layer's settings (0.01 mm, 0.1 rad, "Kerf.Modeling", JSON glTF), and so do options given for
  what they leave unset (below). glTF too refuses a `Unit` other than millimeters (before, it scaled the model).
- **A field left unset is the modeling layer's**: the merged records' tolerances, `Producer` and glTF's `Binary` are
  nullable, null meaning not set, and each layer fills in its own default. So `new StlWriteOptions { Ascii = true }`
  given to Kerf.Modeling writes the file 0.10.0 wrote with `Ascii` set (0.01 mm, 0.1 rad, "Kerf.Modeling"), and a
  glTF given only a tolerance is JSON, its `.bin` beside it, as before; `Triangulate(new MeshOptions { … })` takes
  `MeshOptions.For(shape)`'s where unset, and a relative deflection must be given. `Producer = ""` writes no mark.
  Reading a tolerance gives a `double?` (`!.Value` where it was set).
- **`Bounds`, `CheckedBounds` and `OrientedBounds` are Kerf.Modeling's on its own shapes (`Part`, `Sketch`, `Curve`,
  `Assembly`) and the kernel's on the kernel's shapes**, so code with both `Kerf.Measurement` and `Kerf.Modeling` in
  scope has one member to call (before, `solid.Bounds()` was ambiguous there). All are tight by default; a kernel shape's
  box needs `using Kerf.Measurement`, and doesn't raise the measured-box warnings into `Warnings` (it carries them in its
  `CheckedBounds`); a default (null) kernel shape's box throws, as the kernel's always has, where an empty part's is empty.
  (ERR then made the layer's `Bounds()` forward to the kernel's: both are a `Result<BoundingBox>` carrying those
  warnings; see below.)
- **A vector's `Transformed(GeneralTransform3D)` turns it as a vector**, without the translation, as the kernel's
  `Transformed(Transform3D)` does (before, as `Transform`, it moved the point at its tip, unless `isDirection`, which is
  gone: `.Normalized()` gives a direction).
- **`OrientedBounds()` is the tight box**, as the kernel's now is by default (before 0.11, the loose one): it can be
  smaller, a torus's diagonal for example 34.176 where it was 36.949; a box of planes is the same.
- **On a kernel shape, `Scaled(factor, center)` is the kernel's** (`Kerf.Construction`, a `Result` with the history), so
  code with both namespaces in scope has one to call; Kerf.Modeling keeps `Scaled(factor)` (about the shape's position)
  on kernel shapes, `Scaled(factor, center)` on its own, and `Operations.Scale(shape, factor, center)` for any.
- `Scaled` and `Scale` name their center `center` (was `about`), as the kernel's `Scaled(factor, center)`;
  `MeshOptions.For(shape, percentOfDiagonal, angularDeflection)` (was `deviation`, `angular`): the first is a percentage of
  the diagonal, not a deflection.
- **Angles stay in degrees, under names that say so** (`AngleInDegreesTo`, `SignedAngleInDegreesTo`), beside the kernel's
  radians (`AngleTo`, `SignedAngleTo`). (ANG then removed these names for the kernel's, which give an `Angle`: see
  below.)
- `Bounds` stays the modeling layer's form of the kernel's (tight, with the measured fallback and its warnings); the
  kernel's is tight by default too now. (ERR then made them one: the layer's forwards to the kernel's and returns a
  `Result<BoundingBox>`.)
- Removed, one member per job: `Cross` (the kernel's `Cross`; for a `Direction3D`, `ToVector().Cross(v)` keeps the
  unnormalized vector), `Distance` (`DistanceTo`), `ComputeVolume` (`Volume`, `Length` or `Area` by kind), `ShapeOf(IShape)`,
  the public `ModelShape.AsShape()` (`Shape`), and `Center()` on a point or a box (the point; the box's `Center`).
- `FaceExtensions.IsPlanar` is `TryGetPlane` (`out Plane` here; `out Frame3D` since R2 and OPS-A); the DXF builder's
  and `ModelHistory`'s copies are `With…` and `[Pure]`; the options records left `Operations` (`ModelExtrudeOptions`, …).
- `modeling.nothing-exported` (was `exchange.nothing-done`) for an export of nothing; `exchange.nothing-done` stays the
  read's.

Migration, old to new (as of this unit: some new names below were renamed or removed again by later units in 0.11.0,
among them the `…InDegreesTo` names by ANG, `Location`, `Plane` and `Axis` by R2, the `Make…` factories by D3 and
`Text`'s font members by OPS-A; their sections say what to write):

| Kind | Old | New |
|---|---|---|
| Type | `Kerf.Modeling.ApproxOption` | `Kerf.Modeling.ApproximationKind` |
| Type | `Kerf.Modeling.BaseLineObject` | `Kerf.Modeling.BaseWireObject` |
| Type | `Kerf.Modeling.CurveLimit` | `Kerf.Modeling.CurveExtent` |
| Type | `Kerf.Modeling.EdgeMesh` | `Kerf.Modeling.ViewerEdgeMesh` |
| Type | `Kerf.Modeling.FaceMesh` | `Kerf.Modeling.ViewerFaceMesh` |
| Type | `Kerf.Modeling.GeomType` | `Kerf.Modeling.GeometryKind` |
| Type | `Kerf.Modeling.HeadType` | `Kerf.Modeling.HeadKind` |
| Type | `Kerf.Modeling.HemType` | `Kerf.Modeling.HemKind` |
| Type | `Kerf.Modeling.JernArc` | `Kerf.Modeling.TangentRadiusArc` |
| Type | `Kerf.Modeling.MeshType` | `Kerf.Modeling.MeshKind` |
| Type | `Kerf.Modeling.Operations.ExtrudeOptions` | `Kerf.Modeling.ModelExtrudeOptions` |
| Type | `Kerf.Modeling.Operations.LoftOptions` | `Kerf.Modeling.ModelLoftOptions` |
| Type | `Kerf.Modeling.Operations.OffsetOptions` | `Kerf.Modeling.ModelOffsetOptions` |
| Type | `Kerf.Modeling.Operations.SweepOptions` | `Kerf.Modeling.ModelSweepOptions` |
| Type | `Kerf.Modeling.Operations.ThickenOptions` | `Kerf.Modeling.ModelThickenOptions` |
| Type | `Kerf.Modeling.Pos` | `Kerf.Modeling.Translation` |
| Type | `Kerf.Modeling.ReliefType` | `Kerf.Modeling.ReliefKind` |
| Type | `Kerf.Modeling.Selector.NotOfGeomType` | `Kerf.Modeling.Selector.NotOfGeometryKind` |
| Type | `Kerf.Modeling.Selector.OfGeomType` | `Kerf.Modeling.Selector.OfGeometryKind` |
| Type | `Kerf.Modeling.Selector.Step` | `Kerf.Modeling.Selector.Stage` |
| Type | `Kerf.Modeling.ShapeMesh` | `Kerf.Modeling.ViewerMesh` |
| Type | `Kerf.Modeling.SweepMode` | `Kerf.Modeling.SweepGuide` |
| Type, merged | `Kerf.Modeling.ContinuityLevel` | `Kerf.Geometry.Continuity` |
| Type, merged | `Kerf.Modeling.FrameMethod` | `Kerf.Geometry.CurveFrameMode` |
| Type, merged | `Kerf.Modeling.GltfExportOptions` | `Kerf.Exchange.GltfWriteOptions` |
| Type, merged | `Kerf.Modeling.ImportLimits` | `Kerf.Exchange.ReadLimits` |
| Type, merged | `Kerf.Modeling.Kind` | `Kerf.Geometry.JoinKind` |
| Type, merged | `Kerf.Modeling.MeshTolerances` | `Kerf.Meshing.MeshOptions` |
| Type, merged | `Kerf.Modeling.Operations.ChamferOptions` | `Kerf.Fillets.ChamferOptions` |
| Type, merged | `Kerf.Modeling.OrientedBoundBox` | `Kerf.Geometry.OrientedBox` |
| Type, merged | `Kerf.Modeling.PrecisionMode` | `Kerf.Exchange.StepUncertainty` |
| Type, merged | `Kerf.Modeling.StepExportOptions` | `Kerf.Exchange.StepWriteOptions` |
| Type, merged | `Kerf.Modeling.StlExportOptions` | `Kerf.Exchange.StlWriteOptions` |
| Type, merged | `Kerf.Modeling.ThreeMfExportOptions` | `Kerf.Exchange.ThreeMfWriteOptions` |
| Type, merged | `Kerf.Modeling.TightCorners` | `Kerf.Fillets.TightCorners` |
| Type, merged | `Kerf.Modeling.Transition` | `Kerf.Construction.TransitionMode` |
| Type, merged | `Kerf.Modeling.Unit` | `Kerf.Exchange.LengthUnit` |
| Member | `Kerf.Modeling.Airfoil.CamberPos` | `CamberPosition` |
| Member | `Kerf.Modeling.Airfoil.FiniteTE` | `FiniteTrailingEdge` |
| Member | `Kerf.Modeling.Airfoil.MaxCamber` | `MaximumCamber` |
| Member | `Kerf.Modeling.Assembly.DoChildrenIntersect` | `FindIntersectingChildren` |
| Member | `Kerf.Modeling.Axis.AngleBetween` | `AngleInDegreesTo` |
| Member | `Kerf.Modeling.Axis.Position` | `Origin` |
| Member | `Kerf.Modeling.Axis.Reverse` | `Reversed` |
| Member | `Kerf.Modeling.Axis.WithPosition` | `WithOrigin` |
| Member | `Kerf.Modeling.BoundingBoxExtensions.ToAlignOffset` | `AlignmentOffset` |
| Member | `Kerf.Modeling.BoundingBoxExtensions.get_Measure` | `Volume` |
| Member | `Kerf.Modeling.BoxCorners.Max` | `Maximum` |
| Member | `Kerf.Modeling.BoxCorners.Min` | `Minimum` |
| Member | `Kerf.Modeling.Curve.Common` | `Intersect` |
| Member | `Kerf.Modeling.EdgeExtensions.FindTangent` | `ParametersWithTangentAngle` |
| Member | `Kerf.Modeling.EdgeExtensions.GeomEqual` | `IsGeometricallyEqual` |
| Member | `Kerf.Modeling.EdgeMesh.Points` | `Positions` |
| Member | `Kerf.Modeling.EdgeMesh.Type` | `Kind` |
| Member | `Kerf.Modeling.ExportDxf.AddDrawing` | `WithDrawing` |
| Member | `Kerf.Modeling.ExportDxf.AddLayer` | `WithLayer` |
| Member | `Kerf.Modeling.ExportDxf.AddNotes` | `WithNotes` |
| Member | `Kerf.Modeling.ExportDxf.AddShape` | `WithShape` |
| Member | `Kerf.Modeling.Exporters3D.Export3mfAsync` | `ExportThreeMfAsync` |
| Member | `Kerf.Modeling.Exporters3D.Export3mf` | `ExportThreeMf` |
| Member | `Kerf.Modeling.FaceExtensions.IsPlanar` | `TryGetPlane` |
| Member | `Kerf.Modeling.FaceExtensions.ParamAtPoint` | `ParameterAtPoint` |
| Member | `Kerf.Modeling.FaceMesh.Positions` | `NodePositions` |
| Member | `Kerf.Modeling.FaceMesh.Type` | `Kind` |
| Member | `Kerf.Modeling.GridLocations.Max` | `Maximum` |
| Member | `Kerf.Modeling.GridLocations.Min` | `Minimum` |
| Member | `Kerf.Modeling.HexLocations.MajorRadius` | `IsRadiusToCorners` |
| Member | `Kerf.Modeling.ImportLimits.MaxWalkSteps` | `MaxTraversalSteps` |
| Member | `Kerf.Modeling.JernArc.CenterPoint` | `Center` |
| Member | `Kerf.Modeling.JernArc.EndOfArc` | `End` |
| Member | `Kerf.Modeling.Operations.MakeJernArc` | `MakeTangentRadiusArc` |
| Member | `Kerf.Modeling.Location.Inverse` | `Inverted` |
| Member | `Kerf.Modeling.Location.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.Location.Position` | `Origin` |
| Member | `Kerf.Modeling.Location.Pow` | `Power` |
| Member | `Kerf.Modeling.Location.WithPosition` | `WithOrigin` |
| Member | `Kerf.Modeling.LoftReport.Columns` | `LateralFaceCount` |
| Member | `Kerf.Modeling.LoftReport.EndReport.Asked` | `Requested` |
| Member | `Kerf.Modeling.LoftReport.EndReport.OffAsked` | `AngleFromRequested` |
| Member | `Kerf.Modeling.LoftReport.EndReport.OffNormal` | `AngleFromNormal` |
| Member | `Kerf.Modeling.LoftReport.PairingDeparture` | `PairingDeviation` |
| Member | `Kerf.Modeling.MeshTolerances.Angular` | `AngularDeflection` |
| Member | `Kerf.Modeling.MeshTolerances.Linear` | `LinearDeflection` |
| Member | `Kerf.Modeling.MeshTolerances.Relative` | `IsRelative` |
| Member | `Kerf.Modeling.ModelHistory.AddModified` | `WithModified` |
| Member | `Kerf.Modeling.ModelHistory.Before` | `ExistingInputs` |
| Member | `Kerf.Modeling.ModelHistory.Brought` | `AddedInputs` |
| Member | `Kerf.Modeling.ModelShapeOperations.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.ModelShapeOperations.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.ModelShapeOperations.Scale` | `Scaled` |
| Member | `Kerf.Modeling.ModelShapeOperations.Translate` | `Translated` |
| Member | `Kerf.Modeling.ModelingDiagnostics.LimitNotReached` | `ExtentNotReached` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.Both` | `BothDirections` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.DefaultTaperDeviationLimit` | `DefaultMaxTaperDeviation` |
| Member | `Kerf.Modeling.Operations.ExtrudeOptions.TaperDeviationLimit` | `MaxTaperDeviation` |
| Member | `Kerf.Modeling.Operations.OffsetOptions.Kind` | `Join` |
| Member | `Kerf.Modeling.Operations.ThickenOptions.Both` | `BothDirections` |
| Member | `Kerf.Modeling.Part.ChamferSizeLimit` | `ChamferDistanceBound` |
| Member | `Kerf.Modeling.Part.Common` | `Intersect` |
| Member | `Kerf.Modeling.Part.FilletSizeLimit` | `FilletRadiusBound` |
| Member | `Kerf.Modeling.Plane.FromLocalCoords` | `FromLocalCoordinates` |
| Member | `Kerf.Modeling.Plane.Reverse` | `Reversed` |
| Member | `Kerf.Modeling.Plane.ToLocalCoords` | `ToLocalCoordinates` |
| Member | `Kerf.Modeling.Plane.WithXDir` | `WithXDirection` |
| Member | `Kerf.Modeling.Plane.WithYDir` | `WithYDirection` |
| Member | `Kerf.Modeling.Plane.XDir` | `XDirection` |
| Member | `Kerf.Modeling.Plane.YDir` | `YDirection` |
| Member | `Kerf.Modeling.Plane.ZDir` | `ZDirection` |
| Member | `Kerf.Modeling.PointExtensions.DistanceToPlane` | `DistanceTo` |
| Member | `Kerf.Modeling.PointExtensions.GetAngle` | `AngleInDegreesTo` |
| Member | `Kerf.Modeling.PointExtensions.GetSignedAngle` | `SignedAngleInDegreesTo` |
| Member | `Kerf.Modeling.PointExtensions.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.PointExtensions.Round` | `Rounded` |
| Member | `Kerf.Modeling.PointExtensions.SignedDistanceFromPlane` | `SignedDistanceTo` |
| Member | `Kerf.Modeling.PointExtensions.Transform` | `Transformed` |
| Member | `Kerf.Modeling.Selector.NotOfGeomType.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.Selector.OfGeomType.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.Selector.Of` | `ShapeKind` |
| Member | `Kerf.Modeling.Shape1DExtensions.ParamAtPoint` | `ParameterAtPoint` |
| Member | `Kerf.Modeling.Shape1DExtensions.ParamAt` | `ParameterAt` |
| Member | `Kerf.Modeling.Shape3DExtensions.MaxChamfer` | `FindMaximumChamferDistance` |
| Member | `Kerf.Modeling.Shape3DExtensions.MaxFillet` | `FindMaximumFilletRadius` |
| Member | `Kerf.Modeling.ShapeExtensions.Entities` | `SubShapesOfType` |
| Member | `Kerf.Modeling.ShapeExtensions.GeomType` | `GeometryKind` |
| Member | `Kerf.Modeling.ShapeExtensions.GetTopLevelShapes` | `TopLevelShapes` |
| Member | `Kerf.Modeling.ShapeExtensions.OrientedBoundingBox` | `OrientedBounds` |
| Member | `Kerf.Modeling.ShapeExtensions.SameAs` | `IsSame` |
| Member | `Kerf.Modeling.ShapeMesh.Tolerances` | `Options` |
| Member | `Kerf.Modeling.ShapeMesh.Vertices` | `VertexPositions` |
| Member | `Kerf.Modeling.ShapeOperations.Mirror` | `Mirrored` |
| Member | `Kerf.Modeling.ShapeOperations.Rotate` | `Rotated` |
| Member | `Kerf.Modeling.ShapeOperations.Scale` | `Scaled` |
| Member | `Kerf.Modeling.ShapeOperations.Translate` | `Translated` |
| Member | `Kerf.Modeling.Sketch.Common` | `Intersect` |
| Member | `Kerf.Modeling.Sphere.ArcSize1` | `MinLatitude` |
| Member | `Kerf.Modeling.Sphere.ArcSize2` | `MaxLatitude` |
| Member | `Kerf.Modeling.Sphere.ArcSize3` | `SweepAngle` |
| Member | `Kerf.Modeling.Superellipse.SuperOrder` | `Exponent` |
| Member | `Kerf.Modeling.Text.Font` | `FontName` |
| Member | `Kerf.Modeling.Text.Txt` | `Content` |
| Member | `Kerf.Modeling.TransformExtensions.Svd` | `SingularValueDecomposition` |
| Member | `Kerf.Modeling.WireExtensions.GeomEqual` | `IsGeometricallyEqual` |
| Enum member | `Kerf.Modeling.Align.Max` | `Maximum` |
| Enum member | `Kerf.Modeling.Align.Min` | `Minimum` |
| Enum member | `Kerf.Modeling.AngularDirection.CounterClockwise` | `Counterclockwise` |
| Enum member | `Kerf.Modeling.DerivationKind.Between` | `BetweenShapes` |
| Enum member | `Kerf.Modeling.DerivationKind.OfAnotherKind` | `FromOtherKind` |
| Enum member | `Kerf.Modeling.DerivationKind.OfItsKind` | `FromSameKind` |
| Enum member | `Kerf.Modeling.FrameMethod.Corrected` | `CorrectedFrenet` |
| Enum member | `Kerf.Modeling.SheetSurface.Mid` | `Middle` |
| Enum member | `Kerf.Modeling.Transition.Right` | `RightCorner` |
| Enum member | `Kerf.Modeling.Transition.Round` | `RoundCorner` |
| Code property | `Kerf.Modeling.Exporters3D.NothingDone` | `Kerf.Modeling.ModelingDiagnostics.NothingExported` |
| Code property | `Kerf.Modeling.Exporters3D.WriteFailed` | `Kerf.Exchange.ExchangeDiagnostics.WriteFailed` |
| Code property | `Kerf.Modeling.Importers.LimitExceeded` | `Kerf.Exchange.ExchangeDiagnostics.LimitExceeded` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.ClassificationUnknown` | `Kerf.Measurement.MeasurementDiagnostics.ClassificationUnknown` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.KernelInvalidArgument` | `Kerf.DiagnosticCode.InvalidArgument` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.LimitNotReached` | `Kerf.Modeling.ModelingDiagnostics.ExtentNotReached` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.LoftSectionSideOn` | `Kerf.Modeling.ModelingDiagnostics.LoftSectionEdgeOn` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.ObjectFailed` | `Kerf.Modeling.ModelingDiagnostics.ConstructionFailed` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.SweepWarning` | `Kerf.Modeling.ModelingDiagnostics.SweepFrameChanged` |
| Code property | `Kerf.Modeling.ModelingDiagnostics.TaperCornerUnmet` | `Kerf.Modeling.ModelingDiagnostics.TaperCornerGap` |
| Code string | `exchange.nothing-done` | `modeling.nothing-exported` |
| Code string | `kernel.invalid-argument` | `kerf.invalid-argument` |
| Code string | `modeling.classification-unknown` | `measurement.classification-unknown` |
| Code string | `modeling.limit-not-reached` | `modeling.extent-not-reached` |
| Code string | `modeling.loft-section-side-on` | `modeling.loft-section-edge-on` |
| Code string | `modeling.object-failed` | `modeling.construction-failed` |
| Code string | `modeling.sweep-warning` | `modeling.sweep-frame-changed` |
| Code string | `modeling.taper-corner-unmet` | `modeling.taper-corner-gap` |
| Removed | `Kerf.Modeling.BoundingBoxExtensions.Center` | `Kerf.Geometry.BoundingBox.Center (property, was Centre)` |
| Removed | `Kerf.Modeling.ModelShape.AsShape` | `Kerf.Modeling.ModelShape.Shape (IShape.AsShape implemented explicitly)` |
| Removed | `Kerf.Modeling.PointExtensions.Center` | `(the point itself)` |
| Removed | `Kerf.Modeling.PointExtensions.Cross` | `Kerf.Geometry.Vector3D.Cross (was Crossed); for a Direction3D, d.ToVector().Cross(v)` |
| Removed | `Kerf.Modeling.ShapeExtensions.ComputeVolume` | `Kerf.Modeling.ShapeExtensions.Volume, Length or Area by kind` |
| Removed | `Kerf.Modeling.ShapeExtensions.Distance` | `Kerf.Modeling.ShapeExtensions.DistanceTo` |
| Removed | `Kerf.Modeling.ShapeExtensions.ShapeOf(IShape)` | `AsShape() or the implicit conversion` |

### Every public angle is an `Angle` (unit ANG)

Kerf.Modeling's angles were numbers of degrees and the kernel's numbers of radians; both are now `Kerf.Geometry.Angle`,
made by `Angle.FromDegrees(30)` (or `FromRadians`) and read by `.Degrees` or `.Radians` (decision 3014). Every call that
gave a number fails to compile, so none is misread; the numbers Kerf.Modeling computes with are the ones it computed with
before, to the bit, for an angle given in degrees.

```csharp
var cone = new Cone(10, 4, 20, sweepAngle: Angle.FromDegrees(270));      // was arcSize: 270
var turned = plate.Rotated(Axis.Z, Angle.FromDegrees(30));               // was Rotated(Axis.Z, 30)
Angle a = v.AngleTo(w);                                                  // was v.AngleInDegreesTo(w)
Angle s = v.SignedAngleTo(w, new Vector3D(0, 0, 1));                     // the reference is given: no hidden -Z
```

- **What takes an `Angle`:** every object's angles (`Cone`, `Cylinder`, `Sphere`, `Torus`, `CounterSinkHole`, the sketch
  objects' `rotation`, `Trapezoid`, `Triangle`, `Circle`, the arcs' start and sweep, `Helix.coneAngle`, `PolarLine`,
  `PolarLocations`, `ConstrainedLines`, `Text`), the operations (`Revolve`, `Chamfer`, `Draft`, `CutCounterSinkHole`,
  `ModelExtrudeOptions.Taper`, `ExtrudeLinearWithRotation`, `DraftPrism`, `ExtrudeTaper`), `Rotated(axis, angle)` on
  shapes and transforms, `ParametersWithTangentAngle`, the selectors' parallel tolerance (`ParallelTo(Axis.Z,
  Angle.FromDegrees(0.5))`, its text written the same way), and the mesh's angular deflection (`Tessellate`,
  `Triangulate`, `MeshOptions.For`). Optional angles that defaulted to a number are `Angle?`, null for the old default
  (a full turn, 82° for a countersink, 90° for an arc).
- **What gives an `Angle`:** the objects' angle properties, `TangentAngleAt`, `Face.SemiAngle`, `Axis.AngleTo`,
  `LoftReport.Twists` and `EndReport`'s angles. `EndReport.AngleFromNormal` is null for a section that isn't planar
  (it was NaN).
- **Removed:** `AngleInDegreesTo`, `SignedAngleInDegreesTo` (and with it the hidden −Z default of the signed angle) and
  `Vector3D.Rotated(Axis, double)`, for the kernel's `AngleTo`, `SignedAngleTo(other, reference)` and
  `Rotated(Axis3D, Angle)`.
- **Unchanged until R2:** `Location`, `Rotation`, `Plane.Rotated`, `Orientation`/`WithOrientation`/`OrientationAngles`,
  `Transformed` and `Axis`'s `IsParallel` family keep their degrees; R2 replaces them with the kernel's `Placement`,
  `Frame3D` and `Axis3D`, in `Angle`.
- **The selectors' tolerance is in degrees**, as faces and lines always read it (its documentation said radians;
  decision 3013). For an edge in `ParallelTo(plane)` it was ignored for a line or a conic (exact to 1e-7) and read as a
  distance in millimeters for a spline; unit NEAR judges every edge by the angle (decision 3100).

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.Axis.AngleInDegreesTo` | `AngleTo` (returns `Angle`) |
| Remove | `Kerf.Modeling.PointExtensions.AngleInDegreesTo` | `Vector3D.AngleTo` / `Direction3D.AngleTo`; a direction and a vector: `d.ToVector().AngleTo(v)` |
| Remove | `Kerf.Modeling.PointExtensions.SignedAngleInDegreesTo` | `Vector3D.SignedAngleTo(other, reference)` (no −Z default) |
| Remove | `Kerf.Modeling.PointExtensions.Rotated` | `Vector3D.Rotated(Axis3D, Angle)` |
| Parameter | `Cone`, `Cylinder`, `Circle`, `CenterArc`, `EllipticalCenterArc`, `EllipticalStartArc`, `HyperbolicCenterArc`, `ParabolicCenterArc`, `TangentRadiusArc` (`arcSize`) and their `Operations.Make…` | `sweepAngle` |
| Member | `Circle.ArcSize`, `Cone.ArcSize`, `Cylinder.ArcSize` | `SweepAngle` |
| Parameter | `PolarLocations(angularRange)` | `sweepAngle` |
| Parameter | `Operations.Revolve(revolutionArc)` | `angle` |
| Retype | every angle above, a `double` of degrees (radians for the mesh's deflection) | the same member, an `Angle` |

### Each object makes itself: `Box.Make` (unit D3)

Each object has a `Make` for each constructor, returning its own `Result`; `Operations` holds operations only; and the
static factories Kerf.Modeling put on the kernel's shapes (`Solid.MakeBox`, `Edge.MakeLine`, `Face.Make`, …) are gone,
each with a public route (decisions 3037 to 3045).

```csharp
Result<Box> box = Box.Make(10, 20, 30);                                    // was Result<Part> box = Operations.MakeBox(…)
Result<ThreePointArc> arc = ThreePointArc.Make(a, b, c);                   // was Operations.MakeThreePointArc(a, b, c)
var arcs  = ConstrainedArcs.MakeCenteredOn(first, second, centerOn);        // was Operations.MakeConstrainedArcsCenteredOn
var face  = Operations.FillOutline(edges);                                 // was Operations.MakeFace(edges)
var wires = Operations.ConnectEdges(curves).Value;                          // was Wire.Combine(curves)
var edge  = Kerf.Construction.ShapeFactory.Line(p, q).Value;               // was Edge.MakeLine(p, q)
var solid = Kerf.Construction.Primitives.Box(10, 20, 30).Value.Shape;      // was Solid.MakeBox(10, 20, 30): corner at the origin
```

- **`X.Make(…)`, one per constructor, with its parameters** (decision 3037): `Box.Make`, `Text.Make`, `Spline.Make`, …
  for the 48 objects; `ConstrainedArcs.CenteredOn` has `MakeCenteredOn`. The constructor throws a failure as a
  `ModelingException`; `Make` returns the same failure. (Since ERR, an argument out of range is an `ArgumentException`
  from both: see below.) `Part`, `Sketch`, `Curve` and `Assembly` have none.
- **`Result<Box>` is not a `Result<Part>`.** `Result<Part> r = Box.Make(…)` doesn't compile: write `Result<Box>`, `var`,
  or `.Map(b => (Part)b)`; a `switch` whose arms are different objects' `Make` needs that `Map` on each arm.
- **Behavior change: an invalid shape a failure carries is on the error, not `TryGetInvalid`.** `Operations.MakeX`
  returned a `Result<Part>` (or `Sketch`, `Curve`), which held such a shape (a solid that isn't valid, a face of no area);
  a `Result<Ellipse>` can hold only an ellipse. Read `result.Error.Shapes` instead of `result.TryGetInvalid(out …)`; a
  script's constructor still throws a `ModelingException` whose `TryGetInvalid` gives it.
- **`Operations.Make…` go** (decision 3038): `Operations.MakeBox(…)` is `Box.Make(…)`, and so on for all 68, with
  `MakeTangentRadiusArc` as `TangentRadiusArc.Make`. `MakeFace`, `MakeHull`, `MakeRegions` and `MakeMeshSolids` are
  `FillOutline`, `ConvexHull`, `FindRegions` and `MeshToSolids` (decision 3041).
- **The topology factories go** (decision 3039). Their public routes:
  - `Edge.MakeLine(a, b)` → `ShapeFactory.Line(a, b).Value`; `Vertex.Make(p)` → `ShapeFactory.VertexAt(p)`;
    `Wire.Make(edges)` → `ShapeFactory.FromEdgesInAnyOrder(edges).Value`; `Wire.MakePolygon(points)` →
    `ShapeFactory.Polygon(points, closed: true).Value`; `Face.Make(wire)` → `ShapeFactory.FromWire(wire).Value`;
    `Face.FromPlane(frame)` → `ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(frame))).Value`;
    `Compound.Make(shapes)` → `Compound.Create(shapes)`; `Shell.Make(face)` → `Shell.Create([face])` (all
    `Kerf.Construction`);
  - `Solid.MakeBox/Cylinder/Cone/Sphere/Torus/Wedge(…)` → `Primitives.Box/…(…).Value.Shape`, the corner or base at the
    origin as before (the part objects are centered);
  - `Edge.MakeCircle(r)` → `ShapeFactory.Circle(new Circle3D(frame, r)).Value`; arcs through
    `TrimmedCurve3D.Arc(…)` and `ShapeFactory.FromCurve`, or the arc objects (`CenterArc`, `EllipticalCenterArc`, …);
  - `Edge.MakeSpline/Bezier/BSpline/Helix/ThreePointArc/TangentArc(…)` → `new Spline(…).Edge` and so on;
    `Edge.MakeConstrainedArcs/Lines(…)` → `new ConstrainedArcs/ConstrainedLines(…).Edges()`;
  - extrusions, revolutions, sweeps, lofts and thickening → `Operations.Extrude/Revolve/Sweep/Loft/Thicken`, or the
    kernel's `Sweeps`; filled and approximated surfaces → `Surfaces.Fill`, `BSplineSurface.Approximate` and
    `ShapeFactory.FromSurface`; `Solid.Make(shell)` → `HealingOperations.MakeSolid(shell)`;
  - `Wire.Combine(curves)` → `Operations.ConnectEdges(curves).Value` (decision 3040);
    `Vertex.CommonVertex(e1, e2)` → `e1.FindCommonVertex(e2)`, null where they share none (decision 3043).
  - `Face.Make(outer, holes)` → `ShapeFactory.FromWires(outer, holes, planarOnly: true, fix: true).Value`: **a face with
    holes needs `fix: true`** (its holes are turned to run the other way round from the outline; without it the face
    isn't valid, "Bad orientation of subshape");
  - `face.MakeHoles(holes)` → the kernel's `face.WithHoles(holes).Value` (the owner's ruling: one name per concept).
    **It doesn't fix the face**, as `MakeHoles` did: give each hole running opposite the outline (`hole.Reversed()` for a
    counterclockwise circle or a face's outer wire), or it fails "Bad orientation of subshape"; a hole with no curve on a
    curved face (a projected wire) needs `HealingOperations.Fix(face.WithHoles(holes, checkResult: false).Value)`;
  - an ellipse whose y radius is the larger → `Ellipse3D.FromRadii(frame, xRadius, yRadius)`; arcs of every conic →
    `ShapeFactory.Arc(conic, start, end, counterclockwise)`, the edge of `TrimmedCurve3D.Arc` with the same arguments: a
    clockwise arc from a to b is `Arc(conic, b, a, counterclockwise: false)`. `Edge.MakeCircle`'s hidden 360° for an end
    left out goes: give both ends;
  - `ExtrudeTaper(…, flipInner: false)` → `Operations.Extrude` with `ModelExtrudeOptions { Taper = …, ReverseHoleTaper = true }`;
    `Shell.MakeSheet(faces, mergeCoplanar)` → `Operations.Sew(faces, mergeCoplanar)`; `Edge.MakeMidWay(a, b, t)` →
    `Operations.Interpolate(a, b, t)` (decision 3045);
  - with no public route in 0.11.0: the twisted extrusion (`Solid.ExtrudeLinearWithRotation`, until a twist is an
    `Extrude` option, decision 3044).
- **A solid loft's end sections must lie in a plane** (decision 3045): `Operations.Loft` refuses, before lofting, a
  solid loft whose first or last section doesn't, with `modeling.not-planar` naming it; its caps would be planar faces.
  A vertex end, a closed loft and a shell loft are unchanged. An end that lies on a curved surface (a wire drawn on a
  cylinder, say), which the kernel used to cap with a face of that surface, is now refused too, by the owner's ruling;
  loft it as a shell and cap it yourself. Planar means within 1e-6, or the wire's largest edge tolerance if larger.
- **Faces that don't sew into a sheet are a failure**, `modeling.sheet-failed`: `Operations.Sew` returns it, and a
  sheet's 2D fillet and chamfer and `CutSheet` (internal since ERR) throw it as a `ModelingException`, where
  `Shell.MakeSheet` threw `ArgumentException`.

### Objects carry their warnings; argument errors are the caller's (unit ERR)

An object now carries the warnings of the steps that made it (decision 3032). The ambient capture scope is gone: what
an operation warned of is on its result and on the object it made, the same warnings in the same order, and an object
made from warned objects carries theirs too, earlier steps first, each once.

```csharp
var offset = Operations.Offset(squares, -1.5);       // Result<ModelShape>
offset.Diagnostics;                                   // this step's warnings, as before
offset.Value.Warnings;                                // the same, after any its inputs carried
var hollowed = part - new Box(2, 2, 2);               // an operator's warnings are its object's
hollowed.Warnings;                                    // was: using var w = Warnings.Capture(); … w.Diagnostics
hollowed.WarningHistory.Own;                          // this step's own; .Inputs the steps before, as a tree
```

| Before 0.11 | Now |
| --- | --- |
| `using var w = Warnings.Capture(); …; w.Diagnostics` | `obj.Warnings`, or the operation's `Result.Diagnostics` |
| `WarningScope`, `Warnings.Warn`, `Warnings.Note` | gone (internal) |
| `part.Bounds()` gave a `BoundingBox` | a `Result<BoundingBox>`: `.Value` where the box is sure to be known; a box not known is a failure, `measurement.box-unknown` (decision 3036) |
| `part.Tessellate(…)` gave the vertices and triangles | a `Result<(Vertices, Triangles)>`, its warnings on it |
| `part.Triangulate(…)` | the same `ViewerMesh`, with `Warnings`; each `MeshNode` has its `Warnings` |
| `shape.Cut(tool)`, `shape.Fuse(…)`, `shape.Intersect(…)`, `a + b`, `a - b`, `a & b` on kernel `Shape`s, `Axis3D`/`Frame3D`/`Placement`/`Point3D.Intersect(Shape)`, `Shell.CutSheet` | internal: a kernel shape can't carry a warning (the operators still compiled, and threw when run, until OPS-A removed them: see below). Use `Part`/`Sketch`/`Curve` (`Subtract`, `Add`, `Intersect`, `-`, `+`, `&`), or the kernel's `BooleanOperations.Cut`/`Fuse`/`Common`, which return a `Result` |
| `new Box(0, 1, 1)` threw `ModelingException` (`kerf.invalid-argument`); `Box.Make(0, 1, 1)` failed | throws the kernel's `ArgumentOutOfRangeException`, both (decision 3034) |
| `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException`, `IsKernelBug` | gone: `Diagnostic.Whose(exception)` (decision 3035) |

- **Breaking: a warning with nowhere to go is thrown** (decision 3031). A member whose value can't carry a warning (a
  measure, a point, a kernel shape, a selection) throws it as a `ModelingException` whose error is the warning (its code,
  words and shapes), where before it went to the trace alone: `stl.Volume` of a mesh with a triangle turned round throws
  `mesh.flipped`, `MeshOptions.For(shape)` throws `mesh.deflection-estimated` where the box it read fell back. Inside an
  operation that measures the same, it is that operation's warning. A kernel shape's `Fillet2D`, `Chamfer2D`, `Hollow`,
  `Fillet`, `Chamfer`, `Offset` and transformations run whole first, then throw every warning they raised, each an error.
  (OPS-A then made the fillet and chamfer shorthands the objects' only, carrying their warnings: see below.)
- **Breaking: an argument out of range is an `ArgumentException`, from the constructor and `Make` alike** (decision
  3034): a size, a NaN, a null, a zero vector, a weight below zero, an angle past a turn. Whatever needs the geometry to
  decide is a failure or a warning: `PlacementAt` with its X direction along the tangent fails, `modeling.construction-failed`
  (it was an `ArgumentException`), `TangentAt` where a curve's speed falls to nothing fails,
  `modeling.not-measurable` (it was the kernel's `InvalidOperationException`), and a slot whose center separation is under twice the tolerance fails, said. A few
  kernel members still refuse as an argument what needs the geometry (an arc through three points in a line): those are
  argument exceptions until unit MOB makes them failures.
- **`Diagnostic.Whose(e)`** says whose an exception is: `Whose.Refusal` for a `ModelingException` (by its exact type,
  also inside a `TargetInvocationException` or an `AggregateException` of one) that isn't `kerf.engine-fault`; `Whose.Bug` for a fault Kerf met (`kerf.engine-fault`) or an
  exception it marked, or one of the kernel's own failures let out of a public member; `Whose.NotKerfs` for everything
  else, an argument exception among them (the caller's broken precondition).
- **`Operations.Split` keeps the Boolean's warnings** (K-15's gap G7): a box split by a shell carries the solid
  builder's unclassified-faces warning on the split's result and its object. Every kernel result the layer reads keeps
  its warnings (decision 3033): a fillet's, a chamfer's, a draft's, a clean's, `FindRegions`' among those that dropped
  them. The typed overloads (`Split(Part, …)`, `BoundingBox(Part)`) carry their object's earlier warnings, and
  `MeshToSolid`'s part carries the mesh's.
- **A sweep's frame warning has one code:** where the frame asked failed and another was used, the warning is
  `modeling.sweep-frame-changed`, with the kernel's words; the sweep's other warnings keep their own codes (every
  warning of a sweep's step was relabeled before).
- **A step that warned of nothing owns nothing:** `WarningHistory.Own` is empty, as its result's warnings are, and
  `Warnings` holds what its inputs carried.
- The importers' objects carry the reader's warnings, as their results do; the selections that return a `Result`
  (`Edges(Select)`, `EdgesMadeBy`, `EdgesDerivedFrom` and their kin, `Selector.Apply`) carry those met selecting.
- **A warning a step meets again is given once, counted:** alike warnings (the same code, words, ids and values) one
  step raised, as a Boolean's attempts each say theirs, are one diagnostic whose `Count` says how many and whose `Shapes`
  are every sub-shape any of them named. A cut that gave four alike `boolean.acquired-self-intersection` gives one,
  `Count` 4.
- **Warnings that were notes reach results now.** Before 0.11 some warnings went only to a capture scope (a note), never
  into a result's `Diagnostics`; each is now the step's warning, on its result and its object:

  | Warning | Met in | Before 0.11 |
  | --- | --- | --- |
  | `modeling.not-cleaned` | the algebra's `Add`, `Subtract`, `Intersect` and operators, `Clean`, the Booleans that leave a clean out | a note |
  | `measurement.box-measured`, `measurement.box-fallback` | a step that reads a box that was measured or fell back (`Bounds` inside an operation, an alignment) | a note |
  | the kernel's warnings on a value read through the layer's measures and results (`ValueOrFailure`; a fit kept past its tolerance) | any step | a note |
  | `construction.loft-knots-merged` and a loft's other warnings | a loft whose solid is recovered | a note |
  | `construction.non-manifold-wire` | a wire of edges that branch | a note |

- **A helix, circle or sweep path that can't be is the caller's argument error, said up front:** `new Helix(0, …)`
  (a pitch, or height, of 0 or less; a cylinder's radius of 0) and `new Circle(0)` throw `ArgumentOutOfRangeException`
  naming the parameter, as their `Make` does (they gave the kernel's "out of range" and `modeling.not-planar`), and a
  sweep along no edges throws `ArgumentException`.
- **`ControlledLoft`'s part carries the loft's warnings** (`LoftedPart.Part.Warnings`), as its result does; by arc length
  throughout, a first try kept warns once, and one that falls back leaves none of its own (decision 3051).
- Equality ignores warnings; a copy (`Moved`, `WithLabel`, `As<T>`) keeps them.

### Small follow-ups (unit FOLLOWUPS)

- **`Wire.Stitch`'s failure says what to do in Kerf.Modeling's words:** "Stitch adds this wire's edges, then the
  other's, each meeting the wire so far; Wire.FromEdgesInAnyOrder takes edges in any order.", where it relayed the
  kernel's advice, which names the kernel's own calls. The code (`construction.wire-not-connected`), the values and the
  rest of the message are the kernel's, as before.
- **`FilletRadiusBound` beside a wall of revolution cut at a tilt is 3 to 11 times faster**
  (kernel decision 3052), with the same limits and results: a torus cut 2° off square, 4.2 s to 0.41 s.

### `IsNear` is a distance and an angle; the selector's plane test is an angle for every edge (unit NEAR)

`IsNear` was the five-decimal-place rounding the layer's old `Vector` called equality, kept by R2 as a stopgap: two
points 2e-10 apart either side of a rounding boundary weren't near, and two that rounded alike could be 1.7e-5 apart. It
is now a tolerance test with named defaults (decision 3098):

```csharp
a.IsNear(b);                                   // points within Constants.NearTolerance, 1e-5
a.IsNear(b, 0.01);                             // within 0.01 (the kernel's member; was IsEqual)
d.IsNear(e, Angle.FromDegrees(0.1));           // directions within 0.1°; by default Constants.NearAngularTolerance, 1e-5 rad
axis.IsNear(other, 1e-3, Angle.FromDegrees(1));  // origin within 1e-3 and direction within 1°; frames and placements alike
```

- **Points and vectors** compare by distance (a vector by the length of the difference); **directions** by the angle
  between them (opposite directions aren't near); **axes** by origin and direction; **frames** by origin, X and Z;
  **placements** by origin, by how they turn X, Y and Z (a mirrored placement isn't near its unmirrored twin; the
  rounded key called a point mirror near the identity) and by the size of their scale, within the linear tolerance. A
  negative or NaN tolerance throws.
- **The defaults** are the reach of the rounding they replace: `Constants.NearTolerance` (1e-5) and
  `Constants.NearAngularTolerance` (1e-5 radians, the turn that moves a unit direction's tip by 1e-5). Every call compiles
  unchanged; a pair within a hair of 1e-5 apart may answer differently.
- **One name in the kernel too** (the owner): the kernel's `Point3D`, `Point2D`, `Direction3D` and `Direction2D`
  `.IsEqual(other, tolerance)` are **`IsNear(other, tolerance)`**, the same tests, now refusing a negative or NaN
  tolerance; Kerf.Modeling's `IsNear(other)` is the default form of each. The vectors' `IsEqual(other, linear, angle)`
  (OCCT's lengths-and-directions test, another concept) goes for `IsNear(other, tolerance)`, the length of the
  difference.
- **`IsNear` can't key a set:** a tolerance test isn't transitive. `PointComparer.Near` is **`PointComparer.Rounded`**
  (and R2's `PlacementComparer.Near` is `PlacementComparer.Rounded`), still the five-place rounding, an equality whose hash
  agrees, and documented as not `IsNear` (decision 3099). The placement comparer also keys the sign of the scale, so a
  point mirror isn't the identity in a set.
- **`Edge.IsGeometricallyEqual(other, tolerance)`** compares its ends, centers and control points within its own
  `tolerance` (1e-6 by default), where it rounded them to five places, and so does `Wire.IsGeometricallyEqual`. Edges
  whose points differ by 1e-6 to 1e-5 were equal and now aren't: `Touch`, which drops an edge equal to one it found,
  may list an edge twice that it listed once. A larger tolerance given now loosens the points too.
- **`ParallelTo(frame)` and `NotParallelTo(frame)` judge an edge by the angle** (decision 3100). An edge is parallel when
  it lies in a plane, to within the new `planarTolerance` (a distance, `Constants.Tolerance`, 1e-6, by default), whose
  normal is within the angle of the frame's; a straight edge when its direction is within the angle of the plane. Before,
  the angle was ignored for a line or a conic (exact to 1e-7 radians) and its number of degrees read as millimeters of
  pole spread for a spline. Now a line or circle tilted 1° is parallel at 5° and not at 0.5°, and a spline wobbling
  0.3 mm out of the plane isn't parallel at any angle, unless `planarTolerance` takes it in. A spline's distance is its
  poles', which may stand a little further out than the curve. With the defaults, a circle edge tilted by up to 1e-5°
  is now parallel, as its faces always were, and a spline whose poles stand more than 1e-6 mm out of the plane (where
  1e-5 mm passed) isn't.
- **A negative angle** given to `ParallelTo` or `NotParallelTo` (an axis or a frame) throws `ArgumentOutOfRangeException`,
  where it selected nothing.
- **`Selector.Apply` fails, rather than throws,** when a convexity step can't measure a vertex or a lone edge: it threw
  `InvalidOperationException` ("this selection was not taken from a shape"), and now the failure
  `modeling.selector-not-applicable`, as it promises.
- **Saved selectors:** text without `planarTolerance:` reads as before, the default, and its tolerance (written
  `Angle.FromDegrees(…)`, or a bare number of degrees in 0.10's text) is the same angle. Only an edge step's selection can
  change, as above; face steps and `ParallelTo(axis)` are untouched. A step with a planar tolerance that isn't the
  default writes it: `ParallelTo(Frame3D.XY, planarTolerance: 0.001)`. The two plane steps' `Deconstruct` has a third
  out parameter, so `step is Selector.ParallelToPlane(var f, var t)` and `var (f, t) = step` take a third variable.

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.PointComparer.Near` | `Rounded` |
| Member | `Kerf.Geometry.Point3D.IsEqual`, `Point2D.IsEqual`, `Direction3D.IsEqual`, `Direction2D.IsEqual` | `IsNear` (parameter `tolerance`) |
| Remove | `Kerf.Geometry.Vector3D.IsEqual`, `Vector2D.IsEqual` | `IsNear(other, tolerance)`, the length of the difference (another test: hand work) |
| Member | `Kerf.Modeling.PlacementComparer.Near` (new in 0.11) | `Rounded` |
| Parameters | `IsNear(other)` on points, vectors, directions, axes, frames and placements | `IsNear(other, tolerance)` / `IsNear(other, linearTolerance, angularTolerance)`, optional |
| Parameter | `ParallelTo(frame, tolerance)`, `NotParallelTo(frame, tolerance)` and the two plane steps | `planarTolerance` added, optional |
| Deconstruct | `Selector.ParallelToPlane`, `NotParallelToPlane` (frame, tolerance) | (frame, tolerance, planarTolerance) |

### One shape for an operation (unit OPS-A)

- **Fixed: a chamfer by a distance and an angle has the angle asked on every edge** (decision 3104). It was made as
  a chamfer by two distances, the second `distance·tan(angle)`, which is the asked angle only where the edge's faces
  meet at 90°: on a 60° edge, asking 30° gave 35.1°. It is now the kernel's chamfer by an angle. **Results change on
  edges whose faces don't meet at a right angle**; on right-angled edges they are the same, bit for bit. Where OCCT's
  chamfer by an angle fails on an edge between two planes (it did on an equilateral prism's upright at 30°, at some
  lengths and not others), the same chamfer is built by its two distances, the second
  `distance·sin(angle) / sin(opening + angle)`.
- **Fixed: a 2D chamfer by a distance and an angle has the angle asked at every corner** (decision 3104). The second
  distance was `distance·tan(angle)` at every corner, so at a parallelogram's 60° corner 30° asked gave 35.10°, and at
  its 120° corner 21.21°. It is now `distance·sin(angle) / sin(corner + angle)`, the corner the angle its edges make.
  Where the other edge is an arc or another curve, the chamfer's line is drawn at the angle from the point at the
  distance along the reference, and the second distance is the length along the curve to where it meets it (40° asked
  on a circular segment's corner gave 52.77° by the tangent). **Results change at corners that aren't right angles**;
  at right-angled corners they are the same, bit for bit. Corners of different angles are chamfered one group after
  another.
- **Fixed: a 2D chamfer is made at the corner asked** (decision 3113). On a face whose two edges meet at both ends
  (a circular segment), `Chamfer` of a `Sketch`'s or `Curve`'s vertex chamfered the other corner, silently, by one
  distance, two distances or an angle alike. It now chamfers the vertex given. The 2D fillet was right already.
- **Breaking: a 2D chamfer by an angle from a curved edge is refused** (decision 3104): an angle from a curve is no one
  direction, so `Chamfer(sketch, vertices, distance, angle, reference)` fails with `modeling.no-solution` where a
  corner's reference edge (by default its first) is curved, saying to give two distances there. Before, it was built at
  an angle by the tangent. Give a straight edge as the reference, or two distances.
- **Breaking: a chamfer's angle that can't close is refused** (decision 3104). Where the angle and the angle the faces
  (between two planes) or the corner's edges make reach 180°, the chamfer's face or line never meets the other at any
  length: `Chamfer` fails with `modeling.no-solution`, saying the largest angle that fits there, and the shorthands throw
  it as a `ModelingException`. Before, it was built at another angle (60° asked on a hexagonal prism's upright, whose
  faces meet at 120°, made a chamfer at 38.8°), or, in 3D since this unit's first change, failed saying to try a
  smaller length. A chamfer at an angle that fails otherwise no longer says to try a smaller length, as a smaller one
  isn't known to build. Ask an angle under the one the message gives.
- **Breaking: a chamfer is one of three forms** (decision 3103, 3105). `Operations.Chamfer(target, edges, distance)`,
  `Chamfer(target, edges, distance, secondDistance, reference?)` and `Chamfer(target, edges, distance, angle,
  reference?)` replace the one form with `secondLength:`, `angle:` and `reference:`, which refused both at once at run
  time; the vertex forms are the same three with `Edge? reference`. `length` is `distance`, `secondLength` is
  `secondDistance`. A distance that isn't finite and above zero, an angle outside (0°, 90°), or an empty selection throws
  `ArgumentOutOfRangeException`.
- **Breaking: a fillet's radius and selection are checked before anything is built** (decision 3105):
  `Fillet(target, edges | vertices, radius)` and the `Fillet`/`Fillet2D` shorthands throw `ArgumentOutOfRangeException`
  for a radius that isn't finite and more than zero, or no edges or vertices. Before, the radius went to the kernel or
  the 2D fillet, which refused it as their own failure or exception (a `Result` failure for a radius of 0 or less on a
  part). Give a radius above zero and at least one edge; check those before calling where they come from a user.
- **Breaking: the vertex forms are typed by their target:** `Fillet`/`Chamfer` of a `Sketch`'s vertices is a
  `Result<Sketch>`, of a `Curve`'s a `Result<Curve>`, of any other `IShape` a `Result<ModelShape>` as before.
- **Breaking: a single edge or vertex form is gone:** `Fillet(part, edge, r)` is `Fillet(part, [edge], r)`.
- **Breaking: the shorthands are on objects only, and carry their warnings** (decision 3105).

| Before 0.11 | Now |
| --- | --- |
| `part.Fillet(r, edges)` (a kernel `Shape`) | `part.Fillet(edges, r)`, a `Part` |
| `part.Chamfer(d, d2, edges, face, options)` | `part.Chamfer(edges, d, options)`, `part.Chamfer(edges, d, d2, reference, options)` or `part.Chamfer(edges, d, angle, reference, options)`, a `Part` |
| `face.Fillet2D(r, vertices)`, `wire.Chamfer2D(…)` on kernel shapes | `sketch.Fillet2D(vertices, r)`, `sketch.Chamfer2D(vertices, d, d2?, reference?)`, a `Sketch`; on a `Curve`, a `Curve` |
| kernel `Shape`/`Solid`/`Face`/`Wire` `.Fillet`, `.Chamfer`, `.Fillet2D`, `.Chamfer2D` | internal: wrap the shape (`new Part(solid)`, `new Sketch(face)`, `new Curve(wire)`), or use the kernel's `FilletOperations` and `Fillet2DOperations`, which return a `Result` |
| a shorthand threw each warning as an error | its object carries the warnings; it throws only a failure, with that failure's warnings |
| `Operations.Chamfer(t, edges, length: 1, angle: Angle.FromDegrees(30))` | `Operations.Chamfer(t, edges, 1, Angle.FromDegrees(30))` |
- **Breaking: one set of forms per operation** (decision 3106). `Mirror`, `Scale`, `Split`, `Offset`, `Project`,
  `BoundingBox`, `Sweep`, `FillOutline`, `FindRegions`, `Trace`, `Revolve`, `Extrude` and `Thicken` each take kernel
  shapes in any list (`Op<T>(IEnumerable<T>) where T : struct, IShape`), a mixture (`IEnumerable<IShape>`), objects of
  one class (`IEnumerable<Part>`, `<Sketch>`, `<Curve>`) where the result's class follows, one shape (`IShape`) and one
  object. A `List<Box>` mirrored is a `Part` now, not a `ModelShape`; `BoundingBox(part)` is a `Result<Part>`. Code
  that passed a `List<Shape>`, a `List<Face>` or one shape compiles as before; `Sweep(face, …)`, `Sweep(edge, …)`,
  `Sweep(wire, …)` and `Sweep(shell, …)` now return `Result<ModelShape>`, not `Result<Part>`/`Result<Sketch>`: wrap
  the section as an object (`Sweep(new Sketch(face), …)`, `Sweep(new Curve(wire), …)`) for the typed result, or read
  `.Value` as the base kind.
- **Breaking: `ShapeList<T>.Upcast()` is `AsShapes()`**, on any sequence of shapes, keeping a `ShapeList`'s `Origin`.
- **Breaking: a revolve's axis is required, and `clean` is `ModelRevolveOptions.Clean`** (decision 3107).
- **Breaking: `Mirror`'s and `Split`'s plane, and `Scale`'s factor, are required** (decision 3108); write the old
  default, `Frame3D.XZ`, where it was left out (`Mirror(part)` → `Mirror(part, Frame3D.XZ)`), and `Scale(…, 1)` did
  nothing.
- **Breaking: `Thicken`'s list forms refuse a thickness of 0, NaN or an infinity** (decision 3106) with
  `ArgumentOutOfRangeException`, as its single forms did: a list of faces used to go to the kernel with it. Give a
  thickness other than zero.
- **Breaking: `Project(null)` throws `ArgumentNullException`** (decision 3106), not a `NullReferenceException` or a
  failure from inside; give the shapes to project.
- **Breaking: parameters renamed** (decision 3108): `toExtrude` → `profile`/`faces`, `toThicken` → `sheet`/`faces`,
  `bisectBy` → `plane`/`tool`, `sectionBy` → `plane`/`planes`. Only named arguments are affected.
- **Breaking: `Text` takes a `ModelTextOptions`, and its font is Liberation Sans by default** (decision 3109). Text
  that named no font was Arial where Arial is installed, Liberation Sans with a `font.substituted` warning elsewhere; it
  is Kerf's own Liberation Sans on every machine now, even where another copy is installed, so its shape changes where
  Arial was installed (Windows, macOS), and is the same everywhere. Name
  `Font = "Arial"` for the old look. `Text.Options` holds the options as used, in place of `FontName`, `FontPath`,
  `FontStyle`, `TextAlign`, `Align`, `TextPath`, `PositionOnPath` and `SingleLineWidth`. `Text.Path` is the path where
  the text is now, turned by its rotation and moved, located and mirrored with it, as `Polygon.Points` are (decisions
  3120, 3121); `Options.Path` is the path as given, so the options make the same text again.
- **Breaking: `ExportDxf` takes a `DxfWriteOptions`** (decision 3110); its `DefaultLayer` is a `DxfLayer`, and one not
  named `"0"` is refused.
- **Breaking: `Wedge` takes its top face's corners as `(X, Z)` pairs** (decision 3111), `TopMinimum` and `TopMaximum`,
  in place of `XMin`, `ZMin`, `XMax` and `ZMax`.
- **Breaking: typed values** (decision 3112): `CurveExtent.Target` is internal (read `Kind` and `TryGet`);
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

### Objects that stay true; one meaning of `==` (unit OPS-B)

- **Breaking: an object's `==`, `!=` and `Equals` count the orientation, as the kernel's `Shape ==` does**
  (decision 3118). A reversed copy of an object is no longer equal to it; `IsSame` still answers "the same shape in
  either orientation", and is what to call where orientation shouldn't count. Empty objects of one class are still
  equal, and label, colour and warnings still aren't compared. `LoftedPart`, a record holding a `Part`, compares
  it the same way.
- **Breaking: `Scaled`, `TransformGeometry`, `TransformShape` and `ToSplines` return the base kind** (decision 3119).
  A `Box` scaled is a `Part`, a `Circle` a `Sketch`, a `Line` a `Curve`, typed so; their constructor values no longer
  describe the result, so they aren't kept. Label, colour, `ForConstruction`, history and warnings are kept. Moves,
  rotations and mirrors keep the class.
- **Breaking: a chamfer has no time limit by default** (kernel decision 3116). `ChamferOptions.Timeout` was 20 s.
  `Operations.Chamfer`, the objects' `Chamfer` and `FindMaximumChamferDistance` take no cancellation token: bound them
  with `using (Kerf.Cancellation.Use(token)) { … }` around the call, or pass
  `new ChamferOptions { Timeout = TimeSpan.FromSeconds(20) }` where the options are taken to keep the old limit.
- **Breaking: `Mirrored` takes its plane** (decision 3122). `.Mirrored()` meant `Frame3D.XY`; write
  `.Mirrored(Frame3D.XY)`.
- **Fixed: an object's stored positions follow it** (decision 3120). After `Moved`, `Located`, `Rotated`, `Translated`,
  `Mirrored`, `*` by a placement or `ToLocalCoordinates`/`FromLocalCoordinates`, `Polygon.Points`, `SlotCurve.Curve`,
  `SlotCenterPoint.Point`/`SlotCenter`, `TangentRadiusArc`'s points, `Airfoil.CamberLine` and `Triangle`'s edges and
  vertices are where the moved object is, not where it was built.
- **Fixed: they are right from construction too** (decision 3121). A `Polygon`, `SlotCurve` or `SlotCenterPoint`
  built with a `rotation` (or an alignment that moves it) gave the points before the turn; they now lie on the shape.
- **Fixed: an assembly's children follow its mirror, scale and other transforms** (decision 3123). They were left
  where they were while the compound moved.

### One set of frames: `Placement`, `Frame3D`, `Axis3D` (unit R2)

Kerf.Modeling's own `Location` (with `Translation` and `Rotation`), `Plane`, `Axis` and `RotationOrder`/`Intrinsic`/
`Extrinsic` go; their places are the kernel's `Placement`, `Frame3D`, `Axis3D` and `EulerSequence`, and their other
behavior is Kerf.Modeling's extension members on those types (decision 3053). The `System.Numerics.Plane` clash goes
with the type.

```csharp
using static Kerf.Topology.Placement;
var boss   = Translation(0, 0, 7) * new Cylinder(13, 14);                   // was new Translation(0, 0, 7) * …
var wedge  = new Wedge(10, 5, 8, (0, 0), (4, 8), placement: Rotation(x: Angle.FromDegrees(90)));   // was new Rotation(90, 0, 0)
var onSide = Frame3D.XZ.Offset(5) * new Circle(4);                         // was new Location(Plane.XZ.Offset(5)) * …
var holes  = new GridPlacements(20, 20, 3, 2) * new Cylinder(2, 10);       // was GridLocations
var top    = part.Faces().GroupBy(Axis3D.ZAxis).Last();                    // was GroupBy(Axis.Z)
var frame  = Frame3D.Of(face);                                             // was new Plane(face)
var (alpha, beta, gamma) = part.Placement.ToEulerAngles();                 // was part.OrientationAngles
```

- **Constructors become factories:** `new Location(p)` is `Placement.At(p)`, `new Location(v)` `Placement.Translation(v)`,
  `new Location(plane)` `Placement.FromFrame(frame)`, `new Location(p, (x, y, z))` `Placement.At(p, x, y, z)` with
  `Angle`s, `new Location()` `Placement.Identity`; `new Plane(origin, x, z)` is `Frame3D.At(origin, x, z)`, `new
  Plane(face)` `Frame3D.Of(face)`, `new Plane(axis)` `Frame3D.Of(axis)`; `new Axis(p, v)` is `Axis3D.Through(p, v)`, `new
  Axis(edge)` `Axis3D.Of(edge)`.
- **Presets:** `Axis.X`/`Y`/`Z` are `Axis3D.XAxis`/`YAxis`/`ZAxis`; `Plane.Top`, `Front` and `Right` are `Frame3D.XY`, `XZ`
  and `YZ` (one name per frame, decision 3055); `Intrinsic.XYZ` is `EulerSequence.IntrinsicXYZ`.
- **Equality is exact; `IsNear` is the tolerant one** (decision 3057). The twins compared to five decimal places; the
  kernel's `==` and `Equals` are exact. `placement.IsNear(other)`, `frame.IsNear(other)` and `axis.IsNear(other)` are the
  layer's tolerant comparison (a distance and an angle since unit NEAR, decision 3098), and `PlacementComparer.Rounded`
  keys a set or dictionary by the five-place rounding. A comparison that compiles may answer differently now: check each
  `==`, `Equals`, `Assert.Equal` and hash set on these types.
- **The part objects take `placement:`** (decision 3058): `Box`, `Cone`, `ConvexPolyhedron`, `Cylinder`, `Sphere`, `Torus`
  and `Wedge` (and their `Operations.Make*`) take `Placement? placement`, a full rigid placement applied after `align`,
  which may turn and move the object. The object's own shape is moved by it, so `box.Placement` is the placement given and
  `new Box(…, placement: p)` is `p * new Box(…)`. `BasePartObject.Rotation` goes. The BRep text of a turned object
  changes (its location is on the object's compound), its geometry doesn't; `.Located(q)` on it now replaces the
  placement, as on `p * box`.
- **The word "Location" becomes "Placement":** `PlacementList` (was `LocationList`, and `Locations`, whose constructor
  it takes), `GridPlacements`, `PolarPlacements`, `HexPlacements`, `PlacementAt`, `CenterPlacement`, `Placements(…)`,
  `DistributePlacements`, `LocalPlacements`, `MeshNode.Placement`, the oriented box's `Placement` (and `Frame`, was
  `Plane`), and a shape's `Placement` (was `Location`). Parameters named `plane` are `frame`, `location` `placement`
  (but the topology factories', which unit D3 removes).
- **Euler angles are `Angle`s:** `shape.OrientationAngles` goes for `shape.Placement.ToEulerAngles()`;
  `WithOrientation(Vector3D)` is `WithEulerAngles(Angle, Angle, Angle, sequence)`; `Frame3D.Rotated(x, y, z, sequence)`
  takes `Angle`s. `WithLocation` goes: `Located` does the same. `Transformed(rotation, offset)` goes: the kernel's
  `Transformed(in Transform3D, copyGeometry)` with `(Translation(offset) * Rotation(…)).Transform`.
- **`Axis3D.IsSkew(other, angularTolerance, linearTolerance)`** takes an angle and a distance (decision 3059): its one
  number was read as both. The kernel's `IsParallel`, `IsNormal`, `IsOpposite` and `IsCoaxial` take their tolerance;
  `Constants.AngularTolerance` is the 1e-5° the layer gave when none was given.
- **Frames from a placement or a face aren't rounded to 14 places** (decision 3060), as build123d does: they are as
  computed, which is more exact (the gallery's intersecting pipes now meet the box's faces in exact ellipses: 114 edges
  where there were 107, the volume the same).
- **The selector's text:** `GroupBy(Axis3D.ZAxis)`, `ParallelTo(Frame3D.XY)`, and an axis or frame that isn't a preset as
  `Axis3D.Through(…)` or `Frame3D.At(origin, zDirection: …)` (a plane step holds its plane by its origin and normal), which
  read back to exactly the same numbers (decision 3061). A preset is named only where the value is exactly the preset: an
  axis a few millionths of a radian off Z is written as itself, as the text then selects what the step does (0.10 wrote
  it `Axis.Z`, which selected other faces). Text saved from 0.10 (`GroupBy(Axis.Z)`) doesn't parse as this release's.
- Gone with no successor: the twins' formatted text (`ToString("F2")`), the unary minus of a location
  (`Placement.FromFrame(p.Frame.Reversed())`), `Plane * Plane` and the conversions (`ToPlacement()`, `ToAxis3D()`,
  `ToFrame3D()`, `ToPlane3D()`, `ToTransform3D()`, which is `.Transform`).
- On a kernel shape (`Face`, `Wire`, `Solid`…), `Moved(placement)` and `Located(placement)` are the kernel's and return
  `Shape`: cast where a `Face` was wanted. (Since the kernel's D3 they return the shape's own type, a `Face` for a
  `Face`, and the cast is redundant: kernel decision 3042.)
- `kerf-rename rewrite-twins` rewrites a script or project's code (`kernel/tools/kerf-rename/README.md`).

## 0.10.0

0.10.0 makes Kerf.Modeling fail one way and say more. An operation whose failure a caller should expect returns a
`Result` with a code, its shapes and its numbers; exceptions are for misuse and cancellation; a query with no answer
for a shape's kind is null. Many results that were wrong without a word are now right or fail, and each step can now
say what it made. The kernel's changes reach this package too: see the kernel's CHANGELOG. Each entry under "In
detail" names its decision.

### New

- **What each step made:** `FacesMadeBy`, `EdgesMadeBy` and `VerticesMadeBy` (with `MadeByIncluding`), `Trace`, and
  `FacesDerivedFrom`, `EdgesDerivedFrom`, `VerticesDerivedFrom` and `ParentsOf` (with `DerivationKind`), through any
  number of later steps (Swarf's request 27). `Select.New` and `Select.Last` now answer through shells, `Thicken`,
  sweeps of a face, tapered extrusions, lofts, holes and 2D fillets.
- **Holes into a part:** `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`, at a location on the
  part, to a depth or through.
- **A controlled loft:** `Operations.ControlledLoft` with `LoftOptions` (connectors, seams, pairing, end conditions),
  returning a `LoftedPart` with its `LoftReport`; its sections kept exactly, proved not to fold.
- **Tapers:** a tapered `Extrude` has its sides ruled exactly and is shelled exactly; rounded corners
  (`ExtrudeOptions.TaperCorners = TaperCorners.Rounded`); `ExtrudeOptions.TaperDeviationLimit` for lofted sides.
- **Meshes as solids:** an STL's faces take part in `Subtract`, `Add`, `Common`, `Split`, the measures and `Distance`
  as the solid they bound; `Operations.MeshToSolid` and `MakeMeshSolids` keep it.
- **More:** `CheckedBounds()`; `ModelShape.Measure(Dimension?)`; `Operations.Hollow`; `Part.FilletSizeLimit` and
  `ChamferSizeLimit`; `ImportOptions`; `ModelShape.FileUnits`; `edge.MeetsSmoothly(other)`;
  `WarningScope.Diagnostics`; `Shell.SweepMulti`; `Selector.Step`s for every selection that takes plain values
  (`NotOfGeomType`, `OfConvexity`, `Between`, `OrderByDistanceTo`, `GroupByConvexity` and others).
- **Failures with their numbers and shapes:** `fillet.too-large` carries the most that fits as its `limit`;
  `modeling.fillet-failed` names the edges at fault; `offset.faces-meet` names the two faces and the most that fits.
  New codes include `modeling.taper-changes-shape`, `taper-not-offset`, `taper-inexact`, `taper-approximate`,
  `taper-corner-unmet`, `hole-failed`, `hole-changed-solids`, `loop-not-closed`, `not-planar`, `not-split`,
  `nothing-projected`, `box-not-known`, `box-not-finite`, `classification-unknown`, `selector-not-applicable`,
  `not-measurable`, `foreign-selection`, `made-by-unknown`, `not-in-history`, `derivation-unrecorded` and
  `derivation-ambiguous`.
- **For hosts:** set `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>` in your program
  until .NET fixes its JIT (the kernel's decision 2844).

### Fixed: wrong results that are now right or fail

Each of these was a success with no diagnostic.

- A tapered `Extrude` past where its outline changes shape gave a solid crossing itself (a 20 × 10 profile, 149.56);
  its lofted sides could be off their taper.
- `Operations.Thicken` of a pointed cone's side outward gave a volume of 3.7e102; `Offset` of a box with a hole,
  shrunk past the hole, kept no hole; a rounded taper offset whole was 0.4% too big; an offset of a part with a
  drill-pointed hole was wrong at the cone's tip.
- A loft that folds back on itself came back valid with a third of its volume, and a ring of sections matched
  mirror-wise with a fifth; a sweep folding through its own axis was valid; a multi-section sweep along a spline missed
  its middle sections.
- `Operations.FullRound` rounded with a circle only near the touching one (109% off at 89.5°).
- `Fillet` past a convex arc in a face beside its edges was up to 1,363 mm³ low, and `MaxFillet` overstated it;
  corners shallower than 0.1 rad were left sharp; `Face.Chamfer2D` and `Wire.Chamfer2D` longer than their edge kept
  the wrong shape; a 2D fillet or chamfer of another copy's vertices left the corners as they were.
- `ExportStep` and `Export3mf` in inches wrote the millimeters labeled as inches, a part 25.4 times too large.
- `ImportStl` read text with a bad vertex line as the triangles before it; exported meshes of a placed part were open
  along its edges.
- `Edges()`, `Faces()` and the other listings lost a sub-shape about once in 2³¹ pairs (an imported plate listed 18 of
  19 edges); `ConnectedEdges(…, ContinuityLevel.C1)` missed smooth edges that both end at a vertex.
- `IsInside` was true for a point in a cut thread's groove; `Subtract` and `Common` of spheres crossing near their
  poles cut to nothing or gave the whole first sphere; a cut of a thread with its core could keep a column of
  material.
- `Distance`, `DistanceTo` and `ClosestPoints` near spline faces (0.12 for touching), and `Volume`, `Area` and lengths
  on splines with short spans or extreme weights (up to 79% off).
- `Bounds()` fell short of faces past their spline's knots, across a seam or with edges it can't read.
- `Edge.Trim` of a piece of a circle shorter than 1e-9 of its parameter gave the whole circle; `Edge.TrimToLength`
  past the end ran on or stopped short; `Wire.Trim` dropped a short piece of a long edge.
- `Wire.Stitch` left out an edge of the other wire that didn't meet the wire so far; `ImportStep` of STEP data that
  gave no shape returned an empty `Assembly` as a success.
- `Faces(Select.Last)` asked from several threads at once could throw `NullReferenceException`.

### Breaking changes

These no longer compile or link; each says what to do instead.

- `Faces(Select)`, `Edges(Select)`, `Vertices(Select)`, `Wires(Select)`, `Shells(Select)` and `Solids(Select)` return
  a `Result<ShapeList<T>>`, failing with `modeling.no-history` on an object with no record; `Select.All` is gone and
  `default(Select)` throws. Add `.Value` where the object has a record, or read `Error`; call `Faces()` for all.
- The importers take an `ImportOptions? options` and the token last, and all return `Result<ModelShape>`:
  `ImportBrep` gives a `Part`, `Sketch` or `Curve`, and `ImportStl` a `Sketch` of one face. Pass
  `new ImportOptions { Limits = …, Name = … }`; take `read.Value.Shape`, or an STL's face as
  `read.Value.SingleFace()`.
- `ImportLimits`' constructor gains `MaxExpandedShapes`, `MaxPlacementItems`, `MaxWalkSteps` and `MaxSubShapes`, with
  defaults: recompile, and add them to a deconstruction.
- `Operations.MakeFace`, `MakeHull`, `FullRound`, `Section` and `Trace` return `Result<Sketch>`; `Split` and `Project`
  return results; `Operations.BoundingBox` returns `Result<ModelShape>`; `MaxFillet` and `MaxChamfer` return
  `Result<double>`; `Selector.Apply` returns `Result<ShapeList<Shape>>`. Read the result, or `.Value` where it can't
  fail.
- The forms of `Fillet`, `Chamfer` and `Draft` without a target are gone, and the target is an `IShape`: pass the part
  first, `Fillet(part, part.Edges()…, r)`.
- `Extrude`, `Revolve` and `Thicken` take an `IShape`, `Loft` an `IEnumerable<IShape>`, and `Add`, `Subtract` and
  `Common` of a `Part`, `Sketch` or `Curve` `params IEnumerable<IShape>`, with operators of their own. One object or
  shape needs no change; pass an `IEnumerable<Shape>` to the generic `Add<T>` or `Loft<T>`.
- `Offset3D` is gone: `Operations.Offset(part, t, new OffsetOptions { Openings = [..faces] })`, or `Operations.Hollow`.
- `SkipClean` is gone: set `Clean = false` in the operation's options.
- `ModelingDiagnostics.TryGetInvalid(Exception, out Shape)` is gone:
  `catch (ModelingException e) when (e.TryGetInvalid(out var invalid))`.
- Queries with no answer are null where they threw: an edge's or wire's `Radius` (`double?`), `Center(CenterOf)`
  (`Point3D?`), `Edge.ArcCenter` (`Point3D?`), `ConvexityOf(edge)` (`Convexity?`) and a curve's `Normal()`
  (`Vector3D?`); a cylindrical face's `Length` and `Width` are null. Test for null.
- `StlExportOptions`, `ThreeMfExportOptions` and `GltfExportOptions` lose `LinearDeflection` and `AngularDeflection`
  (relative to each edge) for `Tolerance` in millimeters and `Angle` in radians (0.01 mm and 0.1 by default): write
  `new StlExportOptions { Tolerance = 0.02 }`, or multiply a relative figure by the part's size.
- `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole` and its kin) take a depth, which they always needed:
  for a hole through a part, call `CutHole(part, [location], radius)` with no depth.
- `Selector.ParallelTo` gains `Tolerance`, and `GroupByAxis` and `GroupByKey` `Digits` (optional); `Solid.ExtrudeTaper`
  gains optional `deviationLimit`, `corners` and `roundedAt`: recompile.
- `Location.Pow` throws `ArgumentException` for a power the location can't hold, where it wrapped to a wrong one.

These compile but behave differently; each says what to do.

- **Warnings:** a warning an operation's result carries no longer reaches the `Warnings.Capture()` scopes: read it from
  the result. `Operations.Extrude` carries its steps' warnings on its result.
- **Failures in place of .NET's exceptions:** many throws are now failed results or `ModelingException`s with codes
  (`modeling.not-planar`, `face-failed`, `extrude-failed`, `limit-not-reached`, `path-not-joined`, `draft-failed`,
  `fillet-failed`, `foreign-selection`, `not-measurable`, `selector-not-applicable`, and the kernel's
  `construction.loft-sections-differ`). Catch `ModelingException`, or read the result.
- **Undecided points:** `IsInside` throws `ModelingException` with `modeling.classification-unknown` where the kernel
  can't decide, and the hole operations fail with it. Catch it where a point may lie on a curved face.
- **Lofts and sweeps:** `Solid.MakeLoft`, `Shell.MakeLoft` and `Operations.Loft` fail `construction.loft-folds` where
  the loft folds or its sections are matched mirror-wise, `modeling.not-planar` for a warped end section and
  `result.invalid` for an invalid loft; sweeps fail `construction.sweep-folds`; `Solid.SweepMulti` with
  `makeSolid: false` throws: call `Shell.SweepMulti`. Multi-section sweeps along splines change shape, passing through
  their sections, and warn `modeling.sweep-warning` where they still miss one.
- **Tapers:** a tapered `Extrude` fails `modeling.taper-changes-shape` (with the length that builds as its `bound`),
  `taper-not-offset`, `taper-inexact` or `taper-corner-unmet` where it gave a wrong solid or threw
  `InvalidOperationException`, and builds lofted sides within `TaperDeviationLimit` with `modeling.taper-approximate`.
  Read the codes in place of catching.
- **Fillets and chamfers:** a fillet past a convex arc fails, and `MaxFillet` is smaller; an edge a fillet or chamfer
  would leave as it is fails, naming it; `Wire.Fillet2D` at an open wire's end fails `modeling.fillet-failed`, where it
  threw `ArgumentException`. `FullRound` rounds exactly or fails `modeling.no-solution`; its geometry moves by the old
  error.
- **Offsets and shells:** results that were wrong fail with the kernel's `offset.face-left-out`, `offset.faces-meet`,
  `offset.cone-apex` or `offset.mitre-not-straight` (a mitred `Kind.Intersection` offset of a curved face: use
  `Kind.Arc`), or `modeling.offset-failed` from the shell check; a pointed part that isn't round at its point is
  refused: make the thick part as one part less another, or round the point. `Offset2D` warns `offset.approximate`.
- **Meshes:** `meshing.deflection-exceeded` comes on faces of any kind; `Triangulate()` of a part none of whose faces
  meshes throws `ModelingException` (`meshing.failed`), and the exports refuse it. An STL's `Volume` is the volume its
  triangles enclose (it was 0), and throws `ModelingException` (`mesh.open`) where they enclose none; an STL's sketch
  refuses its own algebra: use `Operations.MeshToSolid`.
- **Files:** `ExportStep` and `Export3mf` in another unit convert the lengths. `ImportStep` refuses a model of more
  than 1,000,000 nodes (raise `ImportLimits.MaxNodes`), skips damaged colors and names with `exchange.entity-skipped`,
  and warns of missing or mixed units. `ImportStl` refuses malformed text and coordinates that aren't finite or lie past
  1e9 mm. `ImportBrep` refuses data past its new limits or with placements that aren't rigid. `ImportGltf` gives a face
  of triangles for each part.
- **Empty STEP imports:** `Importers.ImportStep` and `ImportStepAsync` fail with `exchange.nothing-done` where the data
  gives no shape, saying why, where they returned an empty `Assembly`. Handle it as any failed import.
- **Wires:** `Wire.Stitch` throws `ModelingException` with `construction.disconnected-wire`, naming the edge, where it
  built a wire missing an edge. Use `Wire.Make(edges)`, which takes the edges in any order.
- **Boxes:** `Bounds()` gives a box measured from a mesh where a face's box falls back, with
  `measurement.box-measured` (or `measurement.box-fallback` where it can't be measured); its first read can take time
  and be cancelled. `Operations.BoundingBox` fails `modeling.box-not-known` or `modeling.box-not-finite` where it
  built a box of no known size.
- **Distances:** a point or shape within 0.001 inside a solid is 0 away.
- **History:** a pattern's copies are the pattern's; a copy is derived from what it copies placed again; a shell's
  walls are its own; `ToSplines` drops the record; `Loft` and 2D `Fillet` and `Chamfer` keep records, and `MakeFace`
  and `MakeRegions` a lineage, so `Select.New` and `FacesMadeBy` answer differently there.
- **Smaller ones:** `Edge.Trim` refuses a piece of a periodic curve shorter than 1e-9 of its parameter
  (`construction.piece-too-short`); `Edge.TrimToLength` past the end fails `measurement.length-past-end`; `Split` that
  doesn't divide warns or fails `modeling.not-split`; `Project` fails `modeling.nothing-projected` where nothing
  projects; `Hollow` of a part holding loose faces or curves fails `modeling.mixed-dimensions`; Booleans of spheres
  crossing near their poles have new seams, so a selector counting circles there may see more.

### Performance

- **Quicker or leaner:** a part's history keeps 64% to 70% less (57% to 61% with every step's result held), with the
  same answers; a ruled taper allocates 11% less than its loft did; a `Subtract` of a polyhedral solid of 100,000 faces
  takes about 22 s, where it took 345 s (the kernel's classifier and check).
- **Slower, for right answers:** a taper's checks 17% to 38% more bytes (lofted ones 41%); a taper's exact shell 1.6 to
  11 times the bytes of the kernel's; the shell check (a box 4.8 to 7.4 MB, a filleted box 17 to 44 MB); `Solid.MakeLoft`
  1.1 to 1.75 times; `ControlledLoft` a third to 1.5 times `Loft`'s bytes; meshing 5% to 10%; the first `Bounds()` of a
  shape whose box falls back (0.13 to 0.26 s for a thickened cone's tip).
- **Slower than 0.9.0 on whole models, with the same results:** `Hollow`, and `Offset` with `Openings`, check every shell
  against its input, and the check re-measures planar faces' edge gaps each time: Bento's bottle example recalculates in
  261 ms, where it took 68 (3.8 times). Fixes that keep every result the same are planned for 0.11.0. A part made of many
  Booleans with several tools each takes 25% to 40% longer (the shaft gauge 40%, the enclosure 25%), and small parts
  allocate 10% to 30% more, from history recorded through the chain.

### In detail

- **`CheckedBounds()`: a shape's box as far as it is known** (the kernel's decision 2679). On every shape and object, the
  `Bounds()` twin, tight by default: a `ShapeBox` whose `Kind` is `Known`, `Enclosure` (a finite box that holds the shape
  but may be larger) or `Unknown` (no finite box is known to hold it: a damaged face, a spline continued through a zero
  of its weight, a face on a whole plane), with the reason. Its `Box` throws `measurement.box-unknown` where it isn't
  known: an unknown box is never a figure. It is worked out once for the shape's geometry at its placement and kept, and
  raises nothing into `Warnings`, so a cached box's warning can't land on whichever reader asked first; the reason is in
  the value. `Bounds()` gives the same figures as before and raises the kernel's `measurement.box-fallback` each time it
  is asked, now from the box kept, so asking it again costs nothing.
- **`MeshTolerances.For` and `Triangulate()` with no tolerances cope with a box that isn't known** (the kernel's decision
  2680; Swarf's request 66). Where the box is known the tolerance is today's to the bit. Where it is only an enclosure it
  is 0.1% of that, and where no finite box is known 0.1% of the extent of the shape's edges (each by its tight box; an
  edge with no finite box is left out, and counted), each raising the kernel's `meshing.deflection-estimated` saying the
  figure and why; where no edge has a finite box either, `MeshTolerances.For` throws `meshing.deflection-unknown`: give
  tolerances. They took 0.1% of the whole space before (3.46e97 for Swarf's damaged bowl, six triangles), without a
  word. **Meshes that move:** only those of a shape whose box isn't known.
- **Breaking: `Triangulate()` and `MeshTolerances.For` no longer raise `measurement.box-fallback`** where the shape's
  box is only an enclosure or isn't known: they read the box through `CheckedBounds()`, which raises nothing. They raise
  `meshing.deflection-estimated` instead, whose text ends with the box's reason and whose value `faces` is the reason's
  count of faces fallen back. **What a caller does:** one that looked for `measurement.box-fallback` in `Warnings` after
  `Triangulate()` looks for `meshing.deflection-estimated`, or asks `CheckedBounds()`. `Bounds()` still raises it.
- **3MF and glTF exports write a part whose box isn't known when its mesh fits, and say so** (the kernel's decision
  2682); they refused it as reaching infinity. The result carries the box's reason (`measurement.box-fallback`), and,
  as STL's does, `meshing.faces-not-meshed` where the mesher reports a face of a part (any part) it couldn't mesh, which
  3MF and glTF never said (a face it left without triangles without reporting it is said since the kernel's decision
  2742).
- **`BoundingBox()` holds a face whose range reaches past its spline surface's knots** (kernel decisions 2683 to
  2685). Faces read from files often have pcurves a rounding or 1e-8 past their B-spline surface's knots; their loose
  and optimal boxes, and so a whole part's, could fall short of the face there (the loose box by 0.063 on a NASA CRM-HL
  fuselage face). They now hold it; a face inside its surface's knots is bounded as before, to rounding.
- **`ImportBrep` bounds the sub-shapes a BREP file's table lists** (the kernel's decision 2687). **New:
  `ImportLimits.MaxSubShapes`**, 10,000,000 by default: every shape each entry of the table lists as part of it, in
  every entry, counted as the table is read, before each is built; past it, `exchange.limit-exceeded` naming
  `ImportLimits.MaxSubShapes`. A shell naming one face 20,000,000 times, a few hundred kilobytes zipped, held 4 GB.
  Cancel is heard within one entry of the table. A root placed with a scale is read with the kernel's warning
  `exchange.root-scaled`, giving the `scale` (decision 2691), and nothing is written to the console (decision 2690).
  **Breaking:** `ImportLimits`' constructor gains a parameter, `MaxSubShapes`, with its default: source that calls it
  compiles unchanged, and a program built against the old constructor is built again (binary); a deconstruction of
  `ImportLimits` gains it too (source). BREP data listing more than 10,000,000 sub-shapes, which was read, is refused.
- **`ImportBrep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 2693 to
  2699, Swarf's request 70). It passed neither its limits (but the bytes) nor its token to the kernel's read, which
  ignored Cancel; it passes both now. **New: `ImportLimits.MaxPlacementItems`**, 2,000,000 by default, the items a BREP
  file's table of placements makes, and **`ImportLimits.MaxWalkSteps`**, 200,000,000, the steps of the read's walks
  where the file lists shapes, curves or faces many times over; `ImportLimits.MaxExpandedShapes` now also bounds the
  copy of a BREP shape whose root placement has a scale. Past any of them, `exchange.limit-exceeded`, naming the limit
  as `ImportLimits` has it. A BREP placement that isn't rigid (a shear, a scale that differs along its axes) is refused
  with `exchange.malformed` rather than squared up, as is one holding an item to a power past the 2,147,483,647 an
  item holds (each item is counted by its power's bits, so any power an item holds is read), and a root scaled past what
  the geometry holds is a failure, not an exception. **Breaking:** `ImportLimits`' constructor gains two
  parameters, `MaxPlacementItems` and `MaxWalkSteps`, with their defaults: source that calls it compiles unchanged, and
  a program built against the old constructor is built again (binary); a deconstruction of `ImportLimits` gains the two
  too (source). BREP data past the new limits, or holding a placement that isn't rigid, which was read, is refused.
  **Breaking:** `Location.Pow` refuses a power whose location can't be held, rather than wrap it to a wrong location:
  where an item of the location would be raised past the 2,147,483,647 either way that it holds
  (`loc.Pow(65536).Pow(65536)` gave the identity), or the exponent is `int.MinValue` on any location but the identity
  (which threw `OverflowException`, or overflowed the stack), it throws `ArgumentException` holding the kernel's
  overflow (`Diagnostic.IsKernelFailure` is true of it). A caller keeps the composed power within that range, or builds
  the location it wants directly rather than by so large a power, and catches `ArgumentException` where the power comes
  from data.
- **Replacing offset curves with B-splines fails with the kernel's `geometry.conversion-inexact`** where the
  approximation can't reach the tolerance, rather than a plain `InvalidOperationException` (`Offset2D` with `asBSpline`,
  the 2D offset operations, a taper's loft).
- **Exported meshes are closed wherever a part is placed** (the kernel's decision 2704, Swarf's request 47): a Join of
  parts moved before it, then turned, exported to STL, 3MF and glTF open along the edges where its faces' placements
  met. Every part is meshed as drawn and placed last, its faces sharing their edges' points.
- **The mesh exports' tolerance is a distance in millimetres** (the kernel's decision 2705, Swarf's request 16).
  **Breaking:** `StlExportOptions`, `ThreeMfExportOptions` and `GltfExportOptions` lose `LinearDeflection` and
  `AngularDeflection`, which were relative to each edge's size as build123d's, for `Tolerance`, the most a facet may
  stand off the surface in millimetres, and `Angle`, in radians; the defaults are 0.01 mm and 0.1 rad, where they were
  0.001 of each edge and 0.1. A caller writes `new StlExportOptions { Tolerance = 0.02 }`; one that passed a relative
  number multiplies it by the part's size, or keeps the default. Each takes a `Producer`, "Kerf.Modeling" by default,
  null for none, written as the file's mark (decision 2706): printable ASCII of at most 80 characters (an STL's not
  beginning "solid"), refused with `ArgumentException` as it is set. `ExportStl` of an assembly writes each part placed.
- **`ExportStep` and `Export3mf` in another unit write it** (the kernel's decision 2707, Swarf's request 40).
  **Breaking:** `StepExportOptions.Unit` and `ThreeMfExportOptions.Unit` are the unit the file is written in, the
  model's millimetres converted (a 10 mm box in inches holds 0.3937); they wrote the millimetres labelled as inches, a
  part 25.4 times too large. A caller who relied on the label moves nothing: the file is now what it says. An imported
  STEP file declaring no unit, or several, warns (`exchange.unit-missing`, `exchange.units-mixed`).
- **`ImportStl` reads a binary STL by its length, and refuses a corner that isn't finite** (the kernel's decision 2708,
  Swarf's request 39): `exchange.not-finite`, where a NaN was read, and `exchange.out-of-range` past 1e9 mm, where it
  threw. A STEP file whose parts declare no unit, or several, warns, naming them.
- **Fixed: a pointed cone's side thickened outwards was a success reaching the whole space** (kernel decision 2709;
  Swarf's request 68). `Operations.Thicken` of the side of `Solid.MakeCone(10, 0, 20)` by 2 gave a part with a volume of
  3.7e102 and a box of ±1e100, with nothing said. It now gives the thick cone with its sharp tip, 1671.27663, as it does
  with the tip down, for a cone made by turning a line, and for a cone's shell. A thickening the kernel finds reaching
  too far fails, with `result.invalid`, or across a cone's apex with the kernel's `offset.cone-apex`, saying where the
  apex is. **What a caller does:** nothing.
- **`Operations.ControlledLoft`: a loft whose sections' points are joined as asked and whose ends leave as asked**
  (kernel decisions 2711 to 2717), beside `Loft`, which stays the default. `LoftOptions` takes `Connectors`
  (`LoftConnector(section, from, to)`, each end a `SectionPoint.Vertex(i)` or `SectionPoint.Near(point)`), `Seams`,
  `Pairing` (`LoftPairing.ArcLength` or `Parameter`), `Closed`, and `Start` and `End` (`LoftEnd.Free`,
  `LoftEnd.Normal(weight)`, `LoftEnd.Tangent(faces, weight)`, G1). It returns `Result<LoftedPart>`: the part and a
  `LoftReport` of the seams and connectors joined (chosen or given), each pair's twist, how far the pairing strays from
  the rule within a face, and how each end was met.
  - The sections are kept exactly: lines, arcs of circles and ellipses and B-splines are each face's curves as they are,
    so the loft's end edges are the sections' (within 1e-11 mm on the cases tested), and the faces share their edges as
    built, with no sewing. Connectors land exactly; today's loft missed the same connectors by up to 20 mm.
  - Normal ends are exact (within 1e-14°); tangent ends follow their faces within 1e-7 rad (the handle on two cone bosses
    within 2.2e-13°, where `Loft` arrives 15° off), along the line both faces share at a section's corner.
  - It proves from its surfaces' poles that it doesn't fold, pinch or run into itself, and fails with
    `construction.loft-folds` where it does, or `modeling.loft-not-proved` where it can't tell (a twist within about a
    degree of half a turn); where end weights carry it too far, the values `largest-start-weight` and
    `largest-end-weight` give the largest that build, each end's with the other as asked.
  - Within a face the sections' exact curves are paired by their own parameters; where that strays more than a
    thousandth of the face from equal arc length (ellipses, B-splines) it warns with `modeling.loft-pairing-approximate`,
    and the report's `PairingDeparture` gives the figure (two 12 × 4 ellipses a quarter turn apart: 28.7%).
  - New codes: `modeling.loft-connectors-cross`, `loft-no-such-vertex`, `loft-no-such-section`, `loft-point-off-section`,
    `loft-ring-twisted`, `loft-section-side-on`, `loft-face-off-section`, `loft-face-in-section`, `loft-inexact`, `loft-not-proved` and the warning `loft-pairing-approximate`, each
    with values; and `modeling.not-planar`, `modeling.loop-not-closed` where they apply.
  - Its record says which section edges generated each face, which vertices each edge along the loft, and what the end
    sections became, so `Select.New` and "made by" answer for it.
  - It allocates between a third of and 1.5 times what `Loft` does on the same sections.
  - Not yet: conditions on middle sections, G2 ends, open sections, vertices as sections, faces with holes.
- **A behaviour change: every kind of copy answers "derived from" alike, as what it copies placed again** (the owner's
  image rule, 28 November 2026; decision 2759). A move or transformation (`Pos * a`, `Moved`, `Located`,
  `part.Mirror(plane)`, `part.Scale`, `Rotate(…, transform: true)`), `Ops.Mirror` and a pattern (`locations * part`)
  now follow one rule. `Ops.Scale` doesn't: it keeps no record, so every answer about what it made is loud
  (`modeling.made-by-unknown`, `modeling.derivation-unrecorded`), as before. Asked of an earlier object, a copy stands for its original: a round on a copy's edge is derived from
  the original's edge, in one generation, and `ParentsOf` gives the original's edge. Asked of an object that holds the
  copy (a join of a box and its copy), the copy's sub-shapes are its own: a round on the copy's edge is the copy's edge's,
  not the original's. What changes for a pattern's and `Ops.Mirror`'s copies, which were derived from what they copy:
  `FacesDerivedFrom`, `EdgesDerivedFrom` and `VerticesDerivedFrom` asked of the source no longer find the copies' own
  faces, edges and vertices, and `ParentsOf` gives none for them; asked of a join holding the source and its copy, a
  round on the copy is no longer the source edge's; `ParentsOf` of a round on a copy, asked of the source, gives the
  source's edge, where it gave none; a copy of an extrusion's side is derived from the sketch's edge directly, not from
  the extrusion's side. A caller who found copies by "derived from" finds them by who made them:
  `FacesMadeBy(source, MadeByIncluding.Copies)`, unchanged. Where copies are joined over each other, so that one
  sub-shape is the image of several originals, the answer names them all, or is `modeling.derivation-ambiguous` where
  which came with which isn't kept. No public signature changes; a copy now keeps nothing on its step.
- **`Distance`, `DistanceTo` and `ClosestPoints` between shapes are right where a spline face is near another shape**
  (kernel decisions 2719 to 2734): a ball touching a revolved spline was 0.12 apart, a gap of 0.05 0.17. A distance the
  kernel can't prove to a thousandth raises `measurement.distance-unproven`.
  Analytic fits OCCT sampled are right too: a ball in a toroidal race was 0.010 for 0.050, a pin on a torus and nearly
  parallel cylinders read touches of 2.4e-5. A distance is proved to the deflection or a thousandth of it, whichever is
  more: compare clearances with that (the kernel's `DistanceResult.Allowance`).
- **`DistanceTo` from a point on an edge by its end is 0** (kernel decision 2733): it gave the vertex's distance, up to
  1e-7. A point past an edge's end is its distance from the end, within the vertex's tolerance too.
- **`Distance`, `DistanceTo`, `ClosestPoints`, `DistanceToWithClosestPoints` and `Distances` give a point's nearest on a
  face whose extrema OCCT samples** (kernel decisions 2735 to 2739): the reviewer's rational B-spline revolved about
  the axis it touches said 2.1429 to the face for a point 0.00046 from it. Where the kernel can't prove a distance the
  least, they raise its warning `measurement.distance-unproven` (`Warnings`), with the least it may be as `lower`.
- **Breaking (behaviour): `Triangulate()` of a part none of whose faces meshes throws** (the kernel's decision 2742),
  `ModelingException` with `meshing.failed`, where it returned an empty mesh without a word (the revolved offset of a
  cusp). A face that meshes to no triangles, or to triangles of no area though it is wider than the deflection (absolute
  or relative), beside others is said, `meshing.faces-not-meshed` raised into `Warnings`, naming it; `ExportStl`,
  `Export3mf` and `ExportGltf` say it too, and refuse a part none of whose faces meshes with `meshing.failed`.
  **What a caller does:** catch the exception where it triangulates parts that may be damaged, or give tolerances
  that mesh the face. **Meshes that move:** none.
- **An export of a part with no faces says nothing of it is written** (the kernel's decision 2743):
  `exchange.part-not-written` on `ExportStl`, `Export3mf` and `ExportGltf` of a wire or an edge.
- **Breaking: `Operations.FullRound` rounds with the circle that touches the edge and both its neighbours, exactly, or
  fails** (kernel decision 2749). It found the circle from a Voronoi diagram of points sampled on the edges, as
  build123d does, so the circle was only near the touching one and nothing said so: 9e-6 of the radius on the buffer
  stand's trapezoid (2.5 × 4, sides at 84 degrees), 5.7e-4 on a trapezoid ten times as high as it is wide at 88 degrees,
  and 109% on one fifty times as high at 89.5 degrees, an arc that touched nothing in a face that was valid. Now the
  circle comes in closed form for lines and circular arcs (for three lines, the incentre or an excentre of the triangle
  they make), and by Newton's method from the Voronoi estimate for other curves, and is checked against the edges before
  it is used. Where no circle touches all three within their extents from inside the face (a neighbour too short,
  neighbours opening away from a short edge, a reflex corner, another edge in the arc's way), the round fails with
  `modeling.no-solution` saying why, carrying the edge to blame. **What a caller sees:** every full round's geometry
  changes by the old error: on the buffer stand the volume falls by 3.2e-6 of it; a 34 × 10 rectangle's end rounded has
  the area 290 + 12.5π, where it was 5.7e-4 more, and hollowed 290 − 12.5π, where it was 0.63 more; the buffer stand has
  26 faces and 64 edges, where it had 28 and 72. `voronoiPointCount` only seeds Newton's method for curves that aren't
  lines or arcs; the circle doesn't depend on it. The public API is unchanged.
  A neighbour touched within the modelling tolerance of its far end is replaced by the arc whole; a curve's end the
  circle passes through at an angle isn't touched; a hole the round would cut away is refused; the face made is checked
  (valid, within the original, outside the circle when hollowed) and no kernel exception escapes the result; the
  parent's other faces are kept.
  A hollow that clears the face's far side by more than the tolerance is made at any size; a curved neighbour's touch is
  found as the foot of the normal on its curve and measured off the edge as a line's is; a round
  on a hole's wire refuses a hole it would cut away; an edge at a corner another face shares is rounded, and one two
  faces share is refused.
  Where the circle touches a neighbour is decided by the one modelling tolerance as a distance, for lines and curves
  alike: further than that from the far end, the neighbour is cut back, or, where the piece left spans less of its
  curve's parameter than the kernel resolves, the round is refused saying the piece is too short; the face made is
  checked for the arc touching every neighbour it meets, dropped ones included.
- Tests only: a bolt in its tapped hole built as Swarf builds them (`ThreadFit`), with a reference least distance worked
  out from the thread form alone, and `ThreadFitDistanceTests`, which prove its distance to the model's tolerance (kernel
  decision 2750): four fits always, 54 with `KERF_THREAD_SWEEP=1`.
- **A part's history costs about a third of what it did** (K7c; decision 2756). Who made each face, edge and vertex
  (what `FacesMadeBy`, `EdgesMadeBy`, `VerticesMadeBy` and `Trace` read) is now kept as one shared credit for every
  sub-shape credited alike, and where a sub-shape came from is held without keeping the geometry of every face the steps
  since rebuilt. On long chains of holes, fillets, Booleans, patterns, shells and tapers, what the final part keeps for
  this falls by 64% to 70%, and with every step's result held, by 57% to 61%. Every answer is the same, compared answer
  by answer before and after; time is unchanged.
- **`Trace` finds what a step made in that step's object after `part.Mirror(plane)`, `Scale`, `Rotate(…, transform: true)`
  or `Clean()`** (decision 2757). It answered none there, though `FacesMadeBy` said the object made those faces; asked of
  the object before the transformation, it still finds them as they were.
- **A behaviour change: a shell's walls offset from the walls it keeps are its own** (the owner's rule B; decision
  2758). A face, edge or vertex made from one of its own kind belongs to the step that made it wherever the one it was
  made from is still in the result, and stands for it, keeping its maker, where that is gone. So `FacesMadeBy(shell)` on
  a box shelled inwards with its top open gives the 5 inner walls and floor, where it gave none, matching `Select.Last`;
  the box keeps its 6 faces (the walls kept and the rim), 11 with `MadeByIncluding.Generated`; and the inner edges and
  corners are the shell's. Outwards, the shell makes its outer walls, the rounds between them, and the rim round each
  opening, which lies beside the opening and is derived from it (the owner's exception to rule B for outward shells),
  so `Select.New` counts the rim too. A solid's `Offset` is unchanged.
- **What each new face, edge and vertex was derived from: `FacesDerivedFrom`, `EdgesDerivedFrom`,
  `VerticesDerivedFrom` and `ParentsOf`** (the owner's K-26; decision 2759). New public API on every object
  (`ModelShape`), and the new `DerivationKind` (`OfItsKind`, `OfAnotherKind`, `Intersection`, `Between`). Each new sub-shape keeps,
  as keys holding no geometry, the sub-shapes its operation made it from, so `part.FacesDerivedFrom([arc], sketch)`
  finds the face an extrusion made from a sketch's arc through any number of later steps, and still finds it after the
  sketch is edited and the part rebuilt. A sub-shape a later step keeps or trims is the same sub-shape, not one derived
  from it. Where an operation didn't say what it made something from, the answer is the new failure
  `modeling.derivation-unrecorded` (`ModelingDiagnostics.DerivationUnrecorded`) carrying it, never a guess: a fillet's,
  chamfer's, offset's, shell's or draft's new vertices and the edges between two of its new faces, a 2D fillet's arcs.
  A moved copy's sub-shapes and the pieces of a split edge are sub-shapes of their own: asked of an object that holds the
  copy they are the copy's, and asked of one made before the copy they are the original's moved, as a pattern's copies
  are. An answer is
  given only where the history proves it; where a sub-shape asked about might be a parent but isn't proved to be (a piece
  of a face split after something was made from the whole, the same object given twice), the answer is the new failure
  `modeling.derivation-ambiguous` (`ModelingDiagnostics.DerivationAmbiguous`), never one of them chosen.
- **Breaking: `Extrude(Shape, …)`, `Revolve(Shape, …)` and `Thicken(Shape, …)` take an `IShape`, and
  `Loft(IEnumerable<Shape>, …)` takes an `IEnumerable<IShape>`** (decisions 2759 and 2762), so an object given brings
  its record and its result knows what each face came from; `Revolve` and `Sweep` of objects bring theirs too, and a loft
  through objects of different kinds (`Loft([rectangle, circle])`) brings each. A list of kernel shapes goes to the
  generic `Loft<T>`, unchanged; `Loft([])` is still refused. A caller passing an object or a kernel shape needs no change;
  a null object is now refused as `ArgumentNullException` naming the parameter (`toExtrude`, `toThicken`, `profile`),
  where the conversion to a shape named `model`.
  New: `ControlledLoft<T>(IEnumerable<T>, LoftOptions?)`, which brings the objects given.
- **A behaviour change: an extrusion, revolution, loft, sweep or thickening of an object is known to have been made
  through it**, so `FacesMadeBy(sketch)` asked of it answers none (it made everything), where it failed with
  `modeling.not-in-history`.
- **A behaviour change: `Loft` keeps a record** (decision 2762): `Faces(Select.New)` gives its sides, and `Edges(Select.New)`
  its edges along, where both gave everything; each side is derived from one edge of each section and each edge along from
  a corner of each, and its caps are its end faces. A loft of faces with holes, or one recovered, keeps the record from
  nothing it had.
- **A behaviour change: `MakeFace` and `MakeRegions` give their sketch a lineage** (decision 2762): `FacesMadeBy`,
  `EdgesMadeBy` and `VerticesMadeBy` answer for it (all of it is the step's own, derived from nothing) where they failed
  with `modeling.no-history`, and "derived from" can be asked about its edges of whatever is made from it.
  `Select.New` still fails, as they keep no record.
- **A fillet's, chamfer's, draft's, offset's and shell's new edges where a new face meets one it kept are derived from both
  faces** (decision 2760), `DerivationKind.Between`; edges between two new faces and their new vertices stay unrecorded.
- **A shell, `Thicken`, `Sweep` of a face and a tapered `Extrude` now keep a record, so `Faces(Select.New)`,
  `Select.Last` and "made by" answer through them** (Swarf's request 27(a), the rest; decision 2763). Each failed
  with `modeling.no-history`, and "made by" through a shell (`Offset` with `Openings`) with `modeling.made-by-unknown`,
  because the kernel kept what it was given as copies it named nowhere. Now a shell's new faces are its inner walls
  and floor, a thickening's or a sweep's or a taper's all but the face it started from (the far face and the walls),
  as an extrusion's always were; through a shell, a face is its maker's (the walls it keeps, and those offset from them,
  as for a solid's `Offset`). A record that doesn't say where every vertex, edge and face of what the operation keeps
  went is dropped rather than kept, so the answer is still `modeling.no-history` where that happens: a face thickened
  both ways, a taper made by the loft it falls back on, a multi-section sweep or a sweep of curves.
- **`Selector.Step` has a step for each selection that takes plain values** (API review row 28; decision 2764): new
  `NotOfGeomType`, `OfConvexity`, `NotOfConvexity`, `NotParallelTo`, `ParallelToPlane`, `NotParallelToPlane`, `Between`,
  `WithValue`, `WithoutValue`, `OrderByAxis`, `OrderByKey`, `OrderByDistanceTo` and `GroupByConvexity`, so a selection
  such as `Edges().Where(Convexity.Concave).Between(Axis.Z, 0, 5)` can be kept as a value and applied again. Each writes
  itself as the C# of its call. New public API.
- **Breaking (small): `Selector.ParallelTo` gains `Tolerance`, and `Selector.GroupByAxis` and `Selector.GroupByKey`
  `Digits`**, each an optional last parameter defaulting to the selection's own default, so `new
  Selector.ParallelTo(Axis.Z)` and its text are unchanged; a caller that deconstructs one gets the extra value. An axis
  other than `Axis.X`, `Y` or `Z` is now written as C# (`new Axis(new Point3D(…), new Vector3D(…))`), where it was
  written as the axis's description.
- **A shell open on two faces side by side names the pieces of the edge between them** (decision 2765). The box's
  edge between a shell's two adjacent openings is left in pieces under the walls that cross it; they are now the
  box's edge, modified, where the record called them new and the shell's. A record of a shell, `Thicken`, `Sweep` or
  tapered `Extrude` that leaves any piece of what the operation was given unnamed is dropped, so the answer is
  `modeling.no-history` rather than a wrong list.
- **A group step past the groups selects nothing, where its text run as C# throws** (decision 2765): the one
  difference between a `Selector.Step` and its text, now said in `Selector.Step`'s remarks and the guide.
- **What a step made, asked of an object made from it through any number of later steps: `FacesMadeBy`, `EdgesMadeBy`
  and `VerticesMadeBy`** (Swarf's request 27; decisions 2766 to 2771). New public API on every object
  (`ModelShape`), naming the step by the object it made, or several for a feature made by several operations:
  `rounded.FacesMadeBy([boss, joined])`. Each object now knows who made each of its faces, edges and vertices, worked
  out as its operation ran, so the answer needs none of the objects in between. The owner's rulings decide who made
  what: a face is credited to the step that made it, not to a Boolean that combined it; a join or an intersection makes
  only what it truly creates, whichever operand is which; a cut makes what its tool leaves (a pocket's walls and floor);
  an extrusion, revolution, loft, sweep or thickening makes all of its result; a mirror's or a pattern's copies are its
  own, each remembering what it copies. `MadeByIncluding` (flags) adds faces merged from two steps (`Shared`), faces a
  later step generated from what the step made (`Generated`, a fillet's rounds) and copies (`Copies`). A merged face
  left out is said, as the new warning `modeling.made-by-shared` (`ModelingDiagnostics.MadeByShared`) carrying it. An
  answer that can't be given is a failure, never an empty list: `modeling.no-history` where an object has no record,
  the new `modeling.made-by-unknown` (`MadeByUnknown`) where the way from the step passes an operation that recorded
  nothing or an object given as a kernel shape, carrying the sub-shapes that might be the step's, and the new
  `modeling.not-in-history` (`NotInHistory`) where the object isn't known to have been made through the step.
- **`ModelShape.Trace(subShape, maker)`: the sub-shape of an earlier object that a vertex, edge or face came from**
  (Swarf's requests 22 and 27). Through every step since, however the part has been moved or turned; tracing an edge's
  vertices says which end is which. A vertex, edge or face: a solid, shell, wire or compound throws
  `ArgumentException`. New public API.
- **`edge.MeetsSmoothly(other)`: whether two edges share an end and run on into each other without a corner, whichever
  way each runs** (Swarf's request 20; decision 2772). New public API. **A fix:** `ConnectedEdges(parent,
  ContinuityLevel.C1)` (and `C2`) graded continuity only of edges running one into the next, so two smooth edges that
  both ended at their vertex read as a corner and were quietly left out; it now finds them.
- **Breaking: `Faces(Select.New)`, `Edges(Select.Last)` and their kin return a `Result<ShapeList<T>>`, and an object
  with no record fails with `modeling.no-history`** (API review row 29, decided by the owner; decision 2770). It
  selected nothing and raised a warning into any open scope, so "unknown" read as "none". A caller adds `.Value` where
  the object is known to have a record (an object, a Boolean, an extrusion), or reads the result's `Error`.
  `Select.All` is gone: all of an object's faces are `Faces()`, with no argument. `Wires(Select)` on `ModelShape` and
  `Curve` follows suit.
- **Breaking: `Part.Add`, `Subtract` and `Common` (and `Sketch`'s and `Curve`'s) take `params IEnumerable<IShape>`,
  and `Part + Part`, `Part - Part` and `Part & Part` (and `Sketch`'s and `Curve`'s) have their own operators**
  (decision 2769). So an object given keeps who made its faces; a kernel shape still can be given, and brings no
  record. A caller passing a single object or shape needs no change; one passing an `IEnumerable<Shape>` to the
  `params` form calls the generic `Add<T>` instead, unchanged. A caller who wrote `part + (Shape)other` to reach the old
  operator gets the same shape, with what came from `other` unknown to `FacesMadeBy`.
- **Breaking, a behaviour change: `IEnumerable<Location> * part` (and `IEnumerable<Plane> * part`) make copies by one
  pattern step** (decision 2768): `FacesMadeBy` credits their faces to the pattern, each remembering what it copies,
  where they were the original's. The shapes are unchanged. `location * part` still moves it.
- **Breaking: `Fillet`, `Chamfer` and `Draft` take their explicit target as an `IShape`** (decision 2769), so a `Part`
  given keeps who made its faces whatever list of edges or faces is given with it. A caller passing a `Part` or a
  kernel shape needs no change.
- **`Part & IEnumerable<ModelShape>` (and Sketch's and Curve's), and `Curve & IEnumerable<Shape>`**: the forms `+` and
  `-` had. New public API.
- **Breaking: `default(Select)` throws `ArgumentOutOfRangeException`**, and **a behaviour change: `ToSplines` on an
  object drops its record** (decision 2770): it kept a record naming sub-shapes the new geometry doesn't have, so
  `Select.New` called everything new; it now fails with `modeling.no-history`, as for any new geometry.
- **A behaviour change: a sketch's or sheet's 2D `Fillet` and `Chamfer` record the face they edit** (decision 2774):
  `Select.New` on a filleted square gives its four arcs, where it gave all eight edges, and `FacesMadeBy` credits the
  trimmed sides and the face to the rectangle. An operation whose record doesn't account for all it was given is
  unknown to `FacesMadeBy`, never credited with the rest.
- **A tapered `Extrude` is right or fails with a code; it is never a valid solid of the wrong shape** (kernel decisions
  2785 to 2788; Swarf's requests 31 and 32). Past the length at which the profile's outline, moved in or out by the
  taper, changes shape (a side shrinks away, a slot closes, the outline splits or closes up), Kerf returned the sides
  carried straight on, a solid crossing itself, as valid: a 20 × 10 rectangle with its top corners cut off to leave a 2 mm
  top, tapered 45° over 2, gave 149.5634. A draft or loft that came out wrong was returned too: the upper half of a disc of
  radius 10 widening 60° over 5.5 held 2752.842 where its taper holds 2781.635, a Bézier arch closed by a line 20° over 4
  held 1421.579 where 1422.513 is right, and Liberation Sans's D at 1° over 1 was a thousandth out. Each now fails, saying
  why. A side split in two (two edges on one line to the tolerance, 10⁻⁶, as an imported drawing's
  nearly straight corners are) is drafted as one, the profile made again of the merged sides, where its shorter piece shrank away on its own:
  a 20 × 10 rectangle so split, 45° over 3, gave 359.57 and now 366. Other tapers the checks pass are unchanged, to the
  bit.
- **Breaking: a tapered `Extrude` fails with three new codes where it returned a wrong solid or threw** (decisions 2785
  to 2788). New: `ModelingDiagnostics.TaperChangesShape` (`modeling.taper-changes-shape`), carrying how far along the
  extrusion the outline first changes shape as its `bound` (`DiagnosticValue.Bound`), the profile as its shape;
  `ModelingDiagnostics.TaperNotOffset` (`modeling.taper-not-offset`), where the kernel can't offset the outline as far as
  the taper needs (as for Liberation Sans's A, whose counter's offset fails at every distance), the kernel's `modeling.offset-failed` after it;
  and `ModelingDiagnostics.TaperInexact` (`modeling.taper-inexact`), where the solid built doesn't hold the taper's volume,
  giving both, carrying the solid as its shape and as the result's invalid value (`TryGetInvalid`), to look at, not to
  build on. `Operations.Extrude` returns them as a failed `Result`; it threw `InvalidOperationException` ("could not be
  built. The taper may collapse the profile"), which it no longer does. `Solid.ExtrudeTaper` throws them as a
  `ModelingException`, where it threw a plain `InvalidOperationException` for the offset or loft failing, or returned the
  wrong solid. **What a caller does:** read the failed result's code in place of catching `InvalidOperationException`
  around a tapered `Extrude`; where it is `modeling.taper-changes-shape`, a taper shorter than its `bound` (at the same
  angle) may be built; at the bound itself, and past it, it fails; `modeling.taper-not-offset` and `modeling.taper-inexact` are Kerf's limits
  (free-form sides are lofted, and a loft is exact only where each point keeps to its offset), for which a straight
  extrusion builds. A caller that checked a taper's volume itself may lean on these checks: Kerf measures a lofted taper's
  sides against the taper's and says how far they stray (decision 2934), which a volume can't. A taper of lines and
  arcs is checked by arithmetic and its far end, with no offset and no volume (17% to 38% more bytes, the time within
  noise); a lofted one by the area of its far end's offset and its volume (an ellipse, 41%); see decision 2788.
- **A shape's sub-shapes are listed by identity, so none goes missing** (kernel decision 2790): `Edges()`, `Faces()`,
  `Vertices()`, `Wires()`, `Shells()`, `Solids()` and `Entities` listed each sub-shape once by its hash alone, and a
  TShape's hash is 31 bits drawn at random, so two different sub-shapes shared one about once in 2³¹ pairs and one of them
  was quietly left out: a different count from run to run (an imported plate once listed 18 of its 19 edges), and a
  selection, fillet or chamfer that missed an edge. They are now listed once each by `IsSame` (the same TShape at the same
  location), in the same order and with the same orientation as before; a compound of 150,000 edges lists all 150,000.
  Nothing a model is made of follows the hashes either: its faces, edges and vertices come out the same, in the same
  order, whatever hashes are drawn.
- **A mesh's warning says whether the mesh is off or only may be** (kernel decision 2791): `meshing.deflection-exceeded`,
  passed on by the exports, `Tessellate`, `Triangulate` and `TriangulateTree`, has the value `proven`, 1 where a point is
  proven further from the surface than the tolerance and 0 where only the bound couldn't confirm it within.
- **Breaking: a point or shape just inside a solid is no distance from it** (kernel decision 2792): `DistanceTo` and
  the kernel's `Distance` gave a vertex up to 0.001 inside a solid its distance to the boundary (up to 0.00099); it is 0
  now, and shapes overlapping by that little are inner. A distance whose vertex near a solid's boundary couldn't be
  classified raises `measurement.distance-unproven` to `Warnings`.
- **An approximation kept further off than its tolerance is said** (kernel decision 2793): the kernel's operations
  succeed with `geometry.conversion-inexact` (values `largest` and `tolerance`) where the engine keeps an approximation
  past its tolerance with no exact form, and Kerf.Modeling passes it on where it passes on the kernel's warnings. The
  kernel now proves an approximation's distance rather than sampling it (kernel decision 2797): `largest` is a bound
  the result may be off by, and where none can be proved (a projected curve) the warning says so and has no `largest`.
- **A distance in closed form is proved to the model's tolerance** (kernel decision 2795): the kernel's
  `DistanceResult.Allowance`, which `Distance` documents, is 2e-7 for a pin in a hole or two boxes, 1e-7 for a line over
  a plane, and keeps a thousandth of the value only where a search or an iteration proves only that (spline and
  free-form faces, most pairs with a cone, skew circles).
- **A box that falls back is measured from a fine mesh** (the kernel's decision 2798; the owner's ruling of 6 December
  2026). `CheckedBounds()` gives a `ShapeBox` of the new kind `Measured` where the box asked fell back and a fine mesh of
  the faces that fell back keeps to its deflection: a size to within its `Tolerance`, with the note
  `measurement.box-measured` as its `Reason`. Known boxes don't change.
- **Breaking (behaviour): `Bounds()` gives a measured box**, a size to within its tolerance, and raises
  `measurement.box-measured` each time it is asked, where it gave the enclosure or the whole space (±1e100) and raised
  `measurement.box-fallback`; it still does where the box can't be measured. **What a caller does:** one that looked for
  `measurement.box-fallback` after `Bounds()` looks for `measurement.box-measured` too, or asks `CheckedBounds()`.
- **Breaking (behaviour): `Operations.BoundingBox` builds a box only of a size** (the kernel's decision 2800): a known box,
  or a measured one, with `measurement.box-measured` on the result. It refuses a box that is only an enclosure with the
  new failure `modeling.box-not-known` (`ModelingDiagnostics.BoxNotKnown`) where it couldn't be measured: the mesh failed,
  missed its deflection, or couldn't be kept to a hundredth of the face's size (the owner's ruling: a box looser than that
  is no usable size to set a part on the bed or space a pattern by, so "size unknown" is said instead), where it built the enclosure, larger than the
  part by an amount nobody knows (the boxes review's offset across an apex: 2.7 by 2.4 by 2.7); a box not finite is
  refused as before (`modeling.box-not-finite`). **What a caller does:** handle the failure as `modeling.box-not-finite`
  is handled, or give the part a box of its own.
- **`Bounds()` and `CheckedBounds()` can take time, and be cancelled, where a box falls back:** the first read of such a
  shape meshes the faces that fell back (about 0.13 to 0.26 s for a thickened cone's tip; up to seconds for a face whose mesh
  is then refused), kept with the shape so later reads cost nothing; under an ambient cancellation they now throw
  `OperationCanceledException`, which a box read never did. A known box costs what it did.
- **`Operations.BoundingBox` of an object whose box is empty** (it has nothing to bound, as the corpus's
  `bug27063_emptyedge.brep`) throws `ArgumentException`, "… has nothing to bound: its box is empty", the documented misuse,
  where reading the empty box's corner threw `InvalidOperationException`. Each `measurement.box-measured` note on its result
  names its object (`Shapes`).
- `MeshTolerances.For` (and so `Triangulate()` with no tolerances) takes 0.1% of a measured box's diagonal, raising
  `meshing.deflection-estimated` saying it was measured, as it does for an enclosure.
- **An STL is cut, joined and measured as a solid is** (Swarf's request 38; the kernel's decisions 2802 to 2807). A
  shape of mesh-only faces (what `ImportStl` gives) takes part in `Cut`, `Fuse`, `Intersect` and the algebra's
  `Add`, `Subtract` and `Common` (and their operators) as the solid its triangles bound, made by the kernel's
  `TriangleMesh.ToSolid` with its flat triangles merged; one that bounds none fails the operation with the kernel's
  code (`mesh.open`, `mesh.non-manifold`, `mesh.non-orientable`, `mesh.degenerate`, `mesh.self-intersecting`,
  `mesh.limit-exceeded`), and triangles turned round to face out are warned of (`mesh.flipped`, `mesh.inside-out`) in
  the operation's `Result`. New: `Operations.MeshToSolid(IShape, MeshSolidOptions?)`, the solid as a `Part`, to keep.
  **A behaviour change:** a mesh's `Volume` is the volume its triangles enclose (a 10 × 20 × 30 box's STL: 6000), and
  `Center()` its centre, where they were 0 and the face's; a mesh that doesn't close has no volume, and `Volume` throws
  `ModelingException` with `mesh.open` rather than give 0. `Area` is the triangles' whether it closes or not. A compound holding an STL beside parts counts its volume (an open
  one fails). An STL's sketch refuses its own algebra (`Subtract` and the rest throw `ArgumentException` pointing to
  `Operations.MeshToSolid`), as its result would be a sketch holding a solid; the shape's `Cut`, `Fuse` and `Intersect`
  and a part's algebra take it.
- **A mesh anywhere in a shape** (beside a part in a compound, deeper, or split over several faces) counts in `Volume`,
  `Center()` (each kind), `Area` and `Bounds()`, and takes part in every Boolean, the algebra and `Split` as its solid,
  or fails with its own code naming `Operations.MeshToSolid` (the kernel's decision 2808).
- **Two closed STLs side by side act as two solids**, and a mesh's `Distance` and the shape queries take it as its solid
  (the kernel's decision 2809). `ExportStep` of an STL writes its solid, or fails with the mesh's code; `MeshToSolid` of
  several closed meshes gives a compound of their solids.
- **Separate closed outward meshes are separate solids and their volumes sum, overlapping, apart or one inside another,
  as solids in a compound do; inward pieces are cavities of what surrounds or touches them** (the kernel's decisions 2809 and 2810). New: `Operations.MakeMeshSolids`, each mesh's solid with what merging
  did (the kernel's `MeshSolid`), so the figures under the warning's threshold are reachable from here; `MeshToSolid`
  is built on it.
- **An STL's pieces nest as a solid's shells do** (the kernel's decision 2811): within one STL they are one object's
  (overlapping pieces are refused, a piece inside another facing the same way is `mesh.nested`); separate STLs' outward
  pieces are separate solids whose volumes sum; an inward piece is a cavity of the smallest piece holding it.
- **`ImportStep` names the file's units** (Swarf's request 49; the kernel's decisions 2707 and 2815). New:
  `ModelShape.FileUnits`, the length units the STEP file declares, by its names (`""` for one it converts without
  naming), on the root `ImportStep` returns; kept as the object is moved, labelled or coloured, empty on what an
  operation that changes its geometry makes of it, and empty for an object not read from STEP. The reader's unit
  warnings came with the model already (`exchange.unit-missing`, `exchange.units-mixed`), and now
  `exchange.unit-unnamed`.
- **`ImportStl` refuses text it can't read, naming the line, and says the triangles it leaves out** (the kernel's
  decisions 2813 and 2814, Swarf's request 50). **Breaking:** text STL with a vertex line that isn't three numbers (a
  word, `1,5`, a line cut short), or a facet without its lines, fails with `exchange.malformed` and the `line`, where it
  was imported as the triangles before it; warnings: `exchange.triangles-dropped` and `exchange.unterminated`. The face
  is the kernel's `TriangleMesh.ToFace()` of what `Stl.Read` gives, the same face as before.
- **`ImportGltf` gives each part a face of its triangles** (the kernel's decision 2812), where it gave a compound of a
  face per primitive.
- **`ModelShape.FileUnits` is cleared by a mirror**, as by every operation that builds new geometry; moves, turns and
  locations keep it. `ImportStl` past the limits fails with `exchange.limit-exceeded`, as documented (was
  `exchange.malformed`).
- **Fixed, a behaviour change: `Offset` and `Thicken` of a `Cone`, `Sphere` or hemisphere build where they failed** (kernel
  decisions 2817 and 2818). `Cone`, `Sphere` and the like are centred, so moved, and the kernel's offset refused a moved
  pointed cone or sphere (`offset.bad-normals`); `Cone(5, 0, 5)` offset by ±0.3 now gives the exact solid with either join
  (192.6410664 round, 196.4208556 mitred outwards; 81.8580216 inwards), and a pointed cone's side thickened inwards is
  built (its sharp inner tip, 1168.6218053 for `Solid.MakeCone(10, 0, 20)`'s side by −2) up to where its wide end's rim
  reaches the axis, past which it is refused saying the most that fits; part of a cone's side (half, a quarter, a
  rounded taper's corner) is built inwards too, its part of the whole. A part placed by a mirroring placement is offset
  as its mirror image. **What a caller does:** nothing; results that failed now succeed.
- **Fixed: a rounded taper offset whole with the intersection join was a valid solid of the wrong volume** (kernel decision
  2817, amending 2925). The kernel's offset left each round's offset cone running on past the floor, faces crossing,
  a solid 0.4% too big (741.08 for 738.19, a 10 × 10 square widening 10° over 5,
  rounded, offset by 0.3), with nothing said. The kernel now checks such a result for crossing faces, so `Offset` fails with
  `modeling.offset-failed`, saying the solid has rounded corners the kernel's offset can't move. **What a caller does:**
  offset a taper with sharp corners, or shell it with a cap open, which is built exactly.
- **Fixed: an offset of a part with a drill-pointed hole, or of a shell turned round, came out wrong at a cone's apex**
  (kernel decision 2819): the kernel's offset took every cone's face as offset away from its axis, whatever the face's
  normal. Each face is now offset the way its normal points; where that can't be built (a pointed hole grown) the
  offset fails rather than giving the wrong solid. **What a caller does:** nothing.
- **Fixed: a revolved or lofted part coming to a point on its axis (not a cone) was offset the wrong way at its point**
  (kernel decision 2819): a crater whose profile rises from its point and then falls, offset outwards with round joins,
  came out slightly too small, nothing said. It is now read at the point itself; where the kernel's offset can't be built
  there, or the way there can't be told for sure, the offset fails rather than giving the wrong solid. **What a caller
  does:** nothing.
- **Changed: a pointed part that isn't round at its point is refused by `Offset` and `Thicken`** (kernel decision 2819):
  a loft of a point and an ellipse (an elliptic cone), a loft of a point and a circle off its axis, a revolved profile
  with a near-corner or a tip bending more tightly than the offset came out a valid solid of the wrong size, nothing said.
  The kernel's offset now builds across such a point only where it can be made right (an S-shaped dimple in the profile
  narrower than the kernel's 64 samples across it can still be missed, as before), and otherwise fails, saying
  the point isn't round enough for an offset across it (the kernel's `offset.cone-apex`, naming the face); a cone, a revolved part and a loft of coaxial circles build as before. **What a
  caller does:** make the thick part as one part less another, or round or cut off the point first.
- **`Subtract`, `Common` and `Add` of spheres crossing near their poles are right** (kernel decision 2820; OCCT #1766):
  spheres of radius 100, 1e-3 apart, subtracted to a failure, and their common and union were right only to a tolerance
  grown 5000 times, with `boolean.tolerance-grown`. Each is now made with the spheres turned, their poles away from the
  crossing, right to the crescent's closed form, with the warning `boolean.spheres-turned` in the `Result`'s `Warnings`.
  The result's spherical faces have new seams and poles: `Edges()` on them can differ from the inputs' (a hole's circles
  through such a lens came back as half-circles), so a selector counting circles there may see more. A clean that would
  move the boundary of faces on turned or near-coincident spheres is left out, with the note `modeling.not-cleaned`, as the kernel's `Unify`
  now refuses it (kernel decision 2823); other cleans are as before. A result claiming an input lay inside the other, or
  that the inputs barely overlapped, on the strength of a tolerance larger than the inputs' where it's tested, fails
  instead (2822), as does one whose edges' tolerance the Boolean grew past a tenth of its size (2821). Ordinary results are
  unchanged: a part fused with a feature it holds, a ball inscribed in a box, keep their edges and vertices.
- **`Offset` and `Hollow` shell a solid turned from a spline, where they refused it** (kernel decision 2826).
  build123d's tea cup's bowl (a revolved spline, open at its planar top and bottom) shelled 3 inwards failed with
  `result.invalid`, "the thick solid is wrong: it reaches 63.51 past its input's box and more", though the kernel's shell
  was right: the size check read the inner wall's loose box, which reaches twice its radius out on one side. It builds
  now, its volume within 2.4e-8 of Pappus on the wall's section worked out apart from Kerf (the kernel fits the arc
  join's torus as a B-spline, 2e-6 off), and the whole tea cup (its base, every edge rounded and the swept handle) builds
  as one valid solid. Other revolved spline bowls shelled open at the top or at both ends build too; two too thick for
  their bowls are still refused.
- **One way to fail** (batch A1 of the 0.10 API review; kernel decisions 2827 to 2838). An operation whose failure a
  caller should expect returns a `Result<T>` with a code, the shapes concerned and numbers as values; exceptions are for
  misuse (a null, a NaN, a value out of range, the wrong kind of input) and cancellation; a member that can't return a
  `Result` (a constructor, an operator, a property) is a documented shorthand of one that does and throws only
  `ModelingException`, with that result's diagnostics; a query a shape's kind may have no answer to is null. The breaks
  below each say what a caller does.
- **Breaking: `Selector.Apply(Shape)` returns `Result<ShapeList<Shape>>`,** a failure with
  `modeling.selector-not-applicable` (the step as its `step` value, the shapes it couldn't measure) where it threw that as
  a `ModelingException` (decision 2827). Inside, a step's measure throws the layer's own failure, which is caught by its
  type, where five of .NET's exception types were caught to find out. **What a caller does:** read the result
  (`TryGetValue`, `IsFailure`, `Error`) in place of catching; `.Value` throws as any failed result's does.
- **Breaking: queries with no answer for a shape's kind are null, never a throw** (decision 2828). An edge's or wire's
  `Radius` is `double?`, null where the curve isn't a circle (it threw `InvalidOperationException` "Shape could not be
  reduced to a circle"), as a face's already was. `Center(CenterOf)` is `Point3D?`: null for a solid's or a compound's
  `CenterOf.Geometry` (it threw `ArgumentException`) and a shell's but by its `BoundingBox` (it threw
  `NotSupportedException`); a vertex's is its point, whichever is asked (it threw). A face's `Length` and `Width` are
  null for a cylindrical face (they threw `NotImplementedException`), as for other faces that aren't planes. **What a
  caller does:** test for null (`edge.Radius is { } r`), or `.Value` where the kind is known; drop the catches.
- **The centre of mass of a compound of vertices is their mean point** (decision 2828), where `Center()` threw
  `NotSupportedException`.
- **Breaking: sorting or grouping by a measure a shape hasn't throws `ModelingException` with the new
  `modeling.not-measurable`** (`ModelingDiagnostics.NotMeasurable`), naming the shape (decision 2828): `GroupBy`,
  `OrderBy`, `OrderByDescending` by `ShapeKey.Radius` over straight edges, by `ShapeKey.Length` over vertices. They threw
  a plain `InvalidOperationException` "a vertex has no length". **What a caller does:** catch `ModelingException`, or
  filter first (`Where(GeomType.Circle)`).
- **New: `ModelShape.Measure(Dimension?)`, the mass properties as a `Result`** (decision 2828): a part's volume, centre
  and moments, a sketch's area's, a curve's length's, to the precision `Volume` and `Area` use, failing with the
  kernel's `measurement.unconfirmed` where they throw it. `Volume`, `Area` and `Center()` are its shorthands.
- **Breaking: a warning an operation's result carries no longer reaches the `Warnings.Capture()` scopes too** (decision
  2829; Swarf's request 14 follow-up, the review's row 3(a)). A scope collects what no result carries: the shorthands'
  warnings, `Tessellate`'s, and those of an operation that then failed. So a caller reading both the
  result and the scope sees each warning once, where it saw it twice. An operation inside another (a hole's Boolean)
  hands its warnings to the outer result. **What a caller does:** read an operation's warnings from its result; drop
  any de-duplication of the scope against it.
- **Breaking: `ModelingDiagnostics.TryGetInvalid(Exception, out Shape)` is removed** (decision 2830). **What a caller
  does:** `catch (ModelingException e) when (e.TryGetInvalid(out var invalid))`, which is the same.
- **Breaking: `Operations.MakeFace`, `MakeHull`, `FullRound`, `Section` and `Trace` return `Result<Sketch>`** (decision
  2831), so every operation in `Operations` that can fail returns a result (the pure computations `Mirror`, `Scale`,
  `BoundingBox`, `ProjectPoints` and `ProjectWorkplane` return the value). `MakeFace` of curves that don't close fails with the new
  `modeling.loop-not-closed` (`ModelingDiagnostics.LoopNotClosed`), saying where the loop is open and carrying the
  curves, where it threw `ArgumentException` "Face can only be created with closed wires"; `modeling.curves-left-out`
  and `modeling.loop-touches-itself` are failures, where they were thrown. `FullRound` where the geometry takes no full
  round (an edge without a neighbour at each end, an arc that can't end on one) fails with `modeling.no-solution`, where
  it threw `ArgumentException`. A null argument throws `ArgumentNullException` (it was `ArgumentException`). **What a
  caller does:** read the result; `MakeFace(curves).Value` where the curves are known to close.
- **New: `Operations.Hollow(Part, double, OffsetOptions?)`, a hollow part as a `Result`** (decision 2832), the faces in
  `Openings` left open, with no openings a closed hollow solid. `shape.Hollow(…)` is its shorthand, and throws only
  `ModelingException`: where the kernel made no shape it threw a plain `InvalidOperationException` "hollow Error", and
  now `modeling.offset-failed`.
- **Breaking: `Offset3D` leaves the public API** (decision 2832): it is `Operations.Offset` of a part with
  `OffsetOptions.Openings`. **What a caller does:** `Offset(part, thickness, new OffsetOptions { Openings = [..faces] })`.
- **Breaking: `MaxFillet` and `MaxChamfer` return `Result<double>`** (decision 2833): a failure with
  `modeling.fillet-failed` or `modeling.chamfer-failed` where no size that builds was found within the halvings (they
  threw `InvalidOperationException` "Failed to find the max value…"), and with `modeling.foreign-selection` where an edge
  isn't the shape's own (they threw it as a `ModelingException`). New: `Part.FilletSizeLimit(edges)` and
  `Part.ChamferSizeLimit(edges)`, the kernel's limit from the geometry without trying, on a part. **What a caller
  does:** `.Value`, or read the result.
- **Breaking: the importers take an `ImportOptions` and the cancellation token last, and all return
  `Result<ModelShape>`** (decision 2834). New: `ImportOptions` (`Limits`, and `Name`, what STEP's messages call the
  data). `ImportStep(Stream, ImportLimits?, CancellationToken, string name)`, whose token came before the name while
  `ImportStepAsync`'s came after, is `ImportStep(Stream, ImportOptions?, CancellationToken)`; every importer's
  `ImportLimits? limits` is `ImportOptions? options`. `ImportBrep` returns a `Part`, `Sketch` or `Curve` by what was read
  (it returned a `Shape`), and `ImportStl` a `Sketch` of the one face holding the triangles (it returned the `Face`).
  **What a caller does:** pass `new ImportOptions { Limits = …, Name = … }`; take the shape as `read.Value.Shape`, an
  STL's face as `read.Value.SingleFace()`.
- **Breaking: the forms of `Fillet`, `Chamfer` and `Draft` without a target are removed** (decision 2835):
  `Fillet(IEnumerable<Edge>, double)`, `Fillet(IEnumerable<Vertex>, double)`, `Chamfer(IEnumerable<Edge>, …)`,
  `Chamfer(IEnumerable<Vertex>, …)` and `Draft(IEnumerable<Face>, Plane, double)` found the target from where the
  selection was made, which any LINQ step lost, and then threw `ArgumentException`. **What a caller does:** pass the
  part first: `Fillet(part, part.Edges()…, r)`.
- **Breaking: `SkipClean` is removed** (decision 2836), an ambient switch beside each operation's `Clean`. A Boolean
  always cleans (a clean that would spoil or change its result is still left out, with `modeling.not-cleaned`).
  **What a caller does:** where an operation offers it, `Clean = false` in its options.
- **`Face.IsInside` reads the kernel's `IsOnFace` result** (decision 2837): it throws `ModelingException` with
  `modeling.classification-unknown` where the point can't be decided, as before, without catching the kernel's
  `ArithmeticException`.
- **The shorthands' failures are `ModelingException`:** `Triangulate`'s was already (the guide said
  `InvalidOperationException`); `Offset3D`'s and `Hollow`'s "made no shape" were plain `InvalidOperationException`s
  (decision 2832). `MakeHull` of edges along one line (one, or several whose hull runs there and back) fails with
  `modeling.hull-failed`, where it threw `ArgumentException` "Face can only be created with closed wires" or succeeded
  with a face of no area; of edges of next to no size, with `modeling.hull-failed` where it failed with the kernel's
  `engine.null-object`.
- **Breaking: more failures that threw .NET's exceptions are coded** (decisions 2831 and 2839). New:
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
- **Breaking: more queries with no answer are null** (decision 2839): `Edge.ArcCenter` is `Point3D?` (null for an edge
  that isn't on a circle or ellipse; it threw), a non-planar face's `AxesOfSymmetry` is empty (it threw),
  `ConvexityOf(Edge)` is `Convexity?` (null for an edge on one face only or on more than two; it threw), and a curve's
  `Normal()` is `Vector3D?` (null for a curve not in a plane, a helix; it threw). An empty edge's or wire's `Radius` is
  misuse, `InvalidOperationException`, as its `Center` is. **What a caller does:** test for null.
- **`Vertex & Vertex` is defined** (decision 2839): the vertex where they meet, or nothing; it threw
  `NotSupportedException`.
- **Misuse throws before an operation runs** (decision 2839): `Hollow` (both forms) of a thickness that is zero or not a
  number throws `ArgumentOutOfRangeException`, and of an empty part `InvalidOperationException` (they failed with
  `kernel.invalid-argument` or `modeling.offset-failed`); `Trace` of a width that isn't positive throws
  `ArgumentOutOfRangeException` (zero threw `ArgumentException`, a negative width succeeded). `Part.FilletSizeLimit` and
  `ChamferSizeLimit` of another copy's edges throw `ModelingException` with `modeling.foreign-selection`, as `Fillet`
  fails, rather than the kernel's argument error.
- **Breaking: edges that don't join fail once, in `Wire.Make`, with `modeling.path-not-joined`** (decision 2840), where
  it threw `ArgumentException` "Edges are disconnected": every `Sweep` form and `Offset` of a curve fail with it.
  **What a caller does:** read the result, or catch `ModelingException`.
- **Breaking: `Split` and `Project` return results** (decision 2840). `Split` by a face or shell that doesn't divide an object
  keeps it, or leaves it out, by the side of the face's surface where it lies wholly on one side, as before, with the new
  warning `modeling.not-split` (it was quiet); where the face's surface meets or passes through it (a face too small, or
  beside it on its mid-plane), it fails with `modeling.not-split` (Top gave nothing, Bottom and All the whole object,
  silently). Each solid of a part is judged alone, as a list of them is, and a curved splitter that doesn't divide a solid
  fails, as its surface's sides can't be told reliably (decision 2842). A splitter that divides a solid but leaves every
  piece on one side (a closed one, a sphere's face) fails with `modeling.not-split` too, where `Keep.Bottom` gave nothing
  (older than this branch), and the words name which solid of a part by where it is, "the solid at (30, 0, 0)" (decision 2843).
- **`Hollow` of a part holding loose faces, shells or curves beside its solids fails with `modeling.mixed-dimensions`**,
  and an opening that is no solid's face with `modeling.foreign-selection` (decision 2843), where both were dropped
  without a word. `Project` projects a sketch's or curve's faces and
  edges (it passed over them) and fails with the new `modeling.nothing-projected` where nothing projects from what was
  given (a part's solids, or edges alone), where it gave an empty assembly or curve. **What a caller does:** `.Value`, or
  read the result; project a part's faces.
- **`MaxFillet`/`MaxChamfer` of no edges throw `ArgumentException`** (it was the kernel's internal argument exception),
  **a closed `Hollow` of a part (an object holding one solid) is built** (it failed with `result.invalid` "from a solid it
  made a Shell", where the bare solid worked; older than this branch), **`Hollow` too thick for a convex round face fails with the kernel's `offset.too-large`**, naming the face, its radius
  (the most that fits) as its `limit` value (it said the kernel made no shape, or only that it couldn't be built), and **`Thicken` of zero or not a number throws `ArgumentOutOfRangeException`**
  (it failed with `kernel.invalid-argument`) (decision 2840).
- **`Selector.For` passes over a selector it found that then doesn't apply** (decision 2827), where it threw: it gives
  the others.
- **The API record prints generic constraints, tuple element names and a type parameter's `?` exactly** (decision 2838):
  `Result<T>.Value` is `T`, not `T?`; `IsInside<TSelf>(…) where TSelf : IShape3D`; `(double Major, double Minor)? Radii`.
  No API changed with it.
- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (the kernel's
  decision 2844): .NET 10.0.11's on-stack replacement on arm64 can quietly miscompile a method part way through a long
  loop. A library can't set it for its callers; the kernel's CHANGELOG and README say why, what it costs and how to
  reproduce the fault (`kernel/tools/jit-osr-repro`). Kerf.Modeling's tests now set it.
- **`Faces(Select.Last)` and the other `Select.Last` and `Select.New` selections, asked of one object from several threads
  at once, no longer throw a `NullReferenceException` now and then** (Swarf's report of 4 December 2026; decision 2858).
  A record worked out what it needed when first asked and kept it in a way another thread could read half written. Now
  each thread gets the answer it would get alone. Nothing else changes.
- **Breaking: `Edge.Trim` refuses a piece of a periodic curve too short to resolve** (kernel decision 2859). A piece of
  a circle, ellipse or periodic spline spanning less than 1e-9 of its parameter came back as the whole curve (span 6.28
  for 5e-10 of a circle, at any radius), and `Trim(0.3, 0.3)` was the whole circle too. Both now fail with
  `construction.piece-too-short`, saying how much the piece spans; `Edge.MakeCircle` with angles that close does too. A
  piece just short of the whole turn is that piece, as before.
- **`Wire.Trim` keeps a short piece of a long edge** (decision 2859): it left out a piece shorter than 1e-6 of the edge's
  length, so on a wire of two lines 1e5 long a trim ending 1e-3 into the second ended 1e-3 short. It now leaves out only
  a piece shorter than the tolerance, 1e-6.
- **`Operations.FullRound` keeps a leftover piece down to the kernel's own limit** (decisions 2749 and 2859): it refused
  a neighbour's piece beyond the round spanning less than 2e-9 of its curve's parameter, and now refuses only one spanning
  less than 1e-9, the edge builder's limit, so a stub 1.1e-6 long on sides of radius 1e3 is kept, where it was refused.
  Its check that the arc meets each neighbour with one tangent now also checks the way the arc leaves it, which a cusp
  passed. Its check that the round stays within the face is made on the face's boundary, not by a boolean, which at
  sides of radius 1e5 and 1e6 took a sound round for one reaching outside; and the limit applies to periodic neighbours
  only, as the kernel's does.
- **Breaking: a loft is checked, and one that's wrong fails** (kernel decisions 2862 and 2863). `Solid.MakeLoft`,
  `Shell.MakeLoft` and `Operations.Loft` passed the kernel `CheckResult = false`, so a closed loft of three squares that
  folded back on itself came back valid with a third of its volume, and a loft from a square with two corners raised
  1 mm came back invalid, without a word. Now a loft that folds fails with `construction.loft-folds`, carrying it; a
  solid whose first or last section doesn't lie in one plane fails with `modeling.not-planar`, naming the section, as
  `Face.Make` refuses such a wire (a shell from it is built: it has no caps); and `Solid.MakeLoft` or `Shell.MakeLoft`
  of a loft that isn't valid otherwise fails with `result.invalid`, carrying it, where it returned it. `Operations.Loft`
  still recovers an invalid loft by capping it from the sections, and checks what it makes. **What a caller does:** catch
  `ModelingException` (or read the failed `Result`) and its code, where it took the solid; a section that isn't planar
  belongs between two that are, or in a shell. Ordinary lofts are the same; `Solid.MakeLoft` takes 1.1 to 1.75 times as
  long. A tapered `Extrude` whose loft folds is refused with `modeling.taper-inexact`, as one too far from its taper is,
  saying it folds (decision 2865).
- **Breaking: an offset in the plane that is near its distance, not exact, warns** (kernel decision 2861): `Offset2D` raises the
  kernel's `offset.approximate` to `Warnings`, and `Operations.Offset` carries it in its result, where a polyline stood in
  for an edge bending tighter than the distance (text offset outwards, an ellipse inwards), with the furthest the offset
  is from its distance as the value `largest`. A tapered `Extrude` checked against such offsets of its outline says so,
  once, with the same code.
- **Breaking: a mesh off its surface by more than its tolerance warns, whatever the surface** (kernel decisions 2860, 2868, 2869): the exports,
  `Tessellate`, `Triangulate` and `TriangulateTree` pass on `meshing.deflection-exceeded` for any face, where only spheres'
  and tori's were measured, with `largest`, `measured` and `tolerance` as its values. A caller that showed no warning
  from these meets it now, on faces of any kind. A B-spline extrusion meshed at 0.001 mm is
  0.0107 mm off and now says so.
- **Breaking: sweeps are checked, a shell's too** (kernel decision 2866): `Solid.Sweep` (solid or not), `Shell.Sweep`
  and `Operations.Sweep` fail with `construction.sweep-folds` where the sweep folds or crosses itself (a circle of radius
  4.5 round a bend of radius 3), where a shell sweep wasn't checked at all and a solid's fold passed as valid.
- **Breaking: `Solid.SweepMulti` with `makeSolid: false` throws `ArgumentException`, and the new `Shell.SweepMulti` makes
  that shell** (it threw `InvalidCastException`, casting the shell to a solid). **What a caller does:** call
  `Shell.SweepMulti(profiles, path, isFrenet, binormal)`.
- **Breaking: `Face.Chamfer2D` and `Wire.Chamfer2D` refuse a chamfer longer than its edge** with `fillet.too-large` (kernel
  decision 2867), where a valid face of the wrong shape came back.
- **`Operations.Offset` of a face whose outline's offset comes out open fails with `modeling.offset-failed`**, where it
  threw `ArgumentException` out of an operation that returns a result (Liberation Sans's S offset by 0.7).
- **A loft whose end section is warped by less than its edges' tolerance (1e-7 to 5e-7) fails with `modeling.not-planar`**,
  where it failed with `result.invalid`.
- **Fixed: a 2D fillet's failure named the corner "VERTEX REVERSED"** (kernel decision 2881). `Operations.Fillet` with
  vertices, `Face.Fillet2D` and `Wire.Fillet2D` wrote a vertex into their messages as its own text, OCCT's shape type and
  orientation ("The corner at VERTEX REVERSED can't be filleted with a radius of 6."). They now name it by its point, in
  the object's own place, and say why: "The corner at (5, -5, 0) can't be filleted with a radius of 6: no arc of that
  radius touches both of its edges within their lengths, so the radius is too large for them…". The messages of a wire
  that isn't planar, a vertex not on the wire, `Plane.ShiftOrigin(Vertex)` off the plane and `new Axis(Edge)` of a
  degenerate edge, which did the same, are reworded too.
- **Breaking: `Wire.Fillet2D` at an open wire's end fails with `modeling.fillet-failed`** (kernel decision 2881), saying
  it is an end and not a corner, where it threw `ArgumentException` ("Vertex must connect exactly two edges"); so does a
  vertex the wire runs through more than once. `Operations.Fillet` skips an open wire's ends, as before.
  **What a caller does:** catch `ModelingException`, not `ArgumentException`, if it fillets an open wire's ends itself.
- **Fixed: a 2D fillet given a closed edge's seam failed** (kernel decision 2884). A circle's, a whole ellipse's or a
  closed spline's one vertex was refused (an `ArgumentException`, "Vertex must connect exactly two edges"), so `Operations.Fillet` of a sketch with a round hole, given all its vertices, failed as a
  whole. A seam the edge runs smoothly through is no corner and is left as it is; the sketch has its corners rounded and
  the hole unchanged. A closed edge that turns a corner at its seam fails with `modeling.fillet-failed`, saying the
  fillet needs two edges there.
- **A 2D fillet's radius too small to build says what builds** (kernel decision 2884): it failed with
  `construction.disconnected-wire`, blaming the wire. It now fails with `modeling.fillet-failed`, saying why and naming a
  radius shown to build at that corner ("A radius of 2E-06 was shown to build there."), or that no larger radius tried
  built. The message of a fillet that would leave a closed wire open no longer says a smaller radius may build: at every
  corner of a 10 square 4.9999999 and 5.0000001 both give it, and 5 builds; it now names a larger radius shown to build
  there where one is found.
- **A 2D fillet that all but uses an edge up says so** (kernel decision 2884, round 4): 9.9999995 at a 10 square's corner
  built a wire with two edges 5e-7 long, under the tolerance; a 10 by 2 rectangle's right corners at 0.9999999 were
  said to be "so small". Each edge the fillet trims is now measured, and a radius that would leave a piece shorter than
  the tolerance, or bring an end of its arc within it of another vertex, fails with `modeling.fillet-failed` naming the
  edge; a radius is called too small only where a larger one was shown to build.
- **A 2D fillet past an edge's end says it overruns it** (kernel decision 2884, round 5): 10.0000001 at a 10 square's
  corner was said to fall "1E-07 from the vertex … all but used up"; it now says its arc would end past the edge's far
  end, by how much. The amounts in these messages are printed to six figures.
- **A 2D fillet's overrun of a curved edge is measured along it** (kernel decision 2884, round 6), with the kernel's
  `Edge.LengthAlong`, not the straight line, which on an arc falls short and past half a turn isn't monotone.
- **A 2D fillet whose kernel step fails says so plainly** (kernel decision 2884, round 7): `modeling.fillet-failed`,
  naming the corner, in place of the kernel engine's own words.
- **A fault in a kernel step of a 2D fillet reaches the caller** (kernel decision 2884, round 8): the fault's diagnostics
  follow `modeling.fillet-failed` in the failure, which says it was a fault in the kernel, where they were only the
  inner exception.
- **A fault met while a 2D fillet tries a larger radius is reported as that** (kernel decision 2884, round 9): the asked
  radius's own failure first, then a notice of the radius being tried, then the fault's details.
- **The notice of a fault met while a 2D fillet tries a larger radius has its own code, `modeling.fillet-interrupted`**
  (`ModelingDiagnostics.FilletInterrupted`, kernel decision 2884, round 10); a bug is classified by the kernel's one list,
  which takes an argument out of range as one too.
- **`ImportStep` is bounded by what the data makes it do, and hears Cancel throughout** (the kernel's decisions 2885 to
  2892, Swarf's request 70): `ImportLimits.MaxNodes` now bounds a STEP file's nodes (each shared assembly or part
  counted at every place it is placed, before any is built), and the new `ImportLimits.MaxExpandedShapes`, 2,000,000 by
  default, the sub-shapes copied to give a mapped item a scale; past either, `exchange.limit-exceeded`. A file of a few
  kilobytes that places a shared assembly in a shared assembly many deep is refused in a quarter of a second, where it
  took seconds to minutes and gigabytes, and one past the kernel's own guards on a shape is refused whole, where it
  gave "Nothing was read or written" or a near-empty model. A file past a limit is said to be past the import's limits,
  naming the limit as `ImportLimits` has it ("Could not import STEP data: it is past the import's limits. … more than
  the limit of 1000000 (ImportLimits.MaxNodes)…"), where it said "it isn't readable STEP data" and named the kernel's
  `ReadLimits`. **Breaking:** `ImportLimits`' constructor gains a sixth parameter, `MaxExpandedShapes`, with its
  default: source that calls it compiles unchanged and gets the default, and a program built against the old
  constructor is built again (binary); a deconstruction of `ImportLimits` (`var (bytes, entities, depth, triangles,
  nodes) = limits`) no longer compiles, as `Deconstruct` gains the sixth too: add it (source).
  `ImportLimits.MaxNodes` now refuses a STEP file of more than a million nodes, which was read: a caller reading larger
  assemblies raises it. Damaged STEP data no longer throws from `ImportStep`: a damaged colour, name or property is
  left out and named in `exchange.entity-skipped`.
- **An `Offset` or shell that left out a face's offset fails, where it was a quiet success** (the kernel's new
  `offset.face-left-out`; decision 2901). **Behaviour changes:** `Offset(new Box(40, 30, 20) - new Pos(0, 0, -4) *
  new Rotation(0, 90, 0) * new Cylinder(1.5, 60), -9)` gave a 22 × 12 × 2 box of 528, the hole left out, where nothing is
  left past about −7.88; it now fails with `offset.face-left-out`, naming the hole's face. The same at −7.9 and −8, and
  with `Kind.Intersection` at −8 and −9 (5460.69 and 7091.93, a repair of an invalid result, which is now checked too:
  a repair that is valid but left a face out fails with this first, where it failed with the unrepaired result's
  `result.invalid`). A plate 100 × 20 × 5 with 50 fins 1 thick shrunk by 2.6 (48 slivers, 88.3), a box with a pocket
  shrunk by 9 (the bare shrunk box, 528) and a box with a boss shrunk by 5.1 (a lens of 32.86 where about 1.7 is right)
  now fail too, `offset.faces-meet` first where two flat faces have met. `Hollow` throws the failure as a
  `ModelingException`, as for `offset.faces-meet`. A plate 60 × 40 × 5 with four holes of 3.2 near its corners, offset
  by −2 with `Kind.Intersection`, gave one corner sliver of 0.44 where 1866.1 in five solids is right, and now fails the
  same way. Results the check passes are unchanged. Where nothing could be checked (a distance no more than about 120
  times the faces' tolerance) an `Offset`, shell or thickening succeeds with the kernel's warning `offset.unverified`,
  raised in the warnings scope; `Solid.Thicken` (and so `Operations.Thicken`) now raises the kernel's warnings too.
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 2902): the L of an arm 2 high and
  a block 20 high, offset by −11, names the block's faces with a `bound` of 10, where it named the arm's.
- **`WarningScope.Diagnostics`: the warnings a `Warnings.Capture()` scope collects, as diagnostics with their codes and
  shapes** (Swarf's request 14; decision 2906). New public API, beside `Messages`, which keeps the words. Every
  warning now has a code: the new `modeling.not-cleaned` (`ModelingDiagnostics.NotCleaned`) for a result kept
  uncleaned, which had none, and the kernel's `construction.non-manifold-wire` for a wire that branches. Which
  warnings an operation's result carries is unchanged, but **a behaviour change:** those it carries now keep their
  shapes, which they lost. Such a warning reaches the scopes open round the operation too, so a caller reading both
  sees it twice: read the result's for the operation's own, the scope's for those no result carries.
- **Failures say their numbers and shapes, not only in words** (decisions 2905 and 2907). The kernel's
  `fillet.too-large` after `modeling.fillet-failed` carries the most that fits as its `limit` value
  (`DiagnosticValue.Limit`): `Fillet(box, box.Edges(), 20)` on a box 40 × 30 × 20 gives 10. **A behaviour change:**
  `modeling.fillet-failed` itself now names the edges at fault in its `Shapes` (the faulty contours' edges the kernel
  names), where it named none. Where the kernel names none, `Shapes` stays empty, which means not known which, not
  "none at fault": `Shapes` holds only what Kerf named, never every edge given in its place.
- **A shell too thick for the solid fails with the kernel's new `offset.faces-meet`** (decision 2908). **A behaviour
  change:** `Offset` by −16 of a box 20 tall with its top open failed with `result.invalid`, "its volume is 24000 from
  24000. The offset failed; another kind of join may work."; it now fails with `offset.faces-meet`, naming the two
  sides 30 apart and carrying 15 as its `bound` (no more can fit; less may still fail, as 14.99 does). Closed, it
  failed with `modeling.offset-failed` ("it made no shape"), and now fails with `offset.faces-meet` too, the top and
  bottom meeting at 10, carried as its `limit` (9.999 builds). `Hollow` throws it as a
  `ModelingException`, where it threw one with `result.invalid` (openings) or a plain `InvalidOperationException`
  (none).
- **Throws that are now failed results** (decisions 2909 and 2910). **Behaviour changes:** `Draft` of a face that
  isn't a plane, cylinder or cone threw `ArgumentException` "Draft not supported on face(s) with geometry: SPHERE"; it
  now fails with `modeling.draft-failed`, "The face to draft is a Sphere: a draft takes planes, cylinders and cones
  only.", naming the faces. `Loft` through sections with different numbers of holes threw `ArgumentException` "All
  sections must have the same number of inner wires"; it now fails with `construction.loft-sections-differ`
  (`Kerf.Construction.Sweeps.LoftSectionsDiffer`), saying how many holes each section has and carrying their faces.
- **A `Selector` step that doesn't suit its shapes throws `ModelingException` with the new
  `modeling.selector-not-applicable` (`ModelingDiagnostics.SelectorNotApplicable`)** (decision 2911). **A behaviour
  change:** `Selector.Apply` with `GroupBy(ShapeKey.Radius)` over straight edges threw a plain
  `InvalidOperationException` "Shape could not be reduced to a circle"; it now throws `ModelingException` (still an
  `InvalidOperationException`) whose error names the step, in words and as its `step` value (`DiagnosticValue.Step`,
  a whole number from 0), and carries the shapes it couldn't measure each alone; where it fails only on them
  together, it says so and names none.
- **Vertices from another copy of a sketch or curve, and `Hollow`'s, `MaxFillet`'s and `MaxChamfer`'s selections from
  another copy, fail with `modeling.foreign-selection`** (decision 2912). **Behaviour changes:** a 2D fillet or
  chamfer of another copy's vertices was a success that left the corners unchanged without a word; it now fails. A 1D
  fillet found corners by position, so one of an equal copy's vertices worked and now fails; a moved copy's threw
  `ArgumentException`, and a 1D chamfer `InvalidOperationException` "Sequence contains no elements", and both now
  fail. A sheet's fillet or chamfer threw `ArgumentException`, and now fails. `Hollow`, `MaxFillet` and `MaxChamfer`
  threw the kernel's `ArgumentException`, and now throw `ModelingException`.
- **Breaking: a multi-section sweep passes through each of its sections, and doesn't depend on how its path is
  parametrised** (kernel decision 2917). `Sweep` with `SweepOptions.Multisection` (and `Solid.SweepMulti`,
  `Shell.SweepMulti`) along a spline or any path whose parameter isn't proportional to its length missed the sections
  between the first and the last, with no warning: build123d's handle by 2.2e-3, 22 times the sweep's tolerance. It now
  blends between the sections by length along the path and passes within the tolerance of each; its geometry and
  volume change, two-section sweeps along such paths too (the handle's from 94.7809 to 94.9431). Guided sweeps (a
  `SweepOptions.Binormal` edge or wire) change too. Sweeps along lines and arcs, and single-section sweeps, are unchanged. A multi-section sweep that still passes further from a section than
  its tolerance, or that couldn't be measured against them, warns `modeling.sweep-warning`, carrying the kernel's
  `construction.sweep-misses-section` message and its values `largest`, `tolerance` and `section`.
- **A tapered extrusion is shelled exactly, with no 3D offset** (kernel decisions 2918 to 2920). `Operations.Offset`
  with `Openings` and `Operations.Hollow` (and `Hollow` on a shape) recognise a solid that is a taper along its profile's
  normal, from its geometry alone, wherever it has been moved: two parallel planar caps, every other face a side of the
  one slope, and the taper rebuilt from its near cap lying on its faces within 1e-7 mm, face for face. Its shell's other
  side is the taper's own sides moved by the thickness, which are the taper itself carried on past its ends and moved
  along the extrusion by t / sin α, so the walls are built exactly as the taper's sides are (planes and cones exactly, a
  free-form side ruled to its offset within 1e-7 mm), the floor and roof are planes, and nothing is fitted that the taper
  doesn't fit. Both joins inwards, and the intersection join outwards; the caps may be left open, one or both. The arc
  join rounds a corner concave for the solid with a cylinder of the shell's thickness about the taper's corner edge (the
  exact offset of that edge), where two lines meet there. **Behaviour changes:** decision 2932's two exceptions now
  build: the Bézier arch (0, 0), (10, 20), (30, 20), (40, 0) tapered 20° over 4 and shelled inwards with the
  intersection join (`modeling.offset-failed` before), and the line meeting an arc at 1e-3 rad shelled 0.5 inwards at
  ±5° with either join (`result.invalid` before at 5° with the arc join and at −5° with both), each holding its
  hand-worked volume within 1e-9; the intersection join at 5°, which the kernel built, held 180.59408 where the shell
  holds 180.59661. A solid that is a taper made otherwise is recognised too: the loft of two circles in build123d's
  `test_offset_failure` (a cone's frustum), whose shell the kernel failed and the ported test expected to fail, is
  shelled, within 1e-6 of the exact frustum less its inside. Any other solid, a taper slanted, a side face left open,
  an outward shell with the arc join, or a concave corner the arc join would round about a curved edge, is shelled by
  the kernel's offset as before. **Cost:** more bytes than the kernel's shell (1.6 to 11 times, decision 2921), and
  from a twentieth of the time on free-form sides to some tens of milliseconds more on planar ones.
- **A shell whose other side would cross itself is refused as the taper is**: `modeling.taper-changes-shape` or
  `modeling.taper-corner-unmet`, its words the shell's, with the most thickness that keeps its shape as its
  `DiagnosticValue.Limit` (a hole whose wall, moved by the thickness, meets the outline's is such a change). A shell too
  thick for the taper (its floor and roof meeting, or its walls filling it) fails with the kernel's `offset.too-large`,
  its `bound` the thickness no shell reaches where that is known.
- **A taper whose hole meets its outer outline, or another hole, part way along is warned** (kernel decision 2937,
  amended). It is built as before, as the outer outline's taper less the holes', and now carries the warning
  `modeling.taper-changes-shape` (a warning, not an error), its `bound` the length at which they meet and its words which
  hole meets what. **Behaviour changes:** such a taper was silent; Liberation Sans's O and D taper about 12% and 6% more
  bytes, as their holes' sides are intersected with their outlines'.
- **Every shell the kernel's 3D offset makes is checked** (kernel decision 2922): `Operations.Hollow`, `Hollow` and
  `Operations.Offset` with `Openings` refuse a shell that comes out in more pieces than its input, or whose new faces
  stray from the thickness by more than the tolerance at points inside them (measured by Kerf's proved distances), with
  `modeling.offset-failed` and the values `largest` and `thickness`. The check samples, so a shell it passes isn't proved
  right. **Behaviour changes:** shells the kernel built wrong are now refused: of the 109 kernel-built shells of the K3f sweep, Liberation Sans's h with the arc join (two solids). **Cost:** an ordinary shell
  allocates more: a box 4.8 → 7.4 MB, a filleted box 17 → 44 MB, a cylinder 1.0 → 3.3 MB. With the intersection join a
  point by a corner counts only nearer than the thickness, as the faces' offsets carried on to meet lie further.
- **A tapered extrusion's exact shell keeps its record** (kernel decision 2918, amended): `Select.New` gives the inside's
  walls and floor, `FacesMadeBy` the taper's kept walls and caps; the rim is the opening's own inwards and the shell's
  outwards. `Operations.Hollow` keeps one too where its shell is exact. A taper so slight that its shell would carry it on
  past ten thousand times its size is shelled by the kernel's offset, as a prism.
- **New: rounded corners for tapers, `TaperCorners.Rounded`** (`ExtrudeOptions.TaperCorners`, with
  `ExtrudeOptions.RoundedCorners` to name the vertices to round; `corners:` and `roundedAt:` on `Solid.ExtrudeTaper`;
  kernel decision 2923). The section is then the outline's true offset: each corner the taper opens out (a convex corner
  widening, a concave one narrowing) is rounded about the face's vertex at the distance moved, its round a cone from the
  vertex at the taper's angle, tangent to both its sides whatever their curves; a corner the taper closes stays sharp.
  No side is carried on past its end at a rounded corner, so such a corner never fails `modeling.taper-corner-unmet`:
  Liberation Sans's y and 4 at 0.5° to 2°, the p at 0.5°, the B drawn in, the & widened and a spike's tip widened, all
  refused with sharp corners, are built rounded, their sides within 1e-7 mm of the true offset and their volumes within
  1e-8 of Green's theorem on it. The p at 1° and 2° is refused `modeling.taper-changes-shape` where a tight curve of it
  folds (0.618 along at 1°). Each round is made from its vertex, in the record. A rounded taper is never drafted or
  lofted: where its sides can't be ruled, it fails with `modeling.taper-not-offset`. A corner is kept sharp only where
  its sharp corner lies within 1e-7 mm of its round at the far end; past that it is rounded, and where the round would be
  too small to be an edge (a spike's tip widened by a few millionths of a degree) the taper fails `taper-not-offset`,
  saying so. A rounded taper is followed in closed form where its wires are of lines and arcs, and shelled exactly, as any
  taper is, with a cap left open; offset whole, or shelled outwards with the arc join, it is the kernel's offset's, which
  can't move a cone at its apex.
  Sharp corners stay the default, and a taper that doesn't ask for rounded corners is built exactly as before.
- **`modeling.taper-corner-unmet`'s words suggest rounded corners** ("with rounded corners
  (ExtrudeOptions.TaperCorners = TaperCorners.Rounded), the true offset, the corner is rounded about its vertex as it
  opens and may be tapered"), where they said "drawn with the corner rounded".
- **Breaking: `Solid.ExtrudeTaper` takes two more optional parameters, `corners` and `roundedAt`.** Source that calls it
  builds as before; a caller compiled against the old signature is rebuilt.
- **An offset of a whole solid with a cone's apex among its points is checked, and its failure says why** (kernel decision
  2925, amended): the kernel's 3D offset can't move a cone at its apex with either join (a `MakeCone(5, 0, 5)`, or a
  rounded taper's rounds), and where it fails `Offset` and `Hollow` now say so rather than that another join may work;
  where it builds, its faces are checked at the thickness as a shell's are (decision 2922), and refused
  `modeling.offset-failed` where they aren't. **Behaviour change:** such an offset that was returned unchecked may now be
  refused; no other solid's offset changes.
- **A tapered `Extrude` that isn't drafted has its sides ruled exactly, each edge's to its own offset at the far end,
  where it lofted them** (kernel decisions 2927 to 2930). A line's side is a plane, an arc's a cone (along a slanted
  extrusion an oblique cone), a free-form edge's a ruled surface to its offset approximated within 1e-7 mm; corners are
  trimmed where the offsets cross at each height, and the faces share their edges, with no sewing. Of the K3c review's
  sweep of 431 tapers, the 129 built with `modeling.taper-approximate` and the 23 refused as `modeling.taper-inexact`
  (Liberation Sans's t, f and P, the half disc widening 60° over 5 to 6, the P and D widening) are now built clean,
  within 7e-8 mm of the taper's sides; the drafted tapers and the refusals before any side is built are unchanged.
  - A free-form edge makes one side face, whatever its spans.
  - The loft is kept as the fallback where a wire can't be ruled: its warning or refusal says why ("its sides couldn't
    be ruled exactly, as a free-form side would have to be carried on past its end at a corner …"). A free-form side
    isn't carried on past its end (decision 2928).
  - The record is kept: `Select.New`, `Select.Last` and "made by" answer for a ruled taper as for a drafted one, each
    side generated by its profile edge, each corner's edge by its vertex, the far cap by the profile (decision 2930). A
    taper with any wire lofted keeps none, as before.
  - A wire with no corners has its volume and far end by Steiner's formula wherever its offset doesn't fold (decision
    2929), not the kernel's offset, which can be 2e-6 of the area off.
  - The words name a ruled solid as such, not a loft; "a loft only approaches the taper's sides" is said only of one.

  **Behaviour changes, each an approximate or refused taper that is now right:** the volumes of the tapers above are the
  taper's (the Bézier arch at 20° over 4 1422.513 where its loft held 1421.579; the half disc 2781.636 where its loft held
  2752.842 and was refused). Over the sweep they allocate 11% less than their lofts did; the half disc, refused before, costs 82% more bytes and about 3.4 times the time (about 50 ms). **What a caller does:**
  nothing; `modeling.taper-approximate` and `modeling.taper-inexact` remain for the loft's fallback and the caller's
  `TaperDeviationLimit`.
- **A ruled taper shells, fillets, cuts and exports where its loft did** (kernel decision 2932, from the K3d review): a
  wire of one closed edge is ruled in two halves, so no face meets itself at a seam the kernel's offset can't shell, and
  an arc's oblique cone is smooth as a B-spline. A wire whose loft fallback fails too says why it was lofted before the
  loft's own failure. The referee works out a section with corners on its own (decision 2931), so a right ruled taper is
  no longer refused where the kernel's offset misplaces a corner (a crescent's horn, slanted).
- **New: the value `face` on `modeling.taper-approximate` and `modeling.taper-inexact` from `Extrude`**: the 0-based
  index of the face concerned among those extruded, in order, beside `wire` (kernel decision 2933). A caller tapering
  several faces at once knows whose a warning or refusal is without tapering each alone.
- **A tapered `Extrude` with lofted sides is judged by its sides, not its volume: built within the tolerance, built with a
  warning within a limit, refused past it** (kernel decision 2934; the default limit and the volume's bound are for the
  owner's ruling). The check added with `modeling.taper-inexact` compared each lofted wire's volume with its taper's. It
  refused tapers that were right (Liberation Sans's O, o and 0 at 1° over 1; a smooth closed spline at 5° and ±10° over
  4), and a volume can't see a loft whose errors either side of the taper cancel (Liberation Sans's c strays 1e-4 with
  its volume right). Each loft's sides are now measured against the taper's:
  - within Kerf.Modeling's tolerance (10⁻⁶ mm), it is built;
  - past it, within the new `ExtrudeOptions.TaperDeviationLimit` (`DefaultTaperDeviationLimit`, 0.05 mm), it is built
    with the warning `modeling.taper-approximate`, whose values `largest`, `mean`, `tolerance`, `limit`, `volume-error`
    and `wire` say how far it strays, and in which loft (the O 2.2e-5 mm, the D 2.1e-3, a Bézier arch at 20° over 4
    0.02);
  - past the limit, with its volume more than 0.1% off, or where it can't be measured, it fails with
    `modeling.taper-inexact`, now carrying `largest` and `mean` too (Liberation Sans's t, f and P, about 0.5 mm off; the
    half disc of radius 10 widening 60° over 5.5, 0.43 mm off and 1% short).

  The words give the distance in millimetres and against the tolerance, the volume's error, and why the profile was
  lofted, with advice that holds for the case. `Solid.ExtrudeTaper` takes the limit as `deviationLimit`.
  **Breaking: what a caller does:**
  - Tapers it saw refused as inexact (the D, the arch, the stretched spline) are now built with the warning: read
    `Result.Diagnostics` for `modeling.taper-approximate`, and set `TaperDeviationLimit` to the most it accepts.
  - `Operations.Extrude` now carries the warnings of the steps it took on its result, where they went to the open
    `Warnings.Capture` scopes.
  - `Solid.ExtrudeTaper` has a new optional parameter, so a caller compiled against it is rebuilt.
- **A tapered profile with holes that fails as `modeling.taper-inexact` carries the whole solid tried, not a hole's loft**
  (kernel decision 2935). The failure's shape and invalid value (`TryGetInvalid`) is the outer outline's loft cut by its
  holes'. Its message gives the profile's volumes where they are the whole solid's, then names the loft refused with that
  loft's own figures. Where they aren't (a hole reaching through the wall), or the whole can't be made (then that loft is
  carried alone), the figures are the loft's, and the error's value `wire` says which. The error carries its figures as
  `volume` and `expected`. Why the whole couldn't be made follows as its own diagnostics, with their codes.
  **What a caller does:** read the carried solid as the profile's, and the figures as the loft's where `wire` is present.
- **A tapered `Extrude` no longer needs the kernel's offset of the outline, so the tapers it refused as
  `modeling.taper-not-offset` are built right or refused truly** (kernel decisions 2936 and 2937). The outline of a wire
  with free-form sides is now followed exactly from the profile to the far end: where it changes shape, its area at each
  distance, the taper's volume and its far end are all worked out from each edge's exact offset and each corner's exact
  crossing. And a side that a sharp corner needs carried on past its end is carried on along its end's osculating circle
  (rule C): a line along itself, an arc round its circle, a free-form curve round its circle of curvature there, so a
  circle stored as a rational or a cubic Bézier tapers as the exact circle does (the cubic within its own fit) and a
  nearly tangent corner's run-on shrinks to nothing with its angle. A free-form side carried on wasn't ruled before, and
  the loft it fell back on needed the kernel's offset, which failed at every distance on most letters. Of the K3c
  review's sweep, the 163 such refusals are now built clean (142: Liberation Sans's A, B, S, a, e, s, 2, 3, 8 and most
  other letters at 1° over 1, their sides within 1e-7 mm of the taper's), refused as `modeling.taper-changes-shape` with
  a true bound (10), or refused as the new `modeling.taper-corner-unmet` (11: the p, y and 4, below). Seven random
  straight polygons the K3 review found refused at 30° are built to the review's own volumes. A rational free-form side
  is ruled within 1e-7 mm of its taper (a quarter disc stored as a rational Bézier drawn in 20° over 4 was lofted 0.19%
  short and refused `modeling.taper-inexact`). `modeling.taper-not-offset` now means only that Kerf couldn't follow the
  outline, or that a wire it couldn't rule has a loft fallback whose far wire the kernel couldn't offset.
- **A free-form side's offset folds where a convex stretch is drawn in past its radius of curvature, and is said there;
  one moved out doesn't fold** (decision 2938). The fold guard had the sign the other way round, so the blob slanted
  (−2, 3, 4) widening 15° was lofted and warned 7.9e-3 mm off for a fold it hasn't. **Behaviour changes:** that blob, and
  it widening 17° to 30°, are ruled clean; the blob narrowing 15° over 6 fails `modeling.taper-changes-shape` 4.50492
  along, where its tightest convex stretch folds; Liberation Sans's t and f widening fail where their concave stretches
  fold (0.3268 and 0.3500 out). Bounds the kernel's offset found by their corners are the same, now said as the fold
  they are (the P's hole, 1.00754 drawn in). **What a caller does:** nothing new; a taper it saw refused may now be
  built, or refused with a bound.
- **The referee measuring a taper's sides finds each point's nearest edge more surely** (decision 2937): a point beside
  a corner where short edges meet was measured to the wrong edge (Liberation Sans's b, read 0.029 mm off where it is
  2e-8), and one beside a free-form edge's end, where a second difference across the end misled the search, 0.08 mm off.
- **New: `ModelingDiagnostics.TaperCornerUnmet`, `modeling.taper-corner-unmet`** (decision 2936): a corner the taper
  opens out, whose two sides, carried on past their ends along their circles of curvature, curve away from each other
  and stop meeting, so the taper has no sharp corner there. Its words name the corner (its point on the profile) and the
  face, with the value `face` from an `Extrude`; its `bound` is the length along at which they part. **Behaviour
  changes:** Liberation Sans's p, y and 4 at 0.5° to 2° over 1, refused `taper-not-offset` before, are refused so (each
  at one sharp corner where a line meets a Bézier whose end curves tightly away: the 4 at 1° over 1 0.0586 along, moved
  1 micron); the y at 0.5° over 1 is still built, as its corner parts past the far end. Where Kerf's outline of lines
  and arcs said such a corner "loses a corner" as `taper-changes-shape`, it now says this (request 32's peanut drawn in
  45° over 1.5, 0.5 along). **What a caller does:** treat it as a refusal with a bound, as for `taper-changes-shape`: a
  shorter extrusion or a smaller taper, or the corner drawn rounded.
- **`IsInside` is right near threads and other B-spline faces, and the Booleans' checks no longer refuse a right result
  of a tapped part and its bolt** (kernel decisions 2941 and 2942; Swarf's request 43). The kernel's classifier missed a
  crossing where its line grazed a thin B-spline face, so `IsInside` of a point 0.01 into a cut thread's groove was
  true, and `Common` and `Subtract` of a plate tapped M5 and a bolt through it with a 0.1 gap failed, saying their
  results were wrong; `IsInside` is now false there, and both succeed.
- **Breaking: `IsInside` (of a solid or of a face) throws, and the hole operations fail, where the kernel can't decide
  whether a point is inside or on it** (kernel decision 2942). New: `ModelingDiagnostics.ClassificationUnknown`
  (`modeling.classification-unknown`). Where no line the kernel's classifier tries can be proved to cross the shape's
  curved faces where it does, `IsInside` throws `ModelingException` with it, naming the point, where a solid's returned
  false and a face's threw .NET's `ArithmeticException`; `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` fail
  with it in their result. Other operations may fail with the kernel's `measurement.classification-unknown` for the same
  reason. `IsValid` never throws for it: such a shape isn't valid, as its check can't vouch for it. **What a caller
  does:** where a point may lie on or very near a curved face, or the shape may be invalid, catch `ModelingException`
  around `IsInside`. Nothing in Kerf's tests reaches it.
- **A thread cut from a part in one `Subtract`, with its lead-in cone in the same cut, no longer fails** (kernel
  decision 2943; Swarf's request 44 and fault U2). A part less a screw whose faces are ruled between one-turn helices,
  with its core, bore and cone, failed "The cut's result isn't valid: Unorientable shape" at some sizes, depths and
  hands (M5 through 10 mm with no allowance; left-hand blind holes at M3, M6 and M10; every right-hand through hole
  three or four diameters deep with the cone), and a caller had to make the screw again another way or cut the cone by a
  second `Subtract`. Each now cuts first time. **What a caller does:** nothing; a retry or a second cut kept for this can go.
- **A Boolean whose clean was proved wrong no longer returns its result as made unless that is valid** (kernel decision
  2944). A sphere of radius 25, 1e-5 off a box over half of it, was cut into an invalid whole sphere (a vertex of 49.9);
  its clean was valid and proved wrong, and the result as made, which no point of the check could see past, was returned
  as a success. It is now made again, and right. **What a caller does:** nothing.
- **A cut that left a piece of its object inside one of its tools, as a solid of its own, no longer succeeds** (kernel
  decision 2945). A 20 × 20 × 8 box less an M3 screw and its core, moved 1e-6 or 2e-6 along their axis, kept a column
  of the box inside the core, 3158.163 for 3147.060, valid and with no diagnostic. It is now made again and right, with
  the warning `boolean.fuzzy-value`. **What a caller does:** nothing.
- **Holes into a part: `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`** (decisions 2946, 2947 and
  2948).
  New public API: `CutHole(part, at, radius, depth = null)`, `CutCounterBoreHole(part, at, radius, counterBoreRadius,
  counterBoreDepth, depth = null)` and `CutCounterSinkHole(part, at, radius, counterSinkRadius, counterSinkAngle, depth
  = null)`, each returning the drilled part as a `Result<Part>`; the depth comes last, and the countersink's angle has
  no default. Each location (on the part's surface, its Z out of the part, as `face.LocationAt(point)` gives) is the
  hole's start plane, square to its Z, and its axis, down its −Z; depths are measured from the start plane. The hole's
  start face is the face whose surface passes through the start and which its outline meets there, so in the mouth of an
  existing hole it is the face round the mouth. Ahead of the start plane a hole removes everything inside its outline,
  to its depth, or with none through all of the part along its axis, on past any gap or cavity. Behind it, it removes
  only what lies between the plane and the start face's surface, on its material side (the wedge of a tilted or curved
  start face, at any angle on flat, cylindrical and spherical faces, on a fillet narrower than the hole where only it
  and the faces it runs smoothly into stand behind the plane, and on a cone where nothing else stands there), so a
  hole at any angle short of along the face comes out whole, and nothing that stands proud of the face: not the far arm
  across a slot, not a boss or a riser beside the hole, even inside its mouth. On a torus or a free-form face, what
  behind the plane doesn't meet the face (a far arm) is left alone. A start on a convex edge or corner cuts
  what lies under all its faces (square to the top, the half or quarter that is there); a start in the mouth of an
  existing hole, tilted or not, enlarges or counterbores it. A counterbore needs a floor (a flat face facing the start
  within its ring) and a countersink some of its cone with the hole carrying on below it. A hole that can't be cut as
  asked fails with the new `modeling.hole-failed` (`ModelingDiagnostics.HoleFailed`), saying which hole and what to
  change: it starts inside the part, on no face's surface (saying how far off it is; so too a start level with a face
  but over a pocket wider than the hole), or in a concave corner; its Z points into the part or lies along the face; it
  would remove nothing; its head has no seat (saying how thick the material is, or that a hole as wide as the head is
  already there); its mouth runs off a curved face narrower than it (something else stands behind the start plane, or
  a face beside it rises beyond its surface), never leaving material in the mouth; it starts on a torus or a free-form
  face with some of the part behind its start plane meeting the face; it would remove all of the part; or a size is
  wrong. A hole that takes away a
  whole solid of the part, or splits one, succeeds with the new warning `modeling.hole-changed-solids`
  (`ModelingDiagnostics.HoleChangedSolids`) in its result. The result records what it made as a cut does: `Select.Last`
  gives the holes' walls and floors, `Select.New` their rims. A null location is an `ArgumentNullException` naming
  which.
- **Breaking: `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole`, `MakeCounterBoreHole`,
  `MakeCounterSinkHole`) take a depth, `double` where it was `double?` defaulting to null** (decision 2946). Given no
  depth, they always threw `ArgumentException` "No depth provided", their `Make…` twins too, though documented as going
  through "the builder's part", which Kerf doesn't have. **What to do:** code that gave a depth is unchanged; for a hole
  through a part, call `CutHole(part, [location], radius)` (or the counterbored or countersunk one) with no depth, in
  place of `part - location * new Hole(radius, depth)`. A hole cut by hand to a depth of the bounding box's diagonal
  goes on through material behind its start, as the object cuts as far above its origin as below: drilled into one arm
  of a U channel, it went through both, and a counterbore bored the far arm out at its radius.
- Tests only: `TolerantBoundaryDistanceTests` (kernel decision 2949), distances to faces built with edges whose curves
  lie off their pcurves by a known gap, against references from the pcurves' region alone: the K-30 review's flank and
  sector, square to the axis and tilted, and face–face, face–edge, vertex–face, shell–solid, compound–solid and two
  tolerant faces; and two whose tolerant edge is away from the nearest pair, which keep their allowance.
- **`Loft` of sections whose last is the first (a ring) builds where it killed the process** (kernel decision 2951; OCCT
  #1783): `Loft([slot, circle, slot, slot])`, the last the first's own object, overflowed the stack.
- **`Subtract`, `Common` and `Fuse` of nearly coincident solids are right or fail** (kernel decision 2952; OCCT #1766):
  spheres of radius 100 1e-3 apart subtracted to nothing, a success, and their common was the whole first sphere. The
  subtraction now fails with `result.invalid`, saying why; the common is the lens.
- **A Boolean whose result's tolerance grew far past its inputs' says so** (kernel decision 2955): the warning
  `boolean.tolerance-grown` in the `Result`'s `Diagnostics` of `Add`, `Subtract` and `Common` (and raised to `Warnings`
  from the others), naming both tolerances: two spheres of radius 100 1e-3 apart have a common right only to 5e-4.
- **Breaking: `Edge.TrimToLength` past the edge's end fails** (kernel decision 2970) with `measurement.length-past-end`,
  naming the length asked and the edge's: a spline gave its whole rest, shorter than asked, without a word, and a line
  or an arc ran on past the edge. Up to the end, and back to the start with a negative length, it trims as before; a
  closed circle or periodic spline may wrap round its seam, up to its whole length. `Edge.PositionAt` past 1 still gives
  the end of a spline (the full round reads it so).
- **A shell whose kernel offset comes out open says where** (kernel decision 2969): `Offset` with openings fails with
  `modeling.offset-failed` saying the shell its walls were glued into is open along so many edges and near where, with the
  kernel's `offset.shell-open`, where it said the result came out in 2 solids. The loft's chamfer by 0.05 is now ChFi3d's
  own, 740.85236, on Windows as it was on Linux and macOS (kernel decision 2964).
- **From the kernel** (decisions 2962 to 2967): meshes of bent polyline edges within their deflection, NaN and infinite
  weights refused, every crossing found by `FindIntersections` after a failed solve, cones with leaning seams meshed.
- **Breaking (loud): `Fillet` past a convex arc in a face beside its edges fails, and `MaxFillet` no longer overstates**
  (kernel decision 2974). Where an edge's loop runs round a convex arc in a flat face (a slab with rounded lobes, a box
  whose upright edges are rounded), a radius past the arc's own came back valid and wrong: upstream's trefoil slab,
  lobes of radius 10, filleted 10 to 17.75 round its top, was 68 to 1,363 mm³ low, and `MaxFillet` gave 17.75. It now
  fails with `modeling.fillet-failed` and the kernel's `fillet.too-large`, saying the most that fits, and `MaxFillet`
  gives 9.999999645, which builds right. Each run of edges is judged by its own radius, so a second radius elsewhere in
  the same call no longer hides it.
- **`Fillet` and `Chamfer` round a corner shallower than 0.1 radians** (kernel decision 2973): asked with other edges,
  such an edge was left sharp without a word; asked alone, it failed with "there are no suitable edges". A corner so
  shallow that its fillet would differ from it by under 1e-7 is still left as it is.
- **Breaking (loud): an edge `Fillet` or `Chamfer` would leave as it is fails it** (kernel decision 2972), its message
  naming it, with the kernel's `fillet.not-rounded`: an edge bounding one face only. A smooth edge (a
  rounded edge, a seam) among those asked is still left out without a word.
- **`Bounds()` says when a box falls back** (kernel decision 2977). A face whose box couldn't be had exactly (a spline
  continued past its knots through a zero of its weight, whose box is the whole space; a surface that can't be evaluated
  where its box is read) raises the warning `measurement.box-fallback`, the box a coarser enclosure that still holds it.
- **Breaking: `Operations.BoundingBox` returns `Result<ModelShape>`,** a failure with the new
  `modeling.box-not-finite` (`ModelingDiagnostics.BoxNotFinite`), naming the shape, where a shape's box fell back to the
  whole space (kernel decision 2977; decisions 2831 and 2840 made the operations that can fail return results, and a
  valid part can now give one). It built a solid of the box whatever it was, 2e100 across for one that is the whole
  space. A shape whose geometry is unbounded (a face on a whole plane) still throws `ArgumentException`, as misuse.
  **What a caller does:** read the result (`.Value` where the shapes are known to be bounded, or `TryGetValue`).
- **Breaking: `Solid.MakeLoft`, `Shell.MakeLoft` and `Operations.Loft` of a ring whose sections the loft matches
  mirror-wise fail with `construction.loft-folds` on every platform** (kernel decision 2989), where on Windows a ruled
  ring of five hexagons came back valid with a fifth of its volume. A loft refused before is refused as before, with
  the same code: sections in one plane still fail `construction.no-volume`. **What a caller does:** as for any folded
  loft.
- **An approximation kept past its tolerance where the kernel had no operation watching fails with
  `geometry.conversion-inexact`** (kernel decision 2990), a `ModelingException`, where an `InvalidOperationException` from
  the kernel could have escaped.
- **Breaking: `Wire.Stitch` fails where an edge doesn't meet the wire so far, where it left the edge out** (kernel
  decision 3000). It adds this wire's edges, then the other's, one by one through the kernel's `Wire.FromEdges`, which
  left out an edge that didn't meet the wire built so far and went on, so a wire whose first edge lay away from this one
  was stitched on without it. It now throws `ModelingException` carrying the kernel's `construction.disconnected-wire`,
  which names the edge by its index among the two wires' edges and says how far its ends are from the wire's open ends.
  A face's and a loft's wires that Kerf.Modeling builds the same way (a controlled loft's faces and caps, a ruled taper's
  caps and sides) fail the same way rather than come out with an edge missing; their edges meet in order, so they are
  unchanged. **What a caller does:** nothing, if each edge meets the wire before it; otherwise use `Wire.Make` with the edges,
  which takes them in any order.
- **Breaking: `Importers.ImportStep` and `ImportStepAsync` fail where nothing is read** (the kernel's decision 3001;
  the owner's ruling of 7 December 2026). STEP data that parses but gives no shape (no product or shape representation,
  every entity of a type Kerf doesn't support, or every part lost to entities that couldn't be read) fails with
  `exchange.nothing-done` (the kernel's `Step.NothingDone`), "Could not import <name>: Nothing was read: " and why, with
  the reader's warnings beside it, where it was an empty `Assembly`, a success. An import that gives some shapes and
  leaves others out still succeeds with `exchange.entity-skipped`.

## 0.9.0

- **Wrong results fixed:** a `Cut` of a long threaded part could keep material as a success (OCCT #1671); `Thicken`
  past a curved face's centre gave a wrong solid and now fails saying the most that fits (Swarf's request 11);
  `ProjectLines` drew some outlines doubling back (#1699) and some edges visible behind the part (#575).
- **`Select.New` and `Select.Last`** answer for extrusions, revolutions, offsets, mirrors and the objects.
- **Failures in place of throws or empty successes:** an extrusion of nothing, a fillet of mixed dimensions, edges of
  another copy, a loop touching itself, an offset the kernel can't make (Swarf's request 12), each with its own code.
- **Breaking:** `Select.New` and `Select.Last` on an object with no record select nothing with `modeling.no-history`,
  where they threw; `Extrude`, `Revolve`, `Sweep` and `Thicken` of nothing fail, where they gave an empty part.


- **Fillets and chamfers next to curved faces, and Booleans, allocate less,** with the same results: the shaft gauge's
  chamfer of 96 rims 54% less, the gauge built whole 4% less, the enclosure 1.5% less (kernel decisions 2570 to
  2573).
- **`Chamfer` at a limit builds at corners of three edges that aren't square, where OCCT fills the corner with a
  plane,** as below the limit: a hexagonal prism of radius 5 and height 8 chamfered at a top corner by 5 (333.364334) or
  on every edge by 2.5 (276.149726), a pentagonal prism likewise, a square pyramid's base corner, a tapered box's top
  corner and every edge. They failed, saying the case can't be built yet. A triangular prism's corner, which OCCT fills
  with a curved surface, still fails so (kernel decisions 2628 to 2630).
- **Fillets round a re-entrant corner build about a third quicker on 4 processors,** with the same results to the bit:
  where two straight edges meet round the inner corner of a plane (an L's top loop), Kerf builds the fillet itself
  (decision 2559), and its two Booleans now run in parallel. An L's top loop at 1 took 79 ms and now 51 on 4
  processors, for 2% to 5% more bytes; on 1 processor nothing changes. The same holds where Kerf builds corners and
  slanted ends once ChFi3d has failed (kernel decisions 2639 to 2642).
- **`MakeFace` on a loop that touches itself fails saying where, with the new `modeling.loop-touches-itself`**
  (`ModelingDiagnostics.LoopTouchesItself`). Two triangles meeting at a corner, given as one polyline or two, or a
  notch whose tip reaches the far side, failed with "fix face failed: The fixed face isn't valid: Bad orientation of
  subshape"; now "MakeFace makes one face from one closed loop, and this loop touches itself at (0, 0, 0), so it bounds
  no single face. Use MakeRegions for a face for each region it encloses.", the loop's edges as the error's shapes.
  `MakeRegions` gives the two triangles. A triangle inside a square sharing one of its corners is still one face, the
  square less the triangle (kernel decision 2631).
- **An `Offset` that the kernel leaves without a shape fails with `modeling.offset-failed`**, the kernel's
  `offset.failed` ("it made no shape") after it, where it failed with `engine.null-object` ("something needed is
  missing: the shape is null"): a cylinder offset inwards by its radius or more, a box with a hole offset outwards past
  the hole's radius (kernel decision 2634).
- **`Thicken` refuses a curved face thickened past the centre it curves about, saying the most that fits, where it
  gave a wrong solid without a word** (Swarf's request 11). A cylinder of radius 5, its round face thickened by −6, was
  the tube of −4, valid; now it fails with `modeling.thicken-failed` (the kernel's `offset.too-large` after it): "thicken
  failed: The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where
  it closes up on its axis." The same for a hole's wall thickened into the hole, spheres, a torus's tube (its minor
  radius) and inside (R − r, outwards), a cone towards its axis (past its narrow end's radius over the cosine of its
  half-angle), and freeform faces past the tightest bend found on them. `Offset` with `Openings` (a shell) or of a solid
  that keeps a face moved past its centre, as a cylinder hollowed inwards by 6 did (772.8, valid), fails with
  `offset.too-large`, carrying the shape; a rounded box offset inwards past its edges' radius builds as before. Within
  1e-7 of a cylinder's, sphere's or tube's radius is now at it, and refused (kernel decisions 2578 to 2584).
- **A `Cut` of a long threaded part no longer leaves material behind as a success** (OCCT #1671). A rod with a thread
  swept along 17 to 18 turns of a helix, its flats cut along it, could keep one flat's material, a success, with its
  `Common` half what it should be; at other phases it failed. The kernel's section of the rod's cylinder with the
  thread's flanks was walked with steps too long for so long a face, and now isn't, so every phase's cut and common are
  right (kernel decision 2653).
- **A Boolean's clean no longer leaves joined spline edges further from their faces than their tolerance**, which only
  `Validate` with `Exact` saw: each joined edge's tolerance now covers its distance from its faces (kernel decision
  2654).
- **A hidden-line outline no longer runs back on itself or leaves its face** (OCCT #1699): a spline the exact method
  fitted to an outline is now the polyline through the outline's walked points where the spline doubled back or left
  them (kernel decision 2647).
- **`DrawingOptions.CheckVisibility`** (off by default) checks a drawing from `ProjectLines` by sight lines and makes
  it a failure, `drawing.visibility-wrong`, carrying the drawing, where a line is drawn visible behind the part or
  hidden with nothing in front; the guide's drawing section says how (kernel decisions 2648 to 2652).
- **The kernel's distance between edges now gives each place the minimum is reached** (OCCT #305, kernel decision
  2643): two edges on offset ellipse arcs that cross twice had only one crossing among its solutions. `Distance`,
  `DistanceTo`, `ClosestPoints` and `DistanceToWithClosestPoints` read its value and first solution, which are as they
  were; the places that were missing come after it, in the kernel's `DistanceResult.Solutions`.
- **`Select.New` and `Select.Last` answer for extrusions, revolutions, a solid's offset, mirrors and the objects, and no
  longer throw** (Swarf's request for a "made by this operation" rule). `Extrude` (one way, both ways and up to a face),
  `Revolve`, `Offset` of a solid with no openings and `Mirror` now keep the kernel's record of what they did in
  `History`, as the Booleans, `Fillet`, `Chamfer`, `Draft` and `Loft` did: `Extrude(new Rectangle(10, 20), 5).Value
  .Faces(Select.New)` is the four sides and the top, not the profile; a revolution's start is a copy of its profile, so
  isn't new; a mirror makes nothing new, each face being one of its input's mirrored (`History.Modified`). The objects
  (`Box`, `Rectangle`, `Line` and the rest) record that everything in them is new.
- **Breaking: `Select.New` and `Select.Last` on an object with no record select nothing, with the new warning
  `modeling.no-history` (`ModelingDiagnostics.NoHistory`), where they threw `InvalidOperationException`.** The empty
  list then means "unknown", not "none": check `History`, which is null for those objects. A tapered `Extrude`,
  `Sweep`, `Thicken`, `Offset` with openings or of a sketch or curve, and a `Loft` with `clean: false` still record
  nothing, as their kernel algorithms keep parts of the input as copies they don't name, which would be called new.
- **`Extrude`, `Revolve`, `Sweep` and `Thicken` of something with no faces fail, where they gave an empty part as a
  success** (Swarf's request 12). **A behaviour change:** a sketch holding only a point, extruded by 5, was a success of
  volume 0 with no diagnostic; it now fails with the new `modeling.no-faces` (`ModelingDiagnostics.NoFaces`): "There's
  nothing to extrude: no faces were given, only 1 vertex.", carrying the vertex. The same for a curve given to
  `Extrude` or `Thicken`, and for points given to `Revolve` or `Sweep` (a curve still sweeps into a face). `Loft` with
  such a section fails the same way ("There's nothing to loft through: section 2 of 2 has no faces, only 1 vertex."),
  where it threw `ArgumentException` "More than one wire is required". Nothing at all (an empty sketch, no faces in a
  list) still gives an empty part, and a sketch's faces with loose points beside them extrude as before, the points
  left out.
- **A fillet or chamfer of a shape that mixes dimensions fails, where it threw `ArgumentException` "Invalid object
  dimension"** (Swarf's request 12): the corners of a sketch's faces with a loose point beside them fail with the new
  `modeling.mixed-dimensions` (`ModelingDiagnostics.MixedDimensions`), "Can't fillet a shape that mixes 1 face with 1
  vertex: a fillet works on shapes of one dimension. Fillet the faces on their own.", carrying the point; a sketch of
  points alone fails with `modeling.no-faces`.
- **Edges or faces from another copy of the part fail with the new `modeling.foreign-selection`
  (`ModelingDiagnostics.ForeignSelection`), carrying them.** `Chamfer` threw `InvalidOperationException` "Sequence
  contains no elements"; it now fails with "The 12 edges to chamfer aren't the shape's own: they were taken from
  another shape, or from another copy of this one. Select them from the shape itself.", and the same for a reference
  face. **Behaviour changes:** `Fillet` failed with `kernel.invalid-argument`, "operation failed: An edge isn't one of
  the shape's.", and now fails with this code and message (the shape's own `Fillet` method throws `ModelingException`,
  an `InvalidOperationException`, where it threw an `ArgumentException`); `Draft` threw `ArgumentException` "All faces
  must share the same topological parent (a Solid)", and now fails; and `Offset` with an opening that isn't a face of
  the objects offset, which it left out without a word (a box offset by −1 came back closed, 512 where it should have
  been open, 424), now fails.
## 0.8.0

- **`Fillet` and `Chamfer` at their limiting sizes,** as a novice expects: a cube filleted 5 on every edge is a ball, and
  chamfered 5 an octahedron; a cylinder's rims chamfered to its radius are a bicone. The limit a refusal states is the
  real one, and a size within tolerance of it is the limit.
- **Constrained sketches:** Kerf.Sketching 0.8.0, released with Kerf, solves sketches of points, lines, circles and
  arcs; the guide's new section 10 shows it, feeding `MakeFace` and `MakeRegions`.
- **Breaking:** the package carries IL only; a fillet round a re-entrant corner that was wrong now rolls round it, or
  fails.


- **The guide has a section on constrained sketches** (section 10; Common mistakes and Coming from build123d are now 11
  and 12): Kerf.Sketching, the 2D constraint solver in a package of its own, and how its solutions become faces with
  `MakeFace` and `MakeRegions`. build123d has no solver; `name-map.md` says so.
- **`Chamfer` at its limit, within tolerance either way, is the limit, as `Fillet` is:** a cylinder of 5 by 10 with its
  top rim chamfered 5 + 1e-9 is the same cone on a cylinder as at 5, where it failed, and 10 − 1e-9 on one edge of a
  10 mm cube is half the cube. A length a hair short of a limit that can't be built yet now fails as the limit does,
  where it built a sliver face 1e-9 wide (the kernel's decision 2523). **What a chamfer too large says fits is the real
  limit:** on a cylinder of 5 by 4, 20 on its top rim said 5, and then 4 at 5; it now says 4 at once, and 2 for both
  rims, as `Fillet` does (decision 2524). Guide: section 5.
- **Breaking: the package carries IL only,** in `lib/net10.0`, the same file on every platform, and no longer the
  ReadyToRun build for Windows x64 in `runtimes/win-x64/lib/net10.0`: the third change to its layout in three releases.
  No code changes, but a fresh process compiles Kerf with the JIT as it goes, so its first operations are slower on
  Windows x64. **An application that wants faster startup sets `PublishReadyToRun` when it publishes**
  (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`), which compiles Kerf ahead of time with it. The kernel's
  CHANGELOG says more (its decision 2537).
- **`Chamfer` at its limit where faces close to a point or a line is built** on boxes, prisms and other convex solids
  of flat faces, one length on both faces: a 10 mm cube's every edge at 5 is an octahedron (166.667), its top loop at 5
  a pyramid on a box (666.667), two or three edges at a corner at 10 the rest past those planes, where all of these
  failed; checked by their volume, and the same within the tolerance either way (the kernel's decision 2554).
  **`MaxChamfer` and the limit a failure states are right on flat faces that aren't four-sided:** a hexagonal prism's top
  closes to its centre at its apothem, 4.330127019 for a radius of 5, where 8, its sides' height, was said; past it,
  `Chamfer` refuses at once, "the most that fits is 4.330127019, where its edge on a face beside them closes to a
  point" (decision 2555). Guide: section 5.
- **`Fillet` and `Chamfer` at their limits on prisms whose faces don't meet at right angles** (hexagonal, triangular,
  pentagonal prisms, wedges): the limit now counts a face that's a convex polygon, used up where the contact lines of the
  edges on it leave nothing of it, so a hexagonal prism's top loop says 4.330127019, its apothem, where it said 8, and a
  triangle's top its inradius; `MaxFillet`, `MaxChamfer` and the failures say so. At the limit they're built: the top loop
  to a point, every edge of a triangular prism to a capsule, three edges at a corner, one top edge, and chamfers on edges
  apart. **Changes a result that worked:** the hexagon's top at 4.4, built with no top face left, is refused (the kernel's
  decisions 2560 and 2561). Guide: section 5.
- **`Fillet` and `Chamfer` on two edges that meet at a corner at different angles** (an upright and a top edge of a
  hexagonal prism), where OCCT's corner comes out wrong, from 4.33 on a prism of radius 5: they returned a valid but wrong
  part, and now the chamfer is built from its planes and the fillet fails, saying so (the kernel's decision 2562).
- **`Chamfer` at a rim's limit is built, as `Fillet` is:** a cylinder of 5 by 4 with its top rim chamfered 4, or both rims
  at 2, both rims of a cylinder of 5 by 10 at 5 (two cones), a hole's or a boss's rims where they use up its wall, where
  each said it couldn't be built yet. **Convex and concave edges at a limit together** are built too, fillets and
  chamfers: a blind hole's top and floor, a boss's top and root, an L's upright edges; and **`Fillet` on a hole's rims
  with a plate's other edges**, every edge of a plate with a hole at half its thickness. Each is checked against its
  volume by Pappus or its section (the kernel's decision 2556). **An arm of a face that isn't four-sided is a width:**
  an L's top loop, its arms 6 wide, says the most that fits is 3, where it said 8, and builds at 3 (decision 2557). A
  chamfer past a face's width that came out broken says what fits (decision 2558). **Fixes a wrong result:** a fillet round a
  re-entrant corner, as an L's top loop at its inner corner, was valid and wrong in 0.7.0, mitred where the ball pivots:
  an L 20 by 20, arms 6 wide, 8 tall, its top loop at 1 was 1615.215334 and is now 1615.235908; such a corner costs some
  twenty times the bytes for now. Where Kerf can't build such a corner (radii that differ there), `Fillet` now fails
  naming it, where it returned the mitre (decision 2559). A hexagonal prism's top loop fillet fits its apothem, as its
  chamfer does (decision 2557). Guide: section 5.
## 0.7.0

- **New:** `MakeRegions`, a face for every bounded region of any curves in a plane, as Fusion's profiles;
  `Selector.For` for a set of picks, its suggestions ranked by total cost.
- **Wrong is loud:** `MakeFace` fails with `modeling.curves-left-out` where it kept the first loop and dropped the rest
  of the curves, whatever their order; a 1D fillet or chamfer of a curve of several pieces keeps them all; a chamfer
  that can't end where its faces meet smoothly says so (`fillet.tangent-end`).
- **Everywhere:** the package loads on Linux and macOS, runs under WebAssembly AOT, and uses threads in a browser that
  has them (see the kernel's CHANGELOG).
- **Breaking:** `MakeFace` throws where it silently dropped curves; `Selector.For` orders its suggestions by cost and
  refuses a `count` below 1.

- **Selectors for several picks:** `Selector.For(shape, picked)` takes a set of faces, edges or vertices, all of one
  kind, and finds selectors that select exactly that set, such as a box's four top edges giving
  `Edges().GroupBy(Axis.Z).Last()` (Swarf's request 7). Each is applied to the shape before it is returned.
- **`Selector.For` orders its suggestions differently:** by total cost rather than fewest steps first, each step costing
  4 plus its move's (0 for a group at an end of an axis, 1 for a filter, 2 for the smallest or largest of a measure, 5
  and more for a group further in, 12 for the distance from the origin; the API docs give the rule). So two end groups
  come before one inner group: a circle on a boss's top gives `Edges().GroupBy(Axis.Z).Last().GroupBy(Axis.X).First()`
  where it gave `Edges().GroupBy(Axis.X)[5]`, and the circle at a boss's foot
  `Edges().Where(GeomType.Circle).GroupBy(Axis.Z).First()` where it gave `Edges().GroupBy(ShapeKey.Distance).First()`.
  A `count` below 1 or a negative `maxSteps` now throws `ArgumentOutOfRangeException`, where a `count` of 0 returned
  every selector found.
- **The package loads on Linux and macOS:** from 0.3.0 to 0.6.0 its assembly, like the kernel's, was precompiled for
  Windows x64 alone and threw `BadImageFormatException` elsewhere. It now carries IL in `lib/net10.0` and the Windows
  x64 build in `runtimes/win-x64/lib/net10.0`; the kernel's CHANGELOG says more.
- **A chamfer of edges that run into fillets fails saying why, and no longer throws** (kernel decision 2467; Swarf's requests 4 and 5): `Chamfer` of a box's vertical edges after its top edges were filleted, where each chamfer runs on up the mitre between two fillets to where the faces meet smoothly, fails with `modeling.chamfer-failed`, naming the vertex and how many more, saying another length is unlikely to help and to chamfer before filleting, and the kernel's `fillet.tangent-end` among the diagnostics, where it said "try a smaller length"; at 0.2 it threw `InvalidOperationException: Sequence contains no elements`. The lengths that built (0.5 and 0.6 there) are unchanged.
- **Kerf.Modeling runs under WebAssembly AOT** (`RunAOTCompilation=true` on browser-wasm), with the desktop's results,
  about 4 to 7 times quicker than under the interpreter; 0.6.0 failed there at the first Boolean or fillet. See the
  kernel's CHANGELOG.
- **Breaking: `MakeFace` fails when a curve it was given isn't part of its face** (decision 2471; Swarf's request 8): a line across the loop, a tail, a second closed curve or a second loop were dropped silently, as build123d's `make_face` does; `MakeFace` now throws `ModelingException` with `modeling.curves-left-out` (`ModelingDiagnostics.CurvesLeftOut`), saying how many edges were left out and where the first is, the edges as the error's shapes. It makes one face from one closed loop: for faces from any set of curves use `MakeRegions`. The result no longer depends on the order the curves come in (a tail before the loop threw "Face can only be created with closed wires"), an edge given twice or lying along the loop isn't left out, and input with no closed loop still throws that `ArgumentException`. Where every edge is used, the face is as before.
- **A 1D fillet or chamfer of a curve of several pieces keeps them all** (decision 2471): `Fillet` and `Chamfer` of vertices of a `Curve` whose edges make more than one wire edited the first wire and dropped the rest, and failed for a vertex on another; each piece is now edited at its own vertices.
- **New: `MakeRegions(curves, plane)`,** a face for every bounded region of curves in one plane, as Fusion's profiles:
  curves open or closed, crossing, overlapping, dividing one another or with tails; closed curves inside a region as
  faces and holes; the faces in a stable order (by area, largest first, then position). Curves that enclose nothing are
  left out with the warning `modeling.curves-enclose-nothing`; curves off the plane fail with
  `modeling.regions-not-planar`, and curves that enclose nothing at all with `modeling.no-regions` (the guide's section 3;
  decision 2472).
- **Threads in the browser:** meshing and the Booleans use threads in a WebAssembly application built with
  `WasmEnableThreads`, found at run time, with the same results; a synchronous `[JSExport]` call runs them on its own
  thread. The guide's section 9 says what the page needs (decisions 2474 to 2478).

## 0.6.0

- **No silent wrong result Kerf knows of:** a Boolean proved wrong is made again before it fails, and one whose faces
  don't close fails; `Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and
  B-spline faces, or throw `ModelingException` with `measurement.unconfirmed`; a 2D offset that crosses itself, is open
  or lies on the wrong side fails; `ImportStep` warns of invalid faces and of entities it left out.
- **More fillets and chamfers build:** fillets whose radius changes along the edge, on the true rolling-ball surface;
  every edge of crossing cylinders and equal tees; chamfers on B-spline faces, at corners of mixed edges, and on lofts;
  `ChamferOptions.TimeLimit` per call.
- **Parallel volumes, as a caller chooses**, and `IsInside` reusing a part's classifier point by point.
- **Speed:** fillets and chamfers of every edge about a third quicker, Booleans a little quicker with 10% fewer bytes,
  a user's shaft gauges 36% quicker with half the bytes; the checks make the users' enclosures 14% slower than 0.5.0
  (2.2 to 2.5 s).
- **Breaking:** an assembly placed with a scale imports as its parts scaled, as the kernel's `Moved` and `Located` now
  refuse a scale; a measure that can't be confirmed throws; some operations that gave a wrong success now fail.

- **A 2D offset left open, or on the wrong side of its wire, fails** (kernel decisions 2442, 2443): `Offset2D` of a closed wire inwards that gave a wire left open at a vertex, marked closed, now fails, as does one whose loop lies on the other side of the wire than asked (a wire whose edges aren't in order, offset inwards past its width), with the kernel's `offset.wrong-side` and the point, where both were returned as successes.
- **A STEP import reports invalid slivers** (kernel decision 2427): faces bounded by two edges or fewer are among those an import checks, so invalid slivers come with `exchange.invalid-face`, where they came silently.
- **A 2D offset that crosses itself fails, saying where** (kernel decisions 2422, 2423): `Offset2D` of a wire or face whose parallel crosses itself, or one of whose loops crosses another, now fails, the kernel's `offset.crosses-itself` among its diagnostics with the point, where it returned the crossing wire; one not at its distance from the wire carries `offset.not-at-distance`.
- **A cut that removed nothing is no longer passed by its result's tolerance** (kernel decision 2433): the cuts of OCCT #1496's tubes bent at 24 and 24.5, a success that removed nothing, now fail with `The cut's result is wrong: it removed nothing, ...`.
- **The common of two swept tubes whose bends differ is right** (kernel decision 2429): OCCT #1496's tubes, an annulus swept along corners filleted at 24 and 30, had a common larger than either tube, a success; it's now 18541.24, matching both cuts, and several other commons, cuts and fuses of such tubes that failed or were wrong are right or fail. The two cuts of tubes bent at 24 and 24.5, which remove nothing, now fail (kernel decision 2433).
- **A point outside a part's thread is outside it, and an assembly placed with a scale imports as its parts scaled** (kernel decisions 2452, 2453): see the kernel's CHANGELOG. `ImportStep` of an assembly whose placement has a scale gives one shape of its parts, the scale made part of their geometry, where the kernel no longer takes a scaled placement.
- **STEP import, distances and exact outlines that were wrong and a success are right** (kernel decisions 2446 to 2448): see the kernel's CHANGELOG. A STEP patch on a sphere or a torus whose outer boundary runs clockwise is the patch, not the rest of the surface; the distance between disjoint solids is never 0 because a point outside one's box read inside it; an exact projection of a loft through splines of many points has both its silhouettes. Nothing to change in a caller.
- **`Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and B-spline faces, or fail saying so** (kernel decisions 2455 to 2458): they could be off by up to 1.5e-3 with no sign (an offset's volume; a thick sweep's area 3e-5). Each such face is now confirmed by a finer integration; a figure that can't be confirmed throws a `ModelingException` with `measurement.unconfirmed`, naming the face, and a Boolean whose check needs it fails with that code (kernel decision 2460). On swept and B-spline parts a measure costs up to about 2.8 times what it did, on the users' parts about 1.7 times.
- **`sweep` says why where it threw** (kernel decisions 2357, 2358): a sweep of a profile whose tolerance is larger than the profile (a FreeCAD file's vertex of tolerance 2e8) now fails naming the tolerance, and a right or round corner too tight for a thin profile fails naming the corner and saying the transformed transition can sweep it, where both reported only OCCT's internal error.
- **`Chamfer` along an edge that isn't smooth is at the distance asked on small parts too, and builds round a small solid with curved edges where it failed** (kernel decisions 2318 to 2326): OCCT keeps such a chamfer's distance from a smoothed copy of the edge, which on a part 0.3 across put a chamfer of 0.01 at 0.0104 to 0.0147, returned as a success, and it failed where such chamfers met. The chamfer is now built along the edge itself, or fails if it can't be held to its distance; where the chamfers meet, the kernel's own construction builds them and proves the solid by volume, in 11 to 15 s. A chamfer in which the chamfers have taken one of each other's contacts away is now always a failure.
- **A Boolean that lost part of an input, valid and inside every rule of volume, is caught and made again** (kernel decisions 2345 to 2348): see the kernel's CHANGELOG; nothing to change in a caller. A fuse like OCCT #344's, which returned a part 6% short, now returns the right one with the warning `boolean.other-way-round`.
- **A Boolean whose first result is wrong or invalid near a touch succeeds more often, and comes out closed more often** (kernel decisions 2361 to 2369): one proved wrong is also made with each crossing near a vertex given a vertex of its own (warning `boolean.crossings-apart`), and one that isn't valid is made again the same ways as a wrong one before it fails. Twelve Booleans of equal cylinders that failed within 3e-4 of a touch now succeed, each right; nothing that succeeded fails. The clean no longer opens a face's boundary inside a wide vertex.
- **`Chamfer` of an edge between two flat faces of a solid, ending where an earlier chamfer's face rises out of one of them, now builds** (kernel decisions 2235 to 2237): OCCT fails at that corner; the result is checked at its distances and by its volume.
- **`Fillet` on a rim whose arcs end on a rib, beside a bore or on a cone, and on edges that end on a seam running to a
  cone's apex, on a sphere or on a cylinder cut through its end, now builds where it failed or was wrong** (kernel
  decisions 2243 to 2248); a fillet that still fails on a seam says so.
- **Booleans of solids that nearly touch come out with closed faces far more often** (kernel decisions 2285 to 2290): see the kernel's CHANGELOG; nothing to change in a caller. A few that failed as invalid, a few parts in 1e11 of a large cylinder's radius past a touch, now succeed.
- **A clean can't make a wrong Boolean pass** (kernel decision 2277): the check of a Boolean's volume measures against the result's own tolerance, and the clean could raise it (to 236 on a cylinder of radius 50000) until nothing could be proved, so a cut that removed nothing was returned as a success, 74% out. Where the clean at least doubles the tolerance, the result as made is checked too.
- **Booleans of solids that nearly touch come out with closed faces more often** (kernel decision 2276): see the kernel's CHANGELOG; nothing to change in a caller.
- **A Boolean's clean merges faces of a sphere held on two frames turned about one axis** (kernel decision 2262; OCCT #1573): halves of a spherical cap from a sphere and the same sphere turned came out as three or four faces; they are now one.
- **`Volume` and `Area` are right across a gap that a vertex covers** (kernel decisions 2257, 2258): a Boolean of surfaces that nearly touch can leave one vertex over two crossing points, and each face's boundary open between them by the vertex's width. The part is valid, but its volume was read short or long by the gap: a cylinder less an equal one crossing 3e-7 from a touch was 1e-5 out at radius 500, 2e-4 at radius 5 and 6e-4 at radius 0.5, with no warning. Volumes, areas and centres of mass are now read across such a gap; over 2,034 such Booleans at radii 0.5 to 50,000 none is more than 8.2e-8 out. A Boolean whose faces are open only inside a vertex's tolerance no longer fails as one "whose faces don't close": 25 of those did, each right.
- **`Importers.ImportStep` warns of faces it read invalid** (the kernel's decisions 2313 to 2315): the kernel's reader checks the faces its healing changed and those with a vertex off its edge's curve, and an invalid one is a warning in the result's `Diagnostics`, `exchange.invalid-face` (the kernel's `Step.InvalidFace`), naming the STEP faces; the import still succeeds. Refuse a result with that warning if an invalid face is no use to you. A file that loses everything to entities that couldn't be read says, in `exchange.entity-skipped`'s message, that the model is empty.
- **`Importers.ImportStep` says when it had to leave entities out** (the kernel's decision 2308): a STEP file with a reference to something that isn't in it, or an entity that couldn't be translated, imported as a success with those parts missing and nothing said. The result's `Diagnostics` now carry the kernel's warning `exchange.entity-skipped`, with the entities' identifiers, from `ImportStep` and `ImportStepAsync`.
- **STEP imports that came back with invalid faces read right** (kernel decisions 2305, 2306, 2309): a cylinder's or cone's face whose bound has a step in it (two invalid faces for one), a strip 0.001 wide between two lines that share their vertices (a face of no area), and tessellated faces given as triangle strips or fans (wound inside out).
- **A Boolean whose result is scraps fails even where the scraps have large tolerances** (kernel decision 2311): the kernel's check of a result's volume let its own tolerances widen the margin without limit.
- **`Clean` merges faces of one curved surface whose shared edge has curves on them a little apart, inside its tolerance** (the kernel's decision 2292): three faces of one cone that stayed three, and merged after a STEP round trip, are now one.
- **A 2D offset whose medial axis loops fails over at once** (kernel decisions 2220 to 2222): `Offset` of a wire or
  face inwards past its curves' bends could spend seconds and gigabytes in the kernel before giving the same result (7.4
  s and 22.4 GB for a wire of 36 B-splines, now 0.05 s and 46 MB). Results are unchanged.
- **A Boolean whose result's faces don't close is made again, and fails if nothing closes it** (kernel decisions 2224 to 2226, 2228, 2229): the kernel's new checks of commons and cuts run on what comes out of the clean, as its other checks do. Where the faces of a near-touching result don't close, its volume depends on where it's measured from; the Boolean is made again (the other way round, then with a fuzzy value), and where that fails too it fails as any wrong result does (`Cut`, `Fuse`, `Intersect` and the operators throw; `Add`, `Subtract` and `Common` give the failure). A Boolean made again with a fuzzy value is now checked at the fuzzy value asked for, not the one it was made with, so a cut that removed nothing of a tool partly inside the part, which passed made again, now fails. Two cylinders of radius 5000 crossing just past a touch gave a common 1.4e-4 short; it now comes out right.
- **`Chamfer`'s time limit is set per call: `ChamferOptions.TimeLimit`** (kernel decisions 2185, 2186): the time the
  kernel's own construction may take where OCCT's chamfer fails, a `TimeSpan`, 20 s by default as before; any positive
  time up to 49 days raises or lowers it, and `Timeout.InfiniteTimeSpan` turns it off. Zero, a negative time or one over
  49 days is refused (`ArgumentOutOfRangeException`). It's wall-clock time, so the same chamfer can build on a quiet
  machine and fail at the limit on a busy one; the failure now says the limit used and how to change it (the guide's
  section 5).
- **`Fillet` of every edge of two crossing cylinders now builds** (kernel decisions 2193 to 2195): where a cylinder's rim is cut into arcs by a branch, OCCT fails at the four corners; Kerf rounds the rim first and then the branch's edges, which run on over the rim's rounding, and checks the result by the ball, failing it if that doesn't hold. 401 of 401 branch radii from 0.5 to 4.9 build, where none did.
- **`Chamfer` at a corner of convex and concave edges, where a chamfer along a wall's foot runs on past the walls' convex edge, now builds** (kernel decisions 2198, 2199): the chamfer ends against the other wall and the chamfer made before at its foot; OCCT fails there.
- **`Fillet` across a cylinder of exactly its radius, as a block's rounded corners with its foot filleted at their
  radius, now builds** (kernel decisions 2166 to 2168): the ball can't roll there, so the fillet is a piece of a
  sphere, which OCCT can't build; Kerf builds it and checks it by the ball and its volume, failing it if they don't hold.
- **A chamfer OCCT can't build on B-spline faces is now built, in about 14 s, with a limit of 20 s** (kernel decisions 2175 to 2179): the loft from a square to a circle with every edge chamfered, now builds at 544 of the 1,006 lengths it failed at, in 12 s on average; 227 (all those below about 0.016 among them) stop at the limit. Past the limit `Chamfer` fails with `modeling.chamfer-failed`, saying it couldn't be built within its time limit, with the kernel's `fillet.time-limit` and OCCT's own failure among its diagnostics. Chamfers that worked are unchanged.
- **`Chamfer` on a loft's B-spline faces now builds at lengths near 0.01 too, in about 11 s** (kernel decisions 2182, 2183): the loft from a square to a circle, every edge chamfered, at 0.01 to 0.014, where it failed at the 20 s limit. A Boolean with an edge lying close beside a B-spline face, without touching it, no longer takes seconds or minutes over that edge.
- **`Fillet` of constant radius now lies on the true rolling-ball surface** (kernel decisions 2156, 2158, 2162):
  OCCT's sections put it off by up to 2.4% of the radius, so volumes and areas move slightly (most by under 1e-4,
  fillets on a cone's sector by about 1.4%). A fillet no ball of its radius fits now fails rather than returning a
  surface off the ball.
- **`Fillet` where two cylinders meet and turn tangent, as in an equal tee, now builds** (kernel decision 2133):
  a branch of the same radius through a cylinder, filleted where they meet, failed at about one radius in five,
  mostly below 0.1; it now builds at every radius tried, each result checked by rolling the ball over it.
- **`Offset` of a loft from a square to a circle, outwards, now works** (kernel decision 2129): it failed at every
  distance, "Bad orientation of subshape", as round joins made a face of no area at each corner where the side faces are
  tangent, through `Offset` and `Offset3D` alike.
- **A fillet whose face narrows to a point between two of its edges is built** (kernel decision 2131): a fillet
  whose line just reaches a notch's deepest point, or along an edge whose faces are tangent at a point, was a
  `fillet.self-intersecting` failure, at some radii only in the second case; it's now built, its face in two meeting
  at that point.
- **A fillet or chamfer whose edges meet, or run along each other, fails** (kernel decision 2125): `Fillet` and `Chamfer`
  return the kernel's `fillet.self-intersecting` error, carrying the shape (`TryGetInvalid`) and naming the edges, the
  shorthand throws it with the advice to try a smaller radius, and `MaxFillet` stops below such a radius. OCCT #1570's
  part filleted at 5.5 is the case; at 5 it's clean.
- **`IsInside` classifies a point once, not twice, and asked point by point of one part reuses its classifier** (kernel
  decisions 2110 and 2111): the same answers, a fraction of the time and memory when many points are asked.
- **A Boolean proved wrong is made again before it fails,** as the kernel's are: with its inputs the other way round, then
  with a small fuzzy value (warnings `boolean.other-way-round` and `boolean.fuzzy-value`). OCCT #1629's thread cut, which
  failed, and its common, which failed too, are now right, through `Cut`, `Intersect`, `-`, `&`, `Subtract` and `Common`;
  `Add`, `Subtract` and `Common` give the kernel's warnings in their results' `Diagnostics` (kernel decisions 2103, 2104
  and 2115). OCCT #245's cut and common, of a sphere whose seam lies in a flat face, are right too, at a fuzzy value of
  a thousand tolerances (kernel decision 2117).
- **Parallel volumes, as a caller chooses** (kernel decision 2092): `using (ParallelVolumes.Use()) { … }` integrates the
  volumes that Booleans check, `Volume` and the mass properties measure on several threads, where a shape has 16 faces
  or more that aren't flat, with the same results to the bit; `Cut`, `Fuse`, `Intersect` and `ComputeVolume` take
  `parallelVolumes` for one call. Off by default: for one large part on an idle processor, not for parts built side by
  side (guide, section 9).

## 0.5.1

- **`Export3mf` writes closed meshes** (kernel decision 2191). In 0.5.0 a part whose faces had been placed by a move
  and a turn, such as a plate with a pocket cut by a moved and turned box, cylinder or text, came out with its mesh open
  along those faces' edges in slicers: each face had its own copies of its edges' vertices, some differing from the
  neighbouring face's in the last digits, and Bambu Studio and PrusaSlicer sliced it with stray fill. Faces now share
  their edges' vertices, so a closed part's 3MF is a closed mesh, with the same triangles and fewer vertices.
- **`ExportGltf` and `ExportStl`:** a vertex shared by faces has the same coordinates in each, so readers that join
  identical vertices join them; glTF also shares the vertex itself where the faces' normals agree.

## 0.5.0

- **`Text`, DXF export and drawing sheets:** build123d's `Text` and `ExportDXF`, and notes and sheets with a title block
  in SVG and DXF.
- **Quicker:** fusing small parts and collapsing chamfers are fast again (0.4.0's two slowdowns), and a user's enclosure
  builds about a third quicker than on 0.4.0. Guidance for building parts in parallel, and async import and export.
- **Failures you can catch:** every object that can't be made from its values throws `ModelingException`, and each has a
  `Make…` operation returning a `Result`.
- **Breaking:** `ModelingException` in place of the several types objects threw; no mutable collections handed out;
  `PageSize` moved to `Kerf.Drawing`.
- **A mesh further from its surfaces than the deflection says so,** with the kernel's warning
  `meshing.deflection-exceeded`, naming the faces and the furthest one's distance: `ExportStl`, `ExportGltf` and
  `Export3mf` give it in their results, and `Triangulate`, `Tessellate` and `TriangulateTree` raise it to `Warnings`,
  where `Triangulate` and `Tessellate` dropped the mesh's warnings (`meshing.faces-not-meshed` too). It's met at relative
  deflections (the exports' default) on small fillet tori, up to 1.14 times out; the meshes are unchanged (kernel
  decision 2071; the guide's section 7).
- **The guide's section 9 on building parts in parallel and the runtime's settings** (unit 14F): parts built with
  `Parallel.For` came out the same in 1.5 to 1.7 times less wall time on 4 processors; `TieredPGO` off and
  `CallCountingDelayMs` 0 cut a parallel run's processor time by 35% to 45%; the server collector suits an application
  that owns its machine, and the workstation collector a shared one (kernel decisions 2078 and 2080).
- **`Warnings.Capture` and `SkipClean` last until they are disposed, wherever that happens** (unit 14F): a scope disposed
  in another task ends on the flow that opened it too, where it stayed open (that flow went on skipping the clean, or
  collecting warnings); a task that outlives a scope no longer uses it, so its later warnings go to the enclosing scope
  still open, and its Booleans clean again; and `Cancellation.Use` likewise. Within one flow, nested and disposed with
  `using`, nothing changes. The guide's section 9 now says what may be shared between threads, Kerf's kept volumes and
  checks included (kernel decision 2076).
- **`TightCorners.Collapse` builds more of what it refused:** a tight arc beside a convex arc, corners of several arcs
  together, sides drafted by one angle, and corners that are B-splines, ellipses or Béziers where the collapse swallows
  them whole; a tight arc beside a concave arc, a curve swallowed only in part, and sides drafted by different angles
  are still refused, saying why (kernel decisions 2048 to 2050; the guide's section 5).
- **`MaxChamfer` and `MaxFillet` give the proved limit, less twice the shape's tolerance, where the limit itself can't be
  built and that can:** 1.6999998 for the guide's rounded box, whose corners close to a point at 1.7, where the search
  gave 1.594, and 9.9999998 for a fillet using up a face beside a slanted end, where it gave 9.944. Where the limit
  builds, or none is proved, the answers are as they were (kernel decision 2047).
- **STEP export copies less:** the header's FILE_NAME is rewritten in place, where the whole file was turned into a
  string and back; 13% to 18% fewer bytes on an enclosure's parts, the same files (kernel decision 2053).
- **A mesh at relative tolerances** (`MeshTolerances` with `Relative`) keeps spheres and tori within the deflection worked out for each face, where they could be several times out; some small fillet tori stay up to 1.14 times out beside a long boundary edge (kernel decisions 2056 and 2057).
- **A sketch object narrower than the tolerance fails, carrying its face,** where it was a valid face of no area returned
  as a success: `Ellipse(1, 1e-12)`, a `Trapezoid` or `Rectangle` 1e-8 high, `Circle(1e-12)`. A face whose mean width
  (twice its area over its perimeter) is under 1e-7 fails with `modeling.object-failed`, as a `ModelingException` from
  the constructor or a failure from `Operations.Make…` (`TryGetInvalid` gives the face). From 2e-7 they are valid as
  before (kernel decision 2059).
- **Async import and export** (unit 14G): `Importers.ImportBrepAsync`, `ImportStepAsync`, `ImportStlAsync` and
  `ImportGltfAsync`, `Exporters3D.ExportBrepAsync`, `ExportStepAsync`, `ExportStlAsync`, `ExportGltfAsync` and
  `Export3mfAsync`, by stream and by file, and `ExportDxf.WriteAsync`: the data read into memory asynchronously and
  then parsed, or made in memory and then written asynchronously, with the same results and bytes as the synchronous
  forms. A missing file or folder throws before the task starts. There are no async modelling operations: they're CPU
  work, run on the threads the caller chooses (kernel decision 2061).
- **The guide's section 9, "Running operations in parallel":** shapes and parts shared between threads, operations on
  many threads at once giving what they give on one (a new test builds, meshes, draws and exports parts on several
  threads against one), and how `Cancellation.Use`, `Warnings.Capture` and `SkipClean` follow threads and `await`s,
  with a `Parallel.ForEach` and a `Task.WhenAll` example. Its later sections are now 10 and 11 (kernel decision 2062).
- **A Boolean whose result nearly touched is checked at points** (the kernel's decision 2066): a result with a tolerance
  over 1e-5 and at most 64 faces that points prove wrong now throws, as a wrong volume does; a fuse of cylinders of radius
  5000 nearly crossing, 16.5% short, was a success. Checking results also costs less: ordinary parts' Booleans allocate
  about 10% less (decisions 2063 to 2068).
- **Notes as outlines are filled in DXF 2013:** each letter's contours (outer and holes) are a solid `HATCH` in the
  notes' layer and colour, under the contours, which stay, so a viewer such as LibreCAD draws the text filled as the
  SVG does, where it drew it hollow. `new ExportDxf(fillOutlines: false)` writes the contours alone, as before (for a
  laser cutter engraving outlines, say). R12 has no `HATCH` and is unchanged (kernel decision 2042).
- **Breaking: no mutable collections handed out** (unit 13P, kernel decision 2044): `edge.ConnectedFaces(parent)` and
  `ElementsOfType<T>()` return a `ShapeList` (they returned a `List`), `ModelHistory.Modified` and `Generated` an
  `ImmutableArray<Shape>` (an array), and `MatrixOfInertia` an `ImmutableArray<ImmutableArray<double>>` (a
  `double[][]`). Indexing, `Count` or `Length`, `foreach` and LINQ work as before, with the same values in the same
  order; code that added to or wrote into the result copies it first (`[.. result]`). The modelling layer's public
  API is listed in docs/public-api.txt, which a test keeps current.
- **Text in DXF:** `ExportDxf` writes a drawing's notes (`Kerf.Drawing.DrawingNote`) on a `"notes"` layer, as closed
  polylines of their outlines by default or as TEXT with a text style for each font (`textOutput: TextOutput.Text`;
  R12's text is ASCII, so other notes stay outlines there, with the warning `modeling.dxf-text-as-outlines`), and
  `AddNotes` adds notes alone. A drawing sheet (`Kerf.Drawing.Sheet`) is written as any drawing is; the guide's
  section 8 has one (kernel decisions 2030 to 2033).
- **Breaking:** Kerf.Modeling's unused `PageSize` enum has gone; `Kerf.Drawing.PageSize` has its values, and ANSI C to E.
- **DXF export:** `ExportDxf`, build123d's `ExportDXF`, writes sketches, faces, wires, edges and line drawings to DXF
  for other CAD programs and laser cutters: layers with colours, line types and weights, units in the header, lines,
  arcs, circles, ellipses and splines exactly (rational ones with their weights, where build123d approximates), and the
  hidden lines of a drawing on their own layer. DXF 2013 by default, R12 for older programs (kernel decisions 2009
  to 2011).
- **Breaking: an object that can't be made from its values throws `ModelingException`,** one type carrying the error a
  `Result` would (`Error`, with its code, and `Diagnostics`), where it threw `ArgumentException`,
  `InvalidOperationException` or, from a few, the kernel's own exceptions. **Each object has a `Make…` operation
  returning a `Result`** instead (`Operations.MakeTriangle`, `MakeSpline`, `MakeConstrainedArcs`, …, as
  `MakeConvexPolyhedron` was). New codes: `modeling.no-solution`, `modeling.limit-not-reached` and
  `modeling.object-failed`. `ModelingException` is an `InvalidOperationException`, and the operators' and topological
  methods' failures are one too; code catching `ArgumentException` for an object's geometric failure must catch
  `ModelingException` (kernel decision 2013). An argument wrong on its own (a null, too few points, a missing angle)
  is still an `ArgumentException`.
- **`RectangleRounded` of radius 0 is the rectangle,** where it threw; a negative radius is an `ArgumentException`.
  **A large `Triangle`** (sides of 1e10, whose lengths come out 8e-6 from the solver's) finds its edges, where it
  threw. **`Rectangle` of a size 0** fails as `Box` does, where it returned a face that isn't valid as a success. **A
  closed `FilletPolyline` of two points** fails saying so, where it threw an index error. **`SlotCenterToCenter`
  and `SlotOverall` too short to have a side** fail as `ModelingException`, where the kernel's internal exception
  escaped. **`ConstrainedArcs` and `ConstrainedLines` with no solution** say so (`modeling.no-solution`), where
  they said the selector returned nothing (kernel decision 2013).
- **An operation reports the kernel's refusal of a value as a failure every time,** `kernel.invalid-argument` in context
  ("box 0 × 1 × 1 failed: …"), where after many calls the JIT's optimisation could make one throw `ArgumentException`
  or lose its context (an extrusion along a zero vector, a box of size 0, and a cone, sphere, torus, circle or Bezier
  curve refused; kernel decisions 2014 and 2028).
- **`Text`** (unit 13E): build123d's text, a sketch of a string's faces with holes in letters as holes, to emboss or
  engrave, with its font, style, alignment, text on a path, single-line width and rotation; `Operations.MakeText` gives
  it as a `Result`. On the same font file it gives build123d's faces, areas and bounding boxes to 1e-13. Fonts are found
  among the installed ones, or read from a file, by the kernel's own reader; where one isn't installed, Kerf's own
  Liberation Sans stands in, which has Arial's widths, with a warning. A character the font has no glyph for fails,
  naming it (the kernel's decisions 2018 to 2024). **Breaking:** the unused `FontStyle` and `TextAlign` enums of
  Kerf.Modeling are the kernel's `Kerf.Fonts.FontStyle` and `TextAlign`, with the same members.
- **A `Cylinder`, `Hole`, `Sphere`, `Torus` or `Wedge` too small to be valid fails, and a `Rectangle` 1e-9 wide,**
  where each returned a shape that isn't valid as a success; **a `Superellipse` about 1.5e-7 wide and a `Triangle`
  with a side under the tolerance** fail as `ModelingException`, where they threw `InvalidCastException` and
  `InvalidOperationException` (kernel decision 2029).
- **Fusing a small part onto a large one is quick again:** a detent bump on an enclosure's door now takes less time than in 0.3.0 (0.4.0 took 4 to 5 times as long). A screw boss inside the door takes 1.3 to 1.4 times 0.3.0's time, against 4 to 5 in 0.4.0. The results are the same (the kernel's decisions 2034 to 2038).

## 0.4.0

- **Silent wrong answers found and fixed,** and failures that say why: a chamfer or fillet too large says what fits,
  2D offsets are within 0.1% of the distance, and `ConvexPolyhedron` builds from any points whose hull has volume. New:
  chamfers past tight corners, see-through parts in pictures, and `Operations.MakeConvexPolyhedron` giving a `Result`.
- **A part built by many cuts and fuses is about a sixth quicker,** at 0.94 times build123d's time on native OCCT for
  ordinary extrude-and-cut parts (the kernel's decisions 2000 and 2001).
- **Breaking:** `Kind.Tangent` and `MeshTolerances.ControlAllSurfaces` have gone.
- **`Chamfer` refuses a length past the tightest convex arc in a face beside its edges, saying what fits,** as `Fillet` does for a radius: "the most that fits is 1.7, the radius of the tightest convex arc in a face beside them", `modeling.chamfer-failed`, where it built a broken shape and failed with `result.invalid`. A chamfer by a length and an angle past it came back valid but wrong, and now fails (kernel decision 1985). **A chamfer that's built broken says it couldn't be built at that length**, after the faults (1986). **`MaxChamfer`**, beside `MaxFillet`, finds the largest length that builds, not trying past what the geometry allows (1987).
- **Chamfer past tight corners:** `Chamfer(…, options: new ChamferOptions { TightCorners = TightCorners.Collapse })` chamfers a rounded prism's end, or a housing's, by more than its corners' radius, letting each corner collapse to a point, where it was refused and needed a hull or loft by hand (kernel decision 1988). Off by default; below the corners' radius it changes nothing. A Kerf addition: build123d has nothing like it.
- **Pictures can show see-through parts:** give a `SceneItem` a colour with an opacity under 1 (kernel decision 1998).
- **`Wire.MakeConvexHull` and `MakeHull` are 100 to 5,000 times quicker and touch curves exactly:** a section of lines and arcs in about a millisecond, where 120 lines took 29 s and 4.6 GB. Areas agree with before to 1e-4 or better, closer to the exact hull (kernel decision 1997).
- **`ConvexPolyhedron` gives a valid solid for any points whose hull has volume, with one face for each flat side,** where points 1e-7 to 1e-6 apart, or a side with a run of close points, threw. It's about 50 times quicker on a few hundred points, and no longer crashes on a few thousand. Points closer than 1e-6 count as one. A set with no volume throws `ArgumentException` saying why; **`Operations.MakeConvexPolyhedron`** returns the same as a `Result<Part>`, failing with `modeling.hull-failed` (kernel decisions 1993 and 1996).
- **`Wire.MakePolygon(…, close: true)` closes a polygon whose ends are within 1e-6,** where ends 1e-7 to 1e-6 apart gave an open wire (kernel decision 1994).
- **A part built by many cuts and fuses spends about a third less on its Booleans' checks,** with the same results: the volume check no longer measures each result twice, and fusing a second boss or rib onto a part allocates about a third less (kernel decisions 2000 and 2001). On eight ordinary parts, the Booleans now take about as long as native OCCT's.
- **`Kind.Tangent` has gone** (a breaking change): an offset's kind is `Kind.Arc` or `Kind.Intersection`. In a 2D offset the tangent join gave the intersection join's result or nothing at all, and `Offset3D`, `Hollow` and a solid's `Offset` threw on it (kernel decision 1982). Use `Kind.Intersection`.
- **An ellipse or spline offset inwards past its sharpest bend is within 0.1% of the distance,** where it was up to 1% off, silently (kernel decision 1980). **A closed curve whose offset comes out open fails** as `modeling.offset-failed`, where `Operations.Offset` threw (decision 1981).
- **`Importers.ImportStep` past `ImportLimits.MaxBytes` or `MaxEntities` fails as `exchange.limit-exceeded`,** as documented and as BREP does, where it was `exchange.failed` (kernel decision 1965).
- **A 2D offset that closes up now fails, saying so, instead of throwing out of `Operations.Offset`** ("leaves nothing: the shape closes up at that distance", `modeling.offset-failed`), and a face that closes up is no longer an empty success. **A shape offset inwards past a waist gives each piece,** a dumbbell its two discs, where it threw. A face of several that closes up is left out with a warning. **A hole whose offset fails now fails the offset,** where it was silently left out (kernel decisions 1956 and 1957; the kernel's `docs/offset2d-survey.md`).
- **`Offset3D` and `Hollow` of a cone with its apex, inwards with round joins, now give the right solid,** made with mitres, with a warning that `Operations.Offset` returns as `offset.join-changed`; before, `Offset3D` gave a shape with no solid in it, and `Hollow` failed. **An offset or hollow solid that comes out nonsense now fails, holding the shape,** where it gave a volume of 2e100, or a repair that filled the wall, as a success (decisions 1947 and 1948).
- **`MeshTolerances.ControlAllSurfaces` has gone** (a breaking change): a mesh keeps to `Linear` on every kind of surface without it, by default, with no more triangles (kernel decision 1954). Remove it from a constructor or `with`; nothing else changes.
- **`Solid.Extrude` along the profile's plane and `Solid.MakeLoft` of sections in one plane now fail,** where they gave a solid of no volume.
- **A loft whose recovery runs out of memory says so,** rather than that it couldn't be recovered (kernel decision 1943).
- **Round all of a cube's edges to half its side and get a sphere, all of a bar's for a capsule,** and likewise slanted ends, a chain round a top, and an L's top. `MaxFillet` gives the radius that just fits, where it gave a little less.

- **Round a disc's rim to its full height, make a full round, a hemisphere or a sphere from a short cylinder:** these used to fail, and now give exact tori and spheres.

- **A fillet too large for a circular edge, such as a cylinder's rim, says what fits,** and `MaxFillet` doesn't try above it.

- **`Center` and `Plane(face)` are exact for a planar face bounded by lines and circles,** and far quicker, so the last digits of what's built on one can change.
- **An extrusion with nothing to merge skips its clean,** with the same shape and order, for a quarter to a half fewer bytes (the kernel's `docs/performance.md`).
- **A fillet that can't fit fails at once and says what does,** where it could take seconds; a radius a hair from the limit, either way, is the limit. `MaxFillet` gives the same answers with fewer tries (the kernel's `CHANGELOG`).

## 0.3.0

- **Bento's examples recalculate about 4.6 times as fast as at 0.2.0, with 72% fewer bytes:** 265 ms from 1,211 ms, and 126 MB from 450 MB, with ReadyToRun (the kernel's `docs/performance.md`).
- **Recalculation and a parallel round are about a fifth quicker, with about a fifth fewer bytes,** on Bento's examples, with the same shapes and meshes (a loaded machine). `Volume` and `Area` are exact on planar faces, so they can differ from before in their last digits.
- **`Volume` of a compound counts its solids at any depth,** and a compsolid's; a box in three nested compounds had a volume of 0.
- **`&` no longer returns an invalid solid** when a clean would spoil its good result.
- **Equal cylinders that nearly cross are right,** and a failing fillet fails sooner (the kernel's `CHANGELOG`).
- **Fillets and chamfers that just fit work:** radius 10 on one edge of a 10 mm cube gives the quarter cylinder it should, as do two fillets that meet on a face and a chamfer of a face's whole width, on straight edges between planes. A radius that's too large says so and says what fits, in place of "no starting solution". `MaxFillet` finds such a limit exactly, and no longer throws on a cylinder's rim when its last try fails (decisions 1847 to 1850).
- **A modelling call can be stopped:** inside `using (Kerf.Cancellation.Use(token))` every operation obeys the token, operators and constructors included (`docs/11t-bento.md`).
- **What used to end the process is a failure:** an assembly or compound nested more than 64 levels, which died at 300 to 3,000; a long loop of moves, which now also stays linear; and files nested too deep.
- **Requests too large to be meant fail at once:** a pattern of more than `LocationList.MaxCount` (10 million) locations, a tessellation of more than 10 million triangles.
- **A Boolean whose result is proved wrong fails, carrying the shape:** a cut larger than its object, a fuse smaller than its larger input, a solid inside out in the result, an empty common of solids that overlap, and the like, which used to be a valid shape with the wrong answer. As for an invalid result, `#VALUE!` in a cell and `ModelingDiagnostics.TryGetInvalid` for the shape (kernel decisions 1860 to 1868).
- **Areas and volumes are integrated precisely (a bug fix; results change):** `Area`, `Volume`, `ComputeVolume`, and sorting and grouping by them, to a millionth of each face's contribution, and the moments of inertia to 1e-9. OCCT's default of a fixed number of points was 6.5e-5 out on an introductory example, and can be 3.7% out on swept and B-spline faces. Over Bento's eleven examples this costs no more. `Center()` and `new Plane(face)`'s origin are on the precise path too, at 1e-9: a curved wall's centre was a whole unit out on a part 100 across.
- **A partial torus is a slice of the tube (a bug fix; results change):** `new Torus(…, minorStartAngle, minorEndAngle)` and `Solid.MakeTorus` close the arc of the section with a straight line. They used to make OCCT's solid under the arc, closed by flat discs to the axis: 210.6 and not 53.5 for the outer half with R = 5, r = 1.
- **A default sweep that fails tries another frame:** the Frenet frame, then the discrete one, as long as the result is valid (OCCT #1630). The operation's result carries a warning (`ModelingDiagnostics.SweepWarning`) naming the frame used; a shape's own `Solid.Sweep`, `Face.Sweep` and `Shell.Sweep` raise it through `Warnings`.
- **A sweep that encloses no volume fails and says why:** a `SweepMode` direction square to the path, or a path in the section's plane, gave a "valid" solid of no volume.
- **`OneD` and `TwoD` have gone from the public API:** `edge.ConnectedEdges(parent)`, `edge.ConnectedFaces(parent)` and `Wire.Combine(edges, tolerance)` replace them (its default tolerance is 1e-9, not 1e-6); `SortWiresByBuildOrder` is internal.
- **Typed parameters where there were `object`s:** a small `SweepMode` for `Solid.Sweep` and `SweepMulti` (a `Vector3D`, `Direction3D`, `Wire` or `Edge` converts to one), `CurveLimit` for `edge.TrimToOther`, `CurveLimit` for `shape.Intersect` too, and overloads of `FindIntersections`, `FindIntersectionPoints` and `ShapeOf`. The wrong type now fails to compile.
- What Bento has to change: [docs/answers-bento.md](docs/answers-bento.md).
- **Lengths are true (a bug fix; results change):** `Length`, `PositionAt` and the kernel's `LengthBetween` and `ParameterAtLength` were up to 1.5% out on uneven curves, as OCCT's are: an ellipse of 10 by 1 measured 41.24 for 40.64, and half way along a symmetric curve wasn't its middle (decision 1768).
- **Bugs that tests of their own found (unit 11J):** `BoundingBox` of a sketch off XY stays where the sketch is; `ProjectPoints` accepts a plane's own origin; `ParseNaca4` refuses five-digit and malformed codes; `(Solid)new Box(...)` works. **These now throw `ArgumentException`:** a scale by zero, unless the shape has no extent on that axis (was a collapsed shape); `Revolve` with an arc of 0 (was a full turn); `Torus` with a minor circle reaching its axis (was a solid through itself). Decisions 1769 to 1774.
- **No operation reports success for an invalid result (breaking).** A Boolean, sweep, loft, offset, fillet or chamfer whose result isn't valid fails
  with `result.invalid`, and the message says why; a sweep's "invalid solid" warning and `modeling.fillet-failed` for an invalid fillet are now this.
  `TryGetInvalid` on a result, or `ModelingDiagnostics.TryGetInvalid` on what a shorthand threw, gives the shape. A clean that would spoil a good Boolean is
  left out, with a warning. `docs/11r-bento.md` says what this means for a cell (decisions 1742, 1791 to 1796).
- **Names, cleaned up (no results change; `docs/clean-up-bento.md` lists what Bento changes):** every object's height is `Height` (was `BoxHeight`,
  `RectangleHeight`, `ConeHeight`, `CylinderHeight`, `TrapezoidHeight`, `SlotHeight`). `Polygon.Pts` is `Points`. `StlExportOptions` says
  `LinearDeflection` and `AngularDeflection`, as the glTF and 3MF options do. `DPrism` is `DraftPrism`. `GeomAdaptor()` is `AsCurve()` on edges and
  wires and `AsSurface()` on faces. `Triangle`'s parameters are `sideA` to `sideC` and `angleA` to `angleC`, as its properties are, and
  a few other parameters have full names (`trsf` → `transform`, `lefthand` → `leftHanded`).
- **Gone:** `SlotArc`, deprecated: use `SlotCurve`. `TopologyUtils` and `OneD.OffsetTopodsFace` are internal.
- **Quicker to open:** the first use in a process takes about a third less time (745 ms to 509 on Bento's examples), for packages about 20% larger. Results don't change. Grouping by a measure no longer boxes its keys.
- **`MeshTolerances.ControlAllSurfaces`,** off by default, and its documentation no longer promises a maximum deflection: a long fillet can stray from it.

- **`shape.BoundBox()` is now `shape.Bounds()`,** beside the kernel's `BoundingBox()`, which has a different default. Its `tolerance`
  argument, which did nothing, has gone.
- **STEP's header names Kerf:** `Kerf.Modeling` as the originating system, and the kernel's other changes.
- **Messages in Kerf's terms:** `Plane`'s and the shapes' messages no longer name OCCT's types.
- **`StepExportOptions.CleanDuplicates`** merges exactly equal entities when writing STEP. Off by default.
- **Faster recalculation:** `Extrude` until a surface no longer measures exact distances when bounds settle which surface it is, and
  `MeshTolerances.For` is about ten times quicker on filleted parts. Results don't change.
- What Bento has to change: [docs/11l-bento.md](docs/11l-bento.md).

## 0.2.0

The first release as Kerf.Modeling, replacing `Build123d` and `Build123d.OcctNet`. Every name and most signatures changed from the `OcctNet.*` and `Build123d` packages, and there's no compatibility
layer. Before 1.0 a minor version may break the API again.

- **One set of shapes and values:** shapes are the kernel's structs, with build123d's conveniences as extension members;
  `Part`, `Sketch`, `Curve` and `Assembly` are the modelling objects; points, vectors and boxes are the kernel's
  (`docs/one-set-of-shapes.md`).
- **A .NET API:** no Python conventions, typed options, and selectors in .NET's terms.
- **Results:** operations, importers and exporters return `Result`; operators throw.
- **Managed only:** it runs on Kerf.Kernel's public API, with no native backend and no Schematiq.Collections.
- **Images:** SVG and PNG through the kernel.

The units, oldest first:

- Kerf's unit 10B: `Build123d` calls OCCT.NET's types directly, under OCCT's names: OCCT.NET's structs, nothing
  disposed. `Build123d.OcctNet` (the generated layer that gave OCCT.NET the native binding's API) is gone, and so is the
  native backend (`Build123d.Occt`, its shim, bindings, generator and native build, `tools/pack.ps1`,
  `-p:Build123dBackend`). `Build123d` builds against the repository's kernel only: `UseOcctNetPackages` and
  `OcctNetVersion` are gone, as it uses kernel members the published packages don't make public.
- Kerf's unit 10E: the package and assembly are `Kerf.Modeling`, the namespace `Kerf.Modeling` (was `Build123d`), over the
  renamed kernel (`Kerf.Kernel.*`): the kernel types it shows are the kernel's new names (`Kerf.Geometry.Point3D`,
  `Kerf.Topology.Shape`…). Its own classes keep their names (`Shape`, `Edge`, `Box`…) until unit 10M merges its shapes
  onto the kernel's. No behaviour changes.
- Kerf's unit 10F: a failure in the kernel says what was being done again, as it did before 10B: the primitives,
  lofts, extrusions, revolutions, sweeps, thickening, triangulation and Booleans throw a `Kerf.KerfException` whose
  message starts with the operation ("box 0.0 × 1.0 × 1.0 failed: …", "extrude until / extrude failed: …"), whose
  diagnostics are the kernel's (a failed Boolean's alerts, with their codes and shapes) and whose inner exception is the
  kernel's own (OCCT.NET's exception type before). A STEP file that can't be read keeps its `ArgumentException`, with
  the exchange status's message. The 2D chamfer's history is read without an exception per vertex.
- Kerf's unit 10H4: `Fix`, the 2D chamfer and `FixDegenerateEdges` hand the shape to ShapeFix directly instead of a
  private copy: the kernel's healing no longer writes into its input, so the results share what wasn't fixed. Results
  are otherwise as before.

- Kerf's unit 10J: the kernel's `NCollection_Map` is `HashSet<T>`; the two places the layer used it (`ShapeHistory`,
  `Wire`) follow. No behaviour changes.
- Kerf's unit 10H3: the kernel's extrusions, revolutions, sweeps and lofts no longer copy their inputs. Results are
  as before: extruding a face taken from another part gives a solid that shares the face, its edges and vertices with
  the part, which stays unchanged (new tests: `ConstructionInputsUnchangedTests`).
- Kerf's unit 10H5: fillets, chamfers, offsets, shells, thickenings and drafts no longer copy the part at the kernel's
  entry: the results share the faces the operation left alone, and the part is never written. Results are otherwise as
  before.
- Kerf's unit 10K1: `Face.MakeSurfacePatch` with `ContinuityLevel.C2` constraints works (the kernel's MakeFilling threw
  on G2), and `C1` keeps meaning tangent continuity.
- Kerf's unit 10H6: triangulating a part no longer copies it in the kernel: the mesh is written in a working overlay,
  and copying it out allocates less than half what it did (the normals go straight into the buffer).
  `ShapeMeshTests.ABigMeshComesOutQuickly` checks the allocation and the best of five runs instead of one timing, which
  failed on loaded machines. Results are as before.
- Kerf's unit 10J2: the kernel's `NCollection_DataMap`, `NCollection_DynamicArray` and indexed maps are `Dictionary`,
  `List`, `IndexedSet` and `IndexedMap`; the layer's uses (`Vertex`, `OneD`, among others) follow. No behaviour changes.
- Kerf's unit 10K2: `Face.Chamfer2D` chamfers the face with the kernel's MakeFillet2d again, as build123d did before it
  worked around OCCT's merging of a holed face's wires into one (the kernel keeps them apart now): a chamfer on a face
  with holes is one operation, and its history comes from the kernel. `Face.Fillet2D` keeps build123d's wire-by-wire
  fillet.
- Kerf's unit 10L1: the kernel's geometry and topology getters became properties (`X`, `Direction`, `Type`,
  `Placement`…) and `Distance`/`Angle` became `DistanceTo`/`AngleTo`; the layer's call sites follow, rewritten by
  the same tool. The layer reaches the kernel's now-internal engine through `InternalsVisibleTo` until 10M. No
  behaviour changes.
- Kerf's unit 10L2: the kernel's `GlueMode`, `FilletShape`, `OffsetMode`, `TransitionMode` and `ParametrizationType`
  moved into its public namespaces (`GlueMode.GlueOff` is `GlueMode.Off`); the layer's call sites follow, rewritten by
  kerf-rename. No behaviour changes.
- Kerf's unit 10L3: STEP is written and read, and STL, glTF and 3MF written, through the kernel's public
  `Kerf.Exchange` (`Step`, `Stl`, `Gltf`, `ThreeMf`, `ModelNode`), and `Triangulate` meshes through `Kerf.Meshing`'s
  `Mesher`, which meshes in a working overlay instead of a private copy. The files are byte for byte as before (the STEP
  native references pass unchanged). The STL and glTF readers and BREP import keep their glue until 10M.
- Kerf's unit 10K4: the kernel's 2D constraint solvers are right, so the constrained arcs and lines use their
  tangency points as given: no parameter offset for enclosed solutions, no re-intersection for tangent and oriented
  lines. Constrained arcs tangent to three curves now work on free-form curves (the third tangency threw). Two
  identical circles raise "Unable to find common tangent line(s)" (they gave no lines).
- Kerf's unit 10M1: the layer calls the kernel's public API alone (the kernel gives it no `InternalsVisibleTo`), and
  its public API shows no engine type: `Vector(Xyz)`, `ToGpXyz`, `Color(ColorWithAlpha)`, `ToQuantityColorRgba`,
  `BoundBox.FromBndBox`, `OrientedBoundBox.FromBndObb`, `ShapeHistory.FromBoolean`, `FromUnify`, `FromSewing` and
  `FromAlgorithm(MakeShape)` are gone or take the kernel's public types (`ToKerfColor`, `FromBoundingBox`,
  `FromOrientedBox`, `FromHistory(Kerf.Topology.ShapeHistory)`); `Edge.GeomAdaptor()` and `Wire.GeomAdaptor()` return
  the kernel's `EdgeCurve` and `WireCurve`. `Meshed` is gone (the kernel never stores a mesh on a shape). Numbers print
  as .NET's invariant text ("1", not Python's "1.0") and `ToString(format)` takes .NET formats ("G6", "F2"); `Repr()`
  is gone. A kernel failure is still a `KerfException` in context; an argument the kernel refuses first is one too
  (`kernel.invalid-argument`), and BREP data that isn't BREP is `exchange.malformed`. STL, glTF and BREP are read
  through `Kerf.Exchange`. Results are unchanged: volumes, face counts, the STEP references byte for byte, the
  Python-reference tests at their level. `docs/10m1-bento.md` lists the members Bento sees renamed or removed.
- Kerf's unit 10M2: the public API is redesigned for .NET; `docs/10m2-bento.md` lists every member renamed, removed or
  retyped, and `docs/name-map.md` maps Python build123d to the new names. Selections are typed extension methods on any
  sequence of shapes, beside LINQ (`Where(GeomType.Plane)`, `ParallelTo(Axis.Z)`, `OrderBy(Axis.Z)`,
  `GroupBy(ShapeKey.Area)`, LINQ's `Last()`); the string selectors, the list operators and `First`/`Last` properties
  went. A Part, Sketch or Curve combines into its own class (`Part + Shape` is a `Part`; `Add`, `Subtract`, `Common`),
  and `Mirror`, `Scale`, `Split`, `Offset` and `Sweep` are typed for them. `Extrude`, `Sweep`, `Offset` and `Thicken`
  take options records (`Operations.ExtrudeOptions`…), and an extrusion up to a target is its own overload. Expected
  failures are `KerfException`s with codes (`ModelingDiagnostics`), or `Result<T>` from the `Try` forms
  (`TryFillet`, `part.TrySubtract`…); `DraftAngleError` went; null inputs throw `ArgumentNullException`; messages are
  .NET sentences. `Mode`, the tuple conversions (`new Vector(1, 2, 3)`, `new Alignment(x, y)`, `new Tangent(edge,
  tangency)`), `%`, `^` and `&` on geometry went. `PySet`, `PyComparer` and `PyMath` are .NET (`PointOrder`,
  `KeyComparer`, `Numerics`) with the same results. `ToGp…` are `ToPoint3D` and the kernel's other names, `Wrapped` is
  `KernelShape`. Results are unchanged: volumes, face counts, the STEP references, the Python-reference tests.
- Kerf's unit 10M3: no `KerfException`. `Operations`' `Fillet`, `Chamfer`, `Extrude`, `Loft`, `Revolve`, `Sweep`,
  `Offset`, `Thicken` and `Draft`, the `Add`, `Subtract` and `Common` of a Part, Sketch or Curve, and the importers
  return `Result<T>`; the `Try` forms went. The operators, the objects' constructors and the topological shapes' own
  methods return the value, as the shorthand for inputs known to work, and throw `InvalidOperationException` with the
  same message on failure. A failed thickening, solid offset or unrecoverable loft is a failure with a code
  (`modeling.thicken-failed`, new; `offset-failed`; `loft-failed`), and data an importer can't read the exchange's
  diagnostic, where they were exceptions. Results are unchanged. `docs/10m3-bento.md` lists what changed for Bento.

Phase 10 (part): no Schematiq.Collections (unit 10P1).
- `ShapeList<T>` holds an `ImmutableArray<T>`, and the package no longer depends on Schematiq.Collections. No public signature
  changed, and results are the same; `Add` and `AddRange` now copy the list. `docs/10p-bento.md` lists what changed for Bento.
- Kerf's unit 10P2: the exporters return `Result` with the exchange's diagnostics, where they returned `bool` and threw,
  and take options records (`StepExportOptions`, `StlExportOptions`, `GltfExportOptions`, `ThreeMfExportOptions`). The
  kernel's values refuse misuse with .NET's exceptions, which the layer reports as before. KERF0003 now covers the layer,
  and finds nothing. Results are unchanged. `docs/10p2-bento.md` lists what changed for Bento.
**Tests (unit 10P3).** Every public member runs in a test (`PublicMemberTests`). The packaging test is `ExtensionLoadTests`, reading `KERF_MODELING_LIB`.

**One set of shapes (unit 10Q, question 56).** The layer uses the kernel's shapes: no `Shape`, `Vertex`, `Edge`, `Wire`, `Face`, `Shell`, `Solid`, `Compound` or `ShapeType` of its own, and its conveniences are extension members on the kernel's structs. `Part`, `Sketch`, `Curve` and the new `Assembly` derive from `ModelShape`, which carries the label, colour, construction flag and history. A list remembers what it was selected from (`Origin`); what needed a parent reads that or takes it as an argument. `Color` is the kernel's (`ColorExtensions`: `Color.Parse`, `FromCode`, `Rgb`). `ShapeHistory` is `ModelHistory`. `Shape.ProjectFaces` no longer throws where a projection is a shell. Results are unchanged. `docs/one-set-of-shapes.md` is the design, and `docs/10q-bento.md` lists every change. `Vector`, `BoundBox` and `Matrix` are still the layer's, for the reasons there.

**One set of values (unit 10Q2).** `Vector`, `BoundBox`, `Matrix` and `Tangency` went, for the kernel's `Point3D`, `Vector3D`, `Direction3D`, `BoundingBox`, `GeneralTransform3D` and `Tangency`, with extension members. A position is a point, an offset a vector; the tolerance is `IsNear` and `PointComparer`. On a struct, `Edges()` and the rest are the selection, as on a `Part`, and `IsClosed` means closed. `IsUnbounded` is `IsInfinite`. A file importing every namespace qualifies nothing common. Results are unchanged, to the byte on Bento's examples. `docs/10q2-bento.md` lists what changed for Bento.

## 0.1.0

- OCCT's failures reach the caller as OCCT.NET's exceptions (`Standard_Failure` and its subclasses, with `OcctType`),
  until results replace them: `OcctException`, `OcctContext` and the "… failed:" prefix are gone. No more native
  faults or memory pressure (`Extras.AddMemoryPressure`, `MemoryPressureOf`).
- A wire's `Triangulate` and `TriangulateTree` work: they threw `InvalidCastException`.
- `Wire.Fillet2D`'s history matches native's on OCCT.NET: the fillet records the finished wire's edges, not each edge
  MakeWire returned on the way, which OCCT.NET may since have replaced in a copy (`Fillet2DTests.FilletRecord`).
- `ShapeList<T>` is over Schematiq.Collections (`ISchematiqList<T>`, 1.0.0-beta.1 from nuget.org), the version Bento
  ships, in place of Bento.Collections 0.4.0; the local feed and `tools/pack-bento.ps1` are gone.
- OCCT.NET is the default backend, from its packages on nuget.org (`OcctNetVersion`, 0.1.0-preview.3), or from an
  OCCT.NET checkout's projects with `-p:OcctNetRoot=<checkout>/`. A fresh clone builds and tests with `dotnet test`.
  Native OCCT is opt-in with `-p:Build123dBackend=Native` (into `bin-native`, `obj-native`), kept as the reference
  OCCT.NET's oracle compares against, and no longer published; `tools/pack.ps1` packs it locally, as `0.1.0-native`,
  for its load-context test only. `Build123dNativeRoot` takes the native build from another checkout.
- A shape log for the differential run (OCCT.NET's unit 9D2): with `BUILD123D_SHAPE_LOG` naming a folder, every new
  kernel shape a `Shape` wraps is written there as BRep text, one file per test, with the build123d call that made it
  and a digest of its vertices' exact points. Off, it costs one static field read; on, it only reads the shapes. Run
  the suite one test at a time with it (`-- xUnit.ParallelizeTestCollections=false`); OCCT.NET's
  `tools/b3d-differential.ps1` runs it on both backends and compares the logs.
- A spike: `-p:Build123dBackend=OcctNet` builds `Build123d` on OCCT.NET, the managed port of OCCT, with no native
  libraries (`src/Build123d.OcctNet`, generated by `tools/generate-occtnet.ps1`). Native OCCT stays the default.
  On OCCT.NET's phase 7, 3D fillets, chamfers, offsets, thickening, drafts and `BRepFeat` (extrusion until, split by
  perimeter) are forwarded too; what OCCT.NET hasn't ported (STEP) throws `NotSupportedException`.
- Import and export, as build123d's `importers.py` and `exporters3d.py`: `Importers.ImportBrep`, `ImportStep`,
  `ImportStl`, `ImportGltf` and `Exporters3D.ExportBrep`, `ExportStep`, `ExportStl`, `ExportGltf`, `Export3mf`. Streams
  first, file paths on top; `ImportLimits` for hostile data; cancellation. STEP on both backends, written byte for byte
  as native OCCT writes it and read to the same shapes, without names, colours or assemblies yet. STL, glTF and 3MF
  on the OCCT.NET backend only, over OCCT.NET's writers and readers.
- The OCCT.NET backend forwards `STEPControl_Reader` and `Writer` (OCCT.NET's phase 8): no class throws "not yet
  ported" any more. It references `OcctNet.DataExchange`.
- STEP's names, colours and assemblies on the OCCT.NET backend, as build123d's `import_step` and `export_step`, through
  OCCT.NET's STEPCAFControl and its assembly tree (`Extras.ReadStep`, `WriteStep`, `StepKeepsAssemblies`). A STEP
  stream that refers to other files is refused. Natively STEP stays shapes alone (XCAF isn't bound).
- `BoundingBox()` bounds faces holding only triangles (STL, glTF) by their triangles, rather than giving an empty box.
- `IntroductoryExamplesTests`: the 37 introductory examples that need no text, in algebra mode, checked against
  native OCCT's volumes and face counts.
- The native `TopoDS_Iterator` keeps the shape it iterates alive. OCCT 8's iterator holds no reference to it, so a
  shape reachable only through its iterator could be finalized, and its children freed, mid-iteration.

- Licensed under Apache-2.0.

The first packages, for Bento's 3D-models extension.

- Geometry: Vector, Axis, Plane, Location, Rotation, Matrix, Color, BoundBox.
- Topology: Shape, ShapeList and Vertex through Compound, with selectors and history.
- Objects and operations in algebra mode: the part, sketch and curve objects, location lists, and the
  generic, part and sketch operations (not yet `insert`, `add`, `make_brake_formed` or text).
- Native libraries for Windows x64 only.
- Operations no longer change their inputs or the geometry those inputs share, and can run concurrently
  on shared shapes:
  - meshing works on copies (`Shape.Mesh` is replaced by `Meshed`, which returns a meshed copy);
  - booleans run non-destructive;
  - ShapeFix, loft and tapered extrusion work on copies.
- Warnings are collected by `Warnings.Capture()` scopes, which replace the static `Warnings.Raised` event.
- `Shape.Triangulate` gives a structured, immutable `ShapeMesh` for viewers and picking:
  - face meshes, with nodes shared within each face, surface normals, outward winding and the surface type;
  - edge polylines, taken from the face meshes, with the curve type;
  - vertices.
  Each list is in the order of `Faces()`, `Edges()` and `Vertices()`, and the whole mesh is copied out of
  the kernel in bulk. `MeshTolerances.For(shape)` gives tolerances in proportion to the shape.
  `TriangulateTree` gives the assembly tree, with labels, colours and locations, meshing each instanced
  geometry once.
- Native faults on Windows come back as typed `OcctException`s on any thread (`IsFault`). OCCT failures
  say what was being done (`OcctContext.Doing`, `OcctException.Operation`). Failed booleans name OCCT's
  alerts.
- New results tell the GC about their native memory (`GC.AddMemoryPressure`). Triangulation frees its
  temporary native mesh at once.
- Reading BRep data rejects truncated, garbled and overlong input instead of hanging or overrunning a
  buffer.
- Selectors take build123d's `property` arguments by name (`FilterBy("IsClosed")`, `FilterByValue("Radius", 5)`,
  `SortBy("Length")`, `GroupBy("Area")`), and `FilterByValue(SortBy, value)` takes a measure.
- `Selector`: a selection as plain values that can be kept and applied again. `Selector.For` finds the
  simplest selectors for a picked face, edge or vertex.
