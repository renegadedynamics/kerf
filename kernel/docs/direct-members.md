# Public members no test calls directly

Written by `tools/direct-members.cs` from the IL of the Release test assemblies (unit 11J). `public-members.md`
counts a member as called if any line of it ran, through any other member; this counts it only if a test assembly's
own code names it. "Checked" means that the test naming it, or a test reaching the helper naming it, also reaches
an assertion: a filter against tests that only call, not a proof that this member's result is what was asserted.
An override counts when its base's declaration is named, since C# names the least derived one. The Draw-lite
harness isn't a test assembly, so what only its commands name doesn't count.

Measured: 5,995 members; called directly 5,275; of them checked 5,264; no direct test 720. From 16,532 test methods. Not measured: 36 abstract, 1,852 compiler-written, 38 overrides of `object`'s members on classes (the IL can't show them).

| Assembly | Members | Direct | Checked | No direct test |
|---|---:|---:|---:|---:|
| Kerf.Kernel.Foundation | 1,379 | 1,345 | 1,344 | 34 |
| Kerf.Kernel.ModelingData | 1,014 | 1,009 | 1,009 | 5 |
| Kerf.Kernel.ModelingAlgorithms | 1,388 | 1,096 | 1,090 | 292 |
| Kerf.Kernel.DataExchange | 208 | 176 | 176 | 32 |
| Kerf.Modeling | 2,006 | 1,649 | 1,645 | 357 |

| Namespace | Members | Direct | Checked | No direct test |
|---|---:|---:|---:|---:|
| `Kerf` | 113 | 110 | 110 | 3 |
| `Kerf.Booleans` | 67 | 63 | 63 | 4 |
| `Kerf.Construction` | 338 | 239 | 239 | 99 |
| `Kerf.Drawing` | 221 | 176 | 175 | 45 |
| `Kerf.Exchange` | 208 | 176 | 176 | 32 |
| `Kerf.Features` | 26 | 19 | 19 | 7 |
| `Kerf.Fillets` | 88 | 73 | 72 | 15 |
| `Kerf.Fonts` | 87 | 84 | 84 | 3 |
| `Kerf.Geometry` | 2,015 | 1,943 | 1,941 | 72 |
| `Kerf.Healing` | 129 | 115 | 113 | 14 |
| `Kerf.Measurement` | 125 | 99 | 99 | 26 |
| `Kerf.Meshing` | 122 | 103 | 102 | 19 |
| `Kerf.Modeling` | 2,006 | 1,649 | 1,645 | 357 |
| `Kerf.Offsets` | 61 | 40 | 40 | 21 |
| `Kerf.Topology` | 389 | 386 | 386 | 3 |

## `Kerf.Booleans.BooleanDiagnostics`

- `get_Passed()`

## `Kerf.Booleans.BooleanOptions`

- `get_CheckResult()`
- `get_ParallelVolumes()`

## `Kerf.Booleans.SectionPiece`

- `.ctor(Curve3D, Interval, Curve2D, Curve2D, Double)`

## `Kerf.Cancellation`

- `ThrowIfRequested(CancellationToken)`

## `Kerf.Color`

- `Equals(Color)`

## `Kerf.Construction.ConstructionDiagnostics`

- `get_CurveProjectionFailed()`
- `get_DegeneratePolygon()`
- `get_DifferentPointsOnClosedCurve()`
- `get_DisconnectedShell()`
- `get_EmptyShell()`
- `get_EmptyWire()`
- `get_FillIllConditioned()`
- `get_ImpossibleContact()`
- `get_LineThroughIdenticalPoints()`
- `get_LoftFailed()`
- `get_LoftNotDone()`
- `get_LoftNullCurve()`
- `get_LoftSectionsInconsistent()`
- `get_LoftWrongUsage()`
- `get_NoFace()`
- `get_NonManifoldWire()`
- `get_NotPlanar()`
- `get_ParameterOutOfRange()`
- `get_ParametersOutOfRange()`
- `get_PipeNotDone()`
- `get_PlaneNotIntersectingGuide()`
- `get_PointAndParameterDiffer()`
- `get_PointProjectionFailed()`
- `get_PointWithInfiniteParameter()`
- `get_ShellParametersOutOfRange()`

## `Kerf.Construction.ExtrudeOptions`

- `get_CheckResult()`

## `Kerf.Construction.FillOptions`

- `get_CheckResult()`

## `Kerf.Construction.GordonSurface`

- `.ctor(BSplineSurface, Boolean, Double, ImmutableArray<Double>, ImmutableArray<Double>, Figure)`

## `Kerf.Construction.LoftOptions`

- `get_CheckResult()`

## `Kerf.Construction.SurfaceFoldProof`

- `.ctor(SurfaceFoldOutcome, Point3D?, String)`

## `Kerf.Construction.SweepBend`

- `.ctor(Double, Double, Double, Int32, Double, Point3D, Boolean)`
- `get_Abscissa()`
- `get_Edge()`
- `get_Point()`
- `set_Touches(Boolean)`

## `Kerf.Construction.SweepCrease`

- `.ctor(Angle, Point3D)`
- `get_Bend()`
- `get_Point()`

## `Kerf.Construction.SweepJoin`

- `.ctor(Int32, Point3D, Angle, Double, Double)`
- `get_Index()`
- `get_ReachAfter()`
- `get_ReachBefore()`

## `Kerf.Construction.SweepMeasure`

- `.ctor(Double, SweepBend, ImmutableArray<SweepJoin>, ImmutableArray<Double>, Angle, Angle?)`
- `get_LargestTilt()`
- `get_TiltPoint()`
- `set_LargestTilt(Angle)`
- `set_RailPass(SweepRailPass)`
- `set_Through(SweepThrough)`
- `set_TiltPoint(Point3D)`
- `set_UpClearance(Angle?)`

## `Kerf.Construction.SweepOptions`

- `get_CheckResult()`
- `get_CornerAngle()`
- `get_TryOtherFrames()`
- `get_TurnCircles()`
- `set_CornerAngle(Angle?)`
- `set_TurnCircles(Boolean?)`

## `Kerf.Construction.SweepPathFrames`

- `.ctor(ImmutableArray<ImmutableArray<CurveFrame>>, Angle?, Double)`
- `get_Length()`

## `Kerf.Construction.SweepRailPass`

- `.ctor(Angle, Double, Double, Double, Point3D)`
- `get_Abscissa()`
- `get_Distance()`
- `get_Point()`
- `get_Turn()`
- `get_Within()`

## `Kerf.Construction.SweepSpan`

- `.ctor(Int32, Int32, SweepStray, SweepStray, Angle)`
- `get_First()`
- `get_Pinch()`
- `get_Second()`
- `get_Swell()`
- `get_Turn()`

## `Kerf.Construction.SweepStray`

- `.ctor(Double, SweepSize, Double, Double, Double, Double, Point3D)`
- `get_Abscissa()`
- `get_FirstSize()`
- `get_Measure()`
- `get_Point()`
- `get_SecondSize()`
- `get_Share()`
- `get_Size()`

## `Kerf.Construction.SweepThrough`

- `.ctor(Double, Double, ImmutableArray<SweepSpan>, Angle, Point3D)`
- `get_After()`
- `get_Before()`
- `get_Crease()`
- `get_LargestLean()`
- `get_LeanPoint()`
- `get_Spans()`
- `set_Crease(SweepCrease)`

## `Kerf.Construction.SweepWall`

- `.ctor(Int32, Int32, Double, Double, Double, Double, Double, Point3D)`
- `get_Abscissa()`
- `get_First()`
- `get_FirstSize()`
- `get_Point()`
- `get_Second()`
- `get_SecondSize()`
- `get_Share()`
- `get_Size()`

## `Kerf.Construction.SweepWalls`

- `.ctor(Double, Double, Double, Point3D, ImmutableArray<SweepWall>)`
- `get_Abscissa()`
- `get_Point()`
- `get_Spans()`

## `Kerf.Drawing.DirectionalLight`

- `get_Direction()`
- `get_Intensity()`

## `Kerf.Drawing.DrawingNote`

- `With(Point2D, NoteStyle, CancellationToken)`
- `get_Position()`

## `Kerf.Drawing.DrawingOptions`

- `get_CheckVisibility()`
- `set_CheckVisibility(Boolean)` (called, no assertion reached)

## `Kerf.Drawing.NoteLine`

- `.ctor(String, Point2D)`

## `Kerf.Drawing.NoteStyle`

- `get_Font()`
- `get_Size()`
- `get_VerticalAlignment()`

## `Kerf.Drawing.PngOptions`

- `get_Compression()`
- `get_Default()`

## `Kerf.Drawing.RenderOptions`

- `get_AmbientLight()`
- `get_Background()`
- `get_EdgeColor()`
- `get_EdgeWidth()`
- `get_Edges()`
- `get_FeatureAngle()`
- `get_Height()`
- `get_Margin()`
- `get_Parallel()`
- `get_Scale()`
- `get_Shading()`
- `get_Supersampling()`
- `get_Width()`

## `Kerf.Drawing.SceneItem`

- `get_DefaultColor()`
- `get_FaceColors()`
- `get_Transform()`
- `set_Color(Color)`
- `set_FaceColors(ImmutableDictionary<Int32, Color>)`
- `set_Mesh(ShapeMesh)`

## `Kerf.Drawing.Sheet`

- `get_Orientation()`
- `get_Size()`

## `Kerf.Drawing.SheetView`

- `get_Center()`
- `get_Scale()`

## `Kerf.Drawing.SvgOptions`

- `get_Area()`
- `get_NoteColor()`

## `Kerf.Drawing.TitleBlock`

- `get_Author()`
- `get_Date()`
- `get_PartNumber()`
- `get_Scale()`
- `get_Sheet()`
- `get_Title()`
- `get_Units()`
- `set_Sheet(String)`
- `set_Units(String)`

## `Kerf.Exchange.Brep`

- `ReadAsync(Stream, ReadLimits, BrepBudget, CancellationToken)`

## `Kerf.Exchange.BrepBudget`

- `get_PlacementItems()`
- `get_TraversalSteps()`

## `Kerf.Exchange.ExchangeDiagnostics`

- `get_ExtensionIgnored()`
- `get_ExternalReferencesNotRead()`
- `get_Failed()`
- `get_InvalidData()`
- `get_LimitExceeded()`
- `get_Stopped()`
- `get_WriteFailed()`

## `Kerf.Exchange.GltfReadOptions`

- `get_Default()`
- `get_Limits()`
- `get_Unit()`
- `set_Unit(LengthUnit)`

## `Kerf.Exchange.GltfWriteOptions`

- `get_Default()`

## `Kerf.Exchange.ModelNode`

- `set_FileUnits(ImmutableArray<String>)`
- `set_Mesh(TriangleMesh)`

## `Kerf.Exchange.ObjWriteOptions`

- `get_AngularDeflection()`
- `get_Default()`
- `get_LinearDeflection()`
- `get_Normals()`
- `get_Producer()`
- `get_Scale()`
- `get_YUp()`

## `Kerf.Exchange.StepWriteOptions`

- `get_FileUnit()`

## `Kerf.Exchange.Stl`

- `WriteAsync(ModelNode, Stream, StlWriteOptions, CancellationToken)`

## `Kerf.Exchange.StlReadOptions`

- `get_Default()`
- `get_Limits()`
- `get_Unit()`

## `Kerf.Exchange.StlWriteOptions`

- `get_Default()`

## `Kerf.Exchange.ThreeMf`

- `WriteAsync(IReadOnlyList<ModelNode>, Stream, ThreeMfWriteOptions, CancellationToken)`

## `Kerf.Exchange.ThreeMfWriteOptions`

- `get_FileUnit()`

## `Kerf.Features.ExtrudeUntilOptions`

- `get_AddMaterial()`
- `get_CheckResult()`
- `get_Face()`
- `get_Height()`
- `get_Until()`
- `set_CheckResult(Boolean)`

## `Kerf.Features.SplitFacesResult`

- `.ctor(Shape, ShapeHistory, ImmutableArray<Face>, ImmutableArray<Face>)`

## `Kerf.Fillets.ChamferOptions`

- `get_CheckResult()`
- `get_TightCorners()`
- `get_Tolerance()`
- `set_TightCorners(TightCorners)` (called, no assertion reached)

## `Kerf.Fillets.FilletDiagnostics`

- `get_ConnectionError()`
- `get_Creased()`
- `get_NoFace()`
- `get_NoStartingSolution()`
- `get_NotPlanar()`
- `get_RadiusChangesAtACorner()`
- `get_SizeNotComputed()`
- `get_TangencyError()`
- `get_TwistedSurface()`
- `get_UnsupportedEdge()`
- `get_WalkingFailed()`

## `Kerf.Fillets.FilletOptions`

- `get_CheckResult()`

## `Kerf.Fonts.FontReadLimits`

- `set_MaxCompositeDepth(Int32)`
- `set_MaxFaces(Int32)`

## `Kerf.Fonts.OutlineSegment`

- `Equals(OutlineSegment)`

## `Kerf.Geometry.Angle`

- `Equals(Angle)`

## `Kerf.Geometry.ApproximationOptions`

- `get_Continuity()`
- `get_Default()`
- `get_MaxDegree()`
- `get_MinDegree()`
- `get_Parametrization()`
- `get_Smoothing()`
- `get_Tolerance()`

## `Kerf.Geometry.BSplineCurve2D`

- `get_MaxDegree()`

## `Kerf.Geometry.ConversionOptions`

- `get_Continuity()`
- `get_Default()`
- `get_ForceApproximation()`
- `get_MaxDegree()`
- `get_MaxSegments()`
- `get_Parametrization()`
- `get_Tolerance()`
- `set_Continuity(Continuity)` (called, no assertion reached)
- `set_Parametrization(ConicParametrization)`

## `Kerf.Geometry.CurveCurveHit2D`

- `.ctor(Point2D, Double, Double)`

## `Kerf.Geometry.CurveDerivatives2D`

- `.ctor(Int32, Point2D, Vector2D, Vector2D, Vector2D)`

## `Kerf.Geometry.CurveFrame`

- `.ctor(Point3D, Vector3D, Vector3D, Vector3D)`

## `Kerf.Geometry.CurvePoint`

- `get_Point()`

## `Kerf.Geometry.CurvePoint2D`

- `.ctor(Double, Point2D, Double)`
- `get_Parameter()`

## `Kerf.Geometry.CurveSurfaceHit`

- `.ctor(Point3D, Double, Double, Double)`

## `Kerf.Geometry.Direction3D`

- `Equals(Direction3D)`

## `Kerf.Geometry.Geometry2D`

- `Translated(Point2D, Point2D)`

## `Kerf.Geometry.GeometryDiagnostics`

- `get_ApproximationFailed()`
- `get_CurveInSurface()`
- `get_CurvesOverlap()`
- `get_IntersectionFailed()`
- `get_TangentsFailed()`

## `Kerf.Geometry.GeometryOperations`

- `LargestCurvature(EdgeCurve, Double, Double)`

## `Kerf.Geometry.InterpolationOptions`

- `get_Default()`
- `get_Parameters()`
- `get_Periodic()`
- `get_ScaleTangents()`
- `get_Tangents()`
- `get_Tolerance()`

## `Kerf.Geometry.Line3D`

- `Equals(Line3D)`
- `Mirrored(Frame3D)`
- `Mirrored(Point3D)`
- `Reversed()`
- `Scaled(Double, Point3D)`
- `Translated(Point3D, Point3D)`
- `WithAxis(Axis3D)`
- `WithDirection(Direction3D)` (called, no assertion reached)
- `WithOrigin(Point3D)`
- `op_Equality(Line3D, Line3D)`
- `op_Inequality(Line3D, Line3D)`

## `Kerf.Geometry.OrientedBox`

- `Equals(OrientedBox)`
- `op_Equality(OrientedBox, OrientedBox)`
- `op_Inequality(OrientedBox, OrientedBox)`

## `Kerf.Geometry.Plane3D`

- `Equals(Plane3D)`
- `Mirrored(Axis3D)`
- `Mirrored(Point3D)`
- `Translated(Point3D, Point3D)`
- `WithCoordinateSystem(CoordinateSystem)`
- `WithOrigin(Point3D)`
- `op_Equality(Plane3D, Plane3D)`
- `op_Inequality(Plane3D, Plane3D)`

## `Kerf.Geometry.ShapeBox`

- `Equals(ShapeBox)`
- `op_Equality(ShapeBox, ShapeBox)`
- `op_Inequality(ShapeBox, ShapeBox)`

## `Kerf.Geometry.TangentCircle2D`

- `.ctor(Circle2D, ImmutableArray<TangentContact2D>)`

## `Kerf.Geometry.TangentContact2D`

- `.ctor(Tangency, Point2D, Double, Double, Boolean)`
- `get_SolutionParameter()`

## `Kerf.Geometry.TangentLine2D`

- `.ctor(Line2D, ImmutableArray<TangentContact2D>)`

## `Kerf.Geometry.TangentTarget2D`

- `Through(Point2D)`
- `get_Curve()`
- `get_IsPoint()`
- `get_Point()`
- `get_Tangency()`

## `Kerf.Geometry.Vector3D`

- `op_Equality(Vector3D, Vector3D)`

## `Kerf.Healing.BSplineApproximationOptions`

- `get_CheckResult()`

## `Kerf.Healing.BSplineConversionOptions`

- `get_CheckResult()`
- `set_CheckResult(Boolean)`

## `Kerf.Healing.SewOptions`

- `get_CheckResult()`
- `get_Tolerance()`
- `set_CheckResult(Boolean)`

## `Kerf.Healing.SimplifyOptions`

- `Equals(SimplifyOptions)`
- `get_CheckResult()`
- `get_KeptShapes()`
- `set_AllowInternalEdges(Boolean)` (called, no assertion reached)
- `set_ConcatBSplines(Boolean)` (called, no assertion reached)

## `Kerf.Healing.ValidationReport`

- `.ctor()`
- `set_IsValid(Boolean)`
- `set_Problems(ImmutableArray<ShapeProblem>)`

## `Kerf.Healing.WireframeFixOptions`

- `get_CheckResult()`
- `set_CheckResult(Boolean)`

## `Kerf.Measurement.DistanceResult`

- `.ctor()`
- `set_IsInside(Boolean)`
- `set_Solutions(ImmutableArray<DistanceSolution>)`
- `set_Uncertainty(Double)`
- `set_Value(Double)`

## `Kerf.Measurement.DistanceSolution`

- `.ctor(Point3D, Point3D, ClosestFeatureKind, Shape, Point2D, ClosestFeatureKind, Shape, Point2D)`

## `Kerf.Measurement.EdgeFaceMeeting`

- `.ctor(MeetingKind, MeetingEnd, MeetingEnd, MeetingEnd, FaceSide, MeetingFlags)`

## `Kerf.Measurement.FaceParameterClassifier`

- `get_Face()`

## `Kerf.Measurement.LineHit`

- `.ctor(Point3D, Double, Face, Double, Double, Containment)`

## `Kerf.Measurement.MassOptions`

- `get_ParallelVolumes()`

## `Kerf.Measurement.MassProperties`

- `.ctor()`
- `set_CenterOfMass(Point3D)`
- `set_Dimension(Dimension)`
- `set_EstimatedError(Double?)`
- `set_Inertia(Matrix3x3)`
- `set_Mass(Double)`
- `set_PrincipalAxes(ValueTuple<Direction3D, Direction3D, Direction3D>)`
- `set_PrincipalMoments(ValueTuple<Double, Double, Double>)`
- `set_StaticMoments(Vector3D)`

## `Kerf.Measurement.MeasurementDiagnostics`

- `get_IntersectionMayBeTwo()`
- `get_IntersectionUnsupported()`

## `Kerf.Measurement.MeetingEnd`

- `.ctor(Double, Point3D, Double)`

## `Kerf.Measurement.MeetingOptions`

- `get_CountEdgeTolerances()`
- `get_StretchLength()`
- `get_Tolerance()`
- `get_WorkLimit()`

## `Kerf.Meshing.MeshDiagnostics`

- `get_PointsUnshared()`

## `Kerf.Meshing.MeshOptions`

- `get_MaxTriangles()`

## `Kerf.Meshing.MeshParts`

- `.ctor()`
- `ToSolid()`
- `get_HasMesh()`
- `get_Problem()`
- `get_Remainder()`
- `set_Meshes(ImmutableArray<TriangleMesh>)`
- `set_Problem(Diagnostic)`
- `set_Remainder(Shape)`

## `Kerf.Meshing.MeshSolid`

- `.ctor()`
- `set_FacesWithRaisedTolerance(Int32)`
- `set_LargestTolerance(Double)`
- `set_PlanarTolerance(Double)`
- `set_Solid(Shape)`

## `Kerf.Meshing.MeshSolidOptions`

- `get_Default()`
- `get_MaxMemoryBytes()`
- `get_MergeWarningThreshold()`
- `get_PlanarTolerance()`

## `Kerf.Meshing.ShapeMesh`

- `get_NodePointIndices()` (called, no assertion reached)

## `Kerf.Modeling.Airfoil`

- `Make(String, Int32, Boolean)`

## `Kerf.Modeling.AssuranceCheck`

- `.ctor(String, CheckBasis)`

## `Kerf.Modeling.AssuranceOptions`

- `get_Default()`

## `Kerf.Modeling.BSpline`

- `Make(IEnumerable<Point3D>, IEnumerable<Double>, Int32, IEnumerable<Double>, Boolean)`

## `Kerf.Modeling.Bezier`

- `Make(IEnumerable<Point3D>, IReadOnlyList<Double>)`
- `Make(Point3D[])`

## `Kerf.Modeling.BridgeCurve`

- `get_End()`
- `get_Start()`

## `Kerf.Modeling.BridgeEnd`

- `get_At()`
- `get_Continuity()`
- `get_Curve()`
- `get_Flip()`
- `get_Weight()`

## `Kerf.Modeling.BridgeEndReport`

- `.ctor(GeometricContinuity, Boolean, Double, Angle?, Double, Double)`

## `Kerf.Modeling.BridgeReport`

- `.ctor(Int32, BridgeEndReport, BridgeEndReport, Figure, Int32)`

## `Kerf.Modeling.CenterArc`

- `Make(Point3D, Double, Angle, Angle)`
- `Make(Point3D, Double, Angle, CurveExtent)`

## `Kerf.Modeling.ColorExtensions`

- `get_White()` (called, no assertion reached)

## `Kerf.Modeling.ConstrainedArcs`

- `Make(Tangent, Double, Tangent, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `Make(Tangent, Point3D, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `Make(Tangent, Tangent, Double, Sagitta, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `Make(Tangent, Tangent, Tangent, Sagitta, Func<ShapeList<Edge>, IEnumerable<Edge>>)`

## `Kerf.Modeling.ConstrainedLines`

- `Make(Tangent, Axis3D, Angle, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `Make(Tangent, Axis3D, Vector3D, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `Make(Tangent, Tangent, Func<ShapeList<Edge>, IEnumerable<Edge>>)`

## `Kerf.Modeling.CounterBoreHole`

- `Make(Double, Double, Double, Double)`

## `Kerf.Modeling.CounterSinkHole`

- `Make(Double, Double, Double, Angle?)`

## `Kerf.Modeling.Curve`

- `Intersect(IEnumerable<IShape>)`
- `Wires(Select)`
- `op_BitwiseAnd(Curve, IEnumerable<ModelShape>)`
- `op_BitwiseAnd(Curve, IEnumerable<Shape>)`

## `Kerf.Modeling.CurveJoin`

- `.ctor(Int32, Point3D, Angle, Boolean)`

## `Kerf.Modeling.Cylinder`

- `Make(Double, Double, Angle?, Placement?, Alignment?)`

## `Kerf.Modeling.DoubleTangentArc`

- `Make(Point3D, Vector3D, IShape1D, Keep)`

## `Kerf.Modeling.DxfLayer`

- `get_Color()`
- `get_LineType()`
- `get_LineWeight()`
- `get_Name()`

## `Kerf.Modeling.DxfWriteOptions`

- `get_DefaultLayer()`
- `get_FillOutlines()`
- `get_TextOutput()`
- `get_Tolerance()`
- `get_Unit()`
- `get_Version()`

## `Kerf.Modeling.EdgeExtensions`

- `FindIntersections(Edge, Axis3D, Double?)`
- `FindIntersections(Edge, Double?)`

## `Kerf.Modeling.EllipticalCenterArc`

- `Make(Point3D, Double, Double, Angle, Angle?, Angle)`
- `Make(Point3D, Double, Double, Angle, CurveExtent, Angle)`

## `Kerf.Modeling.EllipticalStartArc`

- `Make(Point3D, Vector3D, Double, Double, Angle, Angle?, Vector3D?)`

## `Kerf.Modeling.EncloseOptions`

- `get_Default()`
- `get_Tolerance()`

## `Kerf.Modeling.Export2D`

- `LineTypeScale(LengthUnit)`

## `Kerf.Modeling.FaceFigure`

- `.ctor(Face, Figure, FigureReference)`
- `get_Face()`

## `Kerf.Modeling.FacePick`

- `get_At()`
- `get_Face()`
- `set_Face(Face)`

## `Kerf.Modeling.FilletPolyline`

- `Make(IEnumerable<Point3D>, Double, Boolean)`
- `Make(IEnumerable<Point3D>, IEnumerable<Double>, Boolean)`

## `Kerf.Modeling.Hole`

- `Make(Double, Double)`

## `Kerf.Modeling.HyperbolicCenterArc`

- `Make(Point3D, Double, Double, Angle, Angle?, Angle)`
- `Make(Point3D, Double, Double, Angle, CurveExtent, Angle)`

## `Kerf.Modeling.ImportOptions`

- `get_Limits()`
- `get_Name()`

## `Kerf.Modeling.IntersectingLine`

- `Make(Point3D, Vector3D, Shape)`

## `Kerf.Modeling.Line`

- `Make(IEnumerable<Point3D>)`
- `Make(Point3D, Point3D)`

## `Kerf.Modeling.LineTypeDefinition`

- `.ctor(String, String, ImmutableArray<Double>)`
- `get_Description()`

## `Kerf.Modeling.LoftConnector`

- `get_From()`
- `get_Section()`
- `get_To()`

## `Kerf.Modeling.LoftRail`

- `get_Path()`
- `get_Tag()`
- `set_Path(Curve)`
- `set_Tag(String)`

## `Kerf.Modeling.LoftReport`

- `.ctor()`
- `set_AppliedTolerance(AppliedTolerance)`
- `set_Centerline(CenterlineReport)`
- `set_Connectors(ImmutableArray<Connector>)`
- `set_End(EndReport)`
- `set_Holes(ImmutableArray<HoleChain>)`
- `set_Interpolation(LoftInterpolation)`
- `set_LargestDegree(ValueTuple<Int32, Int32>)`
- `set_LateralFaceCount(Int32)`
- `set_LateralFaces(LoftLateralFaces)`
- `set_Overshoot(OvershootReport)`
- `set_Pairing(LoftPairing)`
- `set_PairingDeviation(Figure)`
- `set_PoleCount(Int32)`
- `set_Rails(ImmutableArray<RailReport>)`
- `set_Seams(ImmutableArray<Point3D>)`
- `set_Start(EndReport)`
- `set_Twists(ImmutableArray<Angle>)`

## `Kerf.Modeling.LoftReport.CenterlineReport`

- `.ctor()`
- `get_TightestPoint()`
- `set_Crossings(ImmutableArray<Point3D>)`
- `set_Deviation(Figure)`
- `set_Fitted(Boolean)`
- `set_LargestBlendTilt(Angle)`
- `set_LargestTilt(Angle)`
- `set_TightestPoint(Point3D)`
- `set_TightestRadius(Double)`
- `set_TightestRatio(Double)`
- `set_Tilts(ImmutableArray<Angle>)`

## `Kerf.Modeling.LoftReport.Connector`

- `.ctor(Int32, Point3D, Point3D, Boolean, Boolean)`
- `get_Rail()`
- `set_Rail(Int32?)`
- `set_Tag(String)`

## `Kerf.Modeling.LoftReport.EndReport`

- `.ctor(SectionCondition, Angle?, Angle?)`
- `get_CurvatureAlongSectionAt()`
- `set_CurvatureAlongSection(Figure?)`
- `set_CurvatureAlongSectionAt(Point3D?)`
- `set_CurvatureFromRequested(Figure?)`
- `set_CurvatureFromRequestedAt(Point3D?)`
- `set_CurvatureFromRequestedBound(Figure?)`
- `set_Proved(Boolean?)`
- `set_Runs(ImmutableArray<EndRun>)`
- `set_SectionMoved(Figure?)`
- `set_SectionMovedAt(Point3D?)`
- `set_Weight(Double?)`

## `Kerf.Modeling.LoftReport.EndRun`

- `.ctor(Int32, Int32, Point3D, Point3D, Int32, LoftRunFound, ImmutableArray<Int32>)`

## `Kerf.Modeling.LoftReport.HoleChain`

- `.ctor(ImmutableArray<Int32>, ImmutableArray<Point3D>, ImmutableArray<Connector>, Int32)`
- `get_Seams()`
- `set_LateralFaces(LoftLateralFaces)`

## `Kerf.Modeling.LoftReport.OvershootReport`

- `.ctor()`
- `get_At()`
- `set_At(Point3D)`
- `set_Largest(Figure)`
- `set_Proved(Boolean)`
- `set_Span(Int32)`

## `Kerf.Modeling.LoftReport.RailReport`

- `.ctor()`
- `set_Crossings(ImmutableArray<Point3D>)`
- `set_CurvatureJump(Figure)`
- `set_Deviation(Figure)`
- `set_Fitted(Boolean)`
- `set_ParameterSpread(Figure)`
- `set_Strain(Figure)`
- `set_TrimmedEnd(Boolean)`
- `set_TrimmedStart(Boolean)`

## `Kerf.Modeling.LoftedPart`

- `.ctor(Part, LoftReport)`

## `Kerf.Modeling.LoftedSurface`

- `.ctor(Sketch, LoftReport)`

## `Kerf.Modeling.MeshNode`

- `get_Warnings()`

## `Kerf.Modeling.ModelExtrudeOptions`

- `get_ReverseHoleTaper()`
- `get_RoundedCorners()`
- `get_TaperCorners()`

## `Kerf.Modeling.ModelLoftOptions`

- `get_Centerline()`
- `get_Connectors()`
- `get_CornerPairing()`
- `get_Default()`
- `get_RailsByHeight()`
- `get_Seams()`
- `get_Tags()`
- `get_Tolerance()`

## `Kerf.Modeling.ModelOffsetOptions`

- `get_Tolerance()`

## `Kerf.Modeling.ModelRevolveOptions`

- `get_Clean()`
- `get_Default()`

## `Kerf.Modeling.ModelShape`

- `EdgesMadeBy(IEnumerable<ModelShape>, MadeByIncluding)`
- `Shells(Select)`
- `VerticesMadeBy(IEnumerable<ModelShape>, MadeByIncluding)`
- `Wires(Select)`
- `op_Explicit(ModelShape)`

## `Kerf.Modeling.ModelShapeOperations`

- `Scaled(Assembly, Vector3D, Point3D?)`
- `Scaled(ModelShape, Vector3D, Point3D?)`
- `ToSplines(Curve, Int32, Double?, Boolean)`
- `TransformGeometry(Sketch, GeneralTransform3D)`
- `TransformShape(Curve, GeneralTransform3D)`
- `TransformShape(Sketch, GeneralTransform3D)`

## `Kerf.Modeling.ModelThickenOptions`

- `get_Tolerance()`

## `Kerf.Modeling.ModelingDiagnostics`

- `get_AssuranceInvalid()`
- `get_BridgeNotContinuous()`
- `get_EncloseNoVolume()`
- `get_ExtrudeFailed()`
- `get_FaceFailed()`
- `get_HoleChangedSolids()`
- `get_HoleFailed()`
- `get_LoftRailAtCenter()`
- `get_LoftRailFitted()`
- `get_LoftRailOffTag()`
- `get_LoftTagsCollapse()`
- `get_NothingExported()`
- `get_PatchDegenerate()` (called, no assertion reached)
- `get_PatchFailed()`
- `get_SweepCreases()`
- `get_SweepHolesAmbiguous()`
- `get_SweepHolesDiffer()`
- `get_SweepRunsOn()`
- `get_SweepTurnsOver()`

## `Kerf.Modeling.ModelingTolerances`

- `.ctor()`
- `get_Chamfer()`
- `get_Curve()`
- `get_ExportDeflection()`
- `get_Fillet()`
- `get_Loft()`
- `get_Network()`
- `get_Offset()`
- `get_Patch()`
- `get_Query()`
- `get_Search()`
- `get_Sewing()`
- `get_Sweep()`
- `get_WarningThreshold()`
- `set_Chamfer(ToleranceRule)`
- `set_ExportDeflection(ToleranceRule)`
- `set_Loft(ToleranceRule)`
- `set_Network(ToleranceRule)`
- `set_Offset(ToleranceRule)`
- `set_Query(ToleranceRule)`
- `set_Search(ToleranceRule)`
- `set_Sewing(ToleranceRule)`
- `set_Sweep(ToleranceRule)`

## `Kerf.Modeling.NetworkCurveReport`

- `.ctor(Int32, Int32, Boolean, Figure, Angle?, Figure?)`

## `Kerf.Modeling.NetworkSurface`

- `get_Options()`

## `Kerf.Modeling.NetworkSurfaceOptions`

- `get_AngularTolerance()`
- `get_CurvatureTo()`
- `get_CurvatureTolerance()`
- `get_Fit()`
- `get_TangentTo()`
- `get_Tolerance()`

## `Kerf.Modeling.NetworkSurfaceReport`

- `.ctor(Boolean, AppliedTolerance, Figure, Double, Boolean, Boolean, Int32, Figure?, ImmutableArray<NetworkCurveReport>, ImmutableArray<NetworkCurveReport>, Angle?, Figure?)`

## `Kerf.Modeling.Opening`

- `.ctor(ImmutableArray<Edge>, Wire?, Figure?, Point3D?)`

## `Kerf.Modeling.Operations`

- `Chamfer(IShape, IEnumerable<Vertex>, Double, Angle, Edge?)`
- `Extrude(IEnumerable<IShape>, Until, Shape, ModelExtrudeOptions)`
- `Offset(IEnumerable<Curve>, Double, ModelOffsetOptions)`
- `Scale(IEnumerable<Curve>, Double, Point3D?)`
- `Scale(IEnumerable<Curve>, Vector3D, Point3D?)`
- `Scale(IEnumerable<IShape>, Vector3D, Point3D?)`
- `Scale(IEnumerable<Sketch>, Double, Point3D?)`
- `Split(IEnumerable<Curve>, Frame3D, Keep)`
- `Split(IEnumerable<IShape>, IShape2D, Keep)`
- `Split(IEnumerable<Sketch>, Frame3D, Keep)`
- `Split(IEnumerable<Sketch>, IShape2D, Keep)`

## `Kerf.Modeling.ParabolicCenterArc`

- `Make(Point3D, Double, Angle, Angle?, Angle)`
- `Make(Point3D, Double, Angle, CurveExtent, Angle)`

## `Kerf.Modeling.Patch`

- `get_Options()`

## `Kerf.Modeling.PatchEdgeReport`

- `.ctor(Edge, Edge, Figure, Face?, PatchTangentMatch?, Angle?, Figure?, Point3D?)`
- `get_TangentAngle()`

## `Kerf.Modeling.PatchOptions`

- `get_AngularTolerance()`
- `get_CurvatureTo()`
- `get_CurvatureTolerance()`
- `get_MaxDegree()`
- `get_MaxSegments()`
- `get_Points()`
- `get_TangentTo()`
- `get_Tolerance()`
- `set_AngularTolerance(Angle)`

## `Kerf.Modeling.PatchReport`

- `.ctor(PatchConstruction, Int32, AppliedTolerance, Figure, Angle?, ImmutableArray<PatchEdgeReport>, ImmutableArray<Double>, Figure?)`

## `Kerf.Modeling.PolarLine`

- `Make(Point3D, CurveExtent, Angle?, Vector3D?)`
- `Make(Point3D, Double, Angle?, Vector3D?, LengthMode)`

## `Kerf.Modeling.Polygon`

- `Make(IEnumerable<Point3D>, Angle, Alignment?)`
- `Make(Point3D[])`

## `Kerf.Modeling.ProjectedCurve`

- `get_Options()`

## `Kerf.Modeling.ProjectionOptions`

- `get_Default()`
- `get_Direction()`
- `get_Near()`
- `get_Tolerance()`

## `Kerf.Modeling.ProjectionReport`

- `.ctor(Figure, AppliedTolerance, Boolean, Int32, Int32, Double, Double)`

## `Kerf.Modeling.RadiusArc`

- `Make(Point3D, Point3D, Double, Boolean)`

## `Kerf.Modeling.Rectangle`

- `Make(Double, Double, Angle, Alignment?)`

## `Kerf.Modeling.RectangleRounded`

- `Make(Double, Double, Double, Angle, Alignment?)`

## `Kerf.Modeling.RegularPolygon`

- `Make(Double, Int32, Boolean, Angle, Alignment?)`

## `Kerf.Modeling.SagittaArc`

- `Make(Point3D, Point3D, Double)`

## `Kerf.Modeling.SectionCondition.Along`

- `get_Direction()`
- `get_Weight()`
- `set_Direction(Vector3D)`
- `set_Weight(Double)`

## `Kerf.Modeling.SectionCondition.Curvature`

- `get_Faces()`
- `get_Picks()`
- `set_Faces(ImmutableArray<Face>)`
- `set_Weight(Double?)`

## `Kerf.Modeling.SectionCondition.Perpendicular`

- `get_Weight()`
- `set_Taper(Angle)`
- `set_Weight(Double)`

## `Kerf.Modeling.SectionCondition.Tangent`

- `get_Faces()`
- `get_Picks()`
- `set_Faces(ImmutableArray<Face>)`

## `Kerf.Modeling.SectionCurve`

- `get_Options()`

## `Kerf.Modeling.SectionCurveOptions`

- `get_Default()`
- `get_Near()`
- `get_Tolerance()`

## `Kerf.Modeling.SectionCurveReport`

- `.ctor(Figure, AppliedTolerance, Boolean, Int32, Int32, Double?, Double?)`

## `Kerf.Modeling.SectionPoint.Near`

- `get_Point()`

## `Kerf.Modeling.SectionPoint.Vertex`

- `get_Index()`

## `Kerf.Modeling.Selector`

- `Equals(Selector)`
- `get_ShapeKind()`

## `Kerf.Modeling.Selector.Between`

- `get_Axis()`
- `get_IncludeMaximum()`
- `get_IncludeMinimum()`
- `get_Maximum()`
- `get_Minimum()`

## `Kerf.Modeling.Selector.GroupByAxis`

- `get_Digits()`

## `Kerf.Modeling.Selector.GroupByConvexity`

- `get_Index()`

## `Kerf.Modeling.Selector.GroupByKey`

- `get_Digits()`

## `Kerf.Modeling.Selector.NotOfConvexity`

- `get_Convexity()`

## `Kerf.Modeling.Selector.NotOfGeometryKind`

- `get_GeometryKind()`

## `Kerf.Modeling.Selector.NotParallelTo`

- `.ctor(Axis3D, Angle)`
- `get_Axis()`
- `get_Tolerance()`

## `Kerf.Modeling.Selector.NotParallelToPlane`

- `.ctor(Frame3D)` (called, no assertion reached)
- `get_Frame()`
- `get_PlanarTolerance()`
- `get_Tolerance()`

## `Kerf.Modeling.Selector.OfConvexity`

- `get_Convexity()`

## `Kerf.Modeling.Selector.OrderByAxis`

- `get_Axis()`
- `get_Descending()`

## `Kerf.Modeling.Selector.OrderByDistanceTo`

- `get_Descending()`
- `get_Point()`

## `Kerf.Modeling.Selector.OrderByKey`

- `get_Descending()`
- `get_Key()`

## `Kerf.Modeling.Selector.ParallelTo`

- `get_Tolerance()`

## `Kerf.Modeling.Selector.ParallelToPlane`

- `get_Tolerance()`

## `Kerf.Modeling.Selector.Tagged`

- `get_Tag()`

## `Kerf.Modeling.Selector.WithValue`

- `get_Key()`
- `get_Tolerance()`
- `get_Value()`

## `Kerf.Modeling.Selector.WithoutValue`

- `.ctor(ShapeKey, Double, Double?)` (called, no assertion reached)
- `get_Key()`
- `get_Tolerance()`
- `get_Value()`

## `Kerf.Modeling.ShapeOperations`

- `Located(T, Placement)`
- `Moved(T, Placement)`

## `Kerf.Modeling.SheetOptions`

- `get_Default()`
- `get_MergeCoplanar()`
- `get_Tolerance()`

## `Kerf.Modeling.Sketch`

- `Intersect(IEnumerable<IShape>)`
- `op_BitwiseAnd(Sketch, IEnumerable<ModelShape>)`
- `op_BitwiseAnd(Sketch, Shape)`

## `Kerf.Modeling.SlotCenterPoint`

- `Make(Point3D, Point3D, Double, Angle)`

## `Kerf.Modeling.SlotCenterToCenter`

- `Make(Double, Double, Angle)`

## `Kerf.Modeling.SlotCurve`

- `Make(IShape1D, Double, Angle)`

## `Kerf.Modeling.SlotOverall`

- `Make(Double, Double, Angle, Alignment?)`

## `Kerf.Modeling.Sphere`

- `Make(Double, Angle?, Angle?, Angle?, Placement?, Alignment?)`

## `Kerf.Modeling.Spline`

- `get_IsPeriodic()`

## `Kerf.Modeling.SplinePoint`

- `Equals(SplinePoint)`
- `get_Weight()`

## `Kerf.Modeling.SplineTangent.PerpendicularTo`

- `get_Plane()`

## `Kerf.Modeling.SplineTangent.TangentToFace`

- `get_Face()`

## `Kerf.Modeling.Superellipse`

- `Make(Double, Double, Double, Int32, Angle, Alignment?)`

## `Kerf.Modeling.SweepCornerReport`

- `.ctor(Int32, Point3D, Angle, SweepCorners)`
- `get_Join()`
- `get_Point()`

## `Kerf.Modeling.SweepReport`

- `.ctor(ModelSweepFrame, Angle, Angle?, Double, Double, Double, Double, Point3D, ImmutableArray<SweepCornerReport>, Angle, Point3D)`
- `get_TightestAt()`
- `get_TightestExtent()`
- `get_TightestPoint()`
- `get_TiltPoint()`
- `set_AppliedTolerance(AppliedTolerance)`

## `Kerf.Modeling.Swept`

- `.ctor(T, SweepReport)`

## `Kerf.Modeling.TaggedPoint`

- `.ctor(Point3D, Vertex?, Edge?, Double?)`

## `Kerf.Modeling.TangentArc`

- `Make(IEnumerable<Point3D>, Vector3D, Boolean)`
- `Make(Point3D, Point3D, Vector3D, Boolean)`

## `Kerf.Modeling.TangentRadiusArc`

- `Make(Point3D, Vector3D, Double, Angle)`
- `Make(Point3D, Vector3D, Double, CurveExtent)`

## `Kerf.Modeling.ThreePointArc`

- `Make(IEnumerable<Point3D>)`

## `Kerf.Modeling.ToleranceRule`

- `get_FeatureFactor()`
- `get_Floor()`
- `get_PartFactor()`
- `set_FeatureFactor(Double)`
- `set_PartFactor(Double)`

## `Kerf.Modeling.Torus`

- `Make(Double, Double, Angle, Angle?, Angle?, Placement?, Alignment?)`

## `Kerf.Modeling.Triangle`

- `Make(Double?, Double?, Double?, Angle?, Angle?, Angle?, Alignment?, Angle)`

## `Kerf.Offsets.Offset2DOptions`

- `get_CheckResult()`
- `set_CheckResult(Boolean)`

## `Kerf.Offsets.OffsetDiagnostics`

- `get_BadNormals()`
- `get_C0Geometry()`
- `get_CannotExtendEdge()`
- `get_CannotFuseVertices()`
- `get_CannotTrimEdges()`
- `get_ComputationFailed()`
- `get_CrossesItself()`
- `get_InvalidShellCount()`
- `get_MixedConnectivity()`
- `get_NonClosedShell()`
- `get_NotAtDistance()`
- `get_NotConnectedShell()`
- `get_NotPlanar()`
- `get_NullInput()`
- `get_NullOffset()`
- `get_UserBreak()`
- `get_WallFaceFailed()`
- `get_WrongSide()`

## `Kerf.Offsets.OffsetOptions`

- `get_CheckResult()`

## `Kerf.TimeLimitExceededException`

- `.ctor(TimeSpan, CancellationToken, Exception)`

## `Kerf.Topology.Shape`

- `WithComplementedOrientation()`

## `Kerf.Topology.ShapeHistoryEntry`

- `get_Results()`

## `Kerf.Topology.SurfaceCurvature`

- `.ctor(Double, Double, Direction3D)`
