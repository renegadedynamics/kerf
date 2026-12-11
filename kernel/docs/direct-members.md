# Public members no test calls directly

Written by `tools/direct-members.cs` from the IL of the Release test assemblies (unit 11J). `public-members.md`
counts a member as called if any line of it ran, through any other member; this counts it only if a test assembly's
own code names it. "Checked" means that the test naming it, or a test reaching the helper naming it, also reaches
an assertion: a filter against tests that only call, not a proof that this member's result is what was asserted.
An override counts when its base's declaration is named, since C# names the least derived one. The Draw-lite
harness isn't a test assembly, so what only its commands name doesn't count.

Measured: 5,256 members; called directly 4,802; of them checked 4,791; no direct test 454. From 14,265 test methods. Not measured: 34 abstract, 1,138 compiler-written, 38 overrides of `object`'s members on classes (the IL can't show them).

| Assembly | Members | Direct | Checked | No direct test |
|---|---:|---:|---:|---:|
| Kerf.Kernel.Foundation | 1,314 | 1,280 | 1,279 | 34 |
| Kerf.Kernel.ModelingData | 1,014 | 1,005 | 1,005 | 9 |
| Kerf.Kernel.ModelingAlgorithms | 1,186 | 964 | 958 | 222 |
| Kerf.Kernel.DataExchange | 199 | 165 | 165 | 34 |
| Kerf.Modeling | 1,543 | 1,388 | 1,384 | 155 |

| Namespace | Members | Direct | Checked | No direct test |
|---|---:|---:|---:|---:|
| `Kerf` | 97 | 96 | 96 | 1 |
| `Kerf.Booleans` | 46 | 41 | 41 | 5 |
| `Kerf.Construction` | 219 | 186 | 186 | 33 |
| `Kerf.Drawing` | 221 | 176 | 175 | 45 |
| `Kerf.Exchange` | 199 | 165 | 165 | 34 |
| `Kerf.Features` | 25 | 16 | 16 | 9 |
| `Kerf.Fillets` | 79 | 65 | 64 | 14 |
| `Kerf.Fonts` | 87 | 84 | 84 | 3 |
| `Kerf.Geometry` | 1,978 | 1,899 | 1,897 | 79 |
| `Kerf.Healing` | 125 | 112 | 110 | 13 |
| `Kerf.Measurement` | 86 | 69 | 69 | 17 |
| `Kerf.Meshing` | 121 | 102 | 101 | 19 |
| `Kerf.Modeling` | 1,543 | 1,388 | 1,384 | 155 |
| `Kerf.Offsets` | 57 | 36 | 36 | 21 |
| `Kerf.Topology` | 373 | 367 | 367 | 6 |

## `Kerf.Booleans.BooleanDiagnostics`

- `get_Passed()`

## `Kerf.Booleans.BooleanOperations`

- `CheckToleranceGrowth(IReadOnlyList<Shape>, IReadOnlyList<Shape>, Shape)`
- `RetryWithSpheresTurned(BooleanKind, IReadOnlyList<Shape>, IReadOnlyList<Shape>, Shape, BooleanOptions, CancellationToken)`

## `Kerf.Booleans.BooleanOptions`

- `get_CheckResult()`
- `get_ParallelVolumes()`

## `Kerf.Color`

- `Equals(Color)`

## `Kerf.Construction.ConstructionDiagnostics`

- `get_CurveProjectionFailed()`
- `get_DegeneratePolygon()`
- `get_DifferentPointsOnClosedCurve()`
- `get_DisconnectedShell()`
- `get_EmptyShell()`
- `get_EmptyWire()`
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
- `get_SweepFolds()`
- `get_WireNotConnected()`

## `Kerf.Construction.ExtrudeOptions`

- `get_CheckResult()`

## `Kerf.Construction.FillConstraint`

- `set_AdjacentFace(Face?)`

## `Kerf.Construction.FillOptions`

- `get_CheckResult()`
- `set_CheckResult(Boolean)`

## `Kerf.Construction.LoftOptions`

- `get_CheckResult()`

## `Kerf.Construction.SweepOptions`

- `get_CheckResult()`
- `get_TryOtherFrames()`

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
- `get_Malformed()`
- `get_PartNotWritten()`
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
- `set_AddMaterial(Boolean)`
- `set_CheckResult(Boolean)`
- `set_Face(Face?)`

## `Kerf.Features.SplitFacesResult`

- `.ctor(Shape, ShapeHistory, ImmutableArray<Face>, ImmutableArray<Face>)`

## `Kerf.Fillets.ChamferOptions`

- `get_CheckResult()`
- `get_TightCorners()`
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

## `Kerf.Geometry.ApproximationOptions`

- `get_Continuity()`
- `get_Default()`
- `get_MaxDegree()`
- `get_MinDegree()`
- `get_Parametrization()`
- `get_Smoothing()`
- `get_Tolerance()`
- `set_Continuity(Continuity)`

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
- `get_Point()`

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

- `Arc(Hyperbola3D, Double, Double, Boolean)`
- `Arc(Parabola3D, Double, Double, Boolean)`

## `Kerf.Geometry.InterpolationOptions`

- `get_Default()`
- `get_Parameters()`
- `get_Periodic()`
- `get_ScaleTangents()`
- `get_Tangents()`
- `get_Tolerance()`
- `set_ScaleTangents(Boolean)`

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

## `Kerf.Geometry.LineCurve2D`

- `get_Axis()`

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

## `Kerf.Geometry.SurfacePoint`

- `get_U()`
- `get_V()`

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
- `op_Inequality(Vector3D, Vector3D)`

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

- `get_CheckResult()`
- `set_AllowInternalEdges(Boolean)` (called, no assertion reached)
- `set_ConcatBSplines(Boolean)` (called, no assertion reached)

## `Kerf.Healing.ValidationReport`

- `.ctor()`
- `ToDiagnostic(String)`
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

## `Kerf.Modeling.ColorExtensions`

- `get_White()` (called, no assertion reached)

## `Kerf.Modeling.Curve`

- `Intersect(IEnumerable<IShape>)`
- `Subtract(IEnumerable<IShape>)`
- `Wires(Select)`
- `op_BitwiseAnd(Curve, IEnumerable<ModelShape>)`
- `op_BitwiseAnd(Curve, IEnumerable<Shape>)`

## `Kerf.Modeling.DxfLayer`

- `get_Color()`
- `get_LineType()`
- `get_LineWeight()`
- `get_Name()`

## `Kerf.Modeling.EdgeExtensions`

- `FindIntersections(Edge, Axis, Double)`
- `FindIntersections(Edge, Double)`

## `Kerf.Modeling.Export2D`

- `LineTypeScale(LengthUnit)`

## `Kerf.Modeling.ImportOptions`

- `get_Limits()`
- `get_Name()`

## `Kerf.Modeling.LineTypeDefinition`

- `.ctor(String, String, ImmutableArray<Double>)`
- `get_Description()`

## `Kerf.Modeling.LoftConnector`

- `get_From()`
- `get_Section()`
- `get_To()`

## `Kerf.Modeling.LoftReport`

- `.ctor()`
- `set_Connectors(ImmutableArray<Connector>)`
- `set_End(EndReport)`
- `set_LateralFaceCount(Int32)`
- `set_Pairing(LoftPairing)`
- `set_PairingDeviation(Double)`
- `set_Seams(ImmutableArray<Point3D>)`
- `set_Start(EndReport)`
- `set_Twists(ImmutableArray<Double>)`

## `Kerf.Modeling.LoftReport.Connector`

- `.ctor(Int32, Point3D, Point3D, Boolean, Boolean)`
- `get_Section()`

## `Kerf.Modeling.LoftReport.EndReport`

- `.ctor(SectionCondition, Double, Double?)`

## `Kerf.Modeling.LoftedPart`

- `.ctor(Part, LoftReport)`

## `Kerf.Modeling.ModelExtrudeOptions`

- `get_RoundedCorners()`
- `get_TaperCorners()`

## `Kerf.Modeling.ModelLoftOptions`

- `get_Connectors()`
- `get_Default()`
- `get_End()`
- `get_Seams()`
- `get_Start()`

## `Kerf.Modeling.ModelShape`

- `EdgesMadeBy(IEnumerable<ModelShape>, MadeByIncluding)`
- `Shells(Select)`
- `VerticesMadeBy(IEnumerable<ModelShape>, MadeByIncluding)`
- `Wires(Select)`
- `op_Explicit(ModelShape)`

## `Kerf.Modeling.ModelingDiagnostics`

- `get_ExtrudeFailed()`
- `get_FaceFailed()`
- `get_HoleChangedSolids()`
- `get_HoleFailed()`
- `get_LoftInexact()`
- `get_NothingExported()`

## `Kerf.Modeling.Operations`

- `MakeAirfoil(String, Int32, Boolean)`
- `MakeBSpline(IEnumerable<Point3D>, IEnumerable<Double>, Int32, IEnumerable<Double>, Boolean)`
- `MakeBezier(IEnumerable<Point3D>, IReadOnlyList<Double>)`
- `MakeBezier(Point3D[])`
- `MakeBlendCurve(Edge, Edge, Continuity, ValueTuple<Point3D, Point3D>?, ValueTuple<Double, Double>?)`
- `MakeBox(Double, Double, Double, Rotation, Alignment?)`
- `MakeCenterArc(Point3D, Double, Double, CurveExtent)`
- `MakeCenterArc(Point3D, Double, Double, Double)`
- `MakeCircle(Double, Double, Alignment?)`
- `MakeConstrainedArcs(Tangent, Double, Tangent, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedArcs(Tangent, Point3D, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedArcs(Tangent, Tangent, Double, Sagitta, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedArcs(Tangent, Tangent, Tangent, Sagitta, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedLines(Tangent, Axis, Double, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedLines(Tangent, Axis, Vector3D, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeConstrainedLines(Tangent, Tangent, Func<ShapeList<Edge>, IEnumerable<Edge>>)`
- `MakeCounterBoreHole(Double, Double, Double, Double)`
- `MakeCounterSinkHole(Double, Double, Double, Double)`
- `MakeCylinder(Double, Double, Double, Rotation, Alignment?)`
- `MakeDoubleTangentArc(Point3D, Vector3D, IShape1D, Keep)`
- `MakeEllipticalCenterArc(Point3D, Double, Double, Double, CurveExtent, Double)`
- `MakeEllipticalCenterArc(Point3D, Double, Double, Double, Double, Double)`
- `MakeEllipticalStartArc(Point3D, Vector3D, Double, Double, Double, Double?, Vector3D?)`
- `MakeFilletPolyline(IEnumerable<Point3D>, Double, Boolean)`
- `MakeFilletPolyline(IEnumerable<Point3D>, IEnumerable<Double>, Boolean)`
- `MakeHelix(Double, Double, Double, Point3D?, Vector3D?, Double, Boolean)`
- `MakeHole(Double, Double)`
- `MakeHyperbolicCenterArc(Point3D, Double, Double, Double, CurveExtent, Double)`
- `MakeHyperbolicCenterArc(Point3D, Double, Double, Double, Double, Double)`
- `MakeIntersectingLine(Point3D, Vector3D, Shape)`
- `MakeLine(IEnumerable<Point3D>)`
- `MakeLine(Point3D, Point3D)`
- `MakeParabolicCenterArc(Point3D, Double, Double, CurveExtent, Double)`
- `MakeParabolicCenterArc(Point3D, Double, Double, Double, Double)`
- `MakePolarLine(Point3D, CurveExtent, Double?, Vector3D?)`
- `MakePolarLine(Point3D, Double, Double?, Vector3D?, LengthMode)`
- `MakePolygon(IEnumerable<Point3D>, Double, Alignment?)`
- `MakePolygon(Point3D[])`
- `MakePolyline(IEnumerable<Point3D>, Boolean)`
- `MakePolyline(Point3D[])`
- `MakeRadiusArc(Point3D, Point3D, Double, Boolean)`
- `MakeRectangle(Double, Double, Double, Alignment?)`
- `MakeRectangleRounded(Double, Double, Double, Double, Alignment?)`
- `MakeRegularPolygon(Double, Int32, Boolean, Double, Alignment?)`
- `MakeSagittaArc(Point3D, Point3D, Double)`
- `MakeSlotCenterPoint(Point3D, Point3D, Double, Double)`
- `MakeSlotCenterToCenter(Double, Double, Double)`
- `MakeSlotCurve(IShape1D, Double, Double)`
- `MakeSlotOverall(Double, Double, Double, Alignment?)`
- `MakeSphere(Double, Double, Double, Double, Rotation, Alignment?)`
- `MakeSpline(IEnumerable<Point3D>, IEnumerable<Vector3D>, IEnumerable<Double>, Boolean)`
- `MakeSpline(Point3D[])`
- `MakeSuperellipse(Double, Double, Double, Int32, Double, Alignment?)`
- `MakeTangentArc(IEnumerable<Point3D>, Vector3D, Boolean)`
- `MakeTangentArc(Point3D, Point3D, Vector3D, Boolean)`
- `MakeTangentRadiusArc(Point3D, Vector3D, Double, CurveExtent)`
- `MakeTangentRadiusArc(Point3D, Vector3D, Double, Double)`
- `MakeThreePointArc(IEnumerable<Point3D>)`
- `MakeThreePointArc(Point3D, Point3D, Point3D)`
- `MakeTorus(Double, Double, Double, Double, Double, Rotation, Alignment?)`
- `MakeTriangle(Double?, Double?, Double?, Double?, Double?, Double?, Alignment?, Double)`

## `Kerf.Modeling.SectionCondition.Along`

- `get_Direction()`
- `get_Weight()`
- `set_Direction(Vector3D)`
- `set_Weight(Double)`

## `Kerf.Modeling.SectionCondition.Perpendicular`

- `get_Weight()`
- `set_Weight(Double)`

## `Kerf.Modeling.SectionCondition.Tangent`

- `get_Faces()`
- `get_Weight()`
- `set_Faces(ImmutableArray<Face>)`
- `set_Weight(Double)`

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

- `get_Axis()`
- `get_Tolerance()`

## `Kerf.Modeling.Selector.NotParallelToPlane`

- `.ctor(Plane, Double)` (called, no assertion reached)
- `get_Plane()`
- `get_Tolerance()`

## `Kerf.Modeling.Selector.OfConvexity`

- `get_Convexity()`

## `Kerf.Modeling.Selector.OrderByAxis`

- `.ctor(Axis, Boolean)` (called, no assertion reached)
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

- `get_Plane()`
- `get_Tolerance()`

## `Kerf.Modeling.Selector.WithValue`

- `get_Key()`
- `get_Tolerance()`
- `get_Value()`

## `Kerf.Modeling.Selector.WithoutValue`

- `.ctor(ShapeKey, Double, Double)` (called, no assertion reached)
- `get_Key()`
- `get_Tolerance()`
- `get_Value()`

## `Kerf.Modeling.Sketch`

- `Intersect(IEnumerable<IShape>)`
- `op_BitwiseAnd(Sketch, IEnumerable<ModelShape>)`
- `op_BitwiseAnd(Sketch, Shape)`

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

## `Kerf.Topology.CompositeSolid`

- `get_Placement()`

## `Kerf.Topology.Compound`

- `get_Placement()`

## `Kerf.Topology.ShapeHistoryEntry`

- `get_Results()`

## `Kerf.Topology.Shell`

- `get_Placement()`

## `Kerf.Topology.SurfaceCurvature`

- `.ctor(Double, Double, Direction3D)`

## `Kerf.Topology.Wire`

- `get_Placement()`
