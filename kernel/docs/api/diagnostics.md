# Diagnostics: the codes

*Unit 10F, 3 November 2026. The types are in [README.md](README.md), section 2; decision 1349 (question 61) made the
codes strings.*

**Licence:** this document is written for Kerf, not derived from OCCT. Beside the kernel's licence (LGPL 2.1 with the
Open CASCADE exception), its author releases it under the Apache License 2.0, so that it can travel with Kerf.Modeling's
documents (the kerf-cad skill, `skill/`; decision 3143).

A `Diagnostic` has a `Severity` (`Info`, `Warning` or `Error`, in that order), a `Code`, a plain `Message`, the sub-shapes it concerns
(`diagnostic.Shapes`, from Kerf.Kernel.ModelingData), the things it concerns that the caller named by id (`Ids`: a
sketch's constraints and entities, from Kerf.Sketching; batch K4) and the numbers a program needs, by name (`Values`,
read with `TryGetValue`; Swarf's request 14). The code, the shapes, the ids and the values are for programs and stay
stable; the message is for people and may be reworded. A code that carries values says which below.

**Severities** (decision 3371): an error is why an operation failed; a warning, on a success, deserves the caller's
attention; an info, on a success, is worth knowing and needs none (what the operation did, slowly or another way, with a
result as sure as if it hadn't). Only `boolean.made-again-closed` is an info so far, where it is vouched for (decision
3373, below). A program that
lists diagnostics may show infos apart, or not at all; `severity >= Severity.Warning` asks for attention. An info is
carried as a warning is (on the result, `ModelShape.Warnings` and `WarningHistory`, exported meshes' and files'
diagnostics), but where nothing can carry it, it is only traced, never thrown as a failure as a warning is (decision
3031). `Diagnostic.ToString` prints `info code: …`.

**What `Ids` holds,** like `Shapes`, is only what the operation named, the most concerned first, and empty means not
known which. Kerf.Sketching's codes (`sketching.*`) carry them; sketching/docs/diagnostics.md says what each code's are.

**What `Shapes` holds** is only what the operation named: sub-shapes it knows the diagnostic concerns, as each code's
entry says. **Empty means not known which, never "none":** a failure that names no shape didn't say where, and a program
should show it without pointing at any part of the model rather than as a failure of nothing. Kerf doesn't fill an empty
list with a guess (every edge given, say), since a program would draw innocent shapes as failing.

**Values' names** have a code's form. Three are shared, as `DiagnosticValue`'s constants, and **a shared name makes one
promise, the same for every code that carries it:**

| Name | Meaning | Carried by |
|---|---|---|
| `limit` | Where the operation stops working: a size a thousandth under it builds, and no size beyond it can. At it exactly, the code says. Carried only where Kerf knows both sides, from the geometry, never as a guess | `fillet.too-large`; `offset.too-large` for a face thickened, where the surface's own geometry gives the radius; `offset.faces-meet` for a solid offset (not a wall) of a convex solid of flat faces that holds a ball of that radius halfway between the two |
| `bound` | A size no more than which can work: beyond it the operation can't succeed, but less may still fail, as the real limit may be lower and isn't known. Offer less, never more, and don't present it as what fits | `offset.faces-meet` where the whole solid lies between the two faces' planes but `limit` isn't proved (a wall, whose check of volume can't see a cavity under a ten-thousandth of it; a curved face; a solid another face closes up in first); `offset.too-large` for a freeform face thickened (the least radius at the points sampled, which a sharper bend between them can undercut) |
| `step` | Which step of a sequence, counted from 0: always a whole number, held as a double as every value is | `modeling.selector-not-applicable` |

A code that carries neither `limit` nor `bound` gives no size it knows to be either, even where its message names one:
`offset.too-large` on an offset or wall (the face could rightly have gone, as a rounded box's edges do offset past their
radius), `offset.faces-meet` where the solid goes on past the two faces (an L's thin arm, past which the block is
offset on); and `offset.face-left-out`, which proves a result wrong at the distance asked but says nothing of others.

**The form of a code:** lower case, dot-separated words of letters, digits and hyphens, the first word the area:
`boolean.self-interfering-shape`, `construction.wire-not-connected`. `DiagnosticCode` refuses anything else.

**Where codes come from today.** The public operations don't exist yet (unit 10L writes them), so the codes are made at
the engine's edge by four bridges, each in the assembly of what it reads:

| Bridge | Assembly | Reads |
|---|---|---|
| `FailureDiagnostics` | Foundation | An exception that escaped the engine |
| `AlertDiagnostics` | ModelingData | A `Report`'s alerts (the Booleans'), with their shapes |
| `StatusDiagnostics`, `OperationDiagnostics` | ModelingAlgorithms | The modelling algorithms' status enums; a failed operation's exception or report |
| `ExchangeStatusDiagnostics` | DataExchange | The exchange framework's `ReturnStatus` |

10L's operations add their own codes in the same form, as static properties per area where a program is likely to test
for them, and list them here.

## General

| Code | Meaning |
|---|---|
| `kerf.invalid-input` | The input is invalid for the operation (`DiagnosticCode.InvalidInput`) |
| `kerf.not-converged` | An iterative computation didn't converge (`DiagnosticCode.NotConverged`) |
| `kerf.canceled` | The operation was cancelled (`DiagnosticCode.Canceled`; cancellation itself throws `OperationCanceledException`) |
| `kerf.uninitialized-result` | A `default(Result<T>)`, never given a value or an error (`DiagnosticCode.UninitializedResult`) |
| `kerf.invalid-result` | What the operation made isn't valid (`DiagnosticCode.InvalidResult`). The failure names the sub-shapes, and usually carries the shape for `TryGetInvalid` (README, section 2.2; decision 1742) |
| `kerf.engine-fault` | An exception from inside the engine that isn't one of OCCT's (an index out of range, a null reference), or a status value outside its enum: a fault in the port. Its value: `turning`, 1 where the fault was met while a Boolean's or split's inputs were remade first (their seams moved away from the other inputs, or their spheres' poles turned; decisions 3350 and 2820), which the operation fails with rather than make it as given; absent for a fault met in the operation itself |

## Exceptions from the engine

An OCCT exception's code is `engine.` and its class name without the package, in lower case with hyphens between
words (`StdFail_NotDone` is `engine.not-done`); the Booleans' own failure is `boolean.failed`. The message is the kind
of failure, then OCCT's message if it has one, without the OCCT names: `the algorithm couldn't complete: command not done`
(decision 1662). A
Boolean's failure (`BRepAlgoAPI_Failure`) carries its report, and `OperationDiagnostics.FromException` gives the
report's alerts in its place (next section). Several of OCCT's classes share a code where they mean the same
(`Geom_UndefinedValue`, `Geom2d_UndefinedValue` and `StdFail_UndefinedValue`).

| Code | OCCT exception | Message (before OCCT's) |
|---|---|---|
| `boolean.failed` | `BRepAlgoAPI_Failure` | the algorithm couldn't complete: The Boolean operation failed: not done |
| `engine.abortive-transaction` | `Standard_AbortiveTransaction` | the operation failed |
| `engine.bad-continuity` | `LProp_BadContinuity` | the operation failed |
| `engine.bad-qualifier` | `GccEnt_BadQualifier` | a value is outside what the operation accepts |
| `engine.check-failure` | `Interface_CheckFailure` | the operation failed |
| `engine.construction-error` | `Standard_ConstructionError` | the geometry can't be constructed |
| `engine.dimension-error` | `Standard_DimensionError` | a value is outside what the operation accepts |
| `engine.dimension-mismatch` | `Standard_DimensionMismatch` | a value is outside what the operation accepts |
| `engine.divide-by-zero` | `Standard_DivideByZero` | a numeric error |
| `engine.domain-error` | `Standard_DomainError` | a value is outside what the operation accepts |
| `engine.failure` | `Standard_Failure` | the operation failed |
| `engine.immutable-object` | `Standard_ImmutableObject` | a value is outside what the operation accepts |
| `engine.infinite-solutions` | `StdFail_InfiniteSolutions` | there are infinitely many solutions |
| `engine.interface-error` | `Interface_InterfaceError` | the operation failed |
| `engine.interface-mismatch` | `Interface_InterfaceMismatch` | the operation failed |
| `engine.is-parallel` | `Geom2dGcc_IsParallel` | a value is outside what the operation accepts |
| `engine.multiply-defined` | `Standard_MultiplyDefined` | a value is outside what the operation accepts |
| `engine.negative-value` | `Standard_NegativeValue` | a value is out of range |
| `engine.no-more-object` | `Standard_NoMoreObject` | something looked for isn't there |
| `engine.no-solution` | `GccAna_NoSolution` | the operation failed |
| `engine.no-such-object` | `Standard_NoSuchObject` | something looked for isn't there |
| `engine.no-such-resource` | `Resource_NoSuchResource` | something looked for isn't there |
| `engine.not-defined` | `LProp_NotDefined` | the operation failed |
| `engine.not-done` | `StdFail_NotDone` | the algorithm couldn't complete |
| `engine.not-implemented` | `Standard_NotImplemented` | not implemented |
| `engine.not-square` | `math_NotSquare` | a value is outside what the operation accepts |
| `engine.null-object` | `Standard_NullObject` | something needed is missing |
| `engine.null-value` | `Standard_NullValue` | a value is out of range |
| `engine.numeric-error` | `Standard_NumericError` | a numeric error |
| `engine.out-of-range` | `Standard_OutOfRange` | a value is out of range |
| `engine.overflow` | `Standard_Overflow` | a numeric error |
| `engine.program-error` | `Standard_ProgramError` | the operation failed |
| `engine.range-error` | `Standard_RangeError` | a value is out of range |
| `engine.singular-matrix` | `math_SingularMatrix` | the operation failed |
| `engine.stream-format-error` | `Storage_StreamFormatError` | the data is malformed |
| `engine.transfer-dead-loop` | `Transfer_TransferDeadLoop` | the operation failed |
| `engine.transfer-failure` | `Transfer_TransferFailure` | the operation failed |
| `engine.type-mismatch` | `Standard_TypeMismatch` | a shape or geometry is of the wrong type |
| `engine.un-compatible-shape` | `BRepExtrema_UnCompatibleShape` | a value is outside what the operation accepts |
| `engine.un-compatible-shapes` | `TopoDS_UnCompatibleShapes` | a value is outside what the operation accepts |
| `engine.undefined` | `StdFail_Undefined` | the operation failed |
| `engine.undefined-axis` | `GProp_UndefinedAxis` | a value is outside what the operation accepts |
| `engine.undefined-derivative` | `StdFail_UndefinedDerivative` | a value is outside what the operation accepts |
| `engine.undefined-derivative` | `Geom2d_UndefinedDerivative` | a value is outside what the operation accepts |
| `engine.undefined-derivative` | `Geom_UndefinedDerivative` | a value is outside what the operation accepts |
| `engine.undefined-value` | `StdFail_UndefinedValue` | a value is outside what the operation accepts |
| `engine.undefined-value` | `Geom2d_UndefinedValue` | a value is outside what the operation accepts |
| `engine.undefined-value` | `Geom_UndefinedValue` | a value is outside what the operation accepts |
| `engine.underflow` | `Standard_Underflow` | a numeric error |
| `engine.vector-with-null-magnitude` | `gp_VectorWithNullMagnitude` | a vector or direction has zero length |

## Alerts

A `Report`'s alerts: its failures become errors, its alarms and warnings warnings (information and traces are left
out). The code is the area (`boolean` for BOPAlgo's; `engine` for any other package's), a dot, and the alert's class
name without the package and the word `Alert`. The message is the alert's text in OCCT's message table where it has
one, else the code's words. An alert that holds a shape names it in `Shapes`.

| Code | OCCT alert | Message |
|---|---|---|
| `boolean.acquired-self-intersection` | `BOPAlgo_AlertAcquiredSelfIntersection` | Some sub-shapes of some of the argument become connected through other shapes and the argument became self-interfered |
| `boolean.bad-positioning` | `BOPAlgo_AlertBadPositioning` | The positioning of the shapes leads to creation of the small edges without valid range |
| `boolean.bop-not-allowed` | `BOPAlgo_AlertBOPNotAllowed` | Boolean operation of the given type is not allowed on the given inputs |
| `boolean.bop-not-set` | `BOPAlgo_AlertBOPNotSet` | Bop not set |
| `boolean.builder-failed` | `BOPAlgo_AlertBuilderFailed` | Building of the result shape has failed |
| `boolean.building-p-curve-failed` | `BOPAlgo_AlertBuildingPCurveFailed` | Building 2D curve of edge on face has failed |
| `boolean.empty-shape` | `BOPAlgo_AlertEmptyShape` | Some of the arguments are empty shapes |
| `boolean.face-builder-unused-edges` | `BOPAlgo_AlertFaceBuilderUnusedEdges` | Some of the edges passed to the Face Builder algorithm have not been classified and not used for faces creation |
| `boolean.intersection-failed` | `BOPAlgo_AlertIntersectionFailed` | The intersection of the arguments has failed |
| `boolean.intersection-of-pair-of-shapes-failed` | `BOPAlgo_AlertIntersectionOfPairOfShapesFailed` | Intersection of pair of shapes has failed |
| `boolean.multi-dimensional-arguments` | `BOPAlgo_AlertMultiDimensionalArguments` | Multi-dimensional arguments |
| `boolean.multiple-arguments` | `BOPAlgo_AlertMultipleArguments` | More than one argument is provided |
| `boolean.no-faces-to-remove` | `BOPAlgo_AlertNoFacesToRemove` | No faces have been found for removal |
| `boolean.no-filler` | `BOPAlgo_AlertNoFiller` | The Pave Filler (the intersection tool) has not been created |
| `boolean.no-periodicity-required` | `BOPAlgo_AlertNoPeriodicityRequired` | No periodicity has been requested for the shape |
| `boolean.not-splittable-edge` | `BOPAlgo_AlertNotSplittableEdge` | Some edges are very small and have such a small valid range, that they cannot be split |
| `boolean.null-input-shapes` | `BOPAlgo_AlertNullInputShapes` | No or null input shapes |
| `boolean.post-treat-ff` | `BOPAlgo_AlertPostTreatFF` | Cannot connect face intersection curves |
| `boolean.removal-of-ib-for-edges-failed` | `BOPAlgo_AlertRemovalOfIBForEdgesFailed` | Removal of internal boundaries among Edges has failed |
| `boolean.removal-of-ib-for-faces-failed` | `BOPAlgo_AlertRemovalOfIBForFacesFailed` | Removal of internal boundaries among Faces has failed |
| `boolean.removal-of-ib-for-m-dim-shapes` | `BOPAlgo_AlertRemovalOfIBForMDimShapes` | Removal of internal boundaries among the multi-dimensional shapes is not supported yet |
| `boolean.removal-of-ib-for-solids-failed` | `BOPAlgo_AlertRemovalOfIBForSolidsFailed` | Removal of internal boundaries among Solids has failed |
| `boolean.remove-features-failed` | `BOPAlgo_AlertRemoveFeaturesFailed` | The Feature Removal algorithm has failed |
| `boolean.self-interfering-shape` | `BOPAlgo_AlertSelfInterferingShape` | Some of the arguments are self-interfering shapes |
| `boolean.shape-is-not-periodic` | `BOPAlgo_AlertShapeIsNotPeriodic` | The shape is not periodic |
| `boolean.shell-splitter-failed` | `BOPAlgo_AlertShellSplitterFailed` | Unable to build loops from the given faces |
| `boolean.solid-builder-failed` | `BOPAlgo_AlertSolidBuilderFailed` | Building Fused solid has failed. Kerf also gives it where a face that bounds the Boolean's result is in none of the solids built and lies outside them all, or a fuse of solids builds no solid, which OCCT returns as a result (decision 94001); `BooleanOperations` then makes the Boolean again the ways it makes one proved wrong, and fails with it if none is right |
| `boolean.solid-builder-unused-faces` | `BOPAlgo_AlertSolidBuilderUnusedFaces` | Some of the faces passed to the Solid Builder algorithm have not been classified and not used for solids creation. Kerf also gives it, carrying the face, where a Boolean made with a fuzzy value dropped a face that bounds its result outside every solid built; made exactly, that fails with `boolean.solid-builder-failed` (decision 94001) |
| `boolean.too-few-arguments` | `BOPAlgo_AlertTooFewArguments` | There are no enough arguments to perform the operation |
| `boolean.too-small-edge` | `BOPAlgo_AlertTooSmallEdge` | Some edges are too small and have no valid range |
| `boolean.unable-to-glue` | `BOPAlgo_AlertUnableToGlue` | Unable to glue the shapes |
| `boolean.unable-to-make-closed-edge-on-face` | `BOPAlgo_AlertUnableToMakeClosedEdgeOnFace` | Unable to make closed edge on face. |
| `boolean.unable-to-make-identical` | `BOPAlgo_AlertUnableToMakeIdentical` | Unable to make the shape to look identical on opposite sides (Splitter fails) |
| `boolean.unable-to-make-periodic` | `BOPAlgo_AlertUnableToMakePeriodic` | Unable to make the shape periodic |
| `boolean.unable-to-orient-the-shape` | `BOPAlgo_AlertUnableToOrientTheShape` | Unable to orient the shape correctly |
| `boolean.unable-to-remove-the-feature` | `BOPAlgo_AlertUnableToRemoveTheFeature` | Unable to remove the feature |
| `boolean.unable-to-repeat` | `BOPAlgo_AlertUnableToRepeat` | Unable to repeat the shape (Gluer fails) |
| `boolean.unable-to-trim` | `BOPAlgo_AlertUnableToTrim` | Unable to trim the shape for making it periodic (BOP Common fails) |
| `boolean.unknown-shape` | `BOPAlgo_AlertUnknownShape` | Shape is unknown for operation |
| `boolean.unsupported-type` | `BOPAlgo_AlertUnsupportedType` | Unsupported type of input shape |
| `boolean.user-break` | `BOPAlgo_AlertUserBreak` | User break |

## Statuses

A status that says the work was done gives no diagnostic; each other value is an error.

### Construction

| Code | OCCT status | Message |
|---|---|---|
| `construction.point-projection-failed` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_PointProjectionFailed` | An end point couldn't be projected onto the curve. |
| `construction.parameter-out-of-range` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_ParameterOutOfRange` | An end parameter is outside the curve's range. |
| `construction.different-points-on-closed-curve` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_DifferentPointsOnClosedCurve` | The end points of an edge on a closed curve differ where they should coincide. |
| `construction.point-with-infinite-parameter` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_PointWithInfiniteParameter` | An end point was given at an infinite parameter. |
| `construction.point-and-parameter-differ` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_DifferentsPointAndParameter` | An end point isn't at the curve's point for its parameter. |
| `construction.line-through-identical-points` | `BRepBuilderAPI_EdgeError::BRepBuilderAPI_LineThroughIdenticPoints` | A line can't pass through two identical points. |
| `construction.fill-ill-conditioned` | `Surfaces.Fill` | The filling's plate is singular to working precision, and its regularised solution misses a constraint by `residual`, past the 3D tolerance (`tolerance`): the boundary's points are nearly collinear in the plate's parameters, or repeat (`ConstructionDiagnostics.FillIllConditioned`; decision 3334) |
| `construction.fill-slope-kink` | `Surfaces.Fill` | At degree 3 or more, a joint of two C0 boundary edges goes on straight in the plate's parameters within the 3D tolerance (`turn`, radians, over the sample spacing `spacing`) while the edges' tangents bend apart by `bend` (radians): no smooth plate of finite bending energy meets both sides. Fill at degree 2, or give the edges a tangency (`ConstructionDiagnostics.FillSlopeKink`; decision 3335) |
| `construction.fill-unmeasured` | `Surfaces.Fill` (warning) | The filling's plate couldn't be measured for how well its boundary determines it, so it wasn't checked for `construction.fill-undetermined`; the fill stands (`ConstructionDiagnostics.FillUnmeasured`; decision 3330) |
| `construction.gordon-failed` | `GeomFill_Gordon` (`Surfaces.Gordon`) | The Gordon surface couldn't be built through its network; values `stage` (1 converting the curves to 7 the approximation; 0 an engine exception), `status` (`GeomFill_Gordon::ResultStatus` as an integer) and `approximate` (1 where the approximate fallback would take it, not asked) (`ConstructionDiagnostics.GordonFailed`; decision 92901) |
| `construction.piece-too-short` | none (Kerf's; decision 2859) | The piece of the curve asked for spans less of its parameter than the kernel resolves: a piece that short of a periodic curve can't be told from the whole curve. |
| `construction.empty-wire` | `BRepBuilderAPI_WireError::BRepBuilderAPI_EmptyWire` | The wire has no edges. |
| `construction.wire-not-connected` | `BRepBuilderAPI_WireError::BRepBuilderAPI_DisconnectedWire` | An edge isn't connected to the rest of the wire. From `Wire.FromEdges`, which takes the edges in the order given, the first edge that doesn't meet the wire so far: the message names it by its index and says how far its ends are from the wire's open ends; the edge is its shape, and its values are `edge` (the index, from 0) and `gap` (the nearest of those distances). Kerf's (decision 3000): OCCT's builder, given the edges one by one, leaves that edge out and is done again once a later edge meets the wire. |
| `construction.non-manifold-wire` | `BRepBuilderAPI_WireError::BRepBuilderAPI_NonManifoldWire` | The edges branch: more than two meet at a vertex. |
| `construction.no-face` | `BRepBuilderAPI_FaceError::BRepBuilderAPI_NoFace` | No face was built: the input gave no surface. |
| `construction.not-planar` | `BRepBuilderAPI_FaceError::BRepBuilderAPI_NotPlanar` | The wire isn't planar, so no plane holds it. |
| `construction.curve-projection-failed` | `BRepBuilderAPI_FaceError::BRepBuilderAPI_CurveProjectionFailed` | An edge's curve couldn't be projected onto the surface. |
| `construction.parameters-out-of-range` | `BRepBuilderAPI_FaceError::BRepBuilderAPI_ParametersOutOfRange` | The parameters are outside the surface's range. |
| `construction.piece-too-short` | none (Kerf's; decision 2859) | The piece of the surface asked for spans less of a periodic parameter than the kernel resolves: a piece that narrow can't be told from the whole period. |
| `construction.empty-shell` | `BRepBuilderAPI_ShellError::BRepBuilderAPI_EmptyShell` | The shell has no faces. |
| `construction.disconnected-shell` | `BRepBuilderAPI_ShellError::BRepBuilderAPI_DisconnectedShell` | A face isn't connected to the rest of the shell. |
| `construction.shell-parameters-out-of-range` | `BRepBuilderAPI_ShellError::BRepBuilderAPI_ShellParametersOutOfRange` | The parameters are outside the surface's range. |
| `construction.pipe-not-done` | `BRepBuilderAPI_PipeError::BRepBuilderAPI_PipeNotDone` | The sweep couldn't be built. |
| `construction.plane-not-intersecting-guide` | `BRepBuilderAPI_PipeError::BRepBuilderAPI_PlaneNotIntersectGuide` | A section's plane doesn't meet the guide. |
| `construction.impossible-contact` | `BRepBuilderAPI_PipeError::BRepBuilderAPI_ImpossibleContact` | The profile can't keep contact with the guide. |
| `construction.loft-not-done` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_NotDone` | The loft couldn't be built. |
| `construction.loft-sections-differ` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_NotSameTopology` | The sections don't have the same number of edges, or are mixed open and closed. Also Kerf.Modeling's `Loft` of faces with different numbers of holes, naming them (`ConstructionDiagnostics.LoftSectionsDiffer`) |
| `construction.loft-folds` | `Sweeps.Loft` (checked) | The loft's surface folds back on itself or crosses itself, or its solid's volume comes out below nothing, so its volume is wrong, though the validity check passes it: found where neighbouring normals of a face turn over and still do as they're halved, or where the faces' grids cross and still do sampled finer. It names the face and the point, carrying the loft (`ConstructionDiagnostics.LoftFolds`; decisions 2862, 2866) |
| `construction.loft-knots-merged` | `Sweeps.Loft` | A warning: the loft's surface has far more knots than its sections' edges (more than 64, and more than four times the most of a section's edge or the count of sections), as sections of different parameters merge into it, which makes everything done with the loft slower; values `surface-knots` and `section-knots` (`ConstructionDiagnostics.LoftKnotsMerged`; decision 3082) |
| `construction.sweep-folds` | `Sweeps.Sweep` (checked) | As `construction.loft-folds`, for a sweep, and a torus whose tube passes through its axis (a profile wider than the path's bend) (`ConstructionDiagnostics.SweepFolds`; decision 2866) |
| `construction.sweep-misses-section` | `Sweeps.Sweep` (a warning) | A sweep through several sections passes further from one of them than its tolerance, measured after it is built at 25 or more samples along each edge of each section (at least 3 to each knot span of a B-spline): values `largest`, `tolerance` and `section` (its place among them, from 1); a sweep that couldn't be measured says so, without `largest`. Each sample's figure is at least its true distance, so `largest` may overstate and a sample within the tolerance is within it; between the samples it is evidence, not proof: a sweep that strays only there isn't seen (`ConstructionDiagnostics.SweepMissesSection`; decisions 2917, 2914) |
| `construction.fill-not-tangent` | `Surfaces.Fill` (checked) | A filling asked tangent (G1 or G2) to a face along an edge meets it further off than its angular tolerance: values `angle`, `tolerance` (degrees) and `edge` (from 1), carrying the face, with any error the engine gave beside it (`ConstructionDiagnostics.FillNotTangent`; decision 3311) |
| `construction.fill-inexact` | `Surfaces.Fill` (a warning) | The filling's face strays from a bounding edge further than its 3D tolerance, the edge's tolerance raised to cover it: values `deviation`, `tolerance` and `edge` (`ConstructionDiagnostics.FillInexact`; decision 3311) |
| `construction.loft-sections-inconsistent` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_ProfilesInconsistent` | The sections are inconsistent: a vertex is given where a wire is needed, or the reverse. |
| `construction.loft-wrong-usage` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_WrongUsage` | A vertex section is allowed only first or last. |
| `construction.loft-null-curve` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_Null3DCurve` | An edge of a section has no 3D curve. |
| `construction.loft-failed` | `BRepFill_ThruSectionErrorStatus::BRepFill_ThruSectionErrorStatus_Failed` | The loft's surfaces couldn't be built. |

### Fillets and chamfers

| Code | OCCT status | Message |
|---|---|---|
| `fillet.failed` | `ChFiDS_ErrorStatus::ChFiDS_Error` | The fillet couldn't be built. |
| `fillet.walking-failed` | `ChFiDS_ErrorStatus::ChFiDS_WalkingFailure` | The fillet's surface couldn't be followed along the edges. |
| `fillet.no-starting-solution` | `ChFiDS_ErrorStatus::ChFiDS_StartsolFailure` | No starting point was found for the fillet's surface. |
| `fillet.twisted-surface` | `ChFiDS_ErrorStatus::ChFiDS_TwistedSurface` | The fillet's surface would be twisted. |
| `fillet.radius-changes-at-a-corner` | none (Kerf's `ErrorStatus.EnvelopeCorner`) | The fillet's radius is changing where the path of the rolling ball's center has a corner (where its edges' curvature jumps, where the ball comes to rest on an edge or leaves it, or where the radius's rate of change jumps): the surface the ball sweeps has a piece of the ball or a crease there, which couldn't be built. Also where a radius changes so sharply that the surface would fold back on itself. |
| `fillet.creased` | none (Kerf's; a warning on a fillet that is returned: decision 2421) | The fillet's surface has a crease of N degrees at (x, y, z): its radius is changing where the path of the rolling ball's center has a corner, and the surface the ball sweeps isn't smooth there. |

### Offsets

| Code | OCCT status | Message |
|---|---|---|
| `offset.failed` | `BRepOffset_Error::BRepOffset_UnknownError` | The offset couldn't be built. A thick or hollow solid that came out as its input (as many faces and the same volume, the offset left out), which OCCT reported done, says so (decision 98501). |
| `offset.bad-normals` | `BRepOffset_Error::BRepOffset_BadNormalsOnGeometry` | A face's normal is undefined somewhere. |
| `offset.c0-geometry` | `BRepOffset_Error::BRepOffset_C0Geometry` | A face's surface is only C0 continuous, so it can't be offset. |
| `offset.null-offset` | `BRepOffset_Error::BRepOffset_NullOffset` | The offset distance is zero. |
| `offset.not-connected-shell` | `BRepOffset_Error::BRepOffset_NotConnectedShell` | The shell's faces aren't connected. |
| `offset.cannot-trim-edges` | `BRepOffset_Error::BRepOffset_CannotTrimEdges` | The offset's edges couldn't be trimmed. |
| `offset.cannot-fuse-vertices` | `BRepOffset_Error::BRepOffset_CannotFuseVertices` | The offset's vertices couldn't be fused. |
| `offset.cannot-extend-edge` | `BRepOffset_Error::BRepOffset_CannotExtentEdge` | An offset edge couldn't be extended. |
| `offset.user-break` | `BRepOffset_Error::BRepOffset_UserBreak` | The offset was stopped. |
| `offset.mixed-connectivity` | `BRepOffset_Error::BRepOffset_MixedConnectivity` | Faces meet along an edge partly tangent and partly not. |
| `offset.null-input` | `BRepOffsetSimple_Status::BRepOffsetSimple_NullInputShape` | The shape to offset is null. |
| `offset.computation-failed` | `BRepOffsetSimple_Status::BRepOffsetSimple_ErrorOffsetComputation` | The offset surfaces couldn't be computed. |
| `offset.wall-face-failed` | `BRepOffsetSimple_Status::BRepOffsetSimple_ErrorWallFaceComputation` | The solid's wall faces couldn't be built. |
| `offset.invalid-shell-count` | `BRepOffsetSimple_Status::BRepOffsetSimple_ErrorInvalidNbShells` | The offset doesn't have one shell. |
| `offset.non-closed-shell` | `BRepOffsetSimple_Status::BRepOffsetSimple_ErrorNonClosedShell` | The offset's shell isn't closed. |

### Features

The message is BRepFeat's own description of the status (`BRepFeat::Print`).

| Code | OCCT status | Message |
|---|---|---|
| `feature.bad-direct` | `BRepFeat_StatusError::BRepFeat_BadDirect` | Directions must be opposite. |
| `feature.bad-intersect` | `BRepFeat_StatusError::BRepFeat_BadIntersect` | Intersection failure. |
| `feature.empty-bary-curve` | `BRepFeat_StatusError::BRepFeat_EmptyBaryCurve` | Empty BaryCurve. |
| `feature.empty-cut-result` | `BRepFeat_StatusError::BRepFeat_EmptyCutResult` | Failure in Cut : Empty resulting shape. |
| `feature.false-side` | `BRepFeat_StatusError::BRepFeat_FalseSide` | Verify plane and wire orientation. |
| `feature.inc-direction` | `BRepFeat_StatusError::BRepFeat_IncDirection` | Incoherent Direction for shapes From and Until. |
| `feature.inc-slid-face` | `BRepFeat_StatusError::BRepFeat_IncSlidFace` | Sliding face not in Base shape. |
| `feature.inc-parameter` | `BRepFeat_StatusError::BRepFeat_IncParameter` | Incoherent Parameter : shape Until before shape From. |
| `feature.inc-types` | `BRepFeat_StatusError::BRepFeat_IncTypes` | Invalid option for faces From and Until : 1 Support and 1 not. |
| `feature.interval-overlap` | `BRepFeat_StatusError::BRepFeat_IntervalOverlap` | Shapes From and Until overlap. |
| `feature.inv-first-shape` | `BRepFeat_StatusError::BRepFeat_InvFirstShape` | Invalid First shape : more than 1 face. |
| `feature.inv-option` | `BRepFeat_StatusError::BRepFeat_InvOption` | Invalid option. |
| `feature.inv-shape` | `BRepFeat_StatusError::BRepFeat_InvShape` | Invalid shape. |
| `feature.loc-ope-not-done` | `BRepFeat_StatusError::BRepFeat_LocOpeNotDone` | Local Operation not done. |
| `feature.loc-ope-inv-not-done` | `BRepFeat_StatusError::BRepFeat_LocOpeInvNotDone` | Local Operation : intersection line conflict. |
| `feature.no-ext-face` | `BRepFeat_StatusError::BRepFeat_NoExtFace` | No Extreme faces. |
| `feature.no-face-prof` | `BRepFeat_StatusError::BRepFeat_NoFaceProf` | No Face Profile. |
| `feature.no-gluer` | `BRepFeat_StatusError::BRepFeat_NoGluer` | Gluer Failure. |
| `feature.no-intersect-f` | `BRepFeat_StatusError::BRepFeat_NoIntersectF` | No intersection between Feature and shape From. |
| `feature.no-intersect-u` | `BRepFeat_StatusError::BRepFeat_NoIntersectU` | No intersection between Feature and shape Until. |
| `feature.no-parts` | `BRepFeat_StatusError::BRepFeat_NoParts` | No parts of tool kept. |
| `feature.no-proj-pt` | `BRepFeat_StatusError::BRepFeat_NoProjPt` | No projection points. |
| `feature.not-initialized` | `BRepFeat_StatusError::BRepFeat_NotInitialized` | Fields not initialized. |
| `feature.not-yet-implemented` | `BRepFeat_StatusError::BRepFeat_NotYetImplemented` | Not yet implemented. |
| `feature.null-real-tool` | `BRepFeat_StatusError::BRepFeat_NullRealTool` | Real Tool : Null DPrism. |
| `feature.null-tool-f` | `BRepFeat_StatusError::BRepFeat_NullToolF` | Null Tool : Invalid type for shape Form. |
| `feature.null-tool-u` | `BRepFeat_StatusError::BRepFeat_NullToolU` | Null Tool : Invalid type for shape Until. |

### Exchange

| Code | OCCT status | Message |
|---|---|---|
| `exchange.nothing-done` | `IFSelect_ReturnStatus::IFSelect_RetVoid` | Nothing was read or written. |
| `exchange.invalid-data` | `IFSelect_ReturnStatus::IFSelect_RetError` | The data isn't correct. |
| `exchange.failed` | `IFSelect_ReturnStatus::IFSelect_RetFail` | Reading or writing failed. |
| `exchange.stopped` | `IFSelect_ReturnStatus::IFSelect_RetStop` | Reading or writing was stopped. |

`exchange.nothing-done` is also `Step.Read`'s error for data that parsed but gave no shape, with no face, edge or vertex
in the model (decision 3001): its message says why, "Nothing was read: " and that the data holds no product or shape
representation to read among its entities (how many of them of types the reader doesn't support, naming the types), that
every one of them is of such a type, or that its roots for transfer (how many, of which STEP types) gave no shape, and
how many of their transfers failed, with the first failure's text. It carries the values `entities` and `roots`, and the
read's warnings come with it, `exchange.entity-skipped` among them. A read that gives some shapes and leaves others out
succeeds with its warnings.

`exchange.entity-skipped` is a warning on a STEP read (decision 2308): entities of the file couldn't be
read, and what refers to them is missing from the model. Its message gives how many, the first eight identifiers and
the first failure's text with its entity ("The first (#n) says: …" where entities were refused, else "#n says: …"; since decision 3135), and ends "Nothing else was read: the model is empty." where nothing is left (decision 2315), the read then failing
with `exchange.nothing-done` (decision 3001).
The entities the translation refused come first in the list, in the order refused, then the others by number
(decision 3135), the first refused one's reason being the text (a B-spline
whose knots go down, an element of a geometric set that made nothing, a face whose loop couldn't be made, a face one of
whose bounds couldn't be read, a face with no bound on a surface of infinite extent, a curve, point or surface placed
straight among a product's shape representation's items; decisions 2956, 2957, 2961, 3135 and 3136), and the message then says that what refers to them is missing "or, where it could be, was made
without them". It carries the value `count`, the entities listed.

`exchange.external-references-not-read` is an error on a STEP read from a stream whose data refers to other files (decision
1285), and a warning on a read with `StepReadOptions.ReadExternalReferences`: for references whose stated format is other
than STEP AP203, AP214 or AP242, which are read all the same as their content decides (decision 2958), and for
references that gave no shape, named with why: a file that isn't STEP data, a STEP file of no shape, a reference that
names no file or no part (decision 2960). Each of these warnings carries the value `count`: the references it lists.

`exchange.invalid-face` is a warning on a STEP read that succeeded (decision 2314): a face the read checked, one the
healing reported on, with a vertex off its edge's curve or bounded by two edges or fewer (decision 2427), is invalid. Its message gives how many faces (each once, however
often the model places it) and the STEP identifiers of the faces they were read from, the first eight. Both codes are
properties of `Step`: `ExchangeDiagnostics.EntitySkipped`, `ExchangeDiagnostics.InvalidFace`.

`exchange.unit-missing` is a warning on a STEP read that succeeded (decision 2707): a part's context declares no
length unit, so its lengths were read as millimetres; it names the parts (the first eight). A part drawn in inches
would be 25.4 times too small.

`exchange.units-mixed` is a warning that it declares more than one, each part converted from its own; its message names them, as does the
model's `ModelNode.FileUnits`. Properties of `Step`: `ExchangeDiagnostics.UnitMissing`, `ExchangeDiagnostics.UnitsMixed`.

`exchange.tolerance-grown` is a warning on a STEP read that succeeded (decision 3380): edges or vertices of the shapes read
came out with tolerances above the read's largest (the larger of `read.maxprecision.val`, 1 mm, and the file's
uncertainty, with a margin of a part in a thousand), which the read reaches only where the
data's edges lie that far off its surfaces (a surface cut short of its face, as Kerf's own writer did before decision
3379, Swarf's request 67; or edges drawn elsewhere). The shape checks as valid at those tolerances, but its volume, boxes
and distances may be wrong by as much. Its message names the parts holding them (the first eight), each with its largest
tolerance; it carries `count`, the edges and vertices past the limit, `largest`, the largest tolerance, and `limit`, in
millimeters. One pass over each shape's edges and vertices, each once, reading only their tolerances. Property of `Step`:
`ExchangeDiagnostics.ToleranceGrown`.

`exchange.solid-not-closed` is a warning on a STEP read that succeeded (decision 96802): a solid of the data (a
manifold_solid_brep, a brep_with_voids) read back with a shell that isn't closed, an edge of it bounding one face only.
The healing leaves such a solid as its open shell, or, for an open void, the solid without it and the void's shell
loose beside it; with `StepReadOptions.Heal` off it stays a solid whose shell is open. Each has no volume, or a wrong
one (the box with its void gone), and the read said nothing before (a sphere on a closed B-spline whose end weights differ
read back as a shell, volume 0, until decision 96801). Its message gives how many solids and the STEP identifiers of
the entities they were read from, the first eight; it carries `count`. One pass over each solid's edges. Property of
`Step`: `ExchangeDiagnostics.SolidNotClosed`.

`exchange.not-finite` is the failure of an STL read (`ExchangeDiagnostics.NotFinite`, decision 2708): a triangle's corner holds a
number that isn't finite (NaN, an infinity, or text past a double such as `1e999`).

`exchange.out-of-range` (`ExchangeDiagnostics.OutOfRange`) is the failure of a corner further than `Stl.MaxCoordinate`, 1e9, from the origin, and carries that as `limit`. Each of the two
carries `triangle`, the first such triangle, from 1, as its message counts.

`mesh.points-unshared` is a warning of `Mesher.Mesh` and of the writers given a shape (`MeshDiagnostics.PointsUnshared`,
decision 2704): edges whose points couldn't be shared between their faces, named in `Shapes`, where the mesh may be
open.

## The public operations' own codes (unit 10L2)

Beside the bridges above, which the operations use for the engine's statuses and alerts, these are the operations'
own. Those a program is likely to test for are static properties of the operations class (`GeometryDiagnostics.NotConnected`).

| Code | Where | Meaning |
|---|---|---|
| `geometry.construction-failed` | `GeometryOperations` (arcs, segments) | The curve can't be constructed from its data (`gce_ErrorType`, described) |
| `geometry.interpolation-failed` | `Interpolate` | No B-spline passes through the points (coincident points, inconsistent tangents) |
| `geometry.approximation-failed` | `Approximate` | No B-spline fits within the options |
| `geometry.not-connected` | `Join` | A curve doesn't meet the ones before it |
| `geometry.conversion-failed` | `ToBSpline`, `ToCurve2D`, `Join` | The curve can't be converted |
| `geometry.conversion-inexact` | `ToBSpline` | No approximation within the tolerance, checked densely, even piece by piece; values `largest`, `tolerance` (decision 2700) |
| `geometry.intersection-failed` | `Intersect` | The intersection couldn't be computed |
| `geometry.walk-at-bound` | Any operation (warning) | An intersection's walk went to its bound of 250,000 points without seeing its line close: cut to its first round where it was retracing its own start, else kept as OCCT keeps it, a line far longer than it should be, which the result may be wrong or slow on; values `cut`, `kept` (decision 3019) |
| `geometry.curve-in-surface`, `geometry.curves-overlap` | `Intersect` (warnings) | A stretch in common, which isn't a point |
| `geometry.tangents-failed` | `Tangents2D` (`Lines`, `Circles`, `CirclesCenteredAt`, `CirclesCenteredOn`, `LinesAtAngle`) | The solver for lines or circles tangent to the targets failed |
| `construction.failed` | `Primitives`, `ShapeFactory` | A primitive or shape the engine couldn't build, with no status |
| `construction.fill-undetermined` | `Surfaces.Fill` | The filling's plate leans on a shape its boundary leaves free: the face lies `realized` across itself along polynomials that move the plate more than `allowed` (ten times the 3D tolerance, value `tolerance`) while every constraint stays within tolerance, past `allowed`; another surface as smooth lies at least `spread` from it. The boundary lies on or near a conic (degree 3) or a line (degree 2); a flat or symmetric one, which doesn't pull the plate that way, fills. The failure carries the face (`ConstructionDiagnostics.FillUndetermined`; decisions 3329, 3330) |
| `construction.piece-too-short` | `Step.Read` (warning) | An edge of the file spans less of its periodic curve's parameter than the kernel resolves; the model holds it as the file gives it (decision 2859) |
| `construction.curves-apart` | `Edge.FromCurves` | A curve on a surface strays from the edge's curve past its tolerance; value `largest` |
| `construction.degenerate-polygon` | `Wire.Polygon` | The points coincide |
| `construction.sweep-failed` | `Sweeps` | A sweep failed with no status |
| `construction.not-solid` | `Sweeps.Sweep` | Closed profiles, but the sweep couldn't be closed into a solid |
| `construction.sweep-closed-corners-turned` | `Sweeps.Sweep` | A sweep in the minimal-twist frame round a closed path with corners, whose frame comes back turned (the path's holonomy), failed, with the values `closing-turn` (degrees) and `corners`. The turn is spread along the path, turning the section about each straight edge, and the corners can't be cut where it turns. Fillet the path's corners, or sweep it open (Kerf, decision 3390). |
| `construction.sweep-transformed-corner` | `Sweeps.Sweep` (warning) | A warning on a sweep made with `Transformed` whose spine has a corner (a join turning by more than the corner angle): the section is turned round the corner rather than cut by it, so the solid's volume near it is wrong, by more the sharper the corner (a disc round a 90° corner came out 50% short there), its values `corners` (how many) and `degrees` (the sharpest turn). `RightCorner` (the default) or `RoundCorner` treats a corner (Kerf, decision 3385). The corner angle is `CornerAngle`, or OCCT's 1e-2 rad (0.57°) where it is null: a join turning by less is no corner to the sweep, which runs on through it tilting the section, and says nothing (a 0.5° turn's volume came out 1.9e-5 short); give a smaller corner angle to have it treated, and said. |
| `construction.tolerance-grown` | `Fillet`, `Sweeps.Sweep` (warning) | Worked out near the origin (the part was further from it than 1024 times its size) and moved back, the result wasn't valid where it is until its tolerances below the numeric floor there (50 times the double precision of its largest coordinate) were raised to it; value `tolerance`, the floor (decision 97903) |
| `construction.transform-failed` | `ShapeTransforms` | The transformation couldn't be applied |
| `construction.projection-empty` | `ShapeProjections` | The projection doesn't meet the shape |
| `construction.curves-3d-incomplete` | `WithCurves3D` (warning) | Some edges' 3D curves couldn't be computed from their curves on faces; the shape is returned with the rest |
| `construction.fill-failed` | `Surfaces.Fill`, `Surfaces.Coons` | The engine couldn't build the filling or the Coons patch |
| `construction.helix-failed` | `Sweeps.Helix` | The helix couldn't be built |
| `construction.helix-tolerance-exceeded` | `Sweeps.Helix` (warning) | The helix was built, but its approximation is coarser than the tolerance asked |
| `construction.no-volume` | `Sweeps.Extrude` (checked), `Sweeps.Sweep`, `Sweeps.Loft` | A solid extruded, swept or lofted encloses no volume: the extrusion's direction lies in the profile's plane, the profile is edge-on to its path, or the sections lie in one plane. The failure carries the solid |
| `construction.swept-with-frenet` | `Sweeps.Sweep` (warning) | The sweep in the corrected Frenet frame failed, so it was made in the Frenet frame (`SweepOptions.TryOtherFrames`) |
| `construction.swept-with-discrete` | `Sweeps.Sweep` (warning) | The sweep in the corrected Frenet and Frenet frames failed, so it was made in the discrete frame (`SweepOptions.TryOtherFrames`) |
| `boolean.empty-result` | `BooleanOperations` (warning) | The result is empty |
| `boolean.retried-with-spheres-turned` | `BooleanOperations` (warning), `BooleanOperations.RetryWithSpheresTurned` | The result was made with the inputs' spheres turned, their poles and seams away from where the inputs cross, the same solids: made as given it was wrong, or its tolerance grew over a pole that lay on the other input (decision 2820). Its spherical faces have new seams and poles: edges and vertices on them differ from the inputs', an edge may come back split where a new seam crosses it, and the old seams and poles are removed in the history |
| `boolean.not-simplified` | `BooleanOperations` (warning) | The result wasn't simplified: merging its faces on spheres made turned or near-coincident would have moved the boundary of a valid result, or the simplification failed; it is the result as made, which the check judged (decision 2823) |
| `boolean.tolerance-grown` | `BooleanOperations` (warning), `BooleanOperations.CheckToleranceGrowth` | The tolerance of the result's exact edges (lines, circles, conics) grew to at least 300 times its inputs' and 1e-7 of its size, so its faces meet, and its volume and area are sure, only to within it; the message names both tolerances (decision 2955) |
| `boolean.made-again-closed` | `BooleanOperations` (an info where `exact` is 1, or where `gaps-left` is more than 0 and `gaps-left-within-tolerance` equals it; else a warning: decisions 3371 and 3373) | The first result's faces had more gaps in their boundaries inside a vertex's tolerance than its inputs' had, so it was made again with its crossings held apart, up to four ways, which is slow (decision 3022). Values: `exact`, 1 where one of those ways is the result and its faces have no gap at all (made from the inputs as given, or with their spheres turned where `boolean.retried-with-spheres-turned` says so, valid, checked, with the first's volume and area to 1e-6: as sure as a Boolean never made again), else 0; of the Boolean as made here, so a caller that makes it again may carry more than one; `gaps`, the first result's gaps; `input-gaps`, its inputs'; `gaps-left`, the result's; `gaps-left-within-tolerance`, equal to `gaps-left` where each gap left is no longer than a tenth of its vertex's tolerance and the result, as the kernel kept it before Kerf.Modeling's clean, passes the exact check, else 0 (decision 3365) (`BooleanDiagnostics.MadeAgainClosed`; decision 3088) |
| `boolean.section-contact-missed` | `BooleanOperations` (error) | A section of faces one of which isn't elementary is proved incomplete near a tangential contact: the faces touch, inside both and clear of their edges, at a point no edge or vertex of the section comes near, so a curve or point is missing; the message names the point, the value `contacts` counts the pairs of faces that touch so, and the section is carried for `TryGetInvalid` (decision 3359). For two elementary faces through `SectionCurves`: a point of the section where the surfaces cross rather than touch, or a point where they meet, found on a grid and solved from their equations, that no curve or point of the section comes near (decision 93303). |
| `boolean.section-curve-off` | `BooleanOperations` (error) | A curve of `SectionCurves`'s section of two elementary faces is off their intersection: its points, taken to the intersection of the surfaces' own equations, move by more than 0.2% of its length, though it lies within its tolerance of both faces (a loop a hair wide where the faces are near tangent). The section is carried for `TryGetInvalid` (decision 93303). |
| `boolean.section-edge-lost` | `BooleanOperations` (error) | Where a face of an object's solid and a face of a tool's cross at an angle, inside both, the result has no edge, so a piece of it is missing; the message names the faces and where they cross. Checked on every common, cut and fuse of closed solids, whether or not the result is checked; a checked Boolean is made again the usual ways first. Value: `edges`, how many were lost (`BooleanDiagnostics.SectionEdgeLost`; decision 3342) |
| `boolean.loose-input` | `BooleanOperations` Fuse, Cut, Common and Section (warning), checked or not; not Split or Partition | An input's largest tolerance is loose beside the smallest input solid: ten times it, the depth the check's points must lie inside, passes a thousandth of the cube root of that solid's box. The result may be wrong anywhere within ten times that tolerance of the inputs' surfaces, which the check can't see; values `tolerance`, `size` (decision 3147, 0.12) |
| `boolean.retried-with-fuzzy-tolerance` | `BooleanOperations` (warning) | The first attempt was proved wrong, and this result was made with a fuzzy value, which the message names |
| `boolean.retried-with-inputs-swapped` | `BooleanOperations` (warning) | The first attempt was proved wrong, and this result was made with its inputs the other way round |
| `boolean.retried-with-separate-crossing-vertices` | `BooleanOperations` (warning) | The first attempt was proved wrong, and this result was made with each crossing near a vertex given a vertex of its own, where OCCT grows one vertex over them |
| `boolean.passed` | none: internal to the check of a Boolean's volumes | A check that passed, carrying nothing. It is never returned |
| `fillet.too-large` | `FilletOperations` (3D fillets and chamfers) | The size doesn't fit: more than the width of a face beside the edges, or than the tightest convex arc in one, or just that where it can't be built yet. It names the edges that don't fit (at the limit, those at it) and, where the message gives the most that fits, carries it as `limit`: tested built a thousandth under it and refused a thousandth over, at three sizes of part, against a face's width (one length or two), a convex face's inset and a convex arc (`FilletDiagnostics.TooLarge`; Swarf's request 14) |
| `fillet.off-round` | `FilletOperations` (3D fillets and chamfers) | The algorithm's fillet or chamfer isn't the edge's round (or chamfer) beside something it ran into, and the round couldn't be cut and checked in its place. Either its surface leaves the round, as its ball came to rest on the edge of something beside the edge, such as a hole's rim in a face (lane FF; decision 3177), or it removed a feature beside the edge that the round doesn't wholly take, such as a hole or a bore (decision 3189). The message says which, and names the edge. Kerf.Modeling's `Fillet` and `Chamfer` fail with `modeling.fillet-failed` or `modeling.chamfer-failed`, this message theirs, this diagnostic after it. |
| `fillet.off-distance` | `FilletOperations` (3D chamfers by lengths) | A chamfer's faces came out off the lengths asked from their edges by more than its tolerance (0.2% of the length and the edge's tolerance), measured on every knot span of each contact, and ChFi3d built again along guides kept to the edges was off too, or failed (lane CHP, decision 96902). ChFi3d keeps the length from a guide it smooths by moving it off the edge, by more where the edge is a rational curve unevenly parametrized. Kerf.Modeling's `Chamfer` fails with `modeling.chamfer-failed`, this message its own, this diagnostic after it. |
| `fillet.through-wall` | `FilletOperations` (3D fillets and chamfers; warning) | A warning: the fillet or chamfer is wider than a wall of the part beside its edge, and cuts through it into the space behind (lane FF; decision 3179). The result is the edge's round (or chamfer) cut as if that space came after it; a smaller size keeps the wall closed. The message names the edges. |
| `fillet.past-face-end` | `FilletOperations` (3D fillets and chamfers; warning) | A warning: the fillet or chamfer is wider than a face beside its edge, and runs past the face's end, where the face meets the next one at a convex edge (lane FF round 2; decision 3183). The result is the edge's round (or chamfer) as if the face went on, cut where the part is: it meets the faces past that end at an edge, not tangent, and the face it runs past is gone where it ran past. The message names the edges, and its `Limit` is the largest size that keeps the face. |
| `fillet.not-rounded` | `FilletOperations` (3D fillets and chamfers) | An edge asked for would be left as it is: the algorithm made nothing of it, though it isn't smooth, as where it doesn't lie between two faces of the shape (decision 2972). Its shapes are those edges. An edge with nothing to round (smooth between its faces, or degenerate) is left out without a word |
| `fillet.self-intersecting` | `FilletOperations` (3D fillets and chamfers) | The result passes the validity check, but two of its edges cross, so the fillet's or chamfer's surfaces run through each other (decision 2123). The failure carries the result and names the edges; the message says where they cross |
| `fillet.tangent-end` | `FilletOperations` (chamfers) | The chamfer runs on, along edges tangent to those asked, to a vertex where the faces meet smoothly, and can't be ended there (decision 2467). Another length is unlikely to help; chamfering before filleting can. Its shapes are the edges asked; ChFi3d's own failure follows |
| `fillet.work-limit-reached` | `FilletOperations` (chamfers) | ChFi3d couldn't build the chamfer, and Kerf's own construction (its faces carried on until they meet, or a rolling-ball chamfer from its fillet) spent its work budget before it finished (decision 97504): values `steps` (taken) and `work-limit` (the budget, 100,000 times `ChamferOptions.WorkLimitScale`). The message names the budget and how to raise it; ChFi3d's own failure follows it. Replaces `fillet.timed-out` (decision 97502: no time limits) |
| `measurement.intersection-may-be-two` | `MeasureOperations.FindMeetings` (an edge and a face; warning), Kerf.Modeling's `ReferencePoints.Intersections` | A warning: a touch may be two crossings that couldn't be told apart within the work limit (decision 3228). |
| `measurement.intersection-undecided` | the same | Whether a run of the edge near the face's surface is near the face itself couldn't be told, the point classifier leaving it undecided (decision 3226). The message names the point. |
| `measurement.intersection-unsettled` | the same | The intersection reached its work limit or its depth limit before every place was settled (decision 3227). The value `parameter` is the edge curve's parameter where it stopped (none where it stopped reading the face). A depth limit names the coordinates' size and the longest piece against the tolerance; past the measured precision envelope it also has the values `tolerance` and `needed`, the least tolerance within the envelope. Never a partial answer. |
| `measurement.intersection-unsupported` | the same | A face or edge of a kind the intersection can't certify, the message naming the kind (decision 3223). |
| `measurement.accuracy-unchecked` | `Measure`, `IntegrateArea`, `IntegrateVolume`, `CenterOfArea` (warning) | With `MassOptions.Tolerance` 0, or 1 or more, a face was measured by OCCT's fixed Gauss points, unchecked, and isn't a plane, cylinder, cone, sphere or torus, or is bounded by a B-spline or Bézier edge (decisions 3092, 3094). Such a figure can be several per cent out. Values `faces` and `tolerance`; the faces are its shapes. A tolerance above 0 and below 1 gives a figure confirmed to it |
| `measurement.box-fallback` | `Bounds`, `CheckedBounds`; Kerf.Modeling's `Bounds()` (warning) | A face's box fell back to a coarser enclosure that still holds it: the whole space, where no finite bound is proved, or, for an optimal box, its loose box (decision 2977). The message counts the faces and names the first's reason; value `faces` (0 where no face fell back but the box isn't finite) |
| `measurement.box-measured` | `Bounds` (warning) | A face's box fell back, so the box was measured from a fine mesh of it, to within `tolerance` on each side; values `tolerance`, `faces` and `proven` (1 where the mesh's distance from its surface is proven, 0 where it is bounded by sampling) |
| `measurement.box-unknown` | `Bounds`; `ShapeBox.Box` and `ShapeBox.Enclosure` (the error of the exception they throw) | The shape's box isn't known; the message gives the reason |
| `measurement.classification-failed` | `ClassifyPoint`, `Classify` (warning); Kerf.Modeling's `IsInside` (after its `measurement.classification-unknown` error) | The classifier failed unexpectedly, so the point is `Containment.Unknown` (decision 97403): a fault of the kernel, or a shape damaged past what it can read. The message names the exception's type and message and the first frames where it was thrown, so the fault stays visible; cancellation and the caller's misuse still throw |
| `measurement.distance-failed` | `Distance` | The distance between the shapes couldn't be computed |
| `measurement.distance-unproven` | `Distance` (warning) | The distance isn't proved the least (decision 2736). The distance and its points are real, so the least distance is no greater; a face near enough to be nearer couldn't be searched to the end. Values `found`, the distance returned, and `lower`, a bound the least distance is at least. Also given, with `lower` 0, where a vertex within 0.001 of a solid's boundary couldn't be classified, so the shapes may overlap (decision 2792) |
| `fillet.not-planar` | `Fillet2D`, `Chamfer2D` | The face isn't planar: a 2D fillet or chamfer works only within a plane (`ChFi2d_NotPlanar`) |
| `fillet.size-not-computed` | `Fillet2D`, `Chamfer2D` | No fillet of the radius was found touching both edges within their lengths (a chamfer: its ends couldn't both be placed on them), so the size may be too large for them: ChFi2d says only that it found none. The message names the corner by its point and says what was asked; the corner is its shape (`ChFi2d_ComputationError`) |
| `fillet.connection-error` | `Fillet2D`, `Chamfer2D` | The vertex isn't a corner of the face between two of its edges: a corner given twice isn't once the first has replaced it, and a closed edge's seam (a disc's circle) isn't, which `Fillet2D` refuses before ChFi2d (decision 2884); the vertex is its shape (`ChFi2d_ConnexionError`) |
| `fillet.tangency-error` | `Fillet2D`, `Chamfer2D` | The edges at the corner are tangent, so there's no corner to take off; the corner is its shape (`ChFi2d_TangencyError`) |
| `fillet.unsupported-edge` | `Fillet2D`, `Chamfer2D` | An edge at the corner isn't a line or a circular arc, or is a fillet or chamfer already; the corner is its shape (`ChFi2d_NotAuthorized`) |
| `fillet.too-small` | `Fillet2D`, `Chamfer2D` | The radius or distance is too small to build at the corner, judged on what was built, not predicted: an edge the fillet or chamfer makes or cuts back is shorter than `Tolerances.Linear` (1e-7), or OCCT's builder fails at the corner, or the face isn't valid (OCCT's own build failures only, never `kerf.engine-fault`, a bug), where a larger size is then shown to build there alone. The message names the corner by its point and the reason, and a size shown to build there where one did (doubling from twice the size, or from 1e-7, sixteen times at most); the corner is its shape (`FilletDiagnostics.TooSmall`; decision 2884) |
| `fillet.leaves-sliver` | `Fillet2D`, `Chamfer2D` | The size is within `Tolerances.Linear` (1e-7) of using an edge up, short of it or past it: it would leave a piece of the edge shorter than that, or end past the edge's far end, or overlap the fillet or chamfer at its other end, by less than it. The message names the edge by its ends, says which and by how much, in six figures, measured along the edge (a chamfer's reach is the distance asked, so one within the tolerance of using an edge up is refused before it is built), and never calls the size too small; the edges are its shapes, and where OCCT made an invalid face it is carried (`FilletDiagnostics.LeavesSliver`, `TryGetInvalid`; decision 2884, rounds 4 and 5) |
| `fillet.interrupted-by-fault` | `Fillet2D`, `Chamfer2D` | In a failure, the notice that a step after the size asked (a larger size tried, a corner built alone, the face read for a sliver) met a fault, a bug in the port: it says what was being tried and where, the corner its shape, and the fault's own `kerf.engine-fault` entries follow it. The failure's first entry is the size asked's own (`FilletDiagnostics.InterruptedByFault`; decision 2884, rounds 9 and 10) |
| `fillet.no-face` | `Fillet2D`, `Chamfer2D` | There's no face (`ChFi2d_NoFace`); a null face is refused as an argument first, so it isn't expected |
| `fillet.failed` | `Fillet2D`, `Chamfer2D` | The corner couldn't be built for a reason the builder didn't give: its other statuses, which these operations aren't expected to meet (decision 2881). No message of these codes holds OCCT's status names or a shape's own text ("VERTEX REVERSED"): each names the corner by its point |
| `offset.not-planar` | `Offset2D` | The planar offset couldn't be built |
| `offset.not-at-distance` | `Offset2D` | The planar offset was made but isn't at its distance from the wire everywhere, so it's refused (decisions 2279, 2281) |
| `offset.crosses-itself` | `Offset2D` | The planar offset was made but crosses itself, or one of its loops crosses another, so it's refused; the message says where (decision 2422) |
| `offset.wrong-side` | `Offset2D` | The planar offset of closed wires was made but a loop of it lies on the other side of the wires than asked (inside for outwards, outside for inwards), so it's refused; the message says where (decision 2443) |
| `offset.join-changed` | `Offset`, `Hollow` (warning) | Round joins failed at an apex, so the result was made with mitred joins, and passed its checks |
| `offset.approximated` | `Offset2D` (warning) | The planar offset is near its distance, not exact: a polyline stood in for an edge (not a line or a circle) bending tighter than the distance on the side offset to, a thousandth of the distance from the curve (a hundredth where that failed). Its values: `largest`, the furthest a point of the offset was measured from its distance (corners' joins left out), `distance` and `deflection` (`OffsetDiagnostics.Approximated`; decision 1980) |
| `offset.faces-meet` | `Offset`, `ThickSolid`, `Hollow` | Faces moved inwards meet the faces facing them across the solid (two planar faces, at half the gap; a face and an opening facing it, at the gap), or come within a hundredth of it: an offset, thick or hollow solid that was wrong or made nothing, where such a pair is found. It names the pair that meets first, or, where a pair that holds the whole solid between its planes has met too, that pair, which says why nothing is left (an L shrunk past its block, not only its thin arm). Where the whole solid lies between their planes it carries where they meet: as `limit` for a solid offset (not a wall) of a convex solid of flat faces holding a ball of that radius halfway between them, otherwise as `bound`; where the solid goes on past them, no size. It is the first error ahead of a result found wrong (`offset.face-left-out` among them) or not valid, or of `offset.failed`; after any other status the kernel gave (`OffsetDiagnostics.FacesMeet`; Swarf's request 14) |
| `offset.face-left-out` | `Offset`, `ThickSolid`, `Hollow`, `Thicken`; `OffsetVolumes.CheckFaces` | The result is wrong in a way its volume and validity didn't show, found at points of the input's faces: moved inwards it keeps material nearer a face than the distance (a hole that should swallow the part, left out so that the box without it came back), or lacks material further than the distance from every face, which an offset keeps (a mitred plate with holes near its edges that came back as one corner sliver); moved outwards it lacks material within the distance of a face; a wall or a thickened face or shell has a face of its own within its thickness of a face, or lacks one of the input's there, or has material just behind a face. Each face is tried at up to nine points, each edge between two faces of an offset at three, along the normal from just behind the face to 2% short of the distance; the side of the point just behind the face is tried too, and, inwards, a point a little past the distance along the normal where every face is shown to be further than the distance from it (with mitred joins only where no edge is concave). A failure is a proof, as every point found wrong is classified again; a pass isn't: a feature between the points tried, material missing near a freeform face or within the distance of a face, and material kept further than the distance outside an offset outwards can still pass. The rules are the skin offset's; `OffsetOptions.Mode`'s `Pipe` and `RectoVerso` are built as the skin (the engine doesn't use the mode), so they are checked by the same rules. It names the faces and edges found, carries what was made, and gives no size (`OffsetDiagnostics.FaceLeftOut`; decision 2901) |
| `offset.unverified` | `Offset`, `ThickSolid`, `Hollow`, `Thicken`; `OffsetVolumes.CheckFaces` (warning) | The result of an offset of a solid, or a thickening, couldn't be checked for `offset.face-left-out`, and says why: the distance is no more than about 120 times the faces' largest tolerance, or no point of any face could be tried; for a wall, naming them, faces none of whose points could be tried for being within reach of an opening (decision 96401); from `CheckFaces`, also an input or result with no solid. The result passed every other check (`OffsetDiagnostics.Unverified`; decision 2901) |
| `offset.too-large` | `Thicken`, `Offset`, `ThickSolid`, `Hollow` | A face would be moved past a centre it curves about (a cylinder's or cone's axis, a sphere's centre, a torus's tube or axis), where its offset turns inside out: a face thickened that far is refused, saying the most that fits, carried as `limit` (as `bound` for a freeform face's sampled radius); an offset, wall or shell's thickening that still holds a face moved past it fails, carrying what was made and no size (decision 2582). A cone's side that comes to its apex, thickened towards its axis, is built in two halves (decision 2818): refused past where its wide end's rim reaches the axis, its radius over the cosine of the half-angle, carried as `bound` |
| `offset.shell-open` | `ThickSolid`, `Hollow` | The thick solid's offset walls and kept faces were glued into a shell that isn't closed, so it doesn't enclose a solid; it says along how many edges met by one face, and near where one is (value `edges`). OCCT made a solid of it marked closed; upstream's 88cc61507b refuses it (`OffsetDiagnostics.ShellOpen`; decision 2969) |
| `offset.cone-apex` | `Thicken`, `Offset`, `ThickSolid`, `Hollow` | A face or shell thickened across the apex of a cone it comes to came out wrong, reaching further from the face than its geometry allows (the thickness with round joins; with mitred joins the sharpest of the cone's tip, 1 / sin of its half-angle, a mitre between two faces and a corner of three, or a thousand times the thickness where four faces or more meet), built whole and again with each such cone split in two halves along its axis. With mitred joins the offset can't close a whole turn of a cone at its own tip, so a thickening that comes out wrong there is built in halves and their history carried back to the face; this is the failure where that too comes out wrong. It names the conical face whose axis the result ran along and where its apex is, and always carries what was made; it gives no size. Also a cone's side that comes to its apex, thickened towards its axis, where built in halves it failed or came out wrong (decision 2818): that one names the face, carries nothing and gives no size. A thickening found too far-reaching with no cone's apex, or past along no cone's axis, fails with `kerf.invalid-result` Also, from any of the four, a face that comes to a point other than a cone's apex (a surface of revolution's pole, a loft to a point) where the way its offset goes there can't be read soundly: the face turns over within the offset's reach of the point, leaves it along its axis, or has no single normal there (decision 2819): it names the face and where its point is, and carries nothing, as nothing was made; and, from any of the four, a face that comes to such a point where the way is read but the point isn't round enough for an offset across it: its offset there isn't proved a circle about an axis through the point (the face isn't a cone, a surface of revolution about such an axis, or a B-spline whose normals round the point make one angle with it), or, the offset going away from that axis, the face bends somewhere across it more tightly than the offset (decision 2819, review 4): it names the face and its point, says so, and carries nothing (`OffsetDiagnostics.ConeApex`; decision 2709; Swarf's request 68) |
| `offset.tolerance-grown` | `Offset`, `ThickSolid`, `Hollow` (warning) | The result's edges or vertices have a tolerance more than 100 times the larger of the tolerance asked and the input's: its faces meet only to within it, and a Boolean or a measure of it is sure only to that; values `largest`, `asked` (decision 3146, 0.12) |
| `offset.join-refused` | `Offset`, `ThickSolid`, `Hollow`, `Thicken`, `Offset2D`; `OffsetVolumes` | The join given isn't one an offset builds: `JoinKind.Tangent`, which OCCT names but never built, is refused before anything is made (decision 2789). Use `JoinKind.Arc` or `JoinKind.Intersection` |
| `offset.miter-not-straight` | `Offset`, `ThickSolid`, `Hollow`, `Thicken` (mitered joins) | A straight miter can't be built exactly: a face curved across an edge must be carried on past it along its tangent, and doesn't run to a bound of its parameters there (decision 2895). It is refused before anything is made, naming the face and the edge. Round joins build such shapes |
| `feature.draft-face-failed` | `FeatureOperations.Draft` | A face can't be drafted, with the face; the message says what couldn't be computed (the face's new surface, an edge where it meets a neighbour, or a corner) in plain words, not by OCCT's status name (decision 2883) |
| `feature.failed` | `FeatureOperations` | A feature failed with no status |
| `feature.history-incomplete` | `FeatureOperations.ExtrudeUntil` | A warning: the result was made by Kerf's own Boolean of the shape and the prism, where the engine's was wrong, and its history is that Boolean's, without the faces the profile's edges generated (decision 3139) |
| `healing.fix-failed` | `Fix`, `FixWireframe`, `FixFace` | The shape, its wireframe or the face couldn't be fixed |
| `healing.simplify-failed` | `Simplify` | The shape's faces and edges couldn't be unified, or unifying them would have made the shape invalid |
| `healing.conversion-failed` | `ConvertToBSpline`, `ApproximateBSplines` | The shape's surfaces couldn't be converted to B-splines, or its B-splines couldn't be approximated |
| `healing.shell-not-closed` | `MakeSolid` | The shell isn't closed, so it bounds no solid, or it couldn't be made into a solid |
| `healing.sewing-failed` | `Sew` | The shapes couldn't be sewn |
| `drawing.projection-failed` | `DrawingOperations.ProjectLines` | The projection failed: the shapes couldn't be meshed for the polygonal algorithm |
| `drawing.faces-not-meshed` | `DrawingOperations.ProjectLines` (warning) | Some faces couldn't be meshed for the polygonal algorithm, so their lines may be missing |
| `drawing.visibility-wrong` | `DrawingOperations.ProjectLines` with `DrawingOptions.CheckVisibility` | The sight-line check found the drawing wrong: lines drawn visible where the shapes cover them, or hidden where nothing does. The message says how many, and the first |
| `drawing.sheet-overflow` | `Sheet.Draw` (warning) | A view or a note doesn't fit: it is outside the border, over the title block, or past its cell |
| `drawing.render-failed` | `Renderer.Render` | The picture couldn't be made: the scene's coordinates aren't finite |
| `drawing.png-write-failed` | `Png.Write`, `Png.WriteAsync` | The picture couldn't be written |
| `drawing.svg-write-failed` | `Svg.Write`, `Svg.WriteAsync` | The drawing couldn't be written |
| `mesh.faces-not-meshed` | `Mesher`, the STL, glTF, 3MF and OBJ writers, `Render`, `ToScene`; Kerf.Modeling's `Triangulate()` and exports (warning) | Some faces couldn't be meshed, a step of the mesher said so or not: they have no triangles, or none of any area though they are wider than the deflection asked (at a relative deflection, its share of the face's size), so a file written lacks them; the message says why only where it is so of every face named; with the faces (`Shapes`) and their places among the shape's faces (a writer names the part too; decision 2742) |
| `mesh.failed` | `Mesher`, the writers given a shape | The shape couldn't be meshed |
| `mesh.too-large` | `Mesher` | The mesh would have more triangles than `MeshOptions.MaxTriangles`: the deflection is too fine for the shape, or the limit too low |
| `mesh.faces-refused` | `Mesher` | Some faces were refused and left without triangles, as their mesh would take far more memory than their size and the deflection justify, from a damaged surface or range (decision 1942). The failure carries the rest of the mesh |
| `exchange.part-not-written` | the STL, glTF, 3MF and OBJ writers (warning) | A part has no faces (a line, an edge, a wire), so nothing of it is written, as Kerf's mesh writers write only faces' triangles (glTF and OBJ could hold lines); naming the part (decision 2743) |
| `exchange.write-failed` | the STEP, BREP, STL, glTF, 3MF and OBJ writers; Kerf.Modeling's `Export…` methods and `ExportDxf` | A writer couldn't write: an STL mesh with no triangles or too many, a shape holding a mesh written as BREP without triangles, a model that couldn't be written, or a stream or file that couldn't be written (the message gives the I/O error) |
| `exchange.malformed` | the BREP and mesh readers, `TriangleMesh.Make` | The data is malformed or truncated, or holds nothing to read (STL data with no triangles, or none with an area); the message says what |
| `exchange.limit-exceeded` | the readers | The data is past a reader's limits (`ReadLimits`, `Stl`'s bytes or triangles), or nested too deep to read. A BREP shape placed with a scale whose copy would pass `ReadLimits.MaxExpandedShapes` carries `count`, `limit` and `scale` (decision 2691) |
| `exchange.root-scaled` | `Brep.Read` (warning) | The data places its shape with a uniform scale, which the read made part of the geometry (decisions 2452, 2691). Value `scale` |
| `exchange.trailing-data` | `Stl.Read` (warning) | Binary STL data has bytes after the triangles its header counts that aren't another binary file; they aren't read (decision 2813). Value `bytes` |
| `exchange.unterminated` | `Stl.Read` (warning) | STL text ends where a facet or `endsolid` is due: its facets are read, but the file may have been cut short (decision 2813). Value `line`, the last line, from 1 |
| `exchange.triangles-dropped` | `Stl.Read`, `TriangleMesh.Make`, `Gltf.Read` (warning) | Triangles with two corners at one point have no area and are left out (decision 2814). Values `triangle`, the first, from 1, and `count`. From STL and `TriangleMesh.Make` one warning, the message naming the first ten; from glTF one for each mesh, the message naming the first. Three corners in a line are kept |
| `exchange.unit-unnamed` | `Step.Read` (warning) | Parts declare a length unit converted from another but give it no name; their lengths are converted by its factor, rightly (decision 2815). One for each size of such a unit, naming its parts; value `millimetres`, absent where the size can't be worked out. It isn't `exchange.unit-missing` |
| `exchange.extension-ignored` | the glTF reader (warning) | The data requires an extension of its materials or textures, and was read without it (decision 2816) |
| `exchange.primitive-skipped` | the glTF reader (warning) | A primitive isn't triangles (points, lines) or has no positions, so it isn't read (decision 2816). Values `mesh` and `primitive`, from 0 |
| `exchange.tolerance-raised` | `Step.Read` (warning) | Edges stated tolerances below the distance between their 3D curve and their curves on faces at the same parameter, measured on every knot span of both curves with every peak refined; the read raised each, and its vertices, to 5% over its measure, within the read's largest tolerance (decision 98102). The message names the parts and the edges in each (their index among the part's edges, from 1), the first eight, and the furthest with its figures. Values `count`, `ratio` (the largest measure over the tolerance stated) and `largest` (the largest tolerance raised to, mm) |
| `exchange.tolerance-understated` | `Step.Read` (warning) | As `exchange.tolerance-raised`, for edges that couldn't be raised: their measure is past the read's largest tolerance, or a point of their curves couldn't be evaluated; they are left stating less than they are off (decision 98102). Values `count`, `limit`, and where measured `ratio` and `largest` (the largest measure, mm) |
| `exchange.curve-off-edge` | `Step.Read` (warning) | Edges bounding faces are left not SameParameter: their curves on faces aren't held to their 3D curves at the same parameter, so their tolerances say nothing of how far those lie. A read with `Heal` off leaves the file's so; the healing leaves only curves straying further than ten times their edge's size and 1, rather than state a tolerance that large (decisions 98101, 98104). A check of the shape finds them invalid. The message names the parts and the edges in each, the first eight, and the furthest with its measure. Values `count` (edges), `faces` (the faces they bound) and, where every one could be measured, `largest` (the furthest a curve on a face lies from its 3D curve at the same parameter, mm) |
| `exchange.curve-on-face-missing` | `Step.Read` (warning) | Edges have no curve on a face they bound that isn't a plane: a read with `Heal` off of data giving only 3D curves (decision 98104). Such faces can't be trimmed, meshed or checked by their edges; a check of the shape finds them invalid. The message names the parts and the edges in each, the first eight. Values `count` (edges) and `faces` |
| `mesh.deflection-estimated` | `Renderer.DefaultMeshOptions`, `Render`, `ToScene`; Kerf.Modeling's `MeshOptions.For`, `Triangulate()` (warning) | The default deflection was estimated, as the shape's size isn't known: from a box larger than the shape (its enclosure), or from the extent of its edges' tight boxes, leaving out any edge with no finite box (counted by `unbounded-edges`); with the `deflection` and the box's reason (`MeshDiagnostics.DeflectionEstimated`; decision 2680) |
| `mesh.deflection-unknown` | the same | No default deflection can be had: no finite box is known to hold the shape and no edge of it has a finite box with an extent (a face on a whole plane, a lone infinite line): give one (`MeshDiagnostics.DeflectionUnknown`; decision 2680) |
| `mesh.deflection-exceeded` | `Mesher`, the glTF, 3MF and OBJ writers, `Render`, `ToScene` (warning) | Some faces' meshes may be further from their surfaces than the deflection, by a bound on every face once meshed (exact for planes, spheres and cylinders, in closed form for cones, a grid's points plus the interpolation's error from the second derivatives elsewhere, bounded from the poles on B-splines and Béziers and their extrusions and revolutions, sampled and said unproven on other surfaces), with the faces and the values `largest` (the bound), `measured` (the furthest point measured, as the message says: its distance, at least it, or from its foot) and `tolerance` (decisions 2071, 2860, 2868, 2869) |
| `mesh.volume-short` | `Mesher`, the STL, glTF, 3MF and OBJ writers, `Render`, `ToScene`; Kerf.Modeling's `Triangulate()`, `Tessellate` and exports (warning) | A closed solid's mesh holds less than the solid by more than 5% of its volume (decisions 3095, 3096): the mesher bounds a distance, not a volume, and a deflection coarse against a part's thin features keeps every point within it and still loses volume (a ruled loft of ellipses 5 × 0.5 at 0.15, every point within 0.90 of it, 7.86% short). Names the solid (`Shapes`, and its place among the shape's solids) and the deflection, and suggests a finer one; with `shortfall` (a share: 0.0786), `volume` (the solid's: the kept figure, or the coarse one where that decided, within about 1e-2 of it), `mesh-volume`, `deflection` (relative where the mesh's is), `bound` (the mesh's area times each face's deflection, as a share of the solid's volume: about the most a mesh within its deflection can lose; past it the mesh is off its surface, and the message says so) and `solid` (from 0). The solid's volume is the one kept for it (decision 3020, its home figure for a mirrored instance), or, where none is, measured to a relative 1e-2 beside the mesher and not kept, or, where that figure's confirmed doubt leaves the verdict open, to the default and kept. Only forward and reversed faces count, in the mesh as in the solid's volume (an internal shell bounds nothing). Not checked: open shells, a solid with a face not meshed (`mesh.faces-not-meshed` says that), a solid whose volume can't be measured or was measured with a fit past its tolerance; a mesh holding more than its solid isn't warned of, by the owner's ruling (`MeshDiagnostics.VolumeShort`) |
| `mesh.open` | `TriangleMesh.ToSolid`, `Measure` (a volume), a mesh-only face's volume | An edge has one triangle: the mesh has a hole, so it bounds no solid and has no volume; with `count` and the first `triangle`, from 1 (decision 2804) |
| `mesh.non-manifold` | the same | An edge has more than two triangles (a duplicated triangle among them), or a point's triangles make more than one fan (surfaces touching at a point); with `count` and the first `triangle` or `point` |
| `mesh.non-orientable` | the same | The triangles can't all face one way (a surface with one side); with the `triangle` met |
| `mesh.degenerate` | the same | A triangle has no area (decided exactly), or one narrower than 1e-7 would be a face of its own, or an edge is shorter than 1e-7; with `count` and the first `triangle` |
| `mesh.self-intersecting` | the same | Triangles cross or touch where they share no edge, decided exactly, every time; with `count` (up to 1,000) and the first pair, `triangle` and `other` (decision 2805) |
| `mesh.nested` | the same | A shell lies inside another of the same object facing the same way (a region inside twice), or a shell whose facing can't be read (half its triangles each way) meets another; with a `triangle` of each (decision 2811) |
| `mesh.mixed-with-faces` | the shapes' measures, boxes and Booleans (`MeshParts`) | A shell or solid holds faces of triangles with no surface beside faces with surfaces, so neither can be taken apart and measured or cut (decision 2808) |
| `mesh.limit-exceeded` | `TriangleMesh.ToSolid` | The solid would take more memory than `MeshSolidOptions.MaxMemoryBytes` (a gibibyte by default, about 500,000 faces), by an estimate after merging; with `faces`, `estimate` and `limit` in bytes (decision 2806) |
| `mesh.flipped` | `TriangleMesh.ToSolid`, `Measure` (warning) | Triangles wound against their neighbours were turned round to face out as the rest do; with `count` and the first `triangle` |
| `mesh.faces-merged` | `TriangleMesh.ToSolid` (warning) | Flat triangles were merged into faces whose corners are off their planes by more than 1e-7, which the solid's tolerances there hold; with the planar `tolerance`, the `largest` tolerance given and how many `faces` (decision 2803) |
| `mesh.cavity-ambiguous` | `TriangleMesh.ToSolid`, `Measure` (warning) | A cavity lies inside several outward solids of other objects at once, which overlap there; it is the cavity of the smallest alone; with a `triangle` of the cavity, the `other` it was given to and the `count` holding it (decision 2811) |
| `mesh.inside-out` | `TriangleMesh.ToSolid`, `Measure` (warning) | A closed piece every triangle of which faced in (or a cavity written facing out) was turned round; with `count` (pieces) and a `triangle` of the first |

## The modelling layer

An operation of Kerf.Modeling that fails in the kernel returns a failed `Result<T>` carrying the kernel's diagnostics
(from the bridges above), each error's message prefixed with what was being done, outermost first (unit 10M3; until then a
`KerfException`). Bento shows the first error's message in the cell:

- `box 0 × 1 × 1 failed: The value must be a positive number` (`kerf.invalid-argument`)
- `fuse of a Box with a Cylinder failed: Some of the arguments are self-interfering shapes` (the inputs by class)
- `extrude until / extrude failed: the geometry can't be constructed: BRepSweep_Translation::Constructor`

The operations that return results are every operation in `Operations` that can fail (`Fillet`, `Chamfer`, `Extrude`,
`Loft`, `Revolve`, `Sweep`, `Offset`, `Hollow`, `Thicken`, `Draft`, `Split`, `Project`, `FillOutline`, `ConvexHull`,
`FullRound`, `Section`, `Trace` and the objects' `Make…` twins; `Mirror`, `Scale`, `BoundingBox`, `ProjectPoints` and
`ProjectWorkplane`, pure computations on a valid shape, return the value), the algebra's `Add`, `Subtract` and `Intersect`, a `Selector`'s `Apply`, `FindMaximumFilletRadius`, `FindMaximumChamferDistance`,
`Measure` and the importers. The shorthands that can't return one (the operators `+ - &`, the objects' constructors such
as `new Box(0, 1, 1)`, the properties, the topological shapes' own methods) throw `ModelingException` (an
`InvalidOperationException`) with the same diagnostics, the kernel's failure inside (unit 10M3; batch A1 of 0.10). The
failures the layer detects itself have codes of their own (`ModelingDiagnostics`), the kernel's diagnostics that led to
them following:

| Code | Where |
|---|---|
| `modeling.fillet-failed` | A 3D fillet that fails or is invalid (the message names the edges and why); a 2D fillet's corner that the radius doesn't fit, or is too small for (the message gives a radius shown to build there), or a vertex that isn't a corner between two edges (an open wire's end, or a closed edge's seam that turns a corner; a smooth seam, as a circle's, is left as it is), named by its point, never by the vertex's own text (decision 2881). A 3D fillet that failed names the edges at fault the kernel named: the faulty contours' its errors after it name. Where they name none ("there are no suitable edges"), it names none: not known which (Swarf's request 14) |
| `modeling.fillet-interrupted` | In a 2D fillet's failure, the notice that a kernel step after the radius asked (a larger radius tried) met a fault, a bug in the port; the fault's own `kerf.engine-fault` entries follow it (decision 2884, round 10) |
| `modeling.chamfer-failed` | A chamfer that fails or is invalid |
| `modeling.offset-failed` | A 2D offset, or a face's, shell's or solid's offset (a solid's since unit 10M3) |
| `modeling.loft-failed` | A loft that is invalid and can't be recovered (unit 10M3: it was an `InvalidOperationException`) |
| `modeling.thicken-failed` | A face or shell that can't be thickened (unit 10M3: it was an `InvalidOperationException`) |
| `modeling.draft-failed` | A draft a face can't take (the face is the diagnostic's shape), a face of a kind a draft doesn't take (not a plane, cylinder or cone; those faces are its shapes, where it threw `ArgumentException`), or a drafted solid that fails |
| `modeling.spline-failed` | A B-spline that can't be interpolated or approximated through the points |
| `modeling.hole-failed` | A hole `CutHole`, `CutCounterBoreHole` or `CutCounterSinkHole` can't cut as asked: a size that isn't a positive number, no locations, a part with no volume; a counterbore or countersink no wider than its hole, a blind hole no deeper than its counterbore or countersink's cone; a hole that starts inside the part, or on no face's surface (in the air, or level with a face but over a pocket or an opening wider than its outline, the message giving how far off it is), or in a concave corner (the foot of a boss or a riser) or a smooth join, or tilted on a cylindrical or spherical face narrower than its outline (a fillet) whose mouth runs off the face (something besides the faces it runs smoothly into standing behind its start plane, or a face beside it rising beyond its surface), or on a torus or a free-form face with some of the part behind its start plane inside its outline meeting the face, or inside a bore or a spherical hollow too narrow for it at its angle; a Z pointing into the part or lying along the face; a hole that would remove nothing; a counterbore with no floor (a flat face facing the start within its ring) or a countersink with no seat (some of its cone with the hole carrying on below it), the message saying why: how thick the material at the start is, or that a hole as wide as the head is already there; or holes that would remove all of the part. The message names the hole (by its number, from 1, when there are several), where it is and what to change |
| `modeling.hole-changed-solids` | A warning, not a failure, in the result of `CutHole`, `CutCounterBoreHole` or `CutCounterSinkHole`: the holes took away a whole solid of the part (a pin a through hole passes over) or split one into more. The part is returned as cut; the message says how many solids it had and has |
| `modeling.no-faces` | An extrusion, revolution, sweep, thickening or loft section, or a 2D fillet or chamfer, given something with no faces (a sketch of points, a curve); what it was given is the diagnostic's shapes. Nothing at all still gives nothing |
| `modeling.mixed-dimensions` | A fillet or chamfer of a shape that mixes dimensions, such as a sketch's faces with loose points beside them; the shapes of the lower dimensions are the diagnostic's |
| `modeling.foreign-selection` | Edges or faces to fillet, chamfer or draft, a chamfer's reference face, an offset's or `Hollow`'s openings, the edges `FindMaximumFilletRadius` or `FindMaximumChamferDistance` measures, or a 2D or 1D fillet's or chamfer's vertices that aren't the shape's own (taken from another copy of it); they are the diagnostic's shapes |
| `modeling.selector-not-applicable` | A `Selector`'s step can't be applied to the shapes it was given (a group by radius over straight edges): `Selector.Apply` returns it as a failure (until 0.10 it threw it as a `ModelingException`), carrying the step's index as `step` (a whole number, from 0) and the shapes it couldn't measure each alone; where it fails only on them together, it says so and names none (not known which); the step's own failure (`modeling.not-measurable`, or an unconfirmed measure) is in its message |
| `modeling.not-planar` | `FillOutline` given wires that don't lie in one plane (the wires are its shapes, 0.10), or a solid loft whose first or last section doesn't (its wire, 0.11) |
| `modeling.face-failed` | A face that can't be made from closed, planar wires, the kernel's error after it (0.10); `MakeHoles`, whose failures it was too, is deleted (0.11: the kernel's `WithHoles`) |
| `modeling.sheet-failed` | `Operations.Sew` (and a sheet's 2D fillet and chamfer, `CutSheet`): faces that don't sew into one connected shell, or a shell not valid or not manifold; for the 2D fillet, chamfer and `CutSheet` only, a face neither planar nor cylindrical (`Sew` takes any surface since 0.13, decision 94504); the faces or the shell are its shapes (0.11) |
| `modeling.extrude-failed` | An extrusion up to a target that made nothing, or something that isn't faces where it met the target (0.10) |
| `modeling.taper-changes-shape` | A tapered `Extrude`: the profile's outline, moved in or out by the taper, changes shape before the far end (a side shrinks away, a gap closes, the outline splits), so the sides would cross. Its `bound` is how far along the extrusion the outline first changes; its shape is the profile. A shell of a taper whose inner wall's outline changes shape is refused with it, carrying as `limit` the thickness that keeps it. Also a warning on a tapered `Extrude` that is built (decision 2937): a hole, moved by the taper, meets the outer outline or another hole part way along, so past there the hole opens through the side; values `bound` (where they meet), `sampled` (where that was read from sampled points) and `face` |
| `modeling.taper-corner-gap` | A tapered `Extrude`: at a sharp corner the outline widens, and the two sides, carried on, curve apart and no longer meet, so the taper's sharp corner isn't defined. The message names the corner and the face; its `bound` is how far along they part. `TaperCorners.Rounded` rounds such a corner |
| `modeling.taper-not-offset` | A tapered `Extrude`: the kernel couldn't offset the profile's outline in its plane by as much as the taper needs (as for some fonts' letters); the kernel's diagnostics follow. With `TaperCorners.Rounded`, also a taper with rounded corners that can't be built; the words say why |
| `modeling.taper-inexact` | A tapered `Extrude` couldn't be confirmed as the taper: a lofted taper's sides stray further than `MaxTaperDeviation`, its volume is more than 0.1% off, or it couldn't be measured (decision 2934). Values `volume` and `expected`, and `wire` and `face` where they apply; the solid is its shape and the failure's invalid value |
| `modeling.taper-approximate` | A tapered `Extrude`, a warning: built, but its sides stray from the taper's by more than Kerf.Modeling's tolerance, within `MaxTaperDeviation` (decision 2934). Values `largest`, `mean`, `tolerance`, `limit`, `volume-error`, `wire`, and `face` from `Extrude` |
| `modeling.path-not-joined` | Edges that must join end to end into one wire don't (every `Sweep` form, `Offset` of a curve); the edges are its shapes, the kernel's `construction.wire-not-connected` (which carries the edges too, 0.11) after it (0.10) |
| `modeling.not-split` | `Split` by a face or shell that doesn't divide a solid (each judged alone): a warning where the solid lies wholly on one side of a planar splitter's plane (kept whole, or left out, by that side), a failure where that plane passes through it or the splitter is curved (no side to keep), or where it divides the solid but every piece lies on one side (a guard: the pieces' faces on the splitter tell their sides, a closed splitter's inside beneath its normal, since 0.12); the solid and the splitter are its shapes (0.10) |
| `modeling.split-no-side` | `Split` by a face or shell where a piece lies against the splitter from both sides (a sheet twisted through the solid, a shell whose faces' normals disagree), so it is on neither: `Keep.Top`, `Keep.Bottom` and `Keep.Both` fail, and `Keep.All` returns every piece with this as a warning for each such piece; the solid, the piece, the splitter faces it lies against and the splitter are its shapes (0.12) |
| `modeling.split-side-unknown` | `Split` by a face or shell where which side a piece lies on couldn't be told: no point inside its face on the splitter was found (a few fixed points of the face, then beside each of its edges) to compare that face's normal with the splitter's at; as `modeling.split-no-side`, Top, Bottom and Both fail and `Keep.All` warns, never a guessed side; the same shapes (0.12) |
| `modeling.nothing-projected` | `Project` of objects from which nothing projects (a part's solids, or edges and wires alone, which in algebra mode project to no faces); what was given is its shapes (0.10) |
| `modeling.not-measurable` | Shapes sorted or grouped by a measure one of them hasn't (`ShapeKey`: a straight edge's radius, a vertex's length): thrown as a `ModelingException` naming the shape by `GroupBy`, `OrderBy` and the like, and met by a `Selector`'s step as `modeling.selector-not-applicable` (0.10) |
| `modeling.loop-not-closed` | `FillOutline` given curves that don't close into a loop: the message gives the open loop's ends, the curves given are the shapes (0.10; it threw `ArgumentException` "Face can only be created with closed wires") |
| `modeling.loop-touches-itself` | `FillOutline` given a closed loop that touches itself (two lobes meeting at a corner, a notch reaching the far side), so it bounds no single face; `FindRegions` gives a face for each region. The loop's edges are its shapes |
| `modeling.curves-left-out` | `FillOutline` given curves that aren't part of the one closed loop it makes a face of (a line across it, a tail, a second closed curve), where build123d drops them silently; the edges left out are its shapes |
| `modeling.regions-not-planar` | `FindRegions` given curves that don't lie in one plane, or not in the plane it was given; the message names them |
| `modeling.no-regions` | `FindRegions`: the curves enclose no region |
| `modeling.curves-enclose-nothing` | `FindRegions`, a warning: curves that bound no region (tails, stray lines) were left out; they are its shapes, and the message gives their ends |
| `modeling.not-cleaned` | A warning, not a failure: a result was kept as it was made, not cleaned, because cleaning failed or would have made it invalid or changed its volume. On the object made and the operation's result (unit ERR) |
| `modeling.no-history` | A failure, in the result: `Select.New` or `Select.Last` asked of an object with no record of the operation that made it, or `FacesMadeBy` and its kin asked of or about one (what was made is unknown, not none). It was a warning that selected nothing until batch K7 |
| `modeling.made-by-unknown` | A failure, in the result of `FacesMadeBy`, `EdgesMadeBy`, `VerticesMadeBy` or `Trace`: on the way from the step asked about to the object, a step recorded nothing (a shell, a sketch's offset) or took in a shape with no record (an object given as a kernel shape), so some sub-shapes might be the step's; they are the diagnostic's shapes |
| `modeling.not-in-history` | A failure, in the result of `FacesMadeBy` and its kin: the object isn't known to have been made through the step asked about |
| `modeling.made-by-shared` | A warning, not a failure, in the result of `FacesMadeBy` and its kin: sub-shapes partly the step's and partly another's (a face of a boss flush with a plate's side) were left out, as `MadeByIncluding.Shared` wasn't asked for; they are the diagnostic's shapes |
| `modeling.derivation-unrecorded` | A failure of `FacesDerivedFrom` or `ParentsOf`: what was derived from some sub-shapes, or what one was derived from, can't be told, as an operation on the way didn't say what it made them from (a fillet's new vertices), or was given a shape with no record. Nothing is guessed from the geometry; the failure carries them |
| `modeling.derivation-ambiguous` | A failure of `FacesDerivedFrom` or `ParentsOf`: a sub-shape might be the one a step made something from, but the history doesn't say it is (a piece of a sub-shape split after the step used the whole, the same object given twice). None of them is chosen; the failure carries them |
| `modeling.patch-not-closed` | `Patch`: an edge end meets no other within the join tolerance (a tenth of the applied tolerance); value `gap`, `tolerance` (decision 3319) |
| `modeling.patch-not-one-loop` | `Patch`: three edge ends meet (a branch), or edges are left over once a loop has closed |
| `modeling.patch-loop-crosses` | `Patch`: the loop crosses or touches itself, or turns back at a corner; value `distance` (decision 3319) |
| `modeling.patch-degenerate` | `Patch`: the loop encloses no area (on a line, two edges on one another, a sliver); values `area`, `width` |
| `modeling.patch-inexact` | `Patch`: the surface is further from an edge, or a point asked, or inside from a far finer approximation of its plate, than the applied tolerance at its finest; values `deviation`, `tolerance`, `edge` or `point` (decisions 3318, 3322) |
| `modeling.patch-unsettled` | `Patch`: a plate asked tangent, built again from another sampling of its boundary, moves inside by more than half its tolerance, so the sampling set it; or, with nothing asked tangent, built from its boundary bent a thousandth of the loop's size in a saddle, moves more than 2.5 times as far; or that second plate couldn't be built or is off its own boundary; values `distance`, `limit`, `degree`, and `ratio` for the bend (decisions 3320 to 3322) |
| `modeling.patch-fill-declined` | `Patch`: a warning carried with a refusal, never alone: the variational fill, tried first for loops of three and of five to eight sides, doesn't apply to the loop, and the plate tried instead was refused too; the message says why (a reflex corner, a corner turning under 30° or within 10° of turning right back, corners whose kinds can't be compared along the sides, sides whose lengths make no polygon, a side whose curve on the domain can't be fitted, or a surface that pinches at a corner) (decision 3327) |
| `modeling.network-not-grid` | `NetworkSurface`: a section and a rail meet two or more times within the applied tolerance; values `section`, `rail` (from 0), `count`, `x`, `y`, `z` (the second crossing along the section); the message says where they run together within the tolerance rather than cross (decision 92903) |
| `modeling.network-curves-miss` | `NetworkSurface`: a section and a rail come no closer than `gap`, more than a tenth of the applied tolerance (`limit`); values `section`, `rail` (from 0), `gap`, `limit`, `x`, `y`, `z`; one per pair, all given together (decision 92903) |
| `modeling.network-inexact` | `NetworkSurface`: the surface built exactly is measured further than the tolerance from a curve (values `section` or `rail`, `deviation`, `x`, `y`, `z`), or can't be built exactly; `tolerance`, `approximate` 1 where `NetworkFit.ExactElseApproximate` wasn't set, `fitted` (the approximation's measured deviation, where one was fitted) (decisions 92904, 92905); asked `TangentTo` or `CurvatureTo`, the variational fill doesn't pass within the tolerance of an inner curve (values `section` or `rail`, `deviation`, `tolerance`, `x`, `y`, `z`), or the network's own surface, which places the curves for it, isn't within it (decision 93401); asked fitted within the tolerance (`NetworkFit.WithinTolerance`), a curve can't be refitted within a quarter of it on 128 spans, or the fitted surface is measured past it (values `fit` 1, `section` or `rail`, `deviation`, `tolerance`, `x`, `y`, `z`; decision 95402) |
| `modeling.network-approximate` | `NetworkSurface` (warning): fitted approximately, as allowed, and measured within its tolerance; values `deviation`, `tolerance`, `fit` 0 (decision 92905); or fitted within its tolerance as asked (`NetworkFit.WithinTolerance`), `fit` 1 (decision 95402) |
| `modeling.network-ripples` | `NetworkSurface` (warning): a cell bulges from the Coons patch of its own four sides by more than a quarter of its diagonal; values `section`, `rail` (the cell's first, from 0; -1 for the surface's own edge), `ripple`, `bulge`, `x`, `y`, `z` (decision 92907) |
| `modeling.network-folds` | `NetworkSurface`: two sections, or two rails, meet anywhere but at an end of both, checked before building (values `section` or `rail` and `other`, from 0, `x`, `y`, `z` where they first meet; decision 92910; where the other family is all closed, one pair that is the same curve throughout, on the closed curves' seam, is the seam and passes, decision 92913); or the surface's normal turns back (over 90° between neighbors on an 8 x 8 grid a cell) or vanishes anywhere inside it (only on its boundary, at a pole, may it vanish); values `section`, `rail` (omitted where a folded surface leaves the curves' places in doubt), `x`, `y`, `z` (decision 92906); or the kernel's proof (`Surfaces.Folds`, decision 93001), run on the whole surface, finds it folding or passing through itself, at the point it confirmed, values `x`, `y`, `z`, its reason in the message (decision 92911) |
| `modeling.network-not-proved` | `NetworkSurface`: the kernel's proof (`Surfaces.Folds`) couldn't show the surface free of folds and crossings either way (a crease sharper than its cones, two parts too near to tell apart, its work limit); it isn't built unproved. The message gives the proof's reason; values `x`, `y`, `z` where the proof says where (decision 92911) |
| `modeling.network-too-complex` | `NetworkSurface`: more than 250,000 poles, estimated before building from the merged knot vectors (refused then only past twice the cap, decision 93403) or counted after; values `poles`, `limit` (decision 92908) |
| `modeling.network-failed` | `NetworkSurface`: the kernel couldn't build the surface through curves that passed the checks, other than for exactness; values `stage`, `status`, the kernel's `construction.gordon-failed` kept beside it (decision 92902); or curves of one family meet at a tip, where the exact construction failed (or came out off its curves) and the fit folds, with or without `NetworkFit.ExactElseApproximate`: values `tip` 1, `section` or `rail` and `other`, `x`, `y`, `z` the tip (decision 92914) |
| `modeling.network-not-continuous` | `NetworkSurface` asked `TangentTo` or `CurvatureTo`: not made so; a closed network, or a boundary that isn't four of its curves meeting at their ends, refused before the fill; or the variational fill didn't meet the tangency, curvature or boundary asked (the patch's own diagnostic kept beside it, its edges mapped to the network's curves in the message); values `section` or `rail` (the boundary curve, from 0), `angle`, `error`, `deviation`, `tolerance`, `x`, `y`, `z` as the fill gives them (decision 93401) |
| `modeling.network-seams-misaligned` | `NetworkSurface`: closed curves of one family don't start in the same place across the other family (on the same curve, or between the same two), so their seams don't line up; refused before building; values `section` or `rail` (the first out of line, from 0), `other` (the first closed curve), `x`, `y`, `z` its start (decision 93402) |
| `modeling.patch-region-ambiguous` | `Patch`: the loop lies on a quadric, but which region of it is the patch is ambiguous: the faces asked tangent lie on both sides of the loop; or, with nothing asked tangent, the loop halves its sphere (the smaller region over nine tenths of the larger); anything else that keeps the quadric from being used leaves the loop to Coons or the plate; value `edge` (decisions 3323, 3324) |
| `modeling.patch-folds` | `Patch`: the plate's normal points both ways across the loop's mean plane inside it; values `angle`, `x`, `y`, `z` (decision 3320) |
| `modeling.patch-point-outside` | `Patch`: a point asked lies outside the loop, the surface reaching it only beyond the face's boundary; values `point`, `distance` (decision 3318) |
| `modeling.patch-not-tangent` | `Patch`: the patch meets a face asked tangent further off than the angular tolerance, 0° to 180° (a fold back onto the face 180°), the message naming the surface made; values `angle`, `tolerance`, `edge` (decisions 3318, 3324) |
| `modeling.patch-corner-overconstrained` | `Patch`: no surface can be tangent or curvature continuous as asked at a corner; values `angle` (reasons 1, 2) or `error` (reasons 3, 4, relative), `corner` and `reason`: 1, two edges asked tangent meet where their faces' tangent planes differ; 2, an edge not asked tangent leaves the tangent plane of the face its neighbor is asked tangent to (decision 3328); 3, two edges asked curvature continuous meet where their faces bend differently; 4, an edge meets one asked curvature continuous and bends unlike that face along its way, or is asked tangent to another face that twists along its way unlike that face (decision 93103); naming every such corner |
| `modeling.patch-not-curvature-continuous` | `Patch`: a patch asked curvature continuous (`CurvatureTo`) bends unlike the face along an edge by more than `CurvatureTolerance` (relative, all directions, measured densely); or no construction that can hold curvature takes the loop (the variational fill declined or refused it, its reason following; never the plate); values `error`, `tolerance`, `edge`, `x`, `y`, `z`, `patch`, `face` (the two normal curvatures across the edge, 1/mm) where measured (on the fill's grid: `error`, `tolerance`, `cells`, and `edge`, `x`, `y`, `z` where its points held are furthest off); shapes the edge and the face where measured, else the loop's edges (decision 93101) |
| `modeling.patch-tangent-face` | `Patch`: a face asked tangent holds none of the loop's edges, or an edge lies on two such faces |
| `modeling.patch-failed` | `Patch`: the plate or Coons patch couldn't be made at all, the kernel's diagnostics after it; values `degree`, `settings`, `tolerance` |
| `modeling.patch-tolerance-raised` | `Patch`, a warning: the surface is further from an edge than the edge's own tolerance, within the patch's, the message naming the patch's edges that carry it or saying none does; values `deviation`, `tolerance`, `edge`, and on a plate with nothing asked tangent `inside`, an estimate of how far inside the plate may be from the plate of the exact loop, 2.5 times the deviation (decisions 3315, 3325) |
| `modeling.enclose-open` | `Operations.Enclose`: the faces, sewn, leave free edges (its shapes); values `count` and `openings`; the message lists each opening, its edges and largest gap, and one `modeling.enclose-opening` follows for each (decisions 3317, 94503) |
| `modeling.enclose-opening` | `Operations.Enclose`, an info after `modeling.enclose-open`, one for each opening: its loop of free edges (a wire `Patch` takes) or its edges as its shape; values `opening` (from 1), `edges`, and, where there is another opening, `gap` (its largest distance from another opening's edges) and `x`, `y`, `z` (decision 94503) |
| `modeling.sew-tolerance-raised` | `Operations.Enclose`, `Sew`, `Openings`, a sheet's 2D fillet, chamfer and `CutSheet`: a warning: the sewing closed a gap between edges further apart than their own tolerances allow (the sum of the two largest), within the sewing tolerance; values `gap` (the largest), `tolerance`, `count`, `capped`, `x`, `y`, `z`; the sewn edges its shapes; every edge sewn from two or more checked against its own faces (same-parameter deviation), one lying further off than its tolerance raised to 1.1 times its deviation, said even where no gap passed the edges' tolerances (`count` 0): `raised` (how many), `along` (how many of them lie along their 3D curves within the sewing tolerance, their curves on a face tracing the same curves at another pace, decision 97101), `past-asked` (the largest raised tolerance over the one asked), `distance` (the largest deviation), `raised-tolerance` (the largest raised to); a raised tolerance widens Booleans' fuzz, and features under about ten times it near the edge may be lost (decisions 94502, 94507, 94509, 96002) |
| `modeling.sew-inconsistent` | `Operations.Enclose`, `Sew`, `Openings`, a sheet's 2D fillet, chamfer and `CutSheet`: the sewing made an edge further from its own faces than the tolerance it states, and 1.1 times that deviation is past the sewing tolerance asked (or the edge is too long to measure in full, `capped` 1), so no tolerance within what was asked states it and the result is refused; or the sewn shape, its tolerances raised, isn't valid; values `distance`, `tolerance`, `gap`, `capped`, `x`, `y`, `z`; the edge and its faces its shapes (decisions 94509, 96002) |
| `modeling.enclose-not-manifold` | `Operations.Enclose`: edges on more than two faces; value `count` (decision 3317) |
| `modeling.enclose-self-intersects` | `Operations.Enclose`: two faces cross away from the edges they share, which the validity check passes (decision 3317) |
| `modeling.enclose-invalid` | `Operations.Enclose`: sewing dropped a face or made more than one shell, the solid isn't valid (the kernel's check after it), or a pair of faces couldn't be checked for crossing (decision 3317); a face the sewing left out as a duplicate of another, named first with `count` (decision 94501) |
| `modeling.enclose-no-volume` | `Operations.Enclose`: the solid encloses under a millionth of its box's volume; value `volume` (decision 3317) |
| `modeling.bridge-end-undefined` | `BridgeCurve` (and `BridgeCurve.Make`): an end has no direction or curvature to continue: the curve's speed falls to nothing there (a Bézier whose control point sits on its end), or the point is a corner or a curvature break of the curve (a wire's joint, a B-spline's knot) for the continuity asked. Values `end` (0 the start, 1 the end), `x`, `y`, `z`, and at a break `angle` (radians), `curvature-error` or `rate-error` (relative). A closed edge's seam is such a point, its curve's two ends compared. |
| `modeling.bridge-ends-coincide` | `BridgeCurve`: the two ends are the same point (within `Tolerance`), so there is nothing to bridge. Values `distance`, `x`, `y`, `z`. |
| `modeling.bridge-flip-at-end` | `BridgeCurve`: a `BridgeEnd` at an end of an open curve, asked G1 or more, is flipped. There the bridge always leaves outward, carrying on from the curve; flipped, it would run back along it (a cusp). At a G0 end Flip is passed over, as direction means nothing there. Value `end`. |
| `modeling.bridge-loops` | `BridgeCurve`: the bridge asked for would cross or touch itself, or stop and turn back (a cusp): it would meet its end conditions, but not as a curve anyone means. Lower a weight or move an end. Values `x`, `y`, `z` (where) and `t` (the bridge's parameter there, 0 to 1). |
| `modeling.bridge-not-continuous` | `BridgeCurve`: the bridge, measured after it was built, misses the continuity asked at an end (by rounding on extreme input): values `end`, `continuity` (0 to 3), `gap` (mm), `angle` (radians), `curvature-error` and `rate-error` (relative) and `tolerance` of the one that failed; a figure that isn't finite (the angle and errors where the curve has no direction at the end) is left out (decision 97301). |
| `modeling.intersection-count` | `ReferencePoints.Intersection`: found other than one crossing or touch and no stretch, with the values `crossings`, `touches` and `stretches` (decision 3229). `Intersections` gives them all. `ProjectedCurve` and `SectionCurve` (and `FromViews`): no curve (faces that don't meet), or several separate curves and no `Near` point, or two equally near it; value `branches`, each curve among the shapes after the inputs (decision 94702) |
| `modeling.intersection-tangent` | `SectionCurve`: the faces only touch, at points (values `touches`, `x`, `y`, `z`, the first), or are tangent all along the curve where they meet and the kernel's section isn't the closed form (values `angle`, radians, `x`, `y`, `z`), or lie on each other over an area (found on a grid, or the curve given running along their boundaries; values `overlap` 1, `x`, `y`, `z`), or meet so nearly tangent that the curve's place can't be measured (Newton's step onto both can't be taken; `x`, `y`, `z`) (decision 94704) |
| `modeling.projection-misses` | `ProjectedCurve` (and `SectionCurve.FromViews`): the curve, projected, meets none of the faces, or only at points; value `touches` (decision 94702) |
| `modeling.curve-approximate` | `ProjectedCurve`, `SectionCurve` (a warning): the curve is a fit to the true one, measured within its tolerance; values `deviation`, `tolerance` (decision 94703) |
| `modeling.curve-tolerance-unmet` | `SectionCurve` of two faces (a warning): asked tighter than the section reaches (its accuracy is the kernel intersector's), but within the default the curve rule would give: the curve as close as it reaches, not refused; values `deviation`, `tolerance` (asked), `default` (decision 97804) |
| `modeling.tolerance-applied` | `Fillet`, `Chamfer`, `Offset` (solids), `Hollow`, `Thicken`, `Enclose`, `Sew`, `Openings` (an info): given no tolerance, the operation applied its rule's default (`ModelingTolerances`); values `tolerance` (mm) and `term` (the `ToleranceTerm`'s number; `AppliedTolerance.From` reads both), the message naming the sizes (decision 97803). It is the tolerance asked, not a bound on the result: an offset's, hollow's or thickening's section edges may reach more, stated as their own tolerances (decision 97811); a chamfer's is its guide's (decision 97810) |
| `modeling.tolerance-large` | Any operation given no tolerance (a warning): the default its rule applied is over `ModelingTolerances.WarningThreshold` (1e-3 mm): the rules have no ceiling, so a large part's tolerance is large, and details under it may be lost. Where the operation states the deviation its result reached (patch, network, projected and section curve), only if that figure can't show it held within the threshold: a `Measured` or surer figure past it, or an `AtLeast` or `Estimate` one (the truth may be larger); the message names it. Values `tolerance`, `term`, `threshold`, and `deviation` where a figure is stated (decisions 97803, 99101) |
| `modeling.assurance-below-required` | Any operation run while `AssuranceOptions.Require` is in force (an error): the result's `ShapeAssurance.Class` is weaker than required, so it is refused rather than returned; judged on the outermost operation only, not on what it builds along the way; values `class` and `required`, the `AssuranceClass` numbers (decision 98602) |
| `modeling.assurance-understated` | `ModelShape.Verify` (a warning): a figure stated about the shape understates what the independent audit found (a face further from its boundary or curves than stated, or an edge further from a face than its tolerance, proved where `proved` is 1, else measured on every knot span); the class is `Unverified`; values `stated`, `found`, `proved`, the face among the shapes; edges are said in one warning naming every edge understated, the worst's values and `count` (decision 98603) |
| `modeling.assurance-downgraded` | `ModelShape.Verify` (a warning): edges whose distance from their faces couldn't be proved within their tolerances (a near-tangent section whose tolerance is its measured largest to the last digits, a surface the proof doesn't model, the proof's work budget spent) were measured instead, so they read `Measured`, not `Proved`, and so does the shape where they decide it; the message gives the reasons; values `edges` and `budget` (how many spent the budget) (decision 98603) |
| `modeling.assurance-invalid` | `ModelShape.Verify` (a warning): the shape isn't valid by the kernel's check (`IsValid`), so its assurance is `Unverified` whatever its figures say (decision 98603) |
| `modeling.curve-inexact` | `ProjectedCurve`, `SectionCurve`: the curve is measured further than its tolerance from the true projection or section (the fit at its most points, or the kernel's section), or the projection couldn't be traced within 40,000 points or 64 rounds of the fit sending it back; values `deviation`, `tolerance`, `x`, `y`, `z` where it is furthest (decision 94703) |
| `modeling.join-not-smooth` | `Join`: a join it was asked to make smooth can't be: both neighbours are fixed (not splines it can bend) and turn by more than `AngularTolerance`, or the spline to bend has been changed by an operation since it was made. The join's index is the value `join`, the measured turn in radians `angle`. |
| `modeling.loft-centerline-ambiguous` | `Loft`: where a loft's sections lie along its centerline can't be told: it passes square through a section's plane at two places as near the section (values `section`, `apart`), or two sections lie at one place on it, or the sections don't lie along it in their order, one way or the other (values `section`, `at`: the section's distance along the centerline, in mm, from where the loft takes it to start). |
| `modeling.loft-centerline-corner` | `Loft`: a loft's centerline turns a corner between its sections, where the planes square to it jump, its value `angle` (radians), and the point. Join its curves smoothly. |
| `modeling.loft-centerline-misses` | `Loft`: a loft's centerline doesn't pass through a section's plane anywhere (or, for a point section, has no foot for it), its value `section`. |
| `modeling.loft-centerline-too-tight` | `Loft`: a loft reaches past the center of curvature of a bend of its centerline, so it would fold back through itself there, or that it doesn't couldn't be proved, its values `ratio` (the reach over the radius, a bound where not proved), `radius` and `extent`, and the point. |
| `modeling.loft-direction-ambiguous` | `SurfaceLoft`: which way an open section of a surface loft runs can't be told (decision 3251): paired with the section before it start to start, and start to end, neither is nearer by twice the other (two segments square to each other), its values `section` (counted from 0) and `ratio` (the nearer score over the further). A seam at the end the section starts from says which. |
| `modeling.loft-direction-not-along` | `Loft`: a loft's `Along` direction lies within 1e-3 of its section's plane, or points against the loft's way there, its values `section` (counted from 0; the message counts from 1) and `cosine` (between the direction and the section's normal turned to the loft's way). |
| `modeling.loft-connectors-cross` | `Loft`: the connectors between two sections cross or meet (or one crosses the seams), so the loft would fold through itself between them; values `section` (the pair's first) and `at` (how far round the first section the crossing connector starts, as a fraction from its seam) |
| `modeling.loft-end-shortened` | `Loft`: a loft's `Curvature` end given no weight, whose default tangent length would carry its end span past the loft's own size, was built with a shorter tangent, so the bend stays near the section with the faces' curvature all the same (decision 3206). A warning, as Kerf has no lighter severity: the shape differs from the default weight's. its values `section` (from 0), `weight` (the weight used), `default-largest-of-loft` (how far the default weight strayed in that span, a share of the loft's size there) and `largest-of-loft` (how far the shortened one strays there, the same measure); the section and the faces its shapes. These are shares of the loft's size, unlike `LoftOvershoot`'s `largest`, a share of the largest section's size. To build the default shape instead, give the end a weight of 1. |
| `modeling.loft-face-sliver` | `Loft`: a warning: a face given to a loft's Tangent or Curvature end is a sliver along some of the section, lying within the section's tolerance (a millionth of its size) of it across its whole width (its edges either side of the section both within the tolerance of it, so at most twice the tolerance wide), so it is taken as part of the section (decision 3279): where a face beyond holds the same points it is passed over there, and where none does the loft continues it, and the message says which way the loft leaves the section, its values `section` and `face` (its place among those given, from 0), the section and the face its shapes. |
| `modeling.loft-face-in-section` | `Loft`: a face the loft should be tangent to carries on across its section within the section's plane, so the loft would leave the section sideways; value `section`, the faces its shapes |
| `modeling.loft-face-off-section` | `Loft`: an end section isn't on the faces it should be tangent to; values `section` and `distance` (mm), the faces its shapes. Also a pick of the end whose face doesn't hold the section where it is picked, or whose point lies off the section; values `section` and `face` |
| `modeling.loft-face-under-loft` | `Loft`: a face given to a loft's Tangent or Curvature end lies on the loft's own side of the section (the loft runs on over it) rather than across it. As a warning, its values `section` and `face` (its place among those given, from 0), the section and the face its shapes: where a face beyond the section holds the same run of it (a part of one of its edges along which the same faces lie the same ways) the face is passed over there, and the loft carries on the face beyond; where none does, the loft continues the face, over it, and the message says which way the loft leaves the section (decision 3279). As a failure a face's side can't be told along a run (its surface singular there) while other faces hold the run too: its values `section` and the run's middle (`x`, `y`, `z`), the section and the faces given its shapes. |
| `modeling.loft-faces-curvature-differ` | `Loft`: two faces a loft should be curvature-continuous to (`Curvature`) meet smoothly at a point of its section but bend differently across the section there, so no surface leaving the point can follow both, its values `section`, the point (`x`, `y`, `z`) and the two faces' normal curvatures across the section there (`curvature-before`, `curvature-after`, per mm, in the loft's direction there), the faces its shapes. |
| `modeling.loft-faces-disagree` | `Loft`: two or more faces given to a loft's Tangent or Curvature end hold the same run of its section (a part of one of its edges along which the same faces lie the same ways), lie the same way of it and say different things there: their normals differ by more than the end's tolerance (1e-7 rad), or, for a Curvature end, their bending across the section by more than its (1e-6, over the larger of the face's curvature and one over the section's size), so no surface leaving the point follows both and which the loft should carry on can't be told safely, its values `section`, the point (`x`, `y`, `z`), `face` (the face the loft would carry on there, its place among those given, from 0), and the largest `angle` (radians) and `bending` any other is off it, the section and the faces its shapes. Faces meeting at a joint across the section, or at its corner, aren't compared. Also refused (the band): a face with an edge along the section between one and two of its tolerances away, beyond it, that disagrees with the face taken, as whether it holds the section is decided by rounding. The message says how to pick the face carried on (`Picks`), and, where the end has picks, that none settled the run (decision 3279). |
| `modeling.loft-holes-ambiguous` | `Loft`: a loft's holes can't be told apart from one section to the next (decision 3249): carried across by the outer wires' own pairing, a hole's center doesn't lie nearest one hole of the next section by at least twice the next nearest, both ways, its values `section` (the first of the pair, counted from 0; the message counts from 1), `hole` (its inner wire, from 0) and `ratio` (the nearest distance over the next nearest). A connector between the two holes says which is which. |
| `modeling.loft-inexact` | `Loft`: the surface couldn't be made within its tolerance: a section's curve with no exact B-spline form, or the direction a tangent end asks, couldn't be followed closely enough; values `largest` and `tolerance` (mm, or radians for a direction) |
| `modeling.loft-monotone-stops` | `Loft`: a `NoOvershoot` loft would stop dead at a section, because every point of it is a turning point of the sections either side in every direction (the loft goes back the way it came), its value `section` (counted from 0; the message counts from 1). A `Smooth` loft may build it. |
| `modeling.loft-nose-off-axis` | `Loft`: a loft's rounded nose at a point end can't be made (decision 3253): seen along the nose's axis from the tip, the section beside it doesn't wind once round the tip (it passes beside it, or through it), so a surface arriving square to the axis would fold, its values `section` (the point's, counted from 0) and `winding`. Move the tip over the section, or free the end for a sharp tip. |
| `modeling.loft-no-such-section` | `Loft`: a connector names a section with no next one; values `section` and `sections` |
| `modeling.loft-no-such-vertex` | `Loft`: a seam or connector names a vertex its section hasn't (an edit took it away); values `section`, `vertex` and `vertices` (how many it has) |
| `modeling.loft-not-proved` | `Loft`: the surfaces couldn't be shown free of folds or crossings near a point, though none was found there, so the loft is refused, as it may be wrong; values `x`, `y` and `z`. A surface that bends very sharply (a twist close to half a turn) reaches it. Also a loft whose proofs, of its folds and crossings or its ends, spent the loft's work budget (decision 97503, in place of 95602's time limit), values `work` and `work-limit` (units), the message naming the budget and `ModelLoftOptions.WorkLimitScale`; and a `Curvature` end whose curvature couldn't be proved to bend as its faces do, within the tolerance or the loft's work budget (decision 3217); values `section`, `x`, `y`, `z`, `largest`, `tolerance`, `pieces`, and `work` and `work-limit` or `bound`. No time limit (decision 97502) |
| `modeling.loft-options-conflict` | `Loft`: a loft's options ask for what can't be built together: a ring with an end condition or with `NoOvershoot`, a `Straight` loft with an end condition, a `Curvature` end on a loft that isn't `Smooth`, has rails or ends at a point, or a tapered `Perpendicular` on an open section or a point, its message naming the two. Checked before anything is built. |
| `modeling.loft-overshoot` | `Loft`: a warning: a loft strays past its sections between two neighbors, by more than its rule allows (1e-6 of the largest section's size for `Straight` and `NoOvershoot`, 5e-2 for `Smooth`), its values `largest` (the share of the largest section's size), `span` (its first section, from 0), `x`, `y` and `z` (where), `threshold`, and for a NoOvershoot loft with a condition at an end, `largest-start-weight-without-overshoot` or `largest-end-weight-without-overshoot`, the largest weight that keeps that end's span within its sections (not given where that span bends). The figure is measured, not proved; `Overshoot` always holds it. Where neighboring sections turn to each other the loft is also compared with the region they sweep round the bend, so a bend is not counted as straying, while a loft that swings out of it is. |
| `modeling.loft-pairing-approximate` | `Loft`: a warning: within a loft's face, two consecutive sections' exact curves don't run evenly together, so the pairing strays from equal arc length (or parameter) by more than a thousandth of the face's width (by `ArcLengthThroughout`, more than 1e-5, where the curves couldn't be reparametrized), its values `largest` (the share of the face), `face` (the part of the side between two neighboring joined points, from the seam: a face of its own where the loop is split, a part of its one face round where it is joined, decision 94601) and `section` (the pair's first, from 0), and by arc length throughout `fell-back`, 1 where the loft with its curves made to run evenly was refused and the loft as made built in its place. The joined points (vertices, connectors, seams) are exact. Also, with `fell-back` 1 alone, where `Matched` joined sections' smooth joins feature to feature and that loft was refused (as folding or unproved, named in the message), so its sections are paired by arc length from their seams instead (decision 3376). |
| `modeling.loft-faces-split` | `Loft`, `SurfaceLoft`: an info: a loop without corners, smooth joins or connectors (one that would be one face round, decision 94601) is left a face between each two joined points, and why: its faces would meet at a slight angle between sections, they are rational of several spans, or joined they would stray or not make a valid result (decision 94603); its values `loop` (0 the outer, a hole's place after it, -1 every loop where the joined result failed) and `faces`. The shape is the same either way. |
| `modeling.loft-point-off-section` | `Loft`: a point given on a section doesn't lie on it; values `section` and `distance` (mm) |
| `modeling.loft-rail-against-end` | `Loft`: a loft's rail leaves (or reaches) an end section with a condition other than along the condition's direction there, beyond 1e-7 rad, its values `rail`, `section` and `angle` (radians). A spline's tangent condition at that point (W1's `SplineTangent`) makes it agree. |
| `modeling.loft-rail-at-center` | `Loft`: a loft's rail crosses a section at (or within a millionth of its size of) the section's center, about which the rail turns and scales it, so the turn is undefined, its values `rail` and `section`. |
| `modeling.loft-rail-crosses-twice` | `Loft`: a loft's rail crosses a section more than once, its values `rail`, `section` and `apart` (the distance between two of the crossings). Along a centerline, also a rail that crosses a plane square to the centerline twice, found or not proved (decision 3240): its values `rail`, `found` and the point, the centerline among its shapes. |
| `modeling.loft-rail-curvature-break` | `Loft`: a warning: a `Smooth` loft, which is curvature-continuous along its length, is only slope-continuous across some middle sections beside a rail whose crossings aren't spaced as the sections are (decision 3283), its values `rail`, `section` (the first such) and `jump` (the largest relative jump in curvature). |
| `modeling.loft-rail-fitted` | `Loft`: a warning: a loft's rail was fitted to the loft's spacing within 5e-8 mm, not followed exactly, because its crossings are spaced too unevenly against the sections' to be followed exactly, its values `rail` and `poles`. |
| `modeling.loft-rail-not-smooth` | `Loft`: a loft's rail turns a corner between its first and last crossings (a join not smooth, or not at a section of a loft made of separate spans), its values `rail` and `angle` (radians). |
| `modeling.loft-rail-off-section` | `Loft`: a loft's rail doesn't cross a section, or not where it can be found: it misses the section's curve by more than 5e-8 mm (the loft passes through both), lies in its plane there, crosses the sections out of order, or the section has no plane for it to cross (one not planar, or straight), its values `rail`, `section` and `distance` (from the section, where it misses it). |
| `modeling.loft-rail-off-tag` | `Loft`: a loft's rail crosses a section away from its tag's point there (`Tag`), the tag its id, its values `rail`, `section` and `distance`. |
| `modeling.loft-rail-parameters-differ` | `Loft`: a warning: a loft's rails reach the same place along the loft at different heights (`ParameterSpread` past 1e-7 of the loft's size), so rails of one shape shape it as rails that differ, once for the loft, its values `rail` (the first such), `spread`, `poles` (the loft's) and `lighter` (about as many as rails on one parameter would give, with the rails' own poles). Drawing the rails on one parameter (Béziers of one degree, or BSplines with the same knots, reaching the sections at the same parameters) makes it lighter; a Spline is parametrized by its points' spacing, so Splines through points at the same heights still differ where the rails' shapes do. |
| `modeling.loft-rail-strained` | `Loft`: a warning: a loft bends far more sharply beside a rail than anything it is made from there (its `Strain` past 5), a ridge the rail forces, its values `rail` and `strain`. |
| `modeling.loft-rail-unsettled` | `Loft`: a loft's rail's crossings with a section's plane couldn't be counted for certain (the rail grazes the plane), its values `rail` and `section`. |
| `modeling.loft-rails-cross` | `Loft`: two of a loft's rails cross or meet between its sections (or their crossings are out of order round a section), so the loft would fold between them, its values `rail` and `other`, and where known `section`, `x`, `y` and `z`. |
| `modeling.loft-ring-twisted` | `Loft`: a closed loft whose connectors, followed round the ring, don't bring each point of the first section back to where it started, so its faces can't close; value `miss` (the largest, as a fraction of the first section's length) |
| `modeling.loft-seam-ignored` | `Loft`: a warning: a loft's section is a point (decision 3252), and the seam given for it in `Seams` isn't the point, so it is passed over (a point has no seam to place), its value `section` (the point's, counted from 0). Give `Vertex` 0, the point itself, to say nothing. |
| `modeling.loft-section-edge-on` | `Loft`: a section lies edge on to the loft's way there, so which way round it runs can't be told; value `section` (counted from 0, points among them; the message counts from 1), the section its shape |
| `modeling.loft-section-not-square` | `Loft`: a loft's section is tilted so far from square to its centerline (`Centerline`) that the loft beside it would run back along the centerline, found or not proved (decision 3242), its values `section`, `tilt` (radians), `found` (1 where found) and the point. Tilt it less, or move its neighbor further along. |
| `modeling.loft-tag-loops-differ` | `Loft`: a loft's tag (`Tags`) names a point on a hole's loop of one section and on the outer loop, or another hole's, of the next, the tag its id, its value `section` the first of the two (from 0). |
| `modeling.loft-tags-collapse` | `Loft`: two of a loft's tags are on one vertex of a section in a way that can't close the faces between them to a point (decision 3286): on two neighboring sections, on every section, or with the tags' order reversed either side, the tags its ids, its value `section`. |
| `modeling.point-not-on-curve` | `ReferencePoints`: a point that must be on a curve isn't (`Between`'s ends): its distance is the value `distance`, and which one the value `which` (0 the first, 1 the second). |
| `modeling.point-not-on-face` | `Spline`: a point that must be on a face isn't (a spline's `TangentToFace` point): its distance is the value `distance`, the face the diagnostic's shape. |
| `modeling.point-outside-face` | `ReferencePoints`: `OnFace`'s point is on the face's surface but outside the face (beyond its boundary, or in a hole). |
| `modeling.spline-points-coincident` | `Spline`: two points of a spline in a row (or the last and first of a periodic one) are closer than `Tolerance`: the second's index is the value `point`, their distance `distance`. |
| `modeling.spline-tangent-undefined` | `Spline`: a spline's plane condition leaves its tangent undefined: the curve would run square to the plane there, so no direction in the plane is the curve's. The point's index is the value `point`. |
| `modeling.spline-tangents-conflict` | `Spline`: the tangent conditions at a point of a spline can't hold together (two directions apart, a direction out of a plane asked, a smooth join against a condition already there): the point's index is the value `point`, the angle between them in radians `angle`. |
| `modeling.sweep-corner` | `Sweep`: a sweep's path has a corner, a join where it turns, and the sweep was asked to refuse corners (the default, `Refuse`), or the corner turns the path back on itself (180°, always refused), with the values `join` (from 0) and `angle` (degrees), saying where. |
| `modeling.sweep-corner-too-tight` | `Sweep`: a sweep's section is too large to turn the corners at both ends of an edge of its path: the stretches the two corners trim from the edge's inside (the section's reach inside each turn times the tangent of half its angle) overlap, so the sweep would cross itself, with the values `edge` (from 0), `trimmed` and `length`. |
| `modeling.sweep-tilted` | `Sweep`: a warning: under `Up` the section, placed square to the path where it starts, tilts off square by more than 1° where the path's slope against the direction changes, so the sweep holds less than the section's area times the path's length (108.39 against 119.25 on a climbing spline whose end tilts 8.5°), with `degrees` and the point (review 1, S4). |
| `modeling.sweep-too-tight` | `Sweep`: a sweep's section reaches past the centre of curvature of a bend of its path, so the sweep would fold back through itself, or that it doesn't couldn't be proved, with the values `radius`, `extent` and `at` (the distance along the path), and the point (kernel decision 3384). |
| `modeling.sweep-up-along-path` | `Sweep`: a sweep's `Up` direction runs along its path somewhere, where it can't say how the section turns, with the point. |
| `modeling.tag-ambiguous` | Tags: a tag that must name one vertex, edge or face names two or more (`TaggedVertex` and its kin): they are the diagnostic's shapes, the tag its first id, and their number its `matches` value. |
| `modeling.tag-lost` | Tags: a warning from `FindRegions` and `FillOutline`: a tagged vertex or edge they were given is in none of the faces they made (a curve that encloses nothing), so its tag is on nothing of the result. The tags are its ids and the sub-shapes given its shapes. |
| `modeling.tag-not-carried` | Tags: a tag was asked of an object made from a tagged one by an operation that built new geometry (a Boolean, a fillet, an extrusion, a mirror, a scale): tags stay on the object they were put on and on its placed copies, and aren't carried through what operations build (decision 3402). The tag is the first id. |
| `modeling.tag-not-found` | Tags: a tag finds nothing of the kind asked on the object it was asked of (`Tagged`, the `Tagged` step): no sub-shape of that kind carries it, and no object it was made from did. The words say where the tag is instead (on vertices, not faces) or why it went (a curve `FindRegions` left out). The tag is the diagnostic's first id (`Ids`). |
| `modeling.box-not-finite` | `Operations.BoundingBox`: the shape's box isn't finite, so no box can be built of it: its geometry is unbounded (a face on a whole plane), or a face's box fell back to the whole space (`measurement.box-fallback`) and it couldn't be measured from a mesh either. The shape is its shape |
| `modeling.box-not-known` | `Operations.BoundingBox`: the shape's box is only an enclosure, larger than the shape by an amount not known (a face's box fell back), and it couldn't be measured from a mesh to a hundredth of the face's size either. The shape is its shape |
| `modeling.no-solution` | An object whose values, each valid on its own, fit no shape: no arc of that radius touches both targets, no triangle has those sides, a rounded rectangle's radius is too large for it, a chamfer's angle that, with the angle its faces or edges make, reaches 180°, so it never meets the other |
| `modeling.construction-failed` | An object couldn't be built from the values it was given, for a reason found while building it (two points of a polyline the same, a slot too short to have a side, a box of a shape with no extent along an axis; decision 3374). A failure of the kernel's keeps the kernel's code |
| `modeling.extent-not-reached` | An arc or line meant to end at a limit or at another curve never meets it; or an extrusion up to a target doesn't reach it, or the surface it reaches doesn't cut it |
| `modeling.hull-failed` | `ConvexPolyhedron` and `ConvexHull`: the points' hull has no volume (fewer than four distinct points, or all on a line or in a plane), a coordinate isn't finite, or the solid wasn't valid; or the edges lie along one line, so their hull bounds no face |
| `modeling.text-failed` | `Text` in a single-stroke font couldn't be outlined: its strokes' width makes faces that aren't valid. The kernel's own failures keep their codes (`font.missing-glyph`, `font.malformed`) |
| `modeling.dxf-not-planar` | `ExportDxf`, a warning: edges off the XY plane were projected onto it |
| `modeling.dxf-text-as-outlines` | `ExportDxf`, a warning: notes to be written as text were written as outlines, as an R12 file's text is ASCII and theirs isn't |
| `modeling.nothing-exported` | `ExportStep`, `ExportBrep`, `ExportStl`, `ExportGltf`, `ExportThreeMf` and their async forms, given an empty shape: there is nothing to write |
| `kerf.invalid-argument` | Not given by the modeling layer since unit ERR: an argument the kernel refuses is the caller's argument exception, thrown as it is (unit 10M1 made it this failure) |

An argument the kernel refuses is the caller's broken precondition, an `ArgumentException` (or
`ArgumentOutOfRangeException`, `ArgumentNullException`), thrown through the modeling layer as it is, by a constructor
and its `Make` alike (decision 3034); `Diagnostic.Whose` says `Whose.Caller` of it (decision 3368), as of an argument
exception the modeling layer or Kerf.Sketching throws itself (`new Polyline(onePoint)`: "A polyline needs at least two
points."). Every argument exception Kerf throws is one of its own types, .NET's type of that name underneath with the
same message, so a caller catching .NET's type still catches it; KERF0004 makes a source of the kernel or of a layer that
throws .NET's own an error. The layer tells the kernel's from its own by the assembly that defines the exception's
type, so the layer's own argument exception met while an object builds is still its failure. It once went by the
assembly of the frame that threw, which the JIT's inlining changes once a call is hot (decision 2028). An index past the
end of one of the kernel's own collections is the kernel's argument exception too, but a fault in Kerf, which
`Whose` says is `Whose.Bug` (decision 3369), as is a check of data only Kerf makes, and a layer's broken internal
invariant (decision 3375).

`Caller` is an argument Kerf refused: the caller's input. It is usually a precondition the caller could check without
the geometry; sometimes one only the geometry decides, from a constructor or plain method that can't return a failed
result (three collinear points for an arc, a point off the curve given to `ParameterAtPoint`; decisions 3034 and 3374
list them). An operation returning a `Result` gives what the geometry decides as a failed result, never an exception
(`Operations.BoundingBox` of a straight edge is `modeling.construction-failed`).

**`Diagnostic.Whose`, in full** (decisions 3035, 3367 to 3370 and 3375), the one way to ask, trim-safe and the same ahead of
time:

| Exception | `Whose` |
|---|---|
| `ModelingException` (a refusal thrown where a result can't be returned), unless its error is `kerf.engine-fault` | `Refusal` |
| `ModelingException` whose error is `kerf.engine-fault` | `Bug` |
| Reading a failed `Result<T>.Value`: an `InvalidOperationException` carrying the result's diagnostics (`ResultFailureException`) | as its error says: `Refusal`, or `Bug` for `kerf.engine-fault`; a caller's own failed result too |
| Reading a default `Result<T>`'s `Value` (`kerf.uninitialized-result`) | `NotKerfs` |
| The kernel's expected failures, which no public member lets out, should one ever: `measurement.accuracy-unconfirmed`, `geometry.conversion-inexact`, `measurement.classification-unknown`, `measurement.length-past-end` | `Refusal` |
| Kerf's argument exception: an argument the caller gave that Kerf refused, usually a precondition it could check (`new Box(-1, 1, 1)`, `new Color(2, 0, 0)`, `new Direction3D(0, 0, 0)`), sometimes one the geometry decides (decision 3374) | `Caller` |
| An index past the end of one of the kernel's own collections, a check of data only Kerf makes, and any exception Kerf marked as its fault | `Bug` |
| A layer's broken internal invariant (an `InvalidOperationException` of the layer's own type) | `Bug` |
| One of the kernel's internal failures a public member let out | `Bug` |
| Anything else: the caller's own code, a callback's, cancellation, .NET's own exception from inside Kerf, a box asked where it isn't known | `NotKerfs` |
| A `TargetInvocationException` or an `AggregateException` of one | as what it wraps |
| An `AggregateException` of several | `Bug` if any is, else `NotKerfs` if any is, else `Caller` if any is, else `Refusal` |

The operations that say what they were doing: the primitives (box, cone, cylinder, sphere, torus, wedge), lofts,
extrusions (plain, with rotation, tapered, until), revolutions, sweeps (single and multi-section), thickening,
triangulation and every Boolean (cut, fuse, intersect, section, split). The importers return the exchange's own
diagnostics (`exchange.failed`, `exchange.malformed`, `exchange.external-references-not-read`…); STEP's error says "Could not
import … : it isn't readable STEP data", then the exchange's message (unit 10M3; it was an `ArgumentException`).

## Fonts and text (unit 13D)

| Code | Meaning |
|---|---|
| `font.malformed` | Data that isn't a font, or a font damaged past reading (`FontDiagnostics.Malformed`) |
| `font.limit-exceeded` | A font past a `FontReadLimits` limit (`FontDiagnostics.LimitExceeded`) |
| `font.unsupported` | A font in a form the reader doesn't read: WOFF, CFF2, Type 1, bitmaps only (`FontDiagnostics.Unsupported`) |
| `font.substituted` | A warning: a font was replaced by another, and the message says which (`FontDiagnostics.Substituted`) |
| `font.missing-glyph` | A character the font has no glyph for (`FontDiagnostics.MissingGlyph`) |
| `font.text-empty` | Text with nothing to draw (`FontDiagnostics.TextEmpty`) |
