namespace Kerf.Modeling;

/// <summary>
/// The modelling layer's own diagnostic codes, for the failures a caller should expect that the layer itself detects
/// (a fillet whose result is invalid, a draft a face can't take). The kernel's failures keep the kernel's codes
/// (<c>boolean.self-interfering-shape</c>, <c>fillet.walking-failed</c>), with the operation said in the message.
/// </summary>
/// <remarks>
/// A failed operation (<see cref="Operations.Fillet(IShape, IEnumerable{Edge}, double)"/>, <see cref="Part.Subtract"/>,
/// <see cref="Importers.ImportStep(Stream, ImportOptions?, CancellationToken)"/>…) returns a failed
/// <see cref="Result{T}"/> carrying these diagnostics; a shorthand that can't return a result (an operator, a constructor, a
/// property) throws them as a <see cref="ModelingException"/>. Misuse (a null argument, an index out of range)
/// throws .NET's argument exceptions.
/// </remarks>
public static class ModelingDiagnostics
{
    /// <summary>
    /// A 3D or 2D fillet couldn't be built, or was invalid: <c>modeling.fillet-failed</c>. For a 3D fillet that failed, its
    /// shapes are the edges at fault the kernel named: those of the contours its errors after it name (tangent edges not
    /// selected among them). Where the kernel names none, they are empty, which means not known which, not that no edge is
    /// at fault.
    /// </summary>
    public static DiagnosticCode FilletFailed { get; } = new("modeling.fillet-failed");

    /// <summary>
    /// In a 2D fillet's failure, the notice that a kernel step after the radius asked (a larger radius tried) met a fault:
    /// <c>modeling.fillet-interrupted</c>, saying what was being tried and where; the fault's own <c>kerf.engine-fault</c>
    /// entries follow it (kernel decision 2884, round 10).
    /// </summary>
    public static DiagnosticCode FilletInterrupted { get; } = new("modeling.fillet-interrupted");

    /// <summary>A chamfer couldn't be built, or was invalid: <c>modeling.chamfer-failed</c>.</summary>
    public static DiagnosticCode ChamferFailed { get; } = new("modeling.chamfer-failed");

    /// <summary>A warning from a sweep, such as which frame it fell back on: <c>modeling.sweep-frame-changed</c>.</summary>
    public static DiagnosticCode SweepFrameChanged { get; } = new("modeling.sweep-frame-changed");

    /// <summary>
    /// A shape's box isn't finite, so no box can be built of it (<c>Operations.BoundingBox</c>): a face's box fell back to
    /// the whole space where no finite bound could be proved, which <c>Bounds()</c> warns of with the kernel's
    /// <c>measurement.box-fallback</c> (kernel decision 2977), and it couldn't be measured from a mesh either (kernel
    /// decision 2798). The shape is the diagnostic's: <c>modeling.box-not-finite</c>.
    /// </summary>
    public static DiagnosticCode BoxNotFinite { get; } = new("modeling.box-not-finite");

    /// <summary>
    /// A shape's box is only an enclosure, larger than the shape by an amount not known, so no box can be built of it
    /// (<c>Operations.BoundingBox</c>): a face's box fell back to a coarser enclosure (kernel decision 2977), and it couldn't
    /// be measured from a mesh either (kernel decision 2798): the mesh failed, missed its deflection, or couldn't be kept to a
    /// hundredth of the face's size (its edges' tolerances raise the deflection the mesher keeps it to), as a box looser than
    /// that is no usable size. The shape is the diagnostic's: <c>modeling.box-not-known</c>.
    /// </summary>
    public static DiagnosticCode BoxNotKnown { get; } = new("modeling.box-not-known");

    /// <summary>An offset couldn't be built: <c>modeling.offset-failed</c>.</summary>
    public static DiagnosticCode OffsetFailed { get; } = new("modeling.offset-failed");

    /// <summary>A surface couldn't be thickened into a solid: <c>modeling.thicken-failed</c>.</summary>
    public static DiagnosticCode ThickenFailed { get; } = new("modeling.thicken-failed");

    /// <summary>A loft was invalid and couldn't be recovered: <c>modeling.loft-failed</c>.</summary>
    public static DiagnosticCode LoftFailed { get; } = new("modeling.loft-failed");

    /// <summary>
    /// A controlled loft's connectors between two sections cross or meet (or one crosses the seams), so the loft would fold
    /// through itself between them: <c>modeling.loft-connectors-cross</c>, its values <c>section</c> (the pair's first) and
    /// <c>at</c> (how far round the first section, as a fraction from its seam, the crossing connector starts).
    /// </summary>
    public static DiagnosticCode LoftConnectorsCross { get; } = new("modeling.loft-connectors-cross");

    /// <summary>
    /// A controlled loft's seam or connector names a vertex its section hasn't (an edit took it away):
    /// <c>modeling.loft-no-such-vertex</c>, its values <c>section</c>, <c>vertex</c> and <c>vertices</c> (how many it has).
    /// </summary>
    public static DiagnosticCode LoftNoSuchVertex { get; } = new("modeling.loft-no-such-vertex");

    /// <summary>
    /// A controlled loft's connector names a section with no next one: <c>modeling.loft-no-such-section</c>, its values
    /// <c>section</c> and <c>sections</c>.
    /// </summary>
    public static DiagnosticCode LoftNoSuchSection { get; } = new("modeling.loft-no-such-section");

    /// <summary>
    /// A point given on a controlled loft's section doesn't lie on it: <c>modeling.loft-point-off-section</c>, its values
    /// <c>section</c> and <c>distance</c> (mm).
    /// </summary>
    public static DiagnosticCode LoftPointOffSection { get; } = new("modeling.loft-point-off-section");

    /// <summary>
    /// A closed controlled loft whose connectors, followed round the ring, don't bring each point of the first section back
    /// to where it started, so its faces can't close: <c>modeling.loft-ring-twisted</c>, its value <c>miss</c> (the largest,
    /// as a fraction of the first section's length).
    /// </summary>
    public static DiagnosticCode LoftRingTwisted { get; } = new("modeling.loft-ring-twisted");

    /// <summary>
    /// A controlled loft's section lies edge on to the loft's way there, so which way round it runs can't be told:
    /// <c>modeling.loft-section-edge-on</c>, its value <c>section</c>, the section its shape.
    /// </summary>
    public static DiagnosticCode LoftSectionEdgeOn { get; } = new("modeling.loft-section-edge-on");

    /// <summary>
    /// A controlled loft's end section isn't on the faces it should be tangent to: <c>modeling.loft-face-off-section</c>,
    /// its values <c>section</c> and <c>distance</c> (mm), the faces its shapes.
    /// </summary>
    public static DiagnosticCode LoftFaceOffSection { get; } = new("modeling.loft-face-off-section");

    /// <summary>
    /// A face a controlled loft should be tangent to carries on across its section within the section's plane (or along
    /// the section), so the loft would leave the section sideways: <c>modeling.loft-face-in-section</c>, its value
    /// <c>section</c>, the faces its shapes.
    /// </summary>
    public static DiagnosticCode LoftFaceInSection { get; } = new("modeling.loft-face-in-section");

    /// <summary>
    /// A controlled loft's surface couldn't be made within its tolerance: a section's curve that has no exact B-spline
    /// form, or the direction a tangent end asks, couldn't be followed closely enough: <c>modeling.loft-inexact</c>, its
    /// values <c>largest</c> and <c>tolerance</c> (mm, or radians for a direction).
    /// </summary>
    public static DiagnosticCode LoftInexact { get; } = new("modeling.loft-inexact");

    /// <summary>
    /// A warning: within a controlled loft's face, two consecutive sections' exact curves don't run evenly together, so the
    /// pairing strays from equal arc length (or parameter) by more than a thousandth of the face's width (by
    /// <see cref="LoftPairing.ArcLengthThroughout"/>, more than 1e-5, where the curves couldn't be reparametrized):
    /// <c>modeling.loft-pairing-approximate</c>, its values <c>largest</c> (the share of the face), <c>face</c> and
    /// <c>section</c> (the pair's first, from 0), and by arc length throughout <c>fell-back</c>, 1 where the loft with its
    /// curves made to run evenly was refused and the loft as made built in its place. The joined points (vertices,
    /// connectors, seams) are exact.
    /// </summary>
    public static DiagnosticCode LoftPairingApproximate { get; } = new("modeling.loft-pairing-approximate");

    /// <summary>
    /// A controlled loft whose surfaces couldn't be shown free of folds or crossings near a point, though none was found
    /// there: it is refused, as it may be wrong, with <c>modeling.loft-not-proved</c>, its values <c>x</c>, <c>y</c> and
    /// <c>z</c>. A surface that bends very sharply (a twist close to half a turn) reaches it.
    /// </summary>
    public static DiagnosticCode LoftNotProved { get; } = new("modeling.loft-not-proved");

    /// <summary>
    /// A draft couldn't be added to a face, a face isn't of a kind a draft takes (a plane, cylinder or cone), or the drafted
    /// solid failed; the faces are the diagnostic's shapes: <c>modeling.draft-failed</c>.
    /// </summary>
    public static DiagnosticCode DraftFailed { get; } = new("modeling.draft-failed");

    /// <summary>A spline couldn't be interpolated or approximated through the points: <c>modeling.spline-failed</c>.</summary>
    public static DiagnosticCode SplineFailed { get; } = new("modeling.spline-failed");

    /// <summary>
    /// A convex polyhedron couldn't be made: the points' hull has no volume (fewer than four distinct points, or all on
    /// one line or in one plane), a coordinate isn't finite, or the solid wasn't valid; or <c>ConvexHull</c>'s edges lie
    /// along one line, so their hull bounds no face: <c>modeling.hull-failed</c>.
    /// </summary>
    public static DiagnosticCode HullFailed { get; } = new("modeling.hull-failed");

    /// <summary>
    /// A single-stroke font's text couldn't be outlined: its strokes' width makes faces that aren't valid:
    /// <c>modeling.text-failed</c>. The kernel's own failures keep their codes (<c>font.missing-glyph</c>, <c>font.malformed</c>).
    /// </summary>
    public static DiagnosticCode TextFailed { get; } = new("modeling.text-failed");

    /// <summary>
    /// No shape fits the values an object was given, each valid on its own: no arc of that radius touches both targets, no
    /// triangle has those sides, a rounded rectangle's radius is too large for it, a chamfer's angle that with the angle its
    /// faces or edges make reaches 180° so it never meets the other: <c>modeling.no-solution</c>.
    /// </summary>
    public static DiagnosticCode NoSolution { get; } = new("modeling.no-solution");

    /// <summary>
    /// Curves given to <see cref="Operations.FillOutline{T}(IEnumerable{T})"/> aren't part of the one closed loop it makes a
    /// face of (a line across it, a tail, a second closed curve), where build123d drops them silently; the edges left out
    /// are the diagnostic's shapes: <c>modeling.curves-left-out</c>.
    /// </summary>
    public static DiagnosticCode CurvesLeftOut { get; } = new("modeling.curves-left-out");

    /// <summary>
    /// The closed loop given to <see cref="Operations.FillOutline{T}(IEnumerable{T})"/> touches itself (two lobes meeting at a
    /// corner, a notch reaching the far side), so it bounds no single face; <c>FindRegions</c> gives a face for each region.
    /// The loop's edges are the diagnostic's shapes: <c>modeling.loop-touches-itself</c>.
    /// </summary>
    public static DiagnosticCode LoopTouchesItself { get; } = new("modeling.loop-touches-itself");

    /// <summary>
    /// The curves given to <see cref="Operations.FillOutline{T}(IEnumerable{T})"/> don't close into a loop, so they bound no
    /// face; the message gives the open loop's ends, and the curves given are the diagnostic's shapes:
    /// <c>modeling.loop-not-closed</c>.
    /// </summary>
    public static DiagnosticCode LoopNotClosed { get; } = new("modeling.loop-not-closed");

    /// <summary>
    /// An arc or line meant to end at a limit, or at another curve, never meets it; or an extrusion up to a target doesn't
    /// reach it, or the surface it reaches doesn't cut it: <c>modeling.extent-not-reached</c>.
    /// </summary>
    public static DiagnosticCode ExtentNotReached { get; } = new("modeling.extent-not-reached");

    /// <summary>
    /// An object couldn't be built from the values it was given, for a reason found while building it (two points of a
    /// polyline the same, a slot too short to have a side): <c>modeling.construction-failed</c>. A failure of the kernel's keeps
    /// the kernel's code.
    /// </summary>
    public static DiagnosticCode ConstructionFailed { get; } = new("modeling.construction-failed");

    /// <summary>
    /// A hole couldn't be cut into a part as asked (<see cref="Operations.CutHole"/>, <see cref="Operations.CutCounterBoreHole"/>,
    /// <see cref="Operations.CutCounterSinkHole"/>): a size that isn't a positive number, a counterbore or countersink no
    /// wider than its hole, a blind hole no deeper than its counterbore or countersink; a hole that starts inside the part,
    /// or in the air off it (saying how far), a Z pointing into the part or lying along the face, a hole that would remove
    /// nothing, a counterbore's floor or countersink's ring that lands on no material (saying how thick the material at the
    /// start is), or holes that would remove all of the part. The message says which hole and what to change:
    /// <c>modeling.hole-failed</c>.
    /// </summary>
    public static DiagnosticCode HoleFailed { get; } = new("modeling.hole-failed");

    /// <summary>
    /// A warning from <see cref="Operations.CutHole"/>, <see cref="Operations.CutCounterBoreHole"/> or
    /// <see cref="Operations.CutCounterSinkHole"/>: the holes took away a whole solid of the part (a pin a through hole
    /// passes over) or split one in two or more (a hole wider than a tab). The part is returned as cut, and the message
    /// says how many solids it had and has: <c>modeling.hole-changed-solids</c>.
    /// </summary>
    public static DiagnosticCode HoleChangedSolids { get; } = new("modeling.hole-changed-solids");

    /// <summary>
    /// An operation that makes something of faces (<c>Extrude</c>,
    /// <c>Revolve</c>, <c>Sweep</c>, <c>Thicken</c>, a section of <c>Loft</c>), or a 2D fillet or chamfer, was given
    /// something with none: a sketch of points, a curve. The vertices, edges and wires it was given are the diagnostic's
    /// shapes: <c>modeling.no-faces</c>. Nothing at all (an empty sketch) still gives nothing.
    /// </summary>
    public static DiagnosticCode NoFaces { get; } = new("modeling.no-faces");

    /// <summary>
    /// A fillet or chamfer was given a shape that mixes dimensions (a sketch's faces with loose vertices beside them), and
    /// works on one; the shapes of the lower dimensions are the diagnostic's: <c>modeling.mixed-dimensions</c>.
    /// </summary>
    public static DiagnosticCode MixedDimensions { get; } = new("modeling.mixed-dimensions");

    /// <summary>
    /// Edges, faces or vertices given to an operation on a shape (to fillet, chamfer or draft, a chamfer's reference face, an
    /// offset's or a hollow solid's openings, the edges <c>FindMaximumFilletRadius</c> or <c>FindMaximumChamferDistance</c> measures, a 2D or 1D fillet's
    /// or chamfer's vertices) aren't the shape's own: taken from another shape, or from another copy of it, as a selection
    /// made before the part was rebuilt or moved is. They are the diagnostic's shapes: <c>modeling.foreign-selection</c>.
    /// </summary>
    public static DiagnosticCode ForeignSelection { get; } = new("modeling.foreign-selection");

    /// <summary>
    /// A warning: a result was kept as it was made, not cleaned (its faces and edges unified), because cleaning failed, or
    /// would have made it invalid or changed its volume: <c>modeling.not-cleaned</c>. A shape that couldn't be cleaned is
    /// the diagnostic's.
    /// </summary>
    public static DiagnosticCode NotCleaned { get; } = new("modeling.not-cleaned");

    /// <summary>
    /// A step of a <see cref="Selector"/> can't be applied to the shapes it was given: a group by radius over straight edges,
    /// say, as when the model a selector was kept for has changed. <see cref="Selector.Apply"/> returns it as a failure, whose
    /// error carries the step's index, from 0 (a whole number), as its
    /// <see cref="DiagnosticValue.Step"/> value, and the shapes the step couldn't measure each alone: none where it fails only
    /// on them together, which is then not known which: <c>modeling.selector-not-applicable</c>.
    /// </summary>
    public static DiagnosticCode SelectorNotApplicable { get; } = new("modeling.selector-not-applicable");

    /// <summary>
    /// Shapes were sorted or grouped by a measure one of them hasn't (<see cref="ShapeKey"/>): a straight edge by its radius, a
    /// planar face by a length it has none of; the shape is the diagnostic's: <c>modeling.not-measurable</c>. A selector's step
    /// that meets it fails with <see cref="SelectorNotApplicable"/>.
    /// </summary>
    public static DiagnosticCode NotMeasurable { get; } = new("modeling.not-measurable");

    /// <summary>
    /// Curves that must lie in one plane to make a face (<see cref="Operations.FillOutline{T}(IEnumerable{T})"/>, <c>Face.Make</c>
    /// with no surface) don't; the curves are the diagnostic's shapes: <c>modeling.not-planar</c>. Also a solid loft's
    /// first or last section that doesn't lie in one plane, so its end can't be capped, the section its shape.
    /// </summary>
    public static DiagnosticCode NotPlanar { get; } = new("modeling.not-planar");

    /// <summary>
    /// A face couldn't be made from wires that are closed and planar (or on the surface given): they bound more than one face,
    /// or don't lie on the surface, or the kernel refused them: <c>modeling.face-failed</c>, the kernel's error after it.
    /// </summary>
    public static DiagnosticCode FaceFailed { get; } = new("modeling.face-failed");

    /// <summary>
    /// Faces couldn't be sewn into a sheet (decision 3045): a face that is neither planar nor cylindrical (or a cylinder of
    /// no radius), faces that don't sew into one connected shell, or a shell that isn't valid or has an edge shared by more
    /// than two faces: <c>modeling.sheet-failed</c>, carrying the faces or the shell.
    /// </summary>
    public static DiagnosticCode SheetFailed { get; } = new("modeling.sheet-failed");

    /// <summary>An extrusion up to a target made nothing, or something that isn't a face or shell where it met the target:
    /// <c>modeling.extrude-failed</c>.</summary>
    public static DiagnosticCode ExtrudeFailed { get; } = new("modeling.extrude-failed");

    /// <summary>
    /// Edges that must join end to end into one wire don't: a sweep's path (every form of <c>Sweep</c>), a curve's offset.
    /// The edges are the diagnostic's shapes, the kernel's <c>construction.wire-not-connected</c> after it:
    /// <c>modeling.path-not-joined</c>.
    /// </summary>
    public static DiagnosticCode PathNotJoined { get; } = new("modeling.path-not-joined");

    /// <summary>
    /// A face or shell given to <c>Split</c> doesn't divide a solid: a warning where the solid lies wholly on one side of a
    /// planar splitter's plane (it is kept whole, or left out, by that side), a failure where that plane passes through it or
    /// the splitter is curved (no side of it to keep), or where it divides a solid but every piece lies on one side of it (a
    /// closed splitter, a sphere's face, has no top or bottom). The solid and the splitter are the diagnostic's shapes:
    /// <c>modeling.not-split</c>.
    /// </summary>
    public static DiagnosticCode NotSplit { get; } = new("modeling.not-split");

    /// <summary>
    /// <c>Project</c> made nothing of what it was given: in algebra mode only faces project to something, so solids, shells,
    /// edges and wires alone give nothing; what was given is the diagnostic's shapes: <c>modeling.nothing-projected</c>.
    /// </summary>
    public static DiagnosticCode NothingProjected { get; } = new("modeling.nothing-projected");

    /// <summary>A warning from <see cref="ExportDxf"/>: edges off the XY plane were projected onto it:
    /// <c>modeling.dxf-not-planar</c>.</summary>
    public static DiagnosticCode DxfNotPlanar { get; } = new("modeling.dxf-not-planar");

    /// <summary>A warning from <see cref="ExportDxf"/>: notes to be written as text were written as outlines, as an R12
    /// file's text is ASCII and theirs isn't: <c>modeling.dxf-text-as-outlines</c>.</summary>
    public static DiagnosticCode DxfTextAsOutlines { get; } = new("modeling.dxf-text-as-outlines");

    /// <summary><see cref="Operations.FindRegions{T}(IEnumerable{T}, Frame3D?)"/> was given curves that don't lie in one plane,
    /// or not in the plane it was given; the message names them: <c>modeling.regions-not-planar</c>.</summary>
    public static DiagnosticCode RegionsNotPlanar { get; } = new("modeling.regions-not-planar");

    /// <summary><see cref="Operations.FindRegions{T}(IEnumerable{T}, Frame3D?)"/>'s curves enclose no region:
    /// <c>modeling.no-regions</c>.</summary>
    public static DiagnosticCode NoRegions { get; } = new("modeling.no-regions");

    /// <summary>A warning from <see cref="Operations.FindRegions{T}(IEnumerable{T}, Frame3D?)"/>: curves that bound no region
    /// (tails, stray lines) were left out; they are the diagnostic's shapes, and the message gives their ends:
    /// <c>modeling.curves-enclose-nothing</c>.</summary>
    public static DiagnosticCode CurvesEncloseNothing { get; } = new("modeling.curves-enclose-nothing");

    /// <summary>
    /// <see cref="Select.New"/> or <see cref="Select.Last"/> asked of an object with no record of the operation that made it
    /// (its <see cref="ModelShape.History"/> is null), or what a step made asked of or about one
    /// (<see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/>): what the operation made is unknown, so it fails
    /// rather than answer "none": <c>modeling.no-history</c>.
    /// </summary>
    public static DiagnosticCode NoHistory { get; } = new("modeling.no-history");

    /// <summary>
    /// What a step made can't be told of an object (<see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/>,
    /// <see cref="ModelShape.Trace{T}(T, ModelShape)"/>): on the way from the step to it, an operation took in a shape with
    /// no record of how it was made, so the sub-shapes that came from it might be the step's. The failure carries them:
    /// <c>modeling.made-by-unknown</c>.
    /// </summary>
    public static DiagnosticCode MadeByUnknown { get; } = new("modeling.made-by-unknown");

    /// <summary>
    /// What was derived from some sub-shapes, or what one was derived from, can't be told
    /// (<see cref="ModelShape.FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>,
    /// <see cref="ModelShape.ParentsOf{T}(T, ModelShape, DerivationKind?)"/>): an operation on the way didn't say what it made
    /// some sub-shapes from (a fillet's new vertices, an edge between two of its new faces), or was given a shape with no record, so they might be derived
    /// from what was asked about. Nothing is guessed from the geometry. The failure carries them:
    /// <c>modeling.derivation-unrecorded</c>.
    /// </summary>
    public static DiagnosticCode DerivationUnrecorded { get; } = new("modeling.derivation-unrecorded");

    /// <summary>
    /// What was derived from a sub-shape, or what one was derived from, isn't proved: a sub-shape of the source asked about
    /// might be the one a step made something from but the history doesn't say it is (a piece of a sub-shape split after
    /// the step used the whole, the same object given twice, or one of two copies of it)
    /// (<see cref="ModelShape.FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>,
    /// <see cref="ModelShape.ParentsOf{T}(T, ModelShape, DerivationKind?)"/>). Never one of them chosen. The failure carries
    /// them: <c>modeling.derivation-ambiguous</c>.
    /// </summary>
    public static DiagnosticCode DerivationAmbiguous { get; } = new("modeling.derivation-ambiguous");

    /// <summary>
    /// What a step made was asked of an object not known to have been made through it: <c>modeling.not-in-history</c>.
    /// </summary>
    public static DiagnosticCode NotInHistory { get; } = new("modeling.not-in-history");

    /// <summary>
    /// A warning from <see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/> and its kin: sub-shapes partly made
    /// by the step asked about and partly by another (a face of a boss flush with a plate's side, merged with the plate's)
    /// were left out, as <see cref="MadeByIncluding.Shared"/> wasn't asked for. It carries them: <c>modeling.made-by-shared</c>.
    /// </summary>
    public static DiagnosticCode MadeByShared { get; } = new("modeling.made-by-shared");

    /// <summary>
    /// A tapered extrusion can't be built as asked: its profile's outline, moved in (or out) by the taper along the length,
    /// changes shape before the far end (a side shrinks away, a gap or slot closes, the outline splits or closes up), and past
    /// that point the sides carried straight on would cross each other, a solid that isn't the taper: <c>modeling.taper-changes-shape</c>.
    /// The error's <see cref="DiagnosticValue.Bound"/> is how far along the extrusion the outline first changes (in the model's
    /// units), so a taper shorter than that may be built; at the bound itself, and past it, it fails. Its shape is the profile. Kerf doesn't
    /// build the roof such an outline makes.
    /// </summary>
    public static DiagnosticCode TaperChangesShape { get; } = new("modeling.taper-changes-shape");

    /// <summary>
    /// A tapered extrusion can't be built as asked: at a sharp corner its profile's outline widens, so each side must be
    /// carried on past its end to meet the other (a line along itself, an arc round its circle, a free-form curve round its
    /// end's circle of curvature), and the two curve away from each other so that, moved as far as the taper needs, they no
    /// longer meet: the taper's sharp corner isn't defined there: <c>modeling.taper-corner-gap</c>. The message names the
    /// corner (its point on the profile) and the face; the error's <see cref="DiagnosticValue.Bound"/> is how far along the
    /// extrusion they part, so a taper shorter than that may be built. Kerf doesn't round the corner instead unless asked:
    /// with <see cref="TaperCorners.Rounded"/> (<see cref="ModelExtrudeOptions.TaperCorners"/>) such a corner is
    /// rounded about its vertex, the true offset, and this isn't said.
    /// </summary>
    public static DiagnosticCode TaperCornerGap { get; } = new("modeling.taper-corner-gap");

    /// <summary>
    /// A tapered extrusion can't be built because the kernel couldn't offset the profile's outline in its plane by as much
    /// as the taper needs (as for some of a font's letters, whose sides are B-splines): <c>modeling.taper-not-offset</c>. Kerf
    /// tapers a profile by offsetting its outline, so a straight extrusion needs none. The kernel's own diagnostics follow.
    /// With <see cref="TaperCorners.Rounded"/> it also says a taper with rounded corners can't be built: a rounded wire whose
    /// sides can't be ruled exactly (a rounded taper is never lofted), or one whose corner would be rounded at the far end by an
    /// arc too small to be an edge while kept sharp it would lie further from the true offset than a tenth of the edges'
    /// tolerance; its words say which, and that with sharp corners it may be built.
    /// </summary>
    public static DiagnosticCode TaperNotOffset { get; } = new("modeling.taper-not-offset");

    /// <summary>
    /// A tapered extrusion couldn't be confirmed as the taper: <c>modeling.taper-inexact</c>. Kerf measures a lofted taper
    /// (free-form sides, or lines and arcs whose draft failed) on its sides against the taper's (decision 2934), and
    /// refuses it where they stray further than <see cref="ModelExtrudeOptions.MaxTaperDeviation"/>, where its volume
    /// is more than 0.1% from the taper's, where they couldn't be measured (the kernel couldn't offset the outline where
    /// they're measured), or where its volume is further off than the distances measured allow. The message gives the
    /// volumes, and the largest distance in millimetres and against the tolerance, and the error carries the volumes as its
    /// values <c>volume</c> and <c>expected</c>. The solid is the error's shape and the failure's invalid value, to look at,
    /// not to build on (decision 1742): for a profile with holes, the whole solid tried (the outer outline's loft cut by its
    /// holes'), its message naming the loft refused. Where <c>volume</c> and <c>expected</c> are that loft's own rather
    /// than the whole solid's (a hole reaching through the outer wall, or the whole solid not made, when the loft is
    /// carried alone), the error carries <c>wire</c> too, the loft's wire (0 the outer outline, then the holes), and the
    /// message says so; why the whole couldn't be made follows, with its own code (decision 2935). From
    /// <see cref="Operations.Extrude(IShape, double, ModelExtrudeOptions?)"/>, it carries <c>face</c> too: the 0-based
    /// index of the face it concerns among those extruded, in the order given (decision 2933), so a caller extruding several
    /// faces knows whose it is without extruding each alone.
    /// </summary>
    public static DiagnosticCode TaperInexact { get; } = new("modeling.taper-inexact");

    /// <summary>
    /// A warning: a tapered extrusion was built, but its sides stray from the taper's by more than Kerf.Modeling's
    /// tolerance, within <see cref="ModelExtrudeOptions.MaxTaperDeviation"/>: <c>modeling.taper-approximate</c>
    /// (decision 2934, for the owner to confirm). Kerf lofts a profile with free-form sides (and lines and arcs whose draft
    /// failed) to its outline offset at the far end, and measures the loft's sides against the taper's; how far a maker
    /// accepts within the limit is theirs to decide, so the solid is built and this says how far. Its values:
    /// <c>largest</c>, the largest distance found, in millimetres; <c>mean</c>, that loft's mean; <c>tolerance</c>, the
    /// tolerance it's judged by; <c>limit</c>, the limit it was built within; <c>volume-error</c>, that loft's volume's
    /// relative error against its taper's; <c>wire</c>, the wire whose loft strays furthest (0 the outer outline, then the
    /// holes); and, from <see cref="Operations.Extrude(IShape, double, ModelExtrudeOptions?)"/>, <c>face</c>, the
    /// 0-based index of the face it concerns among those extruded, in the order given (decision 2933), within which
    /// <c>wire</c> names the loop. The words give the figures too.
    /// </summary>
    public static DiagnosticCode TaperApproximate { get; } = new("modeling.taper-approximate");

    /// <summary>An export that wrote nothing: <c>modeling.nothing-exported</c>.</summary>
    public static DiagnosticCode NothingExported { get; } = new("modeling.nothing-exported");

    /// <summary>
    /// A tag finds nothing of the kind asked on the object it was asked of (<see cref="ModelShape.Tagged(string)"/>, the
    /// <see cref="Selector.Tagged"/> step): no sub-shape of that kind carries it, and no object it was made from did. The
    /// words say where the tag is instead (on vertices, not faces) or why it went (a curve <c>FindRegions</c> left out). The
    /// tag is the diagnostic's first id (<see cref="Diagnostic.Ids"/>): <c>modeling.tag-not-found</c>.
    /// </summary>
    public static DiagnosticCode TagNotFound { get; } = new("modeling.tag-not-found");

    /// <summary>
    /// A tag was asked of an object made from a tagged one by an operation that built new geometry (a Boolean, a fillet, an
    /// extrusion, a mirror, a scale): tags stay on the object they were put on and on its placed copies, and aren't carried
    /// through what operations build (decision 83003). The tag is the first id: <c>modeling.tag-not-carried</c>.
    /// </summary>
    public static DiagnosticCode TagNotCarried { get; } = new("modeling.tag-not-carried");

    /// <summary>
    /// A tag that must name one vertex, edge or face names two or more (<see cref="ModelShape.TaggedVertex(string)"/> and its
    /// kin): they are the diagnostic's shapes, the tag its first id, and their number its <c>matches</c> value:
    /// <c>modeling.tag-ambiguous</c>.
    /// </summary>
    public static DiagnosticCode TagAmbiguous { get; } = new("modeling.tag-ambiguous");

    /// <summary>
    /// A warning from <see cref="Operations.FindRegions(IShape, Frame3D?)"/> and <c>FillOutline</c>: a tagged vertex or edge
    /// they were given is in none of the faces they made (a curve that encloses nothing), so its tag is on nothing of the
    /// result. The tags are its ids and the sub-shapes given its shapes: <c>modeling.tag-lost</c>.
    /// </summary>
    public static DiagnosticCode TagLost { get; } = new("modeling.tag-lost");

    /// <summary>
    /// The edges given to <see cref="Patch"/> don't close into a loop: an end meets no other within the join tolerance (a tenth of the applied tolerance). Values
    /// <c>gap</c> (mm, to the nearest other end); the edges given are its shapes: <c>modeling.patch-not-closed</c>.
    /// </summary>
    public static DiagnosticCode PatchNotClosed { get; } = new("modeling.patch-not-closed");

    /// <summary>
    /// The edges given to <see cref="Patch"/> aren't one loop: three ends meet at a point (a branch), or edges are left over
    /// once a loop has closed (a second loop). The edges at the branch, or those left over, are its shapes:
    /// <c>modeling.patch-not-one-loop</c>.
    /// </summary>
    public static DiagnosticCode PatchNotOneLoop { get; } = new("modeling.patch-not-one-loop");

    /// <summary>
    /// The loop given to <see cref="Patch"/> crosses or touches itself, or turns back on itself at a corner, so it bounds
    /// no one surface. Value <c>distance</c> (mm); the two edges are its shapes: <c>modeling.patch-loop-crosses</c>.
    /// </summary>
    public static DiagnosticCode PatchLoopCrosses { get; } = new("modeling.patch-loop-crosses");

    /// <summary>
    /// The loop given to <see cref="Patch"/> encloses no area: its points lie on a line, two of its edges lie on one another,
    /// or it is a sliver (its area under its tolerance times its length). The message says which; values <c>area</c> or
    /// <c>width</c>; the edges are its shapes: <c>modeling.patch-degenerate</c>.
    /// </summary>
    public static DiagnosticCode PatchDegenerate { get; } = new("modeling.patch-degenerate");

    /// <summary>
    /// A <see cref="Patch"/>'s plate surface folds over itself: inside the loop its normal points both ways across the
    /// loop's mean plane. Values <c>angle</c> (degrees, the normal's largest turn from the mean plane's) and the point's
    /// <c>x</c>, <c>y</c>, <c>z</c>; the loop's edges are its shapes: <c>modeling.patch-folds</c>.
    /// </summary>
    public static DiagnosticCode PatchFolds { get; } = new("modeling.patch-folds");

    /// <summary>
    /// A <see cref="Patch"/>'s surface strays from its boundary, or from a point asked, by more than its tolerance, at the
    /// finest the plate allows. Values <c>deviation</c> and <c>tolerance</c> (mm) and <c>edge</c> (from 1, in the
    /// order given) or <c>point</c>; the edge is its shape: <c>modeling.patch-inexact</c>.
    /// </summary>
    public static DiagnosticCode PatchInexact { get; } = new("modeling.patch-inexact");

    /// <summary>
    /// A <see cref="Patch"/>'s plate surface isn't settled by its loop: built again from a finer sampling of the same
    /// boundary, its inside moves by more than a thousandth of the loop's size, so its shape was set by the plate's
    /// rounding; or, where nothing is asked tangent, built from the boundary moved a thousandth of the loop's size along the
    /// conic the loop lies nearest, its inside moves more than 2.5 times as far, so the boundary's least part decides it.
    /// Values <c>distance</c> (mm, the largest move), <c>limit</c> (mm) and <c>degree</c>, and <c>ratio</c> for the second;
    /// the loop's edges are its shapes: <c>modeling.patch-unsettled</c>.
    /// </summary>
    public static DiagnosticCode PatchUnsettled { get; } = new("modeling.patch-unsettled");

    /// <summary>
    /// A <see cref="Patch"/> took longer than its time limit (<see cref="PatchOptions.Timeout"/>). Value <c>limit</c> (s); the
    /// loop's edges are its shapes: <c>modeling.patch-timed-out</c>.
    /// </summary>
    public static DiagnosticCode PatchTimedOut { get; } = new("modeling.patch-timed-out");

    /// <summary>
    /// A point asked of a <see cref="Patch"/> (<see cref="PatchOptions.Points"/>) lies outside its loop: the patch's surface
    /// passes through it only beyond the face's boundary. Values <c>point</c> (from 1) and <c>distance</c> (mm, from the
    /// face): <c>modeling.patch-point-outside</c>.
    /// </summary>
    public static DiagnosticCode PatchPointOutside { get; } = new("modeling.patch-point-outside");

    /// <summary>
    /// A <see cref="Patch"/> asked tangent to a face along an edge meets it at a larger angle than its angular tolerance.
    /// Values <c>angle</c> and <c>tolerance</c> (degrees) and <c>edge</c> (from 1); the edge and the face are its shapes:
    /// <c>modeling.patch-not-tangent</c>.
    /// </summary>
    public static DiagnosticCode PatchNotTangent { get; } = new("modeling.patch-not-tangent");

    /// <summary>
    /// A corner of a <see cref="Patch"/>'s loop where two edges asked tangent to two faces meet, and the faces' tangent planes
    /// there differ: no surface can be tangent to both at one point (the top of a box asked tangent to its sides). Values
    /// <c>angle</c> (degrees, between the faces' normals) and <c>corner</c> (from 1); the two edges are its shapes:
    /// <c>modeling.patch-corner-overconstrained</c>.
    /// </summary>
    public static DiagnosticCode PatchCornerOverconstrained { get; } = new("modeling.patch-corner-overconstrained");

    /// <summary>
    /// A face given to <see cref="PatchOptions.TangentTo"/> holds none of the loop's edges, or an edge of the loop lies on
    /// two of the faces: the face (and edge) are its shapes: <c>modeling.patch-tangent-face</c>.
    /// </summary>
    public static DiagnosticCode PatchTangentFace { get; } = new("modeling.patch-tangent-face");

    /// <summary>
    /// The surface a <see cref="Patch"/> spans couldn't be made at all: the kernel's plate or Coons patch failed, its
    /// diagnostics following. Values <c>degree</c>, <c>settings</c> (how many of the plate's settings were tried) and
    /// <c>tolerance</c> (mm): <c>modeling.patch-failed</c>.
    /// </summary>
    public static DiagnosticCode PatchFailed { get; } = new("modeling.patch-failed");

    /// <summary>
    /// A warning: a <see cref="Patch"/>'s surface is off its boundary by more than the boundary edges' own tolerance, within
    /// the patch's. The message says which of the patch's edges carry a tolerance raised to cover it (every later
    /// operation on them inherits it), or that none does, where the patch's own edges meet exactly and the distance is to
    /// the edges given. Values
    /// <c>deviation</c> and <c>tolerance</c> (mm) and <c>edge</c> (from 1); the edge is its shape:
    /// <c>modeling.patch-tolerance-raised</c>.
    /// </summary>
    public static DiagnosticCode PatchToleranceRaised { get; } = new("modeling.patch-tolerance-raised");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape})"/> don't close: sewn, they leave free edges,
    /// which are its shapes, their number its <c>count</c> value: <c>modeling.enclose-open</c>.
    /// </summary>
    public static DiagnosticCode EncloseOpen { get; } = new("modeling.enclose-open");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape})"/> close, but don't make one valid solid: a face
    /// was left out by the sewing, they sew into more than one shell, or the solid isn't valid. Its shapes are what was
    /// made: <c>modeling.enclose-invalid</c>.
    /// </summary>
    public static DiagnosticCode EncloseInvalid { get; } = new("modeling.enclose-invalid");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape})"/>, sewn, have edges on more than two faces (a
    /// fin, or a face doubled), so they bound no one solid. Value <c>count</c>; the edges are its shapes:
    /// <c>modeling.enclose-not-manifold</c>.
    /// </summary>
    public static DiagnosticCode EncloseNotManifold { get; } = new("modeling.enclose-not-manifold");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape})"/> cross one another away from the edges they
    /// share (a roof pushed through the floor), so the solid would pass through itself, though the validity check passes it.
    /// The two faces are its shapes: <c>modeling.enclose-self-intersects</c>.
    /// </summary>
    public static DiagnosticCode EncloseSelfIntersects { get; } = new("modeling.enclose-self-intersects");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape})"/> close, but enclose no volume to speak of
    /// (under a millionth of their box's). Value <c>volume</c>: <c>modeling.enclose-no-volume</c>.
    /// </summary>
    public static DiagnosticCode EncloseNoVolume { get; } = new("modeling.enclose-no-volume");
}
