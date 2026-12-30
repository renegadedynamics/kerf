namespace Kerf.Modeling;

/// <summary>
/// The modelling layer's own diagnostic codes, for the failures a caller should expect that the layer itself detects
/// (a fillet whose result is invalid, a draft a face can't take). The kernel's failures keep the kernel's codes
/// (<c>boolean.self-interfering-shape</c>, <c>fillet.walking-failed</c>), with the operation said in the message.
/// </summary>
/// <remarks>
/// A failed operation (<see cref="Operations.Fillet(IShape, IEnumerable{Edge}, double, ModelFilletOptions?)"/>, <see cref="Part.Subtract"/>,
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

    /// <summary>
    /// A revolution up to a target whose second side turns on past where the first stopped, so that the two overlap:
    /// <c>modeling.revolve-failed</c>, with the target.
    /// </summary>
    public static DiagnosticCode RevolveFailed { get; } = new("modeling.revolve-failed");

    /// <summary>
    /// A rib (<see cref="Operations.Rib"/>, <see cref="Operations.Web"/>) some of which meets nothing of the part: it hangs past an edge, runs
    /// through a hole, or with a depth stops before it joins: <c>modeling.rib-not-reached</c>, with its line.
    /// </summary>
    public static DiagnosticCode RibNotReached { get; } = new("modeling.rib-not-reached");

    /// <summary>
    /// A warning: an extrusion or revolution up to a target, or a rib, met a free-form face that may have an undercut, looked for at samples of the face with no
    /// bound proved on what they miss: <c>modeling.extent-sampled</c>, with the target.
    /// </summary>
    public static DiagnosticCode ExtentSampled { get; } = new("modeling.extent-sampled");

    /// <summary>
    /// A rib that can't be made of its line and direction: a closed line or several, one that turns back across the direction, a direction
    /// along the line or neither in its plane nor square to it, or a line inside the part: <c>modeling.rib-failed</c>, with the line.
    /// </summary>
    public static DiagnosticCode RibFailed { get; } = new("modeling.rib-failed");

    /// <summary>
    /// A warning: a rib's line ends short of the part by less than the rib's thickness, how far as its <see cref="DiagnosticValue.Bound"/>, so
    /// a gap that wasn't meant may be left there: <c>modeling.rib-end-short</c>. <see cref="ModelRibOptions.ExtendEnds"/> closes it.
    /// </summary>
    public static DiagnosticCode RibEndShort { get; } = new("modeling.rib-end-short");

    /// <summary>
    /// Placements along a curve (<see cref="CurvePlacements"/>) that don't fit it at their spacing, with the largest spacing that does as the
    /// <see cref="DiagnosticValue.Limit"/>; or whose turning isn't told, for a curve in no plane or an up direction along it:
    /// <c>modeling.pattern-failed</c>, with the curve.
    /// </summary>
    public static DiagnosticCode PatternFailed { get; } = new("modeling.pattern-failed");

    /// <summary>A pipe (<c>Operations.Pipe</c>) whose wall leaves no bore, with its radius as the <see cref="DiagnosticValue.Limit"/>:
    /// <c>modeling.pipe-failed</c>.</summary>
    public static DiagnosticCode PipeFailed { get; } = new("modeling.pipe-failed");

    /// <summary>
    /// A datum plane (<see cref="DatumFrames"/>) its faces don't settle: a point off the face it should touch, or at its tip; two faces with
    /// one's center on the line their planes cross in: <c>modeling.datum-failed</c>, with the faces.
    /// </summary>
    public static DiagnosticCode DatumFailed { get; } = new("modeling.datum-failed");

    /// <summary>
    /// A thin wall (<see cref="ModelExtrudeOptions.Thin"/>) couldn't be made along its profile: too thick for it, so that it would
    /// meet itself or lose a stretch, with the thickest of its proportions that builds as its <see cref="DiagnosticValue.Limit"/>; or
    /// along curves that branch, or whose plane or direction isn't told: <c>modeling.thin-wall-failed</c>, with the profile.
    /// </summary>
    public static DiagnosticCode ThinWallFailed { get; } = new("modeling.thin-wall-failed");

    /// <summary>A chamfer couldn't be built, or was invalid: <c>modeling.chamfer-failed</c>.</summary>
    public static DiagnosticCode ChamferFailed { get; } = new("modeling.chamfer-failed");

    /// <summary>
    /// A sweep's path has a corner, a join where it turns, and the sweep was asked to refuse corners (the default,
    /// <see cref="SweepCorners.Refuse"/>), or the corner turns the path back on itself (180°, always refused):
    /// <c>modeling.sweep-corner</c>, with the values <c>join</c> (from 0; for a corner inside an edge,
    /// that edge's index) and <c>angle</c> (degrees), saying where.
    /// </summary>
    public static DiagnosticCode SweepCorner { get; } = new("modeling.sweep-corner");

    /// <summary>
    /// A sweep's section is too large to turn the corners at both ends of an edge of its path: the stretches the two corners
    /// trim from the edge's inside (the section's reach inside each turn times the tangent of half its angle) overlap, so
    /// the sweep would cross itself: <c>modeling.sweep-corner-too-tight</c>, with the values <c>edge</c> (from 0),
    /// <c>trimmed</c> and <c>length</c>.
    /// </summary>
    public static DiagnosticCode SweepCornerTooTight { get; } = new("modeling.sweep-corner-too-tight");

    /// <summary>
    /// A sweep's section reaches past the centre of curvature of a bend of its path, so the sweep would fold back through
    /// itself, or that it doesn't couldn't be proved: <c>modeling.sweep-too-tight</c>, with the values <c>radius</c>,
    /// <c>extent</c> and <c>at</c> (the distance along the path), and the point (kernel decision 3384).
    /// </summary>
    public static DiagnosticCode SweepTooTight { get; } = new("modeling.sweep-too-tight");

    /// <summary>
    /// A warning: an edge given to <see cref="Operations.ConnectEdges(IEnumerable{IShape1D}, double?)"/> lies along another given, so a
    /// wire may run there and back or hold it twice: <c>modeling.edges-repeated</c>, carrying those edges, their number its
    /// <c>count</c> (kernel decision 3676).
    /// </summary>
    public static DiagnosticCode EdgesRepeated { get; } = new("modeling.edges-repeated");

    /// <summary>
    /// A warning: more than two of the edges given to <see cref="Operations.ConnectEdges(IEnumerable{IShape1D}, double?)"/> end at
    /// a point, where which two a wire joins depends on the order given: <c>modeling.edges-branch</c>, with how many such points
    /// (<c>count</c>), the first, and its edges (kernel decision 3676).
    /// </summary>
    public static DiagnosticCode EdgesBranch { get; } = new("modeling.edges-branch");

    /// <summary>
    /// A warning: a line given to <see cref="Operations.Trace(IShape, double)"/> leaves the plane its width starts in, so the faces
    /// don't lie in one plane: <c>modeling.trace-not-flat</c>, with how far (<c>distance</c>) and the line (kernel decision 3676).
    /// </summary>
    public static DiagnosticCode TraceNotFlat { get; } = new("modeling.trace-not-flat");

    /// <summary>
    /// A warning: a <see cref="Polyline"/> doubles back along itself, or crosses or touches itself:
    /// <c>modeling.polyline-crosses-itself</c>, with the first two such segments (<c>first</c> and <c>second</c>, from 0) and
    /// the point (kernel decision 3676). A polyline of very many segments may be left partly unchecked.
    /// </summary>
    public static DiagnosticCode PolylineCrossesItself { get; } = new("modeling.polyline-crosses-itself");

    /// <summary>
    /// A note: a <see cref="Spline"/> through two points with a tangent at one alone comes to a stop at the other, its derivative
    /// zero there, though <c>TangentAt</c> gives the way it runs to it: <c>modeling.spline-end-stops</c>, the <c>point</c> its index (kernel decision 3676).
    /// </summary>
    public static DiagnosticCode SplineEndStops { get; } = new("modeling.spline-end-stops");

    /// <summary>
    /// A warning: <see cref="ModelThickenOptions.NormalOverride"/> doesn't say which side of a face is up, as a flat face lies along
    /// it or a curved one looks both ways along it, and the face's middle decided: <c>modeling.thicken-side-unclear</c>, carrying
    /// the face (kernel decision 3678).
    /// </summary>
    public static DiagnosticCode ThickenSideUnclear { get; } = new("modeling.thicken-side-unclear");

    /// <summary>
    /// A note: a surface loft from a point to a point is a closed shell: <c>modeling.loft-surface-closed</c> (kernel decision 3678).
    /// </summary>
    public static DiagnosticCode LoftSurfaceClosed { get; } = new("modeling.loft-surface-closed");

    /// <summary>
    /// A warning: a vertex given to a 2D chamfer is a smooth joint, with no corner to chamfer, so the chamfer cut a flat there:
    /// <c>modeling.chamfer-smooth-joint</c>, with how many (<c>count</c>) and the vertices (kernel decision 3682). A fillet leaves such
    /// a joint as it is.
    /// </summary>
    public static DiagnosticCode ChamferSmoothJoint { get; } = new("modeling.chamfer-smooth-joint");

    /// <summary>
    /// A sweep's <see cref="ModelSweepFrame.Up(Vector3D)"/> direction runs along its path somewhere, where it can't say how
    /// the section turns: <c>modeling.sweep-up-along-path</c>, with the point.
    /// </summary>
    public static DiagnosticCode SweepUpAlongPath { get; } = new("modeling.sweep-up-along-path");

    /// <summary>
    /// A warning: under <see cref="ModelSweepFrame.Up(Vector3D)"/> the section, placed square to the path where it starts,
    /// tilts off square by more than 1° where the path's slope against the direction changes, so the sweep holds less than
    /// the section's area times the path's length (108.39 against 119.25 on a climbing spline whose end tilts 8.5°):
    /// <c>modeling.sweep-tilted</c>, with <c>degrees</c> and the point. And along a
    /// <see cref="ModelSweepFrame.Rail(IShape1D)"/>, where the rail's point the section faces lies ahead or behind; through
    /// several sections, past the more tilted of the two it lies between (kernel decision 3663).
    /// Also where a flat section starts more than 1° off square to the path under any frame (kernel decision 3675), except a
    /// thread's or coil's drawn in a plane through its axis, and one standing along the <c>Up</c> direction.
    /// </summary>
    public static DiagnosticCode SweepTilted { get; } = new("modeling.sweep-tilted");

    /// <summary>
    /// A warning: along a <see cref="ModelSweepFrame.Rail(IShape1D)"/> the section turns over, by 90° or more within
    /// its own reach from the path, where the rail passes near the path from one side to the other:
    /// <c>modeling.sweep-turns-over</c>, its values <c>degrees</c> (the turn), <c>within</c> (the length of path it is made
    /// in), <c>distance</c> (the rail's from the path there), <c>at</c> (the distance along the path) and the point (kernel
    /// decision 3663).
    /// </summary>
    public static DiagnosticCode SweepTurnsOver { get; } = new("modeling.sweep-turns-over");

    /// <summary>
    /// A warning: a sweep through several sections (<see cref="ModelSweepOptions.Multisection"/>) swells past the larger of
    /// two neighboring sections, or narrows below the smaller, by more than 5%, or by 1% where the frame of a rail or an up
    /// direction turning between them narrows it: <c>modeling.sweep-overshoot</c>, its values <c>largest</c> (the share),
    /// <c>size</c>, <c>first-size</c> and <c>second-size</c> (the width, or the area, there and at the two sections),
    /// <c>span</c> and <c>next</c> (the two sections, from 0; -1 for one made where a closed path closes), <c>at</c> (the
    /// distance along the path), the point and <c>threshold</c>. Measured on the surface the sweep carries, sampled between
    /// every two of its knots with each peak refined, not proved (kernel decision 3662). Said too of the wall between the outline and a hole, or two
    /// holes, thinner by more than 5% between two sections than at either, <c>size</c> and the rest then the wall's (kernel
    /// decision 3664). Circles swept with their seams as given, since the sweep of them turned seam to seam failed, are held
    /// to 1%, and always say the larger of the two (kernel decision 3660).
    /// </summary>
    public static DiagnosticCode SweepOvershoot { get; } = new("modeling.sweep-overshoot");

    /// <summary>
    /// A warning: a sweep through several sections (<see cref="ModelSweepOptions.Multisection"/>) runs on past its first or
    /// last section to the path's ends, by more than 1e-4 of the path's length, carrying on as the sections were changing:
    /// <c>modeling.sweep-runs-on</c>, its values <c>before</c> and <c>after</c>, the lengths of path (kernel decision 3661).
    /// </summary>
    public static DiagnosticCode SweepRunsOn { get; } = new("modeling.sweep-runs-on");

    /// <summary>
    /// A warning: a sweep through several sections (<see cref="ModelSweepOptions.Multisection"/>) round a closed path creases
    /// by more than 0.1° where the path starts and ends, and its shape depends on where that is:
    /// <c>modeling.sweep-creases</c>, its values <c>degrees</c> and the point (kernel decision 3665).
    /// </summary>
    public static DiagnosticCode SweepCreases { get; } = new("modeling.sweep-creases");

    /// <summary>
    /// The sections of a sweep through several (<see cref="ModelSweepOptions.Multisection"/>) have different numbers of
    /// holes, or one with holes ends at a point: <c>modeling.sweep-holes-differ</c>, its values <c>section</c> (from 0),
    /// <c>holes</c> and <c>first-holes</c>, the two sections its shapes (kernel decision 3664).
    /// </summary>
    public static DiagnosticCode SweepHolesDiffer { get; } = new("modeling.sweep-holes-differ");

    /// <summary>
    /// The holes of a sweep's sections can't be told apart from one section to the next: carried by the sweep's frame, a hole
    /// must lie at most half as far from its partner as from the next nearest, both ways:
    /// <c>modeling.sweep-holes-ambiguous</c>, its values <c>section</c> (the first of the two, from 0), <c>hole</c> (from 0)
    /// and <c>ratio</c>, the two sections its shapes. Or, round a closed path, a hole followed through every section comes
    /// back in another's place, with <c>section</c>, <c>hole</c> and <c>place</c> (kernel decision 3664).
    /// </summary>
    public static DiagnosticCode SweepHolesAmbiguous { get; } = new("modeling.sweep-holes-ambiguous");

    /// <summary>
    /// A shape's box isn't finite, so no box can be built of it (<c>Operations.BoundingBox</c>): its geometry is unbounded (a
    /// face on a whole plane, decision 3374), or a face's box fell back to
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

    /// <summary>
    /// A warning: faces of a sketch, each offset outwards by itself, have grown into each other (a letter's dot into its stem),
    /// or one's outline has closed round a gap (an e's mouth), which is a face over it, not a hole; the area counts them more
    /// than once: <c>modeling.offset-faces-overlap</c>. Its shapes are the faces that overlap. Its values are <c>count</c>, how
    /// many pairs have grown into each other, and <c>area</c> (mm²), what they share added up pair by pair, which where three
    /// or more meet isn't how far the area is over; <c>gaps</c> and <c>gap-area</c> (mm²), those closed round, the area being
    /// over by twice them; and <c>cut-short</c>, 1 where a sketch has so many pairs that only some were looked at, and the
    /// others are the least there is.
    /// </summary>
    public static DiagnosticCode OffsetFacesOverlap { get; } = new("modeling.offset-faces-overlap");

    /// <summary>A surface couldn't be thickened into a solid: <c>modeling.thicken-failed</c>.</summary>
    public static DiagnosticCode ThickenFailed { get; } = new("modeling.thicken-failed");

    /// <summary>
    /// A warning: faces that meet at a bend couldn't be thickened as one sheet, so each was thickened by itself, and their
    /// corner left as that leaves it: outside it a wedge missing between the slabs' ends, or, inside a corner sharper than 90°,
    /// the ends sticking out through each other's face; or, inside a corner, whether they do couldn't be checked. Said too where
    /// their normals disagree at a bend, so that they are thickened to opposite sides of the sheet:
    /// <c>modeling.thicken-corner-not-joined</c>. Its shapes are the edges, and its values <c>count</c> (how many),
    /// <c>gap</c> (the widest, mm, where there is one), <c>through</c> (the furthest an end sticks out, mm, where one does)
    /// and <c>x</c>, <c>y</c>, <c>z</c>, a point of the worst corner.
    /// </summary>
    public static DiagnosticCode ThickenCornerNotJoined { get; } = new("modeling.thicken-corner-not-joined");

    /// <summary>
    /// A warning: a sheet was thickened as one, but a bend's outside is round, not mitred, as no exact mitre could be built
    /// there: <c>modeling.thicken-corner-rounded</c>. Its shapes are the edges, and its values <c>count</c> (how many) and
    /// <c>x</c>, <c>y</c>, <c>z</c>, a point of the first.
    /// </summary>
    public static DiagnosticCode ThickenCornerRounded { get; } = new("modeling.thicken-corner-rounded");

    /// <summary>A loft was invalid and couldn't be recovered: <c>modeling.loft-failed</c>.</summary>
    public static DiagnosticCode LoftFailed { get; } = new("modeling.loft-failed");

    /// <summary>
    /// A loft's connectors between two sections cross or meet (or one crosses the seams), so the loft would fold
    /// through itself between them: <c>modeling.loft-connectors-cross</c>, its values <c>section</c> (the pair's first) and
    /// <c>at</c> (how far round the first section, as a fraction from its seam, the crossing connector starts).
    /// </summary>
    public static DiagnosticCode LoftConnectorsCross { get; } = new("modeling.loft-connectors-cross");

    /// <summary>
    /// A loft's seam or connector names a vertex its section hasn't (an edit took it away):
    /// <c>modeling.loft-no-such-vertex</c>, its values <c>section</c>, <c>vertex</c> and <c>vertices</c> (how many it has).
    /// </summary>
    public static DiagnosticCode LoftNoSuchVertex { get; } = new("modeling.loft-no-such-vertex");

    /// <summary>
    /// A loft's connector names a section with no next one: <c>modeling.loft-no-such-section</c>, its values
    /// <c>section</c> and <c>sections</c>.
    /// </summary>
    public static DiagnosticCode LoftNoSuchSection { get; } = new("modeling.loft-no-such-section");

    /// <summary>
    /// A point given on a loft's section doesn't lie on it: <c>modeling.loft-point-off-section</c>, its values
    /// <c>section</c> and <c>distance</c> (mm).
    /// </summary>
    public static DiagnosticCode LoftPointOffSection { get; } = new("modeling.loft-point-off-section");

    /// <summary>
    /// A closed loft whose connectors, followed round the ring, don't bring each point of the first section back
    /// to where it started, so its faces can't close: <c>modeling.loft-ring-twisted</c>, its value <c>miss</c> (the largest,
    /// as a fraction of the first section's length).
    /// </summary>
    public static DiagnosticCode LoftRingTwisted { get; } = new("modeling.loft-ring-twisted");

    /// <summary>
    /// A warning: a closed loft's last gap twists back, more than 10° further than its two sections lofted alone would,
    /// because a ring brings each corner back to the one it started from while its sections turn, over the ring, by one of
    /// their symmetries: <c>modeling.loft-ring-twists-back</c>, its values <c>section</c> (the gap's first, from 0),
    /// <c>twist</c> and <c>alone</c> (degrees), its shapes the two sections. Straight sides that twist by θ hold
    /// (2 + cos θ)/3 of what they would untwisted.
    /// </summary>
    public static DiagnosticCode LoftRingTwistsBack { get; } = new("modeling.loft-ring-twists-back");

    /// <summary>
    /// A loft's section lies edge on to the loft's way there, so which way round it runs can't be told:
    /// <c>modeling.loft-section-edge-on</c>, its value <c>section</c> (its place among the sections given, a point among
    /// them counted, from 0; the message counts from 1, as every loft message does), the section its shape.
    /// </summary>
    public static DiagnosticCode LoftSectionEdgeOn { get; } = new("modeling.loft-section-edge-on");

    /// <summary>
    /// A loft's end section isn't on the faces it should be tangent to: <c>modeling.loft-face-off-section</c>,
    /// its values <c>section</c> and <c>distance</c> (mm), the faces its shapes. Also a pick of the end
    /// (<see cref="SectionCondition.Tangent.Picks"/>) whose face doesn't hold the section where it is picked, or anywhere,
    /// or whose point lies off the section: its values <c>section</c> and <c>face</c>, and the point where it has one.
    /// </summary>
    public static DiagnosticCode LoftFaceOffSection { get; } = new("modeling.loft-face-off-section");

    /// <summary>
    /// A loft's <see cref="SectionCondition.Curvature"/> end given no weight, whose default tangent length would carry its
    /// end span past the loft's own size, was built with a shorter tangent, so the bend stays near the section with the
    /// faces' curvature all the same (decision 3206). A warning, as Kerf has no lighter severity: the shape differs from
    /// the default weight's. <c>modeling.loft-end-shortened</c>, its values <c>section</c> (from 0), <c>weight</c> (the
    /// weight used), <c>default-largest-of-loft</c> (how far the default weight strayed in that span, a share of the loft's
    /// size there) and <c>largest-of-loft</c> (how far the shortened one strays there, the same measure); the section and the
    /// faces its shapes. These are shares of the loft's size, unlike <see cref="LoftOvershoot"/>'s <c>largest</c>, a share of
    /// the largest section's size. To build the default shape instead, give the end a weight of 1.
    /// </summary>
    public static DiagnosticCode LoftEndShortened { get; } = new("modeling.loft-end-shortened");

    /// <summary>
    /// A face a loft should be tangent to carries on across its section within the section's plane (or along
    /// the section), so the loft would leave the section sideways: <c>modeling.loft-face-in-section</c>, its value
    /// <c>section</c>, the faces its shapes.
    /// </summary>
    public static DiagnosticCode LoftFaceInSection { get; } = new("modeling.loft-face-in-section");

    /// <summary>
    /// A face given to a loft's Tangent or Curvature end lies on the loft's own side of the section (the loft runs on over
    /// it) rather than across it. As a warning, <c>modeling.loft-face-under-loft</c>, its values <c>section</c> and
    /// <c>face</c> (its place among those given, from 0), the section and the face its shapes: where a face beyond the
    /// section holds the same run of it (a part of one of its edges along which the same faces lie the same ways) the
    /// face is passed over there, and the loft carries on the face beyond; where none does, the loft continues the face,
    /// over it, and the message says which way the loft leaves the section (decision 3279). As a failure a face's side
    /// can't be told along a run (its surface singular there) while other faces hold the run too: its values
    /// <c>section</c> and the run's middle (<c>x</c>, <c>y</c>, <c>z</c>), the section and the faces given its shapes.
    /// </summary>
    public static DiagnosticCode LoftFaceUnderLoft { get; } = new("modeling.loft-face-under-loft");

    /// <summary>
    /// A warning: a face given to a loft's Tangent or Curvature end is a sliver along some of the section, lying within the
    /// section's tolerance (a millionth of its size) of it across its whole width (its edges either side of the section
    /// both within the tolerance of it, so at most twice the tolerance wide), so it is taken as part of the section
    /// (decision 3279): where a face beyond holds the same points it is passed over there,
    /// and where none does the loft continues it, and the message says which way the loft leaves the section:
    /// <c>modeling.loft-face-sliver</c>, its values <c>section</c> and <c>face</c> (its place among those given, from 0),
    /// the section and the face its shapes.
    /// </summary>
    public static DiagnosticCode LoftFaceSliver { get; } = new("modeling.loft-face-sliver");

    /// <summary>
    /// Two faces a loft should be curvature-continuous to (<see cref="SectionCondition.Curvature"/>) meet smoothly
    /// at a point of its section but bend differently across the section there, so no surface leaving the point can follow
    /// both: <c>modeling.loft-faces-curvature-differ</c>, its values <c>section</c>, the point (<c>x</c>, <c>y</c>,
    /// <c>z</c>) and the two faces' normal curvatures across the section there (<c>curvature-before</c>,
    /// <c>curvature-after</c>, per mm, in the loft's direction there), the faces its shapes.
    /// </summary>
    public static DiagnosticCode LoftFacesCurvatureDiffer { get; } = new("modeling.loft-faces-curvature-differ");

    /// <summary>
    /// Two or more faces given to a loft's Tangent or Curvature end hold the same run of its section (a part of one of
    /// its edges along which the same faces lie the same ways), lie the same way of it and say different things there: their normals differ by more than the end's tolerance (1e-7 rad), or, for a Curvature
    /// end, their bending across the section by more than its (1e-6, over the larger of the face's curvature and one over the
    /// section's size), so no surface leaving the point follows both and which the loft should carry on can't be told
    /// safely: <c>modeling.loft-faces-disagree</c>, its values <c>section</c>, the point (<c>x</c>, <c>y</c>, <c>z</c>),
    /// <c>face</c> (the face the loft would carry on there, its place among those given, from 0), and the largest
    /// <c>angle</c> (radians) and <c>bending</c> any other is off it, the section and the faces its shapes. Faces meeting at
    /// a joint across the section, or at its corner, aren't compared. Also refused (the band): a face with an edge along the
    /// section between one and two of its tolerances away, beyond it, that disagrees with the face taken, as whether it
    /// holds the section is decided by rounding. The message says how to pick the face carried on
    /// (<see cref="SectionCondition.Tangent.Picks"/>), and, where the end has picks, that none settled the run (decision 3279).
    /// </summary>
    public static DiagnosticCode LoftFacesDisagree { get; } = new("modeling.loft-faces-disagree");

    /// <summary>
    /// A loft's surface couldn't be made within its tolerance: a section's curve that has no exact B-spline
    /// form, or the direction a tangent end asks, couldn't be followed closely enough: <c>modeling.loft-inexact</c>, its
    /// values <c>largest</c> and <c>tolerance</c> (mm, or radians for a direction).
    /// </summary>
    public static DiagnosticCode LoftInexact { get; } = new("modeling.loft-inexact");

    /// <summary>
    /// A warning: within a loft's face, two consecutive sections' exact curves don't run evenly together, so the
    /// pairing strays from equal arc length (or parameter) by more than a thousandth of the face's width (by
    /// <see cref="LoftPairing.ArcLengthThroughout"/>, more than 1e-5, where the curves couldn't be reparametrized):
    /// <c>modeling.loft-pairing-approximate</c>, its values <c>largest</c> (the share of the face), <c>face</c> (the part of
    /// the side between two neighboring joined points, from the seam: a face of its own where the loop is split, a part
    /// of its one face round where it is joined, decision 3511) and
    /// <c>section</c> (the pair's first, from 0), and by arc length throughout <c>fell-back</c>, 1 where the loft with its
    /// curves made to run evenly was refused and the loft as made built in its place. The joined points (vertices,
    /// connectors, seams) are exact. Also, with <c>fell-back</c> 1 alone, where <see cref="CornerPairing.Matched"/> joined
    /// sections' smooth joins feature to feature and that loft was refused (as folding or unproved, named in the message),
    /// so its sections are paired by arc length from their seams instead (decision 3376).
    /// </summary>
    public static DiagnosticCode LoftPairingApproximate { get; } = new("modeling.loft-pairing-approximate");

    /// <summary>
    /// An info: a loft's loop without corners, smooth joins or connectors (one that would be one face round, decision
    /// 3511) is left a face between each two joined points, and why: its faces would meet at a slight angle between
    /// sections, they are rational of several spans, or joined they would stray or not make a valid result (decision
    /// 3513). <c>modeling.loft-faces-split</c>, its values <c>loop</c> (0 the outer, a hole's place after it, -1 every
    /// loop where the joined result failed) and <c>faces</c> (the faces it is left in). The shape is the same either way.
    /// </summary>
    public static DiagnosticCode LoftFacesSplit { get; } = new("modeling.loft-faces-split");

    /// <summary>
    /// A loft whose surfaces couldn't be shown free of folds or crossings near a point, though none was found
    /// there: it is refused, as it may be wrong, with <c>modeling.loft-not-proved</c>, its values <c>x</c>, <c>y</c> and
    /// <c>z</c>. A surface that bends very sharply (a twist close to half a turn) reaches it. Also where a loft's proofs
    /// spent its work budget before they finished (decision 3696): its values then <c>work</c> and <c>work-limit</c>
    /// (units of the proofs' work), the message naming the budget and <see cref="ModelLoftOptions.WorkLimitScale"/>, which
    /// raises it.
    /// </summary>
    public static DiagnosticCode LoftNotProved { get; } = new("modeling.loft-not-proved");

    /// <summary>
    /// A warning: a loft strays past its sections between two neighbors, by more than its rule allows (1e-6 of
    /// the largest section's size for <see cref="LoftInterpolation.Straight"/> and <see cref="LoftInterpolation.NoOvershoot"/>,
    /// 5e-2 for <see cref="LoftInterpolation.Smooth"/>): <c>modeling.loft-overshoot</c>, its values <c>largest</c> (the
    /// share of the largest section's size), <c>span</c> (its first section, from 0), <c>x</c>, <c>y</c> and <c>z</c> (where),
    /// <c>threshold</c>, and for a NoOvershoot loft with a condition at an end, <c>largest-start-weight-without-overshoot</c> or
    /// <c>largest-end-weight-without-overshoot</c>, the largest weight that keeps that end's span within its sections (not
    /// given where that span bends). The figure is measured, not proved; <see cref="LoftReport.Overshoot"/> always holds it.
    /// Where neighboring sections turn to each other the loft is also compared with the region they sweep round the bend,
    /// so a bend is not counted as straying, while a loft that swings out of it is.
    /// </summary>
    public static DiagnosticCode LoftOvershoot { get; } = new("modeling.loft-overshoot");

    /// <summary>
    /// A loft's options ask for what can't be built together: a ring with an end condition or with
    /// <see cref="LoftInterpolation.NoOvershoot"/>, a <see cref="LoftInterpolation.Straight"/> loft with an end
    /// condition, a <see cref="SectionCondition.Curvature"/> or <see cref="SectionCondition.Tangent"/> end at a point (a
    /// curvature end works with <see cref="LoftInterpolation.Smooth"/> and <see cref="LoftInterpolation.NoOvershoot"/>, with
    /// rails or without, but not along a centerline), or a tapered <see cref="SectionCondition.Perpendicular"/> on an open section or a point, among
    /// others: <c>modeling.loft-options-conflict</c>, its
    /// message naming the two. Checked before anything is built.
    /// </summary>
    public static DiagnosticCode LoftOptionsConflict { get; } = new("modeling.loft-options-conflict");

    /// <summary>
    /// A loft's section is tilted so far from square to its centerline (<see cref="ModelLoftOptions.Centerline"/>)
    /// that the loft beside it would run back along the centerline, found or not proved (decision 3242):
    /// <c>modeling.loft-section-not-square</c>, its values <c>section</c>, <c>tilt</c> (radians), <c>found</c> (1 where
    /// found) and the point. Tilt it less, or move its neighbor further along.
    /// </summary>
    public static DiagnosticCode LoftSectionNotSquare { get; } = new("modeling.loft-section-not-square");

    /// <summary>
    /// A loft's centerline doesn't pass through a section's plane anywhere (or, for a point section, has no
    /// foot for it): <c>modeling.loft-centerline-misses</c>, its value <c>section</c>.
    /// </summary>
    public static DiagnosticCode LoftCenterlineMisses { get; } = new("modeling.loft-centerline-misses");

    /// <summary>
    /// Where a loft's sections lie along its centerline can't be told: it passes square through a section's
    /// plane at two places as near the section (values <c>section</c>, <c>apart</c>), or two sections lie at one place on it,
    /// or the sections don't lie along it in their order, one way or the other (values <c>section</c>, <c>at</c>: the
    /// section's distance along the centerline, in mm, from where the loft takes it to start):
    /// <c>modeling.loft-centerline-ambiguous</c>.
    /// </summary>
    public static DiagnosticCode LoftCenterlineAmbiguous { get; } = new("modeling.loft-centerline-ambiguous");

    /// <summary>
    /// A loft's centerline turns a corner between its sections, where the planes square to it jump:
    /// <c>modeling.loft-centerline-corner</c>, its value <c>angle</c> (radians), and the point. Join its curves smoothly.
    /// </summary>
    public static DiagnosticCode LoftCenterlineCorner { get; } = new("modeling.loft-centerline-corner");

    /// <summary>
    /// A loft reaches past the center of curvature of a bend of its centerline, so it would fold back through
    /// itself there, or that it doesn't couldn't be proved: <c>modeling.loft-centerline-too-tight</c>, its values
    /// <c>ratio</c> (the reach over the radius, a bound where not proved), <c>radius</c> and <c>extent</c>, and the point.
    /// </summary>
    public static DiagnosticCode LoftCenterlineTooTight { get; } = new("modeling.loft-centerline-too-tight");

    /// <summary>
    /// A loft's tag (<see cref="ModelLoftOptions.Tags"/>) names a point on a hole's loop of one section and on
    /// the outer loop, or another hole's, of the next: <c>modeling.loft-tag-loops-differ</c>, the tag its id, its value
    /// <c>section</c> the first of the two (from 0).
    /// </summary>
    public static DiagnosticCode LoftTagLoopsDiffer { get; } = new("modeling.loft-tag-loops-differ");

    /// <summary>
    /// Two of a loft's tags are on one vertex of a section in a way that can't close the faces between them to a
    /// point (decision 3286): on two neighboring sections, on every section, or with the tags' order reversed either side:
    /// <c>modeling.loft-tags-collapse</c>, the tags its ids, its value <c>section</c>.
    /// </summary>
    public static DiagnosticCode LoftTagsCollapse { get; } = new("modeling.loft-tags-collapse");

    /// <summary>
    /// A loft's rail doesn't cross a section, or not where it can be found: it misses the section's curve by more
    /// than 5e-8 mm (the loft passes through both), lies in its plane there, crosses the sections out of order, or the
    /// section has no plane for it to cross (one not planar, or straight): <c>modeling.loft-rail-off-section</c>, its
    /// values <c>rail</c>, <c>section</c> and <c>distance</c> (from the section, where it misses it).
    /// </summary>
    public static DiagnosticCode LoftRailOffSection { get; } = new("modeling.loft-rail-off-section");

    /// <summary>
    /// A loft's rail crosses a section more than once: <c>modeling.loft-rail-crosses-twice</c>, its values
    /// <c>rail</c>, <c>section</c> and <c>apart</c> (the distance between two of the crossings). Along a centerline, also
    /// a rail that crosses a plane square to the centerline twice, found or not proved (decision 3240): its values
    /// <c>rail</c>, <c>found</c> and the point, the centerline among its shapes.
    /// </summary>
    public static DiagnosticCode LoftRailCrossesTwice { get; } = new("modeling.loft-rail-crosses-twice");

    /// <summary>
    /// A loft's rail crosses a section away from its tag's point there (<see cref="LoftRail.Tag"/>):
    /// <c>modeling.loft-rail-off-tag</c>, the tag its id, its values <c>rail</c>, <c>section</c> and <c>distance</c>.
    /// </summary>
    public static DiagnosticCode LoftRailOffTag { get; } = new("modeling.loft-rail-off-tag");

    /// <summary>
    /// A loft's rail turns a corner between its first and last crossings (a join not smooth, or not at a section
    /// of a loft made of separate spans): <c>modeling.loft-rail-not-smooth</c>, its values <c>rail</c> and <c>angle</c>
    /// (radians).
    /// </summary>
    public static DiagnosticCode LoftRailNotSmooth { get; } = new("modeling.loft-rail-not-smooth");

    /// <summary>
    /// A loft's rail's crossings with a section's plane couldn't be counted for certain (the rail grazes the
    /// plane): <c>modeling.loft-rail-unsettled</c>, its values <c>rail</c> and <c>section</c>.
    /// </summary>
    public static DiagnosticCode LoftRailUnsettled { get; } = new("modeling.loft-rail-unsettled");

    /// <summary>
    /// A loft's rail leaves (or reaches) an end section with a condition other than along the condition's
    /// direction there, beyond 1e-7 rad: <c>modeling.loft-rail-against-end</c>, its values <c>rail</c>, <c>section</c>
    /// and <c>angle</c> (radians). A spline's tangent condition at that point (W1's <c>SplineTangent</c>) makes it agree.
    /// </summary>
    public static DiagnosticCode LoftRailAgainstEnd { get; } = new("modeling.loft-rail-against-end");

    /// <summary>
    /// A loft's rail crosses a section at (or within a millionth of its size of) the section's center, about
    /// which the rail turns and scales it, so the turn is undefined: <c>modeling.loft-rail-at-center</c>, its values
    /// <c>rail</c> and <c>section</c>.
    /// </summary>
    public static DiagnosticCode LoftRailAtCenter { get; } = new("modeling.loft-rail-at-center");

    /// <summary>
    /// Two of a loft's rails cross or meet between its sections (or their crossings are out of order round a
    /// section), so the loft would fold between them: <c>modeling.loft-rails-cross</c>, its values <c>rail</c> and
    /// <c>other</c>, and where known <c>section</c>, <c>x</c>, <c>y</c> and <c>z</c>.
    /// </summary>
    public static DiagnosticCode LoftRailsCross { get; } = new("modeling.loft-rails-cross");

    /// <summary>
    /// A warning: a loft bends far more sharply beside a rail than anything it is made from there (its
    /// <see cref="LoftReport.RailReport.Strain"/> past 5), a ridge the rail forces: <c>modeling.loft-rail-strained</c>, its
    /// values <c>rail</c> and <c>strain</c>.
    /// </summary>
    public static DiagnosticCode LoftRailStrained { get; } = new("modeling.loft-rail-strained");

    /// <summary>
    /// A warning: a loft's rails reach the same place along the loft at different heights
    /// (<see cref="LoftReport.RailReport.ParameterSpread"/> past 1e-7 of the loft's size), so rails of one shape shape it
    /// as rails that differ: <c>modeling.loft-rail-parameters-differ</c>, once for the loft, its values <c>rail</c> (the
    /// first such), <c>spread</c>, <c>poles</c> (the loft's) and <c>lighter</c> (about as many as rails on one parameter
    /// would give, with the rails' own poles). Drawing the rails on one parameter (Béziers of one degree, or BSplines with
    /// the same knots, reaching the sections at the same parameters) makes it lighter; a Spline is parametrized by its
    /// points' spacing, so Splines through points at the same heights still differ where the rails' shapes do.
    /// </summary>
    public static DiagnosticCode LoftRailParametersDiffer { get; } = new("modeling.loft-rail-parameters-differ");

    /// <summary>
    /// A warning: a <see cref="LoftInterpolation.Smooth"/> loft, which is curvature-continuous along its length, is only
    /// slope-continuous across some middle sections beside a rail whose crossings aren't spaced as the sections are
    /// (decision 3283): <c>modeling.loft-rail-curvature-break</c>, its values <c>rail</c>, <c>section</c> (the first such)
    /// and <c>jump</c> (the largest relative jump in curvature).
    /// </summary>
    public static DiagnosticCode LoftRailCurvatureBreak { get; } = new("modeling.loft-rail-curvature-break");

    /// <summary>
    /// A warning: a loft's rail was fitted to the loft's spacing within 5e-8 mm, not followed exactly, because its
    /// crossings are spaced too unevenly against the sections' to be followed exactly:
    /// <c>modeling.loft-rail-fitted</c>, its values <c>rail</c> and <c>poles</c>.
    /// </summary>
    public static DiagnosticCode LoftRailFitted { get; } = new("modeling.loft-rail-fitted");

    /// <summary>
    /// A loft's <see cref="SectionCondition.Along"/> direction lies within 1e-3 of its section's plane, or points
    /// against the loft's way there: <c>modeling.loft-direction-not-along</c>, its values <c>section</c> (counted from 0;
    /// the message counts from 1) and <c>cosine</c> (between the direction and the section's normal turned to the loft's
    /// way).
    /// </summary>
    public static DiagnosticCode LoftDirectionNotAlong { get; } = new("modeling.loft-direction-not-along");

    /// <summary>
    /// A <see cref="LoftInterpolation.NoOvershoot"/> loft would stop dead at a section, because every point of it is a
    /// turning point of the sections either side in every direction (the loft goes back the way it came):
    /// <c>modeling.loft-monotone-stops</c>, its value <c>section</c> (counted from 0; the message counts from 1). A
    /// <see cref="LoftInterpolation.Smooth"/> loft may
    /// build it.
    /// </summary>
    public static DiagnosticCode LoftMonotoneStops { get; } = new("modeling.loft-monotone-stops");

    /// <summary>
    /// A loft's holes can't be told apart from one section to the next (decision 3249): carried across by the
    /// outer wires' own pairing, a hole's center doesn't lie nearest one hole of the next section by at least twice the
    /// next nearest, both ways: <c>modeling.loft-holes-ambiguous</c>, its values <c>section</c> (the first of the pair,
    /// counted from 0; the message counts from 1), <c>hole</c> (its inner wire, from 0) and <c>ratio</c> (the nearest
    /// distance over the next nearest). A connector between the two holes says which is which.
    /// </summary>
    public static DiagnosticCode LoftHolesAmbiguous { get; } = new("modeling.loft-holes-ambiguous");

    /// <summary>
    /// A loft's rounded nose at a point end can't be made (decision 3253): seen along the nose's axis from the
    /// tip, the section beside it doesn't wind once round the tip (it passes beside it, or through it), so a surface
    /// arriving square to the axis would fold: <c>modeling.loft-nose-off-axis</c>, its values <c>section</c> (the point's,
    /// counted from 0) and <c>winding</c>. Move the tip over the section, or free the end for a sharp tip.
    /// </summary>
    public static DiagnosticCode LoftNoseOffAxis { get; } = new("modeling.loft-nose-off-axis");

    /// <summary>
    /// A warning: a loft's section is a point (decision 3252), and the seam given for it in
    /// <see cref="ModelLoftOptions.Seams"/> isn't the point, so it is passed over (a point has no seam to place):
    /// <c>modeling.loft-seam-ignored</c>, its value <c>section</c> (the point's, counted from 0). Give
    /// <see cref="SectionPoint.Vertex"/> 0, the point itself, to say nothing.
    /// </summary>
    public static DiagnosticCode LoftSeamIgnored { get; } = new("modeling.loft-seam-ignored");

    /// <summary>
    /// Which way an open section of a surface loft runs can't be told (decision 3251): paired with the section before it
    /// start to start, and start to end, neither is nearer by twice the other (two segments square to each other):
    /// <c>modeling.loft-direction-ambiguous</c>, its values <c>section</c> (counted from 0) and <c>ratio</c> (the nearer
    /// score over the further). A seam at the end the section starts from says which.
    /// </summary>
    public static DiagnosticCode LoftDirectionAmbiguous { get; } = new("modeling.loft-direction-ambiguous");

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
    /// <c>modeling.text-failed</c>. As a warning, letters of a text on a path lie past the path's ends. The kernel's own failures keep their codes (<c>font.missing-glyph</c>, <c>font.malformed</c>).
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
    /// <c>modeling.loop-not-closed</c>. Also a face with holes whose outer or inner wire isn't closed, that wire its shape
    /// (decision 3374).
    /// </summary>
    public static DiagnosticCode LoopNotClosed { get; } = new("modeling.loop-not-closed");

    /// <summary>
    /// An arc or line meant to end at a limit, or at another curve, never meets it; or an extrusion up to a target doesn't
    /// reach it, or the surface it reaches doesn't cut it: <c>modeling.extent-not-reached</c>.
    /// </summary>
    public static DiagnosticCode ExtentNotReached { get; } = new("modeling.extent-not-reached");

    /// <summary>
    /// An object couldn't be built from the values it was given, for a reason found while building it (two points of a
    /// polyline the same, a slot too short to have a side, a box of a shape with no extent along an axis, decision 3374):
    /// <c>modeling.construction-failed</c>. A failure of the kernel's keeps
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
    /// A warning: a blind hole's drill point (<see cref="ModelHoleOptions.DrillPoint"/>) comes out of the part, or into a hole in it, where
    /// its full width doesn't, with the depth that keeps the point in along its axis, where there is one, as its
    /// <see cref="DiagnosticValue.Limit"/>: <c>modeling.hole-point-breaks-through</c>.
    /// </summary>
    public static DiagnosticCode HolePointBreaksThrough { get; } = new("modeling.hole-point-breaks-through");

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
    /// planar face by a length it has none of; the shape is the diagnostic's: <c>modeling.not-measurable</c>. Also a tangent,
    /// or a piece, asked for at a point the curve passes more than once, or where it has no direction. A selector's step
    /// that meets it fails with <see cref="SelectorNotApplicable"/>.
    /// </summary>
    public static DiagnosticCode NotMeasurable { get; } = new("modeling.not-measurable");

    /// <summary>
    /// Curves that must lie in one plane to make a face (<see cref="Operations.FillOutline{T}(IEnumerable{T})"/>, <c>Face.Make</c>
    /// with no surface) don't; the curves are the diagnostic's shapes: <c>modeling.not-planar</c>. Also a solid loft's
    /// first or last section that doesn't lie in one plane, so its end can't be capped, the section its shape; a wire a 2D
    /// fillet rounds that doesn't lie in one, the wire its shape; and a face that isn't planar extruded with no direction
    /// given, those faces its shapes (decision 3374).
    /// </summary>
    public static DiagnosticCode NotPlanar { get; } = new("modeling.not-planar");

    /// <summary>
    /// A face couldn't be made from wires that are closed and planar (or on the surface given): they bound more than one face,
    /// or don't lie on the surface, or the kernel refused them: <c>modeling.face-failed</c>, the kernel's error after it.
    /// </summary>
    public static DiagnosticCode FaceFailed { get; } = new("modeling.face-failed");

    /// <summary>
    /// Faces couldn't be sewn into a sheet (decisions 3045 and 3614): faces that don't sew into one connected shell, or a
    /// shell that isn't valid or has an edge shared by more than two faces; and, for a sheet's 2D fillet or chamfer and
    /// <c>CutSheet</c>, a face that is neither planar nor cylindrical (or a cylinder of no radius) (<see cref="Operations.Sew"/>
    /// takes faces of any surface): <c>modeling.sheet-failed</c>, carrying the faces or the shell.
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
    /// the splitter is curved (no side of it to keep), or where it divides a solid but every piece is judged to lie on one side
    /// of it (a guard: the pieces' faces on the splitter tell their sides). The solid and the splitter are the diagnostic's shapes.
    /// Also the failure of <c>SplitFaces</c> where no face is divided, or a piece of what splits them bounds nothing (it ends
    /// inside a face, or joins its outline to a hole), the faces its shapes: <c>modeling.not-split</c>.
    /// </summary>
    public static DiagnosticCode NotSplit { get; } = new("modeling.not-split");

    /// <summary>
    /// A warning on <c>SplitFaces</c>: a face given wasn't divided, while another was, and is as it was: what splits them doesn't
    /// reach it, or only touches it at a point or runs along its edge. Or a body given to split by crosses a face, which others may
    /// divide, and no cut of it was found: the message says which body. The face is its shape: <c>modeling.face-not-split</c>.
    /// </summary>
    public static DiagnosticCode FaceNotSplit { get; } = new("modeling.face-not-split");

    /// <summary>
    /// A piece of a split by a face or shell lies against the splitter from both sides (a sheet twisted through the solid,
    /// a shell whose faces' normals disagree), so it is on neither side: <c>Split</c>'s <see cref="Keep.Top"/>,
    /// <see cref="Keep.Bottom"/> and <see cref="Keep.Both"/> fail, and <see cref="Keep.All"/> returns every piece, those on
    /// neither side last, with this as a warning. The solid, the piece, the splitter faces it lies against and the splitter
    /// are the diagnostic's shapes (the shape's own <c>Split</c> throws it, without the solid): <c>modeling.split-no-side</c>.
    /// </summary>
    public static DiagnosticCode SplitNoSide { get; } = new("modeling.split-no-side");

    /// <summary>
    /// Which side of a face or shell given to <c>Split</c> a piece lies on couldn't be told: no point was found inside the
    /// piece's face on the splitter (after a few fixed points of it, then beside each of its edges) to compare that face's
    /// normal with the splitter's at, so no side is given rather than a guess. As <see cref="SplitNoSide"/>:
    /// <see cref="Keep.Top"/>, <see cref="Keep.Bottom"/> and <see cref="Keep.Both"/> fail, and <see cref="Keep.All"/> returns
    /// every piece with this as a warning; the same shapes: <c>modeling.split-side-unknown</c>.
    /// </summary>
    public static DiagnosticCode SplitSideUnknown { get; } = new("modeling.split-side-unknown");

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
    /// build the roof such an outline makes. A shell of a taper whose inner wall's outline changes shape is refused with it too,
    /// carrying as its <see cref="DiagnosticValue.Limit"/> the thickness that keeps it (decision 2940). Also a warning on a
    /// tapered extrusion that is built (decision 2937): a hole, moved by the taper, meets the outer outline or another hole
    /// part way along, so past there it opens through the side; its <see cref="DiagnosticValue.Bound"/> is where they meet,
    /// with <c>sampled</c> where that was read from sampled points, and <c>face</c>.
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
    /// (decision 2934). Kerf lofts a profile with free-form sides (and lines and arcs whose draft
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
    /// <see cref="Selector.Tagged"/> step): no sub-shape of that kind carries it. The words say where the tag is instead (on
    /// vertices, not faces) or why it went (the step that left nothing of what had it, a curve <c>FindRegions</c> left out). The
    /// tag is the diagnostic's first id (<see cref="Diagnostic.Ids"/>): <c>modeling.tag-not-found</c>.
    /// </summary>
    public static DiagnosticCode TagNotFound { get; } = new("modeling.tag-not-found");

    /// <summary>
    /// An operation doesn't say for certain what became of something with a tag, so the tag isn't guessed at (decision
    /// 77002): <c>modeling.tag-unknown</c>. A warning on what the operation made, its ids the tags and its shapes the
    /// sub-shapes given that had them; and an error where the tag is asked for (<see cref="ModelShape.Tagged(string)"/>, the
    /// <see cref="Selector.Tagged"/> step), the tag its first id and what is known to have it its shapes. Tag what the
    /// operation made (<c>WithTag</c>) to find it again. Before 0.14 <c>TagNotCarried</c>, when no operation carried tags.
    /// </summary>
    public static DiagnosticCode TagUnknown { get; } = new("modeling.tag-unknown");

    /// <summary>
    /// A tag that must be on one vertex, edge or face is on two or more (<see cref="ModelShape.TaggedVertex(string)"/> and its
    /// kin): they are the diagnostic's shapes, the tag its first id, and their number its <c>matches</c> value:
    /// <c>modeling.tag-ambiguous</c>.
    /// </summary>
    public static DiagnosticCode TagAmbiguous { get; } = new("modeling.tag-ambiguous");

    /// <summary>
    /// A warning that an operation left nothing of what had a tag, so the tag is on nothing of the result: a tagged face cut
    /// away, an edge a fillet's neighbor took, a tagged curve <see cref="Operations.FindRegions(IShape, Frame3D?)"/> or
    /// <c>FillOutline</c> put in no face. A cut, a join or an intersection says so of the first object only, not of what it is
    /// cut by, joined with or intersected with. The tags are its ids and the sub-shapes given its shapes:
    /// <c>modeling.tag-lost</c>.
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
    /// <c>x</c>, <c>y</c>, <c>z</c>; the loop's edges are its shapes. Or its Coons patch or variational fill is shown to fold
    /// or to pass through itself (where: <c>x</c>, <c>y</c>, <c>z</c>), and no other surface was made. As a warning, of a
    /// patch that was made: its Coons patch turns back over itself without touching (<c>angle</c>, its normal's turn in
    /// degrees, and <c>distance</c>, how far over itself it lies, mm), or couldn't be shown not to fold, or is the older
    /// blend of the control points, as the exact one of the loop's arcs folds or passes through itself (<c>x</c>, <c>y</c>, <c>z</c>); or
    /// its fill comes within its tolerance of itself (<c>distance</c>, mm, at most): <c>modeling.patch-folds</c>.
    /// </summary>
    public static DiagnosticCode PatchFolds { get; } = new("modeling.patch-folds");

    /// <summary>
    /// A <see cref="Patch"/>'s surface strays from its boundary, or from a point asked, or inside from a far finer
    /// approximation of its plate, by more than its tolerance, at the finest the plate allows. Values <c>deviation</c> and
    /// <c>tolerance</c> (mm) and <c>edge</c> (from 1, in the order given) or <c>point</c>, or neither inside (the loop's
    /// edges its shapes, and with no <c>deviation</c> where the finer approximation couldn't be made); the edge is its
    /// shape: <c>modeling.patch-inexact</c>.
    /// </summary>
    public static DiagnosticCode PatchInexact { get; } = new("modeling.patch-inexact");

    /// <summary>
    /// A <see cref="Patch"/>'s plate surface isn't settled by its loop: asked tangent, built again from a finer sampling of
    /// the same boundary, its inside moves by more than half its tolerance, so its shape was set by the sampling; or, where
    /// nothing is asked tangent, built from the boundary bent a thousandth of the loop's size in a saddle, its inside moves
    /// more than 2.5 times as far, so the boundary's least part decides it; or the second plate couldn't be built, or is off
    /// its own boundary by more than that thousandth. Values <c>distance</c> (mm, the largest move), <c>limit</c> (mm) and
    /// <c>degree</c>, and <c>ratio</c> for the bend; the loop's edges are its shapes: <c>modeling.patch-unsettled</c>
    /// (decision 3322).
    /// </summary>
    public static DiagnosticCode PatchUnsettled { get; } = new("modeling.patch-unsettled");

    /// <summary>
    /// A <see cref="Patch"/>'s loop lies on a quadric, but which region of it is the patch is ambiguous: the faces asked
    /// tangent all round lie on one side of the loop along one edge and on the other along another; or, with nothing asked
    /// tangent, the loop divides the sphere it lies on into two regions of nearly one size (the smaller over nine tenths of
    /// the larger: a great circle, a tennis ball's seam). Anything else that keeps the quadric from being used leaves the
    /// loop to the Coons patch or the plate. Value <c>edge</c> (from 1, in the order given); the loop's edges are its
    /// shapes: <c>modeling.patch-region-ambiguous</c> (decisions 3323, 3324).
    /// </summary>
    public static DiagnosticCode PatchRegionAmbiguous { get; } = new("modeling.patch-region-ambiguous");

    /// <summary>
    /// A point asked of a <see cref="Patch"/> (<see cref="PatchOptions.Points"/>) lies outside its loop: the patch's surface
    /// passes through it only beyond the face's boundary. Values <c>point</c> (from 1) and <c>distance</c> (mm, from the
    /// face): <c>modeling.patch-point-outside</c>.
    /// </summary>
    public static DiagnosticCode PatchPointOutside { get; } = new("modeling.patch-point-outside");

    /// <summary>
    /// A <see cref="Patch"/> asked tangent to a face along an edge meets it at a larger angle than its angular tolerance;
    /// the message names the surface made (a plate surface, as a rule). Values <c>angle</c> and <c>tolerance</c> (degrees)
    /// and <c>edge</c> (from 1); the edge and the face are its shapes: <c>modeling.patch-not-tangent</c>.
    /// </summary>
    public static DiagnosticCode PatchNotTangent { get; } = new("modeling.patch-not-tangent");

    /// <summary>
    /// A <see cref="Patch"/> asked curvature continuous to a face along an edge (<see cref="PatchOptions.CurvatureTo"/>)
    /// doesn't bend as the face does there within its relative <see cref="PatchOptions.CurvatureTolerance"/>, measured densely
    /// along the edge (decision 3486); or no construction that can hold curvature takes the loop (the variational fill
    /// declined or refused it, the reason following, and the plate is never used for curvature). Values <c>error</c> and
    /// <c>tolerance</c> (relative), <c>edge</c> (from 1), <c>x</c>, <c>y</c>, <c>z</c> (the worst point, mm),
    /// <c>patch</c> and <c>face</c> (the two surfaces' normal curvatures across the edge there, 1/mm) where measured. Its
    /// shapes: where measured, the edge and the face; where no construction takes the loop, the loop's edges, and no face:
    /// <c>modeling.patch-not-curvature-continuous</c>.
    /// </summary>
    public static DiagnosticCode PatchNotCurvatureContinuous { get; } = new("modeling.patch-not-curvature-continuous");

    /// <summary>
    /// A corner of a <see cref="Patch"/>'s loop where no surface can be tangent as asked: <c>reason</c> 1, two edges asked
    /// tangent to two faces meet and the faces' tangent planes there differ (the top of a box asked tangent to its sides);
    /// <c>reason</c> 2, an edge asked tangent meets one that isn't, and that edge leaves the face's tangent plane there
    /// (decision 3328); <c>reason</c> 3, two edges asked curvature continuous meet and their faces bend differently
    /// there (a filleted box's corner asked curvature continuous to its fillets: each bends across the other's way);
    /// <c>reason</c> 4, an edge asked curvature continuous meets one that isn't, and that edge's curve bends out of the
    /// face's plane differently from the face along its way, or is asked tangent to another face that twists along its way
    /// differently from the face (decision 3488). Values <c>angle</c> (degrees, between the
    /// faces' normals, or the edge's way out of the plane; reasons 1 and 2), <c>error</c> (relative, the curvatures'
    /// difference by <c>ContinuityRule</c>; reasons 3 and 4), <c>corner</c> (from 1) and <c>reason</c>; the two edges are its shapes:
    /// <c>modeling.patch-corner-overconstrained</c>.
    /// </summary>
    public static DiagnosticCode PatchCornerOverconstrained { get; } = new("modeling.patch-corner-overconstrained");

    /// <summary>
    /// A face given to <see cref="PatchOptions.TangentTo"/> holds none of the loop's edges, or an edge of the loop lies on
    /// two of the faces: the face (and edge) are its shapes. As a warning, an edge along part of one of the face's edges,
    /// beside another matched to that face whole, couldn't be held as asked and was passed over (value <c>edge</c>, from 1,
    /// in the order given; the edge and the face its shapes). Then <c>angle</c> is how far, in degrees, the next edge leaves
    /// the face at the corner, to compare with <see cref="PatchOptions.AngularTolerance"/>, or, where the patch couldn't be
    /// made with the edge held, the largest crease left along it; and <c>error</c> is how differently, asked curvature
    /// continuous, the next edge bends from the face there, relative as <see cref="PatchOptions.CurvatureTolerance"/> is:
    /// <c>modeling.patch-tangent-face</c>.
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
    /// <c>modeling.patch-tolerance-raised</c>. On a plate with nothing asked tangent, whose response to its boundary is
    /// checked, also <c>inside</c> (mm): an estimate of how far inside the plate may be from the plate of the exact loop,
    /// 2.5 times (<c>ResponseLimit</c>) the deviation, as far as its response check shows, which may be more than the
    /// tolerance (decision 3325).
    /// </summary>
    public static DiagnosticCode PatchToleranceRaised { get; } = new("modeling.patch-tolerance-raised");

    /// <summary>
    /// A warning carried with a <see cref="Patch"/>'s refusal: the variational fill (<see cref="PatchConstruction.Variational"/>),
    /// first for loops of three and of five to eight sides, doesn't apply to this loop, and the plate was tried instead.
    /// The message says why: a corner nearly straight or turned right back, a reflex corner, corners whose kinds can't be
    /// compared, sides whose lengths make no polygon, a side whose curve over the domain can't be fitted, or a surface
    /// that pinches at a corner (decision 3327):
    /// <c>modeling.patch-fill-declined</c>.
    /// </summary>
    public static DiagnosticCode PatchFillDeclined { get; } = new("modeling.patch-fill-declined");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> don't close: sewn, they leave free edges,
    /// which are its shapes, their number its <c>count</c> value: <c>modeling.enclose-open</c>.
    /// </summary>
    public static DiagnosticCode EncloseOpen { get; } = new("modeling.enclose-open");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> close, but don't make one valid solid: a face
    /// was left out by the sewing, they sew into more than one shell, or the solid isn't valid. Its shapes are what was
    /// made: <c>modeling.enclose-invalid</c>.
    /// </summary>
    public static DiagnosticCode EncloseInvalid { get; } = new("modeling.enclose-invalid");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, sewn, have edges on more than two faces (a
    /// fin, or a face doubled), so they bound no one solid. Value <c>count</c>; the edges are its shapes:
    /// <c>modeling.enclose-not-manifold</c>.
    /// </summary>
    public static DiagnosticCode EncloseNotManifold { get; } = new("modeling.enclose-not-manifold");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> cross one another away from the edges they
    /// share (a roof pushed through the floor), so the solid would pass through itself, though the validity check passes it.
    /// The two faces are its shapes: <c>modeling.enclose-self-intersects</c>.
    /// </summary>
    public static DiagnosticCode EncloseSelfIntersects { get; } = new("modeling.enclose-self-intersects");

    /// <summary>
    /// The faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> close, but enclose no volume to speak of
    /// (under a millionth of their box's). Value <c>volume</c>: <c>modeling.enclose-no-volume</c>.
    /// </summary>
    public static DiagnosticCode EncloseNoVolume { get; } = new("modeling.enclose-no-volume");

    /// <summary>
    /// One opening of the faces given to <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, after its
    /// <see cref="EncloseOpen"/> failure, one for each (decision 3613): its loop of free edges its shape (a wire
    /// <see cref="Patch"/> can span; its edges where they don't close into one loop). Values <c>opening</c> (from 1),
    /// <c>edges</c>, and, where there is another opening, <c>gap</c> (mm, its largest distance from another opening's edges)
    /// and <c>x</c>, <c>y</c>, <c>z</c> (where): <c>modeling.enclose-opening</c>. An info.
    /// </summary>
    public static DiagnosticCode EncloseOpening { get; } = new("modeling.enclose-opening");

    /// <summary>
    /// The sewing of <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, <see cref="Operations.Sew"/>,
    /// <see cref="Operations.Openings"/>, or a sheet's 2D fillet, chamfer or <c>CutSheet</c> closed a gap between edges further apart than their own tolerances allow (the sum
    /// of the two largest), within the sewing tolerance (decision 3612). The sewn edges carry tolerances that cover it.
    /// Values <c>gap</c> (mm, the largest), <c>tolerance</c> (what the edges there allow), <c>count</c> (edges) and
    /// <c>x</c>, <c>y</c>, <c>z</c> (where); the sewn edges are its shapes: <c>modeling.sew-tolerance-raised</c> (decision 3617 measures it).
    /// A sewn edge lying further from its own faces than the tolerance the sewing gave it (its same-parameter deviation) has
    /// its tolerance raised to 1.1 times that, said even where no gap passed the edges' tolerances (<c>count</c> 0;
    /// decision 3713): values <c>raised</c> (how many), <c>along</c> (how many of those lie along their 3D curves within the
    /// sewing tolerance asked, their curves on a face tracing the same curves at another pace, raised past it rather than
    /// refused: decision 3632), <c>past-asked</c> (the largest raised tolerance over the one asked), <c>distance</c> (the largest deviation) and
    /// <c>raised-tolerance</c> (the largest raised to). A raised tolerance widens the fuzz of later Booleans near the edge:
    /// features smaller than about ten times it there may be lost.
    /// Where the faces were sewn a second time with edges fitted closer, a corner may keep a tolerance past the one asked,
    /// though its edges lie within it: said too, even alone (<c>count</c> and <c>raised</c> 0), with values
    /// <c>corner-tolerance</c> (the loosest corner's) and <c>asked</c> (the sewing tolerance), given only then.
    /// </summary>
    public static DiagnosticCode SewToleranceRaised { get; } = new("modeling.sew-tolerance-raised");

    /// <summary>
    /// The sewing of <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, <see cref="Operations.Sew"/>,
    /// <see cref="Operations.Openings"/> or a sheet's 2D fillet, chamfer or <c>CutSheet</c> made an edge further from its
    /// own faces than the tolerance it states, 1.1 times that deviation past the sewing tolerance asked (or too long to measure in full,
    /// <c>capped</c> 1), so no tolerance within what was asked states it, and the result is refused (decisions 3619,
    /// 3713); or the sewn shape, its tolerances raised, isn't valid. Values <c>distance</c> (the edge from its faces),
    /// <c>tolerance</c> (what it states), <c>gap</c> (what it closed), <c>x</c>, <c>y</c>, <c>z</c>; the edge and its faces are its shapes:
    /// <c>modeling.sew-inconsistent</c>.
    /// </summary>
    public static DiagnosticCode SewInconsistent { get; } = new("modeling.sew-inconsistent");

    // ---- Wireframe: reference points, splines through points, joined curves (decisions 3411 to 3416) ----

    /// <summary>
    /// A point that must be on a curve isn't (<see cref="ReferencePoints.Between(Edge, Point3D, Point3D, double)"/>'s ends):
    /// its distance is the value <c>distance</c>, and which one the value <c>which</c> (0 the first, 1 the second):
    /// <c>modeling.point-not-on-curve</c>.
    /// </summary>
    public static DiagnosticCode PointNotOnCurve { get; } = new("modeling.point-not-on-curve");

    /// <summary>
    /// A point that must be on a face isn't (a spline's <see cref="SplineTangent.TangentToFace"/> point): its distance is
    /// the value <c>distance</c>, the face the diagnostic's shape: <c>modeling.point-not-on-face</c>.
    /// </summary>
    public static DiagnosticCode PointNotOnFace { get; } = new("modeling.point-not-on-face");

    /// <summary>
    /// <see cref="ReferencePoints.OnFace(Face, double, double)"/>'s point is on the face's surface but outside the face
    /// (beyond its boundary, or in a hole): <c>modeling.point-outside-face</c>.
    /// </summary>
    public static DiagnosticCode PointOutsideFace { get; } = new("modeling.point-outside-face");

    /// <summary>
    /// <see cref="ReferencePoints.Intersection(Edge, Face)"/> found other than one crossing or touch and no stretch:
    /// <c>modeling.intersection-count</c>, with the values <c>crossings</c>, <c>touches</c> and <c>stretches</c> (decision
    /// 3229). <see cref="ReferencePoints.Intersections"/> gives them all. Also a <see cref="ProjectedCurve"/> or
    /// <see cref="SectionCurve"/> with no curve or several and no <c>Near</c> point to choose one, or two equally near it:
    /// the value <c>branches</c>, each branch among its shapes, after the inputs (decision 3720).
    /// </summary>
    public static DiagnosticCode IntersectionCount { get; } = new("modeling.intersection-count");

    /// <summary>
    /// A warning: a <see cref="ProjectedCurve"/> or <see cref="SectionCurve"/> isn't the true curve but a fit to it, measured
    /// within its tolerance: <c>modeling.curve-approximate</c>, with the values <c>deviation</c> (the largest distance
    /// measured from the true projection or section, in mm) and <c>tolerance</c> (decision 3721).
    /// </summary>
    public static DiagnosticCode CurveApproximate { get; } = new("modeling.curve-approximate");

    /// <summary>
    /// A warning: a <see cref="SectionCurve"/> of two faces was asked within a tolerance tighter than the section reaches (its
    /// accuracy is the kernel intersector's, about 6e-8 mm at 30 mm, and can't be raised), but is within the default the rule
    /// would apply (<see cref="ModelingTolerances.Curve"/>): given, as close as it reaches, not refused. Values
    /// <c>deviation</c>, <c>tolerance</c> (asked) and <c>default</c>, mm (decision 3703): <c>modeling.curve-tolerance-unmet</c>.
    /// </summary>
    public static DiagnosticCode CurveToleranceUnmet { get; } = new("modeling.curve-tolerance-unmet");

    /// <summary>
    /// A <see cref="ProjectedCurve"/> or <see cref="SectionCurve"/> couldn't be made within its tolerance: the fit, at its
    /// most points, or the section the kernel found, is measured further than the tolerance from the true curve:
    /// <c>modeling.curve-inexact</c>, with the values <c>deviation</c>, <c>tolerance</c>, <c>x</c>, <c>y</c>, <c>z</c>
    /// (where it is furthest) (decision 3721).
    /// </summary>
    public static DiagnosticCode CurveInexact { get; } = new("modeling.curve-inexact");

    /// <summary>
    /// A <see cref="ProjectedCurve"/> (or the two-view <see cref="SectionCurve.FromViews"/>) whose curve, projected, meets
    /// none of the faces anywhere along it, or only at points: <c>modeling.projection-misses</c>, with the value
    /// <c>touches</c>, the number of single points where it meets them (decision 3720).
    /// </summary>
    public static DiagnosticCode ProjectionMisses { get; } = new("modeling.projection-misses");

    /// <summary>
    /// A <see cref="SectionCurve"/> of two faces that only touch: at points, with no curve through them (the values
    /// <c>touches</c>, <c>x</c>, <c>y</c>, <c>z</c>, the first point), or along a curve where they are tangent, which the
    /// kernel's section doesn't give in closed form (the values <c>angle</c>, the largest angle between the faces along it,
    /// radians, and <c>x</c>, <c>y</c>, <c>z</c>), that lie on each other over an area (the values <c>overlap</c> 1 and
    /// <c>x</c>, <c>y</c>, <c>z</c>), or that meet so nearly tangent that where the curve lies can't be measured (the values
    /// <c>x</c>, <c>y</c>, <c>z</c>): <c>modeling.intersection-tangent</c> (decision 3722).
    /// </summary>
    public static DiagnosticCode IntersectionTangent { get; } = new("modeling.intersection-tangent");

    /// <summary>
    /// Two points of a spline in a row (or the last and first of a periodic one) are closer than
    /// <see cref="Constants.Tolerance"/>: the second's index is the value <c>point</c>, their distance <c>distance</c>:
    /// <c>modeling.spline-points-coincident</c>.
    /// </summary>
    public static DiagnosticCode SplinePointsCoincident { get; } = new("modeling.spline-points-coincident");

    /// <summary>
    /// The tangent conditions at a point of a spline can't hold together (two directions apart, a direction out of a plane
    /// asked, a smooth join against a condition already there): the point's index is the value <c>point</c>, the angle
    /// between them in radians <c>angle</c>: <c>modeling.spline-tangents-conflict</c>.
    /// </summary>
    public static DiagnosticCode SplineTangentsConflict { get; } = new("modeling.spline-tangents-conflict");

    /// <summary>
    /// A spline's plane condition leaves its tangent undefined: the curve would run square to the plane there, so no
    /// direction in the plane is the curve's. The point's index is the value <c>point</c>:
    /// <c>modeling.spline-tangent-undefined</c>.
    /// </summary>
    public static DiagnosticCode SplineTangentUndefined { get; } = new("modeling.spline-tangent-undefined");

    /// <summary>
    /// A join <see cref="Curve.Join(IEnumerable{BaseEdgeObject}, IEnumerable{int}?)"/> was asked to make smooth can't be:
    /// both neighbours are fixed (not splines it can bend) and turn by more than <see cref="Constants.AngularTolerance"/>,
    /// or the spline to bend has been changed by an operation since it was made. The join's index is the value
    /// <c>join</c>, the measured turn in radians <c>angle</c>: <c>modeling.join-not-smooth</c>.
    /// </summary>
    public static DiagnosticCode JoinNotSmooth { get; } = new("modeling.join-not-smooth");

    // ---- Bridge curves (decisions 3442 to 3447) ----

    /// <summary>
    /// A <see cref="BridgeCurve"/>'s end has no direction or curvature to continue: the curve's speed falls to nothing
    /// there (a Bézier whose control point sits on its end), or the point is a corner or a curvature break of the curve
    /// (a wire's joint, a B-spline's knot) for the continuity asked. Values <c>end</c> (0 the start, 1 the end), <c>x</c>,
    /// <c>y</c>, <c>z</c>, and at a break <c>angle</c> (radians), <c>curvature-error</c> or <c>rate-error</c> (relative). A closed
    /// edge's seam is such a point, its curve's two ends compared:
    /// <c>modeling.bridge-end-undefined</c>.
    /// </summary>
    public static DiagnosticCode BridgeEndUndefined { get; } = new("modeling.bridge-end-undefined");

    /// <summary>
    /// A <see cref="BridgeCurve"/>'s two ends are the same point (within <see cref="Constants.Tolerance"/>), so there is
    /// nothing to bridge. Values <c>distance</c>, <c>x</c>, <c>y</c>, <c>z</c>: <c>modeling.bridge-ends-coincide</c>.
    /// </summary>
    public static DiagnosticCode BridgeEndsCoincide { get; } = new("modeling.bridge-ends-coincide");

    /// <summary>
    /// A <see cref="BridgeEnd"/> at an end of an open curve, asked G1 or more, is flipped. There the bridge always leaves
    /// outward, carrying on from the curve; flipped, it would run back along it (a cusp). At a G0 end Flip is passed over,
    /// as direction means nothing there. Value <c>end</c>:
    /// <c>modeling.bridge-flip-at-end</c>.
    /// </summary>
    public static DiagnosticCode BridgeFlipAtEnd { get; } = new("modeling.bridge-flip-at-end");

    /// <summary>
    /// The bridge asked for would cross or touch itself, or stop and turn back (a cusp): it would meet its end conditions,
    /// but not as a curve anyone means. Lower a weight or move an end. Values <c>x</c>, <c>y</c>, <c>z</c> (where) and
    /// <c>t</c> (the bridge's parameter there, 0 to 1): <c>modeling.bridge-loops</c>.
    /// </summary>
    public static DiagnosticCode BridgeLoops { get; } = new("modeling.bridge-loops");

    /// <summary>
    /// The bridge, measured after it was built, misses the continuity asked at an end (by rounding on extreme input):
    /// values <c>end</c>, <c>continuity</c> (0 to 3), <c>gap</c> (mm), <c>angle</c> (radians), <c>curvature-error</c> and
    /// <c>rate-error</c> (relative) and <c>tolerance</c> of the one that failed: <c>modeling.bridge-not-continuous</c>.
    /// </summary>
    public static DiagnosticCode BridgeNotContinuous { get; } = new("modeling.bridge-not-continuous");

    /// <summary>
    /// A section and a rail of a <see cref="NetworkSurface"/> don't cross exactly once: they meet two or more times
    /// (within the applied tolerance), so which crossing the surface should pass through can't be told. Values
    /// <c>section</c> and <c>rail</c> (their places in the lists given, from 0; the message counts from 1), <c>count</c>,
    /// and <c>x</c>, <c>y</c>, <c>z</c> of the second crossing along the section: <c>modeling.network-not-grid</c>.
    /// </summary>
    public static DiagnosticCode NetworkNotGrid { get; } = new("modeling.network-not-grid");

    /// <summary>
    /// A section and a rail of a <see cref="NetworkSurface"/> don't meet: they come no closer than <c>gap</c>, more than
    /// a tenth of the applied tolerance (<c>limit</c>). Values <c>section</c>, <c>rail</c> (from 0), <c>gap</c>,
    /// <c>limit</c>, and <c>x</c>, <c>y</c>, <c>z</c> midway between their nearest points:
    /// <c>modeling.network-curves-miss</c>.
    /// </summary>
    public static DiagnosticCode NetworkCurvesMiss { get; } = new("modeling.network-curves-miss");

    /// <summary>
    /// A <see cref="NetworkSurface"/> isn't within its tolerance of its curves: built and measured further than it from a
    /// curve (values <c>section</c> or <c>rail</c>, from 0, <c>deviation</c>, <c>tolerance</c>, <c>x</c>, <c>y</c>,
    /// <c>z</c>; rational curves of mixed weights do this to an exact construction), or not buildable exactly at all.
    /// Where <see cref="NetworkFit.ExactElseApproximate"/> wasn't set, value <c>approximate</c> 1, and an
    /// approximation is built to say what it would give: <c>fitted</c>, its measured deviation, and the message says
    /// whether it would fold. Asked fitted within the tolerance (<see cref="NetworkFit.WithinTolerance"/>), a curve that
    /// can't be refitted within a quarter of it, or the fitted surface measured past it: value <c>fit</c> 1, with the
    /// curve, <c>deviation</c>, <c>tolerance</c> and the point: <c>modeling.network-inexact</c>.
    /// </summary>
    public static DiagnosticCode NetworkInexact { get; } = new("modeling.network-inexact");

    /// <summary>
    /// A warning: the <see cref="NetworkSurface"/> was fitted approximately (<see cref="NetworkFit.ExactElseApproximate"/>),
    /// or within its tolerance as asked (<see cref="NetworkFit.WithinTolerance"/>, value <c>fit</c> 1, else 0), not built
    /// exactly through its curves; it is within its tolerance of them, measured. Values <c>deviation</c>, <c>tolerance</c>
    /// and <c>fit</c>; and where the fit has more poles than the surface built exactly, <c>poles</c> and <c>exact</c>, the
    /// two counts, which the message gives too: <c>modeling.network-approximate</c>.
    /// </summary>
    public static DiagnosticCode NetworkApproximate { get; } = new("modeling.network-approximate");

    /// <summary>
    /// A warning: a cell of a <see cref="NetworkSurface"/> bulges from the Coons patch of its own four curves by more than
    /// a quarter of its diagonal, so the surface waves between its curves while meeting them (uneven spacing along the
    /// curves does this). Values <c>section</c> and <c>rail</c> (the cell's first section and rail, from 0; -1 where the
    /// cell is bounded there by the surface's own edge instead), <c>ripple</c> (the bulge over the diagonal),
    /// <c>bulge</c> (mm), <c>x</c>, <c>y</c>, <c>z</c>: <c>modeling.network-ripples</c>.
    /// </summary>
    public static DiagnosticCode NetworkRipples { get; } = new("modeling.network-ripples");

    /// <summary>
    /// A warning: a <see cref="NetworkSurface"/> built exactly was left with a crease of 0.003° or more between its curves,
    /// along one of them, where the curves across it cross it at different fractions of their lengths (decision 84103).
    /// Without it the surface is smooth there, or creased by less. A crease is left only where the smooth form can't be had:
    /// the message says why, and the value <c>reason</c> is one of these: 1, it would take over four times the poles; 2, it would
    /// bend much more sharply than the creased surface, or fold; 3, it couldn't be made (nor is
    /// one tried for an approximate surface), or failed a check that this one passes; 4, the
    /// crease is where arcs of 150° or more are made in pieces, which it can't take out; 5, a curve given turns a corner
    /// there, and the surface turns there by more than the corner does; 6, a family is closed. A corner that a curve given turns
    /// itself isn't one, nor a turn of up to half as much again as far as the curves either side. Other values: <c>angle</c> (degrees, the largest turn of its normal), <c>x</c>, <c>y</c>, <c>z</c>
    /// where, and <c>rail</c> or <c>section</c> the curve it runs along (from 0): <c>modeling.network-creased</c>. A creased
    /// face can't be thickened, hollowed or offset, and a fillet beside it can fail or be held to a smaller radius. The
    /// message says what may help for its reason. A fit (<see cref="NetworkFit.WithinTolerance"/>) leaves no crease, but through
    /// unevenly spaced crossings it can bend much more sharply between the curves. Provisional in 0.14: the code and its reasons
    /// may change.
    /// </summary>
    public static DiagnosticCode NetworkCreased { get; } = new("modeling.network-creased");

    /// <summary>
    /// A <see cref="NetworkSurface"/> folds (its normal turning back or vanishing) or crosses itself. Values <c>x</c>,
    /// <c>y</c>, <c>z</c> and, where it lies between curves that could be told, <c>section</c> and <c>rail</c> of the
    /// cell (from 0). Two sections, or two rails, that meet anywhere but at an end of both are refused with it before
    /// anything is built: values <c>section</c> or <c>rail</c> and <c>other</c> (the two, from 0), and the point where
    /// they first meet. Where every curve of the other family is closed, one pair that is the same curve throughout and
    /// lies on the closed curves' seam (the first and the last, closing the surface round) isn't refused:
    /// <c>modeling.network-folds</c>.
    /// </summary>
    public static DiagnosticCode NetworkFolds { get; } = new("modeling.network-folds");

    /// <summary>
    /// A <see cref="NetworkSurface"/> couldn't be proved free of folds and crossings (the kernel's
    /// <c>Surfaces.Folds</c>
    /// came back not proved): it may be sound, but it isn't built unproved. The message gives the proof's reason;
    /// values <c>x</c>, <c>y</c>, <c>z</c> where the proof says where: <c>modeling.network-not-proved</c>.
    /// </summary>
    public static DiagnosticCode NetworkNotProved { get; } = new("modeling.network-not-proved");

    /// <summary>
    /// A <see cref="NetworkSurface"/> would take more poles than 250,000: estimated before it is built from its curves'
    /// merged knot vectors (refused then only past twice the cap, as the estimate is rough), or counted after: values
    /// <c>poles</c> and <c>limit</c>:
    /// <c>modeling.network-too-complex</c>.
    /// </summary>
    public static DiagnosticCode NetworkTooComplex { get; } = new("modeling.network-too-complex");

    /// <summary>
    /// The kernel couldn't build a <see cref="NetworkSurface"/> through curves that passed the checks: values
    /// <c>stage</c> and <c>status</c>, the kernel's (<c>construction.gordon-failed</c>, kept beside it). Also where curves
    /// of one family meet at a tip: the exact construction failed there (or came out off its curves) and the fitted
    /// surface folds at the tip, with or without <see cref="NetworkFit.ExactElseApproximate"/>; values <c>tip</c> 1,
    /// <c>section</c> or <c>rail</c> and <c>other</c> (two of the curves meeting there, from 0), <c>x</c>, <c>y</c>,
    /// <c>z</c> (the tip): <c>modeling.network-failed</c>.
    /// </summary>
    public static DiagnosticCode NetworkFailed { get; } = new("modeling.network-failed");

    /// <summary>
    /// A <see cref="NetworkSurface"/> asked tangent or curvature continuous to faces at its boundary
    /// (<see cref="NetworkSurfaceOptions.TangentTo"/>, <see cref="NetworkSurfaceOptions.CurvatureTo"/>) couldn't be made
    /// so: the network isn't one the variational fill takes (closed, its boundary not four of its curves meeting at their
    /// ends), or the fill didn't meet what was asked. The message names the boundary curve, the point and the figure where
    /// there are some; values <c>section</c> or <c>rail</c> (from 0), <c>x</c>, <c>y</c>, <c>z</c>, and the fill's
    /// <c>angle</c>, <c>error</c>, <c>deviation</c> and <c>tolerance</c> as it gives them; the patch's own diagnostic is
    /// kept beside it (decision 3522): <c>modeling.network-not-continuous</c>.
    /// </summary>
    public static DiagnosticCode NetworkNotContinuous { get; } = new("modeling.network-not-continuous");

    /// <summary>
    /// A <see cref="NetworkSurface"/>'s closed curves of one family don't have their seams (where each starts and ends) in
    /// one place across the other family: one starts between, or on, other curves than the rest, so no surface parameter
    /// runs round them all alike. Values <c>section</c> or <c>rail</c> (the first closed curve out of line, from 0) and
    /// <c>other</c> (the first closed curve, from 0), and its start point (decision 3523):
    /// <c>modeling.network-seams-misaligned</c>.
    /// </summary>
    public static DiagnosticCode NetworkSeamsMisaligned { get; } = new("modeling.network-seams-misaligned");
    /// <summary>
    /// An info: an operation with no report to state it in was given no tolerance and applied its rule's default
    /// (<see cref="ModelingTolerances"/>), with values <c>tolerance</c> (mm) and <c>term</c> (the <see cref="ToleranceTerm"/>
    /// that set it, as its number; read both with <see cref="AppliedTolerance.From"/>), the message naming the sizes
    /// (decision 3702): <c>modeling.tolerance-applied</c>.
    /// </summary>
    public static DiagnosticCode ToleranceApplied { get; } = new("modeling.tolerance-applied");

    /// <summary>
    /// A warning: an operation given no tolerance applied a default over <see cref="ModelingTolerances.WarningThreshold"/>
    /// (1e-3 mm): the rules have no ceiling, so a large part's tolerance is large; details under it may be lost. Where the
    /// operation states the deviation its result reached (a patch, network, projected or section curve), only if that figure
    /// can't show the result held within the threshold: <see cref="FigureBasis.Measured"/> or surer and past it, or
    /// <see cref="FigureBasis.AtLeast"/> or less sure (decision 3725). Values <c>tolerance</c>, <c>term</c> (as
    /// <see cref="ToleranceApplied"/>), <c>threshold</c>, and <c>deviation</c> where a figure is stated (decision 3702):
    /// <c>modeling.tolerance-large</c>.
    /// </summary>
    public static DiagnosticCode ToleranceLarge { get; } = new("modeling.tolerance-large");

    /// <summary>
    /// An error: the result's assurance (<see cref="ShapeAssurance.Class"/>) is weaker than the options in force require
    /// (<see cref="AssuranceOptions.Require"/>), so it is refused rather than returned; values <c>class</c> and
    /// <c>required</c>, the <see cref="AssuranceClass"/> numbers (decision 3430): <c>modeling.assurance-below-required</c>.
    /// </summary>
    public static DiagnosticCode AssuranceBelowRequired { get; } = new("modeling.assurance-below-required");

    /// <summary>
    /// A warning of <see cref="ModelShape.Verify"/>: a figure stated about the shape understates what the audit found (a
    /// face further from its reference than stated, an edge proved or measured further from a face than its tolerance), so
    /// the class is Unverified; values <c>stated</c>, <c>found</c> (mm) and <c>proved</c> (1 where the excess is proved,
    /// 0 measured), the shapes the face, or for edges one warning naming every edge understated with the worst's values and
    /// <c>count</c> (decision 3432): <c>modeling.assurance-understated</c>.
    /// </summary>
    public static DiagnosticCode AssuranceUnderstated { get; } = new("modeling.assurance-understated");

    /// <summary>
    /// A warning of <see cref="ModelShape.Verify"/>: edges whose distance from their faces couldn't be proved within their
    /// tolerances (a near-tangent section, a surface the proof doesn't model, the proof's work budget spent) were measured
    /// instead, so they read Measured, not Proved, and so does the shape where they decide it; the message gives the reasons;
    /// values <c>edges</c> (how many) and <c>budget</c> (how many spent the budget) (decision 3432):
    /// <c>modeling.assurance-downgraded</c>.
    /// </summary>
    public static DiagnosticCode AssuranceDowngraded { get; } = new("modeling.assurance-downgraded");

    /// <summary>
    /// A warning of <see cref="ModelShape.Verify"/>: the shape isn't valid by the kernel's check (<c>IsValid</c>), so its
    /// assurance is Unverified whatever its figures say (decision 3432): <c>modeling.assurance-invalid</c>.
    /// </summary>
    public static DiagnosticCode AssuranceInvalid { get; } = new("modeling.assurance-invalid");
}
