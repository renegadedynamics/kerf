// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Fillets;

/// <summary>The codes of fillets and chamfers: <c>fillet.*</c>, one property per code (design-rules 1, N7).</summary>
public static class FilletDiagnostics
{
    /// <summary>The fillet or chamfer failed without saying why: <c>fillet.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("fillet.failed");

    /// <summary>
    /// The notice, in a 2D fillet's or chamfer's failure, that a step after the size asked (a larger size tried, the
    /// corner built alone, the face read for a sliver) met a fault: <c>fillet.interrupted-by-fault</c>, saying what was being tried
    /// and where, the corner its shape; the fault's own <c>kerf.engine-fault</c> entries follow it. Its own code, so that a
    /// caller counting faults counts the fault once (decision 2884, round 10).
    /// </summary>
    public static DiagnosticCode InterruptedByFault { get; } = new("fillet.interrupted-by-fault");

    /// <summary>
    /// A 2D fillet's or chamfer's size within <see cref="Tolerances.Linear"/> (1e-7) of using an edge up, short of it or
    /// past it: it would leave a piece of the edge shorter than the tolerance, or end, or overlap the fillet or chamfer at
    /// the edge's other end, by less than it: <c>fillet.leaves-sliver</c>, with the edge or edges. The message names the
    /// edge by its ends and says which, and by how much (decision 2884).
    /// </summary>
    public static DiagnosticCode LeavesSliver { get; } = new("fillet.leaves-sliver");

    /// <summary>
    /// An edge asked for would be left as it is: the fillet's or chamfer's algorithm made nothing of it, though it isn't smooth, as
    /// where it doesn't lie between two faces of the shape (decision 2972): <c>fillet.not-rounded</c>. The
    /// diagnostic's shapes are those edges. An edge with nothing to round, smooth between its faces (stored G1 or more, or tangent
    /// within 1e-6 radians, or for a fillet of radius r within √(8e-7/r), where its fillet would differ from the corner by under
    /// 1e-7) or degenerate, is left out without a word, as the shape there is already what was asked.
    /// </summary>
    public static DiagnosticCode NotRounded { get; } = new("fillet.not-rounded");

    /// <summary>
    /// A warning: where four or more edges meet at a corner and the fillet has no exact shape for it, the corner is filled with a smooth
    /// patch that isn't held to the radius (decision 87301): <c>fillet.corner-patched</c>, one for each such corner whose patch is more than a hundredth
    /// of the radius off what the rolling ball leaves, or stands where a mitre should (decision 87309). The message names the corner and says how far
    /// off it is; the values <c>off</c> and <c>radius</c> hold the figures, and the diagnostic's shapes are the corner's vertex, then the edges asked
    /// that meet there. Also at a corner of three edges where the mitre of two rounds wasn't found (decision 195901),
    /// or whose patch is between a twentieth and a tenth of the radius off and nothing better can be built (decision 95903); further off the fillet is refused.
    /// Also where two edges held as splines, as a loft's, meet round a re-entrant corner and are mitred, though the ball
    /// would turn on the corner (decision 87311): that one has no <c>off</c>. And at a corner of any number of edges where rounds meet of which one
    /// or more changes its radius, and the patch's edges are more than a hundredth of the radius off the faces beside them (decision 81123).
    /// And, for a fillet or a chamfer, at a corner where convex and concave edges of those asked end together, another sharp edge isn't among
    /// them, and the concave ones couldn't be blended over the convex ones (decisions 95101 and 95102): the message says how the exact corner can be had, and there is no <c>off</c>.
    /// </summary>
    public static DiagnosticCode CornerPatched { get; } = new("fillet.corner-patched");

    /// <summary>
    /// The result passes the validity check with two of its edges crossing, so the fillet or chamfer's surfaces run through
    /// each other (OCCT #1570; decision 2123): <c>fillet.self-intersecting</c>. The failure carries the result and names the
    /// edges; the message says where they cross. Also where a face it made passes through another part of the solid, crossing an edge
    /// (decision 3175) or, with no edge there, the middle of a face (decision 88711): the shapes are then the two that cross.
    /// </summary>
    public static DiagnosticCode SelfIntersecting { get; } = new("fillet.self-intersecting");

    /// <summary>
    /// An error: the algorithm's fillet or chamfer isn't the edge's round (or chamfer) beside something it ran into, and the round
    /// couldn't be cut and checked in its place: <c>fillet.off-round</c>. Either its surface leaves the round, as its ball came to
    /// rest on the edge of something beside the edge, such as a hole's rim in a face (decision 3177), or it
    /// removed a feature beside the edge that the round doesn't wholly take, such as a hole or a bore (decision 3189). The message says which, and names the edge.
    /// </summary>
    public static DiagnosticCode OffRound { get; } = new("fillet.off-round");

    /// <summary>
    /// An error: the section asked (<see cref="FilletSection.Curvature"/>) isn't built on these edges, as where two of them meet at a corner, an edge runs on
    /// tangentially into another, a radius varies, a face beside an edge is neither flat nor a cylinder, or something else of the part stands
    /// in the round's way: <c>fillet.section-not-built</c>. The message says which, and whether the circular round was made on the way.
    /// </summary>
    public static DiagnosticCode SectionNotBuilt { get; } = new("fillet.section-not-built");

    /// <summary>
    /// An error: a chamfer's faces came out off the lengths asked from their edges by more than its tolerance (a share of the
    /// length, and the edge's tolerance), and built again along guides kept to the edges they were off too, or that build
    /// failed: <c>fillet.off-distance</c>. ChFi3d keeps a chamfer's length from a guide it makes smooth by moving it off the
    /// edge, by more where the edge's curve is a rational one unevenly parametrized (decision 3456).
    /// </summary>
    public static DiagnosticCode OffDistance { get; } = new("fillet.off-distance");

    /// <summary>
    /// A warning: the fillet or chamfer is wider than a wall of the part beside its edge, and cuts through it into the space
    /// behind (decision 3179): <c>fillet.through-wall</c>. The result is the edge's round (or chamfer)
    /// cut as if that space came after it; a smaller size keeps the wall closed. The message names the edges.
    /// </summary>
    public static DiagnosticCode ThroughWall { get; } = new("fillet.through-wall");

    /// <summary>
    /// A warning: the fillet or chamfer is wider than a face beside its edge, and runs past the face's end, where the face meets
    /// the next one at a convex edge (decision 3183): <c>fillet.past-face-end</c>. The result is the
    /// edge's round (or chamfer) as if the face went on, cut where the part is: it meets the faces past that end at an edge, not
    /// tangent, and the face it runs past is gone where it ran past. Past both faces' ends at the same place along the edge, the
    /// same, as if both went on, and the message says it runs past both (decision 3607). A chamfer has it wherever a face beside
    /// its edge is too narrow for it, also where a hole or a slot takes more than half of its contact there or a step
    /// in the part cuts it short at the edge's end; past a concave edge, as at a wall or a pocket's floor, it isn't built (decisions 89621, 89622 and 89624).
    /// Edges, faces and modes that aren't judged have no such warning; decision 89621 lists them. The message names the
    /// edges, for a chamfer also the face and from where to where it runs out, and its <see cref="DiagnosticValue.Limit"/> is the largest size that keeps the face (past both, both faces), where
    /// that's known: where a face's far edge doesn't run along the edge, the least width found is said instead.
    /// </summary>
    public static DiagnosticCode PastFaceEnd { get; } = new("fillet.past-face-end");

    /// <summary>
    /// A warning: the blend runs on past the end of its edge: <c>fillet.past-edge-end</c>. A chamfer, into (or, on a concave edge, out past) a
    /// wall the edge ends at, where it should stop and can't be stopped yet (decision 87802): the message gives the point the edge ends at and
    /// how far past the wall the chamfer goes, and the shapes are the edge and the walls. Any blend, over something there, as the
    /// lower part of a step, a lug flush with a face beside the edge or the far side of a notch, where it takes its corner too, or fills over it in
    /// an inside edge (decisions 81121, 81124 and 88401), or behind a notch into the rest of its edge (95008): the shapes are the edges asked and a face or edge of what it went over, and a smaller size may keep
    /// clear of it.
    /// </summary>
    public static DiagnosticCode PastEdgeEnd { get; } = new("fillet.past-edge-end");

    /// <summary>
    /// Information: a fillet of an inside edge reaches over the mouth of a hole or pocket in a face beside it, and its ball came to rest on the rim (decisions
    /// 86105 and 95007): <c>fillet.rests-on-rim</c>. The result is the round of that ball, and fills less at the mouth than rounding the edge first and
    /// cutting the hollow afterwards would. The shapes are the edges of the rim.
    /// </summary>
    public static DiagnosticCode RestsOnRim { get; } = new("fillet.rests-on-rim");

    /// <summary>
    /// A warning: the fillet or chamfer runs on over a sharp join, of 0.01 radians (0.57 degrees) or more, into edges that weren't asked for
    /// (decision 95006): <c>fillet.runs-on</c>. A blend goes on along a chain of edges while the faces beside them meet within 0.1 radians. The message
    /// gives each join's angle and place, or, of more than four, their number, the sharpest angle and the nearest place, once for the chain; the
    /// shapes are the edges it runs on into, the nearest first. Asking for them too gives the same result without the warning. A chain that is smooth to within 0.01 radians is one edge in pieces, and nothing is said.
    /// </summary>
    public static DiagnosticCode RunsOn { get; } = new("fillet.runs-on");

    /// <summary>
    /// A warning: the fillet or chamfer of an arc runs on straight past the arc's end, along its tangent, where it should go on round the arc's axis to
    /// the face the arc ends at, so its shape there is off, nearly always by leaving material (decision 195501): <c>fillet.past-arc-end</c>. It comes up
    /// where the arc meets a wall at a slant. Where the size reaches the depth of a cut the arc ends at, as a shaft's flat or a bore's keyway, the blend is
    /// built right instead (decision 95502), and this comes up only where that can't be done, as for a round of another surface form, or beside a rib on the cut. The material left can be
    /// most of what the blend should take. The message gives the end; the shape is the arc. A size below that depth, or blending the edge before making the cut
    /// or adding the wall, gives the right shape. Not asked where another edge blended meets the arc's end, nor of radii that vary along an edge, and it can miss a chamfer of a ball's or a
    /// ring's rim.
    /// </summary>
    public static DiagnosticCode PastArcEnd { get; } = new("fillet.past-arc-end");

    /// <summary>An error: the size of a 2D fillet or chamfer at a corner couldn't be computed (no arc or line of that size
    /// touches both edges there): <c>fillet.size-not-computed</c>.</summary>
    public static DiagnosticCode SizeNotComputed { get; } = new("fillet.size-not-computed");

    /// <summary>
    /// The chamfer failed where it runs on, along edges tangent to those asked, to a vertex where the faces beside it meet
    /// smoothly, every other edge there between faces tangent to each other, as where vertical edges run up into the miter
    /// between two fillets (unit 16D; decision 2467): <c>fillet.tangent-end</c>. Such a chamfer can't be ended there, so
    /// another length is unlikely to help; chamfering before filleting can. The message names the first vertex and how many
    /// more; the diagnostic's shapes are the edges asked whose chamfer runs on. ChFi3d's own failure follows it.
    /// Also a fillet or chamfer of convex and concave edges that end together where a face beside them runs smoothly into
    /// a round wall, as a bar's top edge and the foot of a boss as wide as the bar, where what it is there couldn't be built:
    /// the message says to do the convex edges first where that builds (decision 88703).
    /// </summary>
    public static DiagnosticCode TangentEnd { get; } = new("fillet.tangent-end");

    /// <summary>
    /// ChFi3d couldn't build the chamfer, and Kerf's own construction, which carries the chamfer faces on until they meet
    /// (or builds a rolling-ball chamfer from its fillet), spent its work budget before it finished (decision 3697):
    /// <c>fillet.work-limit-reached</c>, its values <c>steps</c> (taken, or what one long search for where two
    /// edges meet was worth, decision 95857) and <c>work-limit</c> (the budget, in steps). The
    /// message names the budget and <see cref="ChamferOptions.WorkLimitScale"/>, which raises it. ChFi3d's own failure follows
    /// it among the diagnostics. It replaces <c>fillet.timed-out</c>: there is no time limit (decision 3695).
    /// </summary>
    public static DiagnosticCode WorkLimitReached { get; } = new("fillet.work-limit-reached");

    /// <summary>
    /// The size doesn't fit: more than the width of a face beside a straight or circular edge, or just that, where this case
    /// can't yet be built, or past the ends of both faces beside an edge at the same place along it where that isn't built (decision 3607): <c>fillet.too-large</c>. It names the edges that don't fit, and carries the most that fits as its
    /// <see cref="DiagnosticValue.Limit"/> value where the message gives it (a size above it can't fit; one at it may not
    /// be buildable either, as <c>FindMaximumFilletRadius</c> finds).
    /// </summary>
    public static DiagnosticCode TooLarge { get; } = new("fillet.too-large");

    /// <summary>
    /// An error: the fillet or chamfer reaches a feature on a face beside its edges, a pin or boss standing on it or a pocket or
    /// hole sunk in it, and there's no answer with the feature in place, or none could be built (decision 86101):
    /// <c>fillet.reaches-feature</c>. The message names the feature by a point of its foot and says under which size it keeps clear of
    /// it, its <see cref="DiagnosticValue.Limit"/>, where the faces are planes or square to one another; the diagnostic's
    /// shapes are the edges asked, then the feature's faces. A fillet over that size still builds where its ball can rest against
    /// the foot of what stands there (decision 86105): the limit is the size that is clear, not the largest that builds.
    /// It's a warning where the blend is built and has only filled in, or taken away, a sliver of what is beside it: no more than a hundredth of a per cent of the volume
    /// it changes (decision 88404).
    /// </summary>
    public static DiagnosticCode ReachesFeature { get; } = new("fillet.reaches-feature");

    /// <summary>
    /// A 2D fillet's radius or chamfer's distance is too small to build at a corner: <c>fillet.too-small</c>, with the
    /// corner. Judged on what was built: an edge it makes or cuts back shorter than <see cref="Tolerances.Linear"/>
    /// (1e-7), or OCCT's builder failing at the corner or the face not valid where a larger size is then shown to build
    /// there. The message names the corner by its point and, where one was built, a size shown to build there (decision
    /// 2884).
    /// </summary>
    public static DiagnosticCode TooSmall { get; } = new("fillet.too-small");

    /// <summary>An error: the fillet's or chamfer's surfaces couldn't be connected at a vertex, or a 2D fillet's or chamfer's
    /// vertex isn't a corner of the face between two of its edges (a corner given twice): <c>fillet.connection-error</c>.</summary>
    public static DiagnosticCode ConnectionError { get; } = new("fillet.connection-error");

    /// <summary>A warning: the surface of a fillet of changing radius has a crease where the rolling ball's path has a corner: <c>fillet.creased</c>.</summary>
    public static DiagnosticCode Creased { get; } = new("fillet.creased");

    /// <summary>An error: edges of one chain of tangent edges were given different radius laws, or a law and a constant radius: a
    /// law runs along the whole chain: <c>fillet.conflicting-radii</c>.</summary>
    public static DiagnosticCode ConflictingRadii { get; } = new("fillet.conflicting-radii");

    /// <summary>An error: a radius law on a closed chain of tangent edges ends at another radius than it starts at, where the
    /// chain comes back to the same point: <c>fillet.law-not-closed</c>.</summary>
    public static DiagnosticCode LawNotClosed { get; } = new("fillet.law-not-closed");

    /// <summary>A warning: a radius asked to taper (<see cref="RadiusLaw.TaperToFit"/>) doesn't fit all along its chain of tangent
    /// edges, and was made smaller where it doesn't: <c>fillet.tapered-to-fit</c>. The message says where along the chain and how
    /// small it gets, its values <c>smallest-radius</c> and <c>position</c>.</summary>
    public static DiagnosticCode TaperedToFit { get; } = new("fillet.tapered-to-fit");

    /// <summary>
    /// An information: how far a round of varying radius is from the surface its ball sweeps, measured on its faces against balls
    /// solved apart from its construction: <c>fillet.round-measured</c>. Its shapes are the round's faces, and its value
    /// <c>deviation</c> the largest distance found (<see cref="Kerf.FigureBasis.Measured"/>); for a round sized by its width
    /// (<see cref="RadiusLaw.ChordWidth"/>) <c>width-deviation</c> is how far that is from the width asked, at most.
    /// For a curvature-continuous round (<see cref="FilletSection.Curvature"/>), always stated, the distance is from its section swept along
    /// the edge, and <c>curvature-deviation</c> the largest difference between its curvature and the faces' across its two joins, in 1/mm.
    /// </summary>
    public static DiagnosticCode RoundMeasured { get; } = new("fillet.round-measured");

    /// <summary>An error: no starting point was found for the fillet's surface: <c>fillet.no-starting-solution</c>.</summary>
    public static DiagnosticCode NoStartingSolution { get; } = new("fillet.no-starting-solution");

    /// <summary>An error: the fillet's radius is changing where the path of the rolling ball's center has a corner (where its edges' curvature jumps, where the ball comes to rest on an edge or leaves it, or where the radius's rate of change jumps): the surface the ball sweeps has a piece of the ball or a crease there, which couldn't be built: <c>fillet.radius-changes-at-a-corner</c>.</summary>
    public static DiagnosticCode RadiusChangesAtACorner { get; } = new("fillet.radius-changes-at-a-corner");

    /// <summary>An error: a 2D fillet or chamfer was asked on a face that isn't planar: <c>fillet.not-planar</c>.</summary>
    public static DiagnosticCode NotPlanar { get; } = new("fillet.not-planar");

    /// <summary>An error: a 2D fillet or chamfer was asked with no face: <c>fillet.no-face</c>.</summary>
    public static DiagnosticCode NoFace { get; } = new("fillet.no-face");

    /// <summary>An error: the edges at a 2D corner meet tangent to each other, so there is no corner to round or cut:
    /// <c>fillet.tangency-error</c>.</summary>
    public static DiagnosticCode TangencyError { get; } = new("fillet.tangency-error");

    /// <summary>An error: a 2D fillet or chamfer at a corner where an edge is neither a line nor a circular arc, or is a
    /// fillet or chamfer already (OCCT's <c>ChFi2d_NotAuthorized</c>): <c>fillet.unsupported-edge</c>.</summary>
    public static DiagnosticCode UnsupportedEdge { get; } = new("fillet.unsupported-edge");

    /// <summary>An error: the fillet's surface would be twisted: <c>fillet.twisted-surface</c>.</summary>
    public static DiagnosticCode TwistedSurface { get; } = new("fillet.twisted-surface");

    /// <summary>An error: the fillet's surface couldn't be followed along the edges: <c>fillet.walking-failed</c>.</summary>
    public static DiagnosticCode WalkingFailed { get; } = new("fillet.walking-failed");
}
