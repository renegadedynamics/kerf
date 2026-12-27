// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Booleans;

/// <summary>The codes of Booleans: <c>boolean.*</c>, one property per code (design-rules 1, N7).</summary>
public static class BooleanDiagnostics
{
    /// <summary>A warning: the result is empty (a common of disjoint shapes): <c>boolean.empty-result</c>.</summary>
    public static DiagnosticCode EmptyResult { get; } = new("boolean.empty-result");

    /// <summary>The code of a failed Boolean whose report holds no error: <c>boolean.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("boolean.failed");

    /// <summary>
    /// An info (<see cref="Severity.Info"/>, decisions 3371 and 3373) where it closed them exactly (its value <c>exact</c> 1),
    /// or where gaps are left and every one is within tolerance (<c>gaps-left</c> more than 0 and
    /// <c>gaps-left-within-tolerance</c> equal to it), else a warning: the first result's faces had more gaps in their boundaries inside a vertex's tolerance than its inputs', so
    /// it was made again with its crossings held apart, up to four ways, each checked and measured, which is slow; the message
    /// says how many gaps, and whether one of those ways closed them or the first result stands (decision 3022):
    /// <c>boolean.made-again-closed</c>. A face crossed almost tangentially, as a thin feature grazing a curved face, is the
    /// usual cause. Its values (decision 3088): <c>exact</c>, 1 where one of those ways is the result and its faces have no
    /// gap at all (made from the inputs as given, or with their spheres turned where <c>boolean.retried-with-spheres-turned</c>
    /// says so, valid, checked, with the first's volume and area to 1e-6: as sure as a Boolean never made again), else 0
    /// (the first stands, or gaps remain); <c>gaps</c>, the first result's gaps; <c>input-gaps</c>, its inputs';
    /// <c>gaps-left</c>, the result's; <c>gaps-left-within-tolerance</c>, equal to <c>gaps-left</c> where each gap left is no
    /// longer than a tenth of its vertex's tolerance and the result passes the exact check, else 0 (decision 3365). Of the Boolean as made here: a caller that makes it again may carry more than one.
    /// </summary>
    public static DiagnosticCode MadeAgainClosed { get; } = new("boolean.made-again-closed");

    /// <summary>
    /// An error: an object's face and a tool's, each of a closed solid, cross at an angle inside both, and the result as made
    /// has no edge there that its faces meet along, so a piece of it is missing or it isn't divided (decisions 3342 and 84802):
    /// <c>boolean.section-edge-lost</c>. Where two solids' boundaries cross so, a common, a cut, a fuse, a split and a partition
    /// each have their boundary along the crossing; an unchecked section fails so where its curve stops while the faces go on
    /// crossing. The message names
    /// the faces and the point; its value <c>edges</c> is how many such edges are missing. Run whether or not the result is
    /// checked, as no later step can: the crossings are the operation's own. A crossing a hair from a vertex of a face crossed
    /// almost tangentially is the usual cause, as a thin shell's rim met by a box's top tilted 0.001 degree a hair from its seam.
    /// </summary>
    public static DiagnosticCode SectionEdgeLost { get; } = new("boolean.section-edge-lost");

    /// <summary>
    /// A warning: two faces cross where the result has no edge that divides it, as for <see cref="SectionEdgeLost"/>, but no
    /// points about the crossing could be found that show whether it is wrong (decision 84802):
    /// <c>boolean.section-edge-undecided</c>. The message names the faces and the point.
    /// </summary>
    public static DiagnosticCode SectionEdgeUndecided { get; } = new("boolean.section-edge-undecided");

    /// <summary>
    /// An error: a section of faces one of which isn't elementary (a B-spline, Bezier, offset, extruded or revolved surface)
    /// is proved incomplete near a tangential contact, carrying the section as made (decision 3359):
    /// <c>boolean.section-contact-missed</c>. The faces were found within their tolerances of each other, their normals
    /// parallel, inside both and clear of their edges, at a point that no edge or vertex of the section comes near, so a curve
    /// or a point of the section is missing there.
    /// Kerf doesn't yet trace a tangential contact on such faces: a NURBS cylinder lying on a plane came back as the two ends
    /// of its line of contact, a paraboloid touching a plane at its apex as nothing. The message names the point; its value
    /// <c>contacts</c> is how many pairs of faces were found to touch so.
    /// </summary>
    public static DiagnosticCode SectionContactMissed { get; } = new("boolean.section-contact-missed");

    /// <summary>
    /// An error: a curve of the section of two elementary faces is off their intersection, carrying the section as made
    /// (decision 3717): <c>boolean.section-curve-off</c>. Its points, taken to the intersection of the surfaces' own
    /// equations, move by more than 0.2% of its length, though it lies within its tolerance of both faces: where the faces
    /// are near tangent, as a loop a hair wide where a ball sinks into a cylinder by 1e-8, any curve between them is within
    /// tolerance of both, and the approximation's was 35% too long.
    /// </summary>
    public static DiagnosticCode SectionCurveOff { get; } = new("boolean.section-curve-off");

    /// <summary>A warning: the result wasn't simplified, as merging its faces would have moved its boundary; it is the result as
    /// made, which the check judged (decision 2823): <c>boolean.not-simplified</c>.</summary>
    public static DiagnosticCode NotSimplified { get; } = new("boolean.not-simplified");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with a fuzzy value, which the message
    /// names: <c>boolean.retried-with-fuzzy-tolerance</c>.</summary>
    public static DiagnosticCode RetriedWithFuzzyTolerance { get; } = new("boolean.retried-with-fuzzy-tolerance");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with its inputs the other way round: <c>boolean.retried-with-inputs-swapped</c>.</summary>
    public static DiagnosticCode RetriedWithInputsSwapped { get; } = new("boolean.retried-with-inputs-swapped");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with each crossing near a vertex given a
    /// vertex of its own, where OCCT grows the one over them: <c>boolean.retried-with-separate-crossing-vertices</c>.</summary>
    public static DiagnosticCode RetriedWithSeparateCrossingVertices { get; } = new("boolean.retried-with-separate-crossing-vertices");

    /// <summary>A warning: this result was made with the inputs' spheres turned, their poles and seams away from where the inputs
    /// cross, the same solids, as the first attempt was wrong or its tolerance grew over a pole (decision 2820). The result's
    /// spherical faces have new seams and poles, so its edges and vertices on them differ from the inputs': an edge a caller
    /// chose may come back split where a new seam crosses it, and the old seams and poles are gone (removed in the history):
    /// <c>boolean.retried-with-spheres-turned</c>.</summary>
    public static DiagnosticCode RetriedWithSpheresTurned { get; } = new("boolean.retried-with-spheres-turned");

    /// <summary>A warning: the first attempt was wrong, and this result was made with the seams of the inputs' curved faces moved
    /// away from where the inputs cross, the same solids (decision 87401). The result's curved faces have new seams, so its edges
    /// and vertices on them differ from the inputs', an edge may come back split where a new seam crosses it, and each old seam's
    /// image in the history is the new one: <c>boolean.retried-with-seams-turned</c>.</summary>
    public static DiagnosticCode RetriedWithSeamsTurned { get; } = new("boolean.retried-with-seams-turned");

    /// <summary>A warning: the first attempt, with all of its tools at once, was wrong, and this result was made with them one
    /// group after another (decision 87402): <c>boolean.retried-one-after-another</c>.</summary>
    public static DiagnosticCode RetriedOneAfterAnother { get; } = new("boolean.retried-one-after-another");

    /// <summary>A warning: an attempt at this Boolean met a curve that runs round a surface many times over and was stopped, and
    /// the result, made without it, was found right at points of the inputs, with no tolerance grown enough to hide a part of
    /// them; one that can't be shown so fails instead (decision 86705):
    /// <c>boolean.curve-ran-away</c>.</summary>
    public static DiagnosticCode CurveRanAway { get; } = new("boolean.curve-ran-away");

    /// <summary>A warning: the result's edges' tolerance grew far past its inputs' (decision 2955), so its faces meet, and its volume
    /// and area are sure, only to within that tolerance; the message names both: <c>boolean.tolerance-grown</c>. Inputs nearly
    /// coincident, as spheres 1e-3 apart (OCCT #1766), make such results. Or points beside such an edge or vertex say the result is
    /// wrong, by too little beside what the operation changes to refuse it, and the message says by about what volume (decision 87407).</summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("boolean.tolerance-grown");

    /// <summary>
    /// A warning: an input's tolerance is loose beside the smallest input solid, so the result may be wrong anywhere within ten
    /// times that tolerance of the inputs' surfaces, and the check of it can't see an error that close (decision 3147):
    /// <c>boolean.loose-input</c>. A fuse, cut, common or section says it (a split or partition doesn't), checked or not, where ten times the inputs' largest tolerance, the depth the
    /// check's points must lie inside a solid, passes a thousandth of the cube root of the smallest input solid's box, the
    /// depth it asks of a sound input. Its values: <c>tolerance</c>, the inputs' largest, and <c>size</c>, that cube root. A
    /// shell whose edges were 0.83 loose, with walls 0.5 thick, took a common 71 short of nothing as right (decision 3145).
    /// </summary>
    public static DiagnosticCode LooseInput { get; } = new("boolean.loose-input");

    /// <summary>An error: a check of a Boolean's volumes that passed, carrying nothing (internal to the check, never returned): <c>boolean.passed</c>.</summary>
    public static DiagnosticCode Passed { get; } = new("boolean.passed");
}
