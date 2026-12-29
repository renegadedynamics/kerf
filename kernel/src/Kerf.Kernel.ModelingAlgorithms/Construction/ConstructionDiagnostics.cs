// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>The codes of construction: primitives, shapes from parts, sweeps, lofts and fills: <c>construction.*</c>, one property per code (design-rules 1, N7).</summary>
public static class ConstructionDiagnostics
{
    /// <summary>Some edges' 3D curves couldn't be computed from their curves on faces: <c>construction.curves-3d-incomplete</c>.</summary>
    public static DiagnosticCode Curves3DIncomplete { get; } = new("construction.curves-3d-incomplete");

    /// <summary>An edge's curve on a surface strays from its 3D curve past the edge's tolerance (<c>Edge.FromCurves</c>):
    /// <c>construction.curves-apart</c>, with the distance found as its value <c>largest</c>.</summary>
    public static DiagnosticCode CurvesApart { get; } = new("construction.curves-apart");

    /// <summary>A primitive the engine couldn't build: <c>construction.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("construction.failed");

    /// <summary>
    /// A sheet's edge that can't be moved out along its face's surface (<see cref="SurfaceExtend.ExtendSheet"/>): it isn't free, the
    /// surface has no lines of one length across it, the distance leaves the surface's range (the most that fits is the value
    /// <c>limit</c>), or the sheet would meet itself: <c>construction.extend-failed</c>.
    /// </summary>
    public static DiagnosticCode ExtendFailed { get; } = new("construction.extend-failed");

    /// <summary>
    /// A face whose holes can't be filled along its surface (<see cref="SurfaceExtend.UntrimFace"/>): it has none, another face uses
    /// a hole's edges, or the filled face would meet itself or another: <c>construction.untrim-failed</c>.
    /// </summary>
    public static DiagnosticCode UntrimFailed { get; } = new("construction.untrim-failed");

    /// <summary>A filling the engine couldn't build: <c>construction.fill-failed</c>.</summary>
    public static DiagnosticCode FillFailed { get; } = new("construction.fill-failed");

    /// <summary>
    /// A warning on a filling (<see cref="Surfaces.Fill"/>) whose face strays from a bounding edge further than its
    /// <see cref="FillOptions.Tolerance3D"/>: <c>construction.fill-inexact</c>, its values <c>deviation</c> (the largest
    /// distance, at one parameter, between the edge's curve and the face's surface along the edge's curve on it, which the
    /// edge's tolerance was raised to cover), <c>tolerance</c> and <c>edge</c> (the constraint's place, from 1), the edge
    /// among its shapes. A plate surface passes through its constraints only at the points it samples on them, and its
    /// approximation only within what its degree and segments allow; the edges' tolerances grow to cover the rest, and
    /// later Booleans work to them, so the growth is said (decision 3311).
    /// </summary>
    public static DiagnosticCode FillInexact { get; } = new("construction.fill-inexact");

    /// <summary>
    /// A filling (<see cref="Surfaces.Fill"/>) asked to be tangent (G1 or G2) to a face along an edge that isn't, past its
    /// <see cref="FillOptions.AngularTolerance"/>: <c>construction.fill-not-tangent</c>, carrying the face, its values
    /// <c>angle</c> (the largest angle in degrees between the two surfaces' normals along the edge), <c>tolerance</c> (in
    /// degrees) and <c>edge</c> (the constraint's place, from 1), the edge and its face among its shapes. A plate surface is
    /// a graph over its average plane, so it can't be tangent to a face square to that plane (a cylinder's cap tangent to
    /// its side): OCCT returns such a filling, 90° off, as done (decision 3311).
    /// </summary>
    public static DiagnosticCode FillNotTangent { get; } = new("construction.fill-not-tangent");

    /// <summary>
    /// A filling whose plate leans on a shape its constraints leave free (decisions 3329, 3330): a polynomial that moves
    /// the plate more than <c>allowed</c> while every constraint stays within its tolerance, along which the face lies
    /// more than <c>allowed</c> across itself. Values <c>realized</c> (how far the face lies along such shapes),
    /// <c>spread</c> (how far another plate as good lies from it, at least), <c>tolerance</c> (the 3D tolerance) and
    /// <c>allowed</c>; the failure carries the face: <c>construction.fill-undetermined</c>.
    /// </summary>
    public static DiagnosticCode FillUndetermined { get; } = new("construction.fill-undetermined");

    /// <summary>
    /// A filling whose plate couldn't be solved to tolerance (decision 3334): its equations are singular to working
    /// precision, and the regularised solution misses a constraint past the 3D tolerance. Values <c>residual</c> and
    /// <c>tolerance</c>: <c>construction.fill-ill-conditioned</c>.
    /// </summary>
    public static DiagnosticCode FillIllConditioned { get; } = new("construction.fill-ill-conditioned");

    /// <summary>
    /// A filling refused at a boundary joint whose curves go on straight in the plate's parameters while they bend in
    /// space (decision 3335): a plate of degree 3 or more is smooth in its parameters, and none of finite bending energy
    /// meets both sides within the 3D tolerance. Values <c>bend</c> (the angle between the edges' tangents, radians),
    /// <c>turn</c> (in the parameters, radians), <c>spacing</c> (the sample spacing judged over) and <c>tolerance</c>:
    /// <c>construction.fill-slope-kink</c>.
    /// </summary>
    public static DiagnosticCode FillSlopeKink { get; } = new("construction.fill-slope-kink");

    /// <summary>
    /// A warning: the filling's plate couldn't be measured for how well its boundary determines it (decision 3330), so
    /// <see cref="FillUndetermined"/> wasn't checked: <c>construction.fill-unmeasured</c>.
    /// </summary>
    public static DiagnosticCode FillUnmeasured { get; } = new("construction.fill-unmeasured");

    /// <summary>
    /// A Gordon surface (<see cref="Surfaces.Gordon"/>) the engine couldn't build through its network of curves:
    /// <c>construction.gordon-failed</c>, its values <c>stage</c> (where it stopped: 1 converting the curves, 2 finding
    /// their contacts, 3 ordering the network, 4 reparametrizing the curves to shared parameters, 5 the exact construction,
    /// 6 checking it, 7 the approximation) and <c>status</c> (the engine's reason, as an integer of OCCT's
    /// <c>GeomFill_Gordon::ResultStatus</c>), and <c>approximate</c> 1 where an approximation would be tried (the exact
    /// construction failed in a way the approximate fallback takes), else 0 (decision 3529).
    /// </summary>
    public static DiagnosticCode GordonFailed { get; } = new("construction.gordon-failed");

    /// <summary>A Gordon surface left with a crease of 0.003° or more between its curves, as no smooth one could take its
    /// place (<see cref="Surfaces.Gordon"/>, a warning): <c>construction.gordon-creased</c>, with why as its value
    /// <c>reason</c>: 1 it would take over four times the poles, 2 it would bend much more sharply than this one, or
    /// fold, 3 it couldn't be made (nor is
    /// one tried for an approximate surface), or failed a check of the caller's (<see cref="GordonSurface.Creased"/>), 4 curves made in pieces, as arcs of 150° or more are, join there, 5 a curve given turns a
    /// corner on the same line, and the surface turns there by more than the corner does, 6 the surface is closed. Other values:
    /// <c>angle</c> (degrees, the largest turn of its normal
    /// on such a line), <c>x</c>, <c>y</c>, <c>z</c> where, and <c>u</c> or <c>v</c>, the
    /// line's parameter. A corner of a curve given isn't warned of itself, nor a turn of up to half as much
    /// again as far as the curves either side. Provisional in 0.14: the code and its reasons may
    /// change.</summary>
    public static DiagnosticCode GordonCreased { get; } = new("construction.gordon-creased");

    /// <summary>A helix couldn't be built: <c>construction.helix-failed</c>.</summary>
    public static DiagnosticCode HelixFailed { get; } = new("construction.helix-failed");

    /// <summary>A helix's approximation is coarser than asked (a warning): <c>construction.helix-tolerance-exceeded</c>.</summary>
    public static DiagnosticCode HelixToleranceExceeded { get; } = new("construction.helix-tolerance-exceeded");

    /// <summary>
    /// A loft whose surface folds back on itself, so it crosses itself and its volume is wrong, though every edge lies on its
    /// faces and the validity check passes it: <c>construction.loft-folds</c>, carrying it. A closed loft of three squares 9 wide
    /// at 120° on a radius of 30 was such a loft, 4,294.75 where its sections hold about 13,258. Also a loft whose surface
    /// has so many pieces close to one another that the search for a crossing reached its work budget: the message then says it
    /// wasn't finished, and its values are <c>steps</c> (taken) and <c>work-limit</c> (the budget).
    /// </summary>
    public static DiagnosticCode LoftFolds { get; } = new("construction.loft-folds");

    /// <summary>
    /// A warning on a loft whose surface has far more knots than its sections' edges, as many as all of theirs merged: the
    /// sections' curves were interpolated with different parameters (each by its own chord lengths, say), and the loft had
    /// to give its surface every section's knots, which makes everything done with it slower:
    /// <c>construction.loft-knots-merged</c>, its values <c>surface-knots</c> (the most knots of a face's surface, in either
    /// direction) and <c>section-knots</c> (the most of a section's edge). Said where the surface has more than 64 and more than
    /// four times the larger of that and the count of sections (decision 3082). Sections interpolated through the same
    /// parameters, or made with the same knots, loft with their own.
    /// </summary>
    public static DiagnosticCode LoftKnotsMerged { get; } = new("construction.loft-knots-merged");

    /// <summary>
    /// A loft's sections differ in a way it can't join: different numbers of edges, open mixed with closed (the engine's
    /// status), or, in Kerf.Modeling's loft of faces, different numbers of holes, the sections its shapes:
    /// <c>construction.loft-sections-differ</c>.
    /// </summary>
    public static DiagnosticCode LoftSectionsDiffer { get; } = new("construction.loft-sections-differ");

    /// <summary>A solid swept or lofted with no volume, carried by the failure: its profile edge-on to its path, or its
    /// sections in one plane: <c>construction.no-volume</c>.</summary>
    public static DiagnosticCode NoVolume { get; } = new("construction.no-volume");

    /// <summary>The profiles are closed but the sweep couldn't be closed into a solid: <c>construction.not-solid</c>.</summary>
    public static DiagnosticCode NotSolid { get; } = new("construction.not-solid");

    /// <summary>A piece of a periodic curve or surface spanning less of its parameter than the kernel resolves
    /// (<see cref="Tolerances.Parametric"/>, 1e-9, for curves and surfaces in space): <c>construction.piece-too-short</c>.
    /// OCCT takes a piece that short for the whole curve (a whole circle for 5e-10 of one); the kernel refuses it
    /// (decision 2859). A range that is empty, or a whole number of periods, within rounding is still the whole curve.</summary>
    public static DiagnosticCode PieceTooShort { get; } = new("construction.piece-too-short");

    /// <summary>The wire's projection doesn't meet the shape: <c>construction.projection-empty</c>.</summary>
    public static DiagnosticCode ProjectionEmpty { get; } = new("construction.projection-empty");

    /// <summary>An extrusion or revolution the engine couldn't build: <c>construction.sweep-failed</c>.</summary>
    public static DiagnosticCode SweepFailed { get; } = new("construction.sweep-failed");

    /// <summary>
    /// A sweep whose surface folds back on itself or crosses itself, or whose solid's volume comes out less than nothing, so
    /// its volume is wrong, though the validity check passes it: <c>construction.sweep-folds</c>, carrying it. A circle of
    /// radius 4.5 swept round a bend of radius 3 was such a sweep, a torus whose tube passes through its axis. Also a sweep
    /// whose search for a crossing reached its work budget, as for <see cref="LoftFolds"/>.
    /// </summary>
    public static DiagnosticCode SweepFolds { get; } = new("construction.sweep-folds");

    /// <summary>
    /// A sweep through several sections that passes further from one of them than its tolerance, a warning on the sweep it
    /// keeps: <c>construction.sweep-misses-section</c>, its values <c>largest</c> (the furthest a sample of a section is from
    /// the sweep), <c>tolerance</c> and <c>section</c> (that section's place among them, from 1). Each section is sampled
    /// and measured after the sweep is built (decision 2917); a sweep that couldn't be measured says so with this code,
    /// without <c>largest</c>. Each sample's figure is at least its true distance, so a sample within the tolerance is proved
    /// within it, and <c>largest</c> may overstate; but the samples are evidence, not proof, between them: a sweep that
    /// strays from a section only there isn't seen, so no warning doesn't prove the sweep passes through every section
    /// (decision 2914).
    /// </summary>
    public static DiagnosticCode SweepMissesSection { get; } = new("construction.sweep-misses-section");

    /// <summary>
    /// A warning on a sweep made with <see cref="TransitionMode.Transformed"/> whose spine has a corner (a join turning by
    /// more than the corner angle): the section is turned round the corner rather than cut by it, so the solid's volume near
    /// it is wrong, by more the sharper the corner (a disc round a 90° corner came out 50% short there):
    /// <c>construction.sweep-transformed-corner</c>, its values <c>corners</c> (how many) and <c>degrees</c> (the sharpest
    /// turn). <see cref="TransitionMode.RightCorner"/> (the default) or <see cref="TransitionMode.RoundCorner"/> treats a
    /// corner (Kerf, decision 3385). The corner angle is <see cref="SweepOptions.CornerAngle"/>, or OCCT's 1e-2 rad
    /// (0.57°) where it is null: a join turning by less is no corner to the sweep, which runs on through it tilting the
    /// section, and says nothing (a 0.5° turn's volume came out 1.9e-5 short); give a smaller corner angle to have it
    /// treated, and said.
    /// </summary>
    public static DiagnosticCode SweepTransformedCorner { get; } = new("construction.sweep-transformed-corner");

    /// <summary>
    /// A sweep in the minimal-twist frame round a closed path with corners, whose frame comes back turned (the path's
    /// holonomy), failed: <c>construction.sweep-closed-corners-turned</c>, with the values <c>closing-turn</c> (degrees)
    /// and <c>corners</c>. The turn is spread along the path, turning the section about each straight edge, and the
    /// corners can't be cut where it turns. Fillet the path's corners, or sweep it open (Kerf, decision 3390).
    /// </summary>
    public static DiagnosticCode SweepClosedCornersTurned { get; } = new("construction.sweep-closed-corners-turned");

    /// <summary>A warning: the corrected Frenet and Frenet frames failed, and the sweep used the discrete frame: <c>construction.swept-with-discrete</c>.</summary>
    public static DiagnosticCode SweptWithDiscrete { get; } = new("construction.swept-with-discrete");

    /// <summary>A warning: the corrected Frenet frame failed, and the sweep used the Frenet frame: <c>construction.swept-with-frenet</c>.</summary>
    public static DiagnosticCode SweptWithFrenet { get; } = new("construction.swept-with-frenet");

    /// <summary>
    /// A warning: a fillet or a sweep far from the origin was worked out near it (decision 3602), and its result, valid
    /// there, wasn't valid moved back, where every coordinate is rounded to the grid of its size; its tolerances below the
    /// numeric floor there (50 times the double precision of its largest coordinate) were raised to it, and it is valid with
    /// them: <c>construction.tolerance-grown</c>. Its value: <c>tolerance</c>, the floor they were raised to.
    /// </summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("construction.tolerance-grown");

    /// <summary>The transformation couldn't be applied: <c>construction.transform-failed</c>.</summary>
    public static DiagnosticCode TransformFailed { get; } = new("construction.transform-failed");

    /// <summary>An error: an edge doesn't meet the wire the edges before it make, or the edges don't make one wire:
    /// <c>construction.wire-not-connected</c>.</summary>
    public static DiagnosticCode WireNotConnected { get; } = new("construction.wire-not-connected");

    /// <summary>An error: an edge's curve couldn't be projected onto the surface: <c>construction.curve-projection-failed</c>.</summary>
    public static DiagnosticCode CurveProjectionFailed { get; } = new("construction.curve-projection-failed");

    /// <summary>An error: the points don't make a polygon: they coincide: <c>construction.degenerate-polygon</c>.</summary>
    public static DiagnosticCode DegeneratePolygon { get; } = new("construction.degenerate-polygon");

    /// <summary>An error: the end points of an edge on a closed curve differ where they should coincide: <c>construction.different-points-on-closed-curve</c>.</summary>
    public static DiagnosticCode DifferentPointsOnClosedCurve { get; } = new("construction.different-points-on-closed-curve");

    /// <summary>An error: a face isn't connected to the rest of the shell: <c>construction.disconnected-shell</c>.</summary>
    public static DiagnosticCode DisconnectedShell { get; } = new("construction.disconnected-shell");

    /// <summary>An error: the shell has no faces: <c>construction.empty-shell</c>.</summary>
    public static DiagnosticCode EmptyShell { get; } = new("construction.empty-shell");

    /// <summary>An error: the wire has no edges: <c>construction.empty-wire</c>.</summary>
    public static DiagnosticCode EmptyWire { get; } = new("construction.empty-wire");

    /// <summary>An error: the profile can't keep contact with the guide: <c>construction.impossible-contact</c>.</summary>
    public static DiagnosticCode ImpossibleContact { get; } = new("construction.impossible-contact");

    /// <summary>An error: a line can't pass through two identical points: <c>construction.line-through-identical-points</c>.</summary>
    public static DiagnosticCode LineThroughIdenticalPoints { get; } = new("construction.line-through-identical-points");

    /// <summary>An error: the loft's surfaces couldn't be built: <c>construction.loft-failed</c>.</summary>
    public static DiagnosticCode LoftFailed { get; } = new("construction.loft-failed");

    /// <summary>An error: the loft couldn't be built: <c>construction.loft-not-done</c>.</summary>
    public static DiagnosticCode LoftNotDone { get; } = new("construction.loft-not-done");

    /// <summary>An error: an edge of a section has no 3D curve: <c>construction.loft-null-curve</c>.</summary>
    public static DiagnosticCode LoftNullCurve { get; } = new("construction.loft-null-curve");

    /// <summary>An error: the sections are inconsistent: a vertex is given where a wire is needed, or the reverse: <c>construction.loft-sections-inconsistent</c>.</summary>
    public static DiagnosticCode LoftSectionsInconsistent { get; } = new("construction.loft-sections-inconsistent");

    /// <summary>An error: a vertex section is allowed only first or last: <c>construction.loft-wrong-usage</c>.</summary>
    public static DiagnosticCode LoftWrongUsage { get; } = new("construction.loft-wrong-usage");

    /// <summary>An error: no face was built: the input gave no surface: <c>construction.no-face</c>.</summary>
    public static DiagnosticCode NoFace { get; } = new("construction.no-face");

    /// <summary>An error: the edges branch: more than two meet at a vertex: <c>construction.non-manifold-wire</c>.</summary>
    public static DiagnosticCode NonManifoldWire { get; } = new("construction.non-manifold-wire");

    /// <summary>An error: the wire isn't planar, so no plane holds it: <c>construction.not-planar</c>.</summary>
    public static DiagnosticCode NotPlanar { get; } = new("construction.not-planar");

    /// <summary>An error: an end parameter is outside the curve's range: <c>construction.parameter-out-of-range</c>.</summary>
    public static DiagnosticCode ParameterOutOfRange { get; } = new("construction.parameter-out-of-range");

    /// <summary>An error: the parameters are outside the surface's range: <c>construction.parameters-out-of-range</c>.</summary>
    public static DiagnosticCode ParametersOutOfRange { get; } = new("construction.parameters-out-of-range");

    /// <summary>An error: the sweep couldn't be built: <c>construction.pipe-not-done</c>.</summary>
    public static DiagnosticCode PipeNotDone { get; } = new("construction.pipe-not-done");

    /// <summary>An error: a section's plane doesn't meet the guide: <c>construction.plane-not-intersecting-guide</c>.</summary>
    public static DiagnosticCode PlaneNotIntersectingGuide { get; } = new("construction.plane-not-intersecting-guide");

    /// <summary>An error: an end point isn't at the curve's point for its parameter: <c>construction.point-and-parameter-differ</c>.</summary>
    public static DiagnosticCode PointAndParameterDiffer { get; } = new("construction.point-and-parameter-differ");

    /// <summary>An error: an end point couldn't be projected onto the curve: <c>construction.point-projection-failed</c>.</summary>
    public static DiagnosticCode PointProjectionFailed { get; } = new("construction.point-projection-failed");

    /// <summary>An error: an end point was given at an infinite parameter: <c>construction.point-with-infinite-parameter</c>.</summary>
    public static DiagnosticCode PointWithInfiniteParameter { get; } = new("construction.point-with-infinite-parameter");

    /// <summary>An error: the parameters are outside the surface's range: <c>construction.shell-parameters-out-of-range</c>.</summary>
    public static DiagnosticCode ShellParametersOutOfRange { get; } = new("construction.shell-parameters-out-of-range");
}
