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

    /// <summary>A filling the engine couldn't build: <c>construction.fill-failed</c>.</summary>
    public static DiagnosticCode FillFailed { get; } = new("construction.fill-failed");

    /// <summary>A helix couldn't be built: <c>construction.helix-failed</c>.</summary>
    public static DiagnosticCode HelixFailed { get; } = new("construction.helix-failed");

    /// <summary>A helix's approximation is coarser than asked (a warning): <c>construction.helix-tolerance</c>.</summary>
    public static DiagnosticCode HelixToleranceExceeded { get; } = new("construction.helix-tolerance");

    /// <summary>
    /// A loft whose surface folds back on itself, so it crosses itself and its volume is wrong, though every edge lies on its
    /// faces and the validity check passes it: <c>construction.loft-folds</c>, carrying it. A closed loft of three squares 9 wide
    /// at 120° on a radius of 30 was such a loft, 4,294.75 where its sections hold about 13,258.
    /// </summary>
    public static DiagnosticCode LoftFolds { get; } = new("construction.loft-folds");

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
    /// radius 4.5 swept round a bend of radius 3 was such a sweep, a torus whose tube passes through its axis.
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

    /// <summary>A warning: the corrected Frenet and Frenet frames failed, and the sweep used the discrete frame: <c>construction.swept-with-discrete</c>.</summary>
    public static DiagnosticCode SweptWithDiscrete { get; } = new("construction.swept-with-discrete");

    /// <summary>A warning: the corrected Frenet frame failed, and the sweep used the Frenet frame: <c>construction.swept-with-frenet</c>.</summary>
    public static DiagnosticCode SweptWithFrenet { get; } = new("construction.swept-with-frenet");

    /// <summary>The transformation couldn't be applied: <c>construction.transform-failed</c>.</summary>
    public static DiagnosticCode TransformFailed { get; } = new("construction.transform-failed");

    /// <summary>An error: an edge doesn't meet the wire the edges before it make, or the edges don't make one wire:
    /// <c>construction.disconnected-wire</c>.</summary>
    public static DiagnosticCode WireNotConnected { get; } = new("construction.disconnected-wire");
}
