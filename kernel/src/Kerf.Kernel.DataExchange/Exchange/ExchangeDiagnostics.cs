// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Exchange;

/// <summary>The codes of exchange: reading and writing files, and the meshes read from them: <c>exchange.*</c>, one property per code (design-rules 1, N7).</summary>
public static class ExchangeDiagnostics
{
    /// <summary>
    /// The warning of glTF data holding things the read passes over that change the shapes: copies placed by
    /// <c>EXT_mesh_gpu_instancing</c>, a skin, morph targets in use, a node hidden by <c>KHR_node_visibility</c> (which is read
    /// as if shown), or an extension of a node, mesh or primitive that Kerf doesn't know: <c>exchange.content-skipped</c>
    /// (decision 3679), one for each kind, its <c>count</c> how many nodes, meshes or primitives have it. What changes only the
    /// looks, lights or data about the model isn't said.
    /// </summary>
    public static DiagnosticCode ContentSkipped { get; } = new("exchange.content-skipped");

    /// <summary>
    /// The warning of a STEP read some of whose edges bounding faces are left not SameParameter: their curves on faces
    /// aren't held to their 3D curves at the same parameter, so their tolerances say nothing of how far apart those lie
    /// (a read with <c>Heal</c> off, or a curve the healing couldn't bring within ten times its edge's size and 1, Kerf's
    /// decisions 3627 and 3630): <c>exchange.curve-off-edge</c>. A check of the shape finds them invalid; measures,
    /// Booleans and fillets near them may be wrong. It carries <c>count</c>, the edges, <c>faces</c>, the faces they
    /// bound, and, where every one could be measured, <c>largest</c>, the furthest a curve on a face lies from its 3D
    /// curve at the same parameter, in millimeters.
    /// </summary>
    public static DiagnosticCode CurveOffEdge { get; } = new("exchange.curve-off-edge");

    /// <summary>
    /// The warning of a STEP read some of whose edges have no curve on a face they bound that isn't a plane (a read with
    /// <c>Heal</c> off of a file that gives only 3D curves; Kerf's decision 3630): <c>exchange.curve-on-face-missing</c>.
    /// Such a face can't be trimmed, meshed or checked by its edges; a check of the shape finds it invalid. It carries
    /// <c>count</c>, the edges, and <c>faces</c>, the faces lacking one.
    /// </summary>
    public static DiagnosticCode CurveOnFaceMissing { get; } = new("exchange.curve-on-face-missing");

    /// <summary>A warning that entities of the data couldn't be read and were left out: <c>exchange.entity-skipped</c>.</summary>
    public static DiagnosticCode EntitySkipped { get; } = new("exchange.entity-skipped");

    /// <summary>
    /// The warning of glTF data requiring an extension of its materials or textures, read without it:
    /// <c>exchange.extension-ignored</c> (decision 2816).
    /// </summary>
    public static DiagnosticCode ExtensionIgnored { get; } = new("exchange.extension-ignored");

    /// <summary>STEP data that refers to other files, read from a stream: <c>exchange.external-references-not-read</c>.</summary>
    public static DiagnosticCode ExternalReferencesNotRead { get; } = new("exchange.external-references-not-read");

    /// <summary>A warning that faces of the model read are invalid: <c>exchange.invalid-face</c> (decision 2314).</summary>
    public static DiagnosticCode InvalidFace { get; } = new("exchange.invalid-face");

    /// <summary>
    /// A warning that solids of the data read back with a shell that isn't closed, held as open shells (or solids whose
    /// shells are open): <c>exchange.solid-not-closed</c> (decision 3644).
    /// </summary>
    public static DiagnosticCode SolidNotClosed { get; } = new("exchange.solid-not-closed");

    /// <summary>
    /// A warning of the STL and 3MF writers: a part has faces that enclose nothing (a sheet, a skin with a side missing),
    /// which are written as they are but have no inside to print: <c>exchange.surface-not-closed</c> (decision 3670),
    /// naming the part, its <c>count</c> value how many, its shapes the faces. glTF, for looking at, is written with no
    /// warning: such faces are given a material drawn from both sides.
    /// </summary>
    public static DiagnosticCode SurfaceNotClosed { get; } = new("exchange.surface-not-closed");

    /// <summary>Data past a reader's limits: <c>exchange.limit-exceeded</c>.</summary>
    public static DiagnosticCode LimitExceeded { get; } = new("exchange.limit-exceeded");

    /// <summary>A reader's or writer's failure for malformed data: <c>exchange.malformed</c>.</summary>
    public static DiagnosticCode Malformed { get; } = new("exchange.malformed");

    /// <summary>
    /// STL data with a corner that isn't a finite number: <c>exchange.not-finite</c> (decision 2708), its
    /// <c>triangle</c> value the first such triangle, from 1, as its message counts.
    /// </summary>
    public static DiagnosticCode NotFinite { get; } = new("exchange.not-finite");

    /// <summary>
    /// The error of a read of data that parsed but gave no shape, <c>exchange.nothing-done</c> (decision 3001): the data
    /// holds no entities, or none of a type the reader supports, or no product or shape representation, or every root it
    /// holds gave nothing. The message says which, with how many roots and of what kinds where it holds any (the values
    /// <c>entities</c> and <c>roots</c>), and the warnings of what was left out come with it. A read that gives some shapes
    /// and leaves others out succeeds, with its warnings.
    /// </summary>
    public static DiagnosticCode NothingDone { get; } = new("exchange.nothing-done");

    /// <summary>
    /// STL data with a corner further from the origin than <see cref="Stl.MaxCoordinate"/>: <c>exchange.out-of-range</c>
    /// (decision 2708), its <c>triangle</c> value the first such triangle, from 1, and its <c>limit</c> the largest
    /// coordinate read.
    /// </summary>
    public static DiagnosticCode OutOfRange { get; } = new("exchange.out-of-range");

    /// <summary>
    /// A warning that a writer left out some of the model, <c>exchange.part-not-written</c>: a mesh writer a part with no
    /// faces to mesh (a wire, an edge, a line; decision 2743), naming the part; <see cref="Step"/> a piece with no STEP form
    /// (an edge without a curve; decision 3674), the pieces its shapes and how many its <c>count</c>.
    /// </summary>
    public static DiagnosticCode PartNotWritten { get; } = new("exchange.part-not-written");

    /// <summary>
    /// The warning of a mesh so far from the origin, or so wide, that the single precision STL, 3MF and glTF hold their points in
    /// moves one by more than the mesh's own tolerance: <c>exchange.precision-lost</c> (decision 83017). It carries, in the
    /// file's unit, <c>distance</c>, how far from the origin the mesh reaches, <c>moved</c>, the furthest a point was moved,
    /// <c>limit</c>, the tolerance, and <c>count</c>, the triangles left flat or turned over. The cure is to write the part, or
    /// each of its pieces, near the origin, or as STEP.
    /// </summary>
    public static DiagnosticCode PrecisionLost { get; } = new("exchange.precision-lost");

    /// <summary>
    /// The warning of glTF data with a primitive that isn't triangles (points, lines) or has no positions, which isn't
    /// read: <c>exchange.primitive-skipped</c> (decision 2816), its <c>mesh</c> and <c>primitive</c>, from 0.
    /// </summary>
    public static DiagnosticCode PrimitiveSkipped { get; } = new("exchange.primitive-skipped");

    /// <summary>
    /// <c>exchange.root-scaled</c>, a warning: the data places its shape with a uniform scale, which the read made part of
    /// the geometry (decisions 2452, 2691). Its <c>scale</c> is the scale.
    /// </summary>
    public static DiagnosticCode RootScaled { get; } = new("exchange.root-scaled");

    /// <summary>
    /// <c>exchange.mirror-inside</c>, a warning: BREP data places faces of a shell by a mirror, and nothing tells which side of
    /// them is outside: a shell of the solid isn't closed, or is inside a void, or the faces don't all join at shared edges, or
    /// those edges say both ways, or the solid wouldn't be valid with them turned. That shell is read as the data holds it. Or the
    /// data places a whole solid by a mirror and had allowed for it, as by reversing the solid, which is then read inside out, as
    /// <c>Moved</c> leaves it. Every other mirror in the data is made part of the geometry, unsaid (decisions 3659, 3731).
    /// </summary>
    public static DiagnosticCode MirrorInside { get; } = new("exchange.mirror-inside");

    /// <summary>
    /// The warning of binary STL data with bytes after the triangles its header counts that aren't another binary file:
    /// <c>exchange.trailing-data</c> (decision 2813), its <c>bytes</c> value how many, which aren't read. A count one short
    /// leaves a triangle's worth, 50 bytes, its last triangle not read.
    /// </summary>
    public static DiagnosticCode TrailingData { get; } = new("exchange.trailing-data");

    /// <summary>
    /// The warning of STL data some of whose triangles have two corners at one point, which are left out:
    /// <c>exchange.triangles-dropped</c> (decision 2814), its <c>triangle</c> value the first such triangle, from 1 in the
    /// data's order, and its <c>count</c> how many; the message names the first ten. Such a triangle has no area, so the
    /// surface is the same without it, and no mesh can hold it (3MF forbids it). Three corners in a line are kept.
    /// </summary>
    public static DiagnosticCode TrianglesDropped { get; } = new("exchange.triangles-dropped");

    /// <summary>
    /// The warning of a read some of whose parts declare no length unit, so their lengths are read as millimeters:
    /// <c>exchange.unit-missing</c> (decision 2707), naming them. Such a part may be 25.4 times too small, if it was drawn
    /// in inches. Every representation holding geometry is looked at, not only the roots'.
    /// </summary>
    public static DiagnosticCode UnitMissing { get; } = new("exchange.unit-missing");

    /// <summary>
    /// The warning of a STEP read some of whose edges or vertices came out with tolerances above the read's largest,
    /// <c>read.maxprecision.val</c> (1 mm; Kerf's decision 3380): <c>exchange.tolerance-grown</c>. Where the data's edges
    /// don't lie on its surfaces (a surface cut short of its face, as Kerf's own writer did before decision 3379, or
    /// an outside writer does), the read grows the tolerances until they reach, and the shape checks as
    /// valid while its edges are that far off it: its volume and boxes may be wrong by as much. It carries
    /// <c>count</c>, the edges and vertices past it, <c>largest</c>, the largest tolerance, and <c>limit</c>, the read's
    /// largest, in millimeters.
    /// </summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("exchange.tolerance-grown");

    /// <summary>
    /// The warning of a STEP read some of whose edges stated tolerances below the distance between their 3D curve and
    /// their curves on faces at the same parameter, as measured on every knot span of both curves with every peak
    /// refined, and were raised to 5% over that measure (Kerf's decision 3628): <c>exchange.tolerance-raised</c>. The
    /// file (or its healing) had claimed the edges closer than they lie; they are now as tolerant as they are off. It
    /// carries <c>count</c>, the edges raised, <c>ratio</c>, the largest measure over the tolerance stated, and
    /// <c>largest</c>, the largest tolerance raised to, in millimeters.
    /// </summary>
    public static DiagnosticCode ToleranceRaised { get; } = new("exchange.tolerance-raised");

    /// <summary>
    /// The warning of a STEP read some of whose edges state tolerances below the distance their curves were measured
    /// apart (as for <see cref="ToleranceRaised"/>), and couldn't be raised: the measure is past the read's largest
    /// tolerance (the larger of <c>read.maxprecision.val</c> and the file's uncertainty), or a point of the curves couldn't
    /// be evaluated (Kerf's decision 3628): <c>exchange.tolerance-understated</c>. The edges are left as read, stating
    /// less than they are off: measures, Booleans and fillets near them may be wrong by as much. It carries <c>count</c>,
    /// <c>ratio</c> and <c>largest</c>, the largest measure (+∞ where one couldn't be made), and <c>limit</c>.
    /// </summary>
    public static DiagnosticCode ToleranceUnderstated { get; } = new("exchange.tolerance-understated");

    /// <summary>
    /// The warning of a read some of whose parts declare a length unit converted from another but given no name (a
    /// <c>CONVERSION_BASED_UNIT('', …)</c>): <c>exchange.unit-unnamed</c> (decision 2815), one for each size of such
    /// a unit, naming its parts, its <c>millimetres</c> value that size. Their lengths are converted by its factor, rightly;
    /// <see cref="ModelNode.FileUnits"/> holds it as the empty name. It isn't <see cref="ExchangeDiagnostics.UnitMissing"/>: the file says the
    /// unit, only not its name.
    /// </summary>
    public static DiagnosticCode UnitUnnamed { get; } = new("exchange.unit-unnamed");

    /// <summary>
    /// The warning of a read whose data declares more than one length unit, each part converted from its own:
    /// <c>exchange.units-mixed</c> (decision 2707). <see cref="ModelNode.FileUnits"/> names them.
    /// </summary>
    public static DiagnosticCode UnitsMixed { get; } = new("exchange.units-mixed");

    /// <summary>
    /// The warning of STL text that ends where a facet or <c>endsolid</c> is due: <c>exchange.unterminated</c> (decision
    /// 2813), its <c>line</c> value the last line, from 1. Its facets are read, but the file may have been cut short at a
    /// facet's end, its last triangles missing.
    /// </summary>
    public static DiagnosticCode Unterminated { get; } = new("exchange.unterminated");

    /// <summary>A writer that couldn't write: <c>exchange.write-failed</c>.</summary>
    public static DiagnosticCode WriteFailed { get; } = new("exchange.write-failed");

    /// <summary>An error: reading or writing failed: <c>exchange.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("exchange.failed");

    /// <summary>An error: the data isn't correct: <c>exchange.invalid-data</c>.</summary>
    public static DiagnosticCode InvalidData { get; } = new("exchange.invalid-data");

    /// <summary>An error: reading or writing was stopped: <c>exchange.stopped</c>.</summary>
    public static DiagnosticCode Stopped { get; } = new("exchange.stopped");
}
