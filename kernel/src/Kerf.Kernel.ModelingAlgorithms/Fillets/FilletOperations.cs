// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Fillets.Planar;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>A fillet's radius on one edge: constant, varying linearly to <paramref name="EndRadius"/>, or by a
/// <see cref="RadiusLaw"/> (<see cref="Along"/>).</summary>
/// <remarks>
/// <para>A radius that varies runs along the whole tangent chain the edge belongs to, by length, in the direction of the
/// edge as given (its orientation). A constant one is the edge's own.</para>
/// <para><b>One law a chain.</b> The same law given on several edges of a chain is one law, in the direction of the first of
/// them. Two different laws on one chain, or a law (or a radius to an <paramref name="EndRadius"/>) on one of its edges and a
/// constant radius on another, fail with <c>fillet.conflicting-radii</c>.</para>
/// <para><b>Round a closed chain</b> the law starts where the edge given starts and must end at the radius it starts at: one
/// that doesn't, as a radius to another <paramref name="EndRadius"/>, fails with <c>fillet.law-not-closed</c>.</para>
/// <para>A fillet made by <see cref="Along"/> has its radius from its law alone: one whose <see cref="Radius"/> or
/// <paramref name="EndRadius"/> was then set by <c>with</c> is refused with an argument exception.</para>
/// </remarks>
/// <param name="Edge">The edge, of the shape filleted.</param>
/// <param name="Radius">The radius (at the chain's start, if it varies to <paramref name="EndRadius"/>; a law's
/// <see cref="RadiusLaw.Size"/>).</param>
/// <param name="EndRadius">The radius at the chain's end, the radius running straight between the two by length, as
/// <see cref="RadiusLaw.Linear"/>; or null for a constant radius. One of the two may be zero, where the round closes to the
/// corner.</param>
public readonly record struct EdgeFillet(Edge Edge, double Radius, double? EndRadius = null)
{
    /// <summary>The radius by <paramref name="law"/>, along the whole tangent chain <paramref name="edge"/> belongs to.</summary>
    /// <remarks><see cref="Radius"/> is then the law's <see cref="RadiusLaw.Size"/> and <see cref="EndRadius"/> null, and neither
    /// can be set on it; <c>with { Edge = other }</c> gives the same law on another edge.</remarks>
    public static EdgeFillet Along(Edge edge, RadiusLaw law)
    {
        KernelArgumentNullException.ThrowIfNull(law);
        return new EdgeFillet(edge, law.Size) { Law = law };
    }

    /// <summary>The law the radius follows, where one was given (<see cref="Along"/>).</summary>
    public RadiusLaw? Law { get; internal init; }

    /// <summary>The spec with its sizes checked, a radius to <see cref="EndRadius"/> as the law it is
    /// (<see cref="RadiusLaw.Linear"/>).</summary>
    internal EdgeFillet Checked(string argument)
    {
        if (Law is { } law)
        {
            // A law given is the whole of the radius, and `with` can set Radius and EndRadius on what Along made: before the
            // lane's second review an end radius set so replaced the law by the straight run from its size, and a radius set so
            // was ignored, each without a word
            if (EndRadius is not null || Radius != law.Size)
            {
                throw new KernelArgumentException(
                    $"A fillet made by EdgeFillet.Along has its radius from its law, {law}: Radius and EndRadius can't be set on it. Make another by Along, or one with a radius and an end radius.",
                    argument);
            }
            return this;
        }
        if (EndRadius is not { } end)
        {
            MakerOutcome.Positive(Radius, argument);
            return this;
        }
        if (Radius != 0 || end == 0)
        {
            MakerOutcome.Positive(Radius, argument);
        }
        if (end != 0)
        {
            MakerOutcome.Positive(end, argument);
        }
        return Along(Edge, RadiusLaw.Linear(Radius, end)) with { TwoRadii = true };
    }

    /// <summary>Whether the law is a radius to an <see cref="EndRadius"/>, as releases before the laws built too.</summary>
    internal bool TwoRadii { get; init; }

    /// <summary>Whether the radius varies along the chain.</summary>
    internal bool Varies => EndRadius is not null || Law is not null;

    /// <summary>A radius that no radius of it is above.</summary>
    internal double Largest => Math.Max(Radius, EndRadius ?? 0.0);

    /// <summary>The least radius it comes to, but no less than a hundredth of the largest, for a law that runs to nothing: what a tolerance is
    /// held to.</summary>
    internal double Least => Math.Max(0.01 * Largest, Law is { Radii: { IsDefaultOrEmpty: false } radii } ? radii.Min() : Math.Min(Radius, EndRadius ?? Radius));
}

/// <summary>
/// A chamfer on one edge, made by one of three factories: <see cref="Symmetric"/> (a distance on both faces),
/// <see cref="Distances"/> (a distance on the reference face and another on the other face) or <see cref="DistanceAngle"/>
/// (a distance on the reference face and an angle from it). The reference face is by default the edge's first face.
/// </summary>
/// <remarks>
/// The factories are the only way to make one, so a chamfer can't be given both a second distance and an angle (decision
/// 3103). A <c>default</c> value has no edge and a zero distance, and the chamfer refuses it.
/// </remarks>
public readonly record struct EdgeChamfer
{
    private EdgeChamfer(Edge edge, double distance, double? secondDistance, Angle? angle, Face? referenceFace)
    {
        Edge = edge;
        Distance = distance;
        SecondDistance = secondDistance;
        Angle = angle;
        ReferenceFace = referenceFace;
    }

    /// <summary>The edge, of the shape chamfered.</summary>
    public Edge Edge { get; internal init; }

    /// <summary>The distance: on both faces for a symmetric chamfer, else on the reference face.</summary>
    public double Distance { get; internal init; }

    /// <summary>
    /// The distance on the other face, made by <see cref="Distances"/>. Null for a symmetric chamfer (<see cref="Distance"/>
    /// on both faces) and for one by a distance and an angle, whose other side follows from the angle and the angle the faces
    /// meet at.
    /// </summary>
    public double? SecondDistance { get; internal init; }

    /// <summary>The angle of the chamfer's face from the reference face, made by <see cref="DistanceAngle"/>; null otherwise.</summary>
    public Angle? Angle { get; internal init; }

    /// <summary>The face <see cref="Distance"/> is measured on, or null for the edge's first face.</summary>
    public Face? ReferenceFace { get; internal init; }

    /// <summary>The edge chamfered by <paramref name="distance"/> on both faces.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="distance"/> isn't finite and more than zero.</exception>
    public static EdgeChamfer Symmetric(Edge edge, double distance) =>
        new(edge, Checked(distance, nameof(distance)), null, null, null);

    /// <summary>
    /// The edge chamfered by <paramref name="distance"/> on <paramref name="referenceFace"/> (by default the edge's first
    /// face) and <paramref name="secondDistance"/> on the other.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">A distance isn't finite and more than zero.</exception>
    public static EdgeChamfer Distances(Edge edge, double distance, double secondDistance, Face? referenceFace = null) =>
        new(edge, Checked(distance, nameof(distance)), Checked(secondDistance, nameof(secondDistance)), null, referenceFace);

    /// <summary>
    /// The edge chamfered by <paramref name="distance"/> on <paramref name="referenceFace"/> (by default the edge's first
    /// face), the chamfer's face at <paramref name="angle"/> from it (OCCT's <c>AddDA</c>), whatever angle the two faces
    /// meet at.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="distance"/> isn't finite and more than zero, or
    /// <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
    public static EdgeChamfer DistanceAngle(Edge edge, double distance, Angle angle, Face? referenceFace = null)
    {
        if (!(angle.Radians > 0) || angle >= Geometry.Angle.RightAngle)
        {
            throw new KernelArgumentOutOfRangeException(nameof(angle), angle, "A chamfer's angle must be between 0° and 90°, both excluded.");
        }
        return new(edge, Checked(distance, nameof(distance)), null, angle, referenceFace);
    }

    private static double Checked(double distance, string name) =>
        double.IsFinite(distance) && distance > 0 ? distance
            : throw new KernelArgumentOutOfRangeException(name, distance, "A chamfer's distance must be finite and more than zero.");
}

/// <summary>
/// The most a fillet's radius or a chamfer's length can be on some edges, proved from their geometry, and how closely the shape knows
/// it: a size within <paramref name="Tolerance"/> of <paramref name="Value"/> is taken as <paramref name="Value"/>, so one below by more
/// is the largest asked of the algorithm as itself.
/// </summary>
/// <param name="Value">The bound: nothing larger fits on the faces beside the edges, though a size below it may not build either.</param>
/// <param name="Tolerance">The band about it, in the size's own units, from the tolerances of the faces, edges and vertices that set it.</param>
public readonly record struct SizeBound(double Value, double Tolerance)
{
    /// <summary>The largest size taken as itself rather than as the limit: below it by twice the band, so clear of it after rounding.</summary>
    public double SafeMaximum => Value - 2 * Tolerance;
}

/// <summary>The fillet algorithm's tolerances (OCCT's <c>SetParams</c>, named).</summary>
public sealed record FilletTolerances
{
    /// <summary>OCCT's defaults.</summary>
    public static FilletTolerances Default { get; } = new();

    /// <summary>The angular tolerance (OCCT's <c>Tang</c>); 0.01 radians (about 0.57°) by default.</summary>
    public Angle Angular { get; init; } = Angle.FromRadians(1e-2);

    /// <summary>The 3D tolerance of the spine (<c>Tesp</c>).</summary>
    public double EdgeChain { get; init; } = 1e-4;

    /// <summary>The 2D tolerance (<c>T2d</c>).</summary>
    public double Parametric { get; init; } = 1e-5;

    /// <summary>
    /// The 3D approximation tolerance (<c>TApp3d</c>): how far the fitted round may be from the rolling ball's true surface;
    /// 1e-5 by default (Kerf, decision 3427: OCCT's is 1e-4, which left a cylinder-to-cylinder round 1e-5 off,
    /// where 1e-5 gives 1.5e-6 at no measured cost). Each fillet face's tolerance is at least the error its fit reached.
    /// </summary>
    public double Approximation3D { get; init; } = 1e-5;

    /// <summary>The 2D approximation tolerance (<c>TolApp2d</c>).</summary>
    public double Approximation2D { get; init; } = 1e-5;

    /// <summary>The deflection (<c>Fleche</c>).</summary>
    public double Deflection { get; init; } = 1e-3;
}

/// <summary>How a 3D fillet is built (OCCT's <c>BRepFilletAPI_MakeFillet</c>).</summary>
public sealed record FilletOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.
    /// <see cref="Kerf.Fillets.TightCorners.Collapse"/> is applied, and checks what it makes, whatever this says.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: rational fillets, C1 inside.</summary>
    public static FilletOptions Default { get; } = new();

    /// <summary>The kind of fillet surface.</summary>
    public FilletSurfaceForm SurfaceForm { get; init; } = FilletSurfaceForm.Rational;

    /// <summary>The curve of the round's section: the ball's arc (the default), or one that leaves each face with that face's own curvature
    /// (<see cref="FilletSection.Curvature"/>), on the edges it is built on. The radius is the rolling ball's with either: it sets the lines where the round
    /// meets the faces, not the curvature section's own radius. With <see cref="TightCorners"/> set to collapse, a corner tighter than the radius that could be collapsed is refused for a
    /// curvature-continuous section, naming both; elsewhere that option changes nothing, nor what a refusal says.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that is neither.</exception>
    public FilletSection Section
    {
        get;
        init => field = value is FilletSection.Circular or FilletSection.Curvature
            ? value
            : throw new KernelArgumentOutOfRangeException(nameof(value), value, "A fillet's section is circular or curvature continuous.");
    }

    /// <summary>The continuity of the fillet surfaces between themselves.</summary>
    public Continuity InternalContinuity { get; init; } = Continuity.C1;

    /// <summary>The angular tolerance of that continuity; 0.01 radians (about 0.57°) by default.</summary>
    public Angle AngularTolerance { get; init; } = Angle.FromRadians(1e-2);

    /// <summary>The algorithm's tolerances.</summary>
    public FilletTolerances Tolerances { get; init; } = FilletTolerances.Default;

    /// <summary>
    /// Measure how far each round is from the surface its ball sweeps, and state it, chain by chain, as the information
    /// <see cref="FilletDiagnostics.RoundMeasured"/>, or fail (<see cref="FilletDiagnostics.OffRound"/>) where one is further than its
    /// tolerance and radius allow: false by default. A round whose radius varies by a law is always measured, whatever this says.
    /// </summary>
    public bool MeasureRounds { get; init; }

    /// <summary>What to do where the edges run round a convex arc of a planar face, its wall square to it, whose radius is less than the
    /// fillet's: refuse (the default), saying the most that fits, or collapse the corner: the arc is used up, and the rounds of the walls
    /// beside it are carried on until they meet (docs/fillet-corners.md). Where no corner is tight it changes nothing. As with a chamfer's,
    /// collapsing is applied whatever <see cref="CheckResult"/> says. It is made with the circular <see cref="Section"/> only: with
    /// <see cref="FilletSection.Curvature"/> a corner that could be collapsed is refused, naming both.</summary>
    public TightCorners TightCorners { get; init; } = TightCorners.Refuse;

    // Whether a corner of a convex and a concave edge with another left sharp is left to ChFi3d's patch: a step of one built in turn (decision 95102)
    internal bool KeepsMixedPatches { get; init; }

    // Whether it is such a step: where ChFi3d fails, or loses a face beside the edge, nothing else is tried, as the whole is then left to it, and what else can be is tried there
    internal bool IsStep { get; init; }

    // Whether it is asked from within another fillet or chamfer, which has other ways to try: only the one the caller asked keeps a patch between 0.05 and
    // 0.1 of the radius off (decision 95903)
    internal bool IsWithin { get; init; }

    /// <summary>Whether <see cref="MeasureRounds"/> leaves out the concave edges' rounds, as their ball may roll over a round made before (decision 88712).</summary>
    internal bool MeasuresConvexOnly { get; init; }
}

/// <summary>How a chamfer's distances are measured (OCCT's <c>ChFiDS_ChamfMode</c>).</summary>
public enum ChamferMode
{
    /// <summary>
    /// From the edge along each face. Each distance is a chord: the straight-line distance from the original edge, in the plane
    /// square to it, to the chamfer's contact on that side. On a plane that's the distance along the face; where the contact
    /// runs past the face's end onto a face tangent to it (a round beyond a flat, decision 1899), it follows that face, and the
    /// contact is where the face chain is that far from the edge (OCCT's <c>BlendFunc_Corde</c>), not a distance along it, nor
    /// the foot of a rolling ball's offset point (decision 3199).
    /// </summary>
    ByDistances,

    /// <summary>A symmetric chamfer of constant throat (the triangle's height).</summary>
    ConstantThroat,

    /// <summary>A chamfer of constant throat with penetration.</summary>
    ConstantThroatWithPenetration,

    /// <summary>
    /// The distance is the radius of a ball rolled along the edge between its two faces: the chamfer is the face through the ball's
    /// two contacts, the chord of each section of the fillet of that radius. Between two planes it's the chamfer of
    /// r · tan(θ / 2) on both faces, θ the angle between their normals; it stays finite where the faces meet tangentially (a knife
    /// edge), where no length along the faces gives it. Where every section of an edge is the same along it (a straight edge
    /// between planes, or between a plane and a cylinder along it; a circle or arc between a plane, cylinder or cone about its
    /// axis), it's the chamfer by the distances to the ball's contacts, found in closed form, with all that chamfer's checks.
    /// Elsewhere it's built from Kerf's own fillet of that radius, each of its faces' sections replaced by their chord (a ruled
    /// face through its two contact lines), checked against the volume of the segments between the arcs and their chords,
    /// integrated, and the area; where the fillet's faces aren't each bounded by two contact lines and two flat end sections (a
    /// chain of edges, a corner, an end that isn't square to the run), it fails, saying which. One distance on each edge: a
    /// second distance or an angle is refused (decision 3598).
    /// </summary>
    RollingBall,
}

/// <summary>What a chamfer does where a face beside its edge is too narrow for it (decision 89624).</summary>
public enum NarrowFaceChamfer
{
    /// <summary>Refuse it, with <c>fillet.too-large</c> and the most that fits.</summary>
    Refuse,

    /// <summary>Build it as if the face went on, cut where the part is, with the warning <c>fillet.past-face-end</c>.</summary>
    Continue,
}

/// <summary>How a 3D chamfer is built (OCCT's <c>BRepFilletAPI_MakeChamfer</c>).</summary>
public sealed record ChamferOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: classic chamfers.</summary>
    public static ChamferOptions Default { get; } = new();

    // As FilletOptions' (decision 95102)
    internal bool KeepsMixedPatches { get; init; }

    internal bool IsStep { get; init; }

    /// <summary>How the distances are measured.</summary>
    public ChamferMode Mode { get; init; } = ChamferMode.ByDistances;

    /// <summary>
    /// What to do where a face beside an edge is too narrow for the chamfer anywhere along the edge: refuse (the default) with <c>fillet.too-large</c>,
    /// saying the most that fits, or build the chamfer's own plane as if the face went on, cut where the part is, with the warning
    /// <c>fillet.past-face-end</c>. The face is judged along the edge itself; what the chamfer meets past the edge's ends doesn't count. Past a face that ends
    /// at a concave edge, as a pocket's wall at its floor, an outside edge's chamfer is refused whatever is asked. An inside edge's, as
    /// at the foot of a boss, is refused by default too, and built by <see cref="NarrowFaceChamfer.Continue"/> there as well. Asked of chamfers by distances, with
    /// <see cref="CheckResult"/> on (decisions 89621 and 89624; docs/api/fillets.md).
    /// </summary>
    public NarrowFaceChamfer NarrowFaces { get; init; } = NarrowFaceChamfer.Refuse;

    /// <summary>What to do at a convex arc whose radius is no more than the length on its face: refuse (the default), or collapse
    /// the corner to a point (docs/chamfer-corners.md).</summary>
    public TightCorners TightCorners { get; init; } = TightCorners.Refuse;

    /// <summary>
    /// How much more work than its budget Kerf's own construction may do, where ChFi3d fails or makes something invalid and
    /// the chamfer's faces are carried on until they meet instead (decisions 2179, 2185), or where a
    /// <see cref="ChamferMode.RollingBall"/> chamfer is built from the fillet of its radius (decision 3598): 1 by default,
    /// the budget as it is (100,000 steps, decision 3697); 4 lets it take four times as many. Counted, not timed, so a
    /// chamfer builds or is refused alike on every machine; past it the chamfer fails with <c>fillet.work-limit-reached</c>,
    /// naming the budget. There is no time limit: a caller bounds the time with its token, or with
    /// <see cref="Cancellation.Within"/>. Positive and finite; a scale under 1 is for tests.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The scale is zero, negative, NaN or infinite.</exception>
    public double WorkLimitScale
    {
        get;
        init => field = double.IsFinite(value) && value > 0 ? value
            : throw new KernelArgumentOutOfRangeException(nameof(value), value, "A chamfer's work limit scale must be positive and finite.");
    } = 1;

    /// <summary>
    /// How near its edges a chamfer's guide is kept where the chamfer is built again along its edges (Kerf, decisions 3455
    /// to 3459 and 3709): ChFi3d keeps a chamfer's contacts at their distance from a guide it smooths to C2, and may move
    /// that guide off its edge by as much as a tenth of the edge; where the contacts then come out off their distance, or
    /// ChFi3d fails along its own guide, the chamfer is built again along guides kept this near their edges. Null, the
    /// default, for 1e-7, a thousandth of the approximation's tolerance (Kerf.Modeling gives the rule's for the part,
    /// <c>ModelingTolerances.Chamfer</c>: 1e-7, or 1e-9 of the edges' size past 100). Where that fails or isn't valid it is
    /// tried once more kept to 1e-7 per unit of each guide's length past 1, which a long spine needs. A chamfer ChFi3d builds
    /// on its distance doesn't use it.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new KernelArgumentOutOfRangeException(nameof(value), value, "A chamfer's tolerance must be finite and more than zero.");
    }
}

/// <summary>
/// Fillets and chamfers, 3D and 2D (docs/api/fillets.md; OCCT's <c>BRepFilletAPI</c>), as static methods and extension
/// members: <c>FilletOperations.Fillet(box, edges, 2)</c> or <c>box.Fillet(edges, 2)</c>. A fillet is built on all its
/// edges or not at all; a failure names the edges whose contour failed (<c>diagnostic.Shapes</c>).
/// </summary>
public static class FilletOperations
{
    private static readonly Diagnostic Failure = Diagnostic.Error(FilletDiagnostics.Failed, GeneralFailure);

    // ChFi3d's general failure, as its status says it (StatusDiagnostics), and a chamfer's
    private const string GeneralFailure = "The fillet couldn't be built.";
    private static readonly Diagnostic ChamferFailureDefault = Diagnostic.Error(FilletDiagnostics.Failed, "The chamfer couldn't be built.");

    private const string OnSeam = "The fillet couldn't be built: an edge to round ends on a seam, the line where a cylinder's, a cone's, a "
                                  + "sphere's or a torus's face closes on itself, which the fillet's algorithm can't start from, and moving the seam clear "
                                  + "of the edges couldn't be done, or its result proved. Making the body with its seam turned away from them builds it.";

    // Where a chamfer fails, or is refused, with an edge that ends on a seam (OCCT #26655), why it may have: nothing moves the seam
    // for a chamfer (decision 3086)
    private const string ChamferOnSeam = "An edge to chamfer ends on a seam, the line where a cylinder's, a cone's, a sphere's or a torus's face closes on "
                                         + "itself, where the chamfer's algorithm fails or builds wrongly. Making the body with its seam turned away from "
                                         + "the edges may build it.";

    // How the chamfer's refusal by volume starts (decision 3085)
    private const string VolumeRefused = "The chamfer's result is wrong: its volume";

    // A chamfer whose faces are off the distance asked, along guides smoothed off their edges and along the edges too
    private static Diagnostic OffDistance(EdgeChamfer[] specs) =>
        Diagnostic.Error(FilletDiagnostics.OffDistance, "The chamfer couldn't be built at the distance asked: its faces come out off the distance from their edges by more than "
                                 + "the tolerance. Try another distance, or an edge whose curve is smoother.")
                  .WithShapes(specs.Select(static s => (Shape)s.Edge));

    // Kerf's construction built a solid whose volume's check would allow more than a twentieth of what its chamfers take off,
    // so it proves too little of the chamfer to return it (unit 15AP)
    internal static Diagnostic UnprovedFailure(ChamferMeet.Unproved unproved, EdgeChamfer[] specs) =>
        Diagnostic.Error(FilletDiagnostics.Failed, "The chamfer couldn't be built: ChFi3d failed, and its faces carried on until they meet made a solid whose volume couldn't be "
                                 + "checked closely enough to prove it: the check would allow "
                                 + unproved.Allowed.ToString("G3", CultureInfo.InvariantCulture) + ", more than a twentieth of the "
                                 + unproved.Removed.ToString("G3", CultureInfo.InvariantCulture) + " the chamfer takes off. A larger distance may build.")
                  .WithShapes(specs.Select(static s => (Shape)s.Edge));

    // A chamfer that failed where it runs on to a vertex whose faces meet smoothly (unit 16D): that, with the vertices, in
    // place of "try a smaller length"; null where it doesn't
    private static Diagnostic? TangentEndFailure(Shape solid, MakeChamfer chamfer, EdgeChamfer[] specs)
    {
        Point3D[] vertices;
        Edge[] edges;
        try
        {
            (vertices, edges) = ChamferMeet.SmoothEnds(solid, chamfer, specs);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null; // it only words the failure, which stands as it was
        }
        if (vertices.Length == 0)
        {
            return null;
        }
        Point3D p = vertices[0];
        string more = vertices.Length > 1 ? FormattableString.Invariant($" and {vertices.Length - 1} more") : "";
        return Diagnostic.Error(FilletDiagnostics.TangentEnd, FormattableString.Invariant(
                                    $"The chamfer on {edges.Length} edge(s) runs on, along the edges tangent to them, to where the faces beside it meet smoothly at {LocalFrame.Said(p, "G6")}{more}; ")
                                + "a chamfer can't be ended at such a vertex, so another length is unlikely to help (one may build by chance). "
                                + "Chamfer those edges before filleting the edges they run into, or fillet them instead.")
                         .WithShapes(edges.Select(static e => (Shape)e));
    }

    // Edges asked for that ChFi3d made no contour of, though each has a corner to round (decision 2972): it would have built
    // the rest and left these sharp, without a word. Null where every edge is in a contour, or has nothing to round within the
    // angle given with it
    private static Diagnostic? PassedOver(global::Kerf.Engine.Fillets.FilletBuilderBase builder, IEnumerable<(Edge Edge, double Smooth)> asked, string what)
    {
        var passed = new List<Edge>();
        foreach ((Edge edge, double smooth) in asked)
        {
            if (builder.Contains(edge) == 0 && !builder.IsSmooth(edge, smooth) && !passed.Any(e => e.IsSame(edge)))
            {
                passed.Add(edge);
            }
        }
        if (passed.Count == 0)
        {
            return null;
        }
        var curve = new global::Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(passed[0]);
        Point3D p = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
        string more = passed.Count > 1 ? FormattableString.Invariant($" and {passed.Count - 1} more") : "";
        return Diagnostic.Error(FilletDiagnostics.NotRounded, FormattableString.Invariant(
                                    $"The {what} couldn't be built: the edge at {LocalFrame.Said(p, "G6")}{more} would be left as it is, as the {what}'s algorithm makes nothing of it: ")
                                + $"it doesn't lie between two faces of the shape (it bounds one face only). Leave it out of the {what}.")
                         .WithShapes(passed.Select(static e => (Shape)e));
    }

    /// <summary>
    /// The angle within which a fillet's edge has nothing to round (decision 2973): its faces within it of tangent, the fillet of
    /// radius r there differs from the corner by r·θ²/8, so within the confusion tolerance below √(8·tol/r); never less than
    /// <c>ChFi3d.SmoothAngle</c>, the angle ChFi3d itself chooses by, nor more than 0.1 radians, OCCT's own.
    /// </summary>
    internal static double SmoothAngle(EdgeFillet spec)
    {
        double largest = spec.Largest;
        return Math.Clamp(Math.Sqrt(8 * Tolerances.Linear / largest), global::Kerf.Engine.Fillets.ChFi3d.SmoothAngle, 0.1);
    }

    // Kerf's own construction spent its work budget (decision 3697): which budget, how much it was, and how to raise it
    internal static Diagnostic SpentFailure(ChamferMeet.Budget budget, ChamferOptions options, string what) =>
        Diagnostic.Error(FilletDiagnostics.WorkLimitReached, string.Create(CultureInfo.InvariantCulture,
                $"The chamfer couldn't be built: {what} spent the whole of its work budget, {budget.Limit} steps ({ChamferMeet.MostSteps:N0} times ChamferOptions.WorkLimitScale, {options.WorkLimitScale:G6}), before it finished. Raise WorkLimitScale to let it go on, or try another length."))
            .WithValue("steps", budget.Reported).WithValue("work-limit", budget.Limit);

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>The shape with <paramref name="edges"/> rounded to <paramref name="radius"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Fillet(IEnumerable<Edge> edges, double radius, FilletOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            return shape.Fillet(edges.Select(e => new EdgeFillet(e, radius)), options, progress, cancellationToken);
        }

        /// <summary>The shape with each edge rounded as its spec says.</summary>
        /// <exception cref="ArgumentException">No edges, an edge not of the shape, or a radius that isn't positive.</exception>
        public Result<ShapeWithHistory<Shape>> Fillet(IEnumerable<EdgeFillet> edges, FilletOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            options ??= FilletOptions.Default;
            bool outermost = !options.IsWithin;
            options = options with { IsWithin = true };
            Shape solid = shape.AsShape();
            EdgeFillet[] given = [.. edges];
            Owned(solid, given.Select(s => s.Edge));
            for (int i = 0; i < given.Length; i++)
            {
                given[i] = given[i].Checked(nameof(edges));
            }
            // An edge given twice is given once: its result and what is said of it are the same
            given = Alike([.. given.Where((s, i) => s.Varies || !given.Take(i).Any(o => !o.Varies && o.Edge.IsSame(s.Edge) && o == s with { Edge = o.Edge }))]);
            // Another section than the ball's arc is made from the circular round (lane FSH, decision 195401), which says what that says
            if (options.Section != FilletSection.Circular)
            {
                return FilletLimits.CurvatureFillet(solid, given, options, (part, specs, how) => part.Fillet(specs, how, null, cancellationToken), progress, cancellationToken);
            }

            KeptPatches? nearPatches = null; // set where the last try was refused for nothing but patches near enough to be kept
            Result<ShapeWithHistory<Shape>> made = Framed();
            using Cancellation.Scope walked = Cancellation.Enter(Cancellation.Effective(cancellationToken));
            return options.CheckResult ? FilletLimits.SaysRunsOn(solid, [.. given.Select(static s => s.Edge)], made, "fillet") : made;

            // Nothing builds it, in its place or near the origin, but for patches up to 0.1 of the radius off at corners of three edges: made once more
            // with those kept, and said, where it was refused for them alone (decision 95903)
            Result<ShapeWithHistory<Shape>> Framed()
            {
                // Far from the origin, worked on near it (decision 3602): 1e8 away a fillet of radius 0.5 failed that built at the origin
                if (Kerf.Construction.LocalFrame.Shift(solid) is { } shift)
                {
                    Result<ShapeWithHistory<Shape>> there = Near(shift, () => Here(solid, given), null);
                    return there.IsFailure && outermost && nearPatches is { } kept ? Near(shift, () => Here(solid, given, keepsNear: kept), kept) : there;
                }
                if (!options.CheckResult || options.IsStep)
                {
                    return KeptHere(Here(solid, given), nearPatches);
                }
                // And from nearer than that, where it can't be built where it is (decision 95852)
                KeptPatches? inPlace = null;
                Vector3D? tried = null;
                Result<ShapeWithHistory<Shape>> made = Kerf.Construction.LocalFrame.OrNear(solid, () =>
                {
                    Result<ShapeWithHistory<Shape>> first = Here(solid, given);
                    inPlace = nearPatches;
                    return first;
                }, once =>
                {
                    tried = once;
                    nearPatches = null;
                    return Near(once, null, null);
                }, FilletDiagnostics.WorkLimitReached);
                // Near the origin only where that alone was refused for no more than those patches
                return inPlace is null && made.IsFailure && outermost && tried is { } origin && nearPatches is { } lone
                    && Near(origin, null, lone) is { IsSuccess: true } built ? built : KeptHere(made, inPlace);
            }

            Result<ShapeWithHistory<Shape>> KeptHere(Result<ShapeWithHistory<Shape>> made, KeptPatches? kept) =>
                made.IsFailure && outermost && kept is not null ? Here(solid, given, keepsNear: kept) : made;

            // inPlace: null where it has failed
            Result<ShapeWithHistory<Shape>> Near(Vector3D shift, Func<Result<ShapeWithHistory<Shape>>>? inPlace, KeptPatches? keepsNear) =>
                    // Watched (decision 2797): the copy's fits, said where its result is taken, are this public member's to warn of
                    InexactFits.Watched(() => Kerf.Construction.LocalFrame.Run(solid, shift,
                        (local, toLocal) => Here(local, [.. given.Select(s => s with { Edge = (Edge)toLocal(s.Edge) })], keepsNear: keepsNear),
                        inPlace ?? (static () => Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(FilletDiagnostics.Failed, "The fillet couldn't be built."))),
                        static error => Kerf.Construction.LocalFrame.AccuracyFailure(error, FilletDiagnostics.Failed, FilletDiagnostics.InterruptedByFault,
                            FilletDiagnostics.WalkingFailed, FilletDiagnostics.NoStartingSolution, FilletDiagnostics.ConnectionError,
                            FilletDiagnostics.TangencyError, FilletDiagnostics.TwistedSurface, FilletDiagnostics.NoFace),
                        options.CheckResult,
                        // A radius that varies is built on the envelope of its balls, whose derivatives want the digits a shape
                        // under a placement doesn't have, copied as before (review 2): its copy's geometry is near the origin itself
                        unplaced: given.Any(static s => s.Varies) ? FilletLimits.WithoutPlacements : null));

            // The fillet worked out where the shape is, held to the features beside its edges (lane PIN; decision 86101)
            // asking: Whether this is a law scaled to fit, built to see that it does before it is said to (decision 81118)
            Result<ShapeWithHistory<Shape>> Here(Shape solid, EdgeFillet[] given, bool asking = false, KeptPatches? keepsNear = null)
            {
                // An arc whose round is past the cut it ends at, by the region the whole circle's takes (decision 95502)
                bool arcs = keepsNear is not null; // looked for before that
                FilletLimits.Asked? region = asking || keepsNear is not null || !options.CheckResult || options.IsStep || given.Any(static s => s.Varies) ? null : new FilletLimits.Asked(
                    [.. given.Select(static s => s.Edge)], new FilletLimits.RoundKind(solid, given, options), null, given.Max(static s => s.Largest), "fillet", FilletLimits.Judged.Constant,
                    (_, _, _) => Result<ShapeWithHistory<Shape>>.Failure(Failure),
                    outcome => EngineOperation.Run<Shape>(_ => outcome, Failure, progress, cancellationToken, "The fillet's result", shape => FilletChecks(solid, given, [], shape)));
                if (region is not null && !options.MeasureRounds)
                {
                    using Cancellation.Scope first = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                    if (FilletLimits.ArcsFirst(solid, region, () => FilletLimits.Judge(solid, given) is { Above: true }, out arcs) is { } cut)
                    {
                        return cut;
                    }
                }

                // Built in turn for a corner of both kinds and then refused as a whole: left as ChFi3d makes it, with its warning (decision 95102)
                Result<ShapeWithHistory<Shape>> made = Held(solid, given, asking, keepsNear?.Patches ?? options.KeepsMixedPatches, arcs, keepsNear, out bool inTurn, out KeptPatches? near);
                if (keepsNear is null && inTurn && made.IsFailure)
                {
                    made = Held(solid, given, asking, true, arcs, null, out _, out near);
                }
                using Cancellation.Scope heeded = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                made = made.IsSuccess || arcs || region is null ? made : FilletLimits.OrArcsCut(solid, region, made);
                if (!asking && keepsNear is null)
                {
                    nearPatches = made.IsFailure ? near : null;
                }
                return made;
            }

            // At a boss's foot ChFi3d's own round where nothing can be said against it, or else the whole circle's (decision 87809)
            Result<ShapeWithHistory<Shape>> Held(Shape solid, EdgeFillet[] given, bool asking, bool patches, bool arcsTried, KeptPatches? keepsNear, out bool inTurn, out KeptPatches? near)
            {
                Result<ShapeWithHistory<Shape>> own = HeldAs(solid, given, asking, patches, arcsTried, keepsNear, false, out inTurn, out near, out bool ownFoot);
                if (!ownFoot || SaysNothing(own))
                {
                    return own;
                }
                Result<ShapeWithHistory<Shape>> whole = HeldAs(solid, given, asking, patches, arcsTried, keepsNear, true, out bool wholeInTurn, out KeptPatches? wholeNear, out _);
                if (OwnRather(own, whole))
                {
                    return own;
                }
                (inTurn, near) = (wholeInTurn, wholeNear);
                return whole;
            }

            Result<ShapeWithHistory<Shape>> HeldAs(Shape solid, EdgeFillet[] given, bool asking, bool patches, bool arcsTried, KeptPatches? keepsNear, bool wholeFoot, out bool inTurn, out KeptPatches? near, out bool ownFoot)
            {
                bool cut = false;
                var laws = new FilletLimits.Settled { WholeFoot = wholeFoot };
                using Kerf.Engine.Construction.Surfaces.ConstrainedFilling.Remembering corners = Kerf.Engine.Construction.Surfaces.ConstrainedFilling.Remember();
                Result<ShapeWithHistory<Shape>> done = OnShape(solid, given, laws, ref cut, asking: true, patches: patches, keepsNear: keepsNear);
                inTurn = laws.MixedInTurn;
                near = laws.NearPatches;
                ownFoot = laws.OwnFoot;

                // The radii as they were settled, for the features too: one tapered beside a hole is held to the same round without the hole, and a law
                // that comes to one radius all along to that radius. A width is sized anew, as its law starts where the chain does
                EdgeFillet[] asked = laws.Laws.Specs is { Length: > 0 } settled ? settled : given;
                EdgeFillet[] again = [.. asked.Select((s, i) => given[i].Law is { Kind: RadiusLawKind.ChordWidth } ? given[i] : s)];

                // The checks measure and combine outside any operation's own run, so the caller's token is put in force for them
                using Cancellation.Scope heeded = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                if (!options.CheckResult || (options.IsStep && done.IsFailure))
                {
                    return done;
                }
                Result<ShapeWithHistory<Shape>> held = FilletLimits.WithFeatures(solid, done, new FilletLimits.Asked(
                        [.. given.Select(static s => s.Edge)],
                        new FilletLimits.RoundKind(solid, asked, options),
                        asked.All(s => !s.Varies && s.Radius == asked[0].Radius) ? asked[0].Radius : null,
                        asked.Max(static s => s.Largest), "fillet",
                        given.Any(static s => s.Law is not null && !s.TwoRadii) ? FilletLimits.Judged.Law : given.Any(static s => s.TwoRadii) ? FilletLimits.Judged.TwoRadii : FilletLimits.Judged.Constant,
                        (plain, _, volume) =>
                        {
                            bool plainCut = false;
                            return OnShape(plain, again, new FilletLimits.Settled { WholeFoot = wholeFoot }, ref plainCut, volume, asking: true, patches: patches || !laws.MixedInTurn, keepsNear: keepsNear); // the two are compared, so made alike
                        },
                        outcome => EngineOperation.Run<Shape>(_ => outcome, Failure, progress, cancellationToken, "The fillet's result",
                                                              made => FilletChecks(solid, given, laws.Laws.Chains, made))) { InTurn = laws.OneByOne, ArcsTried = arcsTried }, cut);

                // Flush with an opening is past no end, though it is level there with the walls beside the edge
                if (laws.Flush && held.IsSuccess && done.IsSuccess && held.Value.Shape.IsSame(done.Value.Shape))
                {
                    held = Result<ShapeWithHistory<Shape>>.Success(held.Value, [.. held.Diagnostics.Where(static d => d.Code != FilletDiagnostics.PastEdgeEnd)]);
                }

                // A law that doesn't fit, and not for a hole that is cut through its round: said again with a scale that has been built (decision 81118)
                return !asking && FilletLimits.SaysScale(held) ? OnShape(solid, given, new FilletLimits.Settled { WholeFoot = wholeFoot }, ref cut, patches: patches, keepsNear: keepsNear) : held;
            }

            // Radii that differ by less than the linear tolerance are one, as 0.3 and 0.1 + 0.2: every corner takes them for one, or none, and
            // equal radii leave another corner than radii that differ (decision 87310). The smallest of each lot
            static EdgeFillet[] Alike(EdgeFillet[] given)
            {
                double from = double.NegativeInfinity;
                var one = new Dictionary<double, double>();
                foreach (double radius in given.Where(static s => !s.Varies).Select(static s => s.Radius).Distinct().Order())
                {
                    one[radius] = from = radius - from < Tolerances.Linear ? from : radius;
                }
                return one.All(static o => o.Key == o.Value) ? given : [.. given.Select(s => s.Varies ? s : s with { Radius = one[s.Radius] })];
            }

            Diagnostic? FilletChecks(Shape solid, EdgeFillet[] given, IReadOnlyList<FilletLimits.LawChain>? chains, Shape made) =>
                LooseCorners.Problem(solid, made, given, chains, () => FilletLimits.FilletReaches(solid, given, options))
                ?? Validity.ToleranceProblem(made, ToleranceLimit(solid, given.Max(static s => s.Largest)), "The fillet's result")
                ?? EdgeCrossings.Problem(solid, made, "The fillet's result", FilletDiagnostics.SelfIntersecting, () => FilletLimits.FilletReaches(solid, given, options))
                ?? FilletLimits.LeftSharpProblem(solid, made, given);

            // cut: whether the result is the round's own region cut from the shape (FilletLimits.RoundCut and PastFaceEnd), proved and right
            // whatever is beside the edge
            Result<ShapeWithHistory<Shape>> OnShape(Shape solid, EdgeFillet[] given, FilletLimits.Settled laws, ref bool cut, double? volume = null, bool asking = false, bool patches = false, KeptPatches? keepsNear = null)
            {
                bool regionCut = false;
                Result<ShapeWithHistory<Shape>> onShape = Rounded(solid, given, laws, asking, () => regionCut = true, volume, patches, keepsNear);
                cut = regionCut;
                (IReadOnlyList<FilletLimits.LawChain> chains, ImmutableArray<Diagnostic> said) = (laws.Laws.Chains, laws.Laws.Warnings);
                if ((chains.Count == 0 && said.IsEmpty && !options.MeasureRounds) || !onShape.TryGetValue(out ShapeWithHistory<Shape>? value))
                {
                    return onShape;
                }
                // Before the features beside the edges are looked at (WithFeatures), so a ball at rest on a hole's rim is a failure there, and the
                // round drilled after is looked for. Watched (decision 3010), as the round's own building is: a fit that fails while it is
                // measured is the fillet's failure
                return InexactFits.Watched(() =>
                {
                    using Cancellation.Scope cancellation = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                    (ImmutableArray<Diagnostic> stated, Diagnostic? problem) = FilletLimits.MeasureRounds(solid, laws, value, options);
                    return problem is not null ? Result<ShapeWithHistory<Shape>>.Failure(problem)
                        : Result<ShapeWithHistory<Shape>>.Success(value, [.. onShape.Diagnostics, .. said, .. stated]);
                });
            }

            // The fillet by ChFi3d and Kerf's constructions beside it. volume: the shape's, where it's known
            Result<ShapeWithHistory<Shape>> Rounded(Shape solid, EdgeFillet[] given, FilletLimits.Settled laws, bool asking, Action regionCut, double? volume, bool patches, KeptPatches? keepsNear)
            {

                // What the geometry already settles (decision 1898): within tolerance of the limit is the limit, past it nothing fits
                FilletLimits.Fit? fit = null;
                EdgeFillet[] specs = given;
                bool varies = given.Any(static s => s.Varies);
                EngineOutcome? built = null;
                Shape? passed = null; // a shape that has passed Check
                bool ballCorners = true;
                // The reaches the check by volume holds a result to, found when first asked (decision 3085)
                var filletReaches = new Lazy<IReadOnlyList<(Edge Edge, double Reach)>>(() => FilletLimits.FilletReaches(solid, given, options), LazyThreadSafetyMode.None);
                Result<ShapeWithHistory<Shape>> done = EngineOperation.Run<Shape>(range =>
                {
                    // Each radius that varies, on the chain it runs along: a spline law, or one radius (lane VRF)
                    laws.Laws = FilletLimits.ResolveLaws(solid, given, options, Contours, asking ? null : scaled => Here(solid, scaled, asking: true) is { IsSuccess: false } failed ? failed.Error ?? Diagnostic.Error(DiagnosticCode.InvalidResult, "The law scaled to fit wasn't built.") : null);
                    if (laws.Laws.Refused is { } unfit)
                    {
                        return new EngineOutcome(false, static () => default, Failure: unfit, MoreFailures: [unfit]);
                    }
                    specs = given = laws.Laws.Specs;
                    fit = FilletLimits.Judge(solid, given);

                    // A caller who has left the check out has asked for what the algorithm makes
                    if (options.CheckResult && fit is { Above: true } && FilletLimits.TooLarge(fit.Value, given) is { } refused)
                    {
                        // Past the end of a face that ends at a convex edge: the round as if the face went on, cut where the part is, with a
                        // warning (lane FF round 2; decision 3183, which supersedes 1898 there). Elsewhere refused, as before
                        if (!fit.Value.Inset && FilletLimits.PastFaceEnd(solid, given, options, out bool opens) is { } past)
                        {
                            regionCut();
                            Diagnostic beyond = FilletLimits.PastFaceEndWarning([.. given.Select(static s => s.Edge)], given.Max(static s => s.Radius), "fillet", "radius", fit.Value.Limit);
                            return past with
                            {
                                Warnings = opens ? [beyond, FilletLimits.ThroughWallWarning([.. given.Select(static s => s.Edge)], given.Max(static s => s.Radius), "fillet", "radius")] : [beyond],
                            };
                        }
                        if (!fit.Value.Inset && CarriedOn(() => ChainOf(Contours(given))) is { } carried)
                        {
                            return carried;
                        }
                        return new EngineOutcome(false, static () => default, Failure: refused, MoreFailures: [refused]);
                    }
                    if (fit is { AtLimit: true })
                    {
                        double limit = fit.Value.Limit;
                        specs = [.. given.Select(s => s with { Radius = limit })];
                        if (FilletLimits.Fillet(solid, specs, options) is { } exact)
                        {
                            return exact;
                        }

                        // Where it uses up a face that isn't four-sided, an arm of it or its inset, ChFi3d can make something valid and wrong:
                        // only what's proved, or a failure saying it can't be built yet (unit 18E)
                        if (options.CheckResult && (fit.Value.Strip || fit.Value.Inset))
                        {
                            Diagnostic usedUp = FilletLimits.TooLarge(fit.Value, specs)!;
                            // By the radius asked for: up to the limit it uses the face up, and a hair over runs past it (decision 88714)
                            return FilletLimits.AfterAlgorithm(solid, specs, options) ?? (fit.Value.Inset ? null : CarriedOn(() => ChainOf(Contours(given)), given)) ?? new EngineOutcome(false, static () => default, Failure: usedUp, MoreFailures: [usedUp]);
                        }
                    }
                    MakeFillet fillet = laws.Built = Contours(specs);

                    // An edge asked for in no contour would be left sharp in a result that says it's done (decision 2972)
                    if (PassedOver(fillet.InternalBuilder(), specs.Select(static s => (s.Edge, SmoothAngle(s))), "fillet") is { } passedOver)
                    {
                        return new EngineOutcome(false, static () => default, Failure: passedOver, MoreFailures: [passedOver]);
                    }

                    // A convex edge and a concave one so near that their rounds overlap on a face: one kind after the other, or a failure saying
                    // so, before anything is built each on the shape as it was (decision 88712)
                    if (options.CheckResult && specs.Length > 1 && FilletLimits.RoundsOverlap(solid, Sized()) is { } apart)
                    {
                        Diagnostic both = FilletLimits.OverlapFailure([.. specs.Select(static s => s.Edge)], apart, "fillet", "radius");
                        EngineOutcome? oneByOne = FilletLimits.ConvexEdgesFirst(solid, specs, static s => s.Edge, FilletLimits.Moved,
                                                                         (shape, edges) => FilletLimits.NotCarried(() => shape.Fillet(edges, options with { MeasuresConvexOnly = true }, null, cancellationToken)), ChainOf(fillet), () => FilletLimits.FilletReaches(solid, specs, options));
                        // The convex edges' rounds are held to their limit in the step that makes them, the first or, for those that wait, the second
                        // (decision 95271). The concave ones aren't, as their ball may roll over a convex one. So nothing is stated: it would read as all of them
                        laws.OneByOne = oneByOne is not null;
                        return oneByOne is { } made
                            ? made with { Warnings = [.. made.Warnings.Where(static w => w.Code != FilletDiagnostics.RoundMeasured)] }
                            : new EngineOutcome(false, static () => default, Failure: both, MoreFailures: [both]);
                    }

                    // A corner where a convex edge and a concave one end and another is left sharp: the convex edges first and then the others over
                    // them, where ChFi3d would fill the corner with a patch (decision 95102)
                    if (options.CheckResult && !patches && AtMixedCorners() is { } steps)
                    {
                        return steps;
                    }
                    EngineOutcome? AtMixedCorners()
                    {
                        if (specs.Any(static s => s.Varies)
                            || FilletLimits.MixedInTurn(solid, specs, fillet.InternalBuilder(), true, static s => s.Edge, FilletLimits.Moved,
                                                        (shape, edges) => shape.Fillet(edges, options with { MeasureRounds = options.MeasureRounds && shape.IsSame(solid), KeepsMixedPatches = true, IsStep = true }, null, cancellationToken)) is not { } inTurn)
                        {
                            return null;
                        }
                        laws.OneByOne = laws.MixedInTurn = true;
                        return inTurn with { Warnings = [.. inTurn.Warnings.Where(static w => w.Code != FilletDiagnostics.RoundMeasured)] };
                    }

                    // Every edge of the contours, with its radius along it: the chain's law, or the largest asked for on the chain
                    (Edge Edge, Func<double, double> Radius)[] Sized() => [.. Enumerable.Range(1, fillet.ContourCount).SelectMany(c =>
                    {
                        Edge[] own = [.. Enumerable.Range(1, fillet.NbEdges(c)).Select(j => fillet.Edge(c, j))];
                        if (laws.Laws.Chains.FirstOrDefault(l => l.Edges.Any(e => e.IsSame(own[0]))) is { } law)
                        {
                            return own.Select(e => (e, FilletLimits.RadiusAlong(law, e)));
                        }
                        double radius = specs.Where(s => own.Any(e => e.IsSame(s.Edge))).Select(static s => s.Largest).DefaultIfEmpty(specs.Max(static s => s.Largest)).Max();
                        return own.Select(e => (e, new Func<double, double>(_ => radius)));
                    })];

                    // Where a contour bends in a plane beside it, past where the ball's contact there closes to a point no fillet fits
                    // (decision 2974): refused before ChFi3d, which built valid solids that were wrong. Each contour by its own radius;
                    // within the band above its limit, the limit, where ChFi3d is right (it was wrong at the band's edge)
                    bool collapses = options.TightCorners == TightCorners.Collapse;
                    if ((options.CheckResult || collapses) && FilletLimits.FilletBends(solid, fillet) is { Count: > 0 } bends)
                    {
                        if (FilletLimits.JudgeBends(bends, fillet, specs, laws.Laws.Chains, out EdgeFillet[] taken) is { } bent)
                        {
                            // Past a tight corner, where asked for (decision 195201): built, or refused saying why it can't be. Its faces are
                            // exact, and no ball's over the corner: there is nothing to measure
                            if (collapses)
                            {
                                laws.Built = null;
                                return FilletLimits.CollapseTightFillets(solid, specs, fillet, bent);
                            }
                            Diagnostic refusal = FilletLimits.SayingCollapse(bent, solid, specs, fillet);
                            return new EngineOutcome(false, static () => default, Failure: refusal, MoreFailures: [refusal]);
                        }
                        if (taken != specs && options.CheckResult)
                        {
                            specs = taken;
                            fillet = laws.Built = Contours(specs);
                        }
                    }
                    // The foot of a boss touching a wall at its seam, a whole circle, which ChFi3d fails on (decision 88716)
                    if (options.CheckResult && !options.IsStep && FilletLimits.ClosedAtTouch(solid, ChainOf(fillet)) && FilletLimits.Feet(solid, ChainOf(fillet), specs, options) is { } closedFoot)
                    {
                        return closedFoot;
                    }
                    // Rounds that meet where four edges or more do: their mitre, which ChFi3d fills with a plate instead (decision 87302). Where
                    // ChFi3d has it itself, its own comes back built (decision 87308)
                    EngineOutcome? own = null;
                    if (options.CheckResult && FilletLimits.ManyEdgeMitres(solid, specs, options, Contours, fillet, Check,
                                                                              own: (made, left) => (fillet, own) = (made, left)) is { } mitres)
                    {
                        return mitres;
                    }
                    EngineOutcome outcome;
                    bool reported = false; // whether anything was reported while it was built, which one taken up from there wouldn't report again
                    if (own is null && keepsNear is { } refusedFor && refusedFor.Take(solid, specs) is { } again)
                    {
                        fillet = laws.Built = again;
                        outcome = MakerOutcome.Done(fillet, [solid]);
                    }
                    else
                    {
                        using InexactFits.Scope fits = InexactFits.Watch();
                        using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
                        using WalkBounds.Scope walks = WalkBounds.Watch();
                        outcome = own ?? MakerOutcome.Of(fillet, range, [solid]);
                        reported = fits.Recorded.Count > 0 || boxes.Recorded.Count > 0 || walks.Recorded.Warning() is not null;
                    }

                    // A corner built as the ball leaves it that doesn't hold together: OCCT's patch as before, with the warning (decision 87309)
                    if (own is null && fillet.InternalBuilder().BallCornersMade > 0
                        && (FilletLimits.s_ballCornersFail || !outcome.IsDone || Validity.Problem(outcome.Shape(), "The fillet") is not null || (options.CheckResult && Check(outcome.Shape()) is not null)))
                    {
                        ballCorners = false;
                        MakeFillet patched = Contours(specs);
                        EngineOutcome patches = MakerOutcome.Of(patched, default, [solid]);
                        if (patches.IsDone)
                        {
                            Interlocked.Increment(ref FilletLimits.s_ballCornersLeft);
                            (fillet, outcome) = (patched, patches);
                        }
                    }

                    // Its rounds are measured here at the end, not each time over
                    EngineOutcome? AtTangentEnds()
                    {
                        EngineOutcome? other = FilletLimits.AtTangentEnds(solid, specs, static s => s.Edge, FilletLimits.Moved, together: true,
                                                                          (shape, edges) => shape.Fillet(edges, options with { MeasureRounds = false }, null, cancellationToken), ChainOf(fillet),
                                                                          () => FilletLimits.FilletReaches(solid, specs, options));
                        laws.AtTangentEnds = other is not null;
                        return other;
                    }

                    // Arcs at a round wall's foot on a flat too narrow for it, where ChFi3d has failed or made something invalid (decision 88704)
                    Edge[] chain = ChainOf(fillet);
                    // And ends settled where faces meet smoothly, with a seam there (decision 88703)
                    bool arcsOnly = FilletLimits.AreArcs(chain);
                    if (outcome.IsDone && options.CheckResult && (arcsOnly || fillet.InternalBuilder().SettledTangentEnds)
                        && !options.IsStep && Validity.Problem(outcome.Shape(), "The fillet") is not null && (FilletLimits.Feet(solid, chain, specs, options) ?? AtTangentEnds()) is { } feet)
                    {
                        return feet;
                    }

                    // Some ends settled where faces meet smoothly and others guessed at, which can be valid and wrong: another way, or a
                    // failure saying so (decision 88703)
                    if (outcome.IsDone && options.CheckResult && fillet.InternalBuilder() is { } ended
                        && ((ended.SettledTangentEnds ? ended.LeftTangentEnds() : ended.SharedTangentEnds() && FilletLimits.BothKinds(solid, [.. specs.Select(static s => s.Edge)]))
                            || FilletLimits.MeetAtTouch(solid, chain)))
                    {
                        Diagnostic guessed = FilletLimits.TangentEndsFailure(solid, [.. specs.Select(static s => s.Edge)], "fillet");
                        return AtTangentEnds() ?? new EngineOutcome(false, static () => default, Failure: guessed, MoreFailures: [guessed]);
                    }

                    // Its ends settled, whether the rest of it is clear of what else is beside the edges (decision 88709)
                    if (outcome.IsDone && options.CheckResult && fillet.InternalBuilder().SettledEnds
                        && FilletLimits.OtherWithinReach(solid, chain, specs.Max(static s => s.Largest), chamfer: false) is { } gap)
                    {
                        Diagnostic near = FilletLimits.WithinReachFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Largest), gap, "fillet", "radius");
                        return FilletLimits.Feet(solid, chain, specs, options) ?? new EngineOutcome(false, static () => default, Failure: near, MoreFailures: [near]);
                    }
                    // One side of the foot of a boss in the middle of a bar: ChFi3d patches its ends (decision 88710). Where it doesn't, its own first (decision 87809)
                    if (outcome.IsDone && options.CheckResult && arcsOnly && !fillet.InternalBuilder().SettledEnds && FilletLimits.EndsAtTouch(solid, chain))
                    {
                        if (!laws.WholeFoot && !options.IsStep && !chain.SelectMany(static e => e.AllVertices()).Any(v => fillet.Generated(v).Count > 0)
                            && FilletLimits.OtherWithinReach(solid, chain, specs.Max(static s => s.Largest), chamfer: false) is null)
                        {
                            laws.OwnFoot = true;
                        }
                        else if (FilletLimits.Feet(solid, chain, specs, options) is { } oneSide)
                        {
                            return oneSide;
                        }
                    }
                    // A wall standing nearer a boss than the round reaches, where the ball rests on the wall's foot (decision 88718)
                    if (outcome.IsDone && !fillet.InternalBuilder().SettledEnds && WallNear() is { } wall)
                    {
                        return wall;
                    }

                    EngineOutcome? WallNear()
                    {
                        if (!options.CheckResult || varies || FilletLimits.WallWithinReach(solid, chain, specs.Max(static s => s.Largest), chamfer: false) is not { } gap)
                        {
                            return null;
                        }
                        Diagnostic near = FilletLimits.WithinReachFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Largest), gap, "fillet", "radius");
                        return new EngineOutcome(false, static () => default, Failure: near, MoreFailures: [near]);
                    }
                    if (outcome.IsDone)
                    {
                        // A radius changing at a corner of its ball's path can leave a crease, which is the swept surface's own:
                        // returned, with a warning for each one past the angular tolerance (the owner, 13 November 2026)
                        outcome = outcome with { Warnings = Creased(fillet, outcome.Shape) };
                        // A corner's filling further from its edges than their tolerance, kept as OCCT keeps it: said (decision 2797)
                        if (fillet.CornerStrays is { } strays)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, CornerWarning(strays)] };
                        }

                        // An end closed with a patch that cuts into the part (decision 87807)
                        if (options.CheckResult && FilletLimits.CutIn(solid, chain, v => [.. fillet.Generated(v)], "fillet", outcome.Warnings).ToArray() is { Length: > 0 } cutIn)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. cutIn] };
                        }

                        // Corners of more than three edges filled with a patch that isn't what the ball leaves: built, and said (decision 87301)
                        if (PatchedCorners.Warnings(fillet, specs) is { Length: > 0 } patched)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. patched] };
                        }

                        // And those of rounds whose radii vary, where the patch comes away from what it joins (decision 81123)
                        if (varies && LooseCorners.Warnings(solid, outcome.Shape(), specs, laws.Laws.Chains, () => filletReaches.Value).ToArray() is { Length: > 0 } loose)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. loose] };
                        }

                        if (options.CheckResult && FilletLimits.MitredPivots(solid, specs, fillet.InternalBuilder().PatchedPivots, outcome.Warnings) is { Length: > 0 } turned)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. turned] };
                        }

                        // And those where an outside edge and an inside one end together and another is left sharp: a patch between the two (decision 95101)
                        if (MixedCorners.Warnings(solid, fillet.InternalBuilder(), "fillet", outcome.Warnings) is { Length: > 0 } mixedCorners)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. mixedCorners] };
                        }

                        // Where a straight edge's round runs into something beside it, as a hole in a face, ChFi3d can rest its ball on
                        // the thing's edge and keep material the round cuts: a face off the round, valid and wrong. The round cut in
                        // its place, or a failure saying so (lane FF; decision 3177). Only such edges are asked
                        // Warned where the cut breaks through a wall too (decision 3185). Where the cut's tools took something
                        // outside the corners, something stands proud of a face beside the edge, as a boss, which a ball can't pass through:
                        // ChFi3d's blend against it stands, as before (review 1's B1; decision 3186). And on a whole circle
                        // between surfaces turned about its axis, as a disc's rim beside a hole, the same with the turned tool (S2, 3189)
                        if (options.CheckResult && FilletLimits.OffRound(solid, specs, options, FilletFaces(fillet)))
                        {
                            if (RoundCut(solid, specs, options, out bool offOpens, out bool proud) is { } round)
                            {
                                return offOpens ? round with { Warnings = [.. round.Warnings.IsDefault ? [] : round.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius")] } : round;
                            }
                            if (!proud)
                            {
                                if (CarriedOn(() => chain) is { } carried)
                                {
                                    return carried;
                                }
                                return new EngineOutcome(false, static () => default, Failure: FilletLimits.OffRoundFailure(specs));
                            }
                        }

                        // Where ChFi3d deleted a face beside the edge that the round doesn't wholly take away, as a hole or a bore whose rim
                        // the round reaches, its result isn't the round: the cut in its place, or a failure saying so (review 1's S1;
                        // decision 3189). A lookup a face where nothing was deleted
                        if (options.CheckResult && FilletLimits.LostBeside(solid, specs, options, f => fillet.IsDeleted(f), outcome.Shape(), out bool filletPastBoth))
                        {
                            // Past both faces' ends at the same place: ChFi3d's own result, where it's proved the round as if both faces
                            // went on, with the warning; else refused (decision 3607; the owner's ruling)
                            if (filletPastBoth)
                            {
                                if (FilletLimits.PastBothAccepted(solid, specs, options, outcome, FilletFaces(fillet), out bool filletEnd) is { } accepted)
                                {
                                    return accepted;
                                }
                                Diagnostic both = FilletLimits.PastBothFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius", filletEnd);
                                return new EngineOutcome(false, static () => default, Failure: both);
                            }
                            // A step beside a corner stands on ChFi3d's own result: the cut alone took a hundred times the call's time (decision 95102)
                            if (options.IsStep)
                            {
                                return new EngineOutcome(false, static () => default, Failure: FilletLimits.LostFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius"));
                            }
                            if (RoundCut(solid, specs, options, out bool lostOpens, out _) is { } recut)
                            {
                                return lostOpens ? recut with { Warnings = [.. recut.Warnings.IsDefault ? [] : recut.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius")] } : recut;
                            }
                            if ((fillet.InternalBuilder().SettledTangentEnds || fillet.InternalBuilder().LeftTangentEnds() ? AtTangentEnds() : null) is { } elsewhere)
                            {
                                return elsewhere;
                            }
                            if (FilletLimits.Feet(solid, chain, specs, options) is { } standing)
                            {
                                return standing;
                            }
                            // Inside edges ending at the rim of a rounded opening, whose corner ChFi3d carries on past the end and takes away (decision 88715)
                            if ((AtOpenings(chain) ?? CarriedOn(() => chain)) is { } opening)
                            {
                                return opening;
                            }
                            Diagnostic lost = FilletLimits.LostFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius");
                            return new EngineOutcome(false, static () => default, Failure: lost);
                        }

                        // Where a rim's arc ends on two concave edges and ChFi3d's faces there aren't tangent to one another, its result
                        // is wrong, though valid: the one made rim first, which is proved, in its place (unit 15T4). A caller who has
                        // left the check out has asked for what the algorithm makes
                        if (options.CheckResult && FilletLimits.InsteadOfAlgorithm(solid, specs, options, fillet, outcome.Shape) is { } proved)
                        {
                            return proved;
                        }

                        // Where two edges meet round a re-entrant corner, ChFi3d mitres them where the ball pivots: Kerf's construction,
                        // which is proved, in its place where it builds them (unit 18E; the owner, decision 2559). Only such corners pay for it
                        // Or, where it can't build them, a failure saying so: ChFi3d's mitre there is wrong
                        if (options.CheckResult)
                        {
                            if (FilletLimits.PivotsInstead(solid, specs, options, (middle, rest) => middle.Fillet(rest, options, null, cancellationToken), out Diagnostic? mitred) is { } pivoted)
                            {
                                return pivoted;
                            }
                            if (mitred is not null)
                            {
                                return new EngineOutcome(false, static () => default, Failure: mitred, MoreFailures: [mitred]);
                            }
                        }

                        // Where two meet at a corner at different angles, ChFi3d's corner can be valid and wrong (unit 18D): held against
                        // what each edge's own fillet has in common, and a failure if it differs
                        if (options.CheckResult && specs.All(s => !s.Varies && s.Radius == specs[0].Radius)
                            && FilletLimits.WrongAtMixedMitre(solid, [.. specs.Select(static s => s.Edge)], outcome.Shape(), Alone, "fillet", "radius", specs[0].Radius, _ => specs[0].Radius) is { } wrong)
                        {
                            // Built as that common part, where it can be (decision 87306)
                            return FilletLimits.ManyEdgeMitres(solid, specs, options, Contours, fillet, Check, FilletLimits.Shared([.. specs.Select(static s => s.Edge)]))
                                ?? new EngineOutcome(false, static () => default, Failure: wrong, MoreFailures: [wrong]);
                        }
                        built = outcome;
                        return outcome;
                    }

                    if (options.IsStep)
                    {
                        return outcome;
                    }

                    // ChFi3d has failed: is it a limit, for radii that differ, where a face just disappears? (decision 1847)
                    if (fit is null && FilletLimits.Fillet(solid, specs, options) is { } mixed)
                    {
                        return mixed;
                    }

                    // Or a rim, or corners and slanted ends, at a limit or not (units 12L and 12M), or a ball between cylinders that
                    // vanishes where they turn tangent (unit 15N)
                    if (FilletLimits.AfterAlgorithm(solid, specs, options) is { } after)
                    {
                        // Its ball on a wall's foot too, where the seam was moved to build it (decision 88718)
                        if (WallNear() is { } standing)
                        {
                            return FilletLimits.Feet(solid, chain, specs, options) ?? standing;
                        }
                        // What these built for an edge isn't its round where the edge's own construction would have been, as where the
                        // seam moved clear of a disc's rim beside a hole lets ChFi3d rest its ball on the hole's edge (review 1's S2): held
                        // to the round as ChFi3d's own result is, by the faces the edges generated (decision 3189)
                        if (options.CheckResult && after.IsDone && after.History is { } history
                            && FilletLimits.OffRound(solid, specs, options, specs.SelectMany(s => history.Generated(s.Edge))))
                        {
                            if (RoundCut(solid, specs, options, out bool afterOpens, out bool afterProud) is { } round)
                            {
                                return afterOpens ? round with { Warnings = [.. round.Warnings.IsDefault ? [] : round.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius")] } : round;
                            }
                            if (!afterProud)
                            {
                                if (CarriedOn(() => chain) is { } carried)
                                {
                                    return carried;
                                }
                                return new EngineOutcome(false, static () => default, Failure: FilletLimits.OffRoundFailure(specs));
                            }
                        }
                        return after;
                    }

                    // Or whole circles mixed with other edges: the rims by their turned tool, then the rest (unit 18E)
                    Diagnostic? overlap = null;
                    if (options.CheckResult && FilletLimits.RimsFirst(solid, specs, options,
                                                                      (middle, rest) => middle.Fillet(rest, options, null, cancellationToken), out overlap) is { } staged)
                    {
                        return staged;
                    }
                    // Or the round cut, on straight edges between planes or whole circles turned about their axis, apart, each contact within
                    // its face: what ChFi3d couldn't build beside a hole across a contact (a disc's rim, review 1's S2), the same answer
                    // as the round made before the hole (decision 3188). Not flush: added material beside the edge, which a
                    // ball can't pass through, leaves it failed
                    if (options.CheckResult && RoundCut(solid, specs, options, out bool failedOpens, out _) is { } failedCut)
                    {
                        return failedOpens ? failedCut with { Warnings = [.. failedCut.Warnings.IsDefault ? [] : failedCut.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius")] } : failedCut;
                    }

                    // Or edges ending where faces meet smoothly, with a seam there or convex and concave together (decision 88703)
                    if (options.CheckResult && fillet.InternalBuilder().LeftTangentEnds() && AtTangentEnds() is { } ending)
                    {
                        return ending;
                    }
                    if (options.CheckResult && FilletLimits.Feet(solid, chain, specs, options) is { } foot)
                    {
                        return foot;
                    }
                    if (options.CheckResult && (AtOpenings(chain) ?? CarriedOn(() => chain)) is { } further)
                    {
                        return further;
                    }
                    ImmutableArray<Diagnostic> faulty = Faulty(fillet, fillet.FaultyContourCount, fillet.FaultyContour, fillet.StripeStatus, specs.Length, "fillet");
                    ImmutableArray<Diagnostic> wrongCorners = PatchedCorners.Reasons(fillet, solid, specs);

                    // Refused for the patch at a corner of three edges: the mitre there, what each round leaves alone in common (decision 87306)
                    if (options.CheckResult && !wrongCorners.IsEmpty
                        && FilletLimits.ManyEdgeMitres(solid, specs, options, Contours, fillet, Check, PatchedCorners.Refused(fillet)) is { } common)
                    {
                        return common;
                    }
                    if (options.CheckResult && wrongCorners.IsEmpty && FilletLimits.RefusedAtPivot(solid, specs) is { } pivot)
                    {
                        faulty = [pivot, .. faulty];
                    }
                    // What failed at a corner says where (decision 195902)
                    if (wrongCorners.IsEmpty && PatchedCorners.Unbuilt(fillet.InternalBuilder(), [.. specs.Select(static s => (s.Edge, s.Largest))], "fillet", "radius") is { IsEmpty: false } unbuilt)
                    {
                        faulty = faulty is [{ Shapes.Length: 0 }] ? unbuilt : [.. unbuilt, .. faulty];
                    }
                    faulty = wrongCorners.IsEmpty ? faulty : faulty is [{ Shapes.Length: 0 }] ? wrongCorners : [.. wrongCorners, .. faulty];
                    if (fit is { } known && FilletLimits.TooLarge(known, specs) is { } tooLarge)
                    {
                        faulty = [tooLarge, .. faulty];
                    }

                    if (overlap is not null)
                    {
                        faulty = [overlap, .. faulty];
                    }
                    laws.NearPatches = faulty.Length > 0 && !wrongCorners.IsEmpty && faulty[0] == wrongCorners[0] && fillet.InternalBuilder().OnlyNearPatches ? new KeptPatches(solid, specs, reported ? null : fillet, patches) : null;

                    // The reason, where it's known: an edge that ends on a seam (OCCT #26655), which couldn't be moved or the result proved (unit 15T4)
                    if (wrongCorners.IsEmpty && faulty[0].Code == FilletDiagnostics.Failed
                        && FilletLimits.EndsOnSeam(solid, [.. specs.Select(static s => s.Edge)], faulty[0].Shapes.Length > 0 && faulty[0].Shapes[0].Type == ShapeKind.Vertex ? [.. faulty.Select(static d => d.Shapes.FirstOrDefault())] : null))
                    {
                        faulty = [Diagnostic.Error(FilletDiagnostics.Failed, OnSeam), .. faulty];
                    }
                    return outcome with { Failure = faulty[0], MoreFailures = faulty[1..] };
                }, Failure, progress, cancellationToken, options.CheckResult ? "The fillet's result" : null, Check);

                EngineOutcome? RoundCut(Shape part, EdgeFillet[] rounds, FilletOptions how, out bool opens, out bool outside)
                {
                    EngineOutcome? round = FilletLimits.RoundCut(part, rounds, how, out opens, out outside);
                    if (round is not null)
                    {
                        regionCut();
                    }
                    return round;
                }

                // Every edge of the contours
                static Edge[] ChainOf(MakeFillet fillet) =>
                    [.. Enumerable.Range(1, fillet.ContourCount).SelectMany(c => Enumerable.Range(1, fillet.NbEdges(c)).Select(j => fillet.Edge(c, j)))];

                // The public operation on a shape made from this one. Its rounds are measured on the answer, not there
                Result<ShapeWithHistory<Shape>> Again(Shape shape, EdgeFillet[] edges) => shape.Fillet(edges, options with { MeasureRounds = false }, null, cancellationToken);

                // Past the end of a face beside the edges, on the part with that face carried on (decision 88714); and inside edges at the rim of a
                // rounded opening (decision 88715). Each is the rounds' own region, shown to be that and to meet nothing else. Not in a step, which stands on
                // ChFi3d's own result (decision 95105)
                EngineOutcome? CarriedOn(Func<Edge[]> chain, EdgeFillet[]? asked = null) => options.IsStep ? null : Own(FilletLimits.CarriedOn(solid, asked ?? specs, options, chain, Again));

                EngineOutcome? AtOpenings(Edge[] chain)
                {
                    if (options.IsStep)
                    {
                        return null;
                    }
                    EngineOutcome? flush = Own(FilletLimits.AtOpenings(solid, specs, options, chain, Again));
                    laws.Flush |= flush is not null;
                    return flush;
                }

                EngineOutcome? Own(EngineOutcome? region)
                {
                    if (region is not null)
                    {
                        regionCut();
                    }
                    return region;
                }

                // ChFi3d's contours of the specs: an edge whose corner is within the radius's tolerance of flat isn't asked (decision 2973)
                MakeFillet Contours(EdgeFillet[] radii)
                {
                    var fillet = new MakeFillet(solid, options.SurfaceForm);
                    FilletTolerances t = options.Tolerances;
                    fillet.SetParams(t.Angular.Radians, t.EdgeChain, t.Parametric, t.Approximation3D, t.Approximation2D, t.Deflection);
                    fillet.SetContinuity(options.InternalContinuity, options.AngularTolerance.Radians);
                    fillet.InternalBuilder().BallCorners = ballCorners;
                    fillet.InternalBuilder().KeepsNearPatches = keepsNear is not null;
                    foreach (EdgeFillet spec in varies ? InOrder(radii) : radii)
                    {
                        Cancellation.ThrowIfRequested(); // Kerf: finding a contour takes time on a large shape
                        if (fillet.InternalBuilder().IsSmooth(spec.Edge, SmoothAngle(spec)))
                        {
                            continue;
                        }
                        if (spec.Law is { } law)
                        {
                            // One law a chain, set once: the resolved specs of a chain's other edges are the same law
                            if (fillet.Contour(spec.Edge) == 0)
                            {
                                FilletLimits.LawChain chain = laws.Laws.Chains.First(c => c.Edges.Any(e => e.IsSame(spec.Edge)));
                                fillet.AddAlong(law.Function(), spec.Edge, chain.Backwards, chain.Start, chain.Chain);
                            }
                        }
                        else
                        {
                            fillet.Add(spec.Radius, spec.Edge);
                        }
                    }
                    return fillet;
                }

                // Radii in the order of the shape's own edges, each as the shape has it: the filling of a corner of several depends on which
                // comes first and which way it runs, and the answer mustn't on how they were picked (review 4). Not for constant radii, whose
                // corners are spheres mostly, and whose results stay as they are
                IEnumerable<EdgeFillet> InOrder(EdgeFillet[] radii)
                {
                    var place = new Dictionary<Shape, (int At, Edge Own)>(ShapeHasher.Instance);
                    foreach (Edge edge in solid.AllEdges())
                    {
                        place.TryAdd(edge, (place.Count, edge));
                    }
                    return radii.Select(s => place.TryGetValue(s.Edge, out var own) ? (own.At, Spec: s with { Edge = own.Own }) : (At: int.MaxValue, Spec: s))
                        .OrderBy(static s => s.At).Select(static s => s.Spec);
                }

                // The faces ChFi3d built, on each of its surfaces
                static IEnumerable<Shape> FilletFaces(MakeFillet fillet)
                {
                    for (int i = 1; i <= fillet.SurfaceCount; i++)
                    {
                        foreach (Shape face in fillet.NewFaces(i))
                        {
                            yield return face;
                        }
                    }
                }

                // ChFi3d on one edge alone, at the radius asked
                Shape? Alone(Edge edge)
                {
                    var single = new MakeFillet(solid, options.SurfaceForm);
                    FilletTolerances t = options.Tolerances;
                    single.SetParams(t.Angular.Radians, t.EdgeChain, t.Parametric, t.Approximation3D, t.Approximation2D, t.Deflection);
                    single.SetContinuity(options.InternalContinuity, options.AngularTolerance.Radians);
                    single.Add(specs[0].Radius, edge);
                    EngineOutcome alone = MakerOutcome.Of(single, default, [solid]);
                    return alone.IsDone ? alone.Shape() : null;
                }

                // And by volume, against what rounding the edges asked, and the chains ChFi3d carries them along, can change (decision
                // 3085): the specs given, as one at a limit is within its tolerance of them; the reaches found once
                Diagnostic? Check(Shape made)
                {
                    if (passed is { } same && same.IsSame(made) && same.Orientation == made.Orientation)
                    {
                        return null;
                    }
                    Diagnostic? problem = Checked(made);
                    passed = problem is null ? made : passed;
                    return problem;
                }

                Diagnostic? Checked(Shape made) =>
                    LooseCorners.Problem(solid, made, specs, laws.Laws.Chains, () => filletReaches.Value)
                    ?? Validity.ToleranceProblem(made, ToleranceLimit(solid, specs.Max(static s => s.Largest)), "The fillet's result")
                    ?? EdgeCrossings.Problem(solid, made, "The fillet's result", FilletDiagnostics.SelfIntersecting, () => filletReaches.Value)
                    ?? FilletLimits.VolumeChangeProblem(solid, made, filletReaches.Value, "The fillet's result", "a fillet of these radii", before: volume)
                    ?? FilletLimits.LeftSharpProblem(solid, made, specs);

                // A face it made passes through another of the part, as a round wider than a wall beside its edge cuts into the space
                // behind it: on a straight edge between planes, the round cut through, with a warning; otherwise the failure stands
                // (lane FF; decision 3179)
                if (options.CheckResult && done.IsFailure && done.Error!.Code == FilletDiagnostics.SelfIntersecting
                    && RoundCut(solid, specs, options, out bool throughOpens, out _) is { } through)
                {
                    // Warned only where the cut opens a face that wasn't beside the edge (review 2's S1: a contact tangent to a hole reads
                    // as a crossing, and the cut is the same right solid, through nothing)
                    Diagnostic opened = FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius");
                    Result<ShapeWithHistory<Shape>> cut = EngineOperation.Run<Shape>(_ => throughOpens ? through with { Warnings = [.. through.Warnings.IsDefault ? [] : through.Warnings, opened] } : through, Failure, progress, cancellationToken,
                                                                                     "The fillet's result", Check);
                    if (cut.IsSuccess)
                    {
                        return cut;
                    }
                }

                // What ChFi3d made isn't valid: as much a failure of it as any (decision 1910). It costs nothing unless that happens
                if (done.TryGetInvalid(out _))
                {
                    Result<ShapeWithHistory<Shape>> invalid = done;

                    // Or it's right, but a face of it narrows to a point that has no vertex (unit 15Q): the vertex put in
                    if (Pinched(done, built, solid, Check, progress, cancellationToken) is { } pinched)
                    {
                        return pinched;
                    }
                    if (FilletLimits.AfterAlgorithm(solid, specs, options) is { } instead)
                    {
                        return EngineOperation.Run<Shape>(_ => instead, Failure, progress, cancellationToken, "The fillet's result", Check);
                    }

                    // Or the round cut, as where ChFi3d fails (decision 3188): a bore beside the edge that the round reaches
                    if (options.CheckResult && RoundCut(solid, specs, options, out bool invalidOpens, out _) is { } recut)
                    {
                        Result<ShapeWithHistory<Shape>> cut = EngineOperation.Run<Shape>(
                            _ => invalidOpens ? recut with { Warnings = [.. recut.Warnings.IsDefault ? [] : recut.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => s.Radius), "fillet", "radius")] } : recut,
                            Failure, progress, cancellationToken, "The fillet's result", Check);
                        if (cut.IsSuccess)
                        {
                            return cut;
                        }
                    }
                    return invalid;
                }
                return done;
            }
        }

        /// <summary>
        /// The most that a radius on these edges can be, from their geometry, without trying: for straight edges between planes
        /// beside a rectangular face, and for whole circles between a plane, cylinder or cone about their axis, where the fillet uses up
        /// the face (and half of it, with the edge opposite too); and beside a face that's a convex polygon of straight edges, where the
        /// contact lines of the edges on it leave nothing of it (a triangular prism's top loop at its inradius). No fillet
        /// above it is tangent to both faces all along: a larger one is refused, or built past a face's end with the warning
        /// <c>fillet.past-face-end</c>. Other things can stop one sooner, and at it the fillet may not be built. Its <see cref="SizeBound.Value"/> is the bound (before 0.11, <c>FilletLimit</c>), with the band within
        /// which a radius is taken as it. Null if the edges say nothing.
        /// </summary>
        /// <returns>The bound, or null; an approximation kept past its tolerance on the way is the result's warning (decision
        /// 2797). Before 0.11 such an approximation threw (decision 3008).</returns>
        /// <remarks>It's for the default options: <see cref="TightCorners.Collapse"/> builds past a corner's radius.</remarks>
        public Result<SizeBound?> FilletRadiusBound(IEnumerable<Edge> edges) =>
            ExpectedFailures.Run((shape, edges), static a => a.shape.FilletRadiusBoundOrThrow(a.edges));

        private SizeBound? FilletRadiusBoundOrThrow(IEnumerable<Edge> edges)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            Shape solid = shape.AsShape();
            Edge[] own = [.. edges];
            Owned(solid, own);
            SizeBound? width = FilletLimits.LargestRadius(solid, own);

            // And the tightest bend in a plane beside the contours they make (decision 2974), found without building. Where ChFi3d
            // can't make the contours at all (a Bézier whose first two poles coincide has no tangent there), the fillet itself fails
            // loudly, so no bend is known: the limit is the width's, as before U4, not an exception (review 1 of lane splinebends)
            IReadOnlyList<FilletLimits.FilletBend> bends;
            try
            {
                var fillet = new MakeFillet(solid);
                foreach (Edge edge in own)
                {
                    fillet.Add(1, edge);
                }
                bends = FilletLimits.FilletBends(solid, fillet);
            }
            catch (Exception e) when (ModelAlgo.IsCaughtFailure(e))
            {
                bends = [];
            }
            SizeBound? bend = null;
            if (bends.Count > 0 && bends.MinBy(static b => b.Limit) is { } tightest && double.IsFinite(tightest.Limit))
            {
                bend = new SizeBound(tightest.Said, tightest.Band);
            }
            return bend is { } b && width is { } w ? (b.Value <= w.Value ? b : w) : bend ?? width;
        }

        /// <summary>
        /// The most that a chamfer's length on these edges can be, from their geometry, without trying, as
        /// <see cref="FilletRadiusBound"/> for a fillet: its <see cref="SizeBound.Value"/> is the bound (before 0.11,
        /// <c>ChamferLimit</c>), with the band within which a length is taken as it. Null if the edges say nothing.
        /// No chamfer longer than this fits on the faces beside the edges: a longer one is refused, or built past a face's end with
        /// the warning <c>fillet.past-face-end</c>. It is an upper bound, not a length known to build: other things can stop a shorter
        /// one, and an edge or face that isn't judged sets no bound. <c>Kerf.Modeling</c>'s <c>FindMaximumChamferDistance</c> finds a
        /// length that builds.
        /// </summary>
        /// <returns>The bound, or null; an approximation kept past its tolerance on the way is the result's warning (decision
        /// 2797). Before 0.11 such an approximation threw (decision 3008).</returns>
        public Result<SizeBound?> ChamferDistanceBound(IEnumerable<Edge> edges) =>
            ExpectedFailures.Run((shape, edges), static a => a.shape.ChamferDistanceBoundOrThrow(a.edges));

        private SizeBound? ChamferDistanceBoundOrThrow(IEnumerable<Edge> edges)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            Shape solid = shape.AsShape();
            Edge[] own = [.. edges];
            Owned(solid, own);
            EdgeChamfer[] specs = [.. own.Select(static e => EdgeChamfer.Symmetric(e, 1))];
            var chamfer = new MakeChamfer(solid);
            foreach (Edge edge in own)
            {
                chamfer.Add(1, edge);
            }
            Face[] faces = [.. own.Select(e => FirstFaceOf(solid, e))];
            IReadOnlyList<FilletLimits.Bend> bends = FilletLimits.Bends(solid, chamfer, specs, faces, ChamferOptions.Default);
            SizeBound? bend = null;
            if (bends.Count > 0)
            {
                FilletLimits.Bend tightest = bends.MinBy(static b => b.Radius);
                bend = new SizeBound(Math.Round(tightest.Radius, 9), tightest.Tolerance);
            }
            SizeBound? width = FilletLimits.LargestChamfer(solid, own);
            SizeBound? bound = bend is { } b && width is { } w ? (b.Value <= w.Value ? b : w) : bend ?? width;

            // Faces that narrow along the edge, or that something in them uses up (decision 89621)
            return FilletLimits.MostOnFaces(solid, specs, faces, bound?.Value) ?? bound;
        }

        /// <summary>The shape with <paramref name="edges"/> chamfered by <paramref name="distance"/> on both faces.</summary>
        public Result<ShapeWithHistory<Shape>> Chamfer(IEnumerable<Edge> edges, double distance, ChamferOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            return shape.Chamfer(edges.Select(e => EdgeChamfer.Symmetric(e, distance)), options, progress, cancellationToken);
        }

        /// <summary>The shape with each edge chamfered as its spec says.</summary>
        /// <exception cref="ArgumentException">No edges, an edge or reference face not of the shape, a spec with no edge (a
        /// <c>default</c> one).</exception>
        public Result<ShapeWithHistory<Shape>> Chamfer(IEnumerable<EdgeChamfer> edges, ChamferOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            options ??= ChamferOptions.Default;
            Shape solid = shape.AsShape();
            EdgeChamfer[] given = [.. edges];
            Owned(solid, given.Select(s => s.Edge));
            var faces = new Face[given.Length];
            for (int i = 0; i < given.Length; i++)
            {
                EdgeChamfer spec = given[i];
                MakerOutcome.Positive(spec.Distance, nameof(edges));
                if (spec.SecondDistance is not null && spec.Angle?.Radians is not null)
                {
                    throw new KernelArgumentException("A chamfer takes a second distance or an angle, not both.", nameof(edges));
                }
                if (spec.SecondDistance is { } d2)
                {
                    MakerOutcome.Positive(d2, nameof(edges));
                }
                faces[i] = spec.ReferenceFace ?? FirstFaceOf(solid, spec.Edge);

                // Two lengths measured from a curved face beside a plane: the same chamfer measured from the plane, the lengths
                // swapped. ChFi3d measured them off a knife edge's curved wall wrongly, valid and silent (SolidCore's 851: 5 on the
                // wall and 62 on the flat gave 179.5 for 9411.9, the piece taken). From the plane it's built right, or fails, loud
                // (lane FF round 3; decision 3196)
                if (options.Mode == ChamferMode.ByDistances && spec.SecondDistance is { } other && spec.Angle?.Radians is null
                    && !faces[i].IsDefault && global::Kerf.Engine.Topology.Brep.Tool.Surface(faces[i], out _) is not (null or PlaneSurface)
                    && solid.AllFaces().FirstOrDefault(f => !f.IsSame(faces[i]) && f.AllEdges().Any(e => e.IsSame(spec.Edge))) is { IsDefault: false } plane
                    && global::Kerf.Engine.Topology.Brep.Tool.Surface(plane, out _) is PlaneSurface)
                {
                    given[i] = spec with { Distance = other, SecondDistance = spec.Distance, ReferenceFace = plane };
                    faces[i] = plane;
                }
            }
            ChamfMode mode = options.Mode switch
            {
                ChamferMode.ByDistances => ChamfMode.ClassicChamfer,
                ChamferMode.ConstantThroat => ChamfMode.ConstThroatChamfer,
                ChamferMode.ConstantThroatWithPenetration => ChamfMode.ConstThroatWithPenetrationChamfer,
                ChamferMode.RollingBall => ChamfMode.ClassicChamfer,
                _ => throw new KernelArgumentOutOfRangeException(nameof(options), options.Mode, "An unknown chamfer mode."),
            };

            // By a ball's radius: the chamfer by its contacts' distances where every edge's section is the same along it, and
            // otherwise the fillet of that radius with its sections' chords put back (lane SC2, decision 3598)
            if (options.Mode == ChamferMode.RollingBall)
            {
                // A second distance equal to the first is the one radius (as Kerf.Modeling passes a single length)
                if (given.Any(static s => (s.SecondDistance is { } second && second != s.Distance) || s.Angle?.Radians is not null))
                {
                    throw new KernelArgumentException("A rolling-ball chamfer takes one distance, the ball's radius, on each edge: not a second distance or an angle.",
                                                      nameof(edges));
                }
                Result<ShapeWithHistory<Shape>> rolled = RollingBallChamfer(shape.AsShape(), given, options, progress, cancellationToken);
                using Cancellation.Scope walked = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                return options.CheckResult ? FilletLimits.SaysRunsOn(solid, [.. given.Select(static s => s.Edge)], rolled, "chamfer") : rolled;
            }

            // Whether a face beside an edge is too narrow for its chamfer, asked before anything is built (lane CRN2, decision 89621). Of the edges
            // asked for, on the caller's shape: not of a step's, whose shape is the call's own (decision 95105)
            FilletLimits.FaceRoom? room = options.CheckResult && !options.IsStep ? FilletLimits.NarrowFaces(solid, given, faces, options) : null;
            if (room?.Narrow is { } narrow && (narrow.Walled || options.NarrowFaces == NarrowFaceChamfer.Refuse))
            {
                // An outside edge's past a concave edge, against what stands there, is refused whatever is asked
                return TooNarrow(narrow, narrow.Walled ? FilletLimits.PastFace.MeetsWhatStands : FilletLimits.PastFace.IsAnOption);
            }
            using Kerf.Engine.Construction.Surfaces.ConstrainedFilling.Remembering corners = Kerf.Engine.Construction.Surfaces.ConstrainedFilling.Remember();
            bool patches = options.KeepsMixedPatches, inTurn = false, arcs = false, wholeFoot = false, ownFoot = false;

            // Past a face's end as asked, or over an opening through the side at an edge's end: the region the chamfers take, whatever their corners and ends (decision 89624), and
            // otherwise as before
            if (room is { Narrow: not null } or { Openings: not null } && FilletLimits.ChamferByRegion(solid, given, faces, options, goesOn: true) is { IsDone: true } on
                && FilletLimits.ChamferRemovesEnd(solid, given, faces, on.Shape()) is null && Region(given, on) is { IsSuccess: true } onward)
            {
                using Cancellation.Scope walked = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                return Kept(RunsOn(Opened(OpensWall(Past(onward, room)))));
            }
            (Result<ShapeWithHistory<Shape>> held, Result<ShapeWithHistory<Shape>>? otherwise) = Made();
            if (inTurn && (otherwise ?? held).IsFailure)
            {
                // As a fillet's: left as ChFi3d makes it, with its warning (decision 95102)
                (patches, inTurn) = (true, false);
                (held, otherwise) = Made();
            }
            using Cancellation.Scope last = Cancellation.Enter(Cancellation.Effective(cancellationToken));
            // In a step, only where it was built and runs on past its edge's end: the region stops it at the wall there (decisions 189606 and 95105)
            Result<ShapeWithHistory<Shape>> result = otherwise is not { } asked ? held : !options.IsStep ? ByRegion(asked)
                : asked.IsSuccess && Region(given) is { IsSuccess: true } stopped ? stopped : asked;
            return Kept(RunsOn(Opened(Narrowed(room is null ? result : Past(result, room)))));

            // Over an opening at an edge's end, never without what the edge ends at: each face beside it can be off for less than half, and the two together leave nothing there
            Result<ShapeWithHistory<Shape>> Kept(Result<ShapeWithHistory<Shape>> made) =>
                room is { Openings: not null } && made.IsSuccess && FilletLimits.TakesEnd(solid, given, made.Value) is { } taken ? Result<ShapeWithHistory<Shape>>.Failure([taken]) : made;

            Result<ShapeWithHistory<Shape>> Opened(Result<ShapeWithHistory<Shape>> made) =>
                options.CheckResult && !options.IsStep ? FilletLimits.SayingOpened(solid, given, options.Mode, made) : made;

            Result<ShapeWithHistory<Shape>> RunsOn(Result<ShapeWithHistory<Shape>> made) =>
                options.CheckResult ? FilletLimits.SaysRunsOn(solid, [.. given.Select(static s => s.Edge)], made, "chamfer") : made;

            // The region doesn't say whether it broke through a wall into a space behind it: asked of the same chamfer cut, as where the region isn't built. An opening at the
            // edge's end is opened where a flat wall of it is left, and isn't where the chamfer takes it whole
            Result<ShapeWithHistory<Shape>> OpensWall(Result<ShapeWithHistory<Shape>> made) =>
                made.IsFailure || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.ThroughWall)
                || !(room?.Openings is { } openings && openings.Where(o => !made.Value.History.IsRemoved(o.Wall)).ToArray() is var left
                    ? left.Any(static o => o.Tells) || (left.Length > 0 && FilletLimits.ChamferOpensWall(solid, given, faces, options))
                    : FilletLimits.ChamferOpensWall(solid, given, faces, options)) ? made
                    : Result<ShapeWithHistory<Shape>>.Success(made.Value, [.. made.Diagnostics,
                        FilletLimits.ThroughWallWarning([.. given.Select(static s => s.Edge)], given.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length")]);

            // A size an error gives is one the faces have room for as well: past a notch the face can be wide enough for the length asked, and not for a smaller one
            Result<ShapeWithHistory<Shape>> Narrowed(Result<ShapeWithHistory<Shape>> made)
            {
                if (made.IsSuccess || !options.CheckResult || options.IsStep || options.NarrowFaces != NarrowFaceChamfer.Refuse || !made.Error!.TryGetValue(DiagnosticValue.Limit, out double limit) || !(limit > 0)
                    || FilletLimits.NarrowestBelow(solid, given, faces, options, limit) is not { } fits)
                {
                    return made;
                }
                Diagnostic said = made.Error.WithValue(DiagnosticValue.Limit, fits);
                said = said with { Message = $"{said.Message} At that size a face beside the edge is too narrow: the most it takes is {fits:G12}." };
                ImmutableArray<Diagnostic> all = [.. made.Diagnostics.Select(d => ReferenceEquals(d, made.Error) ? said : d)];
                return made.TryGetInvalid(out ShapeWithHistory<Shape>? broken) ? Result<ShapeWithHistory<Shape>>.Invalid(broken, all) : Result<ShapeWithHistory<Shape>>.Failure(all);
            }

            // Built past a face's end as asked, but never into a closed space
            Result<ShapeWithHistory<Shape>> Past(Result<ShapeWithHistory<Shape>> made, FilletLimits.FaceRoom room) =>
                room.Narrow is not { } past || made.IsFailure ? FilletLimits.Warned(made, room, inTurn)
                    : FilletLimits.OpensSpace(solid, made.Value.Shape) ? TooNarrow(past, FilletLimits.PastFace.OpensSpace)
                    : FilletLimits.Warned(made, room, inTurn);

            // Refused as too large for a face, with the most that fits where that builds
            Result<ShapeWithHistory<Shape>> TooNarrow(FilletLimits.Narrow narrow, FilletLimits.PastFace past)
            {
                (FilletLimits.MostSaid said, double most) = MostThatBuilds(narrow);
                return Result<ShapeWithHistory<Shape>>.Failure([FilletLimits.FaceTooNarrow(narrow, said, most, past)]);
            }

            // Whether the most a face takes builds, tried a hair under it: at the very size, where a face or a floor is used up to a line, it may fail or go on for minutes.
            // Where something else stops that one with a size of its own, that is tried too, once. Both share a small part
            // of the work a chamfer may take, counted and not timed, so what is said doesn't depend on the machine: past it the size is said as no more than a bound. In a trial
            // itself nothing is tried
            (FilletLimits.MostSaid Said, double Most) MostThatBuilds(FilletLimits.Narrow narrow)
            {
                // The radius of an arc beside the edges is known without a trial
                double most = Math.Min(narrow.Limit, FilletLimits.TightestArc(solid, given, faces, options) ?? double.PositiveInfinity);
                (FilletLimits.MostSaid, double) Said(bool builds) => (most == narrow.Limit ? builds ? FilletLimits.MostSaid.OfFace : FilletLimits.MostSaid.Bound
                    : builds ? FilletLimits.MostSaid.OfOther : FilletLimits.MostSaid.BoundOfOther, most);
                if (ChamferMeet.TrialInForce.Value is not null)
                {
                    return Said(false);
                }
                ChamferMeet.TrialInForce.Value = new ChamferMeet.Trial();
                try
                {
                    for (int trial = 0; trial < 2; trial++)
                    {
                        if (FilletLimits.AtLimit(given, narrow with { Limit = most - Math.Max(FilletLimits.TrialHair * most, 10 * narrow.Tolerance) }) is not { } less)
                        {
                            return (FilletLimits.MostSaid.None, 0);
                        }
                        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(less, options, null, cancellationToken);
                        if (made.IsSuccess || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.WorkLimitReached))
                        {
                            return Said(made.IsSuccess);
                        }
                        if (!(made.Error!.TryGetValue(DiagnosticValue.Limit, out double lesser) || made.Error.TryGetValue(DiagnosticValue.Bound, out lesser)))
                        {
                            return (FilletLimits.MostSaid.None, 0);
                        }
                        if (!FilletLimits.AllOneLength(given) || !(lesser < most) || !(lesser > 0))
                        {
                            break; // another edge's size, say
                        }
                        most = lesser;
                    }
                    return Said(false);
                }
                finally
                {
                    ChamferMeet.TrialInForce.Value = null;
                }
            }

            // Built and held to what is beside the edges; and what it comes to where its region is asked for, null where it isn't
            (Result<ShapeWithHistory<Shape>> Held, Result<ShapeWithHistory<Shape>>? Otherwise) Made()
            {
                // An arc whose chamfer is past the cut it ends at, by the region the whole circle's takes (decision 95502)
                if (options.CheckResult && !options.IsStep && !arcs)
                {
                    using Cancellation.Scope first = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                    if (FilletLimits.ArcsFirst(solid, AskedOf(given), () => FilletLimits.Judge(solid, given, options) is { Above: true }, out arcs) is { } region)
                    {
                        return (region, null);
                    }
                }
                bool cut = false;
                ownFoot = false;
                Result<ShapeWithHistory<Shape>> chamfered = Chamfered(solid, given, faces, () => cut = true);
                bool own = ownFoot;
                patches |= !inTurn; // what the part without its features is made as, to compare
                if (!options.CheckResult || (options.IsStep && chamfered.IsFailure))
                {
                    return (chamfered, null);
                }
                using Cancellation.Scope heeded = Cancellation.Enter(Cancellation.Effective(cancellationToken)); // for the checks, as a fillet's
                Result<ShapeWithHistory<Shape>> held = Held(given, chamfered, cut);
                if (own && !SaysNothing(held) && WholeFoot() is var whole && !OwnRather(held, whole))
                {
                    held = whole;
                }
                return (held, FilletLimits.RegionAsked(solid, given, held));
            }

            // The whole circle's chamfer at a boss's foot (decision 88710), where ChFi3d's own says something or is refused (decision 87809)
            Result<ShapeWithHistory<Shape>> WholeFoot()
            {
                bool cut = false;
                wholeFoot = true;
                try
                {
                    return Held(given, Chamfered(solid, given, faces, () => cut = true), cut);
                }
                finally
                {
                    wholeFoot = false;
                }
            }

            Result<ShapeWithHistory<Shape>> Held(EdgeChamfer[] given, Result<ShapeWithHistory<Shape>> made, bool cut) => !options.CheckResult ? made
                : FilletLimits.WithFeatures(solid, made, AskedOf(given), cut);

            FilletLimits.Asked AskedOf(EdgeChamfer[] given) => new(
                    [.. given.Select(static s => s.Edge)],
                    new FilletLimits.ChamferKind(solid, given, options),
                    options.Mode == ChamferMode.ByDistances && given.All(s => s.Angle is null && s.Distance == given[0].Distance && (s.SecondDistance ?? s.Distance) == s.Distance)
                        ? given[0].Distance : null,
                    given.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", FilletLimits.Judged.Constant,
                    (plain, face, volume) => Chamfered(plain, [.. given.Select(s => s.ReferenceFace is { } own ? s with { ReferenceFace = face(own) } : s)],
                                               [.. faces.Select(face)], static () => { }, volume),
                    outcome => Checked(given, outcome)) { InTurn = inTurn, ArcsTried = arcs };

            Result<ShapeWithHistory<Shape>> Checked(EdgeChamfer[] given, EngineOutcome outcome) =>
                EngineOperation.Run<Shape>(_ => outcome, ChamferFailureDefault, progress, cancellationToken, "The chamfer's result",
                    made => Validity.ToleranceProblem(made, ToleranceLimit(solid, given.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0))), "The chamfer's result")
                            ?? EdgeCrossings.Problem(solid, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting, () => FilletLimits.ChamferReaches(solid, given, options))
                            ?? FilletLimits.LeftSharpProblem(solid, made, given));

            // Refused, as where it uses up a face beside it at a corner: cut as the region it takes, where that's proved, or refused with the most that fits (lane
            // CRN; decisions 189601 and 189604)
            Result<ShapeWithHistory<Shape>> ByRegion(Result<ShapeWithHistory<Shape>> refused)
            {
                if (Region(given) is { IsSuccess: true } built)
                {
                    return built;
                }
                if (!arcs && refused.IsFailure && FilletLimits.OrArcsCut(solid, AskedOf(given), refused) is { IsSuccess: true } region)
                {
                    return region;
                }

                // The most that fits is said only where that length passes every check too, and a thousandth more isn't built the ordinary way either
                return refused.IsSuccess || FilletLimits.MostByRegion(solid, given, faces, options, refused, out EngineOutcome? most) is not { } tooLarge || !tooLarge.TryGetValue(DiagnosticValue.Limit, out double limit)
                    || Region([.. given.Select(s => s with { Distance = limit, SecondDistance = null })], most).IsFailure || Builds(limit * 1.001) ? refused
                    : refused.TryGetInvalid(out ShapeWithHistory<Shape>? broken) ? Result<ShapeWithHistory<Shape>>.Invalid(broken, [tooLarge, .. refused.Diagnostics])
                    : Result<ShapeWithHistory<Shape>>.Failure([tooLarge, .. refused.Diagnostics]);
            }

            bool Builds(double length)
            {
                EdgeChamfer[] more = [.. given.Select(s => s with { Distance = length, SecondDistance = null })];
                bool own = false;
                Result<ShapeWithHistory<Shape>> made = Chamfered(solid, more, faces, () => own = true);
                return Held(more, made, own) is { IsSuccess: true } built && FilletLimits.RegionAsked(solid, more, built) is null;
            }

            Result<ShapeWithHistory<Shape>> Region(EdgeChamfer[] given, EngineOutcome? made = null)
            {
                Result<ShapeWithHistory<Shape>> region = EngineOperation.Run<Shape>(_ => made ?? FilletLimits.ChamferByRegion(solid, given, faces, options) ?? new EngineOutcome(false, static () => default), ChamferFailureDefault,
                    progress, cancellationToken, "The chamfer's result",
                    made => Validity.ToleranceProblem(made, ToleranceLimit(solid, given.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0))), "The chamfer's result")
                            ?? EdgeCrossings.Problem(solid, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting, () => FilletLimits.ChamferReaches(solid, given, options))
                            ?? FilletLimits.VolumeChangeProblem(solid, made, FilletLimits.ChamferReaches(solid, given, options), "The chamfer's result", "a chamfer of these lengths", flatFacesOnly: true)
                            ?? FilletLimits.LeftSharpProblem(solid, made, given));
                return region.IsSuccess ? Held(given, region, true) : region;
            }

            // The chamfer by ChFi3d and Kerf's constructions beside it. volume: the shape's, where it's known. regionCut: called where its own region is cut from the shape, as a
            // fillet's
            Result<ShapeWithHistory<Shape>> Chamfered(Shape solid, EdgeChamfer[] given, Face[] faces, Action regionCut, double? volume = null)
            {
                EdgeChamfer[] specs = given;
                MakeChamfer? built = null;
                bool meetBuilt = false;
                bool sectionAsked = false;
                FilletLimits.Fit? judged = null;
                // The reaches the check by volume holds a result to, found when first asked (decision 3085)
                var angled = new List<FilletLimits.RolledChord>();
                var chamferReaches = new Lazy<IReadOnlyList<(Edge Edge, double Reach)>>(() => FilletLimits.ChamferReaches(solid, given, options), LazyThreadSafetyMode.None);
                Result<ShapeWithHistory<Shape>> done = EngineOperation.Run<Shape>(range =>
                {
                    // A distance and an angle whose contact runs off the reference face onto a tangent face: ChFi3d measures the angle from
                    // that face, wrong and silent; refused, with the face's width, until it's measured from the reference face (lane FF
                    // round 6; decision 3200)
                    if (options.CheckResult && FilletLimits.AngleOffFace(solid, specs, faces) is { } offFace)
                    {
                        // Unless the contact runs past the reference face's end onto a convex round tangent to it, on a straight edge
                        // between planes: there the angle is measured from the reference face, as the chamfer by the two distances that
                        // gives, held to its contacts on the result (the owner's ruling; decision 3604). Only where it was
                        // refused, so nothing else pays. specs is given here, so given changes with it
                        if (options.Mode == ChamferMode.ByDistances)
                        {
                            for (int i = 0; i < specs.Length; i++)
                            {
                                if (specs[i].Angle?.Radians is not null && FilletLimits.AngleOntoRound(solid, specs[i], faces[i]) is { } measured)
                                {
                                    specs[i] = measured.Spec;
                                    angled.Add(measured.Chord);
                                }
                            }
                        }
                        Diagnostic? still = angled.Count == 0 ? offFace : FilletLimits.AngleOffFace(solid, specs, faces);
                        if (still is not null)
                        {
                            return new EngineOutcome(false, static () => default, Failure: still, MoreFailures: [still]);
                        }
                    }

                    // Past a tight corner, where asked: collapsed, beside ChFi3d, which isn't asked (decision 1988)
                    if (FilletLimits.CollapseTightCorners(solid, specs, faces, options) is { } collapsed)
                    {
                        return collapsed;
                    }
                    MakeChamfer chamfer = Contours(specs);

                    // An edge asked for in no contour would be left sharp in a result that says it's done (decision 2972)
                    if (PassedOver(chamfer.InternalBuilder(), specs.Select(static s => (s.Edge, global::Kerf.Engine.Fillets.ChFi3d.SmoothAngle)), "chamfer") is { } passedOver)
                    {
                        return new EngineOutcome(false, static () => default, Failure: passedOver, MoreFailures: [passedOver]);
                    }

                    // A convex edge and a concave one so near that their chamfers overlap on a face, as for a fillet (decision 88712)
                    if (options.CheckResult && specs.Length > 1 && FilletLimits.ChamfersOverlap(solid, Asked(), options.Mode != ChamferMode.ByDistances) is { } apart)
                    {
                        Diagnostic both = FilletLimits.OverlapFailure([.. specs.Select(static s => s.Edge)], apart, "chamfer", "length");

                        // Past a face's width as well, that and the most that fits come first
                        return FilletLimits.Judge(solid, specs, options) is { Above: true } past && FilletLimits.TooLarge(past, specs) is { } wide
                            ? new EngineOutcome(false, static () => default, Failure: wide, MoreFailures: [wide, both])
                            : new EngineOutcome(false, static () => default, Failure: both, MoreFailures: [both]);
                    }

                    // A corner of both kinds with an edge left sharp, as a fillet's (decision 95102)
                    if (options.CheckResult && !patches
                        && FilletLimits.MixedInTurn(solid, [.. specs.Select((s, i) => s with { ReferenceFace = faces[i] })], chamfer.InternalBuilder(), false, static s => s.Edge, FilletLimits.Moved,
                                                    (other, edges) => other.Chamfer(edges, options with { KeepsMixedPatches = true, IsStep = true }, null, cancellationToken)) is { } steps)
                    {
                        inTurn |= solid.IsSame(shape.AsShape());
                        return steps;
                    }

                    // Every edge of the contours, with its own spec, or its chain's, and the face its first length is on
                    (Edge Edge, EdgeChamfer Spec, Face On)[] Asked() => [.. Enumerable.Range(1, chamfer.ContourCount).SelectMany(c =>
                    {
                        Edge[] own = [.. Enumerable.Range(1, chamfer.NbEdges(c)).Select(j => chamfer.Edge(c, j))];
                        return FilletLimits.SidesAlong(solid, own, specs, faces).Select((s, i) => (own[i], specs[s.Spec], s.On));
                    })];

                    // Where the contour bends in a plane beside it, past its tightest radius nothing valid can be built (decision 1985):
                    // refused before ChFi3d, which otherwise made something broken, or wrong. The contours are found by now, without building
                    IReadOnlyList<FilletLimits.Bend> bends = FilletLimits.Bends(solid, chamfer, specs, faces, options);
                    FilletLimits.Fit? width = FilletLimits.Judge(solid, specs, options);

                    // Within tolerance of a limit, a bend's or a face's width, either way, the length is the limit, as a fillet's radius is
                    // (decisions 1898 and 2523): the same result across the band, built or not
                    if (FilletLimits.AtLimit(width, bends, specs) is { } atLimit && atLimit != specs[0].Distance)
                    {
                        specs = [.. specs.Select(s => s with { Distance = atLimit, SecondDistance = s.SecondDistance is null ? null : atLimit })];
                        chamfer = Contours(specs);
                        bends = FilletLimits.Bends(solid, chamfer, specs, faces, options);
                        width = FilletLimits.Judge(solid, specs, options);
                    }

                    judged = width;

                    // Past a bend and past a face's width, what's said to fit is the less of the two (decision 2524)
                    if (options.CheckResult && FilletLimits.TooTight(bends, specs, width, options) is { } refused)
                    {
                        return new EngineOutcome(false, static () => default, Failure: refused, MoreFailures: [refused]);
                    }

                    // Past where a chamfered edge's contact on a face closes to a point, the chamfer asked doesn't meet that face, and nothing
                    // valid is there to build, as past a bend: refused before ChFi3d too (unit 18C)
                    if (options.CheckResult && width is { Above: true, Inset: true } closed && FilletLimits.TooLarge(closed, specs) is { } closes)
                    {
                        return new EngineOutcome(false, static () => default, Failure: closes, MoreFailures: [closes]);
                    }

                    // At a face's limit where the chamfers meet on a convex polyhedron, faces close to a point or a line, which ChFi3d can't
                    // end: the solid cut by the chamfers' planes, proved by their polytope (unit 18C); where it isn't that, as before
                    if (options.CheckResult && width is { AtLimit: true } && FilletLimits.ConvexChamfer(solid, specs, options) is { } convex)
                    {
                        return convex;
                    }

                    // Where it uses up a strip of a face that isn't four-sided, only what's proved, as for a fillet (unit 18E)
                    if (options.CheckResult && width is { AtLimit: true, Strip: true } strip)
                    {
                        Diagnostic usedUp = FilletLimits.TooLarge(strip, specs)!;
                        return FilletLimits.Chamfer(solid, specs, faces, options) ?? new EngineOutcome(false, static () => default, Failure: usedUp, MoreFailures: [usedUp]);
                    }
                    // The foot of a boss touching a wall at its seam, as for a fillet (decision 88716)
                    if (options.CheckResult && !options.IsStep && FilletLimits.ClosedAtTouch(solid, Chain()) && FilletLimits.Feet(solid, Chain(), specs, options) is { } closedFoot)
                    {
                        return closedFoot;
                    }
                    EngineOutcome outcome = MakerOutcome.Of(chamfer, range, [solid],
                                                            () => (width is { } fit ? FilletLimits.TooLarge(fit, specs) : FilletLimits.TooLarge(solid, specs, faces, options))
                                                                  ?? FilletLimits.AtBend(bends, specs)
                                                                  ?? ChamferFailure(chamfer, specs));
                    built = chamfer;

                    // At a bend's limit (the length the radius of a convex arc beside the edges) and past none, where ChFi3d fails, the arc's
                    // inset is a point whatever TightCorners says, so the corner collapsed is the one answer: built so, by its own proved
                    // construction, in place of the failure (lane SC2, decision 3596). Only after ChFi3d has failed
                    if (!outcome.IsDone && options.CheckResult && options.TightCorners == TightCorners.Refuse
                        && bends.Any(static b => b.AtLimit) && !bends.Any(static b => b.Above)
                        && FilletLimits.CollapseTightCorners(solid, specs, faces, options with { TightCorners = TightCorners.Collapse }) is { IsDone: true } atPoint)
                    {
                        return atPoint;
                    }

                    // A straight edge between a plane and a cylinder along it, or two, ChFi3d has failed on (a knife edge, where a round wall
                    // runs out tangent into a flat): the section's prism cut, held to its closed form (lane SC2, decision 3597)
                    if (!outcome.IsDone && options.CheckResult)
                    {
                        sectionAsked = true;
                        if (FilletLimits.SectionChamfer(solid, specs, faces, options) is { IsDone: true } section)
                        {
                            return section;
                        }
                    }

                    // Where ChFi3d failed, its guides may have been moved off their edges (a rational circle's made C2: a tube's cap
                    // whose weights are scaled, where what it built was invalid): ChFi3d again along guides kept to their edges, taken
                    // where it builds on its distance; otherwise the failure goes on as before (lane CHP, decision 3457)
                    if (!outcome.IsDone && options.CheckResult && options.Mode == ChamferMode.ByDistances)
                    {
                        MakeChamfer kept = ChamferMeet.AlongItsEdges(solid, chamfer, specs, faces, options.Tolerance);
                        if (kept.IsDone && !ChamferMeet.OffItsEdges(solid, kept, specs, faces) && new global::Kerf.Engine.Healing.Checks.Analyzer(kept.Shape()).IsValid())
                        {
                            EngineOutcome again = MakerOutcome.Done(kept, [solid],
                                                                    () => (width is { } fit ? FilletLimits.TooLarge(fit, specs) : FilletLimits.TooLarge(solid, specs, faces, options))
                                                                          ?? FilletLimits.AtBend(bends, specs)
                                                                          ?? ChamferFailure(kept, specs));
                            if (again.IsDone)
                            {
                                (chamfer, built, outcome) = (kept, kept, again);
                            }
                        }
                    }

                    // What ChFi3d built along a guide it had smoothed off its edge, its contacts off the distance asked, isn't
                    // the chamfer asked (OCCT keeps such a guide to 1e-3 whatever the shape's size): ChFi3d again with its guides
                    // kept to their edges, and that in its place, built or failed; if that is off too, a failure (unit 15U4)
                    if (outcome.IsDone && options.CheckResult && options.Mode == ChamferMode.ByDistances && ChamferMeet.OffItsEdges(solid, chamfer, specs, faces))
                    {
                        MakeChamfer nearer = ChamferMeet.AlongItsEdges(solid, chamfer, specs, faces, options.Tolerance);

                        // Found off, and not built along its edges either (failed, off, or invalid): refused at once, not carried on to
                        // Kerf's own construction or the checks after, which on a large part ran a minute and more, and seven, before
                        // failing (lane CHP's review; decision 3459)
                        if (!nearer.IsDone || ChamferMeet.OffItsEdges(solid, nearer, specs, faces)
                            || !new global::Kerf.Engine.Healing.Checks.Analyzer(nearer.Shape()).IsValid())
                        {
                            Diagnostic off = OffDistance(specs);
                            return new EngineOutcome(false, static () => default, Failure: off, MoreFailures: [off]);
                        }
                        chamfer = nearer;
                        built = nearer;
                        outcome = MakerOutcome.Done(nearer, [solid],
                                                    () => (width is { } fit ? FilletLimits.TooLarge(fit, specs) : FilletLimits.TooLarge(solid, specs, faces, options))
                                                          ?? FilletLimits.AtBend(bends, specs)
                                                          ?? ChamferFailure(nearer, specs));
                    }

                    // As a fillet's arcs at a foot (decision 88704), and its ends (decision 88703)
                    if (outcome.IsDone && options.CheckResult && Chain() is var arcs && (FilletLimits.AreArcs(arcs) || chamfer.InternalBuilder().SettledTangentEnds)
                        && !options.IsStep && Validity.Problem(outcome.Shape(), "The chamfer") is not null && (FilletLimits.Feet(solid, arcs, specs, options) ?? AtTangentEnds()) is { } feet)
                    {
                        return feet;
                    }
                    if (outcome.IsDone && options.CheckResult && chamfer.InternalBuilder() is { } ended
                        && ((ended.SettledTangentEnds ? ended.LeftTangentEnds() : ended.SharedTangentEnds() && FilletLimits.BothKinds(solid, [.. specs.Select(static s => s.Edge)]))
                            || FilletLimits.MeetAtTouch(solid, Chain())))
                    {
                        if (AtTangentEnds() is { } offSeams)
                        {
                            return offSeams;
                        }
                        Diagnostic guessed = FilletLimits.TangentEndsFailure(solid, [.. specs.Select(static s => s.Edge)], "chamfer", ConvexFirstBuilds());
                        return new EngineOutcome(false, static () => default, Failure: guessed, MoreFailures: [guessed]);
                    }
                    if (outcome.IsDone && options.CheckResult && (chamfer.InternalBuilder().SettledEnds || (Chain() is var ring && FilletLimits.AreArcs(ring) && FilletLimits.EndsAtTouch(solid, ring))))
                    {
                        double longest = specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0));
                        double? near = FilletLimits.OtherWithinReach(solid, Chain(), longest, chamfer: true);
                        if (!chamfer.InternalBuilder().SettledEnds && !wholeFoot && !options.IsStep && near is null
                            && !Chain().SelectMany(static e => e.AllVertices()).Any(v => chamfer.Generated(v).Count > 0))
                        {
                            ownFoot = true; // as a fillet's (decision 87809)
                        }
                        else if ((near is not null || !chamfer.InternalBuilder().SettledEnds) && FilletLimits.Feet(solid, Chain(), specs, options) is { } oneSide)
                        {
                            return oneSide;
                        }
                        else if (near is { } gap)
                        {
                            Diagnostic within = FilletLimits.WithinReachFailure([.. specs.Select(static s => s.Edge)], longest, gap, "chamfer", "length");
                            return new EngineOutcome(false, static () => default, Failure: within, MoreFailures: [within]);
                        }
                    }

                    // Where two meet at a corner at different angles, ChFi3d's corner can be valid and wrong (unit 18D): on a convex
                    // polyhedron, at one length, the chamfer from its planes in its place (unit 18C's construction, proved by its polytope);
                    // otherwise a failure saying so
                    if (outcome.IsDone && options.CheckResult && options.Mode == ChamferMode.ByDistances && specs.All(static s => s.Angle?.Radians is null)
                        && FilletLimits.WrongAtMixedMitre(solid, [.. specs.Select(static s => s.Edge)], outcome.Shape(), AloneChamfer, "chamfer", "length", specs[0].Distance,
                                                           e => specs.Where(s => s.Edge.IsSame(e)).Max(static s => Math.Max(s.Distance, s.SecondDistance ?? s.Distance)),
                                                           OneLength() ? () => FilletLimits.ConvexChamferVolume(solid, [.. specs.Select(static s => s.Edge)], specs[0].Distance) : null) is { } wrong)
                    {
                        if (OneLength() && FilletLimits.ConvexChamferInstead(solid, [.. specs.Select(static s => s.Edge)], specs[0].Distance) is { } planes)
                        {
                            return planes;
                        }
                        return new EngineOutcome(false, static () => default, Failure: wrong, MoreFailures: [wrong]);
                    }
                    // Where ChFi3d deleted a face beside the edge that the chamfer doesn't wholly take away, as a bore whose rim it
                    // reaches: the cut in its place, or a failure saying so, as a fillet's (review 1's S1; decision 3189)
                    if (outcome.IsDone && options.CheckResult && FilletLimits.LostBeside(solid, specs, faces, options, f => chamfer.IsDeleted(f), outcome.Shape(), out bool chamferPastBoth))
                    {
                        // As a fillet's (decision 3607)
                        if (chamferPastBoth)
                        {
                            if (FilletLimits.PastBothAccepted(solid, specs, faces, options, outcome, specs.SelectMany(s => chamfer.Generated(s.Edge)), out bool chamferEnd) is { } accepted)
                            {
                                return accepted;
                            }
                            Diagnostic both = FilletLimits.PastBothFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length", chamferEnd);
                            return new EngineOutcome(false, static () => default, Failure: both);
                        }
                        if (options.IsStep)
                        {
                            return new EngineOutcome(false, static () => default, Failure: FilletLimits.LostFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length"));
                        }
                        if (ChamferCut(solid, specs, faces, options, false, out bool lostOpens) is { } recut)
                        {
                            return lostOpens ? recut with { Warnings = [.. recut.Warnings.IsDefault ? [] : recut.Warnings, FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length")] } : recut;
                        }
                        if ((chamfer.InternalBuilder().SettledTangentEnds || chamfer.InternalBuilder().LeftTangentEnds() ? AtTangentEnds() : null) is { } elsewhere)
                        {
                            return elsewhere;
                        }
                        if (FilletLimits.Feet(solid, Chain(), specs, options) is { } standing)
                        {
                            return standing;
                        }
                        Diagnostic lost = FilletLimits.LostFailure([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length");
                        return new EngineOutcome(false, static () => default, Failure: lost);
                    }
                    if (outcome.IsDone)
                    {
                        // Past the end of a face beside the edge, where ChFi3d built it (a face narrowed only at the edge's ends, as by a
                        // notch at each): 3183's warning, as a fillet's there, which Judge refuses to ChFi3d and the cut builds (SCP review
                        // 2's F4; decision 3609). It was built without a word (on base too). Only where Judge found the length
                        // above a face's width, so nothing else pays
                        if (options.CheckResult && judged is { Above: true, Inset: false } over)
                        {
                            // Not where it took the part's section beside the corner at an end of the edge (SCP review 3's R3-2; 3609)
                            if (FilletLimits.ChamferRemovesEnd(solid, specs, faces, outcome.Shape()) is { } removes)
                            {
                                return new EngineOutcome(false, static () => default, Failure: removes, MoreFailures: [removes]);
                            }
                            Edge[] overEdges = [.. specs.Select(static s => s.Edge)];
                            outcome = outcome with
                            {
                                Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings,
                                            FilletLimits.PastFaceEndWarning(overEdges, specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length", over.Limit)],
                            };
                        }

                        // Run on past a wall its edge ends at, where that couldn't be stopped: said (decision 87802)
                        if (options.CheckResult && FilletLimits.PastEdgeEnds(solid, chamfer).ToArray() is { Length: > 0 } runsOn)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. runsOn] };
                        }

                        // Or closed there with a patch that cuts into the part (decision 87807)
                        if (options.CheckResult && FilletLimits.CutIn(solid, Chain(), v => [.. chamfer.Generated(v)], "chamfer", outcome.Warnings).ToArray() is { Length: > 0 } cutIn)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. cutIn] };
                        }

                        // And a corner of an outside edge and an inside one, filled with a patch, as a fillet's (decision 95101)
                        if (MixedCorners.Warnings(solid, chamfer.InternalBuilder(), "chamfer", outcome.Warnings) is { Length: > 0 } mixedCorners)
                        {
                            outcome = outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, .. mixedCorners] };
                        }

                        // A corner's filling further from its edges than their tolerance, kept as OCCT keeps it: said (decision 2797)
                        return chamfer.CornerStrays is { } strays
                            ? outcome with { Warnings = [.. outcome.Warnings.IsDefault ? [] : outcome.Warnings, CornerWarning(strays)] }
                            : outcome;
                    }
                    if (FilletLimits.Chamfer(solid, specs, faces, options) is { } limit)
                    {
                        return limit;
                    }

                    // Or its faces carried on until they meet, where it failed at a corner (units 15U, 15V), within its work budget
                    if (!options.CheckResult || options.IsStep)
                    {
                        return outcome;
                    }
                    if (chamfer.InternalBuilder().LeftTangentEnds() && AtTangentEnds() is { } ending)
                    {
                        return ending;
                    }
                    if (FilletLimits.Feet(solid, Chain(), specs, options) is { } foot)
                    {
                        return foot;
                    }
                    if (chamfer.InternalBuilder().SharedTangentEnds() && FilletLimits.BothKinds(solid, [.. specs.Select(static s => s.Edge)]))
                    {
                        return new EngineOutcome(false, static () => default, Failure: FilletLimits.TangentEndsFailure(solid, [.. specs.Select(static s => s.Edge)], "chamfer", ConvexFirstBuilds()), MoreFailures: Failures(outcome));
                    }

                    // The edges ChFi3d chamfers: those asked for and those that run on smoothly from them
                    Edge[] Chain() => [.. Enumerable.Range(1, chamfer.ContourCount).SelectMany(c => Enumerable.Range(1, chamfer.NbEdges(c)).Select(j => chamfer.Edge(c, j)))];
                    if (ChamferMeet.Build(solid, chamfer, specs, faces, options, out ChamferMeet.Budget? spent, out ChamferMeet.Unproved? unproved) is { } met)
                    {
                        meetBuilt = true;
                        return met;
                    }
                    return spent is not null ? new EngineOutcome(false, static () => default, Failure: SpentFailure(spent, options, "ChFi3d failed, and building its faces until they meet"), MoreFailures: Failures(outcome))
                        : unproved is { } tooLittle ? new EngineOutcome(false, static () => default, Failure: UnprovedFailure(tooLittle, specs), MoreFailures: Failures(outcome))
                        : TangentEndFailure(solid, chamfer, specs) is { } tangentEnd ? new EngineOutcome(false, static () => default, Failure: tangentEnd, MoreFailures: Failures(outcome))
                        : outcome;
                }, ChamferFailureDefault, progress, cancellationToken, options.CheckResult ? "The chamfer's result" : null, Check);

                EngineOutcome? AtTangentEnds() =>
                    FilletLimits.AtTangentEnds(solid, [.. specs.Select((s, i) => s with { ReferenceFace = faces[i] })], static s => s.Edge, FilletLimits.Moved, together: false,
                                               (other, edges) => other.Chamfer(edges, options, null, cancellationToken));

                bool ConvexFirstBuilds() =>
                    FilletLimits.ConvexFirstBuilds(solid, [.. specs.Select((s, i) => s with { ReferenceFace = faces[i] })], static s => s.Edge, FilletLimits.Moved,
                                                   (other, edges) => other.Chamfer(edges, options, null, cancellationToken));

                // One length on both faces of every edge
                bool OneLength() => specs.All(s => (s.SecondDistance ?? s.Distance) == s.Distance && s.Distance == specs[0].Distance);

                // ChFi3d on one edge alone, as its spec asks
                Shape? AloneChamfer(Edge edge)
                {
                    int i = Array.FindIndex(specs, s => s.Edge.IsSame(edge));
                    var single = new MakeChamfer(solid);
                    single.InternalBuilder()._stopsAtWalls = true;
                    single.SetMode(mode);
                    if (specs[i].SecondDistance is { } d2)
                    {
                        single.Add(specs[i].Distance, d2, edge, faces[i]);
                    }
                    else
                    {
                        single.Add(specs[i].Distance, edge);
                    }
                    EngineOutcome alone = MakerOutcome.Of(single, default, [solid]);
                    return alone.IsDone ? alone.Shape() : null;
                }

                // The chamfer with its contours found, not built
                MakeChamfer Contours(EdgeChamfer[] lengths)
                {
                    var chamfer = new MakeChamfer(solid);
                    chamfer.InternalBuilder()._stopsAtWalls = true; // a chamfer stops at its edge's end (decision 87801)
                    chamfer.SetMode(mode);
                    for (int i = 0; i < lengths.Length; i++)
                    {
                        Cancellation.ThrowIfRequested();
                        EdgeChamfer spec = lengths[i];
                        if (spec.Angle?.Radians is { } angle)
                        {
                            chamfer.AddDA(spec.Distance, angle, spec.Edge, faces[i]);
                        }
                        else if (spec.SecondDistance is { } d2)
                        {
                            chamfer.Add(spec.Distance, d2, spec.Edge, faces[i]);
                        }
                        else
                        {
                            chamfer.Add(spec.Distance, spec.Edge);
                        }
                    }
                    return chamfer;
                }

                // And by volume, as a fillet's is (decision 3085)
                Diagnostic? Check(Shape made) =>
                    Validity.ToleranceProblem(made, ToleranceLimit(solid, specs.Max(s => Math.Max(s.Distance, s.SecondDistance ?? 0.0))), "The chamfer's result")
                    ?? FilletLimits.RolledChordsProblem(made, angled, "The chamfer's result")
                    ?? EdgeCrossings.Problem(solid, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting, () => chamferReaches.Value)
                    ?? FilletLimits.VolumeChangeProblem(solid, made, chamferReaches.Value, "The chamfer's result", "a chamfer of these lengths", flatFacesOnly: true, before: volume)
                    ?? FilletLimits.LeftSharpProblem(solid, made, specs);

                // ChFi3d said it was done but what it made is broken, or failed a check, on a straight edge between a plane and a cylinder
                // along it (with the wall as the edge's first face, the knife edge's chamfer was "Bad orientation of subshape" where with
                // the flat first ChFi3d fails and the section's cut is asked): the section's cut, held to its closed form, as where ChFi3d
                // fails, so the answer doesn't hang on which face is first (lane SC2, review 1's B1; decision 3597). Not
                // after a refusal before ChFi3d, nor where the work budget ran out or an edge was left out
                if (options.CheckResult && !done.IsSuccess && built is not null && !sectionAsked
                    && !done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded)
                    && FilletLimits.SectionChamfer(solid, specs, faces, options) is { IsDone: true } bySection)
                {
                    Result<ShapeWithHistory<Shape>> sectioned = EngineOperation.Run<Shape>(_ => bySection, ChamferFailureDefault, progress, cancellationToken, "The chamfer's result", Check);
                    if (sectioned.IsSuccess)
                    {
                        return sectioned;
                    }
                }

                // A face it made passes through another of the part, as a chamfer wider than a wall beside its edge cuts into the space
                // behind it: on a straight edge between planes, the chamfer cut through, with a warning, as a fillet's (lane FF;
                // decision 3179)
                if (options.CheckResult && done.IsFailure && done.Error!.Code == FilletDiagnostics.SelfIntersecting
                    && ChamferCut(solid, specs, faces, options, false, out bool throughOpens) is { } through)
                {
                    Diagnostic opened = FilletLimits.ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)),
                                                                         "chamfer", "length");
                    Result<ShapeWithHistory<Shape>> cut = EngineOperation.Run<Shape>(_ => throughOpens ? through with { Warnings = [.. through.Warnings.IsDefault ? [] : through.Warnings, opened] } : through, ChamferFailureDefault, progress, cancellationToken,
                                                                                     "The chamfer's result", Check);
                    if (cut.IsSuccess)
                    {
                        return cut;
                    }
                }

                // ChFi3d failed, or built something broken, past the end of a face beside the edge that ends at a convex edge: the chamfer
                // as if the face went on, cut where the part is, with a warning (lane FF round 2; decision 3183). Or where
                // nothing is past a face, on straight edges between planes with their contacts within their faces: the chamfer cut, as
                // where a pin joined under a face beside the edge meets its contact line (decision 3188), the tools flush
                // with the faces where standing out past them would cut the pin. A size refused at a limit, an edge left out, or a time
                // limit run out stands
                if (options.CheckResult && done.IsFailure && done.Error!.Code != FilletDiagnostics.SelfIntersecting
                    && judged is not { AtLimit: true }
                    && !done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded))
                {
                    Edge[] cutEdges = [.. specs.Select(static s => s.Edge)];
                    double longest = specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0));
                    EngineOutcome? instead = null;
                    if (judged is { Above: true, Inset: false } past)
                    {
                        if (PastFaceEnd(solid, specs, faces, options, out bool opens) is { } beyond)
                        {
                            Diagnostic warned = FilletLimits.PastFaceEndWarning(cutEdges, longest, "chamfer", "length", past.Limit);
                            instead = beyond with { Warnings = opens ? [warned, FilletLimits.ThroughWallWarning(cutEdges, longest, "chamfer", "length")] : [warned] };
                        }
                    }
                    // Two lengths aren't judged before ChFi3d; its failure says what fits on the face the longer is measured on, and past
                    // that face's end the chamfer is built as one length's is (review 2's S3)
                    else if (judged is null
                             && done.Diagnostics.FirstOrDefault(static d => d.Code == FilletDiagnostics.TooLarge) is { } tooLarge2
                             && tooLarge2.TryGetValue(DiagnosticValue.Limit, out double fits2)
                             && PastFaceEnd(solid, specs, faces, options, out bool opens2) is { } beyond2)
                    {
                        Diagnostic warned = FilletLimits.PastFaceEndWarning(cutEdges, longest, "chamfer", "length", fits2);
                        instead = beyond2 with { Warnings = opens2 ? [warned, FilletLimits.ThroughWallWarning(cutEdges, longest, "chamfer", "length")] : [warned] };
                    }
                    else if (ChamferCut(solid, specs, faces, options, true, out bool opens) is { } cutInstead)
                    {
                        instead = opens ? cutInstead with { Warnings = [.. cutInstead.Warnings.IsDefault ? [] : cutInstead.Warnings, FilletLimits.ThroughWallWarning(cutEdges, longest, "chamfer", "length")] } : cutInstead;
                    }
                    if (instead is { } built2)
                    {
                        Result<ShapeWithHistory<Shape>> cut = EngineOperation.Run<Shape>(_ => built2, ChamferFailureDefault, progress, cancellationToken, "The chamfer's result", Check);
                        if (cut.IsSuccess)
                        {
                            return cut;
                        }
                    }
                }

                // What ChFi3d made is broken at a corner: its faces carried on until they meet instead, if that's proved (units 15U,
                // 15V), within its work budget, under the caller's token. Not where what's broken is that construction's own, which
                // would build the same again and fail the same checks (unit 15AQ)
                ChamferMeet.Budget? tooLong = null;
                ChamferMeet.Unproved? tooLittle = null;
                if (done.TryGetInvalid(out _) && built is not null && !meetBuilt)
                {
                    EngineOutcome? instead;
                    using (Cancellation.Enter(Cancellation.Effective(cancellationToken)))
                    {
                        instead = ChamferMeet.Build(solid, built, specs, faces, options, out tooLong, out tooLittle);
                    }
                    if (instead is { } outcome)
                    {
                        Result<ShapeWithHistory<Shape>> met = EngineOperation.Run<Shape>(_ => outcome, ChamferFailureDefault, progress, cancellationToken, "The chamfer's result", Check);
                        if (met.IsSuccess)
                        {
                            return met;
                        }
                    }
                }

                // What ChFi3d made is broken: say it's the chamfer at this length that couldn't be built, not only what's wrong with it
                if (done.TryGetInvalid(out ShapeWithHistory<Shape>? invalid) && done.Error is { } error)
                {
                    ImmutableArray<Diagnostic> all = done.Diagnostics;
                    // Not after a refusal by volume, where a smaller length isn't the remedy (review 1)
                    if (!error.Message.StartsWith(VolumeRefused, StringComparison.Ordinal))
                    {
                        all = all.Replace(error, error with { Message = $"{error.Message} {CouldNotBuild(specs)}" });
                    }

                    // Past a face's width, which ChFi3d is still asked (decision 1898), that's why: said first, as where it fails (unit 18E)
                    if (judged is { Above: true } past && FilletLimits.TooLarge(past, specs) is { } tooLarge && !all.Any(d => d.Code == FilletDiagnostics.TooLarge))
                    {
                        all = [tooLarge, .. all];
                    }
                    if (SeamEnded())
                    {
                        all = [.. all, Diagnostic.Error(FilletDiagnostics.Failed, ChamferOnSeam)];
                    }
                    return Result<ShapeWithHistory<Shape>>.Invalid(invalid, tooLong is not null ? [SpentFailure(tooLong, options, "ChFi3d's chamfer was broken at a corner, and building its faces until they meet"), .. all]
                                                                 : tooLittle is { } refused ? [UnprovedFailure(refused, specs), .. all] : all);
                }
                return !done.IsSuccess && SeamEnded() ? Result<ShapeWithHistory<Shape>>.Failure([.. done.Diagnostics, Diagnostic.Error(FilletDiagnostics.Failed, ChamferOnSeam)]) : done;

                EngineOutcome? ChamferCut(Shape part, EdgeChamfer[] cuts, Face[] references, ChamferOptions how, bool flushToo, out bool opens) =>
                    Region(FilletLimits.ChamferCut(part, cuts, references, how, flushToo, out opens));

                EngineOutcome? PastFaceEnd(Shape part, EdgeChamfer[] cuts, Face[] references, ChamferOptions how, out bool opens) =>
                    Region(FilletLimits.PastFaceEnd(part, cuts, references, how, out opens));

                EngineOutcome? Region(EngineOutcome? made)
                {
                    if (made is not null)
                    {
                        regionCut();
                    }
                    return made;
                }

                bool SeamEnded() => FilletLimits.EndsOnSeam(solid, [.. specs.Select(static s => s.Edge)]);
            }
        }
    }

    private static string At(in Point3D p) => FilletLimits.At(p);

    // The warnings for the fillet's creases past the angular tolerance, each with its edge in the result
    // Kerf (decision 2797): the warning for a corner's filling kept further from its edges than their tolerance
    // A figure that isn't finite is no measure: said as unmeasured, never a diagnostic value (lane FIN, decision 3485)
    private static Diagnostic CornerWarning((double Largest, double Tolerance, bool Measured, Point3D At) strays) => strays.Measured && double.IsFinite(strays.Largest)
        ? Diagnostic.Warning(GeometryDiagnostics.ConversionInexact, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The corner's filling at {At(strays.At)} is up to {strays.Largest:G3} from the edges it meets, past their tolerance of {strays.Tolerance:G3}: OCCT's filling, kept, there being no exact form."))
            .WithValue("largest", strays.Largest).WithValue("tolerance", strays.Tolerance)
        : Diagnostic.Warning(GeometryDiagnostics.ConversionInexact, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The corner's filling at {At(strays.At)} couldn't be confirmed within {strays.Tolerance:G3} of the edges it meets: no bound on its distance from them could be proved. OCCT's filling, kept."))
            .WithValue("tolerance", strays.Tolerance);

    internal static ImmutableArray<Diagnostic> Creased(MakeFillet fillet, Func<Shape> made)
    {
        var creases = fillet.InternalBuilder().EnvelopeCreaseWarnings;
        if (creases.Count == 0)
        {
            return [];
        }

        Edge[] edges = [.. made().AllEdges().Where(e => !global::Kerf.Engine.Topology.Brep.Tool.Degenerated(e))];
        return
        [
            .. creases.Select(crease =>
            {
                Point3D middle = crease.Curve.Value(0.5);
                foreach (Edge e in edges)
                {
                    var curve = new global::Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e);
                    if (curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter())).DistanceTo(middle) < 1.0e-6)
                    {
                        return crease.Warning.WithShapes(e);
                    }
                }

                return crease.Warning;
            }),
        ];
    }

    // ChFi3d's own failure, as the operation would have given it
    private static ImmutableArray<Diagnostic> Failures(EngineOutcome outcome) =>
        outcome.Failure is { } known ? (outcome.MoreFailures.IsDefaultOrEmpty ? [known] : [known, .. outcome.MoreFailures])
        : outcome.Report is { } report ? OperationDiagnostics.FromReport(report, Failure) : [Failure];

    extension(Face face)
    {
        /// <summary>The planar face with its corners at <paramref name="vertices"/> rounded to <paramref name="radius"/>
        /// (OCCT's <c>BRepFilletAPI_MakeFillet2d</c>); its history maps each vertex to its new edge.</summary>
        public Result<ShapeWithHistory<Face>> Fillet2D(IEnumerable<Vertex> vertices, double radius, bool checkResult = true) =>
            // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
            // failure and a fit kept past its tolerance its warning, never a throw
            InexactFits.Watched(() => face.Fillet2DWatched(vertices, radius, checkResult));

        private Result<ShapeWithHistory<Face>> Fillet2DWatched(IEnumerable<Vertex> vertices, double radius, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(vertices);
            MakerOutcome.Positive(radius, nameof(radius));
            Vertex[] corners = Corners(face, vertices);
            Face f = face;
            if (Seam(f, corners, Asked(true, radius, radius)) is { } seam)
            {
                return Result<ShapeWithHistory<Face>>.Failure(seam);
            }
            return Planar(f, [.. corners.Select(static v => new Corner2D(v, default, default))], new Size2D(true, radius, radius), checkResult);
        }

        /// <summary>The planar face with its corners at <paramref name="vertices"/> chamfered by <paramref name="distance"/>
        /// along both edges, or <paramref name="secondDistance"/> along the second.</summary>
        public Result<ShapeWithHistory<Face>> Chamfer2D(IEnumerable<Vertex> vertices, double distance, double? secondDistance = null, bool checkResult = true) =>
            // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
            // failure and a fit kept past its tolerance its warning, never a throw
            InexactFits.Watched(() => face.Chamfer2DWatched(vertices, distance, secondDistance, checkResult));

        private Result<ShapeWithHistory<Face>> Chamfer2DWatched(IEnumerable<Vertex> vertices, double distance, double? secondDistance = null, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(vertices);
            MakerOutcome.Positive(distance, nameof(distance));
            double second = secondDistance ?? distance;
            MakerOutcome.Positive(second, nameof(secondDistance));
            Vertex[] corners = Corners(face, vertices);
            Face f = face;
            // A closed edge's seam fails here as it does for Fillet2D, before the corner's two edges are looked for
            if (Seam(f, corners, Asked(false, distance, second)) is { } seam)
            {
                return Result<ShapeWithHistory<Face>>.Failure(seam);
            }
            (Edge, Edge)[] pairs = [.. corners.Select(v => EdgesAt(f, v))];
            if (ChamfersTooLong(pairs, distance, second) is { } tooLong)
            {
                return Result<ShapeWithHistory<Face>>.Failure(tooLong);
            }
            if (ChamfersAllButUseUp(pairs, new Size2D(false, distance, second)) is { } sliver)
            {
                return Result<ShapeWithHistory<Face>>.Failure(sliver);
            }
            return Planar(f, [.. corners.Select((v, i) => new Corner2D(v, pairs[i].Item1, pairs[i].Item2))], new Size2D(false, distance, second), checkResult);
        }

        /// <summary>
        /// The planar face with the corners between each pair of its edges chamfered: <paramref name="distance"/> along the
        /// first edge of the pair and <paramref name="secondDistance"/> (by default the same) along the second.
        /// </summary>
        /// <exception cref="ArgumentException">The face is null, or a pair's edges don't meet at a vertex, or meet at both
        /// their ends (an arc and its chord), where which corner is meant isn't known: give it with the form taking each
        /// corner's vertex (decision 3113).</exception>
        /// <exception cref="ArgumentOutOfRangeException">A distance isn't more than zero.</exception>
        public Result<ShapeWithHistory<Face>> Chamfer2D(IEnumerable<(Edge First, Edge Second)> corners, double distance, double? secondDistance = null, bool checkResult = true) =>
            // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
            // failure and a fit kept past its tolerance its warning, never a throw
            InexactFits.Watched(() => face.Chamfer2DWatched(corners, distance, secondDistance, checkResult));

        private Result<ShapeWithHistory<Face>> Chamfer2DWatched(IEnumerable<(Edge First, Edge Second)> corners, double distance, double? secondDistance = null, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(corners);
            MakerOutcome.Positive(distance, nameof(distance));
            double second = secondDistance ?? distance;
            MakerOutcome.Positive(second, nameof(secondDistance));
            MakerOutcome.NotNull(face, nameof(face));
            (Edge, Edge)[] pairs = [.. corners];
            Vertex[] vertices = [.. pairs.Select(static p => CommonVertex(p.Item1, p.Item2))];
            if (ChamfersTooLong(pairs, distance, second) is { } tooLong)
            {
                return Result<ShapeWithHistory<Face>>.Failure(tooLong);
            }
            if (ChamfersAllButUseUp(pairs, new Size2D(false, distance, second)) is { } sliver)
            {
                return Result<ShapeWithHistory<Face>>.Failure(sliver);
            }
            return Planar(face, [.. vertices.Select((v, i) => new Corner2D(v, pairs[i].Item1, pairs[i].Item2))], new Size2D(false, distance, second), checkResult);
        }

        /// <summary>
        /// The planar face with each corner chamfered: <paramref name="distance"/> along the corner's
        /// <see cref="ValueTuple{T1, T2}.Item2">First</see> edge, one of the two that meet at it, and
        /// <paramref name="secondDistance"/> (by default the same) along the other. The corner is named by its vertex, so
        /// two edges that meet at both their ends (an arc and its chord) are chamfered where asked (decision 3113).
        /// </summary>
        /// <exception cref="ArgumentException">The face is null, a corner isn't a vertex between two of the face's edges,
        /// or its first edge isn't one of them.</exception>
        /// <exception cref="ArgumentOutOfRangeException">A distance isn't more than zero.</exception>
        public Result<ShapeWithHistory<Face>> Chamfer2D(IEnumerable<(Vertex Corner, Edge First)> corners, double distance, double? secondDistance = null, bool checkResult = true) =>
            // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
            // failure and a fit kept past its tolerance its warning, never a throw
            InexactFits.Watched(() => face.Chamfer2DWatched(corners, distance, secondDistance, checkResult));

        private Result<ShapeWithHistory<Face>> Chamfer2DWatched(IEnumerable<(Vertex Corner, Edge First)> corners, double distance, double? secondDistance = null, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(corners);
            MakerOutcome.Positive(distance, nameof(distance));
            double second = secondDistance ?? distance;
            MakerOutcome.Positive(second, nameof(secondDistance));
            MakerOutcome.NotNull(face, nameof(face));
            Face f = face;
            Corner2D[] asked = [.. corners.Select(c => Ordered(f, c.Corner, c.First))];
            (Edge, Edge)[] pairs = [.. asked.Select(static c => (c.First, c.Second))];
            if (ChamfersTooLong(pairs, distance, second) is { } tooLong)
            {
                return Result<ShapeWithHistory<Face>>.Failure(tooLong);
            }
            if (ChamfersAllButUseUp(pairs, new Size2D(false, distance, second)) is { } sliver)
            {
                return Result<ShapeWithHistory<Face>>.Failure(sliver);
            }
            return Planar(f, asked, new Size2D(false, distance, second), checkResult);
        }
    }

    // A corner by its vertex and first edge: the other edge is the face's other one at the vertex
    private static Corner2D Ordered(Face face, Vertex corner, Edge first)
    {
        MakerOutcome.NotNull(corner, "corners");
        MakerOutcome.NotNull(first, "corners");
        (Edge a, Edge b) = EdgesAt(face, corner);
        return first.IsSame(a) ? new Corner2D(corner, a, b)
            : first.IsSame(b) ? new Corner2D(corner, b, a)
            : throw new KernelArgumentException("A corner's first edge isn't one of the two edges that meet at it.", "corners");
    }

    // How much of each edge the chamfers take, along it, and how many of them share it
    private static List<(Edge Edge, double Along, int Count)> Taken((Edge First, Edge Second)[] pairs, double first, double second)
    {
        var taken = new List<(Edge Edge, double Along, int Count)>();
        void Take(Edge edge, double along)
        {
            int at = taken.FindIndex(t => t.Edge.IsSame(edge));
            if (at < 0)
            {
                taken.Add((edge, along, 1));
            }
            else
            {
                taken[at] = (edge, taken[at].Along + along, taken[at].Count + 1);
            }
        }

        foreach ((Edge e1, Edge e2) in pairs)
        {
            Take(e1, first);
            Take(e2, second);
        }
        return taken;
    }

    // A chamfer's distances are along its edges, so how much of an edge it leaves, or how far past it it runs, is known
    // before anything is built: within the tolerance of using an edge up, either way, but not exactly, it is refused as a
    // sliver, saying which and by how much. Built, OCCT's builder merged the two ends into one vertex, or left two unjoined at one point
    // (decision 2884, round 6)
    private static Diagnostic? ChamfersAllButUseUp((Edge First, Edge Second)[] pairs, Size2D size)
    {
        var found = new List<Diagnostic>();
        foreach ((Edge edge, double along, int count) in Taken(pairs, size.Size, size.Second))
        {
            double excess = along - Measurement.MeasureOperations.IntegrateLengthOrThrow(edge);
            // Using it up exactly isn't refused here: the face OCCT makes then has two vertices at one point unjoined,
            // which the check of the result refuses, saying so, and which a caller not checking may heal (the modelling
            // layer's chamfer of a 10 by 2 rectangle's short side's corners by 1, healed into a valid face of area 19)
            if (Math.Abs(excess) >= Precision.Confusion() * 1e-3 && Math.Abs(excess) < Precision.Confusion())
            {
                found.Add(Sliver(size, excess, edge, count == 2));
            }
        }
        return found.Count switch
        {
            0 => null,
            1 => found[0],
            _ => Diagnostic.Error(FilletDiagnostics.LeavesSliver, found[0].Message + string.Create(CultureInfo.InvariantCulture,
                     $" It would do the same to {found.Count - 1} more edge{(found.Count == 2 ? "" : "s")}.")).WithShapes(found.SelectMany(static d => d.Shapes)),
        };
    }

    // Kerf: a 2D chamfer reaches along each of its two edges by its distance there, and two at an edge's ends share it. Past
    // the edge's length the chamfers overlap or pass its end, and MakeFillet2d built a valid face of the wrong shape: a 10 by
    // 2 rectangle with both corners of a short side chamfered 2.5 kept its area of 20, its corners outside it (decision
    // 2867). Refused, naming the edge, with the most each chamfer could reach along it as the limit.
    private static Diagnostic? ChamfersTooLong((Edge First, Edge Second)[] pairs, double first, double second)
    {
        foreach ((Edge edge, double along, int count) in Taken(pairs, first, second))
        {
            double length = Measurement.MeasureOperations.IntegrateLengthOrThrow(edge);
            if (along > length + Precision.Confusion())
            {
                string message = string.Create(CultureInfo.InvariantCulture,
                    $"The chamfer is too long for its edge: the edge is {length:G6} long, and the {(count == 1 ? "chamfer takes" : "chamfers at its ends take")} {along:G6} of it, so {(count == 1 ? "it would pass the edge's end" : "they would overlap")}.");
                return Diagnostic.Error(FilletDiagnostics.TooLarge, message).WithShapes(edge).WithValue(DiagnosticValue.Limit, length / count);
            }
        }

        return null;
    }

    // A vertex on one edge of the face only is the seam of a closed edge (a disc's circle), not a corner: ChFi2d found no
    // arc there and said ComputationError, which read as a radius too large. Refused as the vertex that isn't a corner it
    // is, under ChFi2d's own code for that; the 2D operations fail rather than skip a vertex, as their history maps each
    // vertex given to its new edge (decision 2884)
    private static Diagnostic? Seam(Face face, Vertex[] corners, string asked)
    {
        foreach (Vertex v in corners)
        {
            Edge[] at = [.. face.AllEdges().Where(e => e.AllVertices().Any(w => w.IsSame(v)))];
            if (at.Length == 1)
            {
                return Diagnostic.Error(FilletDiagnostics.ConnectionError,
                    $"The vertex at {Where(v.Point)} is the seam of a closed edge of the face, where the edge meets itself, not a corner between "
                    + $"two of its edges, so {asked} can't be made there.").WithShapes([v]);
            }
        }
        return null;
    }

    // A corner of a 2D fillet or chamfer: its vertex, and for a chamfer the two edges it joins (OCCT's AddChamfer takes them)
    private readonly record struct Corner2D(Vertex Vertex, Edge First, Edge Second);

    // What was asked: a fillet's radius (Size, twice), or a chamfer's distances along its first and second edges
    private readonly record struct Size2D(bool Fillet, double Size, double Second)
    {
        // Scaled, each size then rounded to six figures, so that a size named in a message is the very one built
        public Size2D Scaled(double factor) => new(Fillet, Round(Size * factor), Round(Second * factor));

        private static double Round(double size) =>
            double.Parse(size.ToString("G6", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture);

        public string Text => Asked(Fillet, Size, Second);
    }

    // What was asked, for the messages: "a fillet of radius 2", "a chamfer of 1", "a chamfer of 1 and 2", each size as
    // the shortest text that reads back as it
    private static string Asked(bool fillet, double size, double second) =>
        fillet ? string.Create(CultureInfo.InvariantCulture, $"a fillet of radius {size:R}")
        : second == size ? string.Create(CultureInfo.InvariantCulture, $"a chamfer of {size:R}")
        : string.Create(CultureInfo.InvariantCulture, $"a chamfer of {size:R} and {second:R}");

    // Too small is judged on what was built, not predicted (decision 2884, round 3). Round 2's formula for the least size
    // a corner takes (r / tan(θ/2) against the tolerance) let through radii that OCCT's builder then failed at corners
    // under 45 degrees, and named sizes that didn't build; a chamfer's distances along its edges said nothing of the
    // chamfer's own edge, 2d·sin(θ/2), which went under the tolerance at sharp corners. So the result is built and each
    // edge it made or cut back is measured: one shorter than Confusion is a size too small. OCCT's builder failing at a
    // corner ("command not done"), or a face that isn't valid, is the same only where a larger size is then shown to
    // build at that corner alone; otherwise its failure stands. A size is named only once it has been built there
    private static Result<ShapeWithHistory<Face>> Planar(Face face, Corner2D[] corners, Size2D size, bool checkResult)
    {
        Result<ShapeWithHistory<Face>> done = Build(face, corners, size, checkResult);
        if (done.IsSuccess)
        {
            return done;
        }
        // A size that all but uses up an edge leaves a sliver of it, or none and a gap, which OCCT's check calls an
        // unorientable face: said as that, naming the edge, never as too small (decision 2884, round 4)
        if (done.TryGetInvalid(out ShapeWithHistory<Face>? bad))
        {
            Diagnostic? gap = null;
            try
            {
                gap = Gap(face, corners, size, bad);
            }
            catch (Exception e) when (IsPortBug(e))
            {
                // A bug in the reading of the face, never taken as no gap: the failure as it was, then the fault
                return Result<ShapeWithHistory<Face>>.Invalid(bad, Compose(done.Diagnostics, "reading the face it made for a sliver", null, [FailureDiagnostics.ToDiagnostic(e)]));
            }
            catch (Exception e) when (IsOcctFailure(e))
            {
                // OCCT failing to measure the face: no gap read, and the failure stands
            }
            if (gap is not null)
            {
                return Result<ShapeWithHistory<Face>>.Invalid(bad, gap);
            }
        }
        if (!Small(done.Error!))
        {
            return Unsettled(done, corners, size, null, null);
        }

        // The corner at fault: named by the failure where it knows, else the first that fails alone
        Diagnostic cause = done.Error!;
        Corner2D? culprit = null;
        if (cause.Shapes.Length > 0 && corners.FirstOrDefault(c => c.Vertex.IsSame(cause.Shapes[0])) is { Vertex.IsDefault: false } named)
        {
            culprit = named;
        }
        else
        {
            foreach (Corner2D c in corners)
            {
                Result<ShapeWithHistory<Face>> alone = Build(face, [c], size, true);
                if (IsFault(alone))
                {
                    // The size asked failed with no corner named: its own failure names none, and only the notice names
                    // the corner that was being built alone when the fault came
                    return Interrupted(done, cause, size.Text, size.Fillet, null, c.Vertex, $"building the corner at {Where(c.Vertex.Point)} alone at the size asked", alone);
                }
                if (alone.IsFailure && Small(alone.Error!))
                {
                    (culprit, cause) = (c, alone.Error!);
                    break;
                }
            }
        }
        if (culprit is not { } corner)
        {
            return Unsettled(done, corners, size, null, null);
        }
        // ChFi2d finding no arc is a size too large as often as one too small: only that corner's own failure, not one a
        // neighbouring fillet's left too little edge for, is taken further
        if (cause.Code == FilletDiagnostics.SizeNotComputed)
        {
            Result<ShapeWithHistory<Face>> own = Build(face, [corner], size, true);
            if (IsFault(own))
            {
                return Interrupted(done, cause, size.Text, size.Fillet, corner.Vertex, corner.Vertex, $"building the corner at {Where(corner.Vertex.Point)} alone at the size asked", own);
            }
            if (own.IsSuccess)
            {
                return done;
            }
        }

        // A few doublings from twice the size (from the tolerance, for a size far below it), at that corner alone, each
        // judged as the size asked was: built, its edges measured and the face checked
        double factor = Math.Max(2, Precision.Confusion() / Math.Min(size.Size, size.Second));
        double lastFactor = factor;
        Size2D? builds = null;
        for (int tries = 0; tries < 16 && builds is null; tries++, factor *= 2)
        {
            lastFactor = factor;
            Size2D tried = size.Scaled(factor);
            Result<ShapeWithHistory<Face>> larger = Build(face, [corner], tried, true);
            if (IsFault(larger))
            {
                // A bug met while trying a larger size is reported after the asked size's own failure, not taken as a size
                // that didn't build, nor put down to the size asked
                return Interrupted(done, cause, size.Text, size.Fillet, corner.Vertex, corner.Vertex, $"trying a larger size ({tried.Text}) at the corner at {Where(corner.Vertex.Point)}", larger);
            }
            if (larger.IsSuccess)
            {
                builds = tried;
            }
        }
        bool shortEdge = cause.Code == FilletDiagnostics.TooSmall;
        if (builds is null && !shortEdge)
        {
            // Nothing larger built either: not shown to be too small, so the failure stands, in plain words
            return Unsettled(done, corners, size, corner, lastFactor);
        }
        if (builds is null)
        {
            // An edge under the tolerance, and no larger size tried built: said as it is, not as too small
            return Result<ShapeWithHistory<Face>>.Failure(Diagnostic.Error(FilletDiagnostics.Failed, string.Create(CultureInfo.InvariantCulture,
                $"{Capital(size.Text)} can't be built at the corner at {Where(corner.Vertex.Point)}: {cause.Message}, and no larger "
                + $"{(size.Fillet ? "radius" : "chamfer")} tried, up to {lastFactor:G3} times as large, built there.")).WithShapes([corner.Vertex]));
        }

        string why = shortEdge ? cause.Message
            : cause.Code == DiagnosticCode.InvalidResult ? "the face it makes isn't valid"
            : cause.Code == FilletDiagnostics.SizeNotComputed ? (size.Fillet ? "no arc of that radius was found touching both of its edges so near the corner"
                                                            : "its ends couldn't both be placed on the edges so near the corner")
            : "the kernel couldn't build its edges so near the corner";
        Size2D b = builds.Value;
        string shown = size.Fillet ? string.Create(CultureInfo.InvariantCulture, $" A radius of {b.Size:R} was shown to build there.")
                                   : $" {Capital(b.Text)} was shown to build there.";
        string message = $"{Capital(size.Text)} is too small to build at the corner at {Where(corner.Vertex.Point)}: {why}.{shown}";
        return Result<ShapeWithHistory<Face>>.Failure(Diagnostic.Error(FilletDiagnostics.TooSmall, message).WithShapes([corner.Vertex]));
    }

    // A failure of OCCT's builder (an engine.* code) the judgement above can't settle, in plain words: what was asked, at
    // which corner where that's known, that the kernel's builder failed there, and, where larger sizes were tried, that
    // none built. OCCT's own words ("the algorithm couldn't complete: command not done") reached the message, the leak of
    // decision 2881; why it failed isn't known, so nothing is said of it (decision 2884, round 7). A fault, an
    // exception that isn't OCCT's and so a bug in the port, keeps its own diagnostic after the plain one, for reporting.
    // Any other failure (ChFi2d's own statuses, an invalid face) is returned as it was
    private static Result<ShapeWithHistory<Face>> Unsettled(Result<ShapeWithHistory<Face>> done, Corner2D[] corners, Size2D size, Corner2D? culprit, double? tried)
    {
        Diagnostic error = done.Error!;
        if (!error.Code.Value.StartsWith("engine.", StringComparison.Ordinal))
        {
            return done;
        }
        Vertex? corner = culprit?.Vertex
            ?? (error.Shapes.Length > 0 && corners.FirstOrDefault(c => c.Vertex.IsSame(error.Shapes[0])) is { Vertex.IsDefault: false } named ? named.Vertex : null);
        return Result<ShapeWithHistory<Face>>.Failure(PlainFailure(error, size.Text, size.Fillet, corner, tried));
    }

    private static bool IsFault(Result<ShapeWithHistory<Face>> result) => result.IsFailure && result.Error!.Code == DiagnosticCode.EngineFault;

    // The one classifier for exceptions caught in the 2D fillet and chamfer path (decision 2884, round 9): OCCT's own
    // failure to do what it was asked, which may be judged (didn't build, too small, no gap), against a bug in the port
    // (an exception of the kinds the engine catches that isn't OCCT's: a null reference, a bad cast, an index out of
    // range…), which never is, and always reaches the caller as an kerf.engine-fault diagnostic. The engine's own guard
    // (EngineOperation.Run, and Build's catch at each corner) makes the same split when it turns an exception into a
    // diagnostic: OCCT's failures get their engine.* code, anything else kerf.engine-fault
    internal static bool IsOcctFailure(Exception e) => Refusal.IsFailure(e);

    internal static bool IsPortBug(Exception e) => Kerf.Engine.Foundation.FailureDiagnostics.IsBug(e);

    /// <summary>
    /// The one composer of a 2D fillet's or chamfer's failure (decision 2884, rounds 9 and 10): the asked size's own
    /// failure first, in the words it would have had; then, where a step after it met a fault, the notice
    /// (<see cref="FilletDiagnostics.InterruptedByFault"/>) saying what was being tried and where (<paramref name="tried"/> says both), the
    /// corner <paramref name="at"/> its shape, followed by the fault's own entries. With no step named, the fault's entries
    /// follow the asked size's own failure directly (the size asked itself met the fault, which its own words say).
    /// </summary>
    internal static ImmutableArray<Diagnostic> Compose(ImmutableArray<Diagnostic> own, string? tried, Vertex? at, ImmutableArray<Diagnostic> faults)
    {
        if (faults.IsDefaultOrEmpty)
        {
            return own;
        }
        if (tried is null)
        {
            return [.. own, .. faults];
        }
        Diagnostic notice = Diagnostic.Error(FilletDiagnostics.InterruptedByFault, $"While {tried}, the kernel met a fault (a bug); its details follow.");
        if (at is { } shape)
        {
            notice = notice.WithShapes([shape]);
        }
        return [.. own, notice, .. faults];
    }

    // The asked size's own failure where a later step stopped the judgement of it: an edge under the tolerance said as
    // that (not as too small, no larger size having been shown to build), OCCT's builder failing in plain words, anything
    // else as it was
    private static ImmutableArray<Diagnostic> OwnFailure(Result<ShapeWithHistory<Face>> done, Diagnostic cause, string asked, bool fillet, Vertex? corner)
    {
        if (cause.Code == FilletDiagnostics.TooSmall)
        {
            Diagnostic shortEdge = Diagnostic.Error(FilletDiagnostics.Failed,
                $"{Capital(asked)} can't be built{(corner is { } v ? $" at the corner at {Where(v.Point)}" : "")}: {cause.Message}.");
            return corner is { } at ? [shortEdge.WithShapes([at])] : [shortEdge];
        }
        return cause.Code.Value.StartsWith("engine.", StringComparison.Ordinal) ? PlainFailure(cause, asked, fillet, corner, null) : done.Diagnostics;
    }

    /// <summary>
    /// The failure where a step after the size asked (the corner built alone, a larger size tried) met a fault: the asked
    /// size's own failure, naming <paramref name="ownCorner"/> only where its own failure showed that corner, then the
    /// notice of what was being tried at <paramref name="tried"/>'s corner (<paramref name="at"/>), then the fault
    /// (decision 2884, rounds 9 and 10).
    /// </summary>
    internal static Result<ShapeWithHistory<Face>> Interrupted(Result<ShapeWithHistory<Face>> done, Diagnostic cause, string asked, bool fillet, Vertex? ownCorner, Vertex at,
                                                    string tried, Result<ShapeWithHistory<Face>> faulted)
    {
        ImmutableArray<Diagnostic> faults = [.. faulted.Diagnostics.Where(static d => d.Code == DiagnosticCode.EngineFault)];
        ImmutableArray<Diagnostic> all = Compose(OwnFailure(done, cause, asked, fillet, ownCorner), tried, at, faults);
        return done.TryGetInvalid(out ShapeWithHistory<Face>? bad) ? Result<ShapeWithHistory<Face>>.Invalid(bad, all) : Result<ShapeWithHistory<Face>>.Failure(all);
    }

    // The plain words for a failure of OCCT's builder: what was asked, where, that the builder failed there, and where
    // larger sizes were tried that none built. Of OCCT's own failures nothing more is known, so nothing is said of why;
    // a fault, an exception that isn't OCCT's and so a bug in the port, does say why, so the message says it is one and
    // its own diagnostic follows, for reporting (round 8)
    internal static ImmutableArray<Diagnostic> PlainFailure(Diagnostic error, string asked, bool fillet, Vertex? corner, double? tried)
    {
        bool fault = error.Code == DiagnosticCode.EngineFault;
        string where = corner is { } v ? $" at the corner at {Where(v.Point)}" : "";
        string there = corner is null ? "" : "there ";
        string how = fault ? $"failed {there}through a fault in the kernel (a bug); its details follow" : $"failed {there}without saying why";
        string larger = tried is { } factor
            ? string.Create(CultureInfo.InvariantCulture, $" No larger {(fillet ? "radius" : "chamfer")} tried there, up to {factor:G3} times as large, built either.")
            : "";
        Diagnostic plain = Diagnostic.Error(FilletDiagnostics.Failed, $"{Capital(asked)} couldn't be built{where}: the kernel's 2D fillet and chamfer builder {how}.{larger}");
        if (corner is { } at)
        {
            plain = plain.WithShapes([at]);
        }
        return Compose([plain], null, corner, fault ? [error] : []);
    }

    // The failures a size too small may cause: an edge under the tolerance (Build's own), OCCT's builder failing in the
    // middle of a corner, a face that isn't valid, or ChFi2d finding no arc between two arcs so near their corner (a
    // radius of 1e-8 where two arcs meet at 2 degrees)
    internal static bool Small(Diagnostic failure) =>
        failure.Code == FilletDiagnostics.TooSmall || failure.Code == DiagnosticCode.InvalidResult || failure.Code == FilletDiagnostics.SizeNotComputed || BuildFailures.Contains(failure.Code.Value);

    // OCCT's builder failing to make what it was asked (StdFail_NotDone, Standard_ConstructionError, Standard_DomainError).
    // Not kerf.engine-fault, an exception that isn't OCCT's, which is a bug in the port: a larger size happening to build
    // would hide it behind "a radius of … was shown to build there" (round 4)
    private static readonly HashSet<string> BuildFailures = new(StringComparer.Ordinal)
    {
        "engine.not-done", "engine.construction-error", "engine.domain-error",
    };

    // What a sliver's message says: what was asked, how much of which edge it would leave, and why
    private static Diagnostic Sliver(Size2D size, double excess, Edge edge, bool bothEnds)
    {
        Point3D a = edge.AllVertices()[0].Point, b = edge.AllVertices()[^1].Point;
        double tolerance = Precision.Confusion();
        string what = size.Fillet ? "fillet" : "chamfer";
        string from = $"the edge from {Where(a)} to {Where(b)}";
        // OCCT's 2D fillet drops an edge it uses up exactly, and builds; its chamfer drops the edge too but leaves the face
        // open there, two of its vertices at one point unjoined (a 10 square's corner chamfered 10: three edges, not valid),
        // so only a smaller chamfer is offered
        string instead = size.Fillet ? "A size that uses the edge up exactly, or leaves more of it, may build."
                                     : "A smaller chamfer, leaving more of the edge, may build.";
        // The amounts in six figures: three rounded one just under the tolerance up to it ("leave only 1E-07 …, less than
        // the tolerance of 1E-07")
        string message = Math.Abs(excess) < tolerance * 1e-3 && !size.Fillet
            ? $"{Capital(size.Text)} would use up {from} exactly, which a 2D chamfer can't: the face it makes is left open there, two of its "
              + $"vertices at one point unjoined. {instead}"
            : excess > 0
                ? string.Create(CultureInfo.InvariantCulture,
                    $"{Capital(size.Text)} would {(bothEnds ? $"overlap the {what} at the other end of {from} by {excess:G6}" : $"end {excess:G6} past the far end of {from}")}, "
                    + $"within the kernel's tolerance of {tolerance:G3}, so it can't be told whether {(bothEnds ? "they meet" : "it uses the edge up")}. {instead}")
                : string.Create(CultureInfo.InvariantCulture,
                    $"{Capital(size.Text)} would leave only {-excess:G6} of {from}, less than the kernel's tolerance of {tolerance:G3}, as "
                    + $"{(bothEnds ? $"the {what}s at its two ends all but meet" : $"the {what} all but uses that edge up")}. {instead}");
        return Diagnostic.Error(FilletDiagnostics.LeavesSliver, message).WithShapes([edge]);
    }

    // How far the fillets or chamfers at an edge's ends reach past its length (less than nought: how much of it they
    // leave), along the edge's own curve, never by the straight line: round 5's chord fell far short on an arc edge (a
    // semicircle of radius 5 chamfered from both ends all but to its middle was said to leave 1.57 of its 15.7), and past
    // half a turn isn't even monotone. Nor from the vertices OCCT made, which it merges where two come within the
    // tolerance, so that both new edges end at one point and the gap between them reads as nought. A chamfer reaches along
    // each edge by the distance asked for it there, as ChFi2d measures it, along the edge; a fillet to where its circle
    // touches the edge, the foot from its centre, measured along the edge from the corner (`LengthAlong`, the measure the
    // wire fillet uses too). Null where no end's reach is known
    private static double? Excess(Edge edge, Corner2D[] corners, Size2D size, Func<Vertex, Edge?> newEdgeAt)
    {
        Vertex[] ends = [.. edge.AllVertices()];
        if (ends.Length < 2 || ends[0].IsSame(ends[1]))
        {
            return null;
        }
        double reach = 0;
        bool any = false;
        foreach (Vertex end in ends)
        {
            if (corners.FirstOrDefault(c => c.Vertex.IsSame(end)) is not { Vertex.IsDefault: false } corner)
            {
                continue;
            }
            double? along = size.Fillet ? FilletReach(edge, end, newEdgeAt(end))
                : corner.First.IsSame(edge) ? size.Size
                : corner.Second.IsSame(edge) ? size.Second
                : null;
            if (along is not { } a)
            {
                return null;
            }
            any = true;
            reach += a;
        }
        return any ? reach - Measurement.MeasureOperations.IntegrateLengthOrThrow(edge) : null;
    }

    // How far along an edge from its corner a fillet's arc touches it: the foot on the edge's curve from the arc's centre
    // nearest the arc's own end there, measured along the edge
    private static double? FilletReach(Edge edge, Vertex corner, Edge? arc)
    {
        if (arc is not { IsDefault: false } made || !made.ToCurve().TryGetCircle(out Circle3D circle) || !edge.TryGetCurve(out Curve3D? curve, out _))
        {
            return null;
        }
        Point3D near = made.AllVertices().MinBy(v => OffEdge(edge, v.Point)).Point;
        ImmutableArray<CurvePoint> feet = Geometry.GeometryOperations.ProjectOrFail(curve, circle.Origin);
        if (feet.IsEmpty)
        {
            return null;
        }
        Point3D foot = feet.MinBy(f => f.Point.DistanceTo(near)).Point;
        return edge.LengthAlong(corner, foot);
    }

    // How far a point is from an edge's curve, or from its nearer end where that's nearer
    private static double OffEdge(Edge edge, Point3D point)
    {
        double off = edge.AllVertices().Min(v => v.Point.DistanceTo(point));
        if (edge.TryGetCurve(out Curve3D? curve, out _) && Geometry.GeometryOperations.ProjectOrFail(curve, point) is { IsEmpty: false } feet)
        {
            off = Math.Min(off, feet[0].Distance);
        }
        return off;
    }

    // Two vertices of the face made nearer than the tolerance, which OCCT's builder leaves where the edge between them was
    // all but used up (a 10 by 2 rectangle's short side between fillets of 0.99999999 at its ends, 2e-8 apart), traced back
    // to the edge of the face they were on: each is a corner's new edge's end or one of the face's vertices left as it was.
    // It reads only a face OCCT's check refused; were the face given already to have two vertices that near (a sliver of
    // its own), a later failure for another reason would be put down to the size, which a face that near-degenerate
    // invites anyway
    private static Diagnostic? Gap(Face face, Corner2D[] corners, Size2D size, ShapeWithHistory<Face> bad)
    {
        GapProbe.Value?.Invoke();
        double tolerance = Precision.Confusion();
        ImmutableArray<Vertex> made = bad.Shape.AllVertices();
        var found = new List<(double Apart, Edge Edge, bool BothEnds)>();
        for (int i = 0; i < made.Length; i++)
        {
            for (int j = i + 1; j < made.Length; j++)
            {
                double apart = made[i].Point.DistanceTo(made[j].Point);
                if (made[i].IsSame(made[j]) || apart >= tolerance)
                {
                    continue;
                }
                Vertex? u = Origin(face, corners, bad, made[i]), w = Origin(face, corners, bad, made[j]);
                if (u is not { } from || w is not { } to || from.IsSame(to)
                    || face.AllEdges().FirstOrDefault(e => e.AllVertices().Any(v => v.IsSame(from)) && e.AllVertices().Any(v => v.IsSame(to))) is not { IsDefault: false } edge)
                {
                    continue;
                }
                bool bothEnds = corners.Any(c => c.Vertex.IsSame(from)) && corners.Any(c => c.Vertex.IsSame(to));
                if (!found.Any(f => f.Edge.IsSame(edge)))
                {
                    found.Add((apart, edge, bothEnds));
                }
            }
        }
        if (found.Count == 0)
        {
            return null;
        }
        Edge? NewEdgeAt(Vertex v) =>
            corners.Any(c => c.Vertex.IsSame(v)) && bad.History.Generated(v).FirstOrDefault(g => g.Type == ShapeKind.Edge) is { IsDefault: false } g
                ? g.As<Edge>() : null;
        Diagnostic first = Sliver(size, Excess(found[0].Edge, corners, size, NewEdgeAt) ?? -found[0].Apart, found[0].Edge, found[0].BothEnds);
        return found.Count == 1 ? first
            : Diagnostic.Error(FilletDiagnostics.LeavesSliver, first.Message + string.Create(CultureInfo.InvariantCulture,
                  $" It would do the same to {found.Count - 1} more edge{(found.Count == 2 ? "" : "s")}.")).WithShapes(found.Select(static f => (Shape)f.Edge));
    }

    // The vertex of the face a vertex of the result comes from: the corner whose new edge ends there, or the face's own
    // vertex at that point
    private static Vertex? Origin(Face face, Corner2D[] corners, ShapeWithHistory<Face> bad, Vertex v)
    {
        foreach (Corner2D c in corners)
        {
            if (bad.History.Generated(c.Vertex).Any(g => g.Type == ShapeKind.Edge && g.As<Edge>().AllVertices().Any(x => x.IsSame(v))))
            {
                return c.Vertex;
            }
        }
        foreach (Vertex own in face.AllVertices())
        {
            if (own.Point.DistanceTo(v.Point) < Precision.Confusion())
            {
                return own;
            }
        }
        return null;
    }

    // Test seams, never set in production: a step to run at the start of each build (given the first size asked of it),
    // and at the start of each reading of a face for a sliver, so that tests can make a fault happen where they need one.
    // Per flow, so that a test's seam reaches only its own calls
    internal static readonly AsyncLocal<Action<double>?> BuildProbe = new();

    internal static readonly AsyncLocal<Action?> GapProbe = new();

    private static Result<ShapeWithHistory<Face>> Build(Face face, Corner2D[] corners, Size2D size, bool checkResult) =>
        EngineOperation.Run<Face>(range =>
        {
            BuildProbe.Value?.Invoke(size.Size);
            var maker = new MakeFillet2D(face);
            if (maker.Status() != ConstructionError.Ready)
            {
                return new EngineOutcome(false, static () => default, Failure: Planar(maker.Status(), null, size.Text));
            }
            var made = new List<(Vertex Corner, Edge Edge)>(corners.Length);
            foreach (Corner2D c in corners)
            {
                Edge edge;
                try
                {
                    edge = size.Fillet ? maker.AddFillet(c.Vertex, size.Size) : maker.AddChamfer(c.First, c.Second, c.Vertex, size.Size, size.Second);
                }
                catch (Exception e) when (IsOcctFailure(e) || IsPortBug(e))
                {
                    // Which corner OCCT's builder failed at, for the judgement of too small; a bug in the port becomes
                    // kerf.engine-fault here (FromException), which no judgement takes as a size
                    ImmutableArray<Diagnostic> failed = OperationDiagnostics.FromException(e);
                    return new EngineOutcome(false, static () => default, Failure: failed[0].WithShapes([c.Vertex]), MoreFailures: failed[1..]);
                }
                if (maker.Status() != ConstructionError.IsDone)
                {
                    return new EngineOutcome(false, static () => default, Failure: Planar(maker.Status(), c.Vertex, size.Text));
                }
                made.Add((c.Vertex, edge));
            }
            maker.Build(range);
            if (!maker.IsDone)
            {
                return new EngineOutcome(false, static () => default, Failure: Planar(maker.Status(), null, size.Text));
            }

            // The history by hand: OCCT's Modified takes only edges (BRepFilletAPI_MakeFillet2d casts), so the
            // generic history of the face's vertices would throw. Each corner generated its new edge; each edge cut
            // back is modified into its descendant. Each is measured as it goes: one shorter than the tolerance is a size
            // too small for its corner
            double tolerance = Precision.Confusion();
            var history = new History();
            foreach ((Vertex corner, Edge edge) in made)
            {
                history.AddGenerated(corner, edge);
                history.Remove(corner);
                if (Short(edge, tolerance, corner, size.Fillet ? "the arc it makes" : "the edge it makes") is { } tooShort)
                {
                    return new EngineOutcome(false, static () => default, Failure: tooShort);
                }
            }
            foreach (Edge e in face.AllEdges())
            {
                if (maker.IsModified(e))
                {
                    Edge cut = maker.DescendantEdge(e);
                    history.AddModified(e, cut);
                    double left = Measurement.MeasureOperations.IntegrateLengthOrThrow(cut);
                    if (left < tolerance)
                    {
                        // What's left of an edge, not the fillet, is under the tolerance: the size all but uses the edge up
                        bool bothEnds = e.AllVertices().All(v => made.Any(m => m.Corner.IsSame(v)));
                        Edge? NewEdgeAt(Vertex v) => made.FirstOrDefault(m => m.Corner.IsSame(v)) is { Corner.IsDefault: false } m ? m.Edge : null;
                        double excess = Excess(e, corners, size, NewEdgeAt) ?? -left;
                        return new EngineOutcome(false, static () => default, Failure: Sliver(size, excess, e, bothEnds));
                    }
                }
            }
            return new EngineOutcome(true, maker.Shape, history);
        }, Failure, checkedAs: checkResult ? "The 2D fillet or chamfer's result" : null);

    // An edge shorter than the tolerance, said as the reason a size is too small; null where it isn't
    private static Diagnostic? Short(Edge edge, double tolerance, Vertex corner, string which)
    {
        double length = Measurement.MeasureOperations.IntegrateLengthOrThrow(edge);
        if (length >= tolerance)
        {
            return null;
        }
        Diagnostic tooShort = Diagnostic.Error(FilletDiagnostics.TooSmall, string.Create(CultureInfo.InvariantCulture,
            $"{which} would be {length:G3} long, shorter than the kernel's tolerance of {tolerance:G3}"));
        return corner.IsDefault ? tooShort : tooShort.WithShapes([corner]);
    }

    // ChFi2d_ConstructionError as a diagnostic, with the corner concerned. Each status a caller can meet has its own code
    // and says, in plain words, what was asked and why it can't be done, naming the corner by where it is: the status's
    // own name ("NotAuthorized") and a shape's text ("VERTEX REVERSED") are OCCT's, and mean nothing to a user. The rest
    // can't be met through Fillet2D or Chamfer2D (a null face, a size not more than zero and a corner the builder
    // couldn't find are refused as arguments first, a degenerated edge is a success, and the two-face form isn't used),
    // so they share fillet.failed, still a failure, still without OCCT's words
    private static Diagnostic Planar(ConstructionError status, Vertex? corner, string asked)
    {
        string at = corner is { } v ? " at " + Where(v.Point) : "";
        bool fillet = asked.StartsWith("a fillet", StringComparison.Ordinal);
        string message = status switch
        {
            ConstructionError.NotPlanar => $"The face isn't planar, and a 2D fillet or chamfer rounds or cuts corners only within a plane, so {asked} can't be made on it. A solid's edges are filleted or chamfered in 3D.",
            ConstructionError.NoFace => $"There is no face to make {asked} on.",
            ConstructionError.ComputationError => fillet
                ? $"{Capital(asked)} doesn't fit the corner{at}: no arc of that radius was found touching both of its edges within their lengths, so the radius may be too large for them (a fillet or chamfer already made at an edge's other end leaves less of it)."
                : $"{Capital(asked)} couldn't be built at the corner{at}: its ends couldn't both be placed on the edges there, so the distance may be too long for them (a fillet or chamfer already made at an edge's other end leaves less of it).",
            ConstructionError.ConnexionError => $"The vertex{at} isn't a corner of the face between two of its edges, so {asked} can't be made there. A corner given twice is refused this way: the first {(fillet ? "fillet" : "chamfer")} has already replaced it.",
            ConstructionError.TangencyError => $"The edges at the corner{at} meet smoothly, tangent to each other, so there is no corner there for {asked} to take off.",
            ConstructionError.NotAuthorized => $"{Capital(asked)} can't be made at the corner{at}: a 2D fillet or chamfer joins only straight lines and circular arcs, and not one it has made itself, but an edge there is another kind of curve, or a fillet or chamfer already.",
            _ => $"{Capital(asked)} couldn't be built at the corner{at}.",
        };
        DiagnosticCode code = status switch
        {
            ConstructionError.NotPlanar => FilletDiagnostics.NotPlanar,
            ConstructionError.NoFace => FilletDiagnostics.NoFace,
            ConstructionError.ComputationError => FilletDiagnostics.SizeNotComputed,
            ConstructionError.ConnexionError => FilletDiagnostics.ConnectionError,
            ConstructionError.TangencyError => FilletDiagnostics.TangencyError,
            ConstructionError.NotAuthorized => FilletDiagnostics.UnsupportedEdge,
            _ => FilletDiagnostics.Failed,
        };
        Diagnostic failure = Diagnostic.Error(code, message);
        return corner is { } shape ? failure.WithShapes([shape]) : failure;
    }

    private static string Capital(string text) => char.ToUpperInvariant(text[0]) + text[1..];

    private static string Where(Point3D p) =>
        LocalFrame.Said(p, static c => Shown(c).ToString("G6", CultureInfo.InvariantCulture));

    // A coordinate as a person reads it: rounded to a millionth, and never "-0"
    private static double Shown(double value) => Math.Round(value, 6) + 0.0;

    // ChFi3d's result, which failed only for two of its edges meeting, where each meeting is a face narrowing to a point between
    // them: the same result with a vertex there and the face in its two parts, if it then passes every check (unit 15Q). Null
    // otherwise, and then the failure stands
    private static Result<ShapeWithHistory<Shape>>? Pinched(Result<ShapeWithHistory<Shape>> done, EngineOutcome? built, Shape solid, Func<Shape, Diagnostic?> check,
                                                 IProgress<double>? progress, CancellationToken cancellationToken)
    {
        if (done.Error?.Code != FilletDiagnostics.SelfIntersecting || built is not { IsDone: true } made || Pinches.Resolve(solid, made.Shape()) is not { } split)
        {
            return null;
        }
        var history = made.History is { } from ? new History(from) : new History();
        history.Merge(split.History, keepsMakers: true);
        Result<ShapeWithHistory<Shape>> repaired = EngineOperation.Run<Shape>(_ => new EngineOutcome(true, () => split.Shape, history, Warnings: made.Warnings), Failure,
                                                                   progress, cancellationToken, "The fillet's result", check);
        if (!repaired.IsSuccess)
        {
            return null;
        }
        return repaired;
    }

    // The faulty contours' errors, each with its edges; or the operation's own error
    // The errors of a failed fillet: the first faulty contour's status with all the faulty contours' edges, then one per
    // faulty contour with its own status and edges
    // A tolerance a fillet or chamfer's result could need: its largest size, or what its input already had
    private static double ToleranceLimit(Shape solid, double size) => Math.Max(size, Validity.LargestTolerance(solid));

    // What a broken chamfer's result means for the caller: it couldn't be built at its length, so a smaller one may do (by
    // distances; at an angle, said without the advice)
    private static string CouldNotBuild(EdgeChamfer[] specs)
    {
        double longest = specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0));
        string length = specs.All(s => s.Distance == specs[0].Distance && s.Angle?.Radians is null && (s.SecondDistance ?? s.Distance) == s.Distance)
            ? $"a length of {specs[0].Distance.ToString("G6", System.Globalization.CultureInfo.CurrentCulture)}"
            : $"these lengths, the longest {longest.ToString("G6", System.Globalization.CultureInfo.CurrentCulture)}";
        // At an angle, a smaller length isn't known to help: OCCT's AddDA builds some lengths and not smaller ones (OPS-A
        // review, B1), so no advice is given
        return specs.Any(static s => s.Angle is not null)
            ? $"The chamfer couldn't be built at {length} at its angle."
            : $"The chamfer couldn't be built at {length}: try a smaller one.";
    }

    // The rolling-ball chamfer (decision 3598): closed form where each edge's section is constant, else from the fillet;
    // fromFillet always from the fillet, for the tests to hold the two to each other. The fillet path is Kerf's own construction, so
    // it runs under the options' work budget as ChamferMeet's does
    internal static Result<ShapeWithHistory<Shape>> RollingBallChamfer(Shape solid, EdgeChamfer[] given, ChamferOptions options, IProgress<double>? progress,
                                                                       CancellationToken cancellationToken, bool fromFillet = false)
    {
        ChamferOptions byDistances = options with { Mode = ChamferMode.ByDistances };
        string radius = given.Max(static s => s.Distance).ToString("G6", CultureInfo.InvariantCulture);
        if (!fromFillet)
        {
            EdgeChamfer[]? converted = FilletLimits.BallDistances(solid, given, out Diagnostic? offFace, out List<FilletLimits.RolledChord> rolled);
            if (offFace is not null)
            {
                return Result<ShapeWithHistory<Shape>>.Failure(offFace);
            }
            if (converted is not null)
            {
                Result<ShapeWithHistory<Shape>> chamfered = solid.Chamfer(converted, byDistances, progress, cancellationToken);

                // Where the ball rolled on past a flat onto a round, the result must hold the contacts found for it (decision 3605)
                if (chamfered.IsSuccess && options.CheckResult
                    && FilletLimits.RolledChordsProblem(chamfered.Value.Shape, rolled, "The rolling-ball chamfer's result") is { } notThere)
                {
                    return Result<ShapeWithHistory<Shape>>.Failure(notThere);
                }
                if (chamfered.IsSuccess || chamfered.TryGetInvalid(out _))
                {
                    return chamfered;
                }
                Diagnostic inner = chamfered.Error!;
                Diagnostic said = Diagnostic.Error(inner.Code,
                    $"The rolling-ball chamfer with a radius of {radius} is the chamfer through the ball's contacts, "
                    + $"{string.Join(", ", converted.Select(static c => $"{c.Distance:G6} and {c.SecondDistance:G6}"))} from the edge, and that failed: "
                    + BallLimits(inner.Message, given, converted))
                    .WithShapes(inner.Shapes.IsDefaultOrEmpty ? given.Select(static s => (Shape)s.Edge) : inner.Shapes);
                return Result<ShapeWithHistory<Shape>>.Failure([said, .. chamfered.Diagnostics.Skip(1)]);
            }
        }

        Result<ShapeWithHistory<Shape>> made = ChamferMeet.WithinBudget(options, cancellationToken, token =>
        {
            var filletOptions = new FilletOptions { CheckResult = options.CheckResult, KeepsMixedPatches = true, IsWithin = true };
            Result<ShapeWithHistory<Shape>> filleted = solid.Fillet(given.Select(static s => new EdgeFillet(s.Edge, s.Distance)), filletOptions, progress, token);
            ChamferMeet.LookAtLimit();
            if (filleted.IsFailure)
            {
                Diagnostic inner = filleted.Error!;
                Diagnostic said = Diagnostic.Error(inner.Code,
                    $"The rolling-ball chamfer with a radius of {radius} is made from the fillet of that radius, and that failed: {inner.Message}")
                    .WithShapes(inner.Shapes.IsDefaultOrEmpty ? given.Select(static s => (Shape)s.Edge) : inner.Shapes);
                return Result<ShapeWithHistory<Shape>>.Failure(said);
            }
            Shape round = filleted.Value.Shape;
            History record = filleted.Value.History.ToEngine();
            Kerf.Engine.Measurement.Bounds.Box(solid).Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            double size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            // The fillet's patched corners are the chamfer's (decision 95101)
            return EngineOperation.Run<Shape>(_ => FilletLimits.BallChords(round, record, given, size) is var chords && chords.IsDone
                                                  ? chords with { Warnings = [.. chords.Warnings.IsDefault ? [] : chords.Warnings, .. MixedCorners.Said(filleted)] } : chords,
                                              ChamferFailureDefault, progress, token,
                                              options.CheckResult ? "The chamfer's result" : null);
        }, out ChamferMeet.Budget? spent);
        return spent is not null
            ? Result<ShapeWithHistory<Shape>>.Failure(SpentFailure(spent, options, $"the rolling-ball chamfer with a radius of {radius}, built from the fillet of that radius,")
                .WithShapes(given.Select(static s => (Shape)s.Edge)))
            : made;
    }

    // A limit the chamfer by the contacts' distances gives ("the most that fits is 1.15") said as the ball's radius where every edge's
    // contacts are the radius times one factor on both faces (between planes, about a rim), else as a distance of the contacts
    private static string BallLimits(string message, EdgeChamfer[] given, EdgeChamfer[] converted)
    {
        double factor = converted[0].Distance / given[0].Distance;
        bool linear = true;
        for (int i = 0; i < given.Length; i++)
        {
            double k = converted[i].Distance / given[i].Distance;
            linear &= converted[i].SecondDistance is { } second && Math.Abs(second - converted[i].Distance) <= 1e-12 * second && Math.Abs(k - factor) <= 1e-9 * factor;
        }
        return System.Text.RegularExpressions.Regex.Replace(message, @"the most that fits is (?<n>\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", m =>
        {
            if (!double.TryParse(m.Groups["n"].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double leg))
            {
                return m.Value;
            }
            return linear
                ? $"the most that fits is a ball of radius {(leg / factor).ToString("G6", CultureInfo.InvariantCulture)} (its contacts {m.Groups["n"].Value} from the edge)"
                : $"the most that fits is a contact distance of {m.Groups["n"].Value} from the edge";
        });
    }

    // Which edges a chamfer failed on, as a fillet says, and why, where it knows (#1632); otherwise all it was given
    private static Diagnostic ChamferFailure(MakeChamfer chamfer, EdgeChamfer[] specs)
    {
        if (chamfer.FaultyContourCount == 0
            && PatchedCorners.Unbuilt(chamfer.InternalBuilder(), [.. specs.Select(static s => (s.Edge, Math.Max(s.Distance, s.SecondDistance ?? 0.0)))], "chamfer", "length") is [var corner, ..])
        {
            return corner; // where it is, as a fillet says (decision 195902)
        }
        Diagnostic failure = Faulty(chamfer, chamfer.FaultyContourCount, chamfer.FaultyContour, chamfer.StripeStatus, specs.Length, "chamfer")[0];
        return failure.Shapes.IsDefaultOrEmpty ? failure.WithShapes(specs.Select(static s => (Shape)s.Edge)) : failure;
    }

    private static ImmutableArray<Diagnostic> Faulty(LocalOperation fillet, int faultyCount, Func<int, int> faultyContour, Func<int, ErrorStatus> stripeStatus,
                                                     int edgeCount, string what)
    {
        var edges = new List<Shape>();
        var contours = new List<Diagnostic>();
        Diagnostic? first = null;
        for (int i = 1; i <= faultyCount; i++)
        {
            int contour = faultyContour(i);
            // A faulty stripe past the contours can lack a spine, which OCCT dereferences unchecked
            if (contour < 1 || contour > fillet.ContourCount)
            {
                continue;
            }

            Diagnostic status = StatusDiagnostics.ToDiagnostic(stripeStatus(contour)) ?? Diagnostic.Error(FilletDiagnostics.Failed, $"The {what} couldn't be built.");
            // ChFi3d's general status speaks of a fillet; a chamfer's is a chamfer's (one name for one thing)
            if (what != "fillet" && status.Message.StartsWith(GeneralFailure, StringComparison.Ordinal))
            {
                status = status with { Message = $"The {what} couldn't be built.{status.Message[GeneralFailure.Length..]}" };
            }
            first ??= status;
            var own = new List<Shape>();
            for (int j = 1; j <= fillet.NbEdges(contour); j++)
            {
                own.Add(fillet.Edge(contour, j));
            }
            edges.AddRange(own);
            contours.Add((status with { Message = $"{status.Message} Contour {contour} failed on {own.Count} edge(s)." }).WithShapes(own));
        }
        if (first is null)
        {
            return [Diagnostic.Error(FilletDiagnostics.Failed, $"The {what} couldn't be built on {edgeCount} edge(s): it was made along them and at their ends, but the part's faces couldn't be cut and joined to it.")];
        }
        return [(first with { Message = $"{first.Message} It failed on {edges.Count} edge(s)." }).WithShapes(edges), .. contours];
    }

    // The edges, which must be the shape's
    private static ImmutableArray<Edge> Owned(Shape shape, IEnumerable<Edge> edges)
    {
        MakerOutcome.NotNull(shape, nameof(shape));
        ImmutableArray<Edge> own = shape.AllEdges();
        int count = 0;
        foreach (Edge e in edges)
        {
            count++;
            if (e.IsDefault || !own.Any(o => o.IsSame(e)))
            {
                throw new KernelArgumentException("An edge isn't one of the shape's.", nameof(edges));
            }
        }
        if (count == 0)
        {
            throw new KernelArgumentException("There are no edges.", nameof(edges));
        }
        return own;
    }

    internal static Face FirstFaceOf(Shape shape, Edge edge) =>
        shape.AllFaces().FirstOrDefault(f => f.AllEdges().Any(e => e.IsSame(edge)));

    private static Vertex[] Corners(Face face, IEnumerable<Vertex> vertices)
    {
        MakerOutcome.NotNull(face, nameof(face));
        Vertex[] corners = [.. vertices];
        if (corners.Length == 0)
        {
            throw new KernelArgumentException("There are no vertices.", nameof(vertices));
        }
        ImmutableArray<Vertex> own = face.AllVertices();
        if (corners.Any(v => v.IsDefault || !own.Any(o => o.IsSame(v))))
        {
            throw new KernelArgumentException("A vertex isn't one of the face's.", nameof(vertices));
        }
        return corners;
    }

    // The face's two edges at a corner
    private static Vertex CommonVertex(Edge first, Edge second)
    {
        MakerOutcome.NotNull(first, "corners");
        MakerOutcome.NotNull(second, "corners");
        var shared = new List<Vertex>(2);
        foreach (Vertex v in first.AllVertices())
        {
            if (second.AllVertices().Any(w => w.IsSame(v)) && !shared.Any(s => s.IsSame(v)))
            {
                shared.Add(v);
            }
        }
        return shared.Count switch
        {
            1 => shared[0],
            0 => throw new KernelArgumentException("A corner's edges don't meet at a vertex.", "corners"),
            // Kerf: an arc and its chord meet at both ends, and the pair doesn't say which (decision 3113)
            _ => throw new KernelArgumentException("A corner's edges meet at both their ends, so which corner is meant isn't known: "
                                                   + "give each corner's vertex and first edge instead.", "corners"),
        };
    }

    private static (Edge, Edge) EdgesAt(Face face, Vertex vertex)
    {
        Edge[] at = [.. face.AllEdges().Where(e => e.AllVertices().Any(v => v.IsSame(vertex)))];
        return at.Length == 2 ? (at[0], at[1]) : throw new KernelArgumentException("A vertex isn't a corner between two edges.", "vertices");
    }

    // Built, and nothing said of it but what its round was measured as, which is asked for
    private static bool SaysNothing(Result<ShapeWithHistory<Shape>> made) => made.IsSuccess && made.Diagnostics.All(static d => d.Code == FilletDiagnostics.RoundMeasured);

    private static bool RunsPast(Result<ShapeWithHistory<Shape>> made) => made.IsSuccess && made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd);

    // The whole circle's blend at a boss's foot goes on over all that is level with the flat, as a step that begins where the foot ends. ChFi3d's own then, if it
    // says nothing the other doesn't (decision 87803)
    private static bool OwnRather(Result<ShapeWithHistory<Shape>> own, Result<ShapeWithHistory<Shape>> whole) =>
        RunsPast(whole) && own.IsSuccess && !RunsPast(own) && own.Diagnostics.All(d => whole.Diagnostics.Any(w => w.Code == d.Code));
}
