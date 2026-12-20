using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// A surface spanning a closed loop of edges: a face whose boundary is the loop, measured against it (decisions 3313 to
/// 3316). The loop's edges, wires or curves may be given in any order and either way round. A planar loop gives a plane;
/// a loop of four sides (runs of edges meeting smoothly) the Coons patch of them, its boundary exact; a loop of three to
/// eight sides, or of four asked tangent (<see cref="PatchOptions.TangentTo"/>) or curvature continuous
/// (<see cref="PatchOptions.CurvatureTo"/>), the variational fill; any other, or one through points, a plate surface,
/// within <see cref="PatchOptions.Tolerance"/> of its boundary. <see cref="Report"/> says which, and how far off it is.
/// </summary>
/// <remarks>
/// A loop that doesn't close, isn't one loop, crosses itself, or encloses no area is refused before anything is built.
/// A surface further from its boundary than the tolerance, or less tangent to a face than the angular tolerance, fails;
/// one further off than the boundary edges' own tolerance, within the patch's, is the warning
/// <see cref="ModelingDiagnostics.PatchToleranceRaised"/>: a tolerance grown without a word is carried into every later
/// Boolean, so every raise is said. <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> sews patches and other faces into
/// a solid.
/// <para>
/// A plate is the smoothest surface its boundary allows, bent as little as it can be, and that isn't always the surface
/// the eye expects: across a lobed loop it dips or rises past the loop's own heights. A loop on a sphere, or asked
/// tangent all round to faces on one sphere, cylinder, cone or torus, isn't a plate but that surface itself
/// (<see cref="PatchConstruction.Quadric"/>, decision 3323). A plate is of degree 3 where a face is asked tangent, and of
/// degree 2 otherwise, which its boundary determines but which fits sharp corners less closely: a cornered or
/// three-sided curved loop is often refused as off its boundary (<see cref="ModelingDiagnostics.PatchInexact"/>); patch
/// it in parts of four sides, Coons patches, instead. Inside, the face is checked against a far finer approximation of the
/// same plate, and refused as inexact past the tolerance there too. A plate asked tangent is built again from another
/// sampling of its boundary, and one that isn't from its boundary bent slightly; it is refused
/// (<see cref="ModelingDiagnostics.PatchUnsettled"/>) where the first moves by more than half its tolerance (a point the
/// tangency's surface doesn't pass through leaves it to the sampling) or the second moves far more than its boundary did
/// (decision 3322).
/// </para>
/// </remarks>
public sealed class Patch : BaseSketchObject
{
    /// <summary>
    /// <see cref="Patch"/> as a result rather than an exception: the patch, or the failure its constructor would throw as a
    /// <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Patch> Make(IEnumerable<IShape> boundary, PatchOptions? options = null) =>
        Failures.Try(() => new Patch(boundary, options));

    /// <summary>A surface spanning the closed loop <paramref name="boundary"/> (edges, wires or curves).</summary>
    /// <exception cref="ArgumentNullException"><paramref name="boundary"/> is null.</exception>
    /// <exception cref="ArgumentException">
    /// No edges were given, a shape given isn't an edge, wire or curve, or an option is out of its range (a tolerance not
    /// positive and finite, a degree under 3, segments under 1, a time limit not positive or over 4294967294 ms, about 49.7 days).
    /// </exception>
    public Patch(IEnumerable<IShape> boundary, PatchOptions? options = null)
        : this(PatchBuilder.Given(boundary, options ?? PatchOptions.Default), new Holder())
    {
    }

    private Patch(PatchBuilder.Request request, Holder holder)
        : base(() => Failures.Building(() => "patch", () => holder.Build(request)))
    {
        _report = holder.Report!;
        Options = request.Options;
        var edges = Edges().ToList();
        _patchEdgeAt = [.. _report.Edges.Select(e => edges.FindIndex(own => own.IsSame(e.PatchEdge)))];
    }

    // Carries the report out of the base constructor's step, which builds the face
    private sealed class Holder
    {
        public PatchReport? Report;

        public Shape Build(PatchBuilder.Request request)
        {
            var (face, report) = PatchBuilder.Build(request);
            Report = report;
            return face;
        }
    }

    private readonly PatchReport _report;

    // Each report edge's patch edge, by its index among the patch's own edges (Edges()), so that after a move or a mirror
    // the report gives the moved patch's own edge, not a copy coincident with it (decision 3326); -1 if it isn't one of them.
    // A move keeps the shape's structure, and a mirror's copy rebuilds it in the same order, so the index holds
    private readonly ImmutableArray<int> _patchEdgeAt;

    /// <summary>
    /// How the patch was made, and how far it is from what was asked. Its edges and faces are where the patch is now: they
    /// follow its rigid moves and mirrors, as its other positions do (decisions 3120, 3326). Each
    /// <see cref="PatchEdgeReport.PatchEdge"/> is the patch's own edge (<see cref="ModelShape.Edges()"/>), the same shape
    /// after any move or mirror; each <see cref="PatchEdgeReport.Boundary"/> and <see cref="PatchEdgeReport.TangentTo"/> is
    /// the shape given, moved with the patch: a copy where the patch has been moved, and <see cref="Options"/> holds the
    /// shapes as given.
    /// </summary>
    public PatchReport Report
    {
        get
        {
            if (SinceBuilt is not { } moved)
                return _report;
            var edges = Edges();
            return _report with
            {
                Edges = [.. _report.Edges.Select((e, i) => e with
                {
                    Boundary = (Edge)Placed(e.Boundary, moved),
                    PatchEdge = _patchEdgeAt[i] >= 0 && _patchEdgeAt[i] < edges.Count ? edges[_patchEdgeAt[i]] : (Edge)Placed(e.PatchEdge, moved),
                    TangentTo = e.TangentTo is { } face ? (Face)Placed(face, moved) : null,
                    CurvatureErrorAt = e.CurvatureErrorAt is { } at ? SinceBuiltPoint(at) : null,
                })],
            };
        }
    }

    // A shape of the report where the patch is now: moved where the transformation keeps handedness, else transformed with
    // its geometry copied, as a mirror is (as ModelShape.SinceBuiltCurve)
    private static Shape Placed(Shape shape, Transform3D moved) =>
        moved.IsNegative ? ShapeTransforms.Apply(shape, moved).Shape : shape.Moved(Placement.FromTransform(moved));

    /// <summary>The options it was made with, as given: its faces and points where they were when it was made.</summary>
    public PatchOptions Options { get; }
}

/// <summary>How a <see cref="Patch"/> is made.</summary>
public sealed record PatchOptions
{
    /// <summary>The default options.</summary>
    public static PatchOptions Default { get; } = new();

    /// <summary>
    /// Faces the patch is to be tangent to (G1), each along the loop's edges that lie on it: the face's own edges, or edges
    /// lying along them within 1e-6 mm, or a tenth of the applied tolerance if less (the report says which, and how each was matched). Empty for none.
    /// </summary>
    public ImmutableArray<Face> TangentTo { get; init; } = [];

    /// <summary>
    /// Faces the patch is to be curvature continuous to (G2), each along the loop's edges that lie on it, found as for
    /// <see cref="TangentTo"/>: tangent to the face there, and bending as it bends (the same normal curvature in every
    /// direction, so the same curvature across the edge), held to <see cref="CurvatureTolerance"/> and measured densely
    /// along each edge (decision 93101). Only the variational fill (<see cref="PatchConstruction.Variational"/>)
    /// is built for it, or a plane or quadric that the faces themselves continue: a loop the fill doesn't take is refused
    /// (<see cref="ModelingDiagnostics.PatchNotCurvatureContinuous"/>), never left to the plate. A face may be in both
    /// lists. Empty for none.
    /// </summary>
    public ImmutableArray<Face> CurvatureTo { get; init; } = [];

    /// <summary>Points inside the loop the patch is to pass through (a plate surface then). Empty for none.</summary>
    public ImmutableArray<Point3D> Points { get; init; } = [];

    /// <summary>The tolerance applied when none is given, mm, or 1e-5 times the loop's size if that is smaller.</summary>
    public const double DefaultTolerance = 1e-4;

    /// <summary>
    /// The largest distance accepted between the patch and its boundary or a point asked, in mm, used as given. Null, the
    /// default, for <see cref="DefaultTolerance"/> or 1e-5 times the loop's size (its box's diagonal) if that is smaller,
    /// so a small loop is held as closely as a large one. <see cref="PatchReport.AppliedTolerance"/> says which was applied.
    /// </summary>
    public double? Tolerance { get; init; }

    /// <summary>The largest angle accepted between the patch and a face it is asked tangent to.</summary>
    public Angle AngularTolerance { get; init; } = Angle.FromDegrees(0.01);

    /// <summary>
    /// The largest curvature difference accepted between the patch and a face it is asked curvature continuous to
    /// (<see cref="CurvatureTo"/>), relative: at each point of the edge, the largest difference of the two surfaces' normal
    /// curvatures over every direction, over the larger of their largest curvatures and one over the loop's size (the
    /// formula of Kerf's continuity rule, decision 93101). 1e-3 by default: the patch's surface approximates its loop, and
    /// its bending along the edge follows that approximation, as its angle does (<see cref="AngularTolerance"/>).
    /// </summary>
    public double CurvatureTolerance { get; init; } = 1e-3;

    /// <summary>The highest degree a plate surface may take, at its finest.</summary>
    public int MaxDegree { get; init; } = 12;

    /// <summary>The most segments a plate surface may take, at its finest.</summary>
    public int MaxSegments { get; init; } = 30;

    /// <summary>
    /// How long the patch may take: no limit by default (<see cref="System.Threading.Timeout.InfiniteTimeSpan"/>), as
    /// <c>ChamferOptions.Timeout</c> (decision 3116), so a result never depends on how busy the machine is and the caller's
    /// cancellation (a <c>Kerf.Cancellation.Use</c> scope) is the bound; any positive time up to 4294967294 ms (about 49.7 days) to set one. Past it
    /// the patch fails with <see cref="ModelingDiagnostics.PatchTimedOut"/>. It's wall-clock time, so a patch close to it can
    /// build on a quiet machine and fail on a busy one. The caller's own cancellation stops it first, as a cancellation.
    /// On a loop of four sides asked tangent, the variational fill has half the time left and the plate, if the fill runs
    /// out, the rest; on any other loop the fill has it all. Asked curvature, the fill running out is refused, never left
    /// to the plate (decision 93105).
    /// </summary>
    public TimeSpan Timeout { get; init; } = System.Threading.Timeout.InfiniteTimeSpan;

    /// <summary>Whether a loop of three or of five to eight sides, or of four asked tangent or curved, tries the variational fill
    /// (<see cref="PatchConstruction.Variational"/>) before the plate: yes by default (decisions 3327, 93102). Internal, a test
    /// hook: false pins the plate, which still fills every loop the fill declines, so tests can hold it apart.</summary>
    internal bool VariationalFirst { get; init; } = true;

    /// <summary>Under a <see cref="Timeout"/>, the share of the time left that the variational fill has on a loop of four
    /// sides asked tangent, the plate having the rest if the fill runs out (decision 93105): a half. Internal, a test hook:
    /// a tiny share makes the fill run out at once, so tests can see the plate after it.</summary>
    internal double FillTimeShare { get; init; } = 0.5;
}

/// <summary>Which surface a <see cref="Patch"/> is.</summary>
public enum PatchConstruction
{
    /// <summary>A plane: the loop lies in one. Exact.</summary>
    Plane,

    /// <summary>The Coons patch of four sides: its boundary is the loop's curves exactly.</summary>
    Coons,

    /// <summary>A plate surface, approximated through the boundary, tangent to faces or through points as asked.</summary>
    Plate,

    /// <summary>The quadric the loop lies on, trimmed by it: the sphere, cylinder, cone or torus of the faces asked tangent
    /// all round, on the side away from them, or, with nothing asked tangent, the sphere the loop lies on, its smaller part.
    /// Exact, and as smooth across the loop as that surface (decision 3323).</summary>
    Quadric,

    /// <summary>A variational surface: one B-spline surface of degree 5 trimmed by the loop, of least bending over a domain
    /// molded to the loop's corners (least variation of curvature where curvature is asked), through the boundary and
    /// tangent and curvature continuous to faces as asked, settled against a finer grid to half the tolerance (decisions
    /// 3327, 93101).</summary>
    Variational,
}

/// <summary>How a loop edge asked tangent to a face (<see cref="PatchOptions.TangentTo"/>) was found on it.</summary>
public enum PatchTangentMatch
{
    /// <summary>The edge is the face's own.</summary>
    Same,

    /// <summary>The edge lies along one of the face's edges, within 1e-6 mm (or a tenth of the applied tolerance if less), and that edge was the one used.</summary>
    Coincident,
}

/// <summary>How a <see cref="Patch"/> was made, and how far it is from what was asked.</summary>
/// <param name="Construction">The surface made.</param>
/// <param name="Sides">The loop's sides: runs of edges meeting within the angular tolerance.</param>
/// <param name="AppliedTolerance">The tolerance applied, mm: the one given, or by default 1e-4, or 1e-5 times the loop's
/// size if smaller; on a
/// quadric (<see cref="PatchConstruction.Quadric"/>) at least the loop's edges' own tolerance (decision 3324).</param>
/// <param name="Deviation">The largest distance between the patch's boundary and the loop, mm: the largest of
/// <see cref="PatchEdgeReport.Deviation"/>, densely measured (<see cref="FigureBasis.Measured"/>, decision 97601). Inside, a plate with no face
/// asked tangent is only as true as this: it lies about 2.5 times it at most from the plate of the exact loop, as far as its
/// response check shows (an estimate), which may be more than the tolerance (decision 3325).</param>
/// <param name="TangentAngle">
/// The largest angle to a face asked tangent, 0° to 180°, or null if none was: the angle between the patch's surface and
/// the face's continued across the edge, so a patch folded back onto the face reads 180°.
/// </param>
/// <param name="Edges">Each edge of the loop, in the order given.</param>
/// <param name="PointDeviations">Each point asked, its distance from the patch's face (within its boundary), mm.</param>
/// <param name="CurvatureError">The largest curvature error along an edge asked curvature continuous
/// (<see cref="PatchOptions.CurvatureTo"/>), relative, or null if none was: see <see cref="PatchEdgeReport.CurvatureError"/>.</param>
public sealed record PatchReport(PatchConstruction Construction, int Sides, double AppliedTolerance, Figure Deviation, Angle? TangentAngle,
                                 ImmutableArray<PatchEdgeReport> Edges, ImmutableArray<double> PointDeviations, Figure? CurvatureError = null);

/// <summary>One edge of a <see cref="Patch"/>'s loop, and the patch's edge along it.</summary>
/// <param name="Boundary">The edge given; once the patch is moved or mirrored, a copy of it moved with the patch.</param>
/// <param name="PatchEdge">The patch's own edge along it (one edge may run along several given, as a Coons patch's side),
/// the same shape as the patch's after any move or mirror.</param>
/// <param name="Deviation">The largest distance between the two, both ways, mm: measured on every knot span of every curve
/// and surface along them, every local peak refined (decision 96601), so <see cref="FigureBasis.Measured"/>, the largest
/// found, not a proved bound (decision 97601).</param>
/// <param name="TangentTo">The face it was asked tangent to, or curvature continuous to, or null; once the patch is moved or mirrored, a copy of it
/// moved with the patch (<see cref="Patch.Options"/> holds the face as given).</param>
/// <param name="Match">How it was found on that face, or null.</param>
/// <param name="TangentAngle">The largest angle between the patch and that face along it, 0° to 180°, or null.</param>
/// <param name="CurvatureError">Where the edge was asked curvature continuous to that face, the largest difference
/// between the patch's and the face's normal curvatures along it, over every direction at each point, relative to the
/// larger of the two surfaces' largest curvatures there and one over the loop's size (the formula of Kerf's continuity
/// rule, decision 93101), held to <see cref="PatchOptions.CurvatureTolerance"/>, measured as <paramref name="Deviation"/> is
/// (<see cref="FigureBasis.Measured"/>); else null.</param>
/// <param name="CurvatureErrorAt">Where along the edge <paramref name="CurvatureError"/> is largest, or null; once the patch is
/// moved or mirrored, moved with it.</param>
public sealed record PatchEdgeReport(Edge Boundary, Edge PatchEdge, Figure Deviation, Face? TangentTo, PatchTangentMatch? Match, Angle? TangentAngle,
                                     Figure? CurvatureError = null, Point3D? CurvatureErrorAt = null);
