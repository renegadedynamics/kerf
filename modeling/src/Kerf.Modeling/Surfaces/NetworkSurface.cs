using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// One surface through a network of curves in two directions (a Gordon surface): every section crosses every rail once,
/// and the surface passes through all of them, measured against each, both ways, within the applied tolerance
/// (decisions 3530 to 3537). The curves may be given in any order and either way round: <see cref="Report"/> says where
/// each one lies on the surface. Closed sections (or rails) give a surface closed that way, a tube.
/// </summary>
/// <remarks>
/// <para>By default only position is asked at the network's boundary (G0). Asked tangent or curvature continuous to faces
/// along its boundary curves (<see cref="NetworkSurfaceOptions.TangentTo"/>, <see cref="NetworkSurfaceOptions.CurvatureTo"/>),
/// it is the variational fill of its four boundary curves through its inner curves instead, approximate, every curve held
/// within the tolerance and measured both ways, the angle and curvature measured densely along the boundary, or refused
/// (<see cref="ModelingDiagnostics.NetworkNotContinuous"/>; decision 3522). Closed curves of one family must start in the
/// same place across the other (<see cref="ModelingDiagnostics.NetworkSeamsMisaligned"/>).</para>
/// <para>Refused before anything is built: a section and a rail that meet twice or more
/// (<see cref="ModelingDiagnostics.NetworkNotGrid"/>), or that miss each other by more than a tenth of the applied
/// tolerance (<see cref="ModelingDiagnostics.NetworkCurvesMiss"/>); smaller gaps are closed, and the largest is
/// <see cref="NetworkSurfaceReport.CornerGap"/>. A network whose surface would take more than 250,000 poles is refused
/// (<see cref="ModelingDiagnostics.NetworkTooComplex"/>). After it is built the surface is refused where it is further
/// than the tolerance from a curve (<see cref="ModelingDiagnostics.NetworkInexact"/>), where it can only be fitted
/// approximately and that wasn't allowed (the same code), where it folds or crosses itself
/// (<see cref="ModelingDiagnostics.NetworkFolds"/>), or where it can't be proved not to
/// (<see cref="ModelingDiagnostics.NetworkNotProved"/>).</para>
/// <para>What is checked how. Searched before building, each pair of curves' polylines with a margin of each piece's sag
/// and every near pair refined (thorough, though not a certified proof): each section crosses each rail once, and no two
/// sections, nor two rails, meet but at their ends, so a bow-tie of two crossing rails is refused before anything is built.
/// Measured after: the distance from every curve, both ways, at dense samples refined about the largest. Sampled, as an
/// early refusal that names the cell: folds, on 8 x 8 samples a cell (a pinch, the normal vanishing anywhere inside, or
/// turning over between neighbors). Proved, the guarantee: the kernel's
/// <see cref="Kerf.Construction.Surfaces.Folds(Kerf.Geometry.Surface, System.Nullable{System.ValueTuple{Kerf.Geometry.Interval, Kerf.Geometry.Interval}}, System.Threading.CancellationToken)"/>
/// shows the whole surface has a normal everywhere and passes through no point twice, however small or near its
/// boundary a fold or crossing would be. Where it finds one, the network is refused <c>network-folds</c> at the point;
/// where it can show neither, <c>network-not-proved</c> with its reason: never built unproved (decision 3624).</para>
/// <para>Smooth between its curves, where they are: curves that cross the others at different fractions of their lengths
/// would give a crease along each inner curve, so where that would turn the normal by 0.003° or more the surface is built at
/// twice the curves' degree instead, as exactly through them (kernel decision 84101). It isn't where that would take over
/// four times the poles (as where each curve has knots of its own), where it would bend much more sharply or fold (the
/// crossings spaced too unevenly), where a family is closed, or where the crease is at the joins of arcs of 150° or more,
/// which are made in pieces, or on a line where a curve given turns a corner: the creased surface is then built and warned of, with the reason (<see cref="ModelingDiagnostics.NetworkCreased"/>), and Thicken, Hollow and Offset will fail on it. So the
/// warning tells which was made; without it no crease of 0.003° or more was left, but for a
/// corner of a curve given itself, and up to half as much again as far as the curves either side. One creased by less isn't smoothed, and Thicken,
/// Hollow and Offset refuse it too.</para>
/// <para>A cell bulging from the Coons patch of its own four curves by more
/// than a quarter of its diagonal is warned of (<see cref="ModelingDiagnostics.NetworkRipples"/>): a deliberately wavy
/// network is legitimate. Every failure carries the indexes of the curves in the lists given (from 0), a point and a
/// figure.</para>
/// </remarks>
public sealed class NetworkSurface : BaseSketchObject
{
    /// <summary>
    /// <see cref="NetworkSurface"/> as a result rather than an exception: the surface, or the failure its constructor would
    /// throw as a <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<NetworkSurface> Make(IEnumerable<IShape> sections, IEnumerable<IShape> rails, NetworkSurfaceOptions? options = null) =>
        Failures.Try(() => new NetworkSurface(sections, rails, options));

    /// <summary>The surface through <paramref name="sections"/> and <paramref name="rails"/>, each an edge, a wire of
    /// one edge, or a curve object holding one.</summary>
    /// <exception cref="ArgumentNullException">A list, or a shape in one, is null.</exception>
    /// <exception cref="ArgumentException">
    /// Fewer than two sections or rails, a shape that isn't one edge (join a chain of edges into one curve first), or an
    /// option out of its range (a tolerance given that isn't positive and finite).
    /// </exception>
    public NetworkSurface(IEnumerable<IShape> sections, IEnumerable<IShape> rails, NetworkSurfaceOptions? options = null)
        : this(NetworkBuilder.Given(sections, rails, options ?? NetworkSurfaceOptions.Default), new Holder())
    {
    }

    private NetworkSurface(NetworkBuilder.Request request, Holder holder)
        : base(() => Failures.Building(() => "network surface", () => holder.Build(request)))
    {
        Report = holder.Report!;
        Options = request.Options;
    }

    // Carries the report out of the base constructor's step, which builds the face
    private sealed class Holder
    {
        public NetworkSurfaceReport? Report;

        public Shape Build(NetworkBuilder.Request request)
        {
            var (face, report) = NetworkBuilder.Build(request);
            Report = report;
            // Its curves' figure, tolerance and checks are the surface's assurance (decision 3430)
            Assured.Network(face, report, request);
            return face;
        }
    }

    /// <summary>How the surface was made, and how far it is from its curves. Its figures are distances and indexes, so
    /// they hold wherever the surface is moved.</summary>
    public NetworkSurfaceReport Report { get; }

    /// <summary>The options it was made with.</summary>
    public NetworkSurfaceOptions Options { get; }
}

/// <summary>How a <see cref="NetworkSurface"/> is made.</summary>
public sealed record NetworkSurfaceOptions
{
    /// <summary>The default options.</summary>
    public static NetworkSurfaceOptions Default { get; } = new();

    /// <summary>
    /// The largest distance accepted between the surface and any of its curves, in mm, used as given. Null, the default,
    /// for the rule in force (<see cref="ModelingTolerances.Network"/>): 1e-5 times the network's size (its box's
    /// diagonal), at least 1e-6 mm, with no ceiling, as <see cref="PatchOptions.Tolerance"/> (decision 3703). A section and a rail are
    /// taken to meet where they come within a tenth of it, and two sections, or two rails, to touch where they come within
    /// it. <see cref="NetworkSurfaceReport.AppliedTolerance"/> says what was applied, and which term set it.
    /// </summary>
    public double? Tolerance { get; init; }

    /// <summary>
    /// How the surface is made through its curves (decision 3547): <see cref="NetworkFit.Exact"/>, the default, exactly
    /// or refused; <see cref="NetworkFit.ExactElseApproximate"/>, exactly where that can be done and approximately where
    /// it can't; or <see cref="NetworkFit.WithinTolerance"/>, a far smaller and quicker surface within the tolerance of
    /// them, for previews and for curves whose knots don't line up. A surface that isn't exact is measured, warned of
    /// (<see cref="ModelingDiagnostics.NetworkApproximate"/>) and refused past the tolerance
    /// (<see cref="ModelingDiagnostics.NetworkInexact"/>).
    /// </summary>
    public NetworkFit Fit { get; init; } = NetworkFit.Exact;

    /// <summary>
    /// Faces the surface is to be tangent to (G1), each along the network's boundary curves that lie on it: the face's own
    /// edges, or edges along them, matched as for <see cref="PatchOptions.TangentTo"/>. Empty, the default, for none: the
    /// exact Gordon surface, G0 at the boundary. With any face here or in <see cref="CurvatureTo"/>, the surface is the
    /// variational fill of the boundary curves through the inner ones instead (decision 3522): approximate, so
    /// <see cref="NetworkSurfaceReport.Exact"/> is false, held within the tolerance of every curve, measured both ways, its
    /// angle to each face held to <see cref="AngularTolerance"/> and measured densely along its edges.
    /// </summary>
    public ImmutableArray<Face> TangentTo { get; init; } = [];

    /// <summary>
    /// Faces the surface is to be curvature continuous to (G2), each along the network's boundary curves that lie on it,
    /// found as for <see cref="TangentTo"/>: tangent there and bending as the face bends, held to
    /// <see cref="CurvatureTolerance"/>, as <see cref="PatchOptions.CurvatureTo"/>. A face may be in both lists. Empty for none.
    /// </summary>
    public ImmutableArray<Face> CurvatureTo { get; init; } = [];

    /// <summary>The largest angle accepted between the surface and a face it is asked tangent or curvature continuous to,
    /// as <see cref="PatchOptions.AngularTolerance"/>.</summary>
    public Angle AngularTolerance { get; init; } = Angle.FromDegrees(0.01);

    /// <summary>The largest curvature difference accepted between the surface and a face it is asked curvature continuous
    /// to, relative, as <see cref="PatchOptions.CurvatureTolerance"/> (Kerf's continuity rule's formula, decision 3486).</summary>
    public double CurvatureTolerance { get; init; } = 1e-3;
}

/// <summary>How a <see cref="NetworkSurface"/> is made through its curves (<see cref="NetworkSurfaceOptions.Fit"/>).</summary>
public enum NetworkFit
{
    /// <summary>Exactly through the curves given: the kernel's Gordon surface, at twice their degree where that takes out a
    /// crease (see <see cref="NetworkSurface"/>). It keeps every curve's knots, so curves whose knots don't line up make a
    /// larger surface (six 11-point splines each way: 60 x 60 poles of degree 6, about 0.26 s; rational curves, as arcs,
    /// three times their degree).</summary>
    Exact,

    /// <summary>
    /// Exactly where that can be done, as <see cref="Exact"/>; where it can't (the exact construction fails, or comes out
    /// past the tolerance from its curves: mixed rational curves, great-circle arcs on a sphere say), approximately: the
    /// rational curves fitted by polynomial ones and the surface built through those, or the kernel's own approximation,
    /// held to the tolerance like any other, measured and warned of
    /// (<see cref="ModelingDiagnostics.NetworkApproximate"/>, value <c>fit</c> 0), <see cref="NetworkSurfaceReport.Exact"/>
    /// false. With <see cref="Exact"/> such a network is refused, saying what this would give.
    /// </summary>
    ExactElseApproximate,

    /// <summary>
    /// Within the tolerance of the curves (decision 3544). Each curve is refitted as a cubic B-spline on one knot vector
    /// its family shares, crossing the other family at shared parameters and through the points where the curves given
    /// meet, within a quarter of the tolerance of the curve given; the surface is the Gordon surface of the refitted
    /// curves on those knots, so it has only their poles (six 11-point splines each way: 17 x 15 of degree 3, in about
    /// 0.17 s). It is measured against the curves given like any other and refused past the tolerance
    /// (<see cref="ModelingDiagnostics.NetworkInexact"/>, as is a curve that can't be fitted on 128 spans: give a looser
    /// <see cref="NetworkSurfaceOptions.Tolerance"/>); built, it is warned of
    /// (<see cref="ModelingDiagnostics.NetworkApproximate"/>), <see cref="NetworkSurfaceReport.Exact"/> is false and
    /// <see cref="NetworkSurfaceReport.Deviation"/> says how far it is. Rational curves (arcs) are fitted like any other,
    /// so <see cref="ExactElseApproximate"/> isn't needed. A network with a closed curve (a tube), or with
    /// curves that end on a curve across them where others of their family run on past it, isn't fitted: it is built
    /// exactly, as by default, and <see cref="NetworkSurfaceReport.Exact"/> says so. With
    /// <see cref="NetworkSurfaceOptions.TangentTo"/> or <see cref="NetworkSurfaceOptions.CurvatureTo"/> the fitted surface
    /// places the curves for the variational fill, in place of the exact one.
    /// </summary>
    WithinTolerance,
}

/// <summary>How a <see cref="NetworkSurface"/> was made, and how far it is from its curves.</summary>
/// <param name="Exact">Whether the surface was built exactly through the curves; false where it was fitted
/// (<see cref="NetworkFit.ExactElseApproximate"/>, or <see cref="NetworkFit.WithinTolerance"/>).</param>
/// <param name="AppliedTolerance">The tolerance applied, mm, and which term set it: the one given, or by default the
/// rule's (<see cref="NetworkSurfaceOptions.Tolerance"/>).</param>
/// <param name="Deviation">The largest distance between the surface and any curve, both ways, mm: each curve's points
/// from the surface, and the surface's own curve along it (its iso-parametric line) from the curve. For a surface fitted
/// within the tolerance (<see cref="NetworkFit.WithinTolerance"/>), no less than each refitted curve's distance from the
/// curve given at matched parameters, measured densely. Both ways on every knot span of the curve and of the surface
/// along it, every local largest above rounding's level refined: <see cref="FigureBasis.Measured"/>, raised by its
/// rounding (decisions 3515, 3516). Asked tangent or curvature continuous (the variational fill), each boundary curve's
/// figure is the patch's and each inner curve's the fill's dense measure: <see cref="FigureBasis.Measured"/>.</param>
/// <param name="CornerGap">The largest gap at which a section and a rail were taken to meet, mm.</param>
/// <param name="SectionsClosed">Whether the sections are closed, so the surface is closed across them (a tube).</param>
/// <param name="RailsClosed">Whether the rails are closed, so the surface is closed along them.</param>
/// <param name="PoleCount">The surface's poles.</param>
/// <param name="Ripple">The largest bulge of a cell of the network from the Coons patch of its own four curves, over the
/// cell's diagonal: 0 for a cell that is its Coons patch; past 0.25 is warned of. Taken on every knot span of the surface
/// inside each cell, at its degree plus two points a span each way, every local largest refined:
/// <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515, 3516). Null for the variational fill.</param>
/// <param name="Sections">Each section, in the order given.</param>
/// <param name="Rails">Each rail, in the order given.</param>
/// <param name="TangentAngle">The largest angle between the surface and a face it was asked tangent or curvature continuous
/// to (<see cref="NetworkSurfaceOptions.TangentTo"/>, <see cref="NetworkSurfaceOptions.CurvatureTo"/>), 0° to 180°, or null
/// if none was.</param>
/// <param name="CurvatureError">The largest curvature error along a boundary curve asked curvature continuous, relative
/// (<see cref="FigureBasis.Measured"/>, as <see cref="PatchEdgeReport.CurvatureError"/>), or null if none was.</param>
/// <remarks>Asked tangent or curvature continuous, the surface is the variational fill (decision 3522): <c>Exact</c> is
/// false, <c>Deviation</c> is measured as for the exact surface (every curve both ways), and <c>Ripple</c> is null, as the
/// fill has no cells of Gordon's isos to compare with Coons patches.</remarks>
public sealed record NetworkSurfaceReport(bool Exact, AppliedTolerance AppliedTolerance, Figure Deviation, double CornerGap,
                                          bool SectionsClosed, bool RailsClosed, int PoleCount, Figure? Ripple,
                                          ImmutableArray<NetworkCurveReport> Sections, ImmutableArray<NetworkCurveReport> Rails,
                                          Angle? TangentAngle = null, Figure? CurvatureError = null);

/// <summary>One curve of a <see cref="NetworkSurface"/>'s network, and where it lies on the surface.</summary>
/// <param name="Given">Its place in the list given, from 0.</param>
/// <param name="Order">Its place across the surface, from 0: sections in the order the rails cross them, rails in the
/// order the sections cross them.</param>
/// <param name="Reversed">Whether it runs against the surface's direction along it.</param>
/// <param name="Deviation">The largest distance between it and the surface, both ways, mm, on the basis
/// <see cref="NetworkSurfaceReport.Deviation"/> says.</param>
/// <param name="TangentAngle">For a boundary curve asked tangent or curvature continuous to a face, the largest angle
/// between the surface and that face along it, 0° to 180°; else null.</param>
/// <param name="CurvatureError">For a boundary curve asked curvature continuous to a face, the largest curvature error along
/// it, relative (as <see cref="PatchEdgeReport.CurvatureError"/>, <see cref="FigureBasis.Measured"/>); else null.</param>
public sealed record NetworkCurveReport(int Given, int Order, bool Reversed, Figure Deviation, Angle? TangentAngle = null, Figure? CurvatureError = null);
