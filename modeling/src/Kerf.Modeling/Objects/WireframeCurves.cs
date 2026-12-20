
namespace Kerf.Modeling;

/// <summary>How a <see cref="ProjectedCurve"/> is made.</summary>
public sealed record ProjectionOptions
{
    /// <summary>The default options: square to the faces, the default tolerance, no time limit.</summary>
    public static ProjectionOptions Default { get; } = new();

    /// <summary>
    /// The direction to project along, either way along it (every face the line through a point of the curve meets, in
    /// front or behind). Null, the default, projects square to the faces: each point of the curve goes to the nearest point
    /// of the faces' surfaces, which must lie inside a face (where the faces are several, the nearest such point of all).
    /// </summary>
    public Vector3D? Direction { get; init; }

    /// <summary>
    /// Where the projection has several separate curves (a curve projected onto both the top and the bottom of a part, or
    /// across a gap between faces), the one passing nearest this point. Null, the default: several curves are refused
    /// (<see cref="ModelingDiagnostics.IntersectionCount"/>, each curve among its shapes, so a caller can show them and ask).
    /// </summary>
    public Point3D? Near { get; init; }

    /// <summary>
    /// The largest distance accepted between the curve made and the true projection, in mm, used as given. Null, the
    /// default, for the rule in force (<see cref="ModelingTolerances.Curve"/>): 1e-5 times the size of the curve and faces
    /// together, at least 1e-6 mm, with no ceiling (decision 97804). <see cref="ProjectionReport.AppliedTolerance"/> says
    /// what was applied, and which term set it.
    /// </summary>
    public double? Tolerance { get; init; }

    /// <summary>
    /// How long the projection may take: no limit by default; any positive time up to 4294967294 ms to set one. Past it the
    /// projection fails with <see cref="ModelingDiagnostics.CurveTimedOut"/>. It is observed between points, so it may run
    /// over by one point's work.
    /// </summary>
    public TimeSpan Timeout { get; init; } = System.Threading.Timeout.InfiniteTimeSpan;
}

/// <summary>What a <see cref="ProjectedCurve"/> is, measured after it was made.</summary>
/// <param name="Deviation">The largest distance found between the curve made and the true projection of the curve given,
/// in mm: each point checked is compared with the true projection of the given curve's point at the same place, found
/// afresh (not one the fit passes through), between every two points the fit passes through, the largest few refined to
/// their peak. Not every knot span of the curve and faces given, nor every peak: <see cref="FigureBasis.AtLeast"/>, the
/// truth may be larger (decision 97601).</param>
/// <param name="AppliedTolerance">The tolerance it was held to, in mm, and which term set it.</param>
/// <param name="Exact">Whether it is the true projection to rounding (a line projected onto a plane); otherwise it is a
/// fit, and <see cref="ModelingDiagnostics.CurveApproximate"/> warns with the deviation.</param>
/// <param name="Branches">How many separate curves the projection had (one was chosen by
/// <see cref="ProjectionOptions.Near"/> where there were more).</param>
/// <param name="Pieces">How many pieces the curve was fitted in: one per face it crosses and per edge of the curve given,
/// joined end to end, with a corner where the faces or the given edges meet at one.</param>
/// <param name="Start">Where along the given curve the projection starts, as a fraction of its length (0 its start).</param>
/// <param name="End">Where along the given curve it ends, as a fraction of its length (1 its end): less than the whole
/// curve where the projection leaves the faces.</param>
public sealed record ProjectionReport(Figure Deviation, AppliedTolerance AppliedTolerance, bool Exact, int Branches, int Pieces, double Start, double End);

/// <summary>
/// A curve projected onto faces, along a direction or square to them (decisions 94701 to 94705): one edge lying on the
/// faces, following the curve given in its direction, measured against the true projection and held within a tolerance.
/// </summary>
/// <remarks>
/// <para>The given curve's points are projected one by one, and the projection traced along it: where it leaves the faces
/// the projected curve ends (<see cref="ProjectionReport.Start"/> and <see cref="ProjectionReport.End"/> say where), and
/// where it falls apart into separate curves (a gap between faces, a curve projected onto a part's top and bottom) one is
/// chosen by <see cref="ProjectionOptions.Near"/> or they are refused (<see cref="ModelingDiagnostics.IntersectionCount"/>).
/// A projection meeting the faces nowhere, or only at points, is refused (<see cref="ModelingDiagnostics.ProjectionMisses"/>).
/// </para>
/// <para>The curve is a cubic B-spline through projected points, one piece per face crossed and per edge given, joined with
/// corners where they meet: a fit, refined until the true projection, found afresh between every two of its points, is
/// within half the tolerance, then measured (<see cref="ProjectionReport.Deviation"/>). Unless it is the true curve to
/// rounding it is warned of (<see cref="ModelingDiagnostics.CurveApproximate"/>); a fit that can't get within the tolerance
/// is refused (<see cref="ModelingDiagnostics.CurveInexact"/>).</para>
/// <para>Where the projection folds over (a curve projected across a cylinder's silhouette, front and back), each side is
/// its own curve, ending at the fold.</para>
/// </remarks>
public sealed class ProjectedCurve : BaseEdgeObject
{
    /// <summary>
    /// <see cref="ProjectedCurve"/> as a result rather than an exception: the curve, or the failure its constructor would
    /// throw as a <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ProjectedCurve> Make(IShape curve, IEnumerable<Face> onto, ProjectionOptions? options = null) =>
        Failures.Try(() => new ProjectedCurve(curve, onto, options));

    /// <summary><paramref name="curve"/> projected onto <paramref name="onto"/>.</summary>
    /// <param name="curve">The curve: an edge, a wire, or a curve object holding one.</param>
    /// <param name="onto">The faces to project it onto.</param>
    /// <param name="options">The direction, the choice among several curves, the tolerance and the time limit.</param>
    /// <exception cref="ArgumentNullException">The curve, the faces or the options are null.</exception>
    /// <exception cref="ArgumentException">The curve isn't an edge, a wire or a curve object holding one; no face is given, or
    /// one is empty; the direction has no length or isn't finite; the near point isn't finite; the tolerance isn't positive
    /// and finite; or the time limit isn't positive and at most 4294967294 ms.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ProjectionMisses"/>, <see cref="ModelingDiagnostics.IntersectionCount"/>,
    /// <see cref="ModelingDiagnostics.CurveInexact"/> or <see cref="ModelingDiagnostics.CurveTimedOut"/>
    /// (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public ProjectedCurve(IShape curve, IEnumerable<Face> onto, ProjectionOptions? options = null)
        : this(CurveTracer.Projection(curve, onto, options ?? ProjectionOptions.Default), new Holder())
    {
    }

    private ProjectedCurve(CurveTracer.ProjectionRequest request, Holder holder)
        : base(() => Failures.Building(() => "projected curve", () => holder.Build(request)))
    {
        Report = holder.Report!;
        Options = request.Options;
    }

    /// <summary>How the curve was made, and how far it is from the true projection. Its figures are distances and fractions,
    /// so they hold wherever the curve is moved.</summary>
    public ProjectionReport Report { get; }

    /// <summary>The options it was made with.</summary>
    public ProjectionOptions Options { get; }

    // Carries the report out of the base constructor's step, which builds the edge
    private sealed class Holder
    {
        public ProjectionReport? Report;

        public Edge Build(CurveTracer.ProjectionRequest request)
        {
            var (edge, report) = CurveTracer.Project(request);
            Report = report;
            return edge;
        }
    }
}

/// <summary>How a <see cref="SectionCurve"/> is made.</summary>
public sealed record SectionCurveOptions
{
    /// <summary>The default options: the default tolerance, no choice among several curves, no time limit.</summary>
    public static SectionCurveOptions Default { get; } = new();

    /// <summary>
    /// Where the faces (or the two views) meet in several separate curves, the one passing nearest this point. Null, the
    /// default: several curves are refused (<see cref="ModelingDiagnostics.IntersectionCount"/>, each curve among its
    /// shapes).
    /// </summary>
    public Point3D? Near { get; init; }

    /// <summary>
    /// The largest distance accepted between the curve and both faces (or, from two views, the true two-view curve), in mm,
    /// used as given. Null, the default, for the rule in force (<see cref="ModelingTolerances.Curve"/>): 1e-5 times the size
    /// of the faces (or curves) together, at least 1e-6 mm, with no ceiling (decision 97804).
    /// <see cref="SectionCurveReport.AppliedTolerance"/> says what was applied. Asked tighter than a section of two faces
    /// reaches (its accuracy is the intersector's), but within that default, the curve is given as close as it reaches, with
    /// <see cref="ModelingDiagnostics.CurveToleranceUnmet"/>, not refused.
    /// </summary>
    public double? Tolerance { get; init; }

    /// <summary>
    /// How long it may take: no limit by default; any positive time up to 4294967294 ms to set one. Past it the curve fails
    /// with <see cref="ModelingDiagnostics.CurveTimedOut"/>, observed between steps (the kernel's section of the two faces is
    /// one step, which observes it within).
    /// </summary>
    public TimeSpan Timeout { get; init; } = System.Threading.Timeout.InfiniteTimeSpan;
}

/// <summary>What a <see cref="SectionCurve"/> is, measured after it was made.</summary>
/// <param name="Deviation">The largest distance found from the curve to the true curve, in mm: from two faces, at 128 points
/// a piece (the largest eight refined to their peak), the distance from each to a point of the true section that Newton's
/// method finds on both surfaces at once from it, so at each point measured an upper bound of its distance to the true
/// curve (not just to each surface, which understates it where the faces cross at a shallow angle); between those points
/// it is sampled, not proved, and only the largest few peaks are refined, so <see cref="FigureBasis.AtLeast"/>: the truth
/// may be larger (decision 97601). From two views, as <see cref="ProjectionReport.Deviation"/>.</param>
/// <param name="AppliedTolerance">The tolerance it was held to, in mm, and which term set it; the
/// <see cref="Deviation"/> may be more where <see cref="ModelingDiagnostics.CurveToleranceUnmet"/> says so.</param>
/// <param name="Exact">Whether it is the true curve to rounding (two planes' line, a plane's circle on a sphere); otherwise
/// <see cref="ModelingDiagnostics.CurveApproximate"/> warns with the deviation.</param>
/// <param name="Branches">How many separate curves the faces meet in (one was chosen by
/// <see cref="SectionCurveOptions.Near"/> where there were more).</param>
/// <param name="Pieces">How many pieces the curve was joined from: the kernel's pieces of the section, cut where they leave
/// a face, or, from two views, the fit's pieces.</param>
/// <param name="Start">From two views, where along the first view's curve the two-view curve starts, as a fraction of its
/// length (as <see cref="ProjectionReport.Start"/>): more than 0 where the views overlap over only part of it. Null from two
/// faces, whose curve is all of where they meet.</param>
/// <param name="End">From two views, where along the first view's curve it ends (less than 1 where the views overlap over
/// only part of it); null from two faces.</param>
public sealed record SectionCurveReport(Figure Deviation, AppliedTolerance AppliedTolerance, bool Exact, int Branches, int Pieces, double? Start, double? End);

/// <summary>
/// The curve where two faces meet, as one edge (decisions 94701 to 94705), or the two-view curve of two curves each seen
/// along its own direction (<see cref="FromViews"/>): measured against both faces and held within a tolerance.
/// </summary>
/// <remarks>
/// <para>From two faces, the curve is the kernel's section of the two faces
/// (<see cref="Kerf.Booleans.BooleanOperations.SectionCurves"/>, with its own checks), its pieces that meet end to end
/// joined into branches. One branch is the curve; of several, <see cref="SectionCurveOptions.Near"/> chooses, or they are
/// refused (<see cref="ModelingDiagnostics.IntersectionCount"/>). Faces that don't meet are refused the same way (no
/// branches), and faces that only touch, at points or tangentially along a curve the kernel doesn't give in closed form,
/// or that lie on each other over an area, as <see cref="ModelingDiagnostics.IntersectionTangent"/>. The curve is measured at dense points against both faces'
/// surfaces; past the tolerance it is refused (<see cref="ModelingDiagnostics.CurveInexact"/>), and unless it is the true
/// curve to rounding it is warned of (<see cref="ModelingDiagnostics.CurveApproximate"/>).</para>
/// <para>"Section" is Kerf's word for the curves where shapes meet; "intersect" is the Boolean common
/// (decision 92502).</para>
/// </remarks>
public sealed class SectionCurve : BaseEdgeObject
{
    /// <summary>
    /// <see cref="SectionCurve(Face, Face, SectionCurveOptions?)"/> as a result rather than an exception: the curve, or the
    /// failure its constructor would throw as a <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SectionCurve> Make(Face a, Face b, SectionCurveOptions? options = null) =>
        Failures.Try(() => new SectionCurve(a, b, options));

    /// <summary>
    /// The two-view curve: the curve that looks like <paramref name="curveA"/> seen along <paramref name="directionA"/> and
    /// like <paramref name="curveB"/> seen along <paramref name="directionB"/>, where the two curves swept along their
    /// directions meet (a wire's path from its plan and its elevation). Made as <paramref name="curveA"/> projected along
    /// <paramref name="directionA"/> onto <paramref name="curveB"/> swept along <paramref name="directionB"/> (both ways, far
    /// enough to take in both curves), so it is measured, chosen among and refused as a <see cref="ProjectedCurve"/> is.
    /// </summary>
    /// <param name="curveA">The first view's curve: an edge, a wire, or a curve object holding one.</param>
    /// <param name="directionA">The direction it is seen along.</param>
    /// <param name="curveB">The second view's curve.</param>
    /// <param name="directionB">The direction it is seen along: not along <paramref name="directionA"/>.</param>
    /// <param name="options">The choice among several curves, the tolerance and the time limit.</param>
    /// <returns>The curve, or <see cref="ModelingDiagnostics.ProjectionMisses"/> where the views don't overlap,
    /// <see cref="ModelingDiagnostics.IntersectionCount"/>, <see cref="ModelingDiagnostics.CurveInexact"/> or
    /// <see cref="ModelingDiagnostics.CurveTimedOut"/>.</returns>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">A curve isn't an edge, a wire or a curve object holding one; a direction has no
    /// length or isn't finite, or the two lie along each other (within 1e-9 rad); an edge of the second curve is seen end on
    /// (a line along <paramref name="directionB"/>); or an option is out of its range.</exception>
    public static Result<SectionCurve> FromViews(IShape curveA, Vector3D directionA, IShape curveB, Vector3D directionB,
                                                 SectionCurveOptions? options = null)
    {
        return Failures.Try(() => new SectionCurve(CurveTracer.Views(curveA, directionA, curveB, directionB, options ?? SectionCurveOptions.Default), new Holder()));
    }

    /// <summary>The curve where <paramref name="a"/> and <paramref name="b"/> meet.</summary>
    /// <exception cref="ArgumentException">A face is empty, or an option is out of its range.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.IntersectionCount"/>, <see cref="ModelingDiagnostics.IntersectionTangent"/>,
    /// <see cref="ModelingDiagnostics.CurveInexact"/>, <see cref="ModelingDiagnostics.CurveTimedOut"/>, or the kernel's
    /// section's own failure (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public SectionCurve(Face a, Face b, SectionCurveOptions? options = null)
        : this(CurveTracer.Section(a, b, options ?? SectionCurveOptions.Default), new Holder())
    {
    }

    private SectionCurve(CurveTracer.SectionRequest request, Holder holder)
        : base(() => Failures.Building(() => request.Views is null ? "section curve" : "two-view curve", () => holder.Build(request)))
    {
        Report = holder.Report!;
        Options = request.Options;
    }

    /// <summary>How the curve was made, and how far it is from the true curve. Its figures are distances and counts, so they
    /// hold wherever the curve is moved.</summary>
    public SectionCurveReport Report { get; }

    /// <summary>The options it was made with.</summary>
    public SectionCurveOptions Options { get; }

    // Carries the report out of the base constructor's step, which builds the edge
    private sealed class Holder
    {
        public SectionCurveReport? Report;

        public Edge Build(CurveTracer.SectionRequest request)
        {
            var (edge, report) = CurveTracer.Section(request);
            Report = report;
            return edge;
        }
    }
}
