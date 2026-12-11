using Kerf.Construction;
using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>How <see cref="ControlledLoft"/> joins its sections and leaves its ends.</summary>
public sealed record ModelLoftOptions
{
    /// <summary>The defaults: an open, smooth loft, seams and connectors chosen, paired by arc length, free at both ends.</summary>
    public static ModelLoftOptions Default { get; } = new();

    /// <summary>
    /// A ring: the last section joined back to the first (three sections or more). A ring has no ends, so it takes no end
    /// conditions, and no <see cref="LoftInterpolation.NoOvershoot"/> (whose frame runs from the first section to the
    /// last): either fails with <see cref="ModelingDiagnostics.LoftOptionsConflict"/>.
    /// </summary>
    public bool Closed { get; init; }

    /// <summary>
    /// The shape the loft takes between its sections, one rule for the whole loft: <see cref="LoftInterpolation.Smooth"/>
    /// (the default), <see cref="LoftInterpolation.Straight"/> or <see cref="LoftInterpolation.NoOvershoot"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The value isn't one of <see cref="LoftInterpolation"/>'s.</exception>
    public LoftInterpolation Interpolation
    {
        get;
        init => field = Enum.IsDefined(value) ? value
            : throw new ArgumentOutOfRangeException(nameof(value), value, "The interpolation must be Smooth, Straight or NoOvershoot.");
    } = LoftInterpolation.Smooth;

    /// <summary>
    /// Each section's seam, where its first face starts, one for every section; empty (the default) to have them chosen:
    /// carried along each pair's connectors from the first connector given, and where a pair has none, the point
    /// whose pairing with the section before lies closest (decision 2713). <see cref="LoftReport.Seams"/> says which.
    /// </summary>
    /// <exception cref="ArgumentException">A seam is null.</exception>
    public ImmutableArray<SectionPoint> Seams
    {
        get;
        init => field = value.IsDefault ? [] : value.Any(s => s is null)
            ? throw new ArgumentException("A seam can't be null.", nameof(value))
            : value;
    } = [];

    /// <summary>
    /// The points joined between consecutive sections, besides the seams: the loft runs straight from each connector's
    /// start to its end, an edge of the solid along it. A pair of sections with none, where no seams are given, has
    /// its corners joined in order where both have as many and both seams are corners.
    /// </summary>
    /// <exception cref="ArgumentException">A connector is null.</exception>
    public ImmutableArray<LoftConnector> Connectors
    {
        get;
        init => field = value.IsDefault ? [] : value.Any(c => c is null || c.From is null || c.To is null)
            ? throw new ArgumentException("A connector and its two points can't be null.", nameof(value))
            : value;
    } = [];

    /// <summary>
    /// How the sections' points are paired between those joined: by arc length (the default), parameter, or arc length
    /// throughout each face too (<see cref="LoftPairing.ArcLengthThroughout"/>, at a cost).
    /// </summary>
    public LoftPairing Pairing { get; init; } = LoftPairing.ArcLength;

    /// <summary>
    /// How the loft leaves its first section: free (the default), square to it, along a direction, or tangent to faces.
    /// A <see cref="LoftInterpolation.Straight"/> loft takes none (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public SectionCondition Start
    {
        get;
        init => field = value ?? throw new ArgumentNullException(nameof(value));
    } = new SectionCondition.Free();

    /// <summary>
    /// How the loft arrives at its last section: free (the default), square to it, along a direction, or tangent to faces.
    /// A <see cref="LoftInterpolation.Straight"/> loft takes none (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public SectionCondition End
    {
        get;
        init => field = value ?? throw new ArgumentNullException(nameof(value));
    } = new SectionCondition.Free();
}

public static partial class Operations
{
    /// <summary>
    /// A solid lofted through closed sections (wires, or faces, each hole carried through every section) whose points are joined as asked: seams and
    /// connectors between consecutive sections, paired by arc length or parameter between them, shaped between them by one
    /// rule (<see cref="ModelLoftOptions.Interpolation"/>: smooth, straight, or without overshoot), and its ends free,
    /// square to their sections, along a direction or tangent (G1) to faces, each with a weight (decisions 2711 to 2717,
    /// 85001 to 85008, 88001 and 88002). Beside
    /// <see cref="Loft(IEnumerable{IShape}, bool, bool)"/>, which stays the default. The result's report says what was
    /// joined, chosen or given, how far each pair twists, how the ends were met, and how far it strays past its sections.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Every vertex of every section, every connector and every seam becomes an edge along the loft, so each face holds one
    /// edge (or part of one) of every section. The sections' curves are kept exactly (lines, arcs of circles and ellipses,
    /// B-splines; any other curve within 1e-7 mm), and the faces share their edges as built.
    /// </para>
    /// <para>
    /// It fails, with a code, where it can't be right: options that conflict
    /// (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>: a ring with an end condition or NoOvershoot, a Straight loft
    /// with an end condition), a direction that doesn't run along the loft
    /// (<see cref="ModelingDiagnostics.LoftDirectionNotAlong"/>), a NoOvershoot loft that would stop dead at a section
    /// (<see cref="ModelingDiagnostics.LoftMonotoneStops"/>), connectors that cross (<see cref="ModelingDiagnostics.LoftConnectorsCross"/>),
    /// a vertex or section that isn't there (<see cref="ModelingDiagnostics.LoftNoSuchVertex"/>,
    /// <see cref="ModelingDiagnostics.LoftNoSuchSection"/>), a point off its section
    /// (<see cref="ModelingDiagnostics.LoftPointOffSection"/>), a ring whose connectors don't come round
    /// (<see cref="ModelingDiagnostics.LoftRingTwisted"/>), a section edge on to the loft
    /// (<see cref="ModelingDiagnostics.LoftSectionEdgeOn"/>), an end section that isn't planar
    /// (<see cref="ModelingDiagnostics.NotPlanar"/>) or isn't on its faces (<see cref="ModelingDiagnostics.LoftFaceOffSection"/>,
    /// <see cref="ModelingDiagnostics.LoftFaceInSection"/>), a section that isn't closed
    /// (<see cref="ModelingDiagnostics.LoopNotClosed"/>), and a loft that folds, pinches or runs into itself, a Straight
    /// loft's faces either side of a section included (<see cref="ConstructionDiagnostics.LoftFolds"/>) or that can't be
    /// shown not to
    /// (<see cref="ModelingDiagnostics.LoftNotProved"/>); where end weights carry it too far, either gives the largest
    /// that build as its values <c>largest-start-weight</c> and <c>largest-end-weight</c>, each end's with the other as
    /// asked (both scaled alike, and the value <c>scaled-alike</c>, only where neither alone can be eased enough).
    /// </para>
    /// <para>
    /// A success may warn with <see cref="ModelingDiagnostics.LoftPairingApproximate"/>, where the sections' exact curves
    /// pair more than a thousandth of a face away from the rule (by <see cref="LoftPairing.ArcLengthThroughout"/>, more than
    /// 1e-5, where they couldn't be reparametrized to meet it), and with <see cref="ModelingDiagnostics.LoftOvershoot"/>,
    /// where it strays past its sections between them by more than its rule allows (5e-2 of the largest section's size
    /// for Smooth, 1e-6 for Straight and NoOvershoot); <see cref="LoftReport.Overshoot"/> always says how far, and whether
    /// that is proved or measured.
    /// </para>
    /// <para>
    /// Faces with holes: each hole is lofted as a loop of its own, by the outer's rule, spacing and end conditions, and is
    /// a hole through the solid (the caps are faces with the holes). Every section must have as many holes as the first
    /// (else <see cref="ConstructionDiagnostics.LoftSectionsDiffer"/>, its value <c>holes</c> saying so). Each hole's
    /// partner in the next section is the hole its center is carried nearest by the outer wires' own pairing, by at least
    /// twice the next nearest both ways; where none is, the loft fails with
    /// <see cref="ModelingDiagnostics.LoftHolesAmbiguous"/>, and a connector between points of the two holes says which is
    /// which (it is then the hole's seam). <see cref="LoftReport.Holes"/> gives each hole's chain.
    /// </para>
    /// <para>Not yet: vertices as sections, open sections, conditions on middle sections, a rule for each span, and G2
    /// ends.</para>
    /// </remarks>
    /// <param name="sections">The sections, in order: closed wires, or faces (with holes or without).</param>
    /// <param name="options">How to join them; null for <see cref="ModelLoftOptions.Default"/>.</param>
    /// <exception cref="ArgumentException">Fewer than two sections (three for a ring), one that isn't a wire or face, or
    /// seams not one per section.</exception>
    public static Result<LoftedPart> ControlledLoft(IEnumerable<Shape> sections, ModelLoftOptions? options = null) => ControlledLoft<Shape>(sections, options);

    /// <summary>
    /// The loft through objects or shapes of one kind (<see cref="ControlledLoft(IEnumerable{Shape}, ModelLoftOptions?)"/>): an
    /// object given brings its record, so what each of the loft's faces and edges was derived from is known (decision 2759).
    /// </summary>
    /// <inheritdoc cref="ControlledLoft(IEnumerable{Shape}, ModelLoftOptions?)"/>
    public static Result<LoftedPart> ControlledLoft<T>(IEnumerable<T> sections, ModelLoftOptions? options = null) where T : IShape
    {
        ArgumentNullException.ThrowIfNull(sections);
        options ??= ModelLoftOptions.Default;
        var given = sections.ToList();
        var list = given.Select(s => s is null ? default : s.AsShape()).ToList();
        if (list.Count < (options.Closed ? 3 : 2))
            throw new ArgumentException(options.Closed ? "A closed loft needs three sections or more." : "A loft needs two sections or more.", nameof(sections));
        if (list.Any(s => s.IsDefault))
            throw new ArgumentException("A section can't be a null shape.", nameof(sections));
        if (!options.Seams.IsEmpty && options.Seams.Length != list.Count)
            throw new ArgumentException($"Give one seam for each of the {list.Count} sections, or none.", nameof(options));
        CheckPoints(list, options);
        return Failures.Try(() =>
        {
            // The objects given, so what each face and edge of the loft was derived from is known (decision 2759)
            using var log = HistoryLog.Open();
            log.Bring(given);
            return Kerf.Modeling.ControlledLoft.Build(list, options);
        });
    }

    // A point (a vertex) may be a loft's first or last section only, and a loft needs a section with edges (decision 88004);
    // a ring's points are refused by the loft, as options that conflict
    private static void CheckPoints(List<Shape> list, ModelLoftOptions options)
    {
        var points = list.Select(s => s.Type == ShapeKind.Vertex).ToList();
        if (points.All(x => x))
            throw new ArgumentException("A loft needs a section with edges: its sections are all points.", "sections");
        if (!options.Closed && points.Skip(1).SkipLast(1).Any(x => x))
            throw new ArgumentException("A point can be only a loft's first or last section, where the loft closes to a tip.", "sections");
    }
}
