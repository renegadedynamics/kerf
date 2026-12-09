using Kerf.Construction;
using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>How <see cref="ControlledLoft"/> joins its sections and leaves its ends.</summary>
public sealed record ModelLoftOptions
{
    /// <summary>The defaults: an open loft, seams and connectors chosen, paired by arc length, free at both ends.</summary>
    public static ModelLoftOptions Default { get; } = new();

    /// <summary>A ring: the last section joined back to the first (three sections or more, and no end conditions).</summary>
    public bool Closed { get; init; }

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

    /// <summary>How the loft leaves its first section: free (the default), square to it, or tangent to faces.</summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public LoftEnd Start
    {
        get;
        init => field = value ?? throw new ArgumentNullException(nameof(value));
    } = new LoftEnd.Free();

    /// <summary>How the loft arrives at its last section: free (the default), square to it, or tangent to faces.</summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public LoftEnd End
    {
        get;
        init => field = value ?? throw new ArgumentNullException(nameof(value));
    } = new LoftEnd.Free();
}

public static partial class Operations
{
    /// <summary>
    /// A solid lofted through closed sections (wires, or faces without holes) whose points are joined as asked: seams and
    /// connectors between consecutive sections, paired by arc length or parameter between them, and its ends free,
    /// square to their sections or tangent (G1) to faces, each with a weight (decisions 2711 to 2717). Beside
    /// <see cref="Loft(IEnumerable{IShape}, bool, bool)"/>, which stays the default. The result's report says what was
    /// joined, chosen or given, how far each pair twists and how the ends were met.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Every vertex of every section, every connector and every seam becomes an edge along the loft, so each face holds one
    /// edge (or part of one) of every section. The sections' curves are kept exactly (lines, arcs of circles and ellipses,
    /// B-splines; any other curve within 1e-7 mm), and the faces share their edges as built.
    /// </para>
    /// <para>
    /// It fails, with a code, where it can't be right: connectors that cross (<see cref="ModelingDiagnostics.LoftConnectorsCross"/>),
    /// a vertex or section that isn't there (<see cref="ModelingDiagnostics.LoftNoSuchVertex"/>,
    /// <see cref="ModelingDiagnostics.LoftNoSuchSection"/>), a point off its section
    /// (<see cref="ModelingDiagnostics.LoftPointOffSection"/>), a ring whose connectors don't come round
    /// (<see cref="ModelingDiagnostics.LoftRingTwisted"/>), a section edge on to the loft
    /// (<see cref="ModelingDiagnostics.LoftSectionEdgeOn"/>), an end section that isn't planar
    /// (<see cref="ModelingDiagnostics.NotPlanar"/>) or isn't on its faces (<see cref="ModelingDiagnostics.LoftFaceOffSection"/>,
    /// <see cref="ModelingDiagnostics.LoftFaceInSection"/>), a section that isn't closed
    /// (<see cref="ModelingDiagnostics.LoopNotClosed"/>), and a loft that folds, pinches or runs into itself
    /// (<see cref="ConstructionDiagnostics.LoftFolds"/>) or that can't be shown not to
    /// (<see cref="ModelingDiagnostics.LoftNotProved"/>); where end weights carry it too far, either gives the largest
    /// that build as its values <c>largest-start-weight</c> and <c>largest-end-weight</c>, each end's with the other as
    /// asked (both scaled alike, and the value <c>scaled-alike</c>, only where neither alone can be eased enough).
    /// </para>
    /// <para>
    /// A success may warn with <see cref="ModelingDiagnostics.LoftPairingApproximate"/>, where the sections' exact curves
    /// pair more than a thousandth of a face away from the rule (by <see cref="LoftPairing.ArcLengthThroughout"/>, more than
    /// 1e-5, where they couldn't be reparametrized to meet it).
    /// </para>
    /// <para>Not yet: vertices as sections, faces with holes, open sections, conditions on middle sections, and G2 ends.</para>
    /// </remarks>
    /// <param name="sections">The sections, in order: closed wires, or faces without holes.</param>
    /// <param name="options">How to join them; null for <see cref="ModelLoftOptions.Default"/>.</param>
    /// <exception cref="ArgumentException">Fewer than two sections (three for a ring), one that isn't a wire or face, a face
    /// with holes, seams not one per section, or end conditions on a ring.</exception>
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
        if (options.Closed && (options.Start is not LoftEnd.Free || options.End is not LoftEnd.Free))
            throw new ArgumentException("A closed loft has no ends, so it takes no end conditions.", nameof(options));
        return Failures.TryWarned(null, () =>
        {
            // The objects given, so what each face and edge of the loft was derived from is known (decision 2759)
            using var log = HistoryLog.Open();
            log.Bring(given);
            return Kerf.Modeling.ControlledLoft.Build(list, options);
        });
    }
}
