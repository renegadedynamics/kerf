using Kerf.Construction;
using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>How <see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/> joins its sections and leaves its ends.</summary>
public sealed record ModelLoftOptions
{
    /// <summary>The defaults: an open, smooth loft, seams and connectors chosen, paired by arc length, free at both ends.</summary>
    public static ModelLoftOptions Default { get; } = new();

    /// <summary>
    /// The tolerance of the loft's inner fits, mm, used as given: what every section's curve, every curve on a surface and
    /// the edges are held to, a loft that can't be held to it refused. Null, the default, for the rule in force
    /// (<see cref="ModelingTolerances.Loft"/>, decision 3705): 1e-9 of the sections' size (their box's diagonal), at least
    /// 1e-7 mm (the kernel's confusion), so a loft up to 100 mm across keeps the 1e-7 it always had and a larger one's grows
    /// with it, costing alike at every scale. <see cref="LoftReport.AppliedTolerance"/> states it. The pairing's tolerance
    /// (1e-5 of a face's width) is a check on the feature and doesn't follow it.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A loft's tolerance must be finite and more than zero.");
    }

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
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "The interpolation must be Smooth, Straight or NoOvershoot.");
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
            ? throw new LayerArgumentException("A seam can't be null.", nameof(value))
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
            ? throw new LayerArgumentException("A connector and its two points can't be null.", nameof(value))
            : value;
    } = [];

    /// <summary>
    /// How the sections' points are paired between those joined: by arc length (the default), parameter, or arc length
    /// throughout each face too (<see cref="LoftPairing.ArcLengthThroughout"/>, at a cost).
    /// </summary>
    public LoftPairing Pairing { get; init; } = LoftPairing.ArcLength;

    /// <summary>
    /// How corners are joined where neither <see cref="Seams"/> nor <see cref="Connectors"/> say: matched by shape (the
    /// default) or as drawn (decision 3310).
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The value isn't one of <see cref="Modeling.CornerPairing"/>'s.</exception>
    public CornerPairing CornerPairing
    {
        get;
        init => field = Enum.IsDefined(value) ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "The corner pairing must be Matched or DrawingOrder.");
    } = CornerPairing.Matched;

    /// <summary>
    /// How the loft leaves its first section: free (the default), square to it, along a direction, or tangent to faces.
    /// A <see cref="LoftInterpolation.Straight"/> loft takes none (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public SectionCondition Start
    {
        get;
        init => field = value ?? throw new LayerArgumentNullException(nameof(value));
    } = new SectionCondition.Free();

    /// <summary>
    /// How the loft arrives at its last section: free (the default), square to it, along a direction, or tangent to faces.
    /// A <see cref="LoftInterpolation.Straight"/> loft takes none (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException">The condition is null.</exception>
    public SectionCondition End
    {
        get;
        init => field = value ?? throw new LayerArgumentNullException(nameof(value));
    } = new SectionCondition.Free();

    /// <summary>
    /// Tag sets the loft pairs (decision 3280): each tag names one point on every section, a vertex or a point at a
    /// fraction along an edge (<see cref="ModelShape.TaggedPoints(string)"/>), and the loft joins those points from section
    /// to section, an edge of the solid along each, as a <see cref="Connectors"/> entry would. A point at a fraction splits
    /// the loft's faces there, not the section's curves. Between tagged points the sections pair by arc length. A tag
    /// missing from a section fails with <see cref="ModelingDiagnostics.TagNotFound"/> (value <c>section</c>); tags out of
    /// order round a section with <see cref="ModelingDiagnostics.LoftConnectorsCross"/>; a tag on a hole's loop paired with
    /// one on an outer loop with <see cref="ModelingDiagnostics.LoftTagLoopsDiffer"/>. Two tags on one vertex of a section
    /// and on two points of the next close the faces between them to a point there (decision 3286).
    /// </summary>
    /// <exception cref="ArgumentException">A tag isn't a tag's text, or is given twice.</exception>
    public ImmutableArray<string> Tags
    {
        get;
        init
        {
            if (value.IsDefault)
            {
                field = [];
                return;
            }
            foreach (var tag in value)
                TagTable.Checked(tag, nameof(value));
            if (value.Distinct(StringComparer.Ordinal).Count() != value.Length)
                throw new LayerArgumentException("A tag can be given only once.", nameof(value));
            field = value;
        }
    } = [];

    /// <summary>
    /// The rails the loft follows (decision 3281): each crosses every section once, and the loft runs along it exactly,
    /// shaping the sections between rails by turning and scaling them about their centers (decision 3282).
    /// </summary>
    /// <exception cref="ArgumentException">A rail is null.</exception>
    public ImmutableArray<LoftRail> Rails
    {
        get;
        init => field = value.IsDefault ? [] : value.Any(r => r is null)
            ? throw new LayerArgumentException("A rail can't be null.", nameof(value))
            : value;
    } = [];

    /// <summary>
    /// Whether each rail is reparametrized so that its height along the loft follows the loft's own (decision 3287), so
    /// rails of one shape drawn with different spacing of their points shape the loft alike. It is fitted within 5e-8 mm,
    /// at a cost: in a case measured, about four times the poles along the loft of the rails as drawn.
    /// <see cref="LoftReport.PoleCount"/> says what it cost.
    /// </summary>
    public bool RailsByHeight { get; init; }

    /// <summary>
    /// A curve the loft is held square to (decision 3232), an edge or a wire, smooth (G1); null (the default) for none.
    /// Each section must be planar, and sits where it passes through the section's plane (nearest the section's center),
    /// though it need not pass through the section itself; the sections must lie along it in their order (either way along
    /// an open one; along a closed one, its way from the first section, through its start where they lie past it, or
    /// against its way where only that holds three or more in order). Between them the loft's sections lie in the planes square to it, in its rotation-minimizing frame (the frame
    /// <see cref="CurveFrameMode.MinimalTwist"/> places sections in, as a sweep's): each section is carried along it as it
    /// is in that frame, and blended to the next by the loft's rule. Exact on lines, circular arcs and smooth chains of
    /// them; along any other curve fitted to within 1e-9 of the loft's size (at least 5e-8 mm, so at small sizes square
    /// only to within 5e-8 mm), measured at eight points a span (<see cref="LoftReport.CenterlineReport.Deviation"/>).
    /// The loft's rule runs by the centerline's length, but within an arc by its rational form (within 7% of its length). The loft's faces are cut where the centerline's curvature
    /// jumps (a line meeting an arc) and on arcs past a third of a turn. A section tilted from square (past 1e-7 rad) has
    /// its tilt blended out over the spans beside it, every section of the loft there in a plane through the centerline,
    /// the rest square (decision 3241); refused only where the loft would run back along the centerline
    /// (<see cref="ModelingDiagnostics.LoftSectionNotSquare"/>) or its crossing is ambiguous; Perpendicular there is square
    /// to the section. <see cref="Rails"/> are followed where they cross the planes square to the centerline, so the loft
    /// stays square to it (decision 3239); a rail that crosses such a plane twice fails with
    /// <see cref="ModelingDiagnostics.LoftRailCrossesTwice"/>. A centerline takes no
    /// <see cref="SectionCondition.Curvature"/> end, its end conditions no weight but 1 (the centerline sets how fast
    /// the loft leaves its ends), and rails no tilted section:
    /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>. <see cref="LoftReport.Centerline"/> says how it was met.
    /// </summary>
    public Curve? Centerline { get; init; }

    /// <summary>
    /// How much more work than their budgets the loft's proofs may do (decision 3696): that its surfaces don't fold, pinch
    /// or cross themselves (decisions 3580, 3581), and its <see cref="SectionCondition.Curvature"/> ends (decision 3209),
    /// over the whole loft and every time it is built again to settle a proof or to search its end weights. 1 by default,
    /// the budgets as they are; 4 lets every one of them do four times as much: the work of all the proofs together, the
    /// pieces a Curvature end's proof may cut (4096), and the fold proof's halvings (100,000 to 400,000) and pieces
    /// (400,000). The budgets are counted, not timed, so a loft builds or is refused alike on every machine, however busy;
    /// one spent refuses the loft with <see cref="ModelingDiagnostics.LoftNotProved"/>, the message naming the budget and
    /// this scale, the values <c>work</c> and <c>work-limit</c> where it is the proofs' work. Most lofts use a small share;
    /// faces whose parameter runs very unevenly along the section (bunched Bézier and B-spline faces of high degree) may
    /// need more, and then take seconds or minutes. There is no time limit: a caller bounds the time with a token, or with
    /// <see cref="Cancellation.Within"/> (decision 3695). Raising it doesn't help a loft refused for another reason: where
    /// the face's foot can't be placed closely enough (a section off a face whose parameter runs very unevenly there, not
    /// brought onto it; decisions 3219 and 3221) the message says so and suggests putting the section on the face. Positive
    /// and finite; a scale under 1 is for tests.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The scale is zero, negative, NaN or infinite.</exception>
    public double WorkLimitScale
    {
        get;
        init => field = double.IsFinite(value) && value > 0 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A loft's work limit scale must be positive and finite.");
    } = 1;
}

/// <summary>
/// A rail of a loft (<see cref="ModelLoftOptions.Rails"/>; decision 3281): a curve the loft's surface follows
/// exactly. It must cross each section once; it may run past the first and last sections, and is trimmed there.
/// </summary>
public sealed record LoftRail
{
    /// <summary>A rail along <paramref name="path"/>.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    public LoftRail(Curve path) => Path = path;

    /// <summary>The curve the loft follows.</summary>
    /// <exception cref="ArgumentNullException">The value is null.</exception>
    public Curve Path
    {
        get;
        init => field = value ?? throw new LayerArgumentNullException(nameof(value));
    }

    /// <summary>
    /// A tag whose point on each section must be where the rail crosses it, within a millionth of the section's size, or the
    /// loft fails with <see cref="ModelingDiagnostics.LoftRailOffTag"/>; null for none.
    /// </summary>
    /// <exception cref="ArgumentException">The tag isn't a tag's text.</exception>
    public string? Tag
    {
        get;
        init => field = value is null ? null : TagTable.Checked(value, nameof(value));
    }
}

public static partial class Operations
{
    // The sections an object gives: each of its faces where it holds several and no solid (a sketch of faces on planes
    // apart), else itself (a part is refused as a section, not lofted face by face)
    private static IEnumerable<Shape> Sections(Shape shape)
    {
        if (!shape.IsDefault && shape.Type == ShapeKind.Compound && shape.Solids().Count == 0 && shape.Faces() is { Count: > 1 } faces)
            return faces.Select(f => (Shape)f);
        return [LoftSection(shape)];
    }

    // A section given as an object holding one face or one wire (a sketch of one region, a curve), that face or wire, so
    // a tagged object can be given as it is (decision 3280)
    private static Shape LoftSection(Shape shape)
    {
        if (shape.IsDefault || shape.Type != ShapeKind.Compound)
            return shape;
        var faces = shape.Faces();
        if (faces.Count == 1)
            return faces[0];
        var wires = shape.Wires();
        return faces.Count == 0 && wires.Count == 1 ? wires[0] : shape;
    }

    // A surface loft's section: as a loft's, and a curve of one edge (an arc, a line, a spline) as the wire of that edge,
    // since a curve object doesn't show whether it holds an edge or a wire (decision 84105)
    private static Shape SurfaceSection(Shape shape)
    {
        var section = LoftSection(shape);
        if (section.IsDefault || section.Type is not (ShapeKind.Edge or ShapeKind.Compound))
            return section;
        if (section.Type == ShapeKind.Compound && (section.Faces().Count > 0 || section.Wires().Count > 0 || section.Edges().Count != 1))
            return section;
        return Wire.FromEdges([section.Edges()[0]]).TryGetValue(out var wire) ? wire : section;
    }

    /// <summary>
    /// A solid lofted through closed sections (wires, or faces, each hole carried through every section) whose points are joined as asked: seams and
    /// connectors between consecutive sections, paired by arc length or parameter between them, shaped between them by one
    /// rule (<see cref="ModelLoftOptions.Interpolation"/>: smooth, straight, or without overshoot), and its ends free,
    /// square to their sections, along a direction or tangent (G1) to faces, each with a weight (decisions 2711 to 2717,
    /// 3296 to 3303, 3249 and 3250); Kerf.Modeling's one loft (decision 3309), where 0.11's <c>Loft(sections, ruled,
    /// clean)</c> lofted by the kernel's <c>Sweeps.Loft</c> (ruled is <see cref="LoftInterpolation.Straight"/> here). The result's report says what was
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
    /// <see cref="ModelingDiagnostics.LoftFaceInSection"/>, <see cref="ModelingDiagnostics.LoftFaceUnderLoft"/>) or on faces
    /// that disagree there (<see cref="ModelingDiagnostics.LoftFacesDisagree"/>), a section that isn't closed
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
    /// 1e-5, where they couldn't be reparametrized to meet it, or where a Matched loft's smooth joins couldn't be joined
    /// feature to feature without its refusal and it was paired by arc length instead), and with <see cref="ModelingDiagnostics.LoftOvershoot"/>,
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
    /// <para>
    /// Point ends (decisions 3252 and 3253): the first or last section may be a point, given as
    /// <c>ShapeFactory.VertexAt(p)</c>, closing the loft to a tip (a cone, a lens with both). Free, the tip is sharp;
    /// <see cref="SectionCondition.Perpendicular"/> (the axis from the neighboring section's center to the tip) or
    /// <see cref="SectionCondition.Along"/> (the axis given) round it into a nose, tangent-continuous and square to that
    /// axis. A nose's weight is not the loft's speed, as at a section, but the section's own size: by weight 1 the surface
    /// arrives at the tip moving in towards the axis as fast, over the tip's span, as the section lies from it, so the nose
    /// is as round at any height with two sections to a tip (by Smooth and weight 1, a paraboloid, half its cylinder); larger
    /// is fuller, smaller nearer the cone (decision 3254). Through more sections Smooth may swell the body whatever the nose;
    /// <see cref="LoftInterpolation.NoOvershoot"/> keeps a body and its nose within their sections. The section beside a nose must wind once round the tip seen along the axis
    /// (an open section closed by its chord, the tip off the chord too; else <see cref="ModelingDiagnostics.LoftNoseOffAxis"/>).
    /// A seam given for a point that isn't the point warns with <see cref="ModelingDiagnostics.LoftSeamIgnored"/>.
    /// <see cref="SectionCondition.Tangent"/> at a point, a ring
    /// with a point, and a connector to a point fail with <see cref="ModelingDiagnostics.LoftOptionsConflict"/>; a face with
    /// holes against a point with <see cref="ConstructionDiagnostics.LoftSectionsDiffer"/>. Open sections loft into a
    /// surface by <see cref="SurfaceLoft(IEnumerable{Shape}, ModelLoftOptions?)"/>: here an open wire fails with
    /// <see cref="ModelingDiagnostics.LoopNotClosed"/>.
    /// </para>
    /// <para>Not yet: conditions on middle sections, and a rule for each span.</para>
    /// </remarks>
    /// <param name="sections">The sections, in order: closed wires, or faces (with holes or without), and a point first or last.</param>
    /// <param name="options">How to join them; null for <see cref="ModelLoftOptions.Default"/>.</param>
    /// <exception cref="ArgumentException">Fewer than two sections (three for a ring), one that isn't a wire, face or
    /// point, a point not first or last, only points, or seams not one per section.</exception>
    public static Result<LoftedPart> Loft(IEnumerable<Shape> sections, ModelLoftOptions? options = null) => Loft<Shape>(sections, options);

    /// <summary>The loft through objects of any kinds together (a rectangle to a circle), each bringing its record.</summary>
    /// <inheritdoc cref="Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>
    public static Result<LoftedPart> Loft(IEnumerable<IShape> sections, ModelLoftOptions? options = null) => Loft<IShape>(sections, options);

    /// <summary>
    /// The loft through objects or shapes of one kind (<see cref="Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>): an
    /// object given brings its record, so what each of the loft's faces and edges was derived from is known (decision 2759).
    /// </summary>
    /// <inheritdoc cref="Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>
    public static Result<LoftedPart> Loft<T>(IEnumerable<T> sections, ModelLoftOptions? options = null) where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(sections);
        options ??= ModelLoftOptions.Default;
        var given = sections.ToList();
        // An object holding several faces (a sketch of faces on planes apart), given alone, gives each as a section, in its
        // order, as build123d's loft of a sketch does; among other sections it is refused, not lofted face after face where
        // 0.11's loft lofted its faces side by side (review of 3309)
        if (given.Count > 1 && given.FindIndex(s => s is not null && Sections(s.AsShape()).Count() > 1) is var several and >= 0)
            throw new LayerArgumentException($"Section {several + 1} holds {Sections(given[several].AsShape()).Count()} faces: give each face's sections a loft "
                + "of their own, or the object alone to loft through its faces in order.", nameof(sections));
        var list = given.SelectMany(s => s is null ? [default] : Sections(s.AsShape())).ToList();
        if (list.Count < (options.Closed ? 3 : 2))
            throw new LayerArgumentException(options.Closed ? "A closed loft needs three sections or more." : "A loft needs two sections or more.", nameof(sections));
        if (list.Any(s => s.IsDefault))
            throw new LayerArgumentException("A section can't be a null shape.", nameof(sections));
        if (!options.Seams.IsEmpty && options.Seams.Length != list.Count)
            throw new LayerArgumentException($"Give one seam for each of the {list.Count} sections, or none.", nameof(options));
        CheckPoints(list, options);
        return Failures.Try(() =>
        {
            // An object that is something but has nothing to loft a solid through (points, an open curve) is refused as
            // having no faces, as 0.11's loft did (decision 3309), not read as a section of no kind (a wire given as itself
            // goes on, an open one refused as open, pointing to SurfaceLoft)
            for (int i = 0; i < given.Count; i++)
                if (given[i].AsShape() is { Type: ShapeKind.Compound } held && held.Faces().Count == 0
                    && !(held.Wires() is { Count: 1 } wires && wires[0].IsClosed))
                    throw Failures.NoFaces("loft through", [held], $"section {i + 1} of {given.Count} has no faces");
            // The objects given, so what each face and edge of the loft was derived from is known (decision 2759)
            using var log = HistoryLog.Open();
            log.Bring(given);
            // (one for each section: an object giving several faces stands for each, so a tag or rail on a later section is
            // looked up on its own object; review of 3309, S2)
            return Kerf.Modeling.ControlledLoft.Build(list, options, [.. given.SelectMany(x => Sections(x.AsShape()).Select(_ => (IShape)x))]);
        });
    }

    /// <summary>
    /// A surface lofted through sections (decision 3251): open wires, which make a sheet, or closed wires, which make an
    /// uncapped tube; a point (<c>ShapeFactory.VertexAt(p)</c>) may be the first or last section, closing it to a tip (a
    /// fan, from an open section). It is one shell, as a <see cref="Sketch"/>, joined, paired and shaped by the same options
    /// and rules as <see cref="Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>, which proves it free of folds and
    /// crossings alike. No caps, so no section need be planar.
    /// </summary>
    /// <remarks>
    /// <para>
    /// An open section's fractions run from its start to its end, and nothing wraps round it. An open section has no
    /// "anticlockwise", so each runs whichever way pairs better with the section before it (start to start, or start to
    /// end), the first as given; where neither is nearer by twice the other, it fails with
    /// <see cref="ModelingDiagnostics.LoftDirectionAmbiguous"/>, and <see cref="ModelLoftOptions.Seams"/> say which: on an
    /// open section a seam names the end it starts from (any other point fails with
    /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>). A ring of open sections is a band; one that comes back
    /// reversed (a Möbius band) fails with <see cref="ModelingDiagnostics.LoftRingTwisted"/>. Open and closed sections
    /// together fail with <see cref="ConstructionDiagnostics.LoftSectionsDiffer"/>, its value <c>open</c> saying so.
    /// </para>
    /// <para>
    /// End conditions on open sections: Free as anywhere; <see cref="SectionCondition.Perpendicular"/> only on a section
    /// with a plane (planar and not straight; else <see cref="ModelingDiagnostics.NotPlanar"/>);
    /// <see cref="SectionCondition.Along"/> not within 1e-3 rad of the section's tangent anywhere, of its plane, or against
    /// the loft's way (<see cref="ModelingDiagnostics.LoftDirectionNotAlong"/>); <see cref="SectionCondition.Tangent"/> as
    /// on a closed section, carrying a face's surface on across the section's edge.
    /// </para>
    /// </remarks>
    /// <param name="sections">The sections, in order: wires, open or closed alike, and points at the ends. An edge, or a
    /// curve object of one edge (an arc, a line, a spline), is taken as the wire of that edge.</param>
    /// <param name="options">How to join them; null for <see cref="ModelLoftOptions.Default"/>.</param>
    /// <exception cref="ArgumentException">Fewer than two sections (three for a ring), one that isn't a wire, an edge or a point, a
    /// point not first or last, only points, or seams not one per section.</exception>
    public static Result<LoftedSurface> SurfaceLoft(IEnumerable<Shape> sections, ModelLoftOptions? options = null) => SurfaceLoft<Shape>(sections, options);

    /// <summary>The surface loft through objects or shapes of one kind (<see cref="SurfaceLoft(IEnumerable{Shape}, ModelLoftOptions?)"/>).</summary>
    /// <inheritdoc cref="SurfaceLoft(IEnumerable{Shape}, ModelLoftOptions?)"/>
    public static Result<LoftedSurface> SurfaceLoft<T>(IEnumerable<T> sections, ModelLoftOptions? options = null) where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(sections);
        options ??= ModelLoftOptions.Default;
        var given = sections.ToList();
        var list = given.Select(s => s is null ? default : SurfaceSection(s.AsShape())).ToList();
        if (list.Count < (options.Closed ? 3 : 2))
            throw new LayerArgumentException(options.Closed ? "A closed loft needs three sections or more." : "A loft needs two sections or more.", nameof(sections));
        if (list.Any(s => s.IsDefault))
            throw new LayerArgumentException("A section can't be a null shape.", nameof(sections));
        if (list.FindIndex(s => s.Type != ShapeKind.Wire && s.Type != ShapeKind.Vertex) is var other and >= 0)
            throw new LayerArgumentException($"Section {other} is {TopoUtil.KindWithArticle(list[other])}, where a surface loft takes wires, edges and points.", nameof(sections));
        if (!options.Seams.IsEmpty && options.Seams.Length != list.Count)
            throw new LayerArgumentException($"Give one seam for each of the {list.Count} sections, or none.", nameof(options));
        CheckPoints(list, options);
        return Failures.Try(() =>
        {
            using var log = HistoryLog.Open();
            log.Bring(given);
            var made = Kerf.Modeling.ControlledLoft.BuildSurface(list, options, [.. given.Select(x => (IShape)x)]);
            // A point at each end closes the surface round, with nothing inside it: said, not refused (decision 3678)
            if (!options.Closed && list[0].Type == ShapeKind.Vertex && list[^1].Type == ShapeKind.Vertex && made.Surface.Shells().All(s => s.IsClosed))
                WarningLog.Raise(Diagnostic.Info(ModelingDiagnostics.LoftSurfaceClosed,
                    "The surface closes on itself, from the point at one end to the point at the other: it is a closed shell, not a solid. Use Loft for the solid."));
            return made;
        });
    }

    // A point (a vertex) may be a loft's first or last section only, and a loft needs a section with edges (decision 3252);
    // a ring's points are refused by the loft, as options that conflict
    private static void CheckPoints(List<Shape> list, ModelLoftOptions options)
    {
        var points = list.Select(s => s.Type == ShapeKind.Vertex).ToList();
        if (points.All(x => x))
            throw new LayerArgumentException("A loft needs a section with edges: its sections are all points.", "sections");
        if (!options.Closed && points.Skip(1).SkipLast(1).Any(x => x))
            throw new LayerArgumentException("A point can be only a loft's first or last section, where the loft closes to a tip.", "sections");
    }
}
