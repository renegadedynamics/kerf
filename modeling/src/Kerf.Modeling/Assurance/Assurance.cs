using System.Collections.Frozen;
using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>How a check a result passed was decided (<see cref="AssuranceCheck"/>, decision 3430).</summary>
/// <remarks>Not 0: <c>default</c> is no basis.</remarks>
public enum CheckBasis
{
    /// <summary>Proved over the whole domain, its rounding accounted for (a row marked rigorous in Kerf's proof inventory).</summary>
    Proved = 1,

    /// <summary>
    /// Checked densely (every knot span, several points a span, every peak refined), or proved with a rounding allowance not
    /// yet audited: checked, not proved.
    /// </summary>
    Measured = 2,

    /// <summary>Checked at samples coarser than a dense measure (even samples, a grid, a capped count): a fault between them could be missed.</summary>
    Sampled = 3,

    /// <summary>A check that can only find the result wrong (a volume rule, points at proved depths): passing it says no fault was found, not that there is none.</summary>
    Refutation = 4,
}

/// <summary>What a face's figure was measured against (<see cref="FaceFigure"/>, decision 3430).</summary>
/// <remarks>Not 0: <c>default</c> is none.</remarks>
public enum FigureReference
{
    /// <summary>The loop of edges the face was built to span (a <see cref="Patch"/>): the face's own edges against the edges given, both ways.</summary>
    Boundary = 1,

    /// <summary>The curves the face was built through (a <see cref="NetworkSurface"/>): each curve's distance from the face's surface.</summary>
    Curves = 2,

    /// <summary>The surface a ball sweeps rolling along the filleted edges on the faces beside them (a fillet's round): the
    /// distance from the round to the boundary of the balls' union, the balls solved apart from the round's construction.</summary>
    RollingBall = 3,

    /// <summary>A curvature-continuous fillet's section (<see cref="Kerf.Fillets.FilletSection.Curvature"/>) swept along the edge: the
    /// distance from the round to it, the section solved from its definition apart from the round's construction.</summary>
    Section = 4,
}

/// <summary>
/// How far a face's surface lies from what it was built to stand for, and how that figure was obtained (decision 3430): a
/// patch's boundary against the loop given, a network surface against its curves.
/// </summary>
/// <param name="Face">The face, as the step that stated the figure made it; after a move of the object its own face is the
/// one of the same underlying shape (<c>IsPartner</c>).</param>
/// <param name="Deviation">The largest distance, mm, and its basis: only <see cref="FigureBasis.Exact"/> and
/// <see cref="FigureBasis.Proved"/> bound the truth; <see cref="FigureBasis.Measured"/> is the largest a dense measure found,
/// never a guarantee.</param>
/// <param name="Against">What the distance is measured against.</param>
public sealed record FaceFigure(Face Face, Figure Deviation, FigureReference Against)
{
    // The shapes Verify measures the face against, as the step that stated it gave them: pairs of the edges given and the
    // face's own edge along them (Boundary), or the curves (Curves); null where the step kept none
    internal ImmutableArray<(Edge Given, Edge Own)> Pairs { get; init; }

    internal ImmutableArray<Edge> Curves { get; init; }

    /// <summary>The face, its figure with its basis, and what it is measured against, as "Face: 1.2E-06 (Measured) against its Boundary".</summary>
    public override string ToString() => string.Create(CultureInfo.InvariantCulture, $"Face: {Deviation} against its {Against}");
}

/// <summary>A check a result passed, named by the diagnostic code it refuses with, and how it was decided (decision 3430).</summary>
/// <param name="Code">The check, as the code of the failure it gives when it fails (<c>modeling.patch-inexact</c>).</param>
/// <param name="Basis">Proved, measured, sampled, or a refutation.</param>
public sealed record AssuranceCheck(string Code, CheckBasis Basis)
{
    /// <summary>What the check didn't ask, in plain English ("faces that share a corner weren't asked of each other"); empty where it asked all it looks for.</summary>
    public string Note { get; init; } = "";
}

/// <summary>Why a check isn't among those a result passed (<see cref="AssuranceNotChecked"/>).</summary>
/// <remarks>Not 0: <c>default</c> is no reason.</remarks>
public enum NotCheckedKind
{
    /// <summary>It wasn't made: nobody has looked.</summary>
    NotRun = 1,

    /// <summary>It was made and couldn't tell.</summary>
    Undecided = 2,

    /// <summary>It wasn't made because it isn't needed: how the shape was made can't give the fault it looks for.</summary>
    NotNeeded = 3,
}

/// <summary>A general check a result didn't pass by being made, and why (<see cref="ShapeAssurance.NotChecked"/>, kernel decision 88204).</summary>
/// <param name="Code">The check, as the code of what it says when it fails (<c>kerf.faces-cross</c>).</param>
/// <param name="Kind">Not run, undecided, or not needed.</param>
/// <param name="Reason">Why, in words that follow "because".</param>
public sealed record AssuranceNotChecked(string Code, NotCheckedKind Kind, string Reason)
{
    // Where it isn't needed, the sizes the argument was made at
    internal GeneralChecks.Plain? Plain { get; init; }
}

/// <summary>
/// How sure a shape is, and why (decision 3430; the guide, "How sure is a result"): its class, the step that made it's
/// figures, the tolerances it applied, the checks it passed, and the assurances of the objects it was made from, carried on
/// every object as its warnings are (<see cref="ModelShape.Assurance"/>).
/// </summary>
/// <remarks>
/// <para>
/// <b>Classes.</b> <see cref="AssuranceClass.Exact"/>: made by representation, every figure exact up to rounding (a box, a
/// circle extruded). <see cref="AssuranceClass.Proved"/>: every figure exact or proved, rounding counted.
/// <see cref="AssuranceClass.Measured"/>: its figures densely measured, every knot span and every peak refined: checked,
/// <b>not</b> guaranteed. <see cref="AssuranceClass.Unverified"/>: a figure coarser than that, or none stated at all (an
/// operation that states no figures yet, an imported shape until <see cref="ModelShape.Verify"/>).
/// </para>
/// <para>
/// <b>Weakest wins.</b> <see cref="Class"/> is the least sure of the step's own (<see cref="StepClass"/>) and its inputs'
/// (<see cref="Inputs"/>): a Boolean of an imported part reads Unverified however exact the Boolean.
/// </para>
/// <para>
/// <b>No extra work.</b> The assurance is what the step already computed; nothing is measured or proved for it. The
/// independent audit is <see cref="ModelShape.Verify"/>, run only when asked.
/// </para>
/// <para>Immutable, and safe to share between threads.</para>
/// </remarks>
public sealed class ShapeAssurance
{
    /// <summary>The assurance of an object no step stated anything for: <see cref="AssuranceClass.Unverified"/>.</summary>
    public static ShapeAssurance Unstated { get; } = new(AssuranceClass.Unverified, AssuranceClass.Unverified, "no step stated how it was made",
        [], [], [], [], [], settledByEdges: false, isVerified: false)
    {
        NotChecked = GeneralChecks.Unmade,
    };

    // The step class of the statements other than face and edge figures (an explicit class, a step's own figures), for Verify
    // to fold its re-measured faces in again
    private readonly AssuranceClass _floor;

    internal ShapeAssurance(AssuranceClass stepClass, AssuranceClass floor, string reason, ImmutableArray<AppliedTolerance> tolerances,
                            ImmutableArray<FaceFigure> faces, ImmutableArray<EdgeFigure> edges, ImmutableArray<AssuranceCheck> checks,
                            ImmutableArray<ShapeAssurance> inputs, bool settledByEdges, bool isVerified)
    {
        StepClass = stepClass;
        _floor = floor;
        Reason = reason;
        Tolerances = tolerances;
        Faces = faces;
        Edges = edges;
        Checks = checks;
        Inputs = inputs;
        SettledByEdges = settledByEdges;
        IsVerified = isVerified;
        var weakest = stepClass;
        foreach (var input in inputs)
            if (input.Class > weakest)
                weakest = input.Class;
        Class = weakest;
    }

    /// <summary>The shape's class: the least sure of its step's (<see cref="StepClass"/>) and its inputs' (<see cref="Inputs"/>).</summary>
    public AssuranceClass Class { get; }

    /// <summary>The class of the step that made the shape alone: from what it stated (<see cref="Reason"/>).</summary>
    public AssuranceClass StepClass { get; }

    /// <summary>Why the step reads its class, in words: "an exact primitive", "a Boolean: its section edges' distances as the Boolean measured them", "states no figures".</summary>
    public string Reason { get; }

    /// <summary>The tolerances the step applied, each with the term of its rule that set it (<see cref="AppliedTolerance"/>).</summary>
    public ImmutableArray<AppliedTolerance> Tolerances { get; }

    /// <summary>The figures of the step's faces that aren't exact (sparse: a face not listed adds nothing to the class).</summary>
    public ImmutableArray<FaceFigure> Faces { get; }

    /// <summary>
    /// The figures of edges' distances from their faces: filled by <see cref="ModelShape.Verify"/> (every edge of the shape),
    /// empty in an assurance as made.
    /// </summary>
    public ImmutableArray<EdgeFigure> Edges { get; }

    /// <summary>
    /// The checks the step passed, each with how it was decided: its own, and the general ones made on what an operation gives
    /// (<c>kerf.outline-open</c>: every face's outline closes; <c>kerf.tolerance-grown</c>; <c>kerf.faces-cross</c>).
    /// </summary>
    /// <remarks>A general check that found something is in neither this nor <see cref="NotChecked"/>: the object's
    /// <see cref="ModelShape.Warnings"/> say it, under the check's code, or, for an operation with a check of its own for the same,
    /// under that one's (<c>boolean.tolerance-grown</c>).</remarks>
    public ImmutableArray<AssuranceCheck> Checks { get; private init; }

    /// <summary>
    /// The general checks not among <see cref="Checks"/>, each with why (kernel decision 88204): not run, made and undecided, or not
    /// needed, as how the shape was made can't give the fault. So a check in neither list, and not warned of, is one this
    /// version of Kerf doesn't have. An object an operation only made on the way to its result isn't checked; what the
    /// operation gives is.
    /// </summary>
    public ImmutableArray<AssuranceNotChecked> NotChecked { get; private init; } = [];

    /// <summary>The assurances of the objects the step took in, in the order taken in, each once.</summary>
    public ImmutableArray<ShapeAssurance> Inputs { get; }

    /// <summary>Whether this is the result of <see cref="ModelShape.Verify"/>, the independent audit, rather than what the step stated.</summary>
    public bool IsVerified { get; }

    // This with what the general checks of its shape found, where they were made
    private ShapeAssurance WithGeneral(GeneralChecks.Verdict? found) => found is { } f ? WithGeneral(f.Passed, f.NotMade) : this;

    /// <summary>This with what the general checks of the result found, after the step's own checks.</summary>
    internal ShapeAssurance WithGeneral(ImmutableArray<AssuranceCheck> passed, ImmutableArray<AssuranceNotChecked> notChecked) =>
        new(StepClass, _floor, Reason, Tolerances, Faces, Edges, [.. Checks.Where(c => !GeneralChecks.IsGeneral(c.Code)), .. passed], Inputs, SettledByEdges, IsVerified)
        {
            NotChecked = notChecked,
            Origin = Origin,
            _statements = _statements,
        };

    /// <summary>The same of <paramref name="other"/>, where an object's constructor states its assurance again after its shape was checked.</summary>
    internal ShapeAssurance WithGeneralOf(ShapeAssurance? other) =>
        other is null ? this : WithGeneral([.. other.Checks.Where(c => GeneralChecks.IsGeneral(c.Code))], other.NotChecked);

    // The step that made this, for a step round it to tell an object made inside it from one taken in (AfterStep)
    internal StepToken? Origin { get; init; }

    // A step whose claims are its edges' distances from their faces (a Boolean, an import): Verify's audit of every edge of the
    // shape settles its class
    internal bool SettledByEdges { get; }

    internal AssuranceClass Floor => _floor;

    /// <summary>The class and the reason, as "Measured (a Boolean: …)".</summary>
    public override string ToString() => $"{Class} ({Reason})";

    /// <summary>The class a figure of <paramref name="basis"/> allows: Exact, Proved and Measured their own; AtLeast and Estimate Unverified.</summary>
    internal static AssuranceClass ClassOf(FigureBasis basis) => basis switch
    {
        FigureBasis.Exact => AssuranceClass.Exact,
        FigureBasis.Proved => AssuranceClass.Proved,
        FigureBasis.Measured => AssuranceClass.Measured,
        _ => AssuranceClass.Unverified,
    };

    internal static AssuranceClass Weaker(AssuranceClass a, AssuranceClass b) => a > b ? a : b;

    /// <summary>
    /// The assurance of what a step made (<paramref name="made"/>, the object's own where it holds one), from what the step
    /// stated (<paramref name="log"/>) and the objects it took in (decision 3430):
    /// (1) a step that stated nothing, whose object was made by a step inside it, gives that object's assurance (a wrapper:
    /// <c>Patch.Make</c> round the constructor); otherwise it reads Unverified, "states no figures", above its inputs;
    /// (2) a step that stated only that it keeps its input (a rigid move) gives the object's assurance as it is;
    /// (3) otherwise the step's own node: its class from its statements, above its inputs.
    /// </summary>
    internal static ShapeAssurance AfterStep(WarningLog.Collector log, ShapeAssurance? made) => Stated(log, made).WithGeneral(log.General);

    private static ShapeAssurance Stated(WarningLog.Collector log, ShapeAssurance? made)
    {
        var stated = log.Stated;
        var inputs = log.AssuranceInputs;
        var tolerances = TolerancesRaised(log.Raised);
        bool inner = made?.Origin is { } origin && origin.IsWithin(log.Token);
        // A wrapper round a step inside it that made the object: that object's assurance (the tolerances the inner step
        // stated in infos, handed on to this one as warnings are, are already in it)
        if (stated is null && inner)
        {
            // Unless the wrapper took in something less sure than that object says it is: then no surer than that
            // (decision 3430, round 2)
            if (!inputs.Any(i => i.Class > made!.Class))
                return made!;
            return Node(new AssuranceStatements(), inputs, made, log.Token, keepsInner: true);
        }
        stated ??= new AssuranceStatements();
        if (stated.OnlyKeeps && made is not null)
            return made;
        foreach (var tolerance in tolerances)
            stated.Tolerances.Add(tolerance);
        return Node(stated, inputs, made, log.Token);
    }

    /// <summary>
    /// The assurance of an object whose constructor's step went on after building its shape (<c>Constructing</c>): what the
    /// rest stated and took in, added to what building it did.
    /// </summary>
    internal static ShapeAssurance Constructed(ShapeAssurance? built, WarningLog.Collector log)
    {
        var stated = built?._statements?.Copy() ?? new AssuranceStatements();
        if (log.Stated is { } more)
            stated.Add(more);
        return Node(stated, [.. built?.Inputs ?? [], .. log.AssuranceInputs], null, built?.Origin ?? log.Token).WithGeneralOf(built);
    }

    /// <summary>Whether objects of <paramref name="type"/> are primitives exact by representation (lines, conics, planes, quadrics, poles given).</summary>
    internal static bool IsExactPrimitive(Type type) => ExactPrimitives.Contains(type);

    // Their geometry is the kernel's own analytic kinds, or the B-spline or Bézier of the poles given: nothing fitted
    private static readonly FrozenSet<Type> ExactPrimitives = new[]
    {
        typeof(Box), typeof(Cone), typeof(Cylinder), typeof(Sphere), typeof(Torus), typeof(Wedge), typeof(ConvexPolyhedron),
        typeof(Circle), typeof(Ellipse), typeof(Polygon), typeof(Rectangle), typeof(RectangleRounded), typeof(RegularPolygon),
        typeof(SlotCenterPoint), typeof(SlotCenterToCenter), typeof(SlotOverall), typeof(Trapezoid), typeof(Triangle),
        typeof(Line), typeof(PolarLine), typeof(CenterArc), typeof(RadiusArc), typeof(SagittaArc),
        typeof(ThreePointArc), typeof(TangentArc), typeof(EllipticalCenterArc), typeof(EllipticalStartArc),
        typeof(HyperbolicCenterArc), typeof(ParabolicCenterArc), typeof(BSpline), typeof(Bezier), typeof(Polyline),
        typeof(FilletPolyline),
    }.ToFrozenSet();

    /// <summary>The assurance of an exact primitive made now: Exact, no inputs.</summary>
    internal static ShapeAssurance ExactPrimitive() =>
        new(AssuranceClass.Exact, AssuranceClass.Exact, "an exact primitive", [], [], [], [], [], settledByEdges: false, isVerified: false)
        {
            Origin = WarningLog.CurrentToken,
        };

    /// <summary>
    /// The assurance of an object made round shapes as they are (<c>new Part(solids)</c>, an assembly's children): the only
    /// source's, or a node above several, whose class is the least sure of theirs (decision 84502). Null where what they came from
    /// isn't known (<see cref="SourcesOf"/>), which reads <see cref="Unstated"/>.
    /// </summary>
    /// <remarks>Null inside a step too: an operation says itself how sure what it makes is, and a wrapper it makes on the way
    /// doesn't say it for it.</remarks>
    internal static ShapeAssurance? Around(IReadOnlyList<ModelShape>? sources)
    {
        if (sources is null || sources.Count == 0 || WarningLog.CurrentToken is not null)
            return null;
        ShapeAssurance[] all = [.. sources.Select(s => s.Assurance).Distinct(ReferenceEqualityComparer.Instance).Cast<ShapeAssurance>()];
        if (all.Length == 1)
            return ReferenceEquals(all[0], Unstated) ? null : all[0];
        return new ShapeAssurance(AssuranceClass.Exact, AssuranceClass.Exact, "holds shapes as they are", [], [], [], [], [.. all],
                                  settledByEdges: false, isVerified: false) { NotChecked = GeneralChecks.Holding };
    }

    /// <summary>As <see cref="Around(IReadOnlyList{ModelShape}?)"/>, of a list of shapes, by the objects they were selected from.</summary>
    internal static ShapeAssurance? Around<T>(IEnumerable<T> shapes) where T : IShape =>
        WarningLog.CurrentToken is null ? Around(SourcesOf(shapes)) : null;

    /// <summary>
    /// The objects a list of shapes was selected from (<see cref="ShapeList{T}.Origin"/>, and those of lists added to it), those
    /// that hold one of its shapes; null where a shape in it is none of theirs, or it is no selection from objects, as then
    /// nothing is known of it: a list keeps its origin when a shape from elsewhere is added, so each is looked for.
    /// </summary>
    internal static IReadOnlyList<ModelShape>? SourcesOf<T>(IEnumerable<T> shapes) where T : IShape
    {
        if (shapes is not ShapeList<T> list || list.Count == 0)
            return null;
        var objects = list.Origins.OfType<ModelShape>().Where(m => !TopoUtil.IsNothing(m.ShapeHeld)).ToList();
        if (objects.Count == 0)
            return null;
        var held = new Dictionary<Shape, List<ModelShape>>(ShapeComparer.Same);
        foreach (var kind in list.Select(s => s.AsShape()).Where(s => !s.IsDefault).Select(s => s.Type).Distinct())
            foreach (var model in objects)
                foreach (var sub in TopoUtil.Entities(model.ShapeHeld, kind))
                    if (!held.TryGetValue(sub, out var by))
                        held[sub] = [model];
                    else if (!by.Contains(model, ReferenceEqualityComparer.Instance))
                        by.Add(model);
        var found = new List<ModelShape>();
        foreach (var shape in list)
        {
            if (shape.AsShape() is not { IsDefault: false } sub || !held.TryGetValue(sub, out var by))
                return null;
            foreach (var model in by)
                if (!found.Contains(model, ReferenceEqualityComparer.Instance))
                    found.Add(model);
        }
        return found;
    }

    // The step's node: its statements and its inputs (with the object a step inside it made, where it isn't one taken in)
    private static ShapeAssurance Node(AssuranceStatements stated, IReadOnlyList<ShapeAssurance> inputs, ShapeAssurance? made, StepToken? origin,
                                       bool keepsInner = false)
    {
        // A wrapper keeping its inner object's figures: it states that it keeps them, so its own class is exact and its
        // class the weakest of the inner object's and its other inputs'
        if (keepsInner)
            stated.StateKeeps();
        var inner = made;
        var all = ImmutableArray.CreateBuilder<ShapeAssurance>();
        var seen = new HashSet<ShapeAssurance>(ReferenceEqualityComparer.Instance);
        foreach (var input in inputs.Append(inner))
            if (input is not null && seen.Add(input))
                all.Add(input);
        var (floor, stepClass, reason) = stated.Classes();
        return new ShapeAssurance(stepClass, floor, reason, [.. stated.Tolerances.Distinct()], [.. stated.Faces], [], [.. stated.Checks.Distinct()],
                                  all.ToImmutable(), stated.SettledByEdges, isVerified: false)
        {
            Origin = origin,
            _statements = stated,
        };
    }

    // What the step stated, for a constructor that goes on stating (Constructed)
    private AssuranceStatements? _statements;

    // The tolerances stated in the infos and warnings the step raised (modeling.tolerance-applied, modeling.tolerance-large)
    private static ImmutableArray<AppliedTolerance> TolerancesRaised(IReadOnlyList<Diagnostic> raised)
    {
        var found = ImmutableArray.CreateBuilder<AppliedTolerance>();
        foreach (var diagnostic in raised)
            if ((diagnostic.Code == ModelingDiagnostics.ToleranceApplied || diagnostic.Code == ModelingDiagnostics.ToleranceLarge)
                && AppliedTolerance.From(diagnostic) is { } tolerance && !found.Contains(tolerance))
                found.Add(tolerance);
        return found.ToImmutable();
    }

    /// <summary>
    /// This assurance for a copy scaled by <paramref name="factor"/> (uniform, positive): the step's face figures and
    /// tolerances scaled with it, its faces moved by <paramref name="transform"/>; the shapes they were measured against are
    /// dropped, so Verify can't measure the scaled figures again and they stand as stated (round 3). The class is unchanged.
    /// </summary>
    internal ShapeAssurance Scaled(double factor, Transform3D transform)
    {
        if (factor == 1)
            return this;
        return Scaled(factor, transform, new Dictionary<ShapeAssurance, ShapeAssurance>(ReferenceEqualityComparer.Instance));
    }

    // Each node of the tree once, its inputs' first, iteratively (histories may be thousands of steps deep), so no unscaled
    // figure is left anywhere in it (round 4)
    private ShapeAssurance Scaled(double factor, Transform3D transform, Dictionary<ShapeAssurance, ShapeAssurance> done)
    {
        string note = string.Create(CultureInfo.InvariantCulture, $"; scaled by {factor:G6}");
        var stack = new Stack<(ShapeAssurance Node, bool Expanded)>();
        stack.Push((this, false));
        while (stack.Count > 0)
        {
            var (node, expanded) = stack.Pop();
            if (done.ContainsKey(node))
                continue;
            if (ReferenceEquals(node, Unstated))
            {
                done[node] = node;
                continue;
            }
            if (!expanded)
            {
                stack.Push((node, true));
                foreach (var input in node.Inputs)
                    if (!done.ContainsKey(input))
                        stack.Push((input, false));
                continue;
            }
            done[node] = new ShapeAssurance(node.StepClass, node._floor, node.Reason + note,
                                            [.. node.Tolerances.Select(t => t with { Value = t.Value * factor })],
                                            [.. node.Faces.Select(f => new FaceFigure(ShapeTransforms.Apply(f.Face, transform).Shape.As<Face>(),
                                                                                      f.Deviation with { Value = f.Deviation.Value * factor }, f.Against))],
                                            [], node.Checks, [.. node.Inputs.Select(i => done[i])], node.SettledByEdges, isVerified: false)
            {
                Origin = node.Origin,
                NotChecked = GeneralChecks.Scaled(node.NotChecked, factor),
            };
        }
        return done[this];
    }

    /// <summary>A copy as <see cref="ModelShape.Verify"/> found it: its class, faces, edges and the inputs' as re-measured.</summary>
    internal ShapeAssurance Verified(AssuranceClass stepClass, ImmutableArray<FaceFigure> faces, ImmutableArray<EdgeFigure> edges,
                                     ImmutableArray<ShapeAssurance> inputs, string reason) =>
        new(stepClass, _floor, reason, Tolerances, faces, edges, Checks, inputs, SettledByEdges, isVerified: true) { NotChecked = NotChecked };
}

/// <summary>
/// What a step stated about the shape it makes (decision 3430), collected as it runs (<see cref="WarningLog.Collector"/>):
/// figures, an explicit class, checks, tolerances. Only the innermost step running hears a statement; a step inside
/// another keeps its own, on the object it makes.
/// </summary>
internal sealed class AssuranceStatements
{
    internal AssuranceClass? Floor { get; private set; }

    internal string? Reason { get; private set; }

    internal bool Keeps { get; private set; }

    internal bool SettledByEdges { get; private set; }

    internal List<FaceFigure> Faces { get; } = [];

    internal List<AssuranceCheck> Checks { get; } = [];

    internal List<AppliedTolerance> Tolerances { get; } = [];

    /// <summary>Why the general checks aren't needed of what the step makes (kernel decision 88207); null where they are.</summary>
    internal GeneralChecks.Plain? ByConstruction { get; set; }

    /// <summary>Why no two faces of what the step makes can cross, so that they needn't be looked for; null where they must be.</summary>
    internal GeneralChecks.Plain? CannotCross { get; set; }

    /// <summary>The solids the step asked whether two of their faces cross, with the check, which each passed.</summary>
    internal List<(Shape Solid, Kerf.Healing.GeneralCheck Passed)> Uncrossed { get; } = [];

    /// <summary>Whether the step read its shape from a file.</summary>
    internal bool FromFile { get; set; }

    // A figure of the step as a whole (a loft's pairing), folded into its class
    private AssuranceClass? _figures;

    internal bool OnlyKeeps => Keeps && Floor is null && _figures is null && Faces.Count == 0 && Checks.Count == 0 && Tolerances.Count == 0
                               && !SettledByEdges;

    internal void State(AssuranceClass floor, string reason, bool settledByEdges = false)
    {
        Floor = Floor is { } f ? ShapeAssurance.Weaker(f, floor) : floor;
        Reason ??= reason;
        SettledByEdges |= settledByEdges;
    }

    internal void StateKeeps() => Keeps = true;

    internal void StateFigure(Figure figure)
    {
        if (!figure.IsStated)
            return;
        var c = ShapeAssurance.ClassOf(figure.Basis);
        _figures = _figures is { } f ? ShapeAssurance.Weaker(f, c) : c;
    }

    internal void Add(AssuranceStatements more)
    {
        if (more.Floor is { } floor)
            State(floor, more.Reason ?? "", more.SettledByEdges);
        else
            SettledByEdges |= more.SettledByEdges;
        Reason ??= more.Reason;
        Keeps |= more.Keeps;
        FromFile |= more.FromFile;
        ByConstruction ??= more.ByConstruction;
        CannotCross ??= more.CannotCross;
        if (more._figures is { } f)
            _figures = _figures is { } g ? ShapeAssurance.Weaker(f, g) : f;
        Faces.AddRange(more.Faces);
        Checks.AddRange(more.Checks);
        Tolerances.AddRange(more.Tolerances);
        Uncrossed.AddRange(more.Uncrossed);
    }

    /// <summary>These, their faces moved by <paramref name="by"/>.</summary>
    internal AssuranceStatements Moved(Passage by)
    {
        var moved = Copy();
        for (int i = 0; i < moved.Uncrossed.Count; i++)
            moved.Uncrossed[i] = moved.Uncrossed[i] with { Solid = Relocation.Of(moved.Uncrossed[i].Solid, by) };
        for (int i = 0; i < moved.Faces.Count; i++)
        {
            var f = moved.Faces[i];
            moved.Faces[i] = f with
            {
                Face = Relocation.Of(f.Face, by),
                Pairs = f.Pairs.IsDefault ? default : [.. f.Pairs.Select(p => (Relocation.Of(p.Given, by), Relocation.Of(p.Own, by)))],
                Curves = f.Curves.IsDefault ? default : [.. f.Curves.Select(c => Relocation.Of(c, by))],
            };
        }
        return moved;
    }

    internal AssuranceStatements Copy()
    {
        var copy = new AssuranceStatements { Floor = Floor, Reason = Reason, Keeps = Keeps, SettledByEdges = SettledByEdges, FromFile = FromFile, ByConstruction = ByConstruction, CannotCross = CannotCross, _figures = _figures };
        copy.Faces.AddRange(Faces);
        copy.Checks.AddRange(Checks);
        copy.Tolerances.AddRange(Tolerances);
        copy.Uncrossed.AddRange(Uncrossed);
        return copy;
    }

    /// <summary>
    /// The step's class without its face figures (the floor Verify folds re-measured faces into), its class, and why: an
    /// explicit class, a kept input (exact), figures' bases, the weakest of them; nothing of those is Unverified, "states no
    /// figures" (a check or a tolerance alone says nothing about how true the shape is).
    /// </summary>
    internal (AssuranceClass Floor, AssuranceClass Step, string Reason) Classes()
    {
        AssuranceClass? floor = Floor;
        if (_figures is { } figures)
            floor = floor is { } f ? ShapeAssurance.Weaker(f, figures) : figures;
        if (Keeps)
            floor ??= AssuranceClass.Exact;
        AssuranceClass? step = floor;
        foreach (var face in Faces)
        {
            var c = ShapeAssurance.ClassOf(face.Deviation.Basis);
            step = step is { } s ? ShapeAssurance.Weaker(s, c) : c;
        }
        if (step is null)
            return (AssuranceClass.Unverified, AssuranceClass.Unverified, "states no figures");
        return (floor ?? AssuranceClass.Exact, step.Value, Reason ?? (Keeps ? "keeps its input's geometry" : "its figures' bases"));
    }
}

/// <summary>
/// What producers state about the shape the step running makes (decision 3430): each call goes to the innermost step open
/// on this flow (<see cref="WarningLog"/>), and is lost where none is (a kernel shape's operation has nowhere to carry it).
/// </summary>
internal static class Assured
{
    /// <summary>The step makes its shape by representation, exact up to rounding (a primitive, an extrusion).</summary>
    internal static void Exact(string reason) => WarningLog.State(s => s.State(AssuranceClass.Exact, reason));

    /// <summary>
    /// The step took in a kernel shape, which carries no class (a face selected from a part, an imported face): what it makes
    /// is no surer than Unverified (decision 3430, round 2). Counted as an input of <see cref="ShapeAssurance.Unstated"/>.
    /// </summary>
    internal static void Unclassed() => WarningLog.ReadAssurance(ShapeAssurance.Unstated);

    /// <summary>As <see cref="Unclassed()"/>, of the kernel shapes given, which the general checks compare the result with.</summary>
    internal static void Unclassed(IEnumerable<Shape> given)
    {
        Unclassed();
        foreach (var shape in given)
            WarningLog.ReadKernelShape(shape);
    }

    /// <summary>
    /// The inputs the step was given: each object's class is taken in as its shape is read; a kernel shape among them, or
    /// none known (<paramref name="given"/> null: the step was given kernel shapes), counts as <see cref="Unclassed()"/>.
    /// </summary>
    internal static void Inputs(IEnumerable<IShape?>? given)
    {
        if (given is null)
        {
            Unclassed();
            return;
        }
        foreach (var input in given)
            if (input is ModelShape model)
                model.TakeIn();
            else if (input is not null)
                Unclassed([input.AsShape()]);
    }

    /// <summary>The step keeps its input's geometry, moved rigidly or as it is: its object's assurance stands.</summary>
    internal static void Keeps() => WarningLog.State(s => s.StateKeeps());

    /// <summary>A figure of the step as a whole (a loft's), whose basis bounds the step's class.</summary>
    internal static void Figure(Figure figure) => WarningLog.State(s => s.StateFigure(figure));

    /// <summary>A face's figure.</summary>
    internal static void Face(FaceFigure figure) => WarningLog.State(s => s.Faces.Add(figure));

    /// <summary>A check the step passed.</summary>
    internal static void Check(DiagnosticCode code, CheckBasis basis) => WarningLog.State(s => s.Checks.Add(new AssuranceCheck(code.Value, basis)));

    /// <summary>A tolerance the step applied.</summary>
    internal static void Tolerance(AppliedTolerance tolerance) => WarningLog.State(s => s.Tolerances.Add(tolerance));

    /// <summary>
    /// A Boolean: Measured, its section edges' distances from their faces as the Boolean measured them (decision 3633),
    /// settled by <see cref="ModelShape.Verify"/>'s proof of every edge; its volume check a refutation.
    /// </summary>
    internal static void Boolean() => WarningLog.State(s =>
    {
        s.State(AssuranceClass.Measured, "a Boolean: its new edges' distances from their faces as the Boolean measured them; Verify proves them", settledByEdges: true);
        s.Checks.Add(new AssuranceCheck(Kerf.Booleans.BooleanDiagnostics.Failed.Value, CheckBasis.Refutation));
    });

    /// <summary>
    /// Faces whose edges are the curves given, but not exact by representation (<see cref="OutlineAssurance"/>, decision
    /// 84501): Unverified until <see cref="ModelShape.Verify"/> audits their edges, as an import is.
    /// </summary>
    internal static void FromCurves(string reason) => WarningLog.State(s => s.State(AssuranceClass.Unverified, reason, settledByEdges: true));

    /// <summary>A step that says why it can't state a class: Unverified, whatever Verify proves of its edges.</summary>
    internal static void Unsettled(string reason) => WarningLog.State(s => s.State(AssuranceClass.Unverified, reason));

    /// <summary>
    /// The curves a step was given as a list: where they are a selection from objects (<c>circle.Edges()</c>), each still one of
    /// theirs, those objects' classes; otherwise none, as kernel shapes carry none (<see cref="Unclassed()"/>).
    /// </summary>
    internal static void Selected<T>(IEnumerable<T> given) where T : struct, IShape
    {
        if (ShapeAssurance.SourcesOf(given) is { } sources)
            foreach (var source in sources)
                WarningLog.ReadAssurance(source.Assurance);
        else
            Unclassed();
        foreach (var shape in given)
            WarningLog.ReadKernelShape(shape.AsShape());
    }

    /// <summary>An imported shape: Unverified until <see cref="ModelShape.Verify"/> audits its edges (the owner's ruling).</summary>
    internal static void Imported(string format) => WarningLog.State(s =>
    {
        s.State(AssuranceClass.Unverified, $"imported from {format}: its tolerances are the file's, unverified until Verify", settledByEdges: true);
        s.FromFile = true;
    });

    /// <summary>
    /// A patch: its face's boundary against the loop given (<see cref="PatchReport.Deviation"/>, measured densely, decision
    /// 3573), the tolerance applied, and the checks it passed (off its boundary; curvature where asked).
    /// </summary>
    internal static void Patch(Face face, PatchReport report, PatchBuilder.Request request)
    {
        // Its loop's objects' classes, and kernel shapes' none; faces it was asked tangent or curved to are kernel faces,
        // with no class either (decision 3430, round 2)
        Inputs(request.Given);
        if (!request.Options.TangentTo.IsDefaultOrEmpty || !request.Options.CurvatureTo.IsDefaultOrEmpty)
            Unclassed();
        Face(new FaceFigure(face, report.Deviation, FigureReference.Boundary)
        {
            Pairs = [.. report.Edges.Select(e => (e.Boundary, e.PatchEdge))],
        });
        Tolerance(report.AppliedTolerance);
        Check(ModelingDiagnostics.PatchInexact, CheckBasisOf(report.Deviation));
        if (report.CurvatureError is { } curvature)
            Check(ModelingDiagnostics.PatchNotCurvatureContinuous, CheckBasisOf(curvature));
    }

    /// <summary>
    /// A network surface: its face against the curves given (<see cref="NetworkSurfaceReport.Deviation"/>, measured densely
    /// or at least, decision 3484), the tolerance applied, and the checks it passed (off a curve; folds, whose proof's
    /// rounding isn't audited yet, so Measured).
    /// </summary>
    internal static void Network(Face face, NetworkSurfaceReport report, NetworkBuilder.Request request)
    {
        var curves = request.Sections.AddRange(request.Rails);
        Inputs(request.Given);
        if (!request.Options.TangentTo.IsDefaultOrEmpty || !request.Options.CurvatureTo.IsDefaultOrEmpty)
            Unclassed();
        Face(new FaceFigure(face, report.Deviation, FigureReference.Curves) { Curves = curves });
        Tolerance(report.AppliedTolerance);
        Check(ModelingDiagnostics.NetworkInexact, CheckBasisOf(report.Deviation));
        Check(ModelingDiagnostics.NetworkFolds, CheckBasis.Measured);
    }

    /// <summary>
    /// A loft: no face figures (its report's are the loft's as a whole), its class the weakest basis of the report's
    /// figures (decision 3484), the tolerance applied, and its fold check (the proof's rounding not yet audited: Measured).
    /// </summary>
    internal static void Loft(LoftReport report, ModelLoftOptions options, IReadOnlyList<IShape>? sections)
    {
        // Its sections' classes (kernel sections carry none), its rails' and centerline's, and faces its ends were asked
        // tangent or curved to, kernel faces with no class (decision 3430, round 2)
        Inputs(sections);
        foreach (var rail in options.Rails.IsDefault ? [] : options.Rails)
            rail.Path.TakeIn();
        options.Centerline?.TakeIn();
        foreach (var end in new[] { options.Start, options.End })
            if (end is SectionCondition.Tangent or SectionCondition.Curvature)
                Unclassed();
        WarningLog.State(s => s.State(AssuranceClass.Exact, "a loft: its report's figures' bases"));
        foreach (var figure in LoftFigures(report))
            Figure(figure);
        Tolerance(report.AppliedTolerance);
        Check(Kerf.Construction.ConstructionDiagnostics.LoftFolds, CheckBasis.Measured);
    }

    /// <summary>
    /// A fillet whose rounds the kernel measured (<c>fillet.round-measured</c>, lane VRF): each round's faces against the surface their
    /// ball sweeps, its new edges' distances from their faces as a Boolean's. A corner's filling that isn't a sphere, a cylinder or
    /// another exact surface isn't measured, so with one the step reads Unverified. States nothing where nothing was measured.
    /// </summary>
    internal static void Rounds(Shape given, ShapeWithHistory<Shape> made, ImmutableArray<Diagnostic> diagnostics)
    {
        var measured = diagnostics.Where(d => d.Code == Kerf.Fillets.FilletDiagnostics.RoundMeasured).ToList();
        if (measured.Count == 0)
            return;
        double extent = ToleranceSizes.Of(made.Shape).Extent;
        var rounds = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var round in measured)
            if (round.TryGetValue("deviation", out double deviation))
                foreach (var face in round.Shapes)
                    if (rounds.Add(face))
                        Face(new FaceFigure((Face)face, Kerf.Figure.Measured(deviation, extent),
                                            round.TryGetValue("curvature-deviation", out _) ? FigureReference.Section : FigureReference.RollingBall));
        var fitted = given.Edges().Select(e => (Shape)e).Concat(given.Vertices().Select(v => (Shape)v)).SelectMany(s => made.History.Generated(s))
                          .FirstOrDefault(f => f.IsFace() && !rounds.Contains(f)
                                               && !(((Face)f).ToSurface().TryGetValue(out var surface) && surface.Kind is SurfaceKind.Plane or SurfaceKind.Cylinder
                                                   or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus));
        WarningLog.State(s => s.State(fitted.IsDefault ? AssuranceClass.Measured : AssuranceClass.Unverified,
                                      fitted.IsDefault ? measured[0].TryGetValue("curvature-deviation", out _)
                                                           ? "a curvature-continuous fillet: its rounds against their section swept along the edge, its new edges' distances from their faces as built; Verify proves them"
                                                       : "a fillet: its rounds against the surface their ball sweeps, its new edges' distances from their faces as built; Verify proves them"
                                                       : "a fillet: a round or a corner's filling that wasn't measured against its ball", settledByEdges: fitted.IsDefault));
        Check(Kerf.Fillets.FilletDiagnostics.OffRound, CheckBasis.Measured);
    }

    // Every figure a loft's report states, its parts' included
    private static IEnumerable<Figure> LoftFigures(LoftReport report)
    {
        yield return report.PairingDeviation;
        yield return report.Overshoot.Largest;
        foreach (var end in new[] { report.Start, report.End })
        {
            if (end is null)
                continue;
            foreach (var figure in new[] { end.CurvatureFromRequested, end.CurvatureAlongSection, end.CurvatureFromRequestedBound, end.SectionMoved })
                if (figure is { } f)
                    yield return f;
        }
        foreach (var rail in report.Rails)
        {
            yield return rail.Deviation;
            yield return rail.Strain;
            yield return rail.ParameterSpread;
            yield return rail.CurvatureJump;
        }
        if (report.Centerline is { } centerline)
            yield return centerline.Deviation;
    }

    private static CheckBasis CheckBasisOf(Figure figure) => figure.Basis switch
    {
        FigureBasis.Exact or FigureBasis.Proved => CheckBasis.Proved,
        FigureBasis.Measured => CheckBasis.Measured,
        _ => CheckBasis.Sampled,
    };

    /// <summary>A step whose proof ran out of its work budget and which keeps its result, downgraded: the class falls and the warning says so.</summary>
    internal static void Downgraded(AssuranceClass to, string reason) => WarningLog.State(s => s.State(to, reason));
}

/// <summary>
/// The assurance a result must reach, in force on a flow until disposed (decision 3430): a result of an operation whose
/// class (<see cref="ShapeAssurance.Class"/>) is weaker than <see cref="Require"/> is refused
/// (<see cref="ModelingDiagnostics.AssuranceBelowRequired"/>) rather than returned.
/// </summary>
/// <remarks>
/// <para>
/// Per call: open it round the one call (<c>using (AssuranceOptions.Use(new() { Require = AssuranceClass.Measured }))</c>).
/// It applies to the outermost operation running when the scope is in force (a result-returning operation fails, a
/// shorthand or operator throws), not to the objects that operation makes along the way. <b>A bare constructor isn't
/// judged</b> (<c>new Patch(…)</c>): its object isn't complete when its step ends; use its <c>Make</c> form
/// (<c>Patch.Make(…)</c>), which is. A result holding kernel shapes (a list of wires, a record of edges) carries no class
/// and is judged Unverified.
/// </para>
/// <para>
/// The scope works as <see cref="Cancellation.Use"/> and <see cref="ModelingTolerances.Use"/>: in force on the flow that
/// opened it and the tasks started from it, until disposed. Immutable, and safe to share between threads.
/// </para>
/// </remarks>
public sealed record AssuranceOptions
{
    private static readonly AsyncLocal<Ambient?> Innermost = new();

    /// <summary>No requirement: every result is returned with its class stated.</summary>
    public static AssuranceOptions Default { get; } = new();

    /// <summary>The options in force here: those of the innermost <see cref="Use"/> scope open, or <see cref="Default"/>.</summary>
    public static AssuranceOptions Current => Ambient.Live(Innermost.Value)?.Value ?? Default;

    /// <summary>
    /// The weakest class a result may have, or null (the default) for any: a result weaker than it is refused with
    /// <see cref="ModelingDiagnostics.AssuranceBelowRequired"/> (values <c>class</c> and <c>required</c>, the classes' numbers).
    /// </summary>
    public AssuranceClass? Require
    {
        get;
        init => field = value is null || Enum.IsDefined(value.Value) ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "Not an assurance class.");
    }

    /// <summary>Makes <paramref name="options"/> the ones in force until the result is disposed.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="options"/> is null.</exception>
    public static Scope Use(AssuranceOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(options);
        var scope = new Ambient(options, Ambient.Live(Innermost.Value));
        Innermost.Value = scope;
        return new Scope(scope);
    }

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope, and the options in force outside it are again.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly Ambient? _scope;

        internal Scope(Ambient scope) => _scope = scope;

        /// <summary>Ends the scope, wherever it is disposed: on the flow that opened it, and in the tasks started from it.</summary>
        public void Dispose() => _scope?.End(Innermost);
    }

    // A scope of Use: its options, and the scope it was opened in (as ModelingTolerances')
    internal sealed class Ambient(AssuranceOptions value, Ambient? parent)
    {
        private volatile bool _ended;

        public AssuranceOptions Value { get; } = value;

        public Ambient? Parent { get; } = parent;

        public static Ambient? Live(Ambient? scope)
        {
            while (scope is not null && scope._ended)
                scope = scope.Parent;
            return scope;
        }

        public void End(AsyncLocal<Ambient?> innermost)
        {
            _ended = true;
            if (ReferenceEquals(innermost.Value, this))
                innermost.Value = Live(Parent);
        }
    }

    /// <summary>
    /// The refusal of <paramref name="made"/> where the options in force require more than its class, or null: asked only
    /// of the outermost step.
    /// </summary>
    internal static Diagnostic? Refusal(object? made)
    {
        if (Current.Require is not { } required)
            return null;
        if (ClassOfValue(made, 0) is not { } found || found.Class <= required)
            return null;
        return Diagnostic.Error(ModelingDiagnostics.AssuranceBelowRequired,
                string.Create(CultureInfo.InvariantCulture, $"The result is {found.Class} ({found.Reason}), weaker than the {required} required."))
            .WithValue("class", (int)found.Class).WithValue("required", (int)required);
    }

    // The weakest class among the shapes a value holds, or null where it holds none (a measure, a point): an object its own;
    // a kernel shape none, so Unverified (round 3); a list, a dictionary, a tuple, a key and value, or a record's
    // properties (Kerf's own types), the weakest of their items'. Past the depth it can walk, or where a getter throws, a
    // value is judged Unverified, never passed over (round 4)
    private const int MaxDepth = 8;

    private static (AssuranceClass Class, string Reason)? ClassOfValue(object? value, int depth)
    {
        switch (value)
        {
            case null:
                return null;
            case ModelShape model:
                return (model.Assurance.Class, model.Assurance.Reason);
            case LoftedPart lofted:
                return ClassOfValue(lofted.Part, depth);
            case IReported reported:
                return ClassOfValue(reported.Made, depth);
            case IShape:
                return (AssuranceClass.Unverified, "a kernel shape, which carries no class");
            case string:
                return null;
        }
        var type = value.GetType();
        if (type.IsPrimitive || type.IsEnum || value is decimal or DateTime or TimeSpan or Guid)
            return null;
        if (depth > MaxDepth)
            return (AssuranceClass.Unverified, "a value nested deeper than the requirement's check reads");
        (AssuranceClass Class, string Reason)? weakest = null;
        void Fold((AssuranceClass Class, string Reason)? found)
        {
            if (found is { } f && (weakest is null || f.Class > weakest.Value.Class))
                weakest = f;
        }
        try
        {
            if (value is System.Runtime.CompilerServices.ITuple tuple)
            {
                for (int i = 0; i < tuple.Length; i++)
                    Fold(ClassOfValue(tuple[i], depth + 1));
                return weakest;
            }
            if (type.IsGenericType && type.GetGenericTypeDefinition() == typeof(KeyValuePair<,>))
            {
                foreach (var property in RecordProperties(type))
                    Fold(ClassOfValue(property.GetValue(value), depth + 1));
                return weakest;
            }
            if (value is System.Collections.IEnumerable items)
            {
                foreach (var item in items)
                    Fold(ClassOfValue(item, depth + 1));
                return weakest;
            }
            // A value type that isn't a shape, a tuple or a pair (a point, a vector, a measure) holds no shape; a record is read
            // once however often it is reached
            if (type.IsValueType || type.Namespace?.StartsWith("Kerf", StringComparison.Ordinal) != true)
                return null;
            foreach (var property in RecordProperties(type))
                Fold(ClassOfValue(property.GetValue(value), depth + 1));
            return weakest;
        }
        catch (Exception e) when (e is not OperationCanceledException)
        {
            return (AssuranceClass.Unverified, "a value whose parts couldn't be read");
        }
    }

    [System.Diagnostics.CodeAnalysis.UnconditionalSuppressMessage("Trimming", "IL2070", Justification = "Kerf's own result records, read only when a class is required.")]
    private static IEnumerable<System.Reflection.PropertyInfo> RecordProperties(Type type) =>
        type.GetProperties(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public)
            .Where(p => p.GetIndexParameters().Length == 0 && p.CanRead);
}
