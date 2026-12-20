using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// Which term of a <see cref="ToleranceRule"/> set a tolerance: the caller's own, the rule's floor, the numeric floor, or
/// the part or feature term (guide, "Tolerances").
/// </summary>
public enum ToleranceTerm
{
    /// <summary>The caller gave it (an option's <c>Tolerance</c>, or a parameter): used as given, no rule applied.</summary>
    Given,

    /// <summary>The rule's <see cref="ToleranceRule.Floor"/>: the feature and part terms were smaller.</summary>
    Floor,

    /// <summary>
    /// The numeric floor, <see cref="ToleranceRule.NumericFactor"/> (50 ε) times the largest coordinate of the inputs: far
    /// from the origin, doubles resolve no finer.
    /// </summary>
    NumericFloor,

    /// <summary>
    /// The inputs' own tolerances, larger than the rule's or the one given, which the operation can't hold closer (a quadric
    /// patch's loop edges): the value is theirs.
    /// </summary>
    Inputs,

    /// <summary><see cref="ToleranceRule.PartFactor"/> times the size of the part the feature is on (its box's diagonal).</summary>
    Part,

    /// <summary><see cref="ToleranceRule.FeatureFactor"/> times the feature's own size (a fillet's radius, a sweep's reach).</summary>
    Feature,
}

/// <summary>
/// A tolerance an operation applied, in mm, and which term of its rule set it (<see cref="ToleranceTerm.Given"/> where the
/// caller gave it). Reports state it as <c>AppliedTolerance</c>; an operation with no report states a default it applied in
/// the info <see cref="ModelingDiagnostics.ToleranceApplied"/> (guide, "Tolerances").
/// </summary>
/// <param name="Value">The tolerance, mm.</param>
/// <param name="Term">The term that set it.</param>
public readonly record struct AppliedTolerance(double Value, ToleranceTerm Term)
{
    /// <summary>The value with its term, as "1e-05 mm (part term)".</summary>
    public override string ToString() => string.Create(CultureInfo.InvariantCulture, $"{Value:G3} mm ({Words(Term)})");

    /// <summary>
    /// The tolerance a diagnostic states, by its values <c>tolerance</c> and <c>term</c>
    /// (<see cref="ModelingDiagnostics.ToleranceApplied"/>, <see cref="ModelingDiagnostics.ToleranceLarge"/>), or null where
    /// it states none.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="diagnostic"/> is null.</exception>
    public static AppliedTolerance? From(Diagnostic diagnostic)
    {
        LayerArgumentNullException.ThrowIfNull(diagnostic);
        return diagnostic.TryGetValue("tolerance", out double value) && diagnostic.TryGetValue("term", out double term)
            && Enum.IsDefined((ToleranceTerm)(int)term) ? new AppliedTolerance(value, (ToleranceTerm)(int)term) : null;
    }

    internal static AppliedTolerance Given(double value) => new(value, ToleranceTerm.Given);

    internal static string Words(ToleranceTerm term) => term switch
    {
        ToleranceTerm.Given => "given",
        ToleranceTerm.Floor => "the floor",
        ToleranceTerm.NumericFloor => "the numeric floor",
        ToleranceTerm.Inputs => "the inputs' own",
        ToleranceTerm.Part => "the part term",
        ToleranceTerm.Feature => "the feature term",
        _ => throw new System.Diagnostics.UnreachableException(),
    };
}

/// <summary>
/// The rule for one type of operation's default tolerance (the owner's size rule, decision 97801):
/// <c>max(Floor, NumericFactor × extent, min(PartFactor × part size, FeatureFactor × feature size))</c>, where the feature
/// is what the operation makes (a fillet's radius, a sweep's reach, a patch's loop) and the part what it is made on (the
/// solid filleted: its box's diagonal), and the extent the largest coordinate of the inputs. No ceiling: a large part gets a
/// large tolerance, with the warning <see cref="ModelingDiagnostics.ToleranceLarge"/> past
/// <see cref="ModelingTolerances.WarningThreshold"/>. An operation with no part apart from its feature (a patch, a curve,
/// sewing) has no part term.
/// </summary>
public sealed record ToleranceRule
{
    /// <summary>50 ε (1.1e-14): the numeric floor's share of the largest coordinate (decision 97801).</summary>
    public const double NumericFactor = 50 * 2.220446049250313e-16;

    /// <summary>A rule of these factors and floor.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A factor or the floor isn't positive and finite.</exception>
    public ToleranceRule(double featureFactor, double partFactor, double floor)
    {
        FeatureFactor = featureFactor;
        PartFactor = partFactor;
        Floor = floor;
    }

    /// <summary>The share of the feature's size (1e-5 for fits).</summary>
    /// <exception cref="ArgumentOutOfRangeException">Not positive and finite.</exception>
    public double FeatureFactor { get; init => field = Positive(value, nameof(FeatureFactor)); }

    /// <summary>The share of the part's size (1e-7, a hundredth of the feature's, for fits).</summary>
    /// <exception cref="ArgumentOutOfRangeException">Not positive and finite.</exception>
    public double PartFactor { get; init => field = Positive(value, nameof(PartFactor)); }

    /// <summary>The least tolerance the rule gives, mm.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Not positive and finite.</exception>
    public double Floor { get; init => field = Positive(value, nameof(Floor)); }

    /// <summary>
    /// The tolerance for a feature of <paramref name="featureSize"/> on a part of <paramref name="partSize"/> (both mm;
    /// infinite where there is no part apart from the feature), the inputs reaching <paramref name="extent"/> from the
    /// origin, with the term that set it. A size that isn't positive and finite (an empty or unbounded input) leaves its term
    /// out.
    /// </summary>
    public AppliedTolerance Apply(double featureSize, double partSize = double.PositiveInfinity, double extent = 0)
    {
        double feature = featureSize > 0 && double.IsFinite(featureSize) ? FeatureFactor * featureSize : double.PositiveInfinity;
        double part = partSize > 0 && double.IsFinite(partSize) ? PartFactor * partSize : double.PositiveInfinity;
        var applied = part < feature ? new AppliedTolerance(part, ToleranceTerm.Part) : new AppliedTolerance(feature, ToleranceTerm.Feature);
        double numeric = double.IsFinite(extent) ? NumericFactor * Math.Abs(extent) : 0;
        if (numeric > applied.Value || !double.IsFinite(applied.Value))
            applied = new AppliedTolerance(numeric, ToleranceTerm.NumericFloor);
        if (Floor >= applied.Value)
            applied = new AppliedTolerance(Floor, ToleranceTerm.Floor);
        return applied;
    }

    /// <summary>"feature 1e-05, part 1e-07, floor 1e-06".</summary>
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"feature {FeatureFactor:G3}, part {PartFactor:G3}, floor {Floor:G3}");

    private static double Positive(double value, string name) => value > 0 && double.IsFinite(value) ? value
        : throw new LayerArgumentOutOfRangeException(name, value, "A tolerance rule's factors and floor are positive and finite.");
}

/// <summary>
/// Kerf.Modeling's default tolerances, a <see cref="ToleranceRule"/> for each type of operation (decisions 97801 to 97806):
/// in force everywhere as <see cref="Default"/>, or, within <see cref="Use"/>, as given there. A tolerance given to a call
/// (an option's <c>Tolerance</c>) wins over the rule in force; the rule in force over <see cref="Default"/>. Booleans have
/// none: they are exact.
/// </summary>
/// <remarks>
/// <para>
/// The scope works as <see cref="Cancellation.Use"/>: in force on the flow that opened it, and in the tasks and parallel
/// loops started from it, until disposed; other callers never see it. Immutable, and safe to share between threads.
/// </para>
/// <para>
/// The scope is an input the call doesn't show. A host that caches results by an operation's arguments (Swarf's evaluator)
/// can't see it: pass explicit tolerances there instead.
/// </para>
/// </remarks>
/// <example><code>
/// // A model in metres: sew and fit looser by default, everywhere in this block
/// using (ModelingTolerances.Use(ModelingTolerances.Default with { Sewing = new ToleranceRule(1e-8, 1e-8, 1e-5) }))
///     solid = Operations.Enclose(faces).Value;
/// </code></example>
public sealed record ModelingTolerances
{
    // The innermost scope open on this flow; an ended one is passed over to its parent
    private static readonly AsyncLocal<Ambient?> Innermost = new();

    /// <summary>Kerf's defaults, the values below.</summary>
    public static ModelingTolerances Default { get; } = new();

    /// <summary>The tolerances in force here: those of the innermost <see cref="Use"/> scope open, or <see cref="Default"/>.</summary>
    public static ModelingTolerances Current => Ambient.Live(Innermost.Value)?.Value ?? Default;

    /// <summary>Makes <paramref name="tolerances"/> the ones in force until the result is disposed.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="tolerances"/> is null.</exception>
    public static Scope Use(ModelingTolerances tolerances)
    {
        LayerArgumentNullException.ThrowIfNull(tolerances);
        var scope = new Ambient(tolerances, Ambient.Live(Innermost.Value));
        Innermost.Value = scope;
        return new Scope(scope);
    }

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope, and the tolerances in force outside it are again.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly Ambient? _scope;

        internal Scope(Ambient scope) => _scope = scope;

        /// <summary>Ends the scope, wherever it is disposed: on the flow that opened it, and in the tasks started from it.</summary>
        public void Dispose() => _scope?.End(Innermost);
    }

    /// <summary>
    /// Acceptance: what sewing counts as the same edge (<c>Enclose</c>, <c>Sew</c>, <c>Openings</c>). Feature: the faces'
    /// box diagonal; no part. 1e-9, floor 1e-6 (decision 96003): faces up to 1 m across sew within 1e-6 mm.
    /// </summary>
    public ToleranceRule Sewing { get; init => field = NotNull(value); } = new(1e-9, 1e-9, 1e-6);

    /// <summary>
    /// The fillet's fit (<see cref="ModelFilletOptions.Tolerance"/>). Feature: the radius (the smallest given); part: the
    /// shape's box diagonal. 1e-5, 1e-7, floor 1e-7 (MEA Q4): a 100 mm part gets 1e-5 mm.
    /// </summary>
    public ToleranceRule Fillet { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-7);

    /// <summary>
    /// How near its edges a chamfer's guide is kept where the chamfer is built again along them
    /// (<see cref="Kerf.Fillets.ChamferOptions.Tolerance"/>; decision 97810): ChFi3d smooths a guide off its edge, and a
    /// chamfer whose contacts come out off their distance is built again along guides kept this near. Feature: the edges'
    /// box diagonal; part: the shape's. 1e-9, 1e-9, floor 1e-7 (the kernel's confusion, the 1e-7 it was kept to whatever
    /// the size): a chamfer on edges up to 100 mm across keeps it, a larger one's guide is held to 1e-9 of its size.
    /// </summary>
    public ToleranceRule Chamfer { get; init => field = NotNull(value); } = new(1e-9, 1e-9, 1e-7);

    /// <summary>
    /// The sweep's fit (<see cref="ModelSweepOptions.Tolerance"/>). Feature: the sections' reach from the path; part: the
    /// path's and sections' box diagonal. 1e-5, 1e-7, floor 1e-6.
    /// </summary>
    public ToleranceRule Sweep { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-6);

    /// <summary>
    /// A patch's fit (<see cref="PatchOptions.Tolerance"/>). Feature: the loop's box diagonal; no part. 1e-5, floor 1e-6; no
    /// ceiling (MEA Q1: any ceiling refuses large loops).
    /// </summary>
    public ToleranceRule Patch { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-6);

    /// <summary>A network surface's fit (<see cref="NetworkSurfaceOptions.Tolerance"/>). Feature: the network's box diagonal; no part. As <see cref="Patch"/>.</summary>
    public ToleranceRule Network { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-6);

    /// <summary>
    /// A projected or section curve's fit (<see cref="ProjectionOptions.Tolerance"/>, <see cref="SectionCurveOptions.Tolerance"/>).
    /// Feature: the curve's and faces' box diagonal; no part. 1e-5, floor 1e-6 (MEA Q6).
    /// </summary>
    public ToleranceRule Curve { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-6);

    /// <summary>
    /// Offsets, hollows and thickenings: the coincidence tolerance and the fit of the section edges they make. Feature: the
    /// thickness; part: the shape's box diagonal. 1e-5, 1e-7, floor 1e-6 (MEA Q7; OCCT's 1e-4 before).
    /// </summary>
    public ToleranceRule Offset { get; init => field = NotNull(value); } = new(1e-5, 1e-7, 1e-6);

    /// <summary>
    /// The loft's inner fits (its edges' curves, evened sections). Feature and part: the sections' box diagonal. 1e-9, floor
    /// 1e-7 (the kernel's confusion): a 100 mm loft keeps its 1e-7 edges, a larger one's grow with it (MEA Q9). The loft's
    /// pairing stays 1e-5 of each face's width, a check on the feature.
    /// </summary>
    public ToleranceRule Loft { get; init => field = NotNull(value); } = new(1e-9, 1e-9, 1e-7);

    /// <summary>
    /// Queries' default reach (selectors by value, <c>IsInside</c>, <c>Touch</c>, box predicates, <c>ConnectEdges</c>):
    /// acceptance, as <see cref="Sewing"/>. Feature: the size of what is queried (its box's diagonal, or the measure compared);
    /// no part. 1e-9, floor 1e-6 (<see cref="Constants.Tolerance"/>, as before for anything under 1 m).
    /// </summary>
    public ToleranceRule Query { get; init => field = NotNull(value); } = new(1e-9, 1e-9, 1e-6);

    /// <summary>
    /// The mesh exports' deflection (STL, 3MF, glTF) where none is given. Feature: the shape's box diagonal; no part. 1e-5,
    /// floor 0.01 mm (decision 2705): a 10 m model is meshed to 0.1 mm, not to 0.01.
    /// </summary>
    public ToleranceRule ExportDeflection { get; init => field = NotNull(value); } = new(1e-5, 1e-5, 0.01);

    /// <summary>
    /// The precision of <c>FindMaximumFilletRadius</c> and <c>FindMaximumChamferDistance</c> where none is given. Feature: the
    /// size found; no part. 1e-3, floor 1e-6 (0.1 mm absolute before).
    /// </summary>
    public ToleranceRule Search { get; init => field = NotNull(value); } = new(1e-3, 1e-3, 1e-6);

    /// <summary>
    /// A default tolerance larger than this, mm, is applied with the warning <see cref="ModelingDiagnostics.ToleranceLarge"/>
    /// (1e-3): no rule has a ceiling, so a large part's is large, and said so, unless the deviation the result states shows
    /// it held within this (decision 99101). A tolerance given is the caller's, and not warned of. Mesh deflections and search precisions aren't tolerances of the model, and aren't warned of.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Not positive.</exception>
    public double WarningThreshold
    {
        get;
        init => field = value > 0 && !double.IsNaN(value) ? value : throw new LayerArgumentOutOfRangeException(nameof(value), value, "The threshold is positive.");
    } = 1e-3;

    private static ToleranceRule NotNull(ToleranceRule value) => value ?? throw new LayerArgumentNullException(nameof(value));

    /// <summary>A scope of <see cref="Use"/>: its tolerances, and the scope it was opened in (as the kernel's ambient scopes).</summary>
    internal sealed class Ambient(ModelingTolerances value, Ambient? parent)
    {
        private volatile bool _ended;

        public ModelingTolerances Value { get; } = value;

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
}

/// <summary>The sizes a default tolerance is made from, and its stating: one box rule for every operation (decision 97802).</summary>
internal static class ToleranceSizes
{
    /// <summary>
    /// The diagonal of the shapes' box together and the largest coordinate it reaches: the kernel's box, not optimal (fast,
    /// and the same everywhere). (0, 0) where none has a finite box.
    /// </summary>
    internal static (double Diagonal, double Extent) Of(IEnumerable<Shape> shapes)
    {
        var box = BoundingBox.Empty;
        foreach (var shape in shapes)
            if (!shape.IsEmpty && Kerf.Measurement.MeasureOperations.Bounds(shape, false).TryGetValue(out var b) && !b.IsEmpty && !b.IsInfinite)
                box = box.Union(b);
        return Of(box);
    }

    /// <inheritdoc cref="Of(IEnumerable{Shape})"/>
    internal static (double Diagonal, double Extent) Of(params Shape[] shapes) => Of((IEnumerable<Shape>)shapes);

    /// <summary>The box's diagonal and the largest coordinate it reaches; (0, 0) for an empty or infinite box.</summary>
    internal static (double Diagonal, double Extent) Of(BoundingBox box)
    {
        if (box.IsEmpty || box.IsInfinite)
            return (0, 0);
        var (a, b) = (box.Minimum, box.Maximum);
        double extent = Math.Max(Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Max(Math.Abs(a.Z), Math.Abs(b.X))), Math.Max(Math.Abs(b.Y), Math.Abs(b.Z)));
        return (box.Size.Magnitude, extent);
    }

    /// <summary>
    /// <paramref name="given"/> as given, or else <paramref name="rule"/>'s tolerance stated: the warning
    /// <see cref="ModelingDiagnostics.ToleranceLarge"/> past the threshold, or else, where <paramref name="state"/>, the info
    /// <see cref="ModelingDiagnostics.ToleranceApplied"/> (an operation with no report to state it in). Raised for the step
    /// running; with none, an info goes to the trace alone and the warning is a failure.
    /// </summary>
    /// <remarks>
    /// Where <paramref name="judged"/>, nothing is said here: the operation states the deviation its result reached, and
    /// says the default with it once it has, by <see cref="Judging"/> (the owner's ruling of 21 Dec, decision 99101).
    /// </remarks>
    internal static AppliedTolerance Applied(double? given, ToleranceRule rule, string what, double featureSize, double partSize, double extent, bool state,
                                             string? note = null, bool judged = false)
    {
        if (given is double g)
            return AppliedTolerance.Given(g);
        var applied = rule.Apply(featureSize, partSize, extent);
        if (!judged)
            Say(applied, what, featureSize, partSize, state, note);
        return applied;
    }

    /// <summary>
    /// <paramref name="build"/>'s result, the default <paramref name="applied"/> (from <see cref="Applied"/>, judged) said by
    /// the deviation it reached (<paramref name="reached"/>): the warning <see cref="ModelingDiagnostics.ToleranceLarge"/>
    /// only where the default is past the threshold and the figure can't show the result held within it (<see cref="Large"/>;
    /// decision 99101). Where <paramref name="build"/> fails there is no figure, and a default past the threshold is
    /// warned of with the failure, as before.
    /// </summary>
    internal static T Judging<T>(AppliedTolerance applied, string what, double featureSize, double partSize, Func<T> build, Func<T, Figure> reached)
    {
        T made;
        try
        {
            made = build();
        }
        catch (ModelingException)
        {
            Say(applied, what, featureSize, partSize, state: false, reached: null);
            throw;
        }
        Say(applied, what, featureSize, partSize, state: false, reached: reached(made));
        return made;
    }

    /// <summary>
    /// Whether a default <paramref name="applied"/> is warned of, given the deviation the result <paramref name="reached"/>
    /// (null: none stated): never a tolerance given, nor one within the threshold; past it, only where the figure can't show
    /// the result held within the threshold (decision 99101). An exact, proved or densely measured figure
    /// (<see cref="FigureBasis.Measured"/> or surer) shows it, so it is warned of only past the threshold itself. An
    /// <see cref="FigureBasis.AtLeast"/> or <see cref="FigureBasis.Estimate"/> figure, or none, or an unmeasured one
    /// (infinite), can't: the truth may be larger, up to the tolerance accepted, so the default is warned of as before.
    /// </summary>
    internal static bool Large(AppliedTolerance applied, Figure? reached, double threshold)
    {
        if (applied.Term == ToleranceTerm.Given || !(applied.Value > threshold))
            return false;
        return reached is not { IsStated: true, Basis: <= FigureBasis.Measured } figure || !double.IsFinite(figure.Value) || figure.Value > threshold;
    }

    /// <summary>A query's default reach for something of <paramref name="size"/> reaching <paramref name="extent"/> from the origin: the query rule's (decision 97807).</summary>
    internal static double Query(double size, double extent = 0) => ModelingTolerances.Current.Query.Apply(size, double.PositiveInfinity, extent).Value;

    /// <summary>A query's default reach for <paramref name="shape"/> and a point asked of it: the query rule's for both together (decision 97807).</summary>
    internal static double Query(Shape shape, Point3D point)
    {
        var box = Kerf.Measurement.MeasureOperations.Bounds(shape, false).TryGetValue(out var b) ? b : BoundingBox.Empty;
        return Query(box.Including(point));
    }

    /// <summary>A query's default reach for what lies in <paramref name="box"/>: the query rule's for its diagonal and extent (decision 97807).</summary>
    internal static double Query(BoundingBox box)
    {
        var (size, extent) = Of(box);
        return Query(size, extent);
    }

    /// <summary>A query's default reach for <paramref name="shapes"/>: the query rule's for their box together (decision 97807).</summary>
    internal static double Query(params Shape[] shapes)
    {
        var (size, extent) = Of(shapes);
        return Query(size, extent);
    }

    /// <summary>
    /// The coincidence tolerance of an offset, hollow or thickening of <paramref name="thickness"/> on
    /// <paramref name="shapes"/>: <paramref name="given"/>, or the offset rule's (decision 97805), stated.
    /// </summary>
    internal static double OffsetTolerance(double? given, IEnumerable<Shape> shapes, double thickness, string what)
    {
        if (given is double g)
            return g;
        var (size, extent) = Of(shapes);
        return Applied(null, ModelingTolerances.Current.Offset, what, Math.Abs(thickness), size, extent, state: true, OffsetNote).Value;
    }

    // What an offset's tolerance is (decision 97811; the review of TOL, F3): asked of its fits and coincidence, not a bound
    // on what it reaches
    internal const string OffsetNote = " It is the tolerance asked of the offset's fits and coincidence, not a bound on the result: the section edges the offset makes may reach more (up to about 4.5e-5 on B-spline faces), stated as their own tolerances.";

    /// <summary>The warning past the threshold, or the info where <paramref name="state"/>, for a default applied (see <see cref="Applied"/>).</summary>
    /// <remarks>
    /// <paramref name="reached"/> is the deviation the result reached, where the operation states one (<see cref="Judging"/>):
    /// the warning then names it, and is raised only as <see cref="Large"/> says. Where it states none (fillets, offsets,
    /// sweeps, lofts, sewing, a spline approximation, a failure), every default past the threshold is warned of.
    /// </remarks>
    internal static void Say(AppliedTolerance applied, string what, double featureSize, double partSize, bool state, string? note = null, Figure? reached = null)
    {
        if (applied.Term == ToleranceTerm.Given)
            return;
        double threshold = ModelingTolerances.Current.WarningThreshold;
        if (applied.Value > threshold)
        {
            if (!Large(applied, reached, threshold))
                return;
            var warning = Stated(Diagnostic.Warning(ModelingDiagnostics.ToleranceLarge, string.Create(CultureInfo.InvariantCulture,
                $"The {what} was given no tolerance and applied {applied}, over the {threshold:G3} mm past which a default is warned of{Sizes(featureSize, partSize)}{Reached(reached)}: details under {applied.Value:G3} mm may be lost; give a tolerance to hold it closer.")), applied)
                .WithValue("threshold", threshold);
            if (reached is { IsStated: true } figure)
                warning = warning.WithValue("deviation", figure.Value);
            WarningLog.Raise(warning);
        }
        else if (state && WarningLog.IsCarried)
            WarningLog.Raise(Stated(Diagnostic.Info(ModelingDiagnostics.ToleranceApplied, string.Create(CultureInfo.InvariantCulture,
                $"The {what} was given no tolerance and applied {applied}{Sizes(featureSize, partSize)}.{note}")), applied));
    }

    /// <summary>The diagnostic with the values <c>tolerance</c> and <c>term</c> (the <see cref="ToleranceTerm"/>'s number).</summary>
    internal static Diagnostic Stated(Diagnostic diagnostic, AppliedTolerance applied) =>
        diagnostic.WithValue("tolerance", applied.Value).WithValue("term", (int)applied.Term);

    // What the warning says of the deviation reached: none stated, a figure past the threshold, or one that can't show the
    // result held closer (decision 99101)
    private static string Reached(Figure? reached)
    {
        if (reached is not { IsStated: true } figure)
            return "; it states no deviation reached that could show it held closer";
        if (!double.IsFinite(figure.Value))
            return "; the deviation it reached couldn't be measured";
        return figure.Basis <= FigureBasis.Measured
            ? string.Create(CultureInfo.InvariantCulture, $", and its result reached a deviation of {figure.Value:G3} mm ({figure.Basis}), past it too")
            : string.Create(CultureInfo.InvariantCulture, $"; its result's deviation is at least {figure.Value:G3} mm ({figure.Basis}), a coarser measure that can't show it held closer");
    }

    private static string Sizes(double feature, double part) =>
        string.Create(CultureInfo.InvariantCulture, $" (feature {feature:G4} mm{(double.IsFinite(part) && part > 0 && part != feature ? $", part {part:G4} mm" : "")})");
}
