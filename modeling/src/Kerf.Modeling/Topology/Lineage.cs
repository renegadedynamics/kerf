using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// One step of a model's history: an operation that made an object (a primitive, an extrusion, a join, a fillet). Only its
/// identity counts; the name is for messages. It holds no shape, so a credit naming it can't keep a chain alive.
/// </summary>
internal sealed class HistoryStep(string name)
{
    /// <summary>What kind of operation it was: "Box", "Extrude", "Join", "Fillet".</summary>
    public string Name { get; } = name;

    /// <inheritdoc/>
    public override string ToString() => Name;
}

/// <summary>
/// What one sub-shape of a result came from, worked out when its operation ran (Swarf's request 27; the owner's rulings
/// on 27(b), 24 November 2026).
/// </summary>
/// <remarks>
/// A sub-shape is credited to the step that made it, not to a Boolean that combined it: a face modified or kept by a later
/// step stays its maker's, a face a step made from nothing or generated from a sub-shape of another kind is that step's
/// (the faces it was generated from are its <see cref="GeneratedFrom"/>), and a face merged from the faces of two steps
/// has both as <see cref="Makers"/>. A copy is the copying step's, remembering what it copies (<see cref="CopyOf"/>).
/// </remarks>
internal sealed class Credit
{
    private static readonly ImmutableArray<HistoryStep> None = [];

    private Credit(ImmutableArray<HistoryStep> makers, ImmutableArray<HistoryStep> generatedFrom, ImmutableArray<HistoryStep> copyOf,
                   ImmutableArray<HistoryStep> unknownAt, ImmutableArray<Shape> origins)
    {
        Makers = makers;
        GeneratedFrom = generatedFrom;
        CopyOf = copyOf;
        UnknownAt = unknownAt;
        Origins = origins;
    }

    /// <summary>The steps whose sub-shape this is: one, or several where it was merged from sub-shapes of each.</summary>
    public ImmutableArray<HistoryStep> Makers { get; }

    /// <summary>The steps that made the sub-shapes of another kind its maker made it from (a fillet's face, from an edge).</summary>
    public ImmutableArray<HistoryStep> GeneratedFrom { get; }

    /// <summary>The steps whose sub-shapes this copies (a mirror's, a pattern's).</summary>
    public ImmutableArray<HistoryStep> CopyOf { get; }

    /// <summary>
    /// Where some or all of it came from a shape with no record: the steps that took such a shape in. What it came from
    /// before them is unknown.
    /// </summary>
    public ImmutableArray<HistoryStep> UnknownAt { get; }

    /// <summary>
    /// The sub-shapes of its maker's result it came from, where its maker recorded them (request 22): itself, as the maker
    /// placed its result, or those it was rebuilt from by the steps after.
    /// </summary>
    public ImmutableArray<Shape> Origins { get; }

    /// <summary>Whether nothing of it is unknown.</summary>
    public bool IsKnown => UnknownAt.IsEmpty;

    /// <summary>A sub-shape a step made itself, from nothing or from what it consumed.</summary>
    public static Credit Own(HistoryStep step, Shape origin) => new([step], None, None, None, [origin]);

    /// <summary>A sub-shape a step generated from sub-shapes of another kind, made by <paramref name="from"/>.</summary>
    public static Credit Generated(HistoryStep step, Shape origin, ImmutableArray<HistoryStep> from) =>
        from.IsEmpty ? Own(step, origin) : new([step], from, None, None, [origin]);

    /// <summary>A sub-shape whose source is unknown: it came from a shape with no record, which <paramref name="at"/> took in.</summary>
    public static Credit Unknown(HistoryStep at) => new(None, None, None, [at], []);

    /// <summary>A copy, by <paramref name="step"/>, of a sub-shape credited as <paramref name="original"/>.</summary>
    public static Credit Copy(HistoryStep step, Shape origin, Credit original) =>
        new([step], None, Union(original.Makers, original.CopyOf), original.UnknownAt, [origin]);

    /// <summary>A sub-shape merged from several, or carried from several at once.</summary>
    public static Credit Merged(IReadOnlyList<Credit> credits)
    {
        if (credits.Count == 1)
            return credits[0];
        ImmutableArray<HistoryStep> makers = None, generated = None, copies = None, unknown = None;
        var origins = ImmutableArray.CreateBuilder<Shape>();
        foreach (var credit in credits)
        {
            makers = Union(makers, credit.Makers);
            generated = Union(generated, credit.GeneratedFrom);
            copies = Union(copies, credit.CopyOf);
            unknown = Union(unknown, credit.UnknownAt);
            foreach (var origin in credit.Origins)
                if (!origins.Any(o => o.IsSame(origin)))
                    origins.Add(origin);
        }
        return new(makers, generated, copies, unknown, origins.ToImmutable());
    }

    // The steps of both, each once, in order of first appearance (so the result doesn't depend on a hash's order)
    internal static ImmutableArray<HistoryStep> Union(ImmutableArray<HistoryStep> a, ImmutableArray<HistoryStep> b)
    {
        if (b.IsEmpty)
            return a;
        if (a.IsEmpty)
            return b;
        var builder = a.ToBuilder();
        foreach (var step in b)
            if (!builder.Contains(step))
                builder.Add(step);
        return builder.Count == a.Length ? a : builder.ToImmutable();
    }
}

/// <summary>How an operation's inputs are credited in its result.</summary>
internal enum CreditRule
{
    /// <summary>What it kept or rebuilt of its inputs stays their makers' (a join, an intersection, a fillet, a draft).</summary>
    Carry,

    /// <summary>
    /// As <see cref="Carry"/> for what was there before, but what it brought in is its own: a cut's tool leaves the
    /// pocket's walls and floor, which the cut made.
    /// </summary>
    ConsumeBrought,

    /// <summary>Everything is its own: an extrusion, revolution, loft, sweep or thickening of what it was given.</summary>
    ConsumeAll,

    /// <summary>Everything is its own, a copy of what it was given (a mirror made as a new object).</summary>
    CopyAll,
}

/// <summary>
/// Who made each sub-shape of an object: the credits of its operation's result, worked out from its inputs' as the
/// operation ran, so that a later object answers what an earlier step made without the records in between (Swarf's
/// request 27(a)). Immutable, so shared by an object's copies and safe between threads.
/// </summary>
/// <remarks>
/// <para>
/// Worked out at once, not when asked: a lineage that waited would have to keep its inputs' lineages, and so the whole
/// chain of shapes before it, alive (decision 1846). It names steps, which hold no shapes, and the sub-shapes of its own
/// result; its credits name the sub-shapes their makers made (<see cref="Credit.Origins"/>), which may outlive them.
/// </para>
/// <para>
/// Keys are the sub-shapes where the object was when its operation recorded it: a moved copy shares the lineage and maps
/// its sub-shapes back, as <see cref="ModelShape.History"/>'s readers do.
/// </para>
/// </remarks>
internal sealed class Lineage
{
    private readonly bool _uniform;          // every sub-shape made by Step (a primitive, an extrusion)
    private readonly Lineage? _copied;       // every sub-shape a copy, by Step, of the same sub-shape of another lineage
    private readonly Dictionary<Shape, Credit>? _credits;
    private readonly Credit? _unknown;       // what isn't in the table, when it is unknown (a step that recorded nothing)

    private Lineage(HistoryStep step, ImmutableHashSet<HistoryStep> ancestors, bool uniform, Lineage? copied,
                    Dictionary<Shape, Credit>? credits, Credit? unknown, ImmutableArray<HistoryStep> gaps)
    {
        Step = step;
        Ancestors = ancestors.Add(step);
        _uniform = uniform;
        _copied = copied;
        _credits = credits;
        _unknown = unknown;
        Gaps = gaps;
    }

    /// <summary>The step that made the object.</summary>
    public HistoryStep Step { get; }

    /// <summary>The steps it was made through, itself among them: its inputs', theirs, and so on.</summary>
    public ImmutableHashSet<HistoryStep> Ancestors { get; }

    /// <summary>The steps that took in a shape with no record, so what came before them is unknown.</summary>
    public ImmutableArray<HistoryStep> Gaps { get; }

    /// <summary>The lineage of an object made from nothing, or wholly from what its operation consumed.</summary>
    public static Lineage Uniform(HistoryStep step, ImmutableHashSet<HistoryStep>? ancestors = null) =>
        new(step, ancestors ?? [], uniform: true, null, null, null, []);

    /// <summary>The lineage of an object whose operation recorded nothing: all of it is unknown, from that step.</summary>
    public static Lineage AllUnknown(HistoryStep step, ImmutableHashSet<HistoryStep> ancestors) =>
        new(step, ancestors, uniform: false, null, null, Credit.Unknown(step), [step]);

    /// <summary>A copy, by <paramref name="step"/>, of the object <paramref name="source"/> is the lineage of (a pattern's).</summary>
    public static Lineage CopyOf(HistoryStep step, Lineage source) =>
        new(step, source.Ancestors, uniform: false, source, null, null, source.Gaps);

    /// <summary>The credit of a sub-shape of the object, given where its operation recorded it.</summary>
    public Credit CreditOf(Shape key)
    {
        if (_uniform)
            return Credit.Own(Step, key);
        if (_copied is { } source)
            return Credit.Copy(Step, key, source.CreditOf(key));
        if (_credits is not null && _credits.TryGetValue(key, out var credit))
            return credit;
        // A sub-shape the table doesn't hold is one its operation didn't make or carry: unknown
        return _unknown ?? Credit.Unknown(Step);
    }

    /// <summary>
    /// The lineage of an operation's result, from its record and the credits of what it was given. Each sub-shape of the
    /// result kept or rebuilt from the inputs carries their credits (merged where it came from several), unless the rule
    /// makes it the step's own; one generated from them is the step's, generated from their makers; anything else is new,
    /// the step's own. An input sub-shape with no credit is unknown from this step on.
    /// </summary>
    /// <param name="step">The step that made the result.</param>
    /// <param name="ancestors">The steps its inputs were made through.</param>
    /// <param name="record">The operation's record, naming its inputs and what became of their sub-shapes.</param>
    /// <param name="result">The result, as the object holds it.</param>
    /// <param name="creditOf">The credit of an input's sub-shape, or null where its input has no lineage.</param>
    /// <param name="rule">How the inputs are credited.</param>
    /// <param name="gaps">The steps before this one that took in a shape with no record.</param>
    public static Lineage Of(HistoryStep step, ImmutableHashSet<HistoryStep> ancestors, ModelHistory record, Shape result,
                             Func<Shape, Credit?> creditOf, CreditRule rule, ImmutableArray<HistoryStep> gaps)
    {
        if (rule == CreditRule.ConsumeAll)
            return Uniform(step, ancestors);
        var brought = rule == CreditRule.ConsumeBrought ? new HashSet<Shape>(ModelHistory.TrackedSubshapes(record.Brought), ShapeComparer.Same) : null;
        var present = new HashSet<Shape>(ShapeComparer.Same);
        var resultSubs = ModelHistory.TrackedSubshapes([result]);
        foreach (var sub in resultSubs)
            present.Add(sub);

        // What each result sub-shape was kept or rebuilt from, and what it was generated from. A null credit stands for the
        // step's own (a consumed input)
        var carried = new Dictionary<Shape, List<Credit?>>(ShapeComparer.Same);
        var generated = new Dictionary<Shape, List<Credit?>>(ShapeComparer.Same);
        bool tookUnknown = false;
        var unknownHere = Credit.Unknown(step);
        foreach (var sub in ModelHistory.TrackedSubshapes(record.Before.Concat(record.Brought)))
        {
            Credit? credit = null;
            if (brought is null || !brought.Contains(sub))
            {
                credit = creditOf(sub);
                if (credit is null)
                {
                    credit = unknownHere;
                    tookUnknown = true;
                }
            }
            if (present.Contains(sub))
                Add(carried, sub, credit);
            foreach (var image in record.Modified(sub))
                if (present.Contains(image))
                    Add(carried, image, credit);
            foreach (var made in record.Generated(sub))
                if (present.Contains(made))
                    Add(generated, made, credit);
        }

        var credits = new Dictionary<Shape, Credit>(resultSubs.Length, ShapeComparer.Same);
        var copies = rule == CreditRule.CopyAll ? new Dictionary<Credit, Credit>(ReferenceEqualityComparer.Instance) : null;
        foreach (var sub in resultSubs)
        {
            Credit credit;
            if (carried.TryGetValue(sub, out var from))
            {
                if (from.Any(c => c is null))
                    // Partly what the step consumed: its own, with whatever else it was merged from
                    credit = Credit.Merged([Credit.Own(step, sub), .. from.OfType<Credit>()]);
                else
                    credit = Credit.Merged([.. from.OfType<Credit>()]);
                if (copies is not null)
                    credit = Credit.Copy(step, sub, credit);
            }
            else if (generated.TryGetValue(sub, out var sources))
            {
                var makers = ImmutableArray<HistoryStep>.Empty;
                foreach (var source in sources.OfType<Credit>())
                    makers = Credit.Union(makers, source.Makers);
                credit = Credit.Generated(step, sub, makers);
            }
            else
                credit = Credit.Own(step, sub);
            credits[sub] = credit;
        }
        return new Lineage(step, ancestors, uniform: false, null, credits, null, tookUnknown ? [.. gaps, step] : gaps);

        static void Add(Dictionary<Shape, List<Credit?>> into, Shape key, Credit? credit)
        {
            if (!into.TryGetValue(key, out var list))
                into[key] = list = [];
            if (!list.Contains(credit))
                list.Add(credit);
        }
    }

    /// <summary>
    /// This lineage carried through a later part of the same step (a clean, a transformation of the geometry): the same
    /// step and ancestors, its credits moved onto what <paramref name="record"/> made of <paramref name="before"/>.
    /// </summary>
    /// <param name="record">What the later part did to <paramref name="before"/>.</param>
    /// <param name="before">The object's shape before it, as the object held it.</param>
    /// <param name="back">Maps a sub-shape of <paramref name="before"/> to where this lineage recorded it.</param>
    /// <param name="result">The shape after it.</param>
    public Lineage Through(ModelHistory record, Shape before, Func<Shape, Shape> back, Shape result)
    {
        var keyed = new ModelHistory([before]).Merge(record);
        var through = Of(Step, Ancestors.Remove(Step), keyed, result, s => CreditOf(back(s)), CreditRule.Carry, Gaps);
        // A sub-shape the later part made is the step's own, as Of says; nothing unknown is added
        return through;
    }
}
