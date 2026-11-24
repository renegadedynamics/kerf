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
                   ImmutableArray<HistoryStep> unknownAt, ImmutableArray<HistoryStep> unrecordedAt, ImmutableArray<HistoryStep> copyOfUnknownAt,
                   Shape origin, ImmutableArray<Shape> moreOrigins)
    {
        Makers = makers;
        GeneratedFrom = generatedFrom;
        CopyOf = copyOf;
        UnknownAt = unknownAt;
        UnrecordedAt = unrecordedAt;
        CopyOfUnknownAt = copyOfUnknownAt;
        _origin = origin;
        _moreOrigins = moreOrigins;
    }

    // One origin held as a field, the rest (a sub-shape merged from several) in an array: most credits have one, and an
    // array each would be most of a lineage's memory
    private readonly Shape _origin;
    private readonly ImmutableArray<Shape> _moreOrigins;

    /// <summary>The steps whose sub-shape this is: one, or several where it was merged from sub-shapes of each.</summary>
    public ImmutableArray<HistoryStep> Makers { get; }

    /// <summary>The steps that made the sub-shapes of another kind its maker made it from (a fillet's face, from an edge).</summary>
    public ImmutableArray<HistoryStep> GeneratedFrom { get; }

    /// <summary>The steps whose sub-shapes this copies (a mirror's, a pattern's).</summary>
    public ImmutableArray<HistoryStep> CopyOf { get; }

    /// <summary>
    /// Where some or all of it came from a shape with no record: the steps that took such a shape in. It came from before
    /// them, so isn't theirs, but what made it is unknown.
    /// </summary>
    public ImmutableArray<HistoryStep> UnknownAt { get; }

    /// <summary>
    /// The steps that recorded nothing of what became of what they were given, where some or all of it came through one:
    /// it might be that step's own, or anything's before it.
    /// </summary>
    public ImmutableArray<HistoryStep> UnrecordedAt { get; }

    /// <summary>For a copy of a sub-shape whose maker is unknown, the steps that took it in: what it copies is unknown.</summary>
    public ImmutableArray<HistoryStep> CopyOfUnknownAt { get; }

    /// <summary>
    /// The sub-shapes of its maker's result it came from, where its maker recorded them (request 22): itself, as the maker
    /// placed its result, or those it was rebuilt from by the steps after.
    /// </summary>
    public ImmutableArray<Shape> Origins => _origin.IsNull ? _moreOrigins : _moreOrigins.IsDefaultOrEmpty ? [_origin] : [_origin, .. _moreOrigins];

    /// <summary>Whether nothing of who made it is unknown.</summary>
    public bool IsKnown => UnknownAt.IsEmpty && UnrecordedAt.IsEmpty;

    /// <summary>A sub-shape a step made itself, from nothing or from what it consumed (<paramref name="step"/> is that step, alone).</summary>
    public static Credit Own(ImmutableArray<HistoryStep> step, Shape origin) => new(step, None, None, None, None, None, origin, []);

    /// <summary>A sub-shape a step generated from sub-shapes of another kind, made by <paramref name="from"/>.</summary>
    public static Credit Generated(ImmutableArray<HistoryStep> step, Shape origin, ImmutableArray<HistoryStep> from) =>
        from.IsEmpty ? Own(step, origin) : new(step, from, None, None, None, None, origin, []);

    /// <summary>A sub-shape that came from a shape with no record, which <paramref name="at"/> took in.</summary>
    public static Credit Unknown(HistoryStep at) => new(None, None, None, [at], None, None, default, []);

    /// <summary>A sub-shape of the result of <paramref name="at"/>, which recorded nothing of what it did.</summary>
    public static Credit Unrecorded(HistoryStep at) => new(None, None, None, None, [at], None, default, []);

    /// <summary>
    /// A copy, by <paramref name="step"/>, of a sub-shape credited as <paramref name="original"/>: wholly the copier's,
    /// whatever is known of the original, which only <see cref="CopyOf"/> answers for.
    /// </summary>
    public static Credit Copy(ImmutableArray<HistoryStep> step, Shape origin, Credit original) =>
        new(step, None, Union(original.Makers, original.CopyOf), None, None,
            Union(Union(original.UnknownAt, original.UnrecordedAt), original.CopyOfUnknownAt), origin, []);

    /// <summary>A sub-shape merged from several, or carried from several at once.</summary>
    public static Credit Merged(IReadOnlyList<Credit> credits)
    {
        if (credits.Count == 1)
            return credits[0];
        ImmutableArray<HistoryStep> makers = None, generated = None, copies = None, unknown = None, unrecorded = None, copiesUnknown = None;
        var origins = new List<Shape>();
        foreach (var credit in credits)
        {
            makers = Union(makers, credit.Makers);
            generated = Union(generated, credit.GeneratedFrom);
            copies = Union(copies, credit.CopyOf);
            unknown = Union(unknown, credit.UnknownAt);
            unrecorded = Union(unrecorded, credit.UnrecordedAt);
            copiesUnknown = Union(copiesUnknown, credit.CopyOfUnknownAt);
            foreach (var origin in credit.Origins)
                if (!origins.Any(o => o.IsSame(origin)))
                    origins.Add(origin);
        }
        return new(makers, generated, copies, unknown, unrecorded, copiesUnknown,
                   origins.Count > 0 ? origins[0] : default, origins.Count > 1 ? [.. origins.Skip(1)] : []);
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
    private readonly ImmutableArray<HistoryStep> _self;   // [Step], shared by every credit that is the step's own
    private readonly bool _uniform;          // every sub-shape made by Step (a primitive, an extrusion)
    private readonly Lineage? _copied;       // every sub-shape a copy, by Step, of the same sub-shape of another lineage
    // The credits of the sub-shapes the step didn't make itself; one it made from nothing isn't held, as most are
    private readonly Dictionary<Shape, Credit>? _credits;
    private readonly Credit? _unrecorded;    // all of it, where the step recorded nothing

    private Lineage(HistoryStep step, ImmutableArray<HistoryStep> self, ImmutableHashSet<HistoryStep> ancestors, bool uniform, Lineage? copied,
                    Dictionary<Shape, Credit>? credits, Credit? unrecorded, ImmutableArray<HistoryStep> gaps)
    {
        Step = step;
        _self = self;
        Ancestors = ancestors.Add(step);
        _uniform = uniform;
        _copied = copied;
        _credits = credits;
        _unrecorded = unrecorded;
        Gaps = gaps;
    }

    /// <summary>The step that made the object.</summary>
    public HistoryStep Step { get; }

    /// <summary>The steps it was made through, itself among them: its inputs', theirs, and so on.</summary>
    public ImmutableHashSet<HistoryStep> Ancestors { get; }

    /// <summary>The steps on the way that recorded nothing, or took in a shape with no record, so what came before them is unknown.</summary>
    public ImmutableArray<HistoryStep> Gaps { get; }

    /// <summary>The lineage of an object made from nothing, or wholly from what its operation consumed.</summary>
    public static Lineage Uniform(HistoryStep step, ImmutableHashSet<HistoryStep>? ancestors = null) =>
        new(step, [step], ancestors ?? [], uniform: true, null, null, null, []);

    /// <summary>
    /// The lineage of an object whose operation recorded nothing: all of it is unknown, the step's own or anything's
    /// before it.
    /// </summary>
    public static Lineage AllUnknown(HistoryStep step, ImmutableHashSet<HistoryStep> ancestors, ImmutableArray<HistoryStep> gaps) =>
        new(step, [step], ancestors, uniform: false, null, null, Credit.Unrecorded(step), Credit.Union(gaps, [step]));

    /// <summary>A copy, by <paramref name="step"/>, of the object <paramref name="source"/> is the lineage of (a pattern's).</summary>
    public static Lineage CopyOf(HistoryStep step, Lineage source) =>
        new(step, [step], source.Ancestors, uniform: false, source, null, null, source.Gaps);

    /// <summary>The credit of a sub-shape of the object, given where its operation recorded it.</summary>
    public Credit CreditOf(Shape key)
    {
        if (_unrecorded is { } unknown)
            return unknown;
        if (_uniform)
            return Credit.Own(_self, key);
        if (_copied is { } source)
            return Credit.Copy(_self, key, source.CreditOf(key));
        // Not held: one the step made from nothing
        return _credits is not null && _credits.TryGetValue(key, out var credit) ? credit : Credit.Own(_self, key);
    }

    /// <summary>
    /// The lineage of an operation's result, from its record and the credits of what it was given. Each sub-shape of the
    /// result kept or rebuilt from the inputs carries their credits (merged where it came from several), unless the rule
    /// makes it the step's own; so does one generated from a sub-shape of its own kind, as a solid's offset names its
    /// offset faces; one generated from sub-shapes of another kind is the step's, generated from their makers; anything
    /// else is new, the step's own. An input sub-shape with no credit is unknown from this step on.
    /// </summary>
    /// <param name="step">The step that made the result.</param>
    /// <param name="ancestors">The steps its inputs were made through.</param>
    /// <param name="record">The operation's record, naming its inputs and what became of their sub-shapes.</param>
    /// <param name="result">The result, as the object holds it.</param>
    /// <param name="creditOf">The credit of an input's sub-shape, or null where its input has no lineage.</param>
    /// <param name="rule">How the inputs are credited.</param>
    /// <param name="gaps">The gaps of the inputs' lineages.</param>
    public static Lineage Of(HistoryStep step, ImmutableHashSet<HistoryStep> ancestors, ModelHistory record, Shape result,
                             Func<Shape, Credit?> creditOf, CreditRule rule, ImmutableArray<HistoryStep> gaps)
    {
        if (rule == CreditRule.ConsumeAll)
            return Uniform(step, ancestors);
        ImmutableArray<HistoryStep> self = [step];
        // What the operation brought in and consumed: a cut's tool. A sub-shape the tool shares with the target (a tool
        // extruded from the target's own face) was the target's first, and stays so
        HashSet<Shape>? consumed = null;
        if (rule == CreditRule.ConsumeBrought)
        {
            consumed = new HashSet<Shape>(ModelHistory.TrackedSubshapes(record.Brought), ShapeComparer.Same);
            consumed.ExceptWith(ModelHistory.TrackedSubshapes(record.Before));
        }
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
            if (consumed is null || !consumed.Contains(sub))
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
                    // A face made from a face (an offset's) is that face moved, not made from it as a fillet's is from an edge
                    Add(made.Type == sub.Type ? carried : generated, made, credit);
        }

        var credits = new Dictionary<Shape, Credit>(ShapeComparer.Same);
        foreach (var sub in resultSubs)
        {
            Credit? credit = null;
            if (carried.TryGetValue(sub, out var from))
            {
                var known = from.OfType<Credit>().ToList();
                if (known.Count < from.Count)
                    // Partly what the step consumed: its own, with whatever else it was merged from
                    credit = known.Count == 0 ? null : Credit.Merged([Credit.Own(self, sub), .. known]);
                else
                    credit = Credit.Merged(known);
                if (rule == CreditRule.CopyAll)
                    credit = credit is null ? null : Credit.Copy(self, sub, credit);
            }
            else if (generated.TryGetValue(sub, out var sources))
            {
                var makers = ImmutableArray<HistoryStep>.Empty;
                foreach (var source in sources.OfType<Credit>())
                    makers = Credit.Union(makers, source.Makers);
                if (!makers.IsEmpty)
                    credit = Credit.Generated(self, sub, makers);
            }
            // A solid no record names (the kernel's seldom do) is unknown, never the step's: a solid holds what came from
            // every step, and calling it the step's own would read as "made by none of the others"
            if (credit is null && sub.Type == ShapeType.Solid)
                credit = Credit.Unrecorded(step);
            // The step's own from nothing isn't held: CreditOf answers it
            if (credit is not null)
                credits[sub] = credit;
        }
        credits.TrimExcess();
        return new Lineage(step, self, ancestors, uniform: false, null, credits, null, tookUnknown ? Credit.Union(gaps, self) : gaps);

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
        if (_unrecorded is not null)
            return this;
        var keyed = new ModelHistory([before]).Merge(record);
        return Of(Step, Ancestors.Remove(Step), keyed, result, s => CreditOf(back(s)), CreditRule.Carry, Gaps);
    }
}
