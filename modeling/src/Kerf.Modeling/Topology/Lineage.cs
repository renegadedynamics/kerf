using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// One step of a model's history: an operation that made an object (a primitive, an extrusion, a join, a fillet). Only its
/// identity counts; the name is for messages. It holds no shape, so a credit naming it can't keep a chain alive.
/// </summary>
internal sealed class HistoryStep
{
    private CreditSet? _own;

    /// <summary>A step of the given kind.</summary>
    // The name is interned: a long chain has a step per operation and only a handful of names among them, and a type's
    // name (a primitive's) is a new string each time it is asked
    public HistoryStep(string name) => Name = string.Intern(name);

    /// <summary>What kind of operation it was: "Box", "Extrude", "Join", "Fillet".</summary>
    public string Name { get; }

    /// <summary>
    /// The credit of a sub-shape this step made itself, from nothing or from what it consumed: one for all of them, made
    /// when first kept. Two threads that both make it make equal credits, so whichever is kept answers the same.
    /// </summary>
    internal CreditSet Own => _own ?? Interlocked.CompareExchange(ref _own, CreditSet.OwnBy(this), null) ?? _own;

    /// <inheritdoc/>
    public override string ToString() => Name;
}

/// <summary>
/// Who made a sub-shape, apart from which sub-shapes it came from: the part of a <see cref="Credit"/> that many sub-shapes
/// share (every face a fillet rounded from the same steps' edges), so a lineage keeps one for all of them.
/// </summary>
/// <remarks>Immutable, and compared by what it says, so equal ones made by different operations stand for each other.</remarks>
internal sealed class CreditSet : IEquatable<CreditSet>
{
    internal static readonly ImmutableArray<HistoryStep> None = [];

    public CreditSet(ImmutableArray<HistoryStep> makers, ImmutableArray<HistoryStep> generatedFrom, ImmutableArray<HistoryStep> copyOf,
                     ImmutableArray<HistoryStep> unknownAt, ImmutableArray<HistoryStep> unrecordedAt, ImmutableArray<HistoryStep> copyOfUnknownAt)
    {
        Makers = makers;
        GeneratedFrom = generatedFrom;
        CopyOf = copyOf;
        UnknownAt = unknownAt;
        UnrecordedAt = unrecordedAt;
        CopyOfUnknownAt = copyOfUnknownAt;
    }

    /// <summary>A sub-shape <paramref name="step"/> made itself (<see cref="HistoryStep.Own"/>).</summary>
    internal static CreditSet OwnBy(HistoryStep step) => new([step], None, None, None, None, None);

    /// <inheritdoc cref="Credit.Makers"/>
    public ImmutableArray<HistoryStep> Makers { get; }

    /// <inheritdoc cref="Credit.GeneratedFrom"/>
    public ImmutableArray<HistoryStep> GeneratedFrom { get; }

    /// <inheritdoc cref="Credit.CopyOf"/>
    public ImmutableArray<HistoryStep> CopyOf { get; }

    /// <inheritdoc cref="Credit.UnknownAt"/>
    public ImmutableArray<HistoryStep> UnknownAt { get; }

    /// <inheritdoc cref="Credit.UnrecordedAt"/>
    public ImmutableArray<HistoryStep> UnrecordedAt { get; }

    /// <inheritdoc cref="Credit.CopyOfUnknownAt"/>
    public ImmutableArray<HistoryStep> CopyOfUnknownAt { get; }

    /// <summary>Whether nothing of who made it is unknown.</summary>
    public bool IsKnown => UnknownAt.IsEmpty && UnrecordedAt.IsEmpty;

    // The same steps in the same order in each: the order is kept, as a message names the steps in it
    public bool Equals(CreditSet? other) =>
        other is not null && (ReferenceEquals(this, other)
            || (Makers.SequenceEqual(other.Makers) && GeneratedFrom.SequenceEqual(other.GeneratedFrom) && CopyOf.SequenceEqual(other.CopyOf)
                && UnknownAt.SequenceEqual(other.UnknownAt) && UnrecordedAt.SequenceEqual(other.UnrecordedAt)
                && CopyOfUnknownAt.SequenceEqual(other.CopyOfUnknownAt)));

    /// <inheritdoc/>
    public override bool Equals(object? obj) => Equals(obj as CreditSet);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        foreach (var steps in (ReadOnlySpan<ImmutableArray<HistoryStep>>)[Makers, GeneratedFrom, CopyOf, UnknownAt, UnrecordedAt, CopyOfUnknownAt])
        {
            hash.Add(steps.Length);
            foreach (var step in steps)
                hash.Add(step);
        }
        return hash.ToHashCode();
    }

    // The steps of both, each once, in order of first appearance (so the result doesn't depend on a hash's order)
    internal static ImmutableArray<HistoryStep> Union(ImmutableArray<HistoryStep> a, ImmutableArray<HistoryStep> b)
    {
        if (b.IsEmpty)
            return a;
        if (a.IsEmpty)
            return b;
        var builder = a.ToBuilder();
        // Steps compare by reference; a set for long lists (the ancestors of a part joined with its own mirror)
        HashSet<HistoryStep>? had = a.Length * b.Length > 64 ? new(a, ReferenceEqualityComparer.Instance) : null;
        foreach (var step in b)
            if (had is not null ? had.Add(step) : !builder.Contains(step))
                builder.Add(step);
        return builder.Count == a.Length ? a : builder.ToImmutable();
    }
}

/// <summary>
/// Where some sub-shapes came from, where that isn't the sub-shape itself: held without keeping them alive, and shared by
/// every lineage that carries the credit on unchanged.
/// </summary>
/// <remarks>
/// <see cref="ModelShape.Trace{T}"/> answers only with sub-shapes of the maker it is given, which holds them; an origin
/// nothing holds any more can't be one of those, so holding it weakly changes no answer, and a part keeps none of the
/// geometry its steps rebuilt.
/// </remarks>
internal sealed class HeldOrigins
{
    /// <summary>No origin: a sub-shape whose maker is unknown or recorded nothing.</summary>
    public static readonly HeldOrigins None = new([]);

    private readonly WeakShape[] _origins;

    private HeldOrigins(WeakShape[] origins) => _origins = origins;

    /// <summary>The origins given, in order, held weakly.</summary>
    public static HeldOrigins Of(ImmutableArray<Shape> origins) =>
        origins.IsEmpty ? None : new([.. origins.Select(o => new WeakShape(o))]);

    /// <summary>The origins still held elsewhere, in order.</summary>
    public ImmutableArray<Shape> Alive()
    {
        if (_origins.Length == 0)
            return [];
        var alive = ImmutableArray.CreateBuilder<Shape>(_origins.Length);
        foreach (var origin in _origins)
            if (origin.TryGetShape(out var shape))
                alive.Add(shape);
        return alive.DrainToImmutable();
    }
}

/// <summary>
/// What one sub-shape of a result came from, worked out when its operation ran (Swarf's request 27; the owner's rulings
/// on 27(b), 24 November 2026).
/// </summary>
/// <remarks>
/// <para>
/// A sub-shape is credited to the step that made it, not to a Boolean that combined it: a face modified or kept by a later
/// step stays its maker's, a face a step made from nothing or generated from a sub-shape of another kind is that step's
/// (the steps that made what it was generated from are its <see cref="GeneratedFrom"/>), and so is one generated from a
/// sub-shape of its own kind that is still in the result (a shell's inner wall, beside the wall it was offset from; one
/// whose source is gone, a solid's offset face, stands for its source and stays its maker's), and a face merged from the
/// faces of two steps has both as <see cref="Makers"/>. A copy is the copying step's, remembering what it copies (<see cref="CopyOf"/>).
/// </para>
/// <para>
/// Made as it is read and while an operation works out its lineage, not kept: a lineage keeps each sub-shape's
/// <see cref="CreditSet"/>, shared, and its origins only where they aren't the sub-shape itself (decision 32713).
/// </para>
/// </remarks>
internal sealed class Credit
{
    private Credit(CreditSet set, Shape origin, ImmutableArray<Shape> moreOrigins, HeldOrigins? held, bool itsImage = false)
    {
        Set = set;
        _origin = origin;
        _moreOrigins = moreOrigins;
        Held = held;
        ItsImage = itsImage;
    }

    /// <summary>
    /// Whether, carried through a later part of its own step (a mirror, a scale, a clean), it also came from what that part
    /// made of it: <see cref="Lineage.Of"/> adds the sub-shape it is credited to to its origins.
    /// </summary>
    internal bool ItsImage { get; }

    /// <summary>This credit, to come from what a later part of its step makes of it as well (<see cref="ItsImage"/>).</summary>
    internal Credit AlsoItsImage() => new(Set, _origin, _moreOrigins, Held, itsImage: true);

    /// <summary>This credit with <paramref name="origin"/> after its origins, unless one is it already.</summary>
    internal Credit WithOrigin(Shape origin)
    {
        var origins = Origins;
        if (origins.Any(o => o.IsSame(origin)))
            return new(Set, origins.IsEmpty ? default : origins[0], origins.IsEmpty ? [] : [.. origins.Skip(1)], null);
        return origins.IsEmpty ? new(Set, origin, [], null) : new(Set, origins[0], [.. origins.Skip(1), origin], null);
    }

    // One origin held as a field, the rest (a sub-shape merged from several) in an array, as most credits have one
    private readonly Shape _origin;
    private readonly ImmutableArray<Shape> _moreOrigins;

    /// <summary>Who made it, shared with every sub-shape credited alike.</summary>
    internal CreditSet Set { get; }

    /// <summary>The origins it was read with, where a lineage held them apart from the sub-shape: carried on as they are.</summary>
    internal HeldOrigins? Held { get; }

    /// <summary>The steps whose sub-shape this is: one, or several where it was merged from sub-shapes of each.</summary>
    public ImmutableArray<HistoryStep> Makers => Set.Makers;

    /// <summary>The steps that made the sub-shapes of another kind its maker made it from (a fillet's face, from an edge).</summary>
    public ImmutableArray<HistoryStep> GeneratedFrom => Set.GeneratedFrom;

    /// <summary>The steps whose sub-shapes this copies (a mirror's, a pattern's).</summary>
    public ImmutableArray<HistoryStep> CopyOf => Set.CopyOf;

    /// <summary>
    /// Where some or all of it came from a shape with no record: the steps that took such a shape in. It came from before
    /// them, so isn't theirs, but what made it is unknown.
    /// </summary>
    public ImmutableArray<HistoryStep> UnknownAt => Set.UnknownAt;

    /// <summary>
    /// The steps that recorded nothing of what became of what they were given, where some or all of it came through one:
    /// it might be that step's own, or anything's before it.
    /// </summary>
    public ImmutableArray<HistoryStep> UnrecordedAt => Set.UnrecordedAt;

    /// <summary>For a copy of a sub-shape whose maker is unknown, the steps that took it in: what it copies is unknown.</summary>
    public ImmutableArray<HistoryStep> CopyOfUnknownAt => Set.CopyOfUnknownAt;

    /// <summary>
    /// The sub-shapes of its maker's result it came from, where its maker recorded them (request 22): itself, as the maker
    /// placed its result, or those it was rebuilt from by the steps after. Of those a lineage held apart from the sub-shape,
    /// only the ones something still holds: none other could be a sub-shape of a maker asked about.
    /// </summary>
    public ImmutableArray<Shape> Origins => Held is { } held ? held.Alive()
        : _origin.IsNull ? _moreOrigins : _moreOrigins.IsDefaultOrEmpty ? [_origin] : [_origin, .. _moreOrigins];

    /// <summary>Whether nothing of who made it is unknown.</summary>
    public bool IsKnown => Set.IsKnown;

    /// <summary>A sub-shape a step made itself, from nothing or from what it consumed.</summary>
    public static Credit Own(HistoryStep step, Shape origin) => new(step.Own, origin, [], null);

    /// <summary>A sub-shape a step generated from sub-shapes of another kind, made by <paramref name="from"/>.</summary>
    public static Credit Generated(HistoryStep step, Shape origin, ImmutableArray<HistoryStep> from) =>
        from.IsEmpty ? Own(step, origin) : new(new([step], from, CreditSet.None, CreditSet.None, CreditSet.None, CreditSet.None), origin, [], null);

    /// <summary>A sub-shape that came from a shape with no record, which <paramref name="at"/> took in.</summary>
    public static Credit Unknown(HistoryStep at) =>
        new(new(CreditSet.None, CreditSet.None, CreditSet.None, [at], CreditSet.None, CreditSet.None), default, [], null);

    /// <summary>A sub-shape of the result of <paramref name="at"/>, which recorded nothing of what it did.</summary>
    public static Credit Unrecorded(HistoryStep at) =>
        new(new(CreditSet.None, CreditSet.None, CreditSet.None, CreditSet.None, [at], CreditSet.None), default, [], null);

    /// <summary>
    /// A copy, by <paramref name="step"/>, of a sub-shape credited as <paramref name="original"/>: wholly the copier's,
    /// whatever is known of the original, which only <see cref="CopyOf"/> answers for.
    /// </summary>
    public static Credit Copy(HistoryStep step, Shape origin, Credit original) =>
        new(new([step], CreditSet.None, CreditSet.Union(original.Makers, original.CopyOf), CreditSet.None, CreditSet.None,
                CreditSet.Union(CreditSet.Union(original.UnknownAt, original.UnrecordedAt), original.CopyOfUnknownAt)), origin, [], null);

    /// <summary>A credit a lineage kept: <paramref name="held"/> null where its one origin is the sub-shape itself.</summary>
    internal static Credit Read(CreditSet set, HeldOrigins? held, Shape sub) => held is null ? new(set, sub, [], null) : new(set, default, default, held);

    /// <summary>A sub-shape merged from several, or carried from several at once.</summary>
    public static Credit Merged(IReadOnlyList<Credit> credits)
    {
        if (credits.Count == 1)
            return credits[0];
        ImmutableArray<HistoryStep> makers = CreditSet.None, generated = CreditSet.None, copies = CreditSet.None,
            unknown = CreditSet.None, unrecorded = CreditSet.None, copiesUnknown = CreditSet.None;
        var origins = new List<Shape>();
        foreach (var credit in credits)
        {
            makers = CreditSet.Union(makers, credit.Makers);
            generated = CreditSet.Union(generated, credit.GeneratedFrom);
            copies = CreditSet.Union(copies, credit.CopyOf);
            unknown = CreditSet.Union(unknown, credit.UnknownAt);
            unrecorded = CreditSet.Union(unrecorded, credit.UnrecordedAt);
            copiesUnknown = CreditSet.Union(copiesUnknown, credit.CopyOfUnknownAt);
            foreach (var origin in credit.Origins)
                if (!origins.Any(o => o.IsSame(origin)))
                    origins.Add(origin);
        }
        return new(new(makers, generated, copies, unknown, unrecorded, copiesUnknown),
                   origins.Count > 0 ? origins[0] : default, origins.Count > 1 ? [.. origins.Skip(1)] : [], null);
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
/// result; where a sub-shape came from something no longer in the result, it holds that weakly (<see cref="HeldOrigins"/>).
/// </para>
/// <para>
/// Keys are the sub-shapes where the object was when its operation recorded it: a moved copy shares the lineage and maps
/// its sub-shapes back, as <see cref="ModelShape.History"/>'s readers do.
/// </para>
/// <para>
/// What it keeps costs little (decision 32713): a credit per sub-shape is a reference to a shared <see cref="CreditSet"/>
/// and, where it didn't come from itself, to its origins, in an array in the order of the result's tracked sub-shapes
/// (<see cref="ModelHistory.TrackedSubshapes"/>), which a reader indexes when it starts.
/// </para>
/// </remarks>
internal sealed class Lineage
{
    private readonly bool _uniform;          // every sub-shape made by Step (a primitive, an extrusion)
    private readonly Lineage? _copied;       // every sub-shape a copy, by Step, of the same sub-shape of another lineage
    private readonly Credit? _unrecorded;    // all of it, where the step recorded nothing
    // The result as the operation recorded it, and the credit of each of its tracked sub-shapes in their order: none where
    // the step made it from nothing, as most
    private readonly Shape _result;
    private readonly Entry[]? _entries;
    // Where each kind's entries start (vertices at 0, then edges, faces, solids: ModelHistory.TrackedTypes' order)
    private readonly int _edgesAt, _facesAt, _solidsAt;
    // For each kind, its sub-shapes in the result and where each is among them: made when first read, for that kind only,
    // and kept only until the collector wants the memory. A query then costs a lookup a sub-shape, as when the lineage
    // held a dictionary for good, while what a part keeps for good stays the array (decision 32713)
    private WeakReference<Index>?[]? _indexes;

    private sealed class Index
    {
        public Index(List<Shape> subs)
        {
            Subs = subs;
            Slots = new Dictionary<Shape, int>(subs.Count, ShapeComparer.Same);
            for (int i = 0; i < subs.Count; i++)
                Slots.TryAdd(subs[i], i);
        }

        public List<Shape> Subs { get; }

        public Dictionary<Shape, int> Slots { get; }
    }

    // The index of one kind (its place in ModelHistory.TrackedTypes). Two threads that both make it make equal indexes,
    // and whichever is kept answers the same
    private Index IndexOf(int kind)
    {
        var indexes = _indexes ?? Interlocked.CompareExchange(ref _indexes, new WeakReference<Index>?[ModelHistory.TrackedTypes.Length], null) ?? _indexes;
        if (indexes[kind] is { } weak && weak.TryGetTarget(out var index))
            return index;
        index = new Index(TopoUtil.Unique(_result, ModelHistory.TrackedTypes[kind]));
        // The kind's entries are its sub-shapes in this order: anything else is a lineage read wrongly, said at once
        if (index.Subs.Count != Start(kind + 1) - Start(kind))
            throw new InvalidOperationException($"A lineage's {ModelHistory.TrackedTypes[kind]} entries don't match its result.");
        indexes[kind] = new WeakReference<Index>(index);
        return index;
    }

    private int Start(int kind) => kind switch { 0 => 0, 1 => _edgesAt, 2 => _facesAt, 3 => _solidsAt, _ => _entries!.Length };

    // A sub-shape's credit: who made it (null where the step made it from nothing), and where it came from where that isn't
    // the sub-shape itself
    private readonly record struct Entry(CreditSet? Set, HeldOrigins? Origins);

    private Lineage(HistoryStep step, ImmutableArray<HistoryStep> ancestors, bool uniform, Lineage? copied, Shape result, Entry[]? entries,
                    Credit? unrecorded, ImmutableArray<HistoryStep> gaps, (int Edges, int Faces, int Solids) starts = default)
    {
        Step = step;
        ancestors = ancestors.IsDefault ? [] : ancestors;
        Ancestors = ancestors.Contains(step) ? ancestors : ancestors.Add(step);
        _uniform = uniform;
        _copied = copied;
        _result = result;
        _entries = entries;
        (_edgesAt, _facesAt, _solidsAt) = starts;
        _unrecorded = unrecorded;
        Gaps = gaps;
    }

    /// <summary>The step that made the object.</summary>
    public HistoryStep Step { get; }

    /// <summary>
    /// The steps it was made through, itself among them: its inputs', theirs, and so on. Each once, as a set: a list costs
    /// a reference a step, where a hash set's tree cost a node.
    /// </summary>
    public ImmutableArray<HistoryStep> Ancestors { get; }

    /// <summary>The steps on the way that recorded nothing, or took in a shape with no record, so what came before them is unknown.</summary>
    public ImmutableArray<HistoryStep> Gaps { get; }

    /// <summary>The lineage of an object made from nothing, or wholly from what its operation consumed.</summary>
    public static Lineage Uniform(HistoryStep step, ImmutableArray<HistoryStep> ancestors = default) =>
        new(step, ancestors, uniform: true, null, default, null, null, []);

    /// <summary>
    /// The lineage of an object whose operation recorded nothing: all of it is unknown, the step's own or anything's
    /// before it.
    /// </summary>
    public static Lineage AllUnknown(HistoryStep step, ImmutableArray<HistoryStep> ancestors, ImmutableArray<HistoryStep> gaps) =>
        new(step, ancestors, uniform: false, null, default, null, Credit.Unrecorded(step), CreditSet.Union(gaps, [step]));

    /// <summary>A copy, by <paramref name="step"/>, of the object <paramref name="source"/> is the lineage of (a pattern's).</summary>
    public static Lineage CopyOf(HistoryStep step, Lineage source) =>
        new(step, source.Ancestors, uniform: false, source, default, null, null, source.Gaps);

    /// <summary>The credit of a sub-shape of the object, given where its operation recorded it.</summary>
    public Credit CreditOf(Shape key) => Reader()(key);

    /// <summary>
    /// What gives the credit of each sub-shape asked about (given where its operation recorded it): the result's sub-shapes
    /// indexed once, for all of them, and the index kept weakly for the next reader.
    /// </summary>
    public Func<Shape, Credit> Reader()
    {
        if (_unrecorded is { } unknown)
            return _ => unknown;
        var step = Step;
        if (_uniform)
            return key => Credit.Own(step, key);
        if (_copied is { } source)
        {
            var original = source.Reader();
            return key => Credit.Copy(step, key, original(key));
        }
        if (_entries is not { } entries)
            return key => Credit.Own(step, key);
        var read = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return Credit.Own(step, key);
            var index = read[kind] ??= IndexOf(kind);
            // Not held: one the step made from nothing
            return index.Slots.TryGetValue(key, out int i) && entries[Start(kind) + i].Set is { } set
                ? Credit.Read(set, entries[Start(kind) + i].Origins, index.Subs[i])
                : Credit.Own(step, key);
        };
    }

    /// <summary>
    /// What gives who made each sub-shape asked about, without where it came from: for the questions that read only that
    /// ("made by"), so a query makes nothing a sub-shape, as when credits were kept whole.
    /// </summary>
    public Func<Shape, CreditSet> SetReader()
    {
        if (_unrecorded is { } unknown)
            return _ => unknown.Set;
        var own = Step.Own;
        if (_uniform)
            return _ => own;
        if (_copied is not null || _entries is null)
        {
            var read = Reader();
            return key => read(key).Set;
        }
        var entries = _entries;
        var indexes = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return own;
            var index = indexes[kind] ??= IndexOf(kind);
            return index.Slots.TryGetValue(key, out int i) && entries[Start(kind) + i].Set is { } set ? set : own;
        };
    }

    /// <summary>
    /// The lineage of an operation's result, from its record and the credits of what it was given. Each sub-shape of the
    /// result kept or rebuilt from the inputs carries their credits (merged where it came from several), unless the rule
    /// makes it the step's own; so does one generated from a sub-shape of its own kind that is gone from the result, as a
    /// solid's offset names its offset faces; one generated from a sub-shape of another kind, or of its own kind still in
    /// the result (a shell's inner wall), is the step's, generated from their makers; anything else is new, the step's
    /// own. An input sub-shape with no credit is unknown from this step on.
    /// </summary>
    /// <param name="step">The step that made the result.</param>
    /// <param name="ancestors">The steps its inputs were made through.</param>
    /// <param name="record">The operation's record, naming its inputs and what became of their sub-shapes.</param>
    /// <param name="result">The result, as the object holds it.</param>
    /// <param name="creditOf">The credit of an input's sub-shape, or null where its input has no lineage.</param>
    /// <param name="rule">How the inputs are credited.</param>
    /// <param name="gaps">The gaps of the inputs' lineages.</param>
    public static Lineage Of(HistoryStep step, ImmutableArray<HistoryStep> ancestors, ModelHistory record, Shape result,
                             Func<Shape, Credit?> creditOf, CreditRule rule, ImmutableArray<HistoryStep> gaps)
    {
        if (rule == CreditRule.ConsumeAll)
            return Uniform(step, ancestors);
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
                    // A sub-shape made from one of its own kind belongs to the step that made it wherever its source is still
                    // in the result (a shell's inner wall beside the wall it was offset from); where its source is gone (a
                    // solid's offset) it stands for its source, and is carried as if modified (the owner's rule B, 27 November
                    // 2026)
                    Add(made.Type == sub.Type && !StillThere(sub) ? carried : generated, made, credit);
        }

        // Whether an input sub-shape is in the result, as itself or rebuilt
        bool StillThere(Shape sub) => present.Contains(sub) || record.Modified(sub).Any(present.Contains);

        // Each credit kept as a shared set and, where it didn't come from the sub-shape itself, its origins. Equal sets
        // made for different sub-shapes are kept once
        var entries = new Entry[resultSubs.Length];
        var sets = new Dictionary<CreditSet, CreditSet>();
        bool held = false;
        for (int i = 0; i < resultSubs.Length; i++)
        {
            var sub = resultSubs[i];
            Credit? credit = null;
            if (carried.TryGetValue(sub, out var from))
            {
                var known = from.OfType<Credit>().Select(c => c.ItsImage ? c.WithOrigin(sub) : c).ToList();
                if (known.Count < from.Count)
                    // Partly what the step consumed: its own, with whatever else it was merged from
                    credit = known.Count == 0 ? null : Credit.Merged([Credit.Own(step, sub), .. known]);
                else
                    credit = Credit.Merged(known);
                if (rule == CreditRule.CopyAll)
                    credit = credit is null ? null : Credit.Copy(step, sub, credit);
            }
            else if (generated.TryGetValue(sub, out var sources))
            {
                var makers = ImmutableArray<HistoryStep>.Empty;
                foreach (var source in sources.OfType<Credit>())
                    makers = CreditSet.Union(makers, source.Makers);
                if (!makers.IsEmpty)
                    credit = Credit.Generated(step, sub, makers);
            }
            // A solid no record names (the kernel's seldom do) is unknown, never the step's: a solid holds what came from
            // every step, and calling it the step's own would read as "made by none of the others"
            if (credit is null && sub.Type == ShapeType.Solid)
                credit = Credit.Unrecorded(step);
            // The step's own from nothing isn't held: the reader answers it
            if (credit is not null)
            {
                entries[i] = Keep(credit, sub, sets);
                held = true;
            }
        }
        return new Lineage(step, ancestors, uniform: false, null, result, held ? entries : null, null,
                           tookUnknown ? CreditSet.Union(gaps, [step]) : gaps, (StartOf(1), StartOf(2), StartOf(3)));

        // Where a kind's entries start: TrackedSubshapes gives one kind after another, in TrackedTypes' order
        int StartOf(int kind)
        {
            int i = 0;
            while (i < resultSubs.Length && Array.IndexOf(ModelHistory.TrackedTypes, resultSubs[i].Type) < kind)
                i++;
            return i;
        }

        static void Add(Dictionary<Shape, List<Credit?>> into, Shape key, Credit? credit)
        {
            if (!into.TryGetValue(key, out var list))
                into[key] = list = [];
            if (!list.Contains(credit))
                list.Add(credit);
        }
    }

    // A credit as a lineage keeps it: its set, one of the equal sets already kept if there is one, and its origins, none
    // kept where its one origin is the sub-shape itself, and those it was read with, shared, where it was carried unchanged
    private static Entry Keep(Credit credit, Shape sub, Dictionary<CreditSet, CreditSet> sets)
    {
        var set = credit.Set;
        if (!sets.TryAdd(set, set))
            set = sets[set];
        if (credit.Held is { } held)
            return new Entry(set, held);
        var origins = credit.Origins;
        return new Entry(set, origins.Length == 1 && origins[0].IsEqual(sub) ? null : HeldOrigins.Of(origins));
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
        var read = Reader();
        // A sub-shape that came from itself, as this step placed it, came from its image too: Trace asked of the object
        // after (a mirror's, a scale's, a clean's) finds it there, as Trace asked of the object before finds it as it was
        return Of(Step, Ancestors, keyed, result, s =>
        {
            var key = back(s);
            var credit = read(key);
            return credit.Origins.Any(o => o.IsSame(key)) ? credit.AlsoItsImage() : credit;
        }, CreditRule.Carry, Gaps);
    }
}
