using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// One step of a model's history: an operation that made an object (a primitive, an extrusion, a join, a fillet). Only its
/// identity counts; the name is for messages. It holds no shape, so a credit naming it can't keep a chain alive.
/// </summary>
internal sealed class HistoryStep
{
    private CreditSet? _own;

    private static long s_made;

    /// <summary>A step of the given kind, or a later part of <paramref name="partOf"/> whose result is another.</summary>
    // The name is interned: a long chain has a step per operation and only a handful of names among them, and a type's
    // name (a primitive's) is a new string each time it is asked
    public HistoryStep(string name, HistoryStep? partOf = null)
    {
        Name = string.Intern(name);
        Serial = Interlocked.Increment(ref s_made);
        _partOf = partOf;
    }

    private readonly HistoryStep? _partOf;

    /// <summary>
    /// Which step this is in the order they were made, across threads: a step made after another can't have been among what
    /// that one was made through (decision 32716).
    /// </summary>
    public long Serial { get; }

    /// <summary>The step this is a later part of (a clean or transformation of its result), or itself.</summary>
    public HistoryStep Root => _partOf?.Root ?? this;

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
internal class HeldOrigins
{
    /// <summary>No origin: a sub-shape whose maker is unknown or recorded nothing.</summary>
    public static readonly HeldOrigins None = new([]);

    private readonly WeakShape[] _origins;

    private HeldOrigins(WeakShape[] origins) => _origins = origins;

    /// <summary>The origins given, in order, held weakly.</summary>
    public static HeldOrigins Of(ImmutableArray<Shape> origins) =>
        origins.IsEmpty ? None : new([.. origins.Select(o => new WeakShape(o))]);

    /// <summary>How the sub-shape was derived, where it was (decision 32716): kept here so the pair is one object.</summary>
    public virtual Derivation? Derived => null;

    /// <summary>These origins, for a sub-shape derived as <paramref name="derived"/>: the weak references shared.</summary>
    public HeldOrigins With(Derivation? derived) =>
        ReferenceEquals(derived, Derived) ? this : derived is null ? new HeldOrigins(_origins) : new WithDerivation(_origins, derived);

    private sealed class WithDerivation(WeakShape[] origins, Derivation derived) : HeldOrigins(origins)
    {
        public override Derivation? Derived { get; } = derived;
    }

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
/// faces of two steps has both as <see cref="Makers"/>. A copy is the copying step's, remembering what it copies
/// (<see cref="CopyOf"/>).
/// </para>
/// <para>
/// Made as it is read and while an operation works out its lineage, not kept: a lineage keeps each sub-shape's
/// <see cref="CreditSet"/>, shared, and its origins only where they aren't the sub-shape itself (decision 32713), and its
/// derivation where it has one (decision 32716).
/// </para>
/// </remarks>
internal sealed class Credit
{
    private Credit(CreditSet set, Shape origin, ImmutableArray<Shape> moreOrigins, HeldOrigins? held, bool itsImage = false,
                   Derivation? derived = null, ImmutableArray<SubKey> born = default, object? tail = null)
    {
        Set = set;
        _origin = origin;
        _moreOrigins = moreOrigins;
        Held = held;
        ItsImage = itsImage;
        Derived = derived;
        Born = born;
        Tail = tail;
    }

    /// <summary>
    /// Whether, carried through a later part of its own step (a mirror, a scale, a clean), it also came from what that part
    /// made of it: <see cref="Lineage.Of"/> adds the sub-shape it is credited to to its origins.
    /// </summary>
    internal bool ItsImage { get; }

    /// <summary>This credit, to come from what a later part of its step makes of it as well (<see cref="ItsImage"/>).</summary>
    internal Credit AlsoItsImage() => new(Set, _origin, _moreOrigins, Held, itsImage: true, Derived, Born, Tail);

    /// <summary>This credit with <paramref name="origin"/> after its origins, unless one is it already.</summary>
    internal Credit WithOrigin(Shape origin)
    {
        var origins = Origins;
        if (origins.Any(o => o.IsSame(origin)))
            return new(Set, origins.IsEmpty ? default : origins[0], origins.IsEmpty ? [] : [.. origins.Skip(1)], null, false, Derived, Born);
        return origins.IsEmpty ? new(Set, origin, [], null, false, Derived, Born)
            : new(Set, origins[0], [.. origins.Skip(1), origin], null, false, Derived, Born);
    }

    // One origin held as a field, the rest (a sub-shape merged from several) in an array, as most credits have one
    private readonly Shape _origin;
    private readonly ImmutableArray<Shape> _moreOrigins;

    /// <summary>Who made it, shared with every sub-shape credited alike.</summary>
    internal CreditSet Set { get; }

    /// <summary>The origins it was read with, where a lineage held them apart from the sub-shape: carried on as they are.</summary>
    internal HeldOrigins? Held { get; }

    /// <summary>What a lineage kept beside its set, as read (its origins, its derivation, or both): carried on as it is where unchanged.</summary>
    internal object? Tail { get; }

    /// <summary>How it was derived, if it was (decision 32716): read from a lineage, or worked out by the step that made it.</summary>
    internal Derivation? Derived { get; }

    /// <summary>
    /// Where it was first, as keys (decision 32716): one, or several where it was merged from several. Read only by a reader
    /// asked for keys (<see cref="Lineage.Reader(bool)"/>); default otherwise, and empty for a sub-shape whose identity starts
    /// at the step reading it (one that came from a shape with no record).
    /// </summary>
    internal ImmutableArray<SubKey> Born { get; }

    /// <summary>This credit with how it was derived and where it was first.</summary>
    internal Credit With(Derivation? derived, ImmutableArray<SubKey> born) => new(Set, _origin, _moreOrigins, Held, ItsImage, derived, born, Tail);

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

    /// <summary>A sub-shape a step generated from sub-shapes made by <paramref name="from"/>.</summary>
    public static Credit Generated(HistoryStep step, Shape origin, ImmutableArray<HistoryStep> from) =>
        from.IsEmpty ? Own(step, origin) : new(new([step], from, CreditSet.None, CreditSet.None, CreditSet.None, CreditSet.None), origin, [], null);

    /// <summary>A sub-shape that came from a shape with no record, which <paramref name="at"/> took in.</summary>
    public static Credit Unknown(HistoryStep at, Derivation? derived = null) =>
        new(new(CreditSet.None, CreditSet.None, CreditSet.None, [at], CreditSet.None, CreditSet.None), default, [], null, false, derived, []);

    /// <summary>A sub-shape of the result of <paramref name="at"/>, which recorded nothing of what it did.</summary>
    public static Credit Unrecorded(HistoryStep at, Derivation? derived = null) =>
        new(new(CreditSet.None, CreditSet.None, CreditSet.None, CreditSet.None, [at], CreditSet.None), default, [], null, false, derived);

    /// <summary>
    /// A copy, by <paramref name="step"/>, of a sub-shape credited as <paramref name="original"/>: wholly the copier's,
    /// whatever is known of the original, which only <see cref="CopyOf"/> answers for.
    /// </summary>
    public static Credit Copy(HistoryStep step, Shape origin, Credit original) =>
        new(new([step], CreditSet.None, CreditSet.Union(original.Makers, original.CopyOf), CreditSet.None, CreditSet.None,
                CreditSet.Union(CreditSet.Union(original.UnknownAt, original.UnrecordedAt), original.CopyOfUnknownAt)), origin, [], null);

    /// <summary>
    /// A credit a lineage kept: its set, and what it kept beside it (null where its one origin is the sub-shape itself and it
    /// wasn't derived; its origins, its derivation, or both).
    /// </summary>
    internal static Credit Read(CreditSet set, object? tail, Shape sub, ImmutableArray<SubKey> born = default)
    {
        var (held, derived) = Lineage.Split(tail);
        return held is null ? new(set, sub, [], null, false, derived, born, tail) : new(set, default, default, held, false, derived, born, tail);
    }

    /// <summary>A sub-shape merged from several, or carried from several at once.</summary>
    public static Credit Merged(IReadOnlyList<Credit> credits)
    {
        if (credits.Count == 1)
            return credits[0];
        ImmutableArray<HistoryStep> makers = CreditSet.None, generated = CreditSet.None, copies = CreditSet.None,
            unknown = CreditSet.None, unrecorded = CreditSet.None, copiesUnknown = CreditSet.None;
        var origins = new List<Shape>();
        var born = ImmutableArray.CreateBuilder<SubKey>();
        bool bornRead = true;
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
            if (credit.Born.IsDefault)
                bornRead = false;
            else
                foreach (var key in credit.Born)
                    if (!born.Contains(key))
                        born.Add(key);
        }
        return new(new(makers, generated, copies, unknown, unrecorded, copiesUnknown),
                   origins.Count > 0 ? origins[0] : default, origins.Count > 1 ? [.. origins.Skip(1)] : [], null, false,
                   Derivation.Merged(credits.Select(c => c.Derived)), bornRead ? born.ToImmutable() : default);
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
/// Who made each sub-shape of an object, and how each was derived: the credits of its operation's result, worked out from
/// its inputs' as the operation ran, so that a later object answers what an earlier step made, and what was made from what,
/// without the records in between (Swarf's request 27(a); K-26). Immutable, so shared by an object's copies and safe
/// between threads.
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
/// and, where it didn't come from itself or was derived, to its origins and its <see cref="Derivation"/>, in an array in
/// the order of the result's tracked sub-shapes (<see cref="ModelHistory.TrackedSubshapes"/>), which a reader indexes when
/// it starts. Where a carried sub-shape was first (its <see cref="SubKey"/>) is a number a sub-shape beside that, its step
/// read from its credit set (decision 32716).
/// </para>
/// </remarks>
internal sealed class Lineage
{
    private readonly bool _uniform;          // every sub-shape made by Step (a primitive, an extrusion)
    private readonly Lineage? _copied;       // every sub-shape a copy, by Step, of the same sub-shape of another lineage
    private readonly int _copyOrdinal;       // which of the step's copies (a pattern's), so their keys differ
    private readonly Credit? _unrecorded;    // all of it, where the step recorded nothing
    // The result as the operation recorded it, and the credit of each of its tracked sub-shapes in their order: none where
    // the step made it from nothing, as most
    private readonly Shape _result;
    private readonly Entry[]? _entries;
    // What every sub-shape keeps beside its credit, where they all keep the same (an extrusion of a shape with no record)
    private readonly object? _everyTail;
    // Where each carried sub-shape was first: its place in its maker's result (the maker its credit set's one maker), Own
    // where its identity starts here, Else where it is in _bornElse (a sub-shape merged from several, or whose first step
    // isn't its maker). Null where every one starts here
    private readonly int[]? _born;
    private readonly Dictionary<int, ImmutableArray<SubKey>>? _bornElse;
    private const int BornHere = -1, BornElse = -2;
    // A carried key as one number: the place of its step among the ancestors, and its index
    private const int IndexBits = 20, IndexMask = (1 << IndexBits) - 1, OrdinalMax = (1 << (31 - IndexBits)) - 1;
    // The step a sub-shape whose identity starts here is keyed by: the step, but for a later part of it (Through), whose
    // result is another
    private readonly HistoryStep _bornAs;
    // Where each kind's entries start (vertices at 0, then edges, faces, solids: ModelHistory.TrackedTypes' order)
    private readonly int _edgesAt, _facesAt, _solidsAt;
    // For each kind, its sub-shapes in the result and where each is among them: made when first read, for that kind only,
    // and kept only until the collector wants the memory. A query then costs a lookup a sub-shape, as when the lineage
    // held a dictionary for good, while what a part keeps for good stays the array (decision 32713)
    private WeakReference<Index>?[]? _indexes;
    private int _tracked = -1;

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
        if (_entries is not null && index.Subs.Count != Start(kind + 1) - Start(kind))
            throw new InvalidOperationException($"A lineage's {ModelHistory.TrackedTypes[kind]} entries don't match its result.");
        indexes[kind] = new WeakReference<Index>(index);
        return index;
    }

    // Where a kind's sub-shapes start among the result's tracked ones: from the entries where there are some, else counted
    private int Start(int kind)
    {
        if (_entries is not null)
            return kind switch { 0 => 0, 1 => _edgesAt, 2 => _facesAt, 3 => _solidsAt, _ => _entries.Length };
        int at = 0;
        for (int k = 0; k < kind; k++)
            at += IndexOf(k).Subs.Count;
        return at;
    }

    // How many tracked sub-shapes the result has: a pattern's copies' keys are spaced by it
    private int Tracked => _tracked >= 0 ? _tracked : _tracked = Start(ModelHistory.TrackedTypes.Length);

    // A sub-shape's credit: who made it (null where the step made it from nothing), and what it keeps beside that (its
    // origins where they aren't the sub-shape itself, its derivation, or both: see Split)
    private readonly record struct Entry(CreditSet? Set, object? Tail);

    /// <summary>What a lineage keeps beside a sub-shape's credit set, taken apart: its origins (null for itself) and its derivation.</summary>
    internal static (HeldOrigins? Origins, Derivation? Derived) Split(object? tail) => tail switch
    {
        null => (null, null),
        HeldOrigins held => (held, held.Derived),
        Derivation derived => (null, derived),
        _ => throw new InvalidOperationException("A lineage keeps origins and derivations beside its credits, and nothing else."),
    };

    private Lineage(HistoryStep step, ImmutableArray<HistoryStep> ancestors, bool uniform, Lineage? copied, Shape result, Entry[]? entries,
                    Credit? unrecorded, ImmutableArray<HistoryStep> gaps, (int Edges, int Faces, int Solids) starts = default,
                    int copyOrdinal = 0, object? everyTail = null, int[]? born = null, Dictionary<int, ImmutableArray<SubKey>>? bornElse = null,
                    HistoryStep? bornAs = null)
    {
        Step = step;
        ancestors = ancestors.IsDefault ? [] : ancestors;
        Ancestors = ancestors.Contains(step) ? ancestors : ancestors.Add(step);
        _uniform = uniform;
        _copied = copied;
        _copyOrdinal = copyOrdinal;
        _result = result;
        _entries = entries;
        (_edgesAt, _facesAt, _solidsAt) = starts;
        _unrecorded = unrecorded;
        _everyTail = everyTail;
        _born = born;
        _bornElse = bornElse;
        _bornAs = bornAs ?? step;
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

    /// <summary>The lineage of an object made from nothing, or wholly from what its operation consumed, as <paramref name="result"/>.</summary>
    public static Lineage Uniform(HistoryStep step, Shape result, ImmutableArray<HistoryStep> ancestors = default) =>
        new(step, ancestors, uniform: true, null, result, null, null, []);

    /// <summary>
    /// The lineage of an object whose operation recorded nothing: all of it is unknown, the step's own or anything's
    /// before it, and so is what each sub-shape was derived from.
    /// </summary>
    public static Lineage AllUnknown(HistoryStep step, ImmutableArray<HistoryStep> ancestors, ImmutableArray<HistoryStep> gaps, Shape result,
                                     HistoryStep? bornAs = null)
    {
        ancestors = ancestors.IsDefault ? [step] : ancestors.Contains(step) ? ancestors : ancestors.Add(step);
        return new(step, ancestors, uniform: false, null, result, null, Credit.Unrecorded(step, Derivation.Unrecorded(step, ancestors)),
                   CreditSet.Union(gaps, [step]), bornAs: bornAs);
    }

    /// <summary>
    /// A copy, by <paramref name="step"/>, of the object <paramref name="source"/> is the lineage of: the
    /// <paramref name="ordinal"/>th of the step's copies (a pattern's).
    /// </summary>
    public static Lineage CopyOf(HistoryStep step, Lineage source, int ordinal) =>
        new(step, source.Ancestors, uniform: false, source, default, null, null, source.Gaps, copyOrdinal: ordinal);

    /// <summary>The credit of a sub-shape of the object, given where its operation recorded it.</summary>
    public Credit CreditOf(Shape key) => Reader()(key);

    /// <summary>
    /// What gives the credit of each sub-shape asked about (given where its operation recorded it): the result's sub-shapes
    /// indexed once, for all of them, and the index kept weakly for the next reader. With <paramref name="withKeys"/>, each
    /// credit also says where its sub-shape was first (<see cref="Credit.Born"/>) and how it was derived: for working out
    /// a later step's lineage and for the questions about derivations, as the others need neither.
    /// </summary>
    public Func<Shape, Credit> Reader(bool withKeys = false)
    {
        var step = Step;
        if (_copied is { } source)
        {
            var original = source.Reader(withKeys);
            if (!withKeys)
                return key => Credit.Copy(step, key, original(key));
            // A copy is derived from what it copies, of its own kind, and keyed by its place in the source and which copy
            var positions = source.PositionReader();
            int spacing = source.Tracked;
            int ordinal = _copyOrdinal;
            return key =>
            {
                var of = original(key);
                var links = ImmutableArray.CreateRange(of.Born.IsDefaultOrEmpty ? [] : of.Born, b => new ParentLink(b, DerivationKind.OfItsKind, of.Derived));
                var derived = of.Born.IsDefaultOrEmpty ? of.Derived : Derivation.From(links);
                return Credit.Copy(step, key, of).With(derived, [new SubKey(step, ordinal * spacing + positions(key))]);
            };
        }
        if (_unrecorded is { } unknown)
        {
            if (!withKeys)
                return _ => unknown;
            var positions = PositionReader();
            var bornAs = _bornAs;
            return key => unknown.With(unknown.Derived, [new SubKey(bornAs, positions(key))]);
        }
        if (_uniform && (!withKeys || (_entries is null && _everyTail is null)))
        {
            if (!withKeys)
                return key => Credit.Own(step, key);
            var positions = PositionReader();
            var bornAs = _bornAs;
            return key => Credit.Own(step, key).With(null, [new SubKey(bornAs, positions(key))]);
        }
        if (_entries is not { } entries)
        {
            if (!withKeys)
                return key => Credit.Own(step, key);
            var positions = PositionReader();
            var bornAs = _bornAs;
            var tail = _everyTail;
            return key => Credit.Read(step.Own, tail, key, [new SubKey(bornAs, positions(key))]);
        }
        var read = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return Credit.Own(step, key);
            var index = read[kind] ??= IndexOf(kind);
            if (!index.Slots.TryGetValue(key, out int i))
                return Credit.Own(step, key);
            int at = Start(kind) + i;
            var (set, tail) = entries[at];
            // The step's own from nothing: its set isn't held, and it comes from itself as asked
            return set is null ? Credit.Read(step.Own, tail, key, withKeys ? BornOf(at, null) : default)
                : Credit.Read(set, tail, index.Subs[i], withKeys ? BornOf(at, set) : default);
        };
    }

    // Where the sub-shape at a place among the result's tracked sub-shapes was first
    private ImmutableArray<SubKey> BornOf(int at, CreditSet? set)
    {
        int v = _born is null ? BornHere : _born[at];
        return v switch
        {
            BornHere => [new SubKey(_bornAs, at)],
            BornElse => _bornElse![at],
            _ => [new SubKey(Ancestors[v >> IndexBits], v & IndexMask)],
        };
    }

    // What gives each sub-shape's place among the result's tracked sub-shapes (given where its operation recorded it): -1
    // for one that isn't there
    private Func<Shape, int> PositionReader()
    {
        var read = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return -1;
            var index = read[kind] ??= IndexOf(kind);
            return index.Slots.TryGetValue(key, out int i) ? Start(kind) + i : -1;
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
    /// <remarks>
    /// How each sub-shape was derived (decision 32716): one kept or rebuilt keeps its derivation; one that is new links to
    /// every input sub-shape the record says it was generated from, or was rebuilt from where the step consumed it (an
    /// extrusion's caps, a cut's hole walls), each by its key and how; one the record names nowhere is unrecorded where the
    /// step was given anything, and derived from nothing where it wasn't.
    /// </remarks>
    /// <param name="step">The step that made the result.</param>
    /// <param name="ancestors">The steps its inputs were made through.</param>
    /// <param name="record">The operation's record, naming its inputs and what became of their sub-shapes.</param>
    /// <param name="result">The result, as the object holds it.</param>
    /// <param name="creditOf">The credit of an input's sub-shape, read with its keys, or null where its input has no lineage.</param>
    /// <param name="rule">How the inputs are credited.</param>
    /// <param name="gaps">The gaps of the inputs' lineages.</param>
    /// <param name="given">Whether the step was given anything with a lineage, so what it names nowhere is unrecorded.</param>
    /// <param name="bornAs">The step a sub-shape whose identity starts here is keyed by, if not <paramref name="step"/>.</param>
    public static Lineage Of(HistoryStep step, ImmutableArray<HistoryStep> ancestors, ModelHistory record, Shape result,
                             Func<Shape, Credit?> creditOf, CreditRule rule, ImmutableArray<HistoryStep> gaps, bool given = true,
                             HistoryStep? bornAs = null)
    {
        bornAs ??= step;
        ancestors = ancestors.IsDefault ? [step] : ancestors.Contains(step) ? ancestors : ancestors.Add(step);
        // What the operation brought in and consumed: a cut's tool, or all of it. A sub-shape the tool shares with the
        // target (a tool extruded from the target's own face) was the target's first, and stays so
        HashSet<Shape>? consumed = null;
        if (rule == CreditRule.ConsumeBrought)
        {
            consumed = new HashSet<Shape>(ModelHistory.TrackedSubshapes(record.Brought), ShapeComparer.Same);
            consumed.ExceptWith(ModelHistory.TrackedSubshapes(record.Before));
        }
        bool consumeAll = rule == CreditRule.ConsumeAll;
        var present = new HashSet<Shape>(ShapeComparer.Same);
        var resultSubs = ModelHistory.TrackedSubshapes([result]);
        foreach (var sub in resultSubs)
            present.Add(sub);

        // What each result sub-shape was kept or rebuilt from, and what it was generated from. A null credit stands for the
        // step's own (a consumed input)
        var carried = new Dictionary<Shape, List<Credit?>>(ShapeComparer.Same);
        var generated = new Dictionary<Shape, List<Credit?>>(ShapeComparer.Same);
        // And, for how each was derived, every input sub-shape that named it: whether kept or rebuilt into it (and not
        // consumed), and the input it came from (an operand of a Boolean)
        var sources = new Dictionary<Shape, List<Source>>(ShapeComparer.Same);
        bool tookUnknown = false;
        var unknownDerivation = Derivation.Unknown(step, ancestors);
        var unknownHere = Credit.Unknown(step, unknownDerivation);
        int operand = 0;
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var input in record.Before.Concat(record.Brought))
        {
            foreach (var sub in ModelHistory.TrackedSubshapes([input]))
            {
                if (!seen.Add(sub))
                    continue;
                var read = creditOf(sub);
                bool isConsumed = consumeAll || (consumed is not null && consumed.Contains(sub));
                Credit? credit = null;
                if (!isConsumed)
                {
                    credit = read;
                    if (credit is null)
                    {
                        credit = unknownHere;
                        tookUnknown = true;
                    }
                }
                var from = read ?? unknownHere;
                if (present.Contains(sub))
                {
                    if (!consumeAll)
                        Add(carried, sub, credit);
                    AddSource(sub, new Source(sub, from, Same: true, operand, read is null));
                }
                foreach (var image in record.Modified(sub))
                    if (present.Contains(image))
                    {
                        if (!consumeAll)
                            Add(carried, image, credit);
                        AddSource(image, new Source(sub, from, Same: true, operand, read is null));
                    }
                foreach (var made in record.Generated(sub))
                    if (present.Contains(made))
                    {
                        // A sub-shape made from one of its own kind belongs to the step that made it wherever its source is
                        // still in the result (a shell's inner wall beside the wall it was offset from); where its source is
                        // gone (a solid's offset) it stands for its source, and is carried as if modified (the owner's rule
                        // B, 27 November 2026)
                        if (!consumeAll)
                            Add(made.Type == sub.Type && !StillThere(sub) ? carried : generated, made, credit);
                        AddSource(made, new Source(sub, from, Same: false, operand, read is null));
                    }
            }
            operand++;
        }

        // Each credit kept as a shared set and, where it didn't come from the sub-shape itself or was derived, what it keeps
        // beside that. Equal sets made for different sub-shapes are kept once
        var entries = new Entry[resultSubs.Length];
        int[]? born = null;
        Dictionary<int, ImmutableArray<SubKey>>? bornElse = null;
        var sets = new Dictionary<CreditSet, CreditSet>();
        bool held = false;
        // One for all of the step's sub-shapes it names nowhere, where it was given something
        Derivation? unrecorded = given ? Derivation.Unrecorded(step, ancestors) : null;
        // Each step's place among the ancestors: a carried key is kept as that and its index, in one number
        var ordinals = new Dictionary<HistoryStep, int>(ReferenceEqualityComparer.Instance);
        for (int k = 0; k < ancestors.Length; k++)
            ordinals.TryAdd(ancestors[k], k);
        for (int i = 0; i < resultSubs.Length; i++)
        {
            var sub = resultSubs[i];
            Credit? credit = null;
            bool carriedCredit = false;
            if (!consumeAll && carried.TryGetValue(sub, out var from))
            {
                var known = from.OfType<Credit>().Select(c => c.ItsImage ? c.WithOrigin(sub) : c).ToList();
                if (known.Count < from.Count)
                    // Partly what the step consumed: its own, with whatever else it was merged from
                    credit = known.Count == 0 ? null : Credit.Merged([Credit.Own(step, sub).With(null, [new SubKey(bornAs, i)]), .. known]);
                else
                    credit = Credit.Merged(known);
                carriedCredit = credit is not null;
                if (rule == CreditRule.CopyAll && credit is not null)
                {
                    credit = Credit.Copy(step, sub, credit);
                    carriedCredit = false;
                }
            }
            else if (!consumeAll && generated.TryGetValue(sub, out var madeFrom))
            {
                var makers = ImmutableArray<HistoryStep>.Empty;
                foreach (var source in madeFrom.OfType<Credit>())
                    makers = CreditSet.Union(makers, source.Makers);
                if (!makers.IsEmpty)
                    credit = Credit.Generated(step, sub, makers);
            }
            // A solid no record names (the kernel's seldom do) is unknown, never the step's: a solid holds what came from
            // every step, and calling it the step's own would read as "made by none of the others"
            if (credit is null && sub.Type == ShapeType.Solid && !consumeAll)
                credit = Credit.Unrecorded(step);

            var derived = DerivationOf(sub, sources.TryGetValue(sub, out var named) ? named : null);
            object? tail = null;
            CreditSet? set = null;
            if (credit is not null)
            {
                set = credit.Set;
                if (!sets.TryAdd(set, set))
                    set = sets[set];
                tail = TailOf(credit, sub, derived);
            }
            else if (derived is not null)
                tail = derived;
            if (set is not null || tail is not null)
            {
                entries[i] = new Entry(set, tail);
                held = true;
            }
            // Where it was first: where what it is the same sub-shape as was (kept or rebuilt, consumed or not, or carried as an
            // offset face stands for its source); a copy, or one the step made, starts here
            var keys = BornKeys(named, carriedCredit ? credit : null);
            if (!keys.IsDefaultOrEmpty && !(keys.Length == 1 && keys[0] == new SubKey(bornAs, i)))
            {
                born ??= NewBorn(resultSubs.Length);
                if (keys.Length == 1 && keys[0].Index is >= 0 and <= IndexMask && ordinals.TryGetValue(keys[0].Step, out int ordinal) && ordinal <= OrdinalMax)
                    born[i] = ordinal << IndexBits | keys[0].Index;
                else
                {
                    born[i] = BornElse;
                    (bornElse ??= [])[i] = keys;
                }
            }
        }
        var starts = (StartOf(1), StartOf(2), StartOf(3));
        // Where every sub-shape keeps the same beside its credit (all unrecorded, all from a shape with no record) and all are
        // the step's own, one field says so
        if (held && born is null && entries.All(e => e.Set is null) && entries.Select(e => e.Tail).Distinct().Count() == 1)
            return new Lineage(step, ancestors, uniform: consumeAll, null, result, null, null, consumeAll ? [] : Gapped(), starts,
                               everyTail: entries[0].Tail, bornAs: bornAs);
        return new Lineage(step, ancestors, uniform: consumeAll, null, result, held ? entries : null, null, consumeAll ? [] : Gapped(), starts,
                           born: born, bornElse: bornElse, bornAs: bornAs);

        ImmutableArray<HistoryStep> Gapped() => tookUnknown ? CreditSet.Union(gaps, [step]) : gaps;

        // Where a kind's entries start: TrackedSubshapes gives one kind after another, in TrackedTypes' order
        int StartOf(int kind)
        {
            int i = 0;
            while (i < resultSubs.Length && Array.IndexOf(ModelHistory.TrackedTypes, resultSubs[i].Type) < kind)
                i++;
            return i;
        }

        // Whether an input sub-shape is in the result, as itself or rebuilt
        bool StillThere(Shape sub) => present.Contains(sub) || record.Modified(sub).Any(present.Contains);

        // Where a result sub-shape was first: the keys of what it is the same sub-shape as, or of the credit it carries
        ImmutableArray<SubKey> BornKeys(List<Source>? named, Credit? carriedFrom)
        {
            if (rule == CreditRule.CopyAll)
                return default;
            var same = named?.Where(s => s.Same).ToList();
            if (same is { Count: > 0 })
            {
                if (same.Count == 1)
                    return Keys(same[0].Credit);
                var all = new List<SubKey>();
                foreach (var s in same)
                    foreach (var key in Keys(s.Credit))
                        if (!all.Contains(key))
                            all.Add(key);
                return [.. all];
            }
            return carriedFrom is null ? default : Keys(carriedFrom);
        }

        static ImmutableArray<SubKey> Keys(Credit credit) => credit.Born.IsDefault
            ? throw new InvalidOperationException("A lineage was worked out from credits read without their keys.")
            : credit.Born;

        void AddSource(Shape key, Source source)
        {
            if (!sources.TryGetValue(key, out var list))
                sources[key] = list = [];
            if (!list.Any(s => s.Sub.IsSame(source.Sub)))
                list.Add(source);
        }

        // How a result sub-shape was derived: kept or rebuilt from what the step didn't consume, it is the same sub-shape and
        // keeps its derivation; a copy, from what it copies; else from every input sub-shape that named it, or unrecorded
        Derivation? DerivationOf(Shape sub, List<Source>? named)
        {
            if (named is null)
                return unrecorded;
            if (rule != CreditRule.CopyAll && named.Any(s => s.Same))
                return Derivation.Merged(named.Where(s => s.Same).Select(s => s.Credit.Derived));
            if (named.Any(s => s.Unknown))
                return unknownDerivation;
            var parents = named.Where(s => rule != CreditRule.CopyAll || s.Same).ToList();
            // Where faces or edges of two inputs meet (a Boolean's section edge, from a face of each): an intersection. Not
            // where the step consumed what it joins (a loft's edge between its sections' corners) or copies it
            bool meet = rule is CreditRule.Carry or CreditRule.ConsumeBrought && sub.Type is ShapeType.Edge or ShapeType.Vertex
                        && parents.Select(s => s.Operand).Distinct().Skip(1).Any();
            var links = ImmutableArray.CreateBuilder<ParentLink>();
            foreach (var s in parents)
            {
                var kind = s.Sub.Type == sub.Type ? DerivationKind.OfItsKind : meet ? DerivationKind.Intersection : DerivationKind.OfAnotherKind;
                if (s.Credit.Born.IsDefault)
                    throw new InvalidOperationException("A lineage was worked out from credits read without their keys.");
                if (s.Credit.Born.IsEmpty)
                    return unknownDerivation;
                foreach (var key in s.Credit.Born)
                {
                    var link = new ParentLink(key, kind, s.Credit.Derived);
                    if (!links.Contains(link))
                        links.Add(link);
                }
            }
            return links.Count == 0 ? unrecorded : Derivation.From(links.ToImmutable());
        }

        static void Add(Dictionary<Shape, List<Credit?>> into, Shape key, Credit? credit)
        {
            if (!into.TryGetValue(key, out var list))
                into[key] = list = [];
            if (!list.Contains(credit))
                list.Add(credit);
        }
    }

    // An input sub-shape that named a result sub-shape: its credit (read with keys, or the unknown one where its input has no
    // lineage), whether it was kept or rebuilt into it (so is the same sub-shape, consumed or not), which input it came from,
    // and whether that has no lineage
    private readonly record struct Source(Shape Sub, Credit Credit, bool Same, int Operand, bool Unknown);

    private static int[] NewBorn(int length)
    {
        var born = new int[length];
        Array.Fill(born, BornHere);
        return born;
    }

    // What a lineage keeps beside a sub-shape's set: nothing where its one origin is the sub-shape itself and it wasn't
    // derived; else its origins, its derivation, or both, those it was read with shared where it was carried unchanged
    private static object? TailOf(Credit credit, Shape sub, Derivation? derived)
    {
        HeldOrigins? origins;
        if (credit.Held is { } held)
            origins = held;
        else
        {
            var list = credit.Origins;
            origins = list.Length == 1 && list[0].IsEqual(sub) ? null : HeldOrigins.Of(list);
        }
        if (credit.Tail is { } tail && ReferenceEquals(Split(tail).Origins, origins) && ReferenceEquals(Split(tail).Derived, derived))
            return tail;
        return origins is null ? derived : origins.With(derived);
    }

    /// <summary>
    /// This lineage carried through a later part of the same step (a clean, a transformation of the geometry): the same
    /// step and ancestors, its credits and derivations moved onto what <paramref name="record"/> made of
    /// <paramref name="before"/>.
    /// </summary>
    /// <param name="record">What the later part did to <paramref name="before"/>.</param>
    /// <param name="before">The object's shape before it, as the object held it.</param>
    /// <param name="back">Maps a sub-shape of <paramref name="before"/> to where this lineage recorded it.</param>
    /// <param name="result">The shape after it.</param>
    public Lineage Through(ModelHistory record, Shape before, Func<Shape, Shape> back, Shape result)
    {
        // What it makes is keyed apart from what the step's first result had, by a step of its own
        var bornAs = new HistoryStep(Step.Name, Step);
        if (_unrecorded is not null)
            return AllUnknown(Step, Ancestors, Gaps, result, bornAs);
        var keyed = new ModelHistory([before]).Merge(record);
        var read = Reader(withKeys: true);
        // A sub-shape that came from itself, as this step placed it, came from its image too: Trace asked of the object
        // after (a mirror's, a scale's, a clean's) finds it there, as Trace asked of the object before finds it as it was
        return Of(Step, Ancestors, keyed, result, s =>
        {
            var key = back(s);
            var credit = read(key);
            return credit.Origins.Any(o => o.IsSame(key)) ? credit.AlsoItsImage() : credit;
        }, CreditRule.Carry, Gaps, bornAs: bornAs);
    }
}
