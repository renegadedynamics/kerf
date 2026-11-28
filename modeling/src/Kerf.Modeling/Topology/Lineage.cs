using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// One step of a model's history: an operation that made an object (a primitive, an extrusion, a join, a fillet). Only its
/// identity counts; the name is for messages. It holds no shape, so a credit naming it can't keep a chain alive.
/// </summary>
internal sealed class HistoryStep
{

    private static long s_made;

    /// <summary>A step of the given kind, or a later part of <paramref name="partOf"/> whose result is another.</summary>
    // The name is interned: a long chain has a step per operation and only a handful of names among them, and a type's
    // name (a primitive's) is a new string each time it is asked
    public HistoryStep(string name, HistoryStep? partOf = null)
    {
        Name = string.Intern(name);
        Serial = Interlocked.Increment(ref s_made);
        _more = partOf;
    }

    // What few steps have, in one field: the step this is a later part of (a HistoryStep), what a copying step's copies copy
    // (a CopySource), or, for the move of an object whose sub-shapes are all its step's own, that step, what it was made
    // through and the move's mark (a Move). A step is never more than one
    private object? _more;

    /// <summary>A move step's step and what the object moved was made through: its keys are the step's, refined by its mark (decision 32716).</summary>
    // Its mark is the move step itself, with no index (Mark), made when read, so the record holds no copy of it
    internal sealed record Move(HistoryStep Of, ImmutableArray<HistoryStep> Ancestors);

    /// <summary>
    /// The step keying the sub-shapes of <paramref name="of"/>'s object moved, which all its step made, the object made
    /// through <paramref name="ancestors"/>.
    /// </summary>
    internal static HistoryStep MoveOf(HistoryStep of, ImmutableArray<HistoryStep> ancestors)
    {
        // The move step itself is its mark's token: no object of its own
        var move = new HistoryStep(of.Name, null);
        // Made through its own step alone, as a primitive is: that step says so, and no array is held for it
        move._more = new Move(of, ancestors.Length == 1 && ReferenceEquals(ancestors[0], of) ? default : ancestors);
        return move;
    }

    /// <summary>What this step is the move of, where it is one.</summary>
    internal Move? Moving => More as Move;

    // Its own credit and what else it has, where it has both: kept in _more with the own credit, as most steps have only that
    private sealed record OwnAnd(CreditSet Own, object More);

    // What _more holds beside the own credit
    private object? More => _more switch { OwnAnd both => both.More, CreditSet => null, var other => other };

    /// <summary>
    /// Which step this is in the order they were made, across threads: a step made after another can't have been among what
    /// that one was made through (decision 32716).
    /// </summary>
    public long Serial { get; }

    /// <summary>What this step's copies copy, where it is a copying step (a mirror, a pattern): set once, when it is made.</summary>
    internal CopySource? Copies => More as CopySource;

    /// <summary>Notes what this step's copies copy; the first given is kept, as each copy of a pattern gives the same.</summary>
    internal void Copying(CopySource source)
    {
        while (true)
        {
            var had = _more;
            if (More is HistoryStep or Move)
                throw new InvalidOperationException("A later part or a move of a step copies nothing.");
            if (More is CopySource)
                return;
            var next = had is CreditSet own ? new OwnAnd(own, source) : (object)source;
            if (ReferenceEquals(Interlocked.CompareExchange(ref _more, next, had), had))
                return;
        }
    }

    /// <summary>The step this is a later part of (a clean or transformation of its result), or itself.</summary>
    public HistoryStep Root => More switch { HistoryStep part => part.Root, Move move => move.Of.Root, _ => this };

    /// <summary>What kind of operation it was: "Box", "Extrude", "Join", "Fillet".</summary>
    public string Name { get; }

    /// <summary>
    /// The credit of a sub-shape this step made itself, from nothing or from what it consumed: one for all of them, made
    /// when first kept. Two threads that both make it make equal credits, so whichever is kept answers the same.
    /// </summary>
    internal CreditSet Own
    {
        get
        {
            while (true)
            {
                var had = _more;
                if (had is CreditSet own)
                    return own;
                if (had is OwnAnd both)
                    return both.Own;
                var made = CreditSet.OwnBy(this);
                if (ReferenceEquals(Interlocked.CompareExchange(ref _more, had is null ? made : new OwnAnd(made, had), had), had))
                    return made;
            }
        }
    }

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
                   Derivation? derived = null, ImmutableArray<SubKey> born = default, object? tail = null, bool shared = false)
    {
        Shared = shared;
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
    /// asked for keys (<see cref="Lineage.Reader(bool, bool)"/>); default otherwise, and empty for a sub-shape whose identity starts
    /// at the step reading it (one that came from a shape with no record).
    /// </summary>
    internal ImmutableArray<SubKey> Born { get; }

    /// <summary>
    /// Whether its key was shared, where it stood, by another sub-shape of the same object: the same object given twice, so
    /// which of them it is can't be told (decision 32716, round 4).
    /// </summary>
    internal bool Shared { get; }

    /// <summary>This credit, marked as shared with another (<see cref="Shared"/>).</summary>
    internal Credit AsShared() => new(Set, _origin, _moreOrigins, Held, ItsImage, Derived, Born, Tail, true);

    /// <summary>This credit with its keys refined by <paramref name="path"/> (the moves of the object it was read from).</summary>
    internal Credit Refined(CopyPath? path) =>
        path is null || Born.IsDefaultOrEmpty ? this : new(Set, _origin, _moreOrigins, Held, ItsImage, Derived, [.. Born.Select(b => b.Then(path))], Tail, Shared);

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

    /// <summary>A sub-shape a step made itself, first had where <paramref name="born"/> says.</summary>
    internal static Credit Own(HistoryStep step, Shape origin, SubKey born) => new(step.Own, origin, [], null, false, null, [born]);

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
                   Derivations.Merged(credits), bornRead ? born.ToImmutable() : default);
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
    // Every sub-shape a copy, by Step, of the same sub-shape of another lineage (a pattern's), where it is one
    private Lineage? CopiedFrom => (_rare as Rare)?.Copied;
    // What few lineages have, kept apart so the many don't pay a field for each (decision 32718): which of the step's
    // copies this is (a pattern's, so their keys differ), the credit of all of it where the step recorded nothing, and
    // what every sub-shape keeps beside its credit where they all keep the same (an extrusion of a shape with no record)
    private sealed record Rare(int CopyOrdinal, Credit? Unrecorded, object? EveryTail, HistoryStep? BornAs, Lineage? Copied);
    // A Rare, or, where the step keying its own sub-shapes is the only one of these it has (a moved primitive's, a later
    // part's), that step alone
    private readonly object? _rare;
    private int CopyOrdinalHere => (_rare as Rare)?.CopyOrdinal ?? 0;
    private Credit? UnrecordedAll => (_rare as Rare)?.Unrecorded;
    private object? EveryTailHere => (_rare as Rare)?.EveryTail;
    // The result as the operation recorded it, and the credit of each of its tracked sub-shapes in their order: none where
    // the step made it from nothing, as most
    private readonly Shape _result;
    private readonly Entries? _entries;
    // What every sub-shape keeps beside its credit, where they all keep the same (an extrusion of a shape with no record)
    // Where each carried sub-shape was first, kept with the entries (Entries.Born, bit-packed by BornBits): its first step's
    // place among the ancestors and its index there, as one number; BornHere where its identity starts here, BornElse where
    // its keys are kept apart (Entries.BornElse: one merged from several, or whose first step isn't among the ancestors)
    private const int BornHere = -1, BornElse = -2;
    // A carried key as one number: the place of its step among the ancestors, and its index
    private const int IndexBits = 20, IndexMask = (1 << IndexBits) - 1, OrdinalMax = (1 << (31 - IndexBits)) - 1;
    // The step a sub-shape whose identity starts here is keyed by: the step, but for a later part of it (Through), whose
    // result is another
    private HistoryStep BornAsHere => _rare switch { HistoryStep bornAs => bornAs, Rare rare => rare.BornAs ?? Step, _ => Step };
    // Where each kind's entries start (vertices at 0, then edges, faces, solids: ModelHistory.TrackedTypes' order)
    // (kept with the entries: a lineage with none counts them, Counted)
    // For each kind, its sub-shapes in the result and where each is among them: made when first read, for that kind only,
    // and kept only until the collector wants the memory. A query then costs a lookup a sub-shape, as when the lineage
    // held a dictionary for good, while what a part keeps for good stays the array (decision 32713)
    // For a lineage with entries, each kind's index, kept weakly; for one without, where each kind starts (Counted): one
    // field, as a lineage never needs both
    private object? _cache;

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
    private Index IndexOf(int kind, bool keep = true)
    {
        // A lineage with no entries (a primitive's, an extrusion's, a copy's) is read seldom, as the next step works out its
        // own, and so is one read only as an operation's input (keep false): its index isn't kept, as the references keeping
        // it weakly cost more than it saves; the questions asked of an object again and again keep theirs
        if (_entries is null || !keep && (_cache is not WeakReference<Index>?[] cached || cached[kind] is null))
            return new Index(TopoUtil.Unique(_result, ModelHistory.TrackedTypes[kind]));
        var indexes = (WeakReference<Index>?[])(_cache ?? Interlocked.CompareExchange(ref _cache, new WeakReference<Index>?[ModelHistory.TrackedTypes.Length], null) ?? _cache);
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
            return _entries.Start(kind);
        var starts = (int[])(_cache ?? Interlocked.CompareExchange(ref _cache, Counted(), null) ?? _cache);
        return starts[kind];
    }

    // How many tracked sub-shapes the result has: a pattern's copies' keys are spaced by it
    private int Tracked => Start(ModelHistory.TrackedTypes.Length);

    // Where each kind starts among the result's tracked sub-shapes, for a lineage with no entries to say
    private int[] Counted()
    {
        var starts = new int[ModelHistory.TrackedTypes.Length + 1];
        for (int k = 0; k < ModelHistory.TrackedTypes.Length; k++)
            starts[k + 1] = starts[k] + TopoUtil.Unique(_result, ModelHistory.TrackedTypes[k]).Count;
        return starts;
    }

    // A sub-shape's credit: who made it (null where the step made it from nothing), and what it keeps beside that (its
    // origins where they aren't the sub-shape itself, its derivation, or both: see Split)
    private readonly record struct Entry(CreditSet? Set, object? Tail);

    // A lineage's entries, kept small (decision 32718): a sub-shape's credit set as its place in a table of the lineage's
    // distinct sets (a byte each where there are fewer than 255, two bytes else), and what it keeps beside that in an array
    // only where some sub-shape keeps something
    private sealed class Entries
    {
        private readonly CreditSet[] _sets;
        // A byte an entry where there are fewer than 255 sets, else two: one field of either
        private readonly Array _places;
        private readonly object?[]? _tails;

        private Entries(CreditSet[] sets, byte[]? small, ushort[]? large, object?[]? tails, int length, BornBits born,
                        KeysApart? bornElse)
        {
            Born = born;
            BornElse = bornElse;
            _sets = sets;
            _places = (Array?)small ?? large!;
            _tails = tails;
        }

        public int Length => _places.Length;

        // Where each kind's entries start (vertices at 0, then edges, faces, solids: ModelHistory.TrackedTypes' order)
        private (int Edges, int Faces, int Solids) _starts;

        public int Start(int kind) => kind switch { 0 => 0, 1 => _starts.Edges, 2 => _starts.Faces, 3 => _starts.Solids, _ => Length };

        // The paths the packed keys name (KeyPacker), null where none is refined
        public CopyPath?[]? Paths { get; private init; }

        // Where each carried sub-shape was first (see BornOf), and those kept apart
        // Empty (Any false) where every one starts here
        public BornBits Born { get; }

        public KeysApart? BornElse { get; }

        public static Entries Of(Entry[] entries, BornBits born, Dictionary<int, ImmutableArray<SubKey>>? bornElse, (int Edges, int Faces, int Solids) starts,
                                 CopyPath?[]? paths)
        {
            var table = new List<CreditSet>();
            var places = new Dictionary<CreditSet, int>(16, ReferenceEqualityComparer.Instance);
            var index = new int[entries.Length];
            bool anyTail = false;
            for (int i = 0; i < entries.Length; i++)
            {
                anyTail |= entries[i].Tail is not null;
                if (entries[i].Set is not { } set)
                    continue;
                if (!places.TryGetValue(set, out int place))
                {
                    places[set] = place = table.Count + 1;
                    table.Add(set);
                }
                index[i] = place;
            }
            if (table.Count >= ushort.MaxValue)
                throw new InvalidOperationException("A lineage has more distinct credits than it can index.");
            byte[]? small = null;
            ushort[]? large = null;
            if (table.Count < byte.MaxValue)
            {
                small = new byte[index.Length];
                for (int i = 0; i < index.Length; i++)
                    small[i] = (byte)index[i];
            }
            else
            {
                large = new ushort[index.Length];
                for (int i = 0; i < index.Length; i++)
                    large[i] = (ushort)index[i];
            }
            object?[]? tails = null;
            if (anyTail)
            {
                tails = new object?[entries.Length];
                for (int i = 0; i < entries.Length; i++)
                    tails[i] = entries[i].Tail;
            }
            return new Entries([.. table], small, large, tails, entries.Length, born, KeysApart.Of(bornElse)) { _starts = starts, Paths = paths };
        }

        public Entry this[int at]
        {
            get
            {
                int place = _places is byte[] small ? small[at] : ((ushort[])_places)[at];
                return new Entry(place == 0 ? null : _sets[place - 1], _tails?[at]);
            }
        }
    }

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
                    HistoryStep? bornAs = null, CopyPath?[]? paths = null)
    {
        Step = step;
        ancestors = ancestors.IsDefault ? [] : ancestors;
        Ancestors = ancestors.Contains(step) ? ancestors : ancestors.Add(step);
        _uniform = uniform;
        _result = result;
        _entries = entries is null ? null : Entries.Of(entries, born is null ? default : BornBits.Of(born), bornElse, starts, paths);

        var ownStep = bornAs is not null && !ReferenceEquals(bornAs, step) ? bornAs : null;
        _rare = copyOrdinal != 0 || unrecorded is not null || everyTail is not null || copied is not null
            ? new Rare(copyOrdinal, unrecorded, everyTail, ownStep, copied)
            : ownStep;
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
    public static Lineage CopyOf(HistoryStep step, Lineage source, int ordinal, CopyPath? sourcePath = null)
    {
        if (step.Copies is null)
            step.Copying(PatternCopies.Of(source, sourcePath));
        // Its sub-shapes are keyed as the source's (a copy is the source moved), so its result is the source's
        return new(step, source.Ancestors, uniform: false, source, source._result, null, null, source.Gaps, copyOrdinal: ordinal);
    }

    // A pattern's copies: each keyed by which copy and its place in the source, so what it copies is the source's sub-shape
    // at that place, read once, when the pattern is made, into plain keys (as a mirror's): the source's lineage and shape
    // aren't kept by it, so a part holding only the copies' results lets them go (decision 32718)
    private sealed class PatternCopies(int spacing, MirrorCopies table) : CopySource
    {
        public override (ImmutableArray<SubKey> Born, Derivation? Derived)? Of(int index) =>
            spacing == 0 || index < 0 ? null : table.Of(index % spacing);

        public static PatternCopies Of(Lineage source, CopyPath? sourcePath)
        {
            int count = source.Tracked;
            var keys = new ImmutableArray<SubKey>[count];
            var derived = new Derivation?[count];
            bool any = false;
            var read = source.Reader(withKeys: true);
            for (int kind = 0; kind < ModelHistory.TrackedTypes.Length; kind++)
            {
                var subs = source.IndexOf(kind).Subs;
                int start = source.Start(kind);
                for (int i = 0; i < subs.Count; i++)
                {
                    var credit = read(subs[i]).Refined(sourcePath);
                    keys[start + i] = credit.Born;
                    if ((derived[start + i] = credit.Derived) is not null)
                        any = true;
                }
            }
            return new PatternCopies(count, MirrorCopies.Of(keys, any ? derived : null, source.Ancestors));
        }
    }

    // A mirror's copies: for each place in its result, where what the copy there copies was first and how that was derived
    // (each key packed against the mirror's ancestors, as a lineage's own are, and kept apart where it can't be)
    private sealed class MirrorCopies(BornBits born, int length, KeysApart? apart,
                                      ImmutableArray<HistoryStep> ancestors, Derivation?[]? derived, CopyPath?[]? paths) : CopySource
    {
        // The table for these keys and derivations, each place's keys packed against the ancestors where they can be
        public static MirrorCopies Of(ImmutableArray<SubKey>[] keys, Derivation?[]? derived, ImmutableArray<HistoryStep> ancestors)
        {
            var packer = new KeyPacker(ancestors);
            var packed = NewBorn(keys.Length);
            Dictionary<int, ImmutableArray<SubKey>>? apart = null;
            for (int i = 0; i < keys.Length; i++)
            {
                var k = keys[i];
                if (k.IsDefaultOrEmpty)
                    continue;
                if ((packed[i] = k.Length == 1 ? packer.Pack(k[0]) : BornElse) == BornElse)
                    (apart ??= [])[i] = k;
            }
            return new MirrorCopies(BornBits.Of(packed), keys.Length, KeysApart.Of(apart), ancestors, derived, packer.Paths);
        }

        public override (ImmutableArray<SubKey> Born, Derivation? Derived)? Of(int index)
        {
            if (index < 0 || index >= length)
                return null;
            int v = born.At(index);
            ImmutableArray<SubKey> keys = v switch
            {
                BornHere => default,
                BornElse => apart![index],
                _ => [KeyPacker.Unpack(v, ancestors, paths)],
            };
            return keys.IsDefaultOrEmpty ? null : (keys, derived?[index]);
        }
    }

    /// <summary>
    /// This lineage for its object moved, where every sub-shape is its step's own and derived from nothing (a primitive's):
    /// the same credits, keyed by a move step of the step, so the copy is told from the original as cheaply as any key is
    /// kept (decision 32716, round 4); null for any other, whose moves refine its keys by a path instead.
    /// </summary>
    internal Lineage? MovedAsItsOwn()
    {
        if (!_uniform || _entries is not null || _rare is not null)
            return null;
        var move = HistoryStep.MoveOf(BornAsHere, Ancestors);
        return new Lineage(Step, Ancestors.Add(move), uniform: true, null, _result, null, null, Gaps, bornAs: move);
    }

    /// <summary>The credit of a sub-shape of the object, given where its operation recorded it.</summary>
    public Credit CreditOf(Shape key) => Reader()(key);


    /// <summary>
    /// What gives the credit of each sub-shape asked about (given where its operation recorded it): the result's sub-shapes
    /// indexed once, for all of them, and the index kept weakly for the next reader. With <paramref name="withKeys"/>, each
    /// credit also says where its sub-shape was first (<see cref="Credit.Born"/>) and how it was derived: for working out
    /// a later step's lineage and for the questions about derivations, as the others need neither.
    /// </summary>
    public Func<Shape, Credit> Reader(bool withKeys = false, bool keepIndex = true)
    {
        var step = Step;
        if (CopiedFrom is { } source)
        {
            var original = source.Reader(withKeys, keepIndex);
            if (!withKeys)
                return key => Credit.Copy(step, key, original(key));
            // A copy is derived from what it copies, of its own kind, and keyed by its place in the source and which copy
            var positions = source.PositionReader(keepIndex);
            int spacing = source.Tracked;
            int ordinal = CopyOrdinalHere;
            // Its derivation, from what it copies, is worked out from its key when asked (Derivations)
            return key => Credit.Copy(step, key, original(key)).With(null, [new SubKey(step, ordinal * spacing + positions(key))]);
        }
        if (UnrecordedAll is { } unknown)
        {
            if (!withKeys)
                return _ => unknown;
            var positions = PositionReader(keepIndex);
            var bornAs = BornAsHere;
            return key => unknown.With(unknown.Derived, [new SubKey(bornAs, positions(key))]);
        }
        if (_uniform && (!withKeys || (_entries is null && EveryTailHere is null)))
        {
            if (!withKeys)
                return key => Credit.Own(step, key);
            var positions = PositionReader(keepIndex);
            var bornAs = BornAsHere;
            return key => Credit.Own(step, key, new SubKey(bornAs, positions(key)));
        }
        if (_entries is not { } entries)
        {
            if (!withKeys)
                return key => Credit.Own(step, key);
            var positions = PositionReader(keepIndex);
            var bornAs = BornAsHere;
            var tail = EveryTailHere;
            return key => Credit.Read(step.Own, tail, key, [new SubKey(bornAs, positions(key))]);
        }
        var read = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return Credit.Own(step, key);
            var index = read[kind] ??= IndexOf(kind, keepIndex);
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
        int v = _entries is { Born.Any: true } e ? e.Born.At(at) : BornHere;
        return v switch
        {
            BornHere => [new SubKey(BornAsHere, at)],
            BornElse => _entries!.BornElse![at],
            _ => [KeyPacker.Unpack(v, Ancestors, _entries!.Paths)],
        };
    }

    // What gives each sub-shape's place among the result's tracked sub-shapes (given where its operation recorded it): -1
    // for one that isn't there
    private Func<Shape, int> PositionReader(bool keep = true)
    {
        var read = new Index?[ModelHistory.TrackedTypes.Length];
        return key =>
        {
            int kind = key.IsNull ? -1 : Array.IndexOf(ModelHistory.TrackedTypes, key.Type);
            if (kind < 0)
                return -1;
            var index = read[kind] ??= IndexOf(kind, keep);
            return index.Slots.TryGetValue(key, out int i) ? Start(kind) + i : -1;
        };
    }

    /// <summary>
    /// What gives who made each sub-shape asked about, without where it came from: for the questions that read only that
    /// ("made by"), so a query makes nothing a sub-shape, as when credits were kept whole.
    /// </summary>
    public Func<Shape, CreditSet> SetReader()
    {
        if (UnrecordedAll is { } unknown)
            return _ => unknown.Set;
        var own = Step.Own;
        if (_uniform)
            return _ => own;
        if (CopiedFrom is not null || _entries is null)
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
    /// <param name="madeFromGone">Input sub-shapes whose images of their own kind are the step's though the sub-shapes are gone
    /// from the result (an outward shell's openings: the owner's exception to rule B, decision 32715).</param>
    public static Lineage Of(HistoryStep step, ImmutableArray<HistoryStep> ancestors, ModelHistory record, Shape result,
                             Func<Shape, Credit?> creditOf, CreditRule rule, ImmutableArray<HistoryStep> gaps, bool given = true,
                             HistoryStep? bornAs = null, IEnumerable<Shape>? madeFromGone = null)
    {
        var exceptions = madeFromGone is null ? null : new HashSet<Shape>(madeFromGone, ShapeComparer.Same);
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
        var sources = new Dictionary<Shape, Named>(ShapeComparer.Same);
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
                            Add(made.Type == sub.Type && !StillThere(sub) && exceptions?.Contains(sub) != true ? carried : generated, made, credit);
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
        Dictionary<Derivation, Derivation>? interned = null;
        // What each copy copies, for a mirror (CopyAll): where that was first and how it was derived, by the copy's place
        int[]? copied = rule == CreditRule.CopyAll ? NewBorn(resultSubs.Length) : null;
        Dictionary<int, ImmutableArray<SubKey>>? copiedApart = null;
        Derivation?[]? copiedDerived = null;
        // Each carried key kept as one number: its step's place among the ancestors, its path's in a table, and its index
        var bornPacker = new KeyPacker(ancestors);
        // How many of the result's sub-shapes each input sub-shape is kept or rebuilt as: more than one is a split
        Dictionary<Shape, int>? images = null;
        foreach (var list in sources.Values)
            for (int n = 0; n < list.Count; n++)
                if (list[n] is { Same: true } source)
                {
                    images ??= new Dictionary<Shape, int>(ShapeComparer.Same);
                    images[source.Sub] = images.GetValueOrDefault(source.Sub) + 1;
                }
        var copiedPacker = new KeyPacker(ancestors);
        // Each result sub-shape's credit, derivation and keys, worked out first, as an edge's derivation can depend on the
        // faces it bounds (below)
        var credits = new Credit?[resultSubs.Length];
        var derivs = new Derivation?[resultSubs.Length];
        var bornKeys = new ImmutableArray<SubKey>[resultSubs.Length];
        var fresh = new bool[resultSubs.Length];
        var kept = new bool[resultSubs.Length];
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

            Named? named = sources.TryGetValue(sub, out var namedHere) ? namedHere : null;
            var derived = DerivationOf(sub, named);
            if (copied is not null && named is { AnySame: true, AnyUnknown: false } copiedFrom)
            {
                var same = copiedFrom.All.Where(n => n.Same).Select(n => n.Credit).ToList();
                var keys0 = same.SelectMany(c => Keys(c)).Distinct().ToImmutableArray();
                if (keys0.Length > 0 && (copied[i] = keys0.Length == 1 ? copiedPacker.Pack(keys0[0]) : BornElse) == BornElse)
                    (copiedApart ??= [])[i] = keys0;
                if (Derivations.Merged(same) is { } of)
                    (copiedDerived ??= new Derivation?[resultSubs.Length])[i] = of;
            }
            credits[i] = credit;
            derivs[i] = derived;
            bornKeys[i] = BornKeys(named, carriedCredit ? credit : null, i);
            fresh[i] = derived is not null && derived.IsRecorded && !ReferenceEquals(derived, unknownDerivation)
                       && named is { AnySame: false } && rule != CreditRule.CopyAll;
            kept[i] = named is { AnySame: true };
        }

        // An edge the step made and named nowhere, where it bounds exactly two faces, one the step made from what the record
        // names (a fillet's round, a chamfer's face) and one it kept or rebuilt: that is where the two meet, so it is derived
        // from both, between them (DerivationKind.Between). Found from the faces it bounds, not the geometry (decision
        // 32717); an edge bounding one face twice (a seam), more than two, two new ones, or one the record names nowhere,
        // stays unrecorded
        if (rule == CreditRule.Carry && unrecorded is not null)
        {
            // The edges in question, and then the faces each bounds, read once for all of them
            Dictionary<Shape, int>? targets = null;
            for (int i = 0; i < resultSubs.Length; i++)
                if (resultSubs[i].Type == ShapeType.Edge && ReferenceEquals(derivs[i], unrecorded) && !((Edge)resultSubs[i]).IsDegenerated)
                    (targets ??= new Dictionary<Shape, int>(ShapeComparer.Same))[resultSubs[i]] = i;
            if (targets is not null)
            {
                var facesOf = new Dictionary<int, List<int>>();
                for (int f = 0; f < resultSubs.Length; f++)
                {
                    if (resultSubs[f].Type != ShapeType.Face)
                        continue;
                    foreach (var e in resultSubs[f].Explore<Edge>())
                        if (targets.TryGetValue(e, out int at))
                        {
                            if (!facesOf.TryGetValue(at, out var list))
                                facesOf[at] = list = new List<int>(2);
                            if (!list.Contains(f))
                                list.Add(f);
                        }
                }
                // A face's key shared with another sub-shape of this result (a face split in two): the link says which
                Dictionary<SubKey, int>? keyCount = null;
                foreach (var (at, bounded) in facesOf)
                {
                    // One face the step made from what the record names, and one it kept or rebuilt: a face the step made and named
                    // nowhere is neither, and leaves the edge unrecorded
                    if (bounded.Count != 2 || !(fresh[bounded[0]] && kept[bounded[1]] || fresh[bounded[1]] && kept[bounded[0]]))
                        continue;
                    var links = new List<ParentLink>();
                    foreach (int f in bounded)
                    {
                        var keysF = bornKeys[f].IsDefaultOrEmpty ? [new SubKey(bornAs, f)] : bornKeys[f];
                        if (keyCount is null)
                        {
                            keyCount = [];
                            for (int k = 0; k < resultSubs.Length; k++)
                                foreach (var key in bornKeys[k].IsDefaultOrEmpty ? [new SubKey(bornAs, k)] : bornKeys[k])
                                    keyCount[key] = keyCount.GetValueOrDefault(key) + 1;
                        }
                        bool shared = keysF.Any(k => keyCount[k] > 1);
                        foreach (var key in keysF)
                            links.Add(new ParentLink(key, DerivationKind.Between, derivs[f], shared));
                    }
                    derivs[at] = Derivation.From(links);
                }
            }
        }

        for (int i = 0; i < resultSubs.Length; i++)
        {
            var sub = resultSubs[i];
            var credit = credits[i];
            var derived = derivs[i];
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
            var keys = bornKeys[i];
            if (!keys.IsDefaultOrEmpty && !(keys.Length == 1 && keys[0] == new SubKey(bornAs, i)))
            {
                born ??= NewBorn(resultSubs.Length);
                if ((born[i] = keys.Length == 1 ? bornPacker.Pack(keys[0]) : BornElse) == BornElse)
                    (bornElse ??= [])[i] = keys;
            }
        }
        if (copied is not null)
            bornAs.Copying(new MirrorCopies(BornBits.Of(copied), copied.Length, KeysApart.Of(copiedApart), ancestors, copiedDerived, copiedPacker.Paths));
        var starts = (StartOf(1), StartOf(2), StartOf(3));
        // Where every sub-shape keeps the same beside its credit (all unrecorded, all from a shape with no record) and all are
        // the step's own, one field says so
        if (held && born is null && entries.All(e => e.Set is null) && entries.Select(e => e.Tail).Distinct().Count() == 1)
            return new Lineage(step, ancestors, uniform: consumeAll, null, result, null, null, consumeAll ? [] : Gapped(), starts,
                               everyTail: entries[0].Tail, bornAs: bornAs);
        return new Lineage(step, ancestors, uniform: consumeAll, null, result, held ? entries : null, null, consumeAll ? [] : Gapped(), starts,
                           born: born, bornElse: bornElse, bornAs: bornAs, paths: bornPacker.Paths);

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
        // A source split into several pieces here refines each piece's keys by a mark of its own (decision 32716, round 4), so
        // the pieces are told apart from here on, through every step that keeps them
        ImmutableArray<SubKey> BornKeys(Named? named, Credit? carriedFrom, int at)
        {
            if (rule == CreditRule.CopyAll)
                return default;
            if (named is { AnySame: true } list)
            {
                // Nearly always one, kept or rebuilt as one: its keys as they are
                if (list.Count == 1 && !(list.First.Sub.Type != ShapeType.Solid && images is not null && images.TryGetValue(list.First.Sub, out int one) && one > 1))
                    return Keys(list.First.Credit);
                CopyPath? piece = null;
                var all = new List<SubKey>();
                int sameCount = 0;
                Credit? onlySame = null;
                for (int n = 0; n < list.Count; n++)
                {
                    var s = list[n];
                    if (!s.Same)
                        continue;
                    sameCount++;
                    onlySame = s.Credit;
                    // A solid's pieces aren't told apart: what is derived from, and asked about, is vertices, edges and faces
                    bool split = s.Sub.Type != ShapeType.Solid && images is not null && images.TryGetValue(s.Sub, out int count) && count > 1;
                    if (split)
                        piece ??= CopyPath.Then(null, Mark.PieceOf(bornAs, at));
                    foreach (var key in Keys(s.Credit))
                    {
                        var k = split ? key.Then(piece) : key;
                        if (!all.Contains(k))
                            all.Add(k);
                    }
                }
                return sameCount == 1 && piece is null ? Keys(onlySame!) : [.. all];
            }
            return carriedFrom is null ? default : Keys(carriedFrom);
        }

        static ImmutableArray<SubKey> Keys(Credit credit) => credit.Born.IsDefault
            ? throw new InvalidOperationException("A lineage was worked out from credits read without their keys.")
            : credit.Born;

        void AddSource(Shape key, Source source)
        {
            ref var list = ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(sources, key, out bool had);
            if (!had)
                list = new Named(source);
            else if (!list.Has(source.Sub))
                list.Add(source);
        }

        // How a result sub-shape was derived: kept or rebuilt from what the step didn't consume, it is the same sub-shape and
        // keeps its derivation; a copy, from what it copies; else from every input sub-shape that named it, or unrecorded
        Derivation? DerivationOf(Shape sub, Named? maybe)
        {
            if (maybe is not { } named)
                return unrecorded;
            if (rule != CreditRule.CopyAll && named.AnySame)
            {
                if (named.Count == 1)
                    return named.First.Credit.Derived;
                return Derivations.Merged([.. named.All.Where(s => s.Same).Select(s => s.Credit)]);
            }
            if (named.AnyUnknown)
                return unknownDerivation;
            // A copy: worked out from its key when asked, from what MirrorCopies says it copies
            if (rule == CreditRule.CopyAll && named.AnySame)
                return null;
            // Where faces or edges of two inputs meet (a Boolean's section edge, from a face of each): an intersection. Not
            // where the step consumed what it joins (a loft's edge between its sections' corners) or copies it
            bool twoInputs = false;
            for (int n = 1; n < named.Count; n++)
                twoInputs |= named[n].Operand != named.First.Operand;
            bool meet = rule is CreditRule.Carry or CreditRule.ConsumeBrought && sub.Type is ShapeType.Edge or ShapeType.Vertex && twoInputs;
            var links = ImmutableArray.CreateBuilder<ParentLink>(named.Count);
            for (int n = 0; n < named.Count; n++)
            {
                var s = named[n];
                if (rule == CreditRule.CopyAll && !s.Same)
                    continue;
                var kind = s.Sub.Type == sub.Type ? DerivationKind.OfItsKind : meet ? DerivationKind.Intersection : DerivationKind.OfAnotherKind;
                if (s.Credit.Born.IsDefault)
                    throw new InvalidOperationException("A lineage was worked out from credits read without their keys.");
                if (s.Credit.Born.IsEmpty)
                    return unknownDerivation;
                foreach (var key in s.Credit.Born)
                {
                    var link = new ParentLink(key, kind, s.Credit.Derived, s.Credit.Shared);
                    if (!links.Contains(link))
                        links.Add(link);
                }
            }
            if (links.Count == 0)
                return unrecorded;
            // Equal derivations made by one operation are kept once: two sub-shapes made from the same parents alike (rare
            // on the chains measured, so this saves little, but costs nothing where there are none)
            var made = Derivation.From(links.ToImmutable());
            interned ??= new Dictionary<Derivation, Derivation>(Derivation.SameParents);
            return interned.TryGetValue(made, out var had) ? had : interned[made] = made;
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

    // The input sub-shapes that named a result sub-shape: nearly always one, held inline, so a step's lineage builds no list
    // for each of its sub-shapes (decision 32718)
    private struct Named(Source first)
    {
        public readonly Source First = first;
        private List<Source>? _more;

        public readonly int Count => _more is null ? 1 : 1 + _more.Count;

        public readonly Source this[int i] => i == 0 ? First : _more![i - 1];

        public readonly IEnumerable<Source> All => _more is null ? [First] : [First, .. _more];

        public readonly bool AnySame
        {
            get
            {
                for (int i = 0; i < Count; i++)
                    if (this[i].Same)
                        return true;
                return false;
            }
        }

        public readonly bool AnyUnknown
        {
            get
            {
                for (int i = 0; i < Count; i++)
                    if (this[i].Unknown)
                        return true;
                return false;
            }
        }

        public readonly bool Has(Shape sub)
        {
            for (int i = 0; i < Count; i++)
                if (this[i].Sub.IsSame(sub))
                    return true;
            return false;
        }

        public void Add(Source source) => (_more ??= new List<Source>(1)).Add(source);
    }

    // Where each sub-shape was first, packed into as few bits an entry as this lineage's keys need: the place of the key's
    // step among the ancestors and its index, as one number, with the two sentinels below them. A part's history keeps one
    // of these a step, so an int an entry was most of what derivation cost (decision 32718)
    // Packs a key as one number against a lineage's ancestors (its step's place among them, its index) and a table of the
    // paths its keys are refined by (moves, splits: decision 32716, round 4), the path's place in the table times the number
    // of ancestors added to the step's: BornElse where it doesn't fit
    private sealed class KeyPacker(ImmutableArray<HistoryStep> ancestors)
    {
        private Dictionary<HistoryStep, int>? _ordinals;
        private readonly List<CopyPath?> _paths = [null];
        private Dictionary<CopyPath, int>? _pathAt;

        public int Pack(SubKey key)
        {
            if (_ordinals is null)
            {
                _ordinals = new Dictionary<HistoryStep, int>(ReferenceEqualityComparer.Instance);
                for (int k = 0; k < ancestors.Length; k++)
                    _ordinals.TryAdd(ancestors[k], k);
            }
            if (key.Index is < 0 or > IndexMask || !_ordinals.TryGetValue(key.Step, out int ordinal))
                return BornElse;
            int path = 0;
            if (key.Path is { } p && !(_pathAt ??= []).TryGetValue(p, out path))
            {
                path = _paths.Count;
                _paths.Add(p);
                _pathAt[p] = path;
            }
            long combined = (long)path * ancestors.Length + ordinal;
            return combined > OrdinalMax ? BornElse : (int)combined << IndexBits | key.Index;
        }

        // The paths the packed keys name, by place; null where none was refined
        public CopyPath?[]? Paths => _paths.Count == 1 ? null : [.. _paths];

        public static SubKey Unpack(int v, ImmutableArray<HistoryStep> ancestors, CopyPath?[]? paths)
        {
            int combined = v >> IndexBits;
            return new SubKey(ancestors[combined % ancestors.Length], v & IndexMask, paths?[combined / ancestors.Length]);
        }
    }

    // The keys of the few sub-shapes whose keys can't be packed (merged from several, or first had by a step not among the
    // ancestors), by place: two sorted arrays, as a dictionary's buckets cost more than the keys (decision 32718)
    private sealed class KeysApart(int[] places, ImmutableArray<SubKey>[] keys)
    {
        public static KeysApart? Of(Dictionary<int, ImmutableArray<SubKey>>? apart)
        {
            if (apart is null)
                return null;
            var places = apart.Keys.Order().ToArray();
            return new KeysApart(places, [.. places.Select(p => apart[p])]);
        }

        public ImmutableArray<SubKey> this[int place] =>
            Array.BinarySearch(places, place) is var at and >= 0 ? keys[at] : throw new KeyNotFoundException("A sub-shape's keys kept apart are missing.");
    }

    private readonly struct BornBits
    {
        private readonly ulong[]? _bits;

        // Whether it holds anything (a default one, for a lineage whose sub-shapes all start here, doesn't)
        public bool Any => _bits is not null;
        private readonly int _width;
        private readonly int _stride;

        private BornBits(ulong[] bits, int width, int stride)
        {
            _bits = bits;
            _width = width;
            _stride = stride;
        }

        public static BornBits Of(int[] born)
        {
            int maxIndex = 0, maxOrdinal = 0;
            foreach (var v in born)
                if (v >= 0)
                {
                    maxIndex = Math.Max(maxIndex, v & IndexMask);
                    maxOrdinal = Math.Max(maxOrdinal, v >> IndexBits);
                }
            int stride = maxIndex + 1;
            long largest = 2 + (long)maxOrdinal * stride + maxIndex;
            int width = Math.Max(1, 64 - System.Numerics.BitOperations.LeadingZeroCount((ulong)largest));
            var bits = new ulong[(born.Length * (long)width + 63) / 64];
            for (int i = 0; i < born.Length; i++)
            {
                int v = born[i];
                ulong code = v == BornHere ? 0UL : v == BornElse ? 1UL : 2UL + (ulong)(v >> IndexBits) * (ulong)stride + (ulong)(v & IndexMask);
                long at = (long)i * width;
                int word = (int)(at >> 6), shift = (int)(at & 63);
                bits[word] |= code << shift;
                if (shift + width > 64)
                    bits[word + 1] |= code >> (64 - shift);
            }
            return new BornBits(bits, width, stride);
        }

        public int At(int at)
        {
            long bit = (long)at * _width;
            int word = (int)(bit >> 6), shift = (int)(bit & 63);
            ulong code = _bits![word] >> shift;
            if (shift + _width > 64)
                code |= _bits[word + 1] << (64 - shift);
            code &= _width == 64 ? ulong.MaxValue : (1UL << _width) - 1;
            if (code == 0)
                return BornHere;
            if (code == 1)
                return BornElse;
            long packed = (long)code - 2;
            return (int)(packed / _stride) << IndexBits | (int)(packed % _stride);
        }
    }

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
    /// <param name="path">The refinement of every sub-shape's key the object had, and, for a transformation that makes a copy
    /// to be used beside the original (a mirror, a scale, a turn), a move's mark after it (decision 32716, round 4).</param>
    public Lineage Through(ModelHistory record, Shape before, Func<Shape, Shape> back, Shape result, CopyPath? path = null)
    {
        // What it makes is keyed apart from what the step's first result had, by a step of its own
        var bornAs = new HistoryStep(Step.Name, Step);
        if (UnrecordedAll is not null)
            return AllUnknown(Step, Ancestors, Gaps, result, bornAs);
        var keyed = new ModelHistory([before]).Merge(record);
        var read = Reader(withKeys: true);
        // A sub-shape that came from itself, as this step placed it, came from its image too: Trace asked of the object
        // after (a mirror's, a scale's, a clean's) finds it there, as Trace asked of the object before finds it as it was
        return Of(Step, Ancestors, keyed, result, s =>
        {
            var key = back(s);
            var credit = read(key).Refined(path);
            return credit.Origins.Any(o => o.IsSame(key)) ? credit.AlsoItsImage() : credit;
        }, CreditRule.Carry, Gaps, bornAs: bornAs);
    }
}
