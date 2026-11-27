using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// How a sub-shape was derived from one of its parents (<see cref="ModelShape.ParentsOf{T}(T, ModelShape, DerivationKind?)"/>):
/// told by the kinds of shape on each side and by which inputs the parents came from, never by the geometry.
/// </summary>
public enum DerivationKind
{
    /// <summary>
    /// From a sub-shape of its own kind: a face offset from a face (a shell's inner wall from its outer wall, a solid's
    /// offset), a sweep's or taper's far edge from its profile edge, an extrusion's far cap from its profile face, a copy in
    /// a mirror or a pattern.
    /// </summary>
    OfItsKind,

    /// <summary>
    /// From a sub-shape of another kind: a fillet's or chamfer's face from the edge it rounded, an extrusion's, revolution's
    /// or sweep's side face from its profile edge, an edge along the extrusion from a profile's vertex.
    /// </summary>
    OfAnotherKind,

    /// <summary>
    /// Where sub-shapes of two inputs meet: an edge a Boolean made where a face of each operand meets, from those two faces,
    /// or a vertex where an edge of one meets a face of the other. Each such parent is linked so.
    /// </summary>
    Intersection,

    /// <summary>
    /// Between a face a step made and a face it kept: an edge a fillet, chamfer, draft, offset or shell made and named
    /// nowhere, bounding exactly those two (a fillet's spring edge, between the round and the face beside it), from both.
    /// Read from which faces the edge bounds, not the geometry (decision 32717).
    /// </summary>
    Between,
}

/// <summary>
/// A sub-shape where the step that first had it placed it: the step, and its place among the step's result's tracked
/// sub-shapes (vertices, then edges, faces and solids, as <see cref="ModelHistory.TrackedSubshapes"/> enumerates them). A
/// key holds no shape, so a derivation naming it can't keep the geometry alive (decision 32716).
/// </summary>
internal readonly record struct SubKey(HistoryStep Step, int Index);

/// <summary>
/// Which of several sub-shapes sharing a key a parent was (decision 32716, round 3): pieces of one edge split by a cut, or the
/// same edge in two moved copies joined. The lineage it stood in (named by the step its own sub-shapes are keyed by, and which
/// copy of a pattern) and its place there. Kept only for such a parent, so a question asked of that lineage (the deriving
/// step's input, or it moved) tells the pieces or copies apart; asked of any other, the answer is loud.
/// </summary>
internal sealed record Occurrence(HistoryStep Lineage, int Ordinal, int Position);

/// <summary>
/// One parent of a derived sub-shape: where it was first, how the sub-shape came from it, how it was derived itself, and,
/// where its key was shared with another sub-shape where it stood, which of them it was.
/// </summary>
internal readonly record struct ParentLink(SubKey Key, DerivationKind Kind, Derivation? Up, Occurrence? At = null);

/// <summary>
/// How a sub-shape was derived (K-26): the sub-shapes its operation made it from, each with how, or that the operation
/// didn't say. Immutable and shared: a sub-shape carried on by later steps, trimmed or moved, keeps the same one, and a
/// sub-shape derived from it links to it, so what it came from can be followed back through steps whose results are gone.
/// </summary>
/// <remarks>
/// <para>
/// Only for sub-shapes that are new: a sub-shape kept, trimmed or split by a step is the same sub-shape, and keeps its
/// maker, its origins and its derivation. One a step made from nothing derived from nothing (a primitive's) has none.
/// </para>
/// <para>
/// Kept small, as a part holds one for each derived sub-shape it has and has had (decision 32716): one or two parents
/// inline, as nearly all have; an unrecorded one is shared by every sub-shape of its step.
/// </para>
/// </remarks>
internal abstract class Derivation
{
    /// <summary>Compares derivations by their parents, each the same key, kind and derivation above, in order.</summary>
    public static IEqualityComparer<Derivation> SameParents { get; } = new ParentsComparer();

    private sealed class ParentsComparer : IEqualityComparer<Derivation>
    {
        public bool Equals(Derivation? x, Derivation? y) =>
            ReferenceEquals(x, y) || (x is not null && y is not null && x.IsRecorded && y.IsRecorded && x.Parents.SequenceEqual(y.Parents));

        public int GetHashCode(Derivation d)
        {
            if (!d.IsRecorded)
                return System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(d);
            var hash = new HashCode();
            foreach (var p in d.Parents)
                hash.Add(p);
            return hash.ToHashCode();
        }
    }

    /// <summary>A sub-shape made from these parents (one at least).</summary>
    public static Derivation From(IReadOnlyList<ParentLink> parents) => parents.Count switch
    {
        1 => parents[0].At is null ? new One(parents[0]) : new OneAt(parents[0]),
        2 => parents[0].At is null && parents[1].At is null ? new Two(parents[0], parents[1]) : new TwoAt(parents[0], parents[1]),
        _ => new Many([.. parents]),
    };

    /// <summary>
    /// A sub-shape of <paramref name="at"/>'s result that it made from what it was given without saying from what (a
    /// fillet's new edges, the faces of a loft): it may have been derived from anything made by one of
    /// <paramref name="ancestors"/> before it. One for all such sub-shapes of a step.
    /// </summary>
    public static Derivation Unrecorded(HistoryStep at, ImmutableArray<HistoryStep> ancestors) => new Unsaid(at, ancestors);

    /// <summary>
    /// A sub-shape that came from a shape with no record, which <paramref name="at"/> took in: what it was derived from is
    /// unknown, and might be anything made before.
    /// </summary>
    public static Derivation Unknown(HistoryStep at, ImmutableArray<HistoryStep> ancestors) => new UnsaidGiven(at, ancestors);

    /// <summary>The parents, each once, in the order the operation's record named them; empty where unrecorded.</summary>
    public abstract ImmutableArray<ParentLink> Parents { get; }

    /// <summary>The step that didn't say what it made this from, or null where it did.</summary>
    public virtual HistoryStep? UnrecordedAt => null;

    /// <summary>Whether it is unrecorded because the step was given a shape with no record, rather than because it said nothing.</summary>
    public virtual bool UnknownInput => false;

    /// <summary>Whether what it was derived from is known.</summary>
    public bool IsRecorded => UnrecordedAt is null;

    /// <summary>
    /// Whether this unrecorded derivation might hide one from a sub-shape first had by <paramref name="born"/>: that step
    /// came before the one that didn't say, and may be among what it was made through. Erring loud: a step made earlier
    /// on another branch may be taken for one before it.
    /// </summary>
    public virtual bool MightHide(HistoryStep born) => false;

    /// <summary>
    /// The derivation of a sub-shape merged from several, or carried from several at once: their parents, each once, and
    /// unrecorded where any of them is (the first such).
    /// </summary>
    public static Derivation? Merged(IEnumerable<Derivation?> derivations)
    {
        Derivation? only = null;
        var parents = new List<ParentLink>();
        Derivation? unrecorded = null;
        int count = 0;
        foreach (var d in derivations)
        {
            if (d is null || ReferenceEquals(d, only))
                continue;
            count++;
            only ??= d;
            if (!d.IsRecorded)
                unrecorded ??= d;
            foreach (var p in d.Parents)
                if (!parents.Contains(p))
                    parents.Add(p);
        }
        if (count <= 1)
            return only;
        return unrecorded ?? From(parents);
    }

    private sealed class One(ParentLink parent) : Derivation
    {
        // Held as fields, not as the link, so the derivation is one small object
        private readonly HistoryStep _step = parent.Key.Step;
        private readonly int _index = parent.Key.Index;
        private readonly DerivationKind _kind = parent.Kind;
        private readonly Derivation? _up = parent.Up;

        public override ImmutableArray<ParentLink> Parents => [new(new(_step, _index), _kind, _up)];
    }

    private sealed class Two(ParentLink a, ParentLink b) : Derivation
    {
        // Each index with its kind in its top two bits, so the pair fits a smaller object
        private readonly HistoryStep _stepA = a.Key.Step, _stepB = b.Key.Step;
        private readonly int _packedA = Pack(a), _packedB = Pack(b);
        private readonly Derivation? _upA = a.Up, _upB = b.Up;

        private static int Pack(ParentLink link) => link.Key.Index is >= 0 and < 1 << 29
            ? link.Key.Index | (int)link.Kind << 29
            : throw new InvalidOperationException("A derivation's parent is past the indexes it can hold.");

        private static ParentLink Unpack(HistoryStep step, int packed, Derivation? up) =>
            new(new(step, packed & ((1 << 29) - 1)), (DerivationKind)(packed >>> 29), up);

        public override ImmutableArray<ParentLink> Parents => [Unpack(_stepA, _packedA, _upA), Unpack(_stepB, _packedB, _upB)];
    }

    // One or two parents of which one or both were among several sharing a key where they stood: each with where, inline, so a
    // link to a piece or a copy costs a field or two more than one to the only one (decision 32718)
    private sealed class OneAt(ParentLink parent) : Derivation
    {
        private readonly HistoryStep _step = parent.Key.Step;
        private readonly int _index = parent.Key.Index;
        private readonly DerivationKind _kind = parent.Kind;
        private readonly Derivation? _up = parent.Up;
        private readonly HistoryStep _in = parent.At!.Lineage;
        private readonly int _ordinal = parent.At!.Ordinal, _position = parent.At!.Position;

        public override ImmutableArray<ParentLink> Parents => [new(new(_step, _index), _kind, _up, new Occurrence(_in, _ordinal, _position))];
    }

    private sealed class TwoAt(ParentLink a, ParentLink b) : Derivation
    {
        private readonly HistoryStep _stepA = a.Key.Step, _stepB = b.Key.Step;
        private readonly int _indexA = a.Key.Index, _indexB = b.Key.Index;
        private readonly DerivationKind _kindA = a.Kind, _kindB = b.Kind;
        private readonly Derivation? _upA = a.Up, _upB = b.Up;
        // Where each stood, where it was one of several; a null lineage for one that wasn't
        private readonly HistoryStep? _inA = a.At?.Lineage, _inB = b.At?.Lineage;
        private readonly int _ordinalA = a.At?.Ordinal ?? 0, _positionA = a.At?.Position ?? 0, _ordinalB = b.At?.Ordinal ?? 0, _positionB = b.At?.Position ?? 0;

        public override ImmutableArray<ParentLink> Parents =>
        [
            new(new(_stepA, _indexA), _kindA, _upA, _inA is null ? null : new Occurrence(_inA, _ordinalA, _positionA)),
            new(new(_stepB, _indexB), _kindB, _upB, _inB is null ? null : new Occurrence(_inB, _ordinalB, _positionB)),
        ];
    }

    private sealed class Many(ParentLink[] parents) : Derivation
    {
        public override ImmutableArray<ParentLink> Parents => [.. parents];
    }

    // What a step didn't say: the step, and which steps may have come before it, as a mask of their serials (a step made
    // before it whose bit isn't set wasn't among what it was made through), so the steps aren't held
    private class Unsaid : Derivation
    {
        private readonly HistoryStep _at;
        private readonly ulong _before;

        public Unsaid(HistoryStep at, ImmutableArray<HistoryStep> ancestors)
        {
            _at = at;
            foreach (var step in ancestors)
                _before |= Bit(step);
        }

        private static ulong Bit(HistoryStep step) => 1UL << (int)(step.Serial & 63);

        public override ImmutableArray<ParentLink> Parents => [];

        public override HistoryStep? UnrecordedAt => _at;

        public override bool UnknownInput => false;

        public override bool MightHide(HistoryStep born)
        {
            // A later part of a step (a clean's, a mirror's) is judged as the step it is part of
            var root = born.Root;
            return !ReferenceEquals(root, _at.Root) && root.Serial < _at.Serial && (_before & Bit(root)) != 0;
        }
    }

    // What a step given a shape with no record didn't say
    private sealed class UnsaidGiven(HistoryStep at, ImmutableArray<HistoryStep> ancestors) : Unsaid(at, ancestors)
    {
        public override bool UnknownInput => true;
    }
}

internal abstract class CopySource
{
    /// <summary>Where what the copy keyed by <paramref name="index"/> copies was first, and how that was derived; null where it copies nothing.</summary>
    public abstract (ImmutableArray<SubKey> Born, Derivation? Derived)? Of(int index);
}

/// <summary>How a sub-shape was derived, read from its credit or its key: a copy's is worked out from what it copies.</summary>
internal static class Derivations
{
    /// <summary>The derivation of a sub-shape credited so: the one kept, else, for a copy, from what it copies.</summary>
    public static Derivation? Of(Credit credit) => credit.Derived ?? (credit.Born.IsDefaultOrEmpty ? null : FromKeys(credit.Born));

    /// <summary>The parent's own derivation: the one linked, else, for a copy, from what it copies.</summary>
    public static Derivation? Up(ParentLink parent) => parent.Up ?? Copy(parent.Key);

    /// <summary>
    /// The derivation of a sub-shape carried from several, or merged from several: kept as it was where there is one, so a
    /// copy's stays worked out when read, and else each worked out and merged.
    /// </summary>
    public static Derivation? Merged(IReadOnlyList<Credit> credits) =>
        credits.Count == 1 ? credits[0].Derived : Derivation.Merged(credits.Select(Of));

    private static Derivation? FromKeys(ImmutableArray<SubKey> born)
    {
        if (born.Length == 1)
            return Copy(born[0]);
        return Derivation.Merged(born.Select(Copy));
    }

    // A copy's derivation: from each key of what it copies, of its own kind, linked to how that was derived
    private static Derivation? Copy(SubKey key)
    {
        if (key.Step.Copies?.Of(key.Index) is not { } source || source.Born.IsDefaultOrEmpty)
            return null;
        var links = new List<ParentLink>(source.Born.Length);
        foreach (var from in source.Born)
            links.Add(new ParentLink(from, DerivationKind.OfItsKind, source.Derived));
        return Derivation.From(links);
    }
}
