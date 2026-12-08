// New in Kerf (Swarf's request 70, its BREP part; decisions 2693 to 2699): what a BREP read may make or walk where its data's
// references, not its size, set the cost. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Numerics;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Brep;

/// <summary>
/// What one BREP read (<c>Kerf.Exchange.Brep.Read</c>) may still make and walk: the items its table of placements makes
/// (decision 2693), the steps of its walks whose length the data's references set, not its size (decision 2694): the
/// check of every sub-shape's placement for a scale, the curves of an edge compared as each is added, and the finishing
/// of version-1 faces; and the sub-shapes its table of shapes lists (decision 2687). Each is counted before the work it
/// bounds, as an upper bound of it, and past its limit the read is refused with <see cref="ReadLimitExceededException"/>;
/// each charge hears the cancellation. In force for one read (<see cref="Enter(long, long, long)"/>), on the flow that reads; the readers
/// take it when they start, and a read outside it (the engine's own, Draw's) is unbounded and unchecked, as OCCT's. It
/// also keeps what the readers would write to the console (<see cref="Say"/>, decision 2690). A read is one flow, so
/// nothing here is shared between threads.
/// </summary>
internal sealed class BrepReadBudget
{
    private static readonly ContextKey<BrepReadBudget?> Key = new("BREP.ReadBudget", null);

    /// <summary>
    /// How far from a turn, times a scale, an elementary placement may be (decision 2698): OCCT writes 15 significant
    /// digits, and its data departs by at most 1.33e-15; ten digits depart by about 1e-10.
    /// </summary>
    public const double RigidTolerance = 1e-9;

    // The most notes kept (Say): a reader says a line at most once a table, so a few
    private const int MostNotes = 16;

    // What the counts need of each chain met, by its first node
    private readonly Dictionary<object, ChainSums> _chains = new(ReferenceEqualityComparer.Instance);

    // What a version-1 face's finishing walks below each wire (or other shape the walk enters), by TShape
    private readonly Dictionary<TShape, FaceSums> _faceWalks = new(ReferenceEqualityComparer.Instance);

    private readonly List<string> _notes = [];

    private long _placementItems;
    private long _walkSteps;
    private long _subShapes;

    private BrepReadBudget(Bound placementItems, Bound walkSteps, Bound subShapes)
    {
        PlacementItemsBound = placementItems;
        WalkStepsBound = walkSteps;
        SubShapesBound = subShapes;
    }

    /// <summary>
    /// One of the counts' limits (decision 2688): the most it may reach, and where that figure comes from, as the refusal
    /// names it: a read's own limit (<c>ReadLimits.MaxTraversalSteps</c>), or what is left of a budget shared between reads.
    /// </summary>
    /// <param name="Limit">The most the count may reach.</param>
    /// <param name="Name">The limit's name, as a caller sets it (<c>ReadLimits.MaxTraversalSteps</c>, <c>BrepBudget.TraversalSteps</c>).</param>
    /// <param name="Shared">Whether it is what is left of a budget shared between reads, rather than the read's own limit.</param>
    public readonly record struct Bound(long Limit, string Name, bool Shared)
    {
        // "more than the limit of 5 (ReadLimits.MaxTraversalSteps)", or "more than the 5 left of the budget the read shares
        // with others (BrepBudget.TraversalSteps)"
        internal string Words() => Shared
            ? FormattableString.Invariant($"more than the {Limit} left of the budget the read shares with others ({Name})")
            : FormattableString.Invariant($"more than the limit of {Limit} ({Name})");
    }

    /// <summary>The counts a read keeps, by the limit each passes (decision 2688).</summary>
    public enum Count
    {
        /// <summary>The placement items (decision 2693).</summary>
        PlacementItems,

        /// <summary>The walk steps (decision 2694).</summary>
        WalkSteps,

        /// <summary>The sub-shapes the table of shapes lists (decision 2687).</summary>
        SubShapes,
    }

    /// <summary>The bound of the placement items the table may make.</summary>
    public Bound PlacementItemsBound { get; }

    /// <summary>The bound of the steps the read's walks may take.</summary>
    public Bound WalkStepsBound { get; }

    /// <summary>The bound of the sub-shapes the table of shapes may list.</summary>
    public Bound SubShapesBound { get; }

    /// <summary>The most placement items the table may make (<c>ReadLimits.MaxPlacementItems</c>).</summary>
    public long MaxPlacementItems => PlacementItemsBound.Limit;

    /// <summary>The most steps the read's walks may take (<c>ReadLimits.MaxTraversalSteps</c>).</summary>
    public long MaxWalkSteps => WalkStepsBound.Limit;

    /// <summary>The most sub-shapes the table of shapes may list (<c>ReadLimits.MaxSubShapes</c>).</summary>
    public long MaxSubShapes => SubShapesBound.Limit;

    /// <summary>The placement items charged so far; a refused charge isn't kept, so never more than the limit.</summary>
    public long PlacementItems => _placementItems;

    /// <summary>The walk steps charged so far; a refused charge isn't kept, so never more than the limit.</summary>
    public long WalkSteps => _walkSteps;

    /// <summary>The sub-shapes charged so far, each built; a refused one isn't kept, so never more than the limit.</summary>
    public long SubShapes => _subShapes;

    /// <summary>The count whose limit refused the read, or null where none has.</summary>
    public Count? Exceeded { get; private set; }

    /// <summary>What the readers said where OCCT writes to the console, in order (<see cref="Say"/>).</summary>
    public IReadOnlyList<string> Notes => _notes;

    /// <summary>The budget of the read in progress on this flow, or null outside one.</summary>
    public static BrepReadBudget? Current => Key.Value;

    /// <summary>A budget for the read that runs until the scope is disposed, its limits the read's own.</summary>
    public static OperationContext.Scope Enter(long maxPlacementItems, long maxWalkSteps, long maxSubShapes = long.MaxValue)
        => Enter(new Bound(maxPlacementItems, "ReadLimits.MaxPlacementItems", false), new Bound(maxWalkSteps, "ReadLimits.MaxTraversalSteps", false),
                 new Bound(maxSubShapes, "ReadLimits.MaxSubShapes", false));

    /// <summary>A budget for the read that runs until the scope is disposed, with these bounds.</summary>
    public static OperationContext.Scope Enter(Bound placementItems, Bound walkSteps, Bound subShapes)
        => OperationContext.Begin(Key, new BrepReadBudget(placementItems, walkSteps, subShapes));

    /// <summary>
    /// A line a reader says where OCCT writes it to the console ("Not a TShape table"): kept by the read in progress on
    /// this flow, which gives it in its failure (decision 2690); outside one (Draw's reads), written to the console, as
    /// OCCT does.
    /// </summary>
    public static void Say(string line)
    {
        if (Current is { } budget)
        {
            if (budget._notes.Count < MostNotes)
            {
                budget._notes.Add(line);
            }
        }
        else
        {
            Console.Out.Write(line + "\n");
        }
    }

    /// <summary>The reason of decision 2694's first charge: the check of every placement for a scale.</summary>
    public const string ScaleWalk = "to check every sub-shape's placement for a scale, each sub-shape at every place it is used and each item of its placement composed there";

    /// <summary>The reason of decision 2694's second charge: an edge's curves compared as each is added.</summary>
    public const string CurveWalk = "to add each curve of an edge to it, comparing it with the edge's curves already read";

    /// <summary>The reason of decision 2694's third charge: version-1 faces finished.</summary>
    public const string FaceWalk = "to finish the faces of version-1 data, each face's edge uses against their edges' curves, every face the data holds, used or not";

    /// <summary>
    /// Charges the placement items the table makes: before an elementary placement, one; before a product of a placement
    /// to a power with the placement read so far, the product's (<see cref="ProductCost"/>), each item made weighed by its
    /// power's bits (decision 2699); before a placement is numbered, its items, which its hash reads.
    /// </summary>
    /// <exception cref="ReadLimitExceededException">The table makes more than the limit.</exception>
    /// <exception cref="OperationCanceledException">The read was cancelled.</exception>
    public void ChargePlacementItems(long items)
    {
        Cancellation.ThrowIfRequested();
        long counted = Add(_placementItems, items);
        if (counted > MaxPlacementItems)
        {
            // the refused charge isn't kept: PlacementItems stays what the read made (decision 2688)
            Exceeded = Count.PlacementItems;
            throw new ReadLimitExceededException(FormattableString.Invariant(
                    $"The BREP data's table of placements makes at least {counted} placement items (each item of every placement it builds, and of the products and powers it builds them from), {PlacementItemsBound.Words()}. A real shape's placements are a few items each; data this small that makes so many may be made to fill memory. A real shape this large can be read with a higher limit."),
                counted, MaxPlacementItems);
        }

        _placementItems = counted;
    }

    /// <summary>
    /// What making an item to <paramref name="power"/> costs, in items of power one (decision 2699): its power's bit
    /// length, as <c>Transform3D.Power</c> works out its datum's transformation by squaring, a round for each bit; 1 for
    /// a power of one either way, so data whose powers are all one is counted as it was; 0 for none.
    /// </summary>
    public static int Cost(long power) => power == 0 ? 0 : 64 - BitOperations.LeadingZeroCount((ulong)(power < 0 ? -power : power));

    /// <summary>
    /// What making <c>factor.Powered(power) * right</c> costs, at most, in items of power one, each item made weighed by
    /// its power's bits (<see cref="Cost"/>): the power's items (a chain of more than one item to a power p is p products,
    /// each of one block of the chain as <c>ProductMemo</c> keeps the rest, until a block is longer than the products'
    /// recursion and the whole is copied each time), its inverse's, the product's copy of <paramref name="right"/>, and
    /// where a datum meets itself, the item it makes, once at each join. Refuses, before anything is made, a factor of one
    /// item whose power times its item's, or that added to the item it meets, passes what an item holds: worked out in 64
    /// bits, where the engine would multiply or add them in 32.
    /// </summary>
    /// <exception cref="BrepDataRefusedException">An item would be made to a power past what it holds.</exception>
    public static long ProductCost(in Placement factor, int power, in Placement right, int index, int factorIndex)
    {
        ChainSums f = Sums(factor), r = Sums(right);
        if (f.Items == 0)
        {
            return r.Weight;
        }

        if (f.Items == 1)
        {
            // a placement of one item to a power is one item, to the power times its own
            long made = (long)factor.FirstPower() * power;
            if (made is > int.MaxValue or < -int.MaxValue)
            {
                throw PowerRefused(index, made, FormattableString.Invariant($"raises placement {factorIndex} to the power {power}, making an item to the power {made}"));
            }

            long cost = Add(Cost(made), r.Weight);
            if (made != 0 && ReferenceEquals(r.Last, f.First))
            {
                // the last item of the right meets it and the two are made one
                long merged = made + r.LastPower;
                if (merged is > int.MaxValue or < -int.MaxValue)
                {
                    throw PowerRefused(index, merged, FormattableString.Invariant($"meets the same datum to the power {r.LastPower} in multiplying by placement {factorIndex} to the power {power}, making an item to the power {merged}"));
                }

                cost = Add(cost, Cost(merged));
            }

            return cost;
        }

        long p = Math.Abs((long)power);
        long powered = f.Items > 64 ? Mul(Mul(f.Weight, p), p + 1) / 2 : Mul(f.Weight, p);
        long several = Add(Add(powered, power < 0 ? f.Weight : 0), r.Weight);
        if (ReferenceEquals(f.First, f.Last) || ReferenceEquals(r.Last, power < 0 ? f.Last : f.First))
        {
            // a datum meets itself at a join: one item there, its power at most the powers' sum, which the engine checks
            // in making it; at most p joins, and the product's
            long bound = Math.Min(Add(Mul(p, f.AbsSum), r.AbsSum), int.MaxValue);
            several = Add(several, Mul(p + 1, Cost(bound)));
        }

        return several;
    }

    /// <summary>
    /// The refusal of placement <paramref name="index"/> of the table, whose product made an item to a power past what an
    /// item holds (decision 2699).
    /// </summary>
    public static BrepDataRefusedException PowerRefused(int index, long power, string how)
        => new(FormattableString.Invariant(
                $"The BREP data's placement {index} {how}, past the {int.MaxValue} either way that an item holds (as in OCCT, 32 bits). OCCT would wrap it without a word, placing the shapes as the data doesn't say; no writer writes such a power, as none can hold it, so the data is refused as malformed."),
            index, departure: null, power: power);

    /// <summary>Charges <paramref name="steps"/> of a walk, for the reason <paramref name="why"/> gives.</summary>
    /// <exception cref="ReadLimitExceededException">The read's walks take more than the limit.</exception>
    /// <exception cref="OperationCanceledException">The read was cancelled.</exception>
    public void ChargeWalk(long steps, string why)
    {
        Cancellation.ThrowIfRequested();
        long counted = Add(_walkSteps, steps);
        if (counted > MaxWalkSteps)
        {
            // the refused charge isn't kept: the walk it counts is never taken (decision 2688)
            Exceeded = Count.WalkSteps;
            throw new ReadLimitExceededException(FormattableString.Invariant(
                    $"The BREP data needs at least {counted} steps of the read's walks {why}, {WalkStepsBound.Words()}: a shape the data lists many times over is walked at every place it is listed, so listings within listings multiply. Data this small that needs so much may be made to hold the read for minutes; a real shape this large can be read with a higher limit."),
                counted, MaxWalkSteps);
        }

        _walkSteps = counted;
    }

    /// <summary>
    /// Charges one sub-shape a shape of the table lists, before it is added to the shape (decision 2687): each name in each
    /// entry's list, whether the root uses the entry or not, as the reader builds each. Hears the cancellation every 4,096,
    /// so a list of millions in one entry is heard within it (decision 2689).
    /// </summary>
    /// <exception cref="ReadLimitExceededException">The table lists more than the limit.</exception>
    /// <exception cref="OperationCanceledException">The read was cancelled.</exception>
    public void ChargeSubShape()
    {
        long listed = _subShapes + 1;
        if (listed > MaxSubShapes)
        {
            // the refused name isn't built, nor kept in the count (decision 2688)
            Exceeded = Count.SubShapes;
            throw new ReadLimitExceededException(FormattableString.Invariant(
                    $"The BREP data's table of shapes lists at least {listed} sub-shapes (every shape each entry lists as part of it, in every entry, used or not), {SubShapesBound.Words()}. Kerf builds each as it reads it, where the data may write one in a few bytes: data that lists so many may be made to fill memory or hold the read. A real shape this large can be read with a higher limit."),
                listed, MaxSubShapes);
        }

        _subShapes = listed;
        if ((listed & 0xFFF) == 0)
        {
            Cancellation.ThrowIfRequested();
        }
    }

    /// <summary>
    /// Charges a builder's walk of an edge's curves before a curve on placement <paramref name="l"/> (and
    /// <paramref name="l2"/>) is added to it: each curve already on the edge, compared item by item.
    /// </summary>
    public void ChargeEdgeCurves(in Edge e, in Placement l, in Placement l2 = default)
    {
        long curves = ((BrepTEdge)e.TShape()!).Curves().Extent();
        ChargeWalk(Mul(curves + 1, 1 + Items(l) + Items(l2)), CurveWalk);
    }

    /// <summary>The number of items of a placement's chain (0 for the identity), memoised by chain.</summary>
    public long Items(in Placement placement) => Chain(placement).Items;

    /// <summary>
    /// What composing or inverting a placement's chain costs, in items of power one: its items, each weighed by its power's
    /// bits (<see cref="Cost"/>, decision 2699); memoised by chain.
    /// </summary>
    public long Weight(in Placement placement) => Chain(placement).Weight;

    // What the counts need of a chain: its items, their weight, the largest of their powers either way and their sum, and
    // the datums at its two ends, where composing it can meet the same datum
    private readonly record struct ChainSums(long Items, long Weight, long MaxAbs, long AbsSum, object? First, object? Last, int LastPower);

    private ChainSums Chain(in Placement placement)
    {
        if (placement.Chain is not { } chain)
        {
            return default;
        }

        if (!_chains.TryGetValue(chain, out ChainSums known))
        {
            known = Sums(placement);
            _chains[chain] = known;
        }

        return known;
    }

    private static ChainSums Sums(in Placement placement)
    {
        long items = 0, weight = 0, maxAbs = 0, absSum = 0;
        object? first = null, last = null;
        int lastPower = 0;
        for (Placement loc = placement; !loc.IsIdentity; loc = loc.NextLocation())
        {
            int power = loc.FirstPower();
            long abs = Math.Abs((long)power);
            items++;
            weight = Add(weight, Cost(power));
            maxAbs = Math.Max(maxAbs, abs);
            absSum = Add(absSum, abs);
            first ??= loc.FirstDatum();
            last = loc.FirstDatum();
            lastPower = power;
        }

        return new ChainSums(items, weight, maxAbs, absSum, first, last, lastPower);
    }

    // The largest power, either way, that composing placements along any path down from a shape can make one item: a
    // composition adds the powers only where a datum meets itself, at most once a level, so no more than the sum down the
    // path of each placement's largest power. Zero or one where no item can meet another
    private long Reach(in Placement placement, long below) => Add(Chain(placement).MaxAbs, below);

    // What a datum meeting itself costs, at most, where the powers composed reach `reach`: one item to at most that power
    private static long MeetCost(long reach) => reach >= 2 ? Cost(Math.Min(reach, int.MaxValue)) : 0;

    /// <summary>
    /// What <c>BrepTools.UpdateFaceUVPoints</c> does for a face read from version-1 data, at most: its explorer's steps
    /// (every child of every shape it enters, at every place, each composed with its placement's items), and for each
    /// edge use the placements composed and inverted to compare with the edge's curves, and each curve compared, item by
    /// item. Worked out from sums kept for each shape below the face, so it costs the face's distinct sub-shapes, once.
    /// </summary>
    public void ChargeFaceFinishing(in Face face)
    {
        Placement surface = ((BrepTFace)face.TShape()!).Location();
        long surfaceWeight = Weight(surface);
        FaceSums walk = FaceWalkOf(face);
        long steps = Add(Add(walk.Visits, Mul(1 + surfaceWeight, walk.Uses)), walk.UseItems);
        // each composition of the walk, an edge use's placement composed on the way or with the surface's, may meet the
        // same datum and make one item to a power the placements' sums bound (decision 2699)
        long meet = MeetCost(Reach(face.Placement, Reach(surface, walk.Reach)));
        ChargeWalk(Add(steps, Mul(meet, Add(walk.Composed, walk.Uses))), FaceWalk);
    }

    // For a shape the face's explorer enters (more complex than an edge): its explorer's visits below it; its edge uses,
    // each weighted by its edge's curves and two (the placements composed); those weights times the weights of the
    // placements on the way from it to each use; the visits that compose a placement; and how far the powers composed
    // below it reach
    private readonly record struct FaceSums(long Visits, long Uses, long UseItems, long Composed, long Reach);

    private FaceSums FaceWalkOf(in Shape top)
    {
        FaceSums result = default;
        TShape face = top.TShape()!;
        PostOrder(top, s => s.Type < ShapeKind.Edge, (in Shape s) =>
        {
            long visits = 0, uses = 0, useItems = 0, composed = 0, reach = 0;
            for (var it = new Iterator(s, false, false); it.More(); it.Next())
            {
                Tick();
                Shape c = it.Value();
                long items = Weight(c.Placement);
                visits = Add(visits, 1 + items);
                composed = Add(composed, c.Placement.IsIdentity ? 0 : 1);
                if (c.Type == ShapeKind.Edge)
                {
                    long weight = ((BrepTEdge)c.TShape()!).Curves().Extent() + 2;
                    uses = Add(uses, weight);
                    useItems = Add(useItems, Mul(weight, items));
                    reach = Math.Max(reach, Reach(c.Placement, 0));
                }
                else if (c.Type < ShapeKind.Edge)
                {
                    FaceSums below = _faceWalks[c.TShape()!];
                    visits = Add(visits, below.Visits);
                    uses = Add(uses, below.Uses);
                    useItems = Add(useItems, Add(below.UseItems, Mul(items, below.Uses)));
                    composed = Add(composed, below.Composed);
                    reach = Math.Max(reach, Reach(c.Placement, below.Reach));
                }
            }

            var walk = new FaceSums(visits, uses, useItems, composed, reach);
            if (s.TShape() == face)
            {
                // the face itself: its sums aren't kept, as no other shape holds a face being read
                result = walk;
            }
            else
            {
                _faceWalks[s.TShape()!] = walk;
            }
        }, s => !_faceWalks.ContainsKey(s.TShape()!) || s.TShape() == face);
        return result;
    }

    /// <summary>
    /// The steps of the walk that checks every sub-shape's placement for a scale (<c>Kerf.Exchange.Brep</c>'s, an
    /// <see cref="Explorer"/> of <paramref name="root"/> for each of <paramref name="types"/>), exactly as the explorers
    /// take them but for the items composed, an upper bound: each child of each shape an explorer enters, at every place,
    /// one step and the weight of its placement (<see cref="Weight"/>, each item by its power's bits), and where an end of
    /// its placement's chain is a datum another use of a placement holds, the item a datum meeting itself would make
    /// there, to a power the placements along the way bound (decision 2699); and the sub-shapes a copy of the root holds,
    /// each at every place it is used (the uses <c>ReadLimits.MaxExpandedShapes</c> bounds when the root's placement has a
    /// scale). Linear in the distinct sub-shapes and saturating; iterative; hears the cancellation.
    /// </summary>
    public (long Steps, long Uses) ExplorationSteps(in Shape root, IReadOnlyList<ShapeKind> types)
    {
        if (root.IsDefault)
        {
            return (0, 0);
        }

        // First, how far the powers composed down from each shape reach, and how many uses of a placement hold each datum:
        // a datum can meet itself in composing a placement only where another use holds it too
        var reach = new Dictionary<TShape, long>(ReferenceEqualityComparer.Instance);
        var chainUses = new Dictionary<object, (Placement Placement, long Uses)>(ReferenceEqualityComparer.Instance);
        PostOrder(root, s => true, (in Shape s) =>
        {
            long most = 0;
            for (var it = new Iterator(s, false, false); it.More(); it.Next())
            {
                Tick();
                Shape c = it.Value();
                most = Math.Max(most, Reach(c.Placement, reach[c.TShape()!]));
                if (c.Placement.Chain is { } chain)
                {
                    chainUses[chain] = chainUses.TryGetValue(chain, out var known) ? (known.Placement, known.Uses + 1) : (c.Placement, 1);
                }
            }

            reach[s.TShape()!] = most;
        }, s => !reach.ContainsKey(s.TShape()!));
        long meet = MeetCost(reach[root.TShape()!]);
        var datumUses = new Dictionary<object, long>(ReferenceEqualityComparer.Instance);
        if (meet > 0)
        {
            var datums = new HashSet<object>(ReferenceEqualityComparer.Instance);
            foreach ((Placement placement, long uses) in chainUses.Values)
            {
                datums.Clear();
                for (Placement loc = placement; !loc.IsIdentity; loc = loc.NextLocation())
                {
                    if (datums.Add(loc.FirstDatum()))
                    {
                        datumUses[loc.FirstDatum()] = Add(datumUses.GetValueOrDefault(loc.FirstDatum()), uses);
                    }
                }
            }
        }

        bool Meets(object? datum) => datum is not null && datumUses.GetValueOrDefault(datum) > 1;

        ShapeKind[] kinds = [.. types];
        var memo = new Dictionary<TShape, long[]>(ReferenceEqualityComparer.Instance);
        PostOrder(root, s => true, (in Shape s) =>
        {
            // [0, n): the steps of the explorer of kinds[i] once it has entered s; [n]: s's uses
            long[] sums = new long[kinds.Length + 1];
            sums[kinds.Length] = 1;
            for (var it = new Iterator(s, false, false); it.More(); it.Next())
            {
                Tick();
                Shape c = it.Value();
                long[] below = memo[c.TShape()!];
                ChainSums chain = Chain(c.Placement);
                long step = Add(1 + chain.Weight, Meets(chain.First) || Meets(chain.Last) ? meet : 0);
                for (int i = 0; i < kinds.Length; i++)
                {
                    // an explorer enters a child only if it is more complex than the type it looks for
                    sums[i] = Add(sums[i], Add(step, c.Type < kinds[i] ? below[i] : 0));
                }

                sums[kinds.Length] = Add(sums[kinds.Length], below[kinds.Length]);
            }

            memo[s.TShape()!] = sums;
        }, s => !memo.ContainsKey(s.TShape()!));
        long[] top = memo[root.TShape()!];
        long steps = 0;
        for (int i = 0; i < kinds.Length; i++)
        {
            steps = Add(steps, root.Type == kinds[i] ? 1 : root.Type < kinds[i] ? top[i] : 0);
        }

        return (steps, top[kinds.Length]);
    }

    // The children the walks' counts have passed: the cancellation heard every 4,096, as one shape may list millions
    // (decision 2689)
    private int _ticks;

    private void Tick()
    {
        if ((++_ticks & 0xFFF) == 0)
        {
            Cancellation.ThrowIfRequested();
        }
    }

    private delegate void Visit(in Shape s);

    // Each shape below root (root too) for which `fresh` holds and that `enter` lets in, children first, once each by
    // TShape; iterative, so a nesting the data chooses never reaches the stack
    private static void PostOrder(in Shape root, Func<Shape, bool> enter, Visit visit, Func<Shape, bool> fresh)
    {
        var done = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        var stack = new Stack<(Shape Shape, bool Expanded)>();
        stack.Push((root, false));
        int steps = 0;
        while (stack.Count > 0)
        {
            (Shape current, bool expanded) = stack.Pop();
            TShape tshape = current.TShape()!;
            if (done.Contains(tshape))
            {
                continue;
            }

            if ((++steps & 0xFFF) == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            if (!expanded)
            {
                stack.Push((current, true));
                for (var it = new Iterator(current, false, false); it.More(); it.Next())
                {
                    // a shape may list millions: the cancellation is heard within its list too (decision 2689)
                    if ((++steps & 0xFFF) == 0)
                    {
                        Cancellation.ThrowIfRequested();
                    }

                    Shape c = it.Value();
                    if (enter(c) && fresh(c) && !done.Contains(c.TShape()!))
                    {
                        stack.Push((c, false));
                    }
                }

                continue;
            }

            visit(current);
            done.Add(tshape);
        }
    }

    /// <summary>
    /// Refuses an elementary placement read (number <paramref name="index"/> of the table, its matrix
    /// <paramref name="m"/> by rows, three by four) whose numbers aren't finite, or whose 3x3 part divided by its scale
    /// (the signed cube root of its determinant, as <c>gp_Trsf::SetValues</c> takes it) departs from a turn by more than
    /// <see cref="RigidTolerance"/>: a shear or an uneven scale, which OCCT's <c>SetValues</c> squares up without a word,
    /// so the shape it places would be turned or sized as the data doesn't say (decision 2698).
    /// </summary>
    /// <returns>
    /// What to divide the 3x3 part by: its scale's size where that is within <see cref="RigidTolerance"/> of one but not
    /// within the placements' own precision (<c>Placement.ScalePrec</c>), a turn written to fewer digits than a double
    /// holds, squared up to a turn as its departure from one is (decision 2698, review 1's S1); otherwise one.
    /// </returns>
    /// <exception cref="BrepDataRefusedException">The placement is refused.</exception>
    public static double CheckRigid(int index, ReadOnlySpan<double> m)
    {
        foreach (double v in m)
        {
            if (!double.IsFinite(v))
            {
                throw new BrepDataRefusedException(FormattableString.Invariant(
                    $"The BREP data's placement {index} holds a number that isn't finite ({v}), which places no shape anywhere."), index, null);
            }
        }

        double a = m[0], b = m[1], c = m[2], d = m[4], e = m[5], f = m[6], g = m[8], h = m[9], k = m[10];
        double det = a * (e * k - f * h) - b * (d * k - f * g) + c * (d * h - e * g);
        double scale = Math.Cbrt(det);
        if (det != 0 && !(double.IsNormal(scale) && double.IsNormal(det)))
        {
            // A determinant past what a double holds, or below its normal range: no scale of it can be taken
            throw new BrepDataRefusedException(FormattableString.Invariant(
                $"The BREP data's placement {index} scales by more than Kerf can compute (its determinant is {det:G3}), which places no shape anywhere a model can use."), index, null);
        }

        double departure = double.PositiveInfinity;
        if (det != 0)
        {
            // the columns of the matrix divided by its scale, against an orthonormal frame
            Span<double> r = [a / scale, b / scale, c / scale, d / scale, e / scale, f / scale, g / scale, h / scale, k / scale];
            departure = 0;
            for (int i = 0; i < 3; i++)
            {
                for (int j = i; j < 3; j++)
                {
                    double dot = r[i] * r[j] + r[3 + i] * r[3 + j] + r[6 + i] * r[6 + j];
                    departure = Math.Max(departure, Math.Abs(dot - (i == j ? 1.0 : 0.0)));
                }
            }
        }

        if (!(departure <= RigidTolerance))
        {
            // A determinant of zero is OCCT's construction error, refused by the reader as malformed already
            if (det == 0)
            {
                return 1.0;
            }

            // A departure past what a double holds (columns of wildly different lengths) is said without a figure
            bool measured = double.IsFinite(departure);
            string by = measured ? departure.ToString("G3", CultureInfo.InvariantCulture) : "more than can be measured";
            throw new BrepDataRefusedException(string.Create(CultureInfo.InvariantCulture,
                $"The BREP data's placement {index} isn't rigid: divided by its scale, its matrix departs from a turn by {by} (a shear, or a scale that differs along its axes), more than the {RigidTolerance:G} Kerf allows. Kerf, as OCCT, could only square it up, which would turn or size the shapes it places as the data doesn't say, so the data is refused. A placement written to fewer than ten significant digits can depart this far too; OCCT writes fifteen."), index, measured ? departure : null);
        }

        // A turn written to ten to fourteen digits has a scale a little off one, as its columns' lengths are: squared up
        // to the turn, at the root as below it, so no placement read holds a scale the kernel's operations would refuse
        // (decision 2452) for a departure the check above takes as rigid
        double size = Math.Abs(scale);
        double off = Math.Abs(size - 1.0);
        return off > Placement.ScalePrec() && off <= RigidTolerance ? size : 1.0;
    }

    private static long Add(long a, long b) => a > long.MaxValue - b ? long.MaxValue : a + b;

    private static long Mul(long a, long b) => a == 0 || b == 0 ? 0 : a > long.MaxValue / b ? long.MaxValue : a * b;
}

/// <summary>
/// BREP data a read through <c>Kerf.Exchange.Brep.Read</c> refuses for what it says rather than how it is written: a
/// placement that isn't rigid, or not finite (decision 2698), or an item to a power past what an item holds
/// (decision 2699). Neither one of the engine's failures nor of the signal kinds, so the readers' catches of malformed
/// input pass it, and the read gives it as <c>exchange.malformed</c> in its own words, with the placement's number.
/// </summary>
internal sealed class BrepDataRefusedException(string message, int placement, double? departure, long? power = null) : Exception(message)
{
    /// <summary>The number of the placement refused, in the data's table.</summary>
    public int Placement { get; } = placement;

    /// <summary>How far it departs from a turn times a scale, or null where it isn't finite or isn't the reason.</summary>
    public double? Departure { get; } = departure;

    /// <summary>The power of the item it would make, where that is the reason (decision 2699), or null.</summary>
    public long? Power { get; } = power;
}
