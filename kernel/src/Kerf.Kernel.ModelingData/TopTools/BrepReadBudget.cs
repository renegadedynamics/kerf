// New in Kerf (Swarf's request 70, its BREP part; decisions 5100 to 5105): what a BREP read may make or walk where its data's
// references, not its size, set the cost. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Brep;

/// <summary>
/// What one BREP read (<c>Kerf.Exchange.Brep.Read</c>) may still make and walk: the items its table of placements makes
/// (decision 5100), and the steps of its walks whose length the data's references set, not its size (decision 5101): the
/// check of every sub-shape's placement for a scale, the curves of an edge compared as each is added, and the finishing
/// of version-1 faces. Each is counted before the work it bounds, as an upper bound of it, and past its limit the read is
/// refused with <see cref="ReadLimitExceededException"/>; each charge hears the cancellation. In force for one read
/// (<see cref="Enter"/>), on the flow that reads; the readers take it when they start, and a read outside it (the
/// engine's own, Draw's) is unbounded and unchecked, as OCCT's. A read is one flow, so nothing here is shared between
/// threads.
/// </summary>
internal sealed class BrepReadBudget
{
    private static readonly ContextKey<BrepReadBudget?> Key = new("BREP.ReadBudget", null);

    /// <summary>
    /// How far from a turn, times a scale, an elementary placement may be (decision 5105): OCCT writes 15 significant
    /// digits, and its data departs by at most 1.33e-15; ten digits depart by about 1e-10.
    /// </summary>
    public const double RigidTolerance = 1e-9;

    /// <summary>
    /// The largest power, either way, an item of a placement may hold (decision 5106): composing an item works out its
    /// datum's transformation to its power by repeated squaring, a round for each bit, which no count of the read sees;
    /// OCCT writes each datum with the power its item holds, and none of its data holds a power past 1.
    /// </summary>
    public const int MaxItemPower = 1000;

    // The number of items of each chain met, by its first node
    private readonly Dictionary<object, long> _chainItems = new(ReferenceEqualityComparer.Instance);

    // What a version-1 face's finishing walks below each wire (or other shape the walk enters), by TShape
    private readonly Dictionary<TShape, FaceSums> _faceWalks = new(ReferenceEqualityComparer.Instance);

    private long _placementItems;
    private long _walkSteps;

    private BrepReadBudget(long maxPlacementItems, long maxWalkSteps)
    {
        MaxPlacementItems = maxPlacementItems;
        MaxWalkSteps = maxWalkSteps;
    }

    /// <summary>The most placement items the table may make (<c>ReadLimits.MaxPlacementItems</c>).</summary>
    public long MaxPlacementItems { get; }

    /// <summary>The most steps the read's walks may take (<c>ReadLimits.MaxWalkSteps</c>).</summary>
    public long MaxWalkSteps { get; }

    /// <summary>The placement items charged so far.</summary>
    public long PlacementItems => _placementItems;

    /// <summary>The walk steps charged so far.</summary>
    public long WalkSteps => _walkSteps;

    /// <summary>The budget of the read in progress on this flow, or null outside one.</summary>
    public static BrepReadBudget? Current => Key.Value;

    /// <summary>A budget for the read that runs until the scope is disposed.</summary>
    public static OperationContext.Scope Enter(long maxPlacementItems, long maxWalkSteps)
        => OperationContext.Begin(Key, new BrepReadBudget(maxPlacementItems, maxWalkSteps));

    /// <summary>The reason of decision 5101's first charge: the check of every placement for a scale.</summary>
    public const string ScaleWalk = "to check every sub-shape's placement for a scale, each sub-shape at every place it is used and each item of its placement composed there";

    /// <summary>The reason of decision 5101's second charge: an edge's curves compared as each is added.</summary>
    public const string CurveWalk = "to add each curve of an edge to it, comparing it with the edge's curves already read";

    /// <summary>The reason of decision 5101's third charge: version-1 faces finished.</summary>
    public const string FaceWalk = "to finish the faces of version-1 data, each face's edge uses against their edges' curves, every face the data holds, used or not";

    /// <summary>
    /// Charges the placement items the table makes: before an elementary placement, one; before a product of a placement
    /// to a power with the placement read so far, the product's (<see cref="ProductItems"/>); before a placement is
    /// numbered, its items, which its hash reads.
    /// </summary>
    /// <exception cref="ReadLimitExceededException">The table makes more than the limit.</exception>
    /// <exception cref="OperationCanceledException">The read was cancelled.</exception>
    public void ChargePlacementItems(long items)
    {
        Cancellation.ThrowIfRequested();
        _placementItems = Add(_placementItems, items);
        if (_placementItems > MaxPlacementItems)
        {
            throw new ReadLimitExceededException(FormattableString.Invariant(
                    $"The BREP data's table of placements makes at least {_placementItems} placement items (each item of every placement it builds, and of the products and powers it builds them from), more than the limit of {MaxPlacementItems} (ReadLimits.MaxPlacementItems). A real shape's placements are a few items each; data this small that makes so many may be made to fill memory. A real shape this large can be read with a higher limit."),
                _placementItems, MaxPlacementItems);
        }
    }

    /// <summary>
    /// The items making <c>factor.Powered(power) * right</c> makes, at most, given their item counts: the power's (a chain
    /// of more than one item to a power p is p products, each of one block of the chain as <c>ProductMemo</c> keeps the
    /// rest, until a block is longer than the products' recursion and the whole is copied each time), its inverse's,
    /// and the product's copy of <paramref name="rightItems"/>.
    /// </summary>
    public static long ProductItems(long factorItems, int power, long rightItems)
    {
        long p = Math.Abs((long)power);
        long powered = factorItems <= 1 ? factorItems
            : factorItems > 64 ? Mul(Mul(factorItems, p), p + 1) / 2
            : Mul(factorItems, p);
        return Add(Add(powered, power < 0 ? factorItems : 0), rightItems);
    }

    /// <summary>
    /// Refuses a factor <c>L1^p</c> of placement <paramref name="index"/>'s product line that would make an item to a
    /// power past <see cref="MaxItemPower"/> (decision 5106), before it is made: a placement of one item takes the
    /// power times its item's. A chain of more items keeps its items' powers but where a datum meets itself, which
    /// <see cref="CheckItemPowers"/> finds once the product is made.
    /// </summary>
    /// <exception cref="BrepDataRefusedException">The power is past the bound.</exception>
    public static void CheckPower(int index, int factor, in Placement l1, int power)
    {
        if (l1.IsIdentity || !l1.NextLocation().IsIdentity)
        {
            return;
        }

        long made = (long)l1.FirstPower() * power;
        if (Math.Abs(made) > MaxItemPower)
        {
            throw PowerRefused(index, made, FormattableString.Invariant($"raises placement {factor} to the power {power}, making an item to the power {made}"));
        }
    }

    /// <summary>
    /// Refuses placement <paramref name="index"/> where an item of <paramref name="made"/>, the product so far, holds a
    /// power past <see cref="MaxItemPower"/> (decision 5106): a datum meeting itself where two chains join adds their
    /// powers. Reads the items, as many as the product's charge counted.
    /// </summary>
    /// <exception cref="BrepDataRefusedException">A power is past the bound.</exception>
    public static void CheckItemPowers(int index, in Placement made)
    {
        for (Placement loc = made; !loc.IsIdentity; loc = loc.NextLocation())
        {
            int power = loc.FirstPower();
            if (Math.Abs((long)power) > MaxItemPower)
            {
                throw PowerRefused(index, power, FormattableString.Invariant($"makes an item to the power {power}, where a datum meets itself"));
            }
        }
    }

    private static BrepDataRefusedException PowerRefused(int index, long power, string how)
        => new(FormattableString.Invariant(
                $"The BREP data's placement {index} {how}, past the {MaxItemPower} Kerf allows either way. Composing an item works out its datum's transformation to its power, a round for each bit of it, so a large power makes each step of the read's walks many times the work its limits count; no writer of BREP writes one (OCCT writes each datum with the power its item holds, and its own data holds none past 1). The data is refused as malformed."),
            index, departure: null, power: power);

    /// <summary>Charges <paramref name="steps"/> of a walk, for the reason <paramref name="why"/> gives.</summary>
    /// <exception cref="ReadLimitExceededException">The read's walks take more than the limit.</exception>
    /// <exception cref="OperationCanceledException">The read was cancelled.</exception>
    public void ChargeWalk(long steps, string why)
    {
        Cancellation.ThrowIfRequested();
        _walkSteps = Add(_walkSteps, steps);
        if (_walkSteps > MaxWalkSteps)
        {
            throw new ReadLimitExceededException(FormattableString.Invariant(
                    $"The BREP data needs at least {_walkSteps} steps of the read's walks {why}, more than the limit of {MaxWalkSteps} (ReadLimits.MaxWalkSteps): a shape the data lists many times over is walked at every place it is listed, so listings within listings multiply. Data this small that needs so much may be made to hold the read for minutes; a real shape this large can be read with a higher limit."),
                _walkSteps, MaxWalkSteps);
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
    public long Items(in Placement placement)
    {
        if (placement.Chain is not { } chain)
        {
            return 0;
        }

        if (_chainItems.TryGetValue(chain, out long known))
        {
            return known;
        }

        long items = 0;
        for (Placement loc = placement; !loc.IsIdentity; loc = loc.NextLocation())
        {
            items++;
        }

        _chainItems[chain] = items;
        return items;
    }

    /// <summary>
    /// What <c>BrepTools.UpdateFaceUVPoints</c> does for a face read from version-1 data, at most: its explorer's steps
    /// (every child of every shape it enters, at every place, each composed with its placement's items), and for each
    /// edge use the placements composed and inverted to compare with the edge's curves, and each curve compared, item by
    /// item. Worked out from sums kept for each shape below the face, so it costs the face's distinct sub-shapes, once.
    /// </summary>
    public void ChargeFaceFinishing(in Face face)
    {
        long surfaceItems = Items(((BrepTFace)face.TShape()!).Location());
        FaceSums walk = FaceWalkOf(face);
        long steps = Add(Add(walk.Visits, Mul(1 + surfaceItems, walk.Uses)), walk.UseItems);
        ChargeWalk(steps, FaceWalk);
    }

    // For a shape the face's explorer enters (more complex than an edge): its explorer's visits below it; its edge uses,
    // each weighted by its edge's curves and two (the placements composed); and those weights times the items of the
    // placements on the way from it to each use
    private readonly record struct FaceSums(long Visits, long Uses, long UseItems);

    private FaceSums FaceWalkOf(in Shape top)
    {
        FaceSums result = default;
        TShape face = top.TShape()!;
        PostOrder(top, s => s.Type < ShapeType.Edge, (in Shape s) =>
        {
            long visits = 0, uses = 0, useItems = 0;
            for (var it = new Iterator(s, false, false); it.More(); it.Next())
            {
                Shape c = it.Value();
                long items = Items(c.Placement);
                visits = Add(visits, 1 + items);
                if (c.Type == ShapeType.Edge)
                {
                    long weight = ((BrepTEdge)c.TShape()!).Curves().Extent() + 2;
                    uses = Add(uses, weight);
                    useItems = Add(useItems, Mul(weight, items));
                }
                else if (c.Type < ShapeType.Edge)
                {
                    FaceSums below = _faceWalks[c.TShape()!];
                    visits = Add(visits, below.Visits);
                    uses = Add(uses, below.Uses);
                    useItems = Add(useItems, Add(below.UseItems, Mul(items, below.Uses)));
                }
            }

            var walk = new FaceSums(visits, uses, useItems);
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
    /// one step and one for each item of its placement; and the sub-shapes a copy of the root holds, each at every place
    /// it is used (the uses <c>ReadLimits.MaxExpandedShapes</c> bounds when the root's placement has a scale). Linear in
    /// the distinct sub-shapes and saturating; iterative; hears the cancellation.
    /// </summary>
    public (long Steps, long Uses) ExplorationSteps(in Shape root, IReadOnlyList<ShapeType> types)
    {
        if (root.IsNull)
        {
            return (0, 0);
        }

        ShapeType[] kinds = [.. types];
        var memo = new Dictionary<TShape, long[]>(ReferenceEqualityComparer.Instance);
        PostOrder(root, s => true, (in Shape s) =>
        {
            // [0, n): the steps of the explorer of kinds[i] once it has entered s; [n]: s's uses
            long[] sums = new long[kinds.Length + 1];
            sums[kinds.Length] = 1;
            for (var it = new Iterator(s, false, false); it.More(); it.Next())
            {
                Shape c = it.Value();
                long[] below = memo[c.TShape()!];
                long step = 1 + Items(c.Placement);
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
    /// so the shape it places would be turned or sized as the data doesn't say (decision 5105).
    /// </summary>
    /// <returns>
    /// What to divide the 3x3 part by: its scale's size where that is within <see cref="RigidTolerance"/> of one but not
    /// within the placements' own precision (<c>Placement.ScalePrec</c>), a turn written to fewer digits than a double
    /// holds, squared up to a turn as its departure from one is (decision 5105, review 1's S1); otherwise one.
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
/// placement that isn't rigid, or not finite (decision 5105), or an item to a power past what any writer writes
/// (decision 5106). Neither one of the engine's failures nor of the signal kinds, so the readers' catches of malformed
/// input pass it, and the read gives it as <c>exchange.malformed</c> in its own words, with the placement's number.
/// </summary>
internal sealed class BrepDataRefusedException(string message, int placement, double? departure, long? power = null) : Exception(message)
{
    /// <summary>The number of the placement refused, in the data's table.</summary>
    public int Placement { get; } = placement;

    /// <summary>How far it departs from a turn times a scale, or null where it isn't finite or isn't the reason.</summary>
    public double? Departure { get; } = departure;

    /// <summary>The power of the item it would make, where that is the reason (decision 5106), or null.</summary>
    public long? Power { get; } = power;
}
