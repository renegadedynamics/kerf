// New in Kerf (Swarf's FreeCAD requests; decision 2688): what several BREP reads may make and walk together. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf.Exchange;

/// <summary>
/// What several BREP reads (<see cref="Brep.Read(Stream, ReadLimits?, BrepBudget?, CancellationToken)"/>) may still make
/// and walk together, and what they have used: the placement items their tables of placements make
/// (<see cref="ReadLimits.MaxPlacementItems"/>), the steps of their walks (<see cref="ReadLimits.MaxTraversalSteps"/>) and the
/// sub-shapes their tables of shapes list (<see cref="ReadLimits.MaxSubShapes"/>). A caller reading many shapes into one
/// document passes the same budget to each read: each read is bounded by what is left of it as well as by its own
/// limits, and charges it what it counted, so the document is bounded as a whole, by Kerf's own counts, in one read of
/// each shape (decision 2688).
/// </summary>
/// <remarks>
/// <para>
/// A read counts each before the work, as it does for its limits, and on return (a shape, a failure, or cancellation)
/// charges the budget what it counted of the work it did: the <c>…Used</c> properties grow by it and what is left
/// shrinks by it, to zero at least. A charge refused past a limit isn't kept, as its work is never done, so a read
/// refused by its own limit charges the budget at most what that limit allowed, and only the work before the refusal
/// (decision 2688). A read refused past what was left of the budget, rather than past its own limit, says so in its words
/// ("… left of the budget the read shares with others (BrepBudget.SubShapes)"), its <c>limit</c> is what was left, and
/// <see cref="Exceeded"/> names the allowance.
/// </para>
/// <para>
/// A budget is charged by one read at a time: a read given a budget another read is charging throws
/// <see cref="InvalidOperationException"/> (<c>Brep.ReadAsync</c>'s task faults with it), rather than let the two
/// each spend what is left. A budget of <see cref="long.MaxValue"/> in each allowance bounds nothing and reports what
/// each read counted.
/// </para>
/// </remarks>
public sealed class BrepBudget
{
    // a plain object, not System.Threading.Lock (decision 2476)
    private readonly object _gate = new();
    private int _charging;
    private long _placementItems, _walkSteps, _subShapes;
    private long _placementItemsUsed, _walkStepsUsed, _subShapesUsed;
    private BrepCountKind? _exceeded;

    /// <summary>A budget of these allowances, none used.</summary>
    /// <param name="placementItems">The placement items the reads may make together.</param>
    /// <param name="traversalSteps">The steps the reads' walks may take together.</param>
    /// <param name="subShapes">The sub-shapes the reads' tables of shapes may list together.</param>
    /// <exception cref="ArgumentOutOfRangeException">An allowance is negative.</exception>
    public BrepBudget(long placementItems, long traversalSteps, long subShapes)
    {
        _placementItems = NonNegative(placementItems, nameof(placementItems));
        _walkSteps = NonNegative(traversalSteps, nameof(traversalSteps));
        _subShapes = NonNegative(subShapes, nameof(subShapes));
    }

    /// <summary>The placement items the reads may still make.</summary>
    public long PlacementItems
    {
        get { lock (_gate) { return _placementItems; } }
    }

    /// <summary>The steps the reads' walks may still take.</summary>
    public long TraversalSteps
    {
        get { lock (_gate) { return _walkSteps; } }
    }

    /// <summary>The sub-shapes the reads' tables of shapes may still list.</summary>
    public long SubShapes
    {
        get { lock (_gate) { return _subShapes; } }
    }

    /// <summary>The placement items the reads charged to it have counted.</summary>
    public long PlacementItemsUsed
    {
        get { lock (_gate) { return _placementItemsUsed; } }
    }

    /// <summary>The walk steps the reads charged to it have counted.</summary>
    public long TraversalStepsUsed
    {
        get { lock (_gate) { return _walkStepsUsed; } }
    }

    /// <summary>The sub-shapes the reads charged to it have counted.</summary>
    public long SubShapesUsed
    {
        get { lock (_gate) { return _subShapesUsed; } }
    }

    /// <summary>
    /// The allowance that refused the last read charged to the budget, as what was left of it was less than the read's
    /// own limit; null where that read wasn't refused by the budget (it was read, or refused by its own limits or for
    /// anything else).
    /// </summary>
    public BrepCountKind? Exceeded
    {
        get { lock (_gate) { return _exceeded; } }
    }

    /// <summary>The budget's state, for debugging.</summary>
    public override string ToString() => string.Create(CultureInfo.InvariantCulture,
        $"BrepBudget: placement items {PlacementItems} left ({PlacementItemsUsed} used), walk steps {TraversalSteps} left ({TraversalStepsUsed} used), sub-shapes {SubShapes} left ({SubShapesUsed} used)");

    // A read starts charging it: what is left of each allowance, the budget marked as charged
    internal (long PlacementItems, long WalkSteps, long SubShapes) Begin()
    {
        if (Interlocked.CompareExchange(ref _charging, 1, 0) != 0)
        {
            throw new InvalidOperationException("The read budget is being charged by another read: a budget is charged by one read at a time.");
        }

        lock (_gate)
        {
            _exceeded = null;
            return (_placementItems, _walkSteps, _subShapes);
        }
    }

    // A read ends: what it counted charged, and the allowance that refused it, if any
    internal void End(long placementItems, long walkSteps, long subShapes, BrepCountKind? exceeded)
    {
        lock (_gate)
        {
            _placementItemsUsed = Add(_placementItemsUsed, placementItems);
            _walkStepsUsed = Add(_walkStepsUsed, walkSteps);
            _subShapesUsed = Add(_subShapesUsed, subShapes);
            _placementItems = Math.Max(0, _placementItems - placementItems);
            _walkSteps = Math.Max(0, _walkSteps - walkSteps);
            _subShapes = Math.Max(0, _subShapes - subShapes);
            _exceeded = exceeded;
        }

        Volatile.Write(ref _charging, 0);
    }

    private static long NonNegative(long value, string name) => value >= 0
        ? value
        : throw new KernelArgumentOutOfRangeException(name, value, "An allowance of a read budget can't be negative.");

    private static long Add(long a, long b) => a > long.MaxValue - b ? long.MaxValue : a + b;
}

/// <summary>The counts a BREP read keeps and a <see cref="BrepBudget"/> shares between reads.</summary>
public enum BrepCountKind
{
    /// <summary>The placement items a table of placements makes (<see cref="ReadLimits.MaxPlacementItems"/>).</summary>
    PlacementItems,

    /// <summary>The steps of a read's walks (<see cref="ReadLimits.MaxTraversalSteps"/>).</summary>
    TraversalSteps,

    /// <summary>The sub-shapes a table of shapes lists (<see cref="ReadLimits.MaxSubShapes"/>).</summary>
    SubShapes,
}
