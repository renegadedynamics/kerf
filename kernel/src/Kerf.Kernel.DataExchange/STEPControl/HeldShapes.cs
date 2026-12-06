// New in Kerf (Swarf's request 70, decision 7002): the shapes a representation's compound already holds, asked without
// walking every place a shared one is used. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Topology;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Step;

/// <summary>
/// What OCCT's <c>STEPControl_ActorRead</c> keeps, translating a shape representation, to leave out an item whose result
/// the compound already holds: every item's result taken and, through <c>TopExp::MapShapes(result, map, false, false)</c>,
/// every sub-shape of it at every place it is used, compared by <see cref="ShapeHasher"/> (the TShape and the location).
/// The map is only asked whether a later result is in it, so the walk, which visits every place a shared sub-shape is
/// used (a representation of mapped items holds the whole expansion of the assembly below it: 147 s for 25 KB), is
/// left out where its answer is known:
/// </summary>
/// <remarks>
/// <para>
/// A result is in OCCT's map only as an earlier result, or as a sub-shape of one, whose TShape is then strictly below an
/// earlier result's. So a result whose TShape is below none is in the map exactly when it is an earlier result. The
/// TShapes below the results are found once each (a walk memoised by TShape, linear in the distinct sub-shapes), and only
/// when a second result is asked about.
/// </para>
/// <para>
/// A result whose TShape is below an earlier one's (a representation listing a shape and a piece of it) is asked of
/// OCCT's map itself: it is built then from the results taken, in their order, as OCCT built it, its visits first
/// charged to the read's <see cref="ReadBudget"/>, and kept from then on. The answers, the items taken and their order are
/// OCCT's in every case.
/// </para>
/// </remarks>
internal sealed class HeldShapes
{
    private readonly HashSet<Shape> _results = new(ShapeHasher.Instance);
    private readonly List<Shape> _order = [];
    private readonly HashSet<object> _below = new(ReferenceEqualityComparer.Instance);
    private readonly HashSet<object> _walked = new(ReferenceEqualityComparer.Instance);
    private int _walkedResults;
    private IndexedSet<Shape>? _map;

    /// <summary>Whether OCCT's map holds <paramref name="result"/>.</summary>
    public bool Contains(in Shape result)
    {
        if (_map is not null)
        {
            return _map.Contains(result);
        }

        if (_results.Contains(result))
        {
            return true;
        }

        WalkBelow();
        if (!_below.Contains(result.TShape()!))
        {
            return false;
        }

        // A piece of an earlier result: OCCT's map, built as OCCT built it, its cost charged first
        if (ReadBudget.Current is { } budget)
        {
            long visits = 0;
            foreach (Shape taken in _order)
            {
                visits = visits > long.MaxValue - budget.Uses(taken) ? long.MaxValue : visits + budget.Uses(taken);
            }

            budget.ChargeWalk(visits, ReadBudget.ItemPieceWalk);
        }

        _map = new IndexedSet<Shape>(ShapeHasher.Instance);
        foreach (Shape taken in _order)
        {
            _map.Add(taken);
            Exploration.MapShapes(taken, _map, false, false);
        }

        return _map.Contains(result);
    }

    /// <summary>Takes <paramref name="result"/> into the compound, as OCCT adds it and maps its sub-shapes.</summary>
    public void Add(in Shape result)
    {
        if (_map is not null)
        {
            // The walk below is charged as it goes on: the map is OCCT's from here
            if (ReadBudget.Current is { } budget)
            {
                budget.ChargeWalk(budget.Uses(result), ReadBudget.ItemPieceWalk);
            }

            _map.Add(result);
            Exploration.MapShapes(result, _map, false, false);
            return;
        }

        _results.Add(result);
        _order.Add(result);
    }

    // The TShapes strictly below the results taken, each found once
    private void WalkBelow()
    {
        var stack = new Stack<Shape>();
        for (; _walkedResults < _order.Count; _walkedResults++)
        {
            Shape taken = _order[_walkedResults];
            if (!_walked.Add(taken.TShape()!))
            {
                continue;
            }

            stack.Push(taken);
            int steps = 0;
            while (stack.Count > 0)
            {
                Shape shape = stack.Pop();
                if ((++steps & 0xFFF) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                for (var it = new Iterator(shape); it.More(); it.Next())
                {
                    object below = it.Value().TShape()!;
                    _below.Add(below);
                    if (_walked.Add(below))
                    {
                        stack.Push(it.Value());
                    }
                }
            }
        }
    }
}
