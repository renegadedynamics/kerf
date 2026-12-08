// Kerf: the process's budget of sample-grid nodes kept by solid explorers (not a port of an OCCT file; decision 2745).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Classification;

/// <summary>
/// The nodes of the point-surface extrema's sample grids that solid explorers keep for their faces' next points
/// (<see cref="SolidExplorer"/>, decision 2745), counted across every explorer, with the most they may hold together. An
/// explorer takes nodes for a grid before it keeps it, and keeps it only if they fit; one that doesn't fit is made again for
/// each point, as before, so the budget changes only what is kept, never a result.
/// </summary>
/// <remarks>
/// <para>
/// An explorer gives its nodes back when it forgets its shape (<c>InitShape</c>, <c>Destroy</c>). An explorer nobody holds any
/// more (its classifier dropped, or kept by <see cref="KeptClassifiers"/> for a <c>TShape</c> since collected) is held here
/// only weakly: when a grid doesn't fit, the budget first gives back the nodes of every explorer the collector has taken, then
/// tries again. So an explorer unreachable but not yet collected still counts until the next collection; until then a grid
/// that doesn't fit is made again for each point.
/// </para>
/// <para>Threads: every count and the list of explorers are changed under one lock, taken only when a grid is first kept or
/// given back, never for a point that uses a kept grid.</para>
/// </remarks>
internal sealed class ExtremaBudget(long most)
{
    /// <summary>
    /// The process's budget: 2^22 nodes, 256 MiB at 64 bytes a node, eight explorers at their own bound
    /// (<see cref="SolidExplorer.ExtremaNodesKept"/>), or about 1,900 B-spline faces of the smallest grid, 46 by 46.
    /// </summary>
    internal static readonly ExtremaBudget Shared = new(1L << 22);

    /// <summary>What one explorer has taken (only under the budget's lock).</summary>
    internal sealed class Charge
    {
        internal long Nodes;
    }

    private readonly List<(WeakReference<object> Owner, Charge Charge)> _owners = [];
    private long _nodes;
    private int _sweepAt = 64;

    /// <summary>The most nodes the explorers may keep together.</summary>
    internal long Most => most;

    /// <summary>The nodes kept now, counting explorers unreachable but not yet given back.</summary>
    internal long Nodes
    {
        get
        {
            lock (_owners)
            {
                return _nodes;
            }
        }
    }

    /// <summary>
    /// Takes <paramref name="nodes"/> for <paramref name="owner"/>, whose charge <paramref name="charge"/> is made at its first
    /// take; false, taking nothing, where they don't fit even after the nodes of the explorers collected are given back. They
    /// fit where every explorer's nodes together stay within <paramref name="ceiling"/>, at most <see cref="Most"/>: less for
    /// an explorer kept for later (decision 7704).
    /// </summary>
    internal bool TryTake(object owner, ref Charge? charge, long nodes, long ceiling)
    {
        if (nodes == 0)
        {
            return true;
        }
        ceiling = Math.Min(ceiling, most);
        lock (_owners)
        {
            if (_nodes + nodes > ceiling)
            {
                Sweep();
                if (_nodes + nodes > ceiling)
                {
                    return false;
                }
            }
            if (charge is null)
            {
                charge = new Charge();
                _owners.Add((new WeakReference<object>(owner), charge));
                // The list of owners is kept from growing with explorers long gone, whether or not the budget fills
                if (_owners.Count >= _sweepAt)
                {
                    Sweep();
                    _sweepAt = Math.Max(64, 2 * _owners.Count);
                }
            }
            charge.Nodes += nodes;
            _nodes += nodes;
            return true;
        }
    }

    /// <summary>Gives back <paramref name="nodes"/> of <paramref name="charge"/>.</summary>
    internal void Give(Charge? charge, long nodes)
    {
        if (charge is null || nodes == 0)
        {
            return;
        }
        lock (_owners)
        {
            charge.Nodes -= nodes;
            _nodes -= nodes;
        }
    }

    // Under the lock: the nodes of every owner the collector has taken given back, and its entry dropped
    private void Sweep()
    {
        for (int i = _owners.Count - 1; i >= 0; i--)
        {
            (WeakReference<object> owner, Charge charge) = _owners[i];
            if (!owner.TryGetTarget(out _))
            {
                _nodes -= charge.Nodes;
                charge.Nodes = 0;
                _owners[i] = _owners[^1];
                _owners.RemoveAt(_owners.Count - 1);
            }
        }
    }
}
