// Kerf: tools kept with a frozen object from one call to the next (not a port of an OCCT file; decision 84202).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;

namespace Kerf.Measurement;

/// <summary>
/// Working objects (a projector, a line's intersector) that a public operation would make again for each point asked of one
/// surface or shape, kept with that object, which must be frozen, for the next call. Only the last few used in the process are
/// kept, within <paramref name="most"/> bytes together, so what is kept is only ever time: a tool that isn't is made again.
/// </summary>
/// <remarks>
/// Threads: a tool is lent, never shared. <see cref="Take"/> removes it, so a second thread asking meanwhile makes its own, and
/// <see cref="Give"/> puts one back. A caller whose work throws doesn't give its tool back. The objects are held weakly: a tool
/// goes with its object.
/// </remarks>
internal sealed class LentTools<TKey, TTool>(int slots, long most)
    where TKey : class
    where TTool : class
{
    private sealed class Holder
    {
        public TTool? Tool;
    }

    private readonly ConditionalWeakTable<TKey, Holder> _table = new();

    // The holders given a tool, oldest first, with the bytes counted for each (under its lock)
    private readonly List<(WeakReference<Holder> Holder, long Bytes)> _given = [];

    /// <summary>The bytes counted for the tools kept, and lent since they were (for the tests).</summary>
    internal long Bytes
    {
        get
        {
            lock (_given)
            {
                return _given.Sum(static g => g.Bytes);
            }
        }
    }

    /// <summary>The tool kept with <paramref name="key"/>, now the caller's alone, or null.</summary>
    public TTool? Take(TKey key) => _table.TryGetValue(key, out Holder? holder) ? Interlocked.Exchange(ref holder.Tool, null) : null;

    /// <summary>Keeps <paramref name="tool"/>, of about <paramref name="bytes"/>, with <paramref name="key"/>, if it fits.</summary>
    public void Give(TKey key, TTool tool, long bytes)
    {
        if (bytes > most)
        {
            return;
        }

        Holder holder = _table.GetValue(key, static _ => new Holder());
        lock (_given)
        {
            long sum = bytes;
            for (int i = _given.Count - 1; i >= 0; i--)
            {
                if (!_given[i].Holder.TryGetTarget(out Holder? other) || other == holder)
                {
                    _given.RemoveAt(i);
                }
                else
                {
                    sum += _given[i].Bytes;
                }
            }

            while (_given.Count >= slots || sum > most)
            {
                if (_given[0].Holder.TryGetTarget(out Holder? oldest))
                {
                    Volatile.Write(ref oldest.Tool, null);
                }

                sum -= _given[0].Bytes;
                _given.RemoveAt(0);
            }

            _given.Add((new WeakReference<Holder>(holder), bytes));
            Volatile.Write(ref holder.Tool, tool);
        }
    }
}

/// <summary>Counts of the tools made, for the tests.</summary>
internal static class LentToolCounts
{
    /// <summary>The projectors made on this thread to be kept (decision 84202).</summary>
    [ThreadStatic]
    internal static int s_projectorsMade;
}
