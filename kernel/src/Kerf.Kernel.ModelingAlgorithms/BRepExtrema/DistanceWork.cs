// Kerf: what one distance computation's pairs share, for that computation only (not a port of an OCCT file; decision 3072).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using Kerf.Engine.Extrema;
using Kerf.Topology;
using static Kerf.Engine.Measurement.Distance.Helicoids;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 3072): the work one <see cref="DistanceShapeShape"/> computation's pairs share, made for its pairs and
/// dropped with it, so nothing outlives the computation: a face's point extrema, initialised once and performed for each
/// vertex (as <see cref="ExtPF"/> is made to be used, decision 2745: its sample grid of the face is the face's alone, and
/// each <see cref="ExtPF.Perform"/> sets the rest afresh), and an edge's screw and strip (<see cref="PairNearest.ScrewFloor"/>),
/// a function of the edge alone. A pair gets what a pair of its own would make, bit for bit, without making it again.
/// </summary>
/// <remarks>
/// <para>Threads: the pairs run on several threads. An extrema is lent to one pair at a time (taken from its face's bag and
/// put back), so it's never used on two threads at once; the screws are values, and two threads making one edge's at once
/// make the same.</para>
/// <para>Memory (review 1, F1): a face's extremas (one for each thread that used the face at once, each holding the face's
/// sample grid, 44 × 44 nodes, up to 300 × 44 where an iso is degenerate) are dropped as soon as the last of the face's
/// vertex–face pairs is done (<see cref="Expect"/>, <see cref="Done"/>), so what's held at once is the faces whose pairs
/// are still to come, not every face of the computation. A pair the search ends early is done too.</para>
/// <para>The computation asks one flag and algorithm (its pairs' defaults); an extrema of another is never lent for them
/// and is put back.</para>
/// </remarks>
internal sealed class DistanceWork
{
    private readonly ConcurrentDictionary<Face, ConcurrentBag<ExtPF>> _extrema = new(ShapeComparer<Face>.Equal);
    private readonly ConcurrentDictionary<Face, int> _pending = new(ShapeComparer<Face>.Equal);
    private readonly ConcurrentDictionary<Edge, (Screw Screw, Strip Strip)?> _screws = new(ShapeComparer<Edge>.Equal);

    /// <summary>Counts one vertex–face pair of <paramref name="face"/> still to come, before the pairs run.</summary>
    public void Expect(in Face face) => _pending.AddOrUpdate(face, 1, static (_, n) => n + 1);

    /// <summary>A vertex–face pair of <paramref name="face"/> is done: after the last, its extremas are dropped.</summary>
    public void Done(in Face face)
    {
        if (_pending.AddOrUpdate(face, 0, static (_, n) => n - 1) <= 0)
        {
            _extrema.TryRemove(face, out _);
        }
    }

    /// <summary>An extrema of <paramref name="face"/> initialised with <paramref name="flag"/> and <paramref name="algo"/>,
    /// lent until <see cref="Return"/>.</summary>
    public ExtPF Rent(in Face face, ExtFlag flag, ExtAlgo algo)
    {
        ConcurrentBag<ExtPF> bag = _extrema.GetOrAdd(face, static _ => []);
        if (bag.TryTake(out ExtPF? kept))
        {
            if (kept.Flag == flag && kept.Algo == algo)
            {
                return kept;
            }

            // Another flag or algorithm's: not lent for these, and put back for its own (review 1, F4)
            bag.Add(kept);
        }

        var made = new ExtPF { ForDistance = true };
        made.Initialize(face, flag, algo);
        return made;
    }

    /// <summary>Gives back an extrema of <paramref name="face"/> from <see cref="Rent"/>; dropped where the face's pairs are
    /// all done.</summary>
    public void Return(in Face face, ExtPF extrema)
    {
        if (_pending.TryGetValue(face, out int left) && left <= 0)
        {
            return;
        }

        _extrema.GetOrAdd(face, static _ => []).Add(extrema);
    }

    /// <summary>The screw and strip of <paramref name="edge"/>, made once (<paramref name="make"/>).</summary>
    public (Screw Screw, Strip Strip)? ScrewOf(in Edge edge, Func<Edge, (Screw Screw, Strip Strip)?> make) => _screws.GetOrAdd(edge, make);
}
