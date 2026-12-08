// Kerf: what one distance computation's pairs share, for that computation only (not a port of an OCCT file; decision 46004).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using Kerf.Engine.Extrema;
using Kerf.Topology;
using static Kerf.Engine.Measurement.Distance.Helicoids;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 46004): the work one <see cref="DistanceShapeShape"/> computation's pairs share, made for its pairs and
/// dropped with it, so nothing outlives the computation: a face's point extrema, initialised once and performed for each
/// vertex (as <see cref="ExtPF"/> is made to be used, decision 2745: its sample grid of the face is the face's alone, and
/// each <see cref="ExtPF.Perform"/> sets the rest afresh), and an edge's screw and strip (<see cref="PairNearest.ScrewFloor"/>),
/// a function of the edge alone. A pair gets what a pair of its own would make, bit for bit, without making it again.
/// </summary>
/// <remarks>
/// Threads: the pairs run on several threads. An extrema is lent to one pair at a time (taken from its face's bag and put
/// back), so it's never used on two threads at once; the screws are values, and two threads making one edge's at once make
/// the same.
/// </remarks>
internal sealed class DistanceWork
{
    private readonly ConcurrentDictionary<Face, ConcurrentBag<ExtPF>> _extrema = new(ShapeComparer<Face>.Equal);
    private readonly ConcurrentDictionary<Edge, (Screw Screw, Strip Strip)?> _screws = new(ShapeComparer<Edge>.Equal);

    /// <summary>An extrema of <paramref name="face"/> initialised with <paramref name="flag"/> and <paramref name="algo"/>,
    /// lent until <see cref="Return"/>.</summary>
    public ExtPF Rent(in Face face, ExtFlag flag, ExtAlgo algo)
    {
        ConcurrentBag<ExtPF> bag = _extrema.GetOrAdd(face, static _ => []);
        if (bag.TryTake(out ExtPF? kept) && kept.Flag == flag && kept.Algo == algo)
        {
            return kept;
        }

        var made = new ExtPF();
        made.Initialize(face, flag, algo);
        return made;
    }

    /// <summary>Gives back an extrema of <paramref name="face"/> from <see cref="Rent"/>.</summary>
    public void Return(in Face face, ExtPF extrema) => _extrema.GetOrAdd(face, static _ => []).Add(extrema);

    /// <summary>The screw and strip of <paramref name="edge"/>, made once (<paramref name="make"/>).</summary>
    public (Screw Screw, Strip Strip)? ScrewOf(in Edge edge, Func<Edge, (Screw Screw, Strip Strip)?> make) => _screws.GetOrAdd(edge, make);
}
