// Kerf: the faces' intersectors that the solid explorers of one Boolean check share (not a port of an OCCT file; decision 47001).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// One intersector for each face, shared by the solid explorers made with this set (decision 47001). A Boolean's result
/// keeps many of its inputs' faces, and a check classifies points in the inputs and in the result, so the explorers of both
/// would otherwise each make the same face's intersector, with its polyhedron, its boxes and its 2D classifier.
/// </summary>
/// <remarks>
/// <para>
/// A face's intersector is what <see cref="SolidExplorer"/> makes for it (<c>InitShape</c>): built from the face (its TShape,
/// placement and orientation, the key here) and constants alone. What it makes later, when first asked (the polyhedron, the
/// boxes, the topological tool, the tolerances), is a function of the face too. What one line leaves in it (its crossings, its
/// flag of a line found parallel, the intersection it reuses) each <c>Perform</c> sets afresh, and every caller reads it
/// straight after its own <c>Perform</c>, on its own thread. That is how one explorer already uses an intersector for every
/// point it classifies, so an explorer given one from here gives each point what one of its own would.
/// </para>
/// <para>
/// Threads: none of this is safe on two threads at once, and nothing here locks. The explorers sharing a set must be used on
/// one thread at a time: their owner says when it uses them (<see cref="Use"/>), and two threads at once throw. The set is
/// held by its owner alone and dropped with it: nothing is kept past that (the owner's ruling for the bottle lane, that a face's
/// classifiers live only as long as one check).
/// </para>
/// </remarks>
internal sealed class FaceIntersectors
{
    // IsEqual: the same TShape, placement and orientation
    private readonly Dictionary<Shape, CurveSurfaceIntersector> _byFace = new(EqualityComparer<Shape>.Default);

    // The thread using the set (0 for none) and how deeply it is in its uses
    private int _user;
    private int _depth;

    /// <summary>The intersectors made, and those given again, on this thread, for the tests.</summary>
    [ThreadStatic]
    internal static int s_made;

    [ThreadStatic]
    internal static int s_shared;

    /// <summary>The intersector of <paramref name="face"/>: the one made for it earlier, or a new one, kept.</summary>
    internal CurveSurfaceIntersector Of(in Face face)
    {
        if (_byFace.TryGetValue(face, out CurveSurfaceIntersector? kept))
        {
            s_shared++;
            return kept;
        }
        s_made++;
        var made = new CurveSurfaceIntersector(face, global::Kerf.Engine.Foundation.Precision.Confusion(), true, false);
        _byFace[face] = made;
        return made;
    }

    /// <summary>
    /// Marks the set used on this thread until the result is disposed: another thread using it meanwhile is a fault, and
    /// throws, as its intersectors' crossings would be mixed.
    /// </summary>
    internal InUse Use()
    {
        int me = Environment.CurrentManagedThreadId;
        int was = System.Threading.Interlocked.CompareExchange(ref _user, me, 0);
        if (was != 0 && was != me)
        {
            throw new InvalidOperationException("A check's shared face intersectors were used on two threads at once.");
        }
        _depth++;
        return new InUse(this);
    }

    /// <summary>The end of a use (<see cref="Use"/>).</summary>
    internal readonly struct InUse(FaceIntersectors set) : IDisposable
    {
        public void Dispose()
        {
            if (--set._depth == 0)
            {
                System.Threading.Volatile.Write(ref set._user, 0);
            }
        }
    }
}
