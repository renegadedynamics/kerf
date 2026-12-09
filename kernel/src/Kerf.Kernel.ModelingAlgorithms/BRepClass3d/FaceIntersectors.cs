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
/// Threads: none of this is safe on two threads at once, so the explorers sharing a set are used under its lock
/// (<see cref="Gate"/>, a plain object, decision 2476), taken by their owner round each point it classifies: a second thread
/// waits for the first, and as each point's answer doesn't depend on what came before it, waiting changes no answer. The set is
/// held by its owner alone and dropped with it: nothing is kept past that (the owner's ruling for the bottle lane, that a face's
/// classifiers live only as long as one check).
/// </para>
/// </remarks>
internal sealed class FaceIntersectors
{
    // IsEqual: the same TShape, placement and orientation
    private readonly Dictionary<Shape, CurveSurfaceIntersector> _byFace = new(EqualityComparer<Shape>.Default);

    /// <summary>The lock its explorers are used under, one point at a time (a plain object, never a Lock: decision 2476).</summary>
    internal object Gate { get; } = new();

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
        CurveSurfaceIntersector made = SolidExplorer.NewIntersector(face);
        _byFace[face] = made;
        return made;
    }
}
