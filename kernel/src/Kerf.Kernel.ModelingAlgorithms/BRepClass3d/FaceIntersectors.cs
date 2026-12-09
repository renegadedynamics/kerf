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
/// classifiers live only as long as one check). Kerf (decision 56201, placeholder): a check made inside an operation's scope
/// (<see cref="Kerf.Booleans.BooleanChecks"/>) is given that scope's work (<paramref name="work"/>): a face's intersector an
/// earlier check of the operation put back is taken from it, before one is made, and what the set held that may be handed on
/// (<see cref="Keepable"/>) goes back to it when the check ends cleanly.
/// </para>
/// </remarks>
/// <param name="work">The work of the operation the check is made in, which fits it (<see cref="CheckWork.Fits"/>); null for
/// none.</param>
internal sealed class FaceIntersectors(CheckWork? work = null)
{
    // IsEqual: the same TShape, placement and orientation
    private readonly Dictionary<Shape, CurveSurfaceIntersector> _byFace = new(EqualityComparer<Shape>.Default);

    // Of those, the ones that may be handed on to the operation's next check: taken from its work, or made for a frozen face
    private Dictionary<Shape, CurveSurfaceIntersector>? _keepable;

    /// <summary>The lock its explorers are used under, one point at a time (a plain object, never a Lock: decision 2476).</summary>
    internal object Gate { get; } = new();

    /// <summary>The intersectors made, and those given again, on this thread, for the tests.</summary>
    [ThreadStatic]
    internal static int s_made;

    [ThreadStatic]
    internal static int s_shared;

    /// <summary>The intersectors taken from an operation's work on this thread, for the tests.</summary>
    [ThreadStatic]
    internal static int s_taken;

    /// <summary>
    /// Whether a classification with these intersectors failed: what it made on the way may be part made, so none of it is
    /// handed on (decision 56201, placeholder).
    /// </summary>
    internal bool Failed { get; private set; }

    /// <summary>Marks a classification with these intersectors failed; false, for an exception filter that lets it go on.</summary>
    internal bool Fail()
    {
        Failed = true;
        return false;
    }

    /// <summary>What the set holds that may be handed on to the operation's next check; empty for none.</summary>
    internal Dictionary<Shape, CurveSurfaceIntersector> Keepable => _keepable ?? new(EqualityComparer<Shape>.Default);

    /// <summary>
    /// The intersector of <paramref name="face"/>: the one made for it earlier, or one an earlier check of the operation handed
    /// on, or a new one, kept.
    /// </summary>
    internal CurveSurfaceIntersector Of(in Face face)
    {
        if (_byFace.TryGetValue(face, out CurveSurfaceIntersector? kept))
        {
            s_shared++;
            return kept;
        }
        CurveSurfaceIntersector made;
        if (work?.Take(face) is { } taken)
        {
            s_taken++;
            made = taken;
        }
        else
        {
            s_made++;
            made = SolidExplorer.NewIntersector(face);
            if (work is null || !CheckWork.Keepable(face))
            {
                _byFace[face] = made;
                return made;
            }
        }
        _byFace[face] = made;
        (_keepable ??= new(EqualityComparer<Shape>.Default))[face] = made;
        return made;
    }
}
