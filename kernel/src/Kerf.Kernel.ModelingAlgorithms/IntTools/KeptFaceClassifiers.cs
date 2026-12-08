// Kerf: a frozen face's 2D classifier, kept with its TShape for the next point asked of it (not a port of an OCCT file;
// decision 5002).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// 2D classifiers of frozen faces, kept with their <c>TShape</c>s, so that points asked one at a time of one face
/// (<c>Face.Classify(Point2D)</c>) share one classifier: its wires' polygons are sampled once, not for every point.
/// </summary>
/// <remarks>
/// <para>
/// A <see cref="FaceClassifier2D"/> is made from the face, its placement, its orientation and the tolerance, which a frozen
/// <c>TShape</c> never changes, and its queries keep no result-changing state: the one thing they change is the face explorer
/// made on the first point its polygons can't decide, whose probing starts afresh at every classification
/// (<c>FaceExplorer.Segment</c>). So a kept classifier gives each point what a new one would; the Booleans already keep one a
/// face (<c>IntersectionContext.FClass2d</c>). Nothing is kept or read inside an open working overlay, where a frozen
/// <c>TShape</c> can read as its working copy, nor for a face that isn't frozen.
/// </para>
/// <para>
/// Threads: a classifier is lent to one caller at a time, taken out of its face's slots under their lock and put back under
/// it, so it's never used on two threads at once, and the lock orders one caller's use before the next's. Two callers at once
/// on one face get a classifier each, and both are kept, up to <c>PerFace</c>. A classification that throws (a cancellation)
/// doesn't put its classifier back. The table holds nothing alive: an entry goes with its <c>TShape</c>.
/// </para>
/// </remarks>
internal static class KeptFaceClassifiers
{
    private static readonly ConditionalWeakTable<TShape, Slots> Kept = new();

    // At most this many placements, orientations, tolerances and callers at once of one face
    private const int PerFace = 4;

    // The classifiers this thread made afresh and those it was lent, for the tests
    [ThreadStatic]
    internal static int s_made;

    [ThreadStatic]
    internal static int s_lent;

    /// <summary>The state of <paramref name="uv"/> in <paramref name="face"/>, as a new <see cref="FaceClassifier2D"/> with
    /// <paramref name="tolerance"/> gives it.</summary>
    internal static Containment State(in Face face, in Point2D uv, double tolerance)
    {
        Slots? slots = null;
        FaceClassifier2D? classifier = null;
        if (face.TShape() is { IsFrozen: true } tShape && WorkingOverlay.Current is null)
        {
            slots = Kept.GetValue(tShape, static _ => new Slots());
            classifier = slots.Take(face, tolerance);
        }
        if (classifier is null)
        {
            s_made++;
            classifier = new FaceClassifier2D(face, tolerance);
        }
        else
        {
            s_lent++;
        }
        Containment state = classifier.Perform(uv);
        slots?.Return(face, tolerance, classifier);
        return state;
    }

    private sealed class Slots
    {
        private readonly List<(Placement Placement, Orientation Orientation, double Tolerance, FaceClassifier2D? Classifier)> _slots = [];

        public FaceClassifier2D? Take(in Face face, double tolerance)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, tol, classifier) = _slots[i];
                    if (classifier is not null && orientation == face.Orientation && tol.Equals(tolerance) && placement.IsEqual(face.Placement))
                    {
                        _slots[i] = (placement, orientation, tol, null);
                        return classifier;
                    }
                }
                return null;
            }
        }

        public void Return(in Face face, double tolerance, FaceClassifier2D classifier)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, tol, held) = _slots[i];
                    if (held is null && orientation == face.Orientation && tol.Equals(tolerance) && placement.IsEqual(face.Placement))
                    {
                        _slots[i] = (placement, orientation, tol, classifier);
                        return;
                    }
                }
                if (_slots.Count < PerFace)
                {
                    _slots.Add((face.Placement, face.Orientation, tolerance, classifier));
                }
            }
        }
    }
}
