// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// Classifies points of a face's surface, by their parameters (u, v), against the face: what
/// <see cref="MeasureOperations.Classify(Face, Point2D, double)"/> gives each point, with the face's wires sampled once for all
/// the points asked of it rather than once a point (decision 3025). Made by <c>face.ParameterClassifier(tolerance)</c>; it
/// lives as long as its holder keeps it, and nothing else keeps it.
/// </summary>
/// <remarks>
/// Safe to share between threads: the points are classified one at a time. Its answers don't depend on which points were
/// asked before, or in what order.
/// </remarks>
public sealed class FaceParameterClassifier
{
    private readonly Face _face;
    private readonly double _tolerance;
    // A plain object, never a Lock (decision 2476)
    private readonly object _lock = new();

    // Made on the first point; its queries keep no result-changing state (the face explorer made on the first point its
    // polygons can't decide restarts its probing at every classification), so each point gets what a new one gives it. One
    // whose classification throws (a cancellation) is dropped, and the next point makes a new one
    private Kerf.Engine.Classification.FaceClassifier2D? _classifier;

    internal FaceParameterClassifier(in Face face, double tolerance)
    {
        _face = face;
        _tolerance = tolerance;
    }

    /// <summary>The face whose points this classifies.</summary>
    public Face Face => _face;

    /// <summary>The tolerance in the parameters within which a point is on the face's boundary.</summary>
    public double Tolerance => _tolerance;

    /// <summary>
    /// Whether the point of the face's surface at <paramref name="parameters"/> (u, v) is inside the face, outside it or on its
    /// boundary within <see cref="Tolerance"/>, as <see cref="MeasureOperations.Classify(Face, Point2D, double)"/> says.
    /// </summary>
    /// <returns>Where the point is, an approximation kept past its tolerance on the way its warning (decision 2797); before
    /// 0.11 such an approximation threw (decision 3008).</returns>
    /// <exception cref="ArgumentException">The parameters have a NaN or infinite coordinate (decision 92102).</exception>
    public Result<Containment> Classify(Point2D parameters)
    {
        MeasureOperations.Finite(parameters);
        return ExpectedFailures.Run((this, parameters), static a => a.Item1.ClassifyOrThrow(a.parameters));
    }

    private Containment ClassifyOrThrow(Point2D parameters)
    {
        lock (_lock)
        {
            var classifier = _classifier ?? new Kerf.Engine.Classification.FaceClassifier2D(_face, _tolerance);
            _classifier = null;
            Containment state = classifier.Perform(parameters);
            _classifier = classifier;
            return state;
        }
    }
}
