using System.Collections.Immutable;

namespace Kerf.Sketching;

/// <summary>A point pulled towards a target while solving: what a view's drag gives the solve each frame.</summary>
/// <param name="Point">The point dragged: a point entity's id, or an entity's point (<c>"top.start"</c>, <c>"arc1.center"</c>).</param>
/// <param name="Target">Where it is pulled to, in the sketch's plane.</param>
public sealed record SketchDrag(string Point, Point2D Target);

/// <summary>
/// How <see cref="ConstrainedSketch.Solve(SketchSolveOptions, CancellationToken)"/> solves: with no options set, as <see cref="ConstrainedSketch.Solve()"/>.
/// </summary>
/// <example>
/// A drag frame: the top right corner of the last frame's solution pulled to (45, 25).
/// <code>
/// var frame = last.Sketch.Solve(new SketchSolveOptions { Drags = [new("top.start", new(45, 25))] });
/// </code>
/// </example>
public sealed record SketchSolveOptions
{
    /// <summary>
    /// The points pulled towards targets (sketching/docs/dragging.md): each goes as near its target as the constraints
    /// allow (if two pulls can't both be met, the sum of their squared distances is least), then everything else moves as
    /// little as it can from where it was. Empty: no drag.
    /// </summary>
    public ImmutableArray<SketchDrag> Drags { get; init; } = [];

    /// <summary>
    /// Whether the solved sketch is analysed (sketching/docs/diagnostics.md): its degrees of freedom and free entities,
    /// redundant constraints, ambiguity and flips, and on a failure the smallest conflicting set (not searched for in a drag
    /// frame). True by default. False skips all of it: <see cref="SketchSolution.DegreesOfFreedom"/> is -1, there are no
    /// free entities and no warnings but a projection's (<c>sketching.projection-degenerate</c>, which every solve gives: no
    /// side chosen, no line shrunk), and a failure is reported as the solve found it. The solved numbers are the same either
    /// way. For drag frames of large sketches where a frame's time matters most (the browser, interpreted); solve plainly
    /// when the drag ends to have them again (sketching/docs/dragging.md).
    /// </summary>
    public bool Diagnose { get; init; } = true;

    /// <summary>
    /// A distance, in millimetres, within which another answer of the sketch is warned of (Swarf's request 24): where the
    /// solve can't prove that no second solution of the sketch's equations lies within it (the distance between the two
    /// answers' coordinates), a success carries <c>sketching.other-answer-near</c>, with how far another answer is where
    /// that can be estimated, or says it can't be judged (a point on a spline, an ellipse, a length the distance could bring
    /// to zero). "None within" is said only where it is proved, from a bound on the equations' curvature over the whole
    /// distance and a count of the singular values under it (sketching/docs/diagnostics.md, "Another answer near"). It
    /// costs two factorisations the size of the diagnostics' own, and on a warning a solve more. 0, the default, checks
    /// nothing: nothing is then said of other answers but <c>sketching.ambiguous</c>, at the tolerance. Ignored where
    /// <see cref="Diagnose"/> is false and on a failure.
    /// </summary>
    public double AlternativeSolutionDistance { get; init; }
}
