using System.Collections.Immutable;

namespace Kerf.Sketching;

/// <summary>A point pulled towards a target while solving: what a view's drag gives the solve each frame.</summary>
/// <param name="Point">The point dragged: a point entity's id, or an entity's point (<c>"top.start"</c>, <c>"arc1.center"</c>).</param>
/// <param name="Target">Where it is pulled to, in the sketch's plane.</param>
public sealed record SketchDrag(string Point, Point2D Target);

/// <summary>
/// How <see cref="ConstrainedSketch.Solve(SketchSolveOptions)"/> solves: with no options set, as <see cref="ConstrainedSketch.Solve()"/>.
/// </summary>
/// <example>
/// A drag frame: the top right corner of the last frame's solution pulled to (45, 25).
/// <code>
/// var frame = last.Sketch.Solve(new SketchSolveOptions { Drag = [new("top.start", new(45, 25))] });
/// </code>
/// </example>
public sealed record SketchSolveOptions
{
    /// <summary>
    /// The points pulled towards targets (sketching/docs/dragging.md): each goes as near its target as the constraints
    /// allow (if two pulls can't both be met, the sum of their squared distances is least), then everything else moves as
    /// little as it can from where it was. Empty: no drag.
    /// </summary>
    public ImmutableArray<SketchDrag> Drag { get; init; } = [];
}
