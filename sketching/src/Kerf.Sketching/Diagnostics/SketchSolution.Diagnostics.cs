using System.Collections.Immutable;

namespace Kerf.Sketching;

public static partial class SketchingDiagnostics
{
    /// <summary>
    /// Constraints that can't all hold (an error): <c>sketching.conflicting</c>. The message and the issue name the
    /// smallest group found, every one of them needed for the clash, the one that can't be met given the others first
    /// (sketching/docs/diagnostics.md).
    /// </summary>
    public static DiagnosticCode Conflicting { get; } = new("sketching.conflicting");

    /// <summary>
    /// A constraint that follows from others (a warning): <c>sketching.redundant</c>. The sketch is still solved; the issue
    /// names the redundant constraint first, then those it follows from. Of a dependent set, the last by id (ordinal) is
    /// the one named.
    /// </summary>
    public static DiagnosticCode Redundant { get; } = new("sketching.redundant");

    /// <summary>
    /// The solution reached a configuration other than the one drawn (a warning): <c>sketching.flipped</c>. An arc bulging
    /// the other way, a corner turning the other way (a triangle mirrored), a tangency at end points on the other side, a
    /// line running the other way; the issue names the entities, then the constraints concerned.
    /// </summary>
    public static DiagnosticCode Flipped { get; } = new("sketching.flipped");

    /// <summary>
    /// The solution is at a singular configuration, where the constraints' equations depend on one another though not
    /// near it (a warning): <c>sketching.ambiguous</c>. Two tangencies touch a curve at the same point, though no point is
    /// held there by the constraints (the issue names the tangencies, then the curves); or constraints only just hold
    /// together where curves touch, a point on two circles that touch (the degrees of freedom are counted for the
    /// touching, and nothing is called redundant), or cross, where the degrees of freedom and redundancy can't be judged
    /// for certain (the issue names the constraints). The positions there are less precise than the tolerance
    /// (sketching/docs/diagnostics.md).
    /// </summary>
    public static DiagnosticCode Ambiguous { get; } = new("sketching.ambiguous");

    /// <summary>
    /// Another answer of the sketch may lie within the distance asked (<see cref="SketchSolveOptions.AlternativeSolutionDistance"/>; a
    /// warning): <c>sketching.other-answer-near</c>. The solution's equations only just tell it from another answer, so a
    /// small change of a value, or a step of a solve that follows geometry, could give the other. It carries the distance
    /// asked (<see cref="SketchValues.Within"/>) and, where it can be estimated, how far the other answer is
    /// (<see cref="SketchValues.Apart"/>, <see cref="SketchValues.Found"/>); its ids are the constraints that only just tell
    /// the answers apart, then the entities that would move. It is also given, with no estimate, where it can't be judged.
    /// "None within" is said only where it is proved (sketching/docs/diagnostics.md, "Another answer near"); a long
    /// flexible chain or profile can't be, and is warned. With the option off, nothing is said
    /// of other answers but <see cref="Ambiguous"/>.
    /// </summary>
    public static DiagnosticCode OtherAnswerNear { get; } = new("sketching.other-answer-near");

    /// <summary>
    /// The fewest constraints the solver can't meet together, where no conflict among them is certain (a warning, beside
    /// the <c>sketching.not-converged</c> error, which names the constraints still unmet): <c>sketching.suspected-conflict</c>.
    /// Its ids are those constraints in the order of their ids (ordinal); they may have a solution the solver didn't reach
    /// from the drawing (sketching/docs/diagnostics.md, "Conflicting constraints").
    /// </summary>
    public static DiagnosticCode SuspectedConflict { get; } = new("sketching.suspected-conflict");

    /// <summary>
    /// A distance met on a side the solve chose (a warning): <c>sketching.side-chosen</c>. A distance, or a tangency
    /// written as one, keeps the side it was drawn on; drawn with nothing on either side (a point on the line it is to be
    /// a distance from, a circle's centre on the line it is to touch), it had no side to keep, and the solve took one. The
    /// ids are the constraint, then the entities it measures; the positions solved say which side it took. To have the
    /// other, draw the geometry a little way off on that side.
    /// </summary>
    public static DiagnosticCode SideChosen { get; } = new("sketching.side-chosen");

    /// <summary>
    /// A line shrunk to meet an angle (a warning): <c>sketching.line-shrunk</c>. A parallel, perpendicular, collinear, angle,
    /// horizontal or vertical drawn more than 45° from holding is met nearest the drawing by shrinking a line rather than
    /// turning it; where the solve left such a line under a quarter of its drawn length, and no <c>Length</c> of its own
    /// sizes it, this says so. The ids are the line, then those constraints; it carries the lengths as drawn and as
    /// solved (<see cref="SketchValues.DrawnLength"/>, <see cref="SketchValues.Length"/>). Judged after the solve: it
    /// changes no number.
    /// </summary>
    public static DiagnosticCode LineShrunk { get; } = new("sketching.line-shrunk");
}

/// <summary>An entity that can still move in a solved sketch, and which of its coordinates can.</summary>
/// <param name="Id">The entity's id.</param>
/// <param name="Coordinates">
/// Its coordinates that some motion keeping every constraint can move, in the entity's order, named by point and axis:
/// <c>"p.x"</c> for a point entity, <c>"bottom.start.y"</c>, <c>"rim.center.x"</c>, and <c>"rim.radius"</c> for a
/// circle's radius.
/// </param>
public sealed record SketchFreeEntity(string Id, ImmutableArray<string> Coordinates);

public sealed partial class SketchSolution
{
    private readonly ImmutableArray<SketchFreeEntity> _freeEntities;

    internal SketchSolution(ConstrainedSketch sketch, ImmutableArray<SketchMeasure> drivenValues, ImmutableArray<SketchResidual> residuals,
                            int iterations, ImmutableArray<Diagnostic> issues, int degreesOfFreedom, ImmutableArray<SketchFreeEntity> freeEntities)
        : this(sketch, drivenValues, residuals, iterations, issues)
    {
        DegreesOfFreedom = degreesOfFreedom;
        _freeEntities = freeEntities;
    }

    /// <summary>
    /// How many independent ways the solved sketch can still move while every constraint holds: the number of variables
    /// less the rank of the constraints' Jacobian at the solution (sketching/docs/diagnostics.md). 0 is fully constrained.
    /// Rigid motions count: a sketch with nothing fixed has at least 3, two translations and a rotation. In a failure's
    /// solution it is measured at the last positions reached, and is only a guide. -1 when the solve skipped it.
    /// </summary>
    public int DegreesOfFreedom { get; } = -1;

    /// <summary>Whether nothing can move: <see cref="DegreesOfFreedom"/> is 0.</summary>
    public bool IsFullyConstrained => DegreesOfFreedom == 0;

    /// <summary>
    /// The entities that can still move, in the order of their ids (ordinal), each with the coordinates that can: an
    /// entity is free when some motion keeping every constraint moves it. Empty when the sketch is fully constrained.
    /// </summary>
    public ImmutableArray<SketchFreeEntity> FreeEntities => _freeEntities.IsDefault ? [] : _freeEntities;
}
