namespace Kerf.Sketching;

/// <summary>
/// The names of the numbers a solve's diagnostics carry (<see cref="Diagnostic.Values"/>, read with
/// <see cref="Diagnostic.TryGetValue"/>), so that a program reads them as numbers and never from the words
/// (sketching/docs/diagnostics.md says which each code carries). Lengths are in millimetres.
/// </summary>
public static class SketchValues
{
    /// <summary>
    /// On <c>sketching.redundant</c>: how many equations the redundant constraint has (a coincidence 2, a horizontal 1).
    /// Always a whole number. With <see cref="RedundantEquations"/>, it tells a constraint wholly redundant (the two are
    /// equal: it takes no freedom away) from one partly so (fewer: it still takes some away).
    /// </summary>
    public const string Equations = "equations";

    /// <summary>
    /// On <c>sketching.redundant</c>: how many of the constraint's equations follow from the others, from 1 to
    /// <see cref="Equations"/>. Always a whole number.
    /// </summary>
    public const string RedundantEquations = "redundant-equations";

    /// <summary>
    /// On <c>sketching.ambiguous</c>: how far, in millimetres, the positions where the curves touch may be from where they
    /// truly touch, the equations being met only within the tolerance there. Carried where it can be judged (not where the
    /// constraints cross, whose warning says it can't).
    /// </summary>
    public const string Within = "within";

    /// <summary>
    /// On <c>sketching.ambiguous</c> for two tangencies touching one curve at the same point: how far apart, in millimetres,
    /// the two touching points were found.
    /// </summary>
    public const string Apart = "apart";

    /// <summary>
    /// On <c>sketching.conflicting</c>: how far, in millimetres, the constraint named first is from holding where the
    /// others hold, or, for a clash of sizes, at the nearest the set comes to holding.
    /// </summary>
    public const string Residual = "residual";

    /// <summary>On <c>sketching.line-shrunk</c>: the line's length as drawn, in millimetres.</summary>
    public const string DrawnLength = "drawn-length";

    /// <summary>On <c>sketching.line-shrunk</c>: the line's length as solved, in millimetres.</summary>
    public const string Length = "length";
}
