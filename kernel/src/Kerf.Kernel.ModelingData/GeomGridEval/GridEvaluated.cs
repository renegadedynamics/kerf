// Kerf: an evaluated grid checked before it is read (not a port of an OCCT file; decisions 12701 and 5053).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Objects;

namespace Kerf.Engine.Geometry.Evaluation.Grid;

/// <summary>
/// A grid of points as an evaluator gave it, or an undefined value where it couldn't be evaluated. A grid evaluator returns
/// an empty grid where a point can't be evaluated (OCCT's contract: an offset whose normal isn't defined there), which OCCT's
/// readers read as no points, so leaving a face out of its box or searching default samples without a word, or indexed past
/// (decision 12701, for the box and the projection of a point; decision 5053, for the rest). Thrown, it is the undefined
/// value the reader's callers refuse, as a point that can't be evaluated is; an empty grid is never read as data.
/// </summary>
internal static class GridEvaluated
{
    /// <summary>The grid, or an undefined value where it is empty.</summary>
    internal static NCollection_Array2<T> Checked<T>(NCollection_Array2<T> grid) =>
        grid.IsEmpty() ? throw Undefined("a surface's grid of points couldn't be evaluated") : grid;

    /// <summary>The curve's points at <paramref name="asked"/> parameters, or an undefined value where they are none of
    /// some (none asked gives none, rightly).</summary>
    internal static NCollection_Array1<T> Checked<T>(NCollection_Array1<T> grid, int asked) =>
        grid.IsEmpty() && asked > 0 ? throw Undefined("a curve's points couldn't be evaluated") : grid;

    private static Exception Undefined(string what) => Refusal.State(new UndefinedValue3DException(what));
}
