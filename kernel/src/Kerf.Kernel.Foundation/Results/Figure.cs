// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf;

/// <summary>
/// How a stated figure (<see cref="Figure"/>) was obtained: whether it bounds the truth, is the largest a dense measure
/// found, or is less sure than that (decision 97601). The members run from the surest to the least sure; combining two
/// figures keeps the less sure basis (<see cref="Figure.Max"/>).
/// </summary>
/// <remarks>
/// Not 0: <c>default(Figure)</c> has no basis and states nothing (<see cref="Figure.IsStated"/>), so a figure that was
/// never set can't read as an exact one.
/// </remarks>
public enum FigureBasis
{
    /// <summary>
    /// Exact by construction or by an identity, up to rounding: a closed form, or a value evaluated directly (a deviation of 0
    /// where the result is its input).
    /// </summary>
    Exact = 1,

    /// <summary>
    /// An upper bound proved over the whole domain (an enclosure, a hull, a Taylor model), its rounding accounted for: the
    /// true figure is no more than the value. Nothing in Kerf says this yet: each proof's rounding is being audited first,
    /// and until then its figures say <see cref="Measured"/>.
    /// </summary>
    Proved = 2,

    /// <summary>
    /// The largest a dense measure found: sampled on every knot span of every curve and surface it runs along, several
    /// points a span, and every local peak that could reach the largest refined (each producer states its floor, below
    /// which a sampled peak is taken as unable to). Not a proof: a feature narrower than the samples could still be
    /// missed, so the value is what was found, not a guarantee.
    /// </summary>
    Measured = 3,

    /// <summary>
    /// The largest found by a coarser search (evenly spaced samples, a fixed grid, a capped count, or only the largest few
    /// peaks refined): the true largest may be larger.
    /// </summary>
    AtLeast = 4,

    /// <summary>A heuristic or a ratio of sampled values: neither a bound nor a dense measure; an indication only.</summary>
    Estimate = 5,
}

/// <summary>
/// The sureness of a result as a whole: the least sure of what it is made from (decision 97601). The members run from
/// the surest to the least sure.
/// </summary>
/// <remarks>Not 0: <c>default</c> is no class.</remarks>
public enum AssuranceClass
{
    /// <summary>Exact by construction: every figure about it is exact up to rounding.</summary>
    Exact = 1,

    /// <summary>Every figure about it is exact or proved, its rounding accounted for.</summary>
    Proved = 2,

    /// <summary>Its figures are at worst densely measured (<see cref="FigureBasis.Measured"/>): checked, but not proved.</summary>
    Measured = 3,

    /// <summary>Some figure about it is coarser than a dense measure, or unknown (an imported shape).</summary>
    Unverified = 4,
}

/// <summary>
/// A stated distance or size and how it was obtained: the largest distance between a surface and the curves it was built
/// through, a gap, an error against a requested curvature (decision 97601). <see cref="Value"/> is in the model's units
/// (mm), or in the figure's own where its documentation says (a ratio, a curvature error over a size).
/// </summary>
/// <param name="Value">The figure: never negative; positive infinity where it couldn't be measured.</param>
/// <param name="Basis">How it was obtained, and so what it promises: only <see cref="FigureBasis.Exact"/> and
/// <see cref="FigureBasis.Proved"/> bound the truth (<see cref="IsBound"/>).</param>
public readonly record struct Figure(double Value, FigureBasis Basis)
{
    /// <summary>Whether this states anything: false only for <c>default(Figure)</c>, which has no basis.</summary>
    public bool IsStated => Basis != 0;

    /// <summary>
    /// Whether the truth is no more than <see cref="Value"/>: true only where the basis is <see cref="FigureBasis.Exact"/>
    /// or <see cref="FigureBasis.Proved"/>. A <see cref="FigureBasis.Measured"/> figure is checked, not bounded.
    /// </summary>
    public bool IsBound => Basis is FigureBasis.Exact or FigureBasis.Proved;

    /// <summary>
    /// The larger of two figures, on the less sure of their bases: the figure of a whole from its parts' (a face's largest
    /// deviation from its edges'). A figure that states nothing (<c>default</c>) is left out, so a running largest can
    /// start from <c>default</c>.
    /// </summary>
    /// <param name="other">The other figure.</param>
    /// <returns>The larger value, its basis the less sure of the two.</returns>
    public Figure Max(Figure other)
    {
        if (!IsStated)
            return other;
        if (!other.IsStated)
            return this;
        return new Figure(Math.Max(Value, other.Value), (FigureBasis)Math.Max((int)Basis, (int)other.Basis));
    }

    /// <summary>
    /// A densely measured figure (<see cref="FigureBasis.Measured"/>): the largest a measure found, raised by its
    /// evaluation's rounding (<see cref="RoundingAllowance"/>), so that the figure covers what rounding may have hidden at
    /// the points it was found and stands above any other measure of the same thing that rounds as much (decision 98701).
    /// Every producer of a measured figure states it through this, so the allowance is one rule.
    /// </summary>
    /// <param name="largest">The largest the measure found, in the figure's unit; never negative. Not finite (infinity
    /// where the measure couldn't be taken) is kept as it is.</param>
    /// <param name="scale">The magnitude the measure's rounding scales with, in the figure's unit: for a distance, the
    /// largest coordinate magnitude (of the poles, or of the box, not optimal, of the geometry measured), since a B-spline's
    /// point is a convex combination of its poles and rounds in proportion to them, not to the distance; for a figure
    /// relative to a size, that magnitude over the size. Never negative; 0 leaves only the relative term.</param>
    /// <returns>The figure, its value <paramref name="largest"/> plus the allowance, its basis Measured.</returns>
    public static Figure Measured(double largest, double scale) =>
        new(double.IsFinite(largest) ? largest + RoundingAllowance(largest, scale) : largest, FigureBasis.Measured);

    /// <summary>
    /// The rounding a dense measure's largest may carry (decision 98701): <see cref="RoundingUnits"/> machine epsilons
    /// (2^-52) of <paramref name="scale"/> plus <see cref="RoundingRelative"/> of <paramref name="largest"/> itself. The
    /// first covers the evaluation of the points a distance is taken between, twice over: each point of a curve or surface
    /// of ordinary degree (de Boor's recurrence, every step a convex combination) rounds by a few epsilons of its poles'
    /// magnitude in each coordinate, so a distance computed between two of them by at most about sixteen, and a figure
    /// raised by twice that stands above both the true distance at its point and any other measure's rounding there. The
    /// second covers the distance's own arithmetic (a difference, squares, a root) and a ratio's division.
    /// </summary>
    /// <param name="largest">The figure found, in its unit.</param>
    /// <param name="scale">The magnitude its rounding scales with (see <see cref="Measured"/>).</param>
    /// <returns>The allowance, in the figure's unit: never negative.</returns>
    public static double RoundingAllowance(double largest, double scale) =>
        RoundingUnits * Epsilon * Math.Abs(double.IsFinite(scale) ? scale : 0) + RoundingRelative * Epsilon * Math.Abs(double.IsFinite(largest) ? largest : 0);

    /// <summary>The allowance's epsilons of the scale (decision 98701): twice the sixteen a distance between two evaluated
    /// points of ordinary degree may round by.</summary>
    public const double RoundingUnits = 32;

    /// <summary>The allowance's epsilons of the figure itself (decision 98701): the distance's or ratio's own arithmetic.</summary>
    public const double RoundingRelative = 8;

    // The machine epsilon, 2^-52: the spacing of doubles at 1
    private const double Epsilon = 2.220446049250313e-16;

    /// <summary>The value and its basis, as <c>"1.2E-06 (Measured)"</c>; <c>"(no figure)"</c> for <c>default</c>.</summary>
    /// <returns>The text.</returns>
    public override string ToString() =>
        IsStated ? string.Create(CultureInfo.InvariantCulture, $"{Value:G6} ({Basis})") : "(no figure)";
}
